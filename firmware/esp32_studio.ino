/*
 * ESP32 Studio v2.2 — Low-Latency FreeRTOS Piezo Audio Trigger Firmware
 * Target Board : ESP32-S3 N16R8 (16MB / 8MB OPI)
 * Flash / PSRAM: 16MB / 8MB OPI PSRAM
 * Piezo Inputs : 4 / 20 max ADC pins on S3 N16R8
 *                SAFETY: Put 1M ohm pull-down resistor + 3.3V Zener/BAT54S clamp on EVERY piezo pin!
 * Audio DAC    : PCM5102A (I2S: BCK=38, LCK=39, DIN=40)
 *                Wire SCK->GND, FMT->GND, FLT->GND, DEMP->GND, XSMT->3.3V
 * Micro SD 6Pin: SPI CS=41, SCK=42, MOSI=47, MISO=48
 * Format WAV   : 16-bit PCM Mono/Stereo @ 44100Hz on FAT32 Micro SD (root /)
 * Libraries    : ArduinoJson v6.21.5, ESP32 Board Core 3.x
 * Export BIN   : GitHub Actions (.github/workflows/build_esp32.yml) or Arduino IDE -> Flash via APK
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <SPI.h>
#include <SD.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <driver/i2s.h>
#include <math.h>
#include <vector>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

#define MAX_PIEZO_CH      4
#define MAX_VOICES        8
#define MAX_CACHE_SLOTS   24
#define MAX_DMA_FRAMES    512

// Pin Mapping (S3 N16R8)
int pinBck    = 38;
int pinLck    = 39;
int pinDin    = 40;
int pinSdCs   = 41;
int pinSdSck  = 42;
int pinSdMosi = 47;
int pinSdMiso = 48;

// Real-Time Audio Engine Settings (Live-tunable via BLE / Wi-Fi & saved to NVS)
int cfgVolume         = 72;
int cfgSampleRate     = 44100;
int cfgBitDepth       = 16;
int cfgBassDb         = 2;
int cfgMidDb          = 0;
int cfgTrebleDb       = 1;
bool cfgMuted         = false;
bool cfgMono          = false;
int cfgSdSpiMhz       = 20;
int cfgPlaybackMode   = 2;     // 0=SD Stream, 1=PSRAM Preload, 2=Hybrid
int cfgDmaBufLen      = 128;   // 32..512 frames
int cfgDmaBufCount    = 6;     // 3..12 buffers
int cfgSdCacheBytes   = 2048;  // 512..8192 bytes
int cfgHeadroomPct    = 75;    // 30..100% mixer headroom
bool cfgSoftLimiter   = true;  // Soft-knee limiter prevents harsh clipping
bool cfgUseApll       = false; // High precision I2S clock
int cfgAudioCore      = 1;     // CPU core for FreeRTOS audio task
int cfgPreloadMaxKb   = 256;   // Max KB per WAV for Hybrid PSRAM preload

// Global Piezo Settings
int cfgGlobalSensPct  = 100;
int cfgGlobalXtalkPct = 20;
bool cfgEmitHits      = true;
int cfgAdcRateHz      = 8000;

String cfgBleName  = "ESP32-S3-AudioDAC";
String cfgApSsid   = "ESP32-Studio-AP";
String cfgApPass   = "12345678";
String cfgWifiSsid = "";
String cfgWifiPass = "";

struct PiezoCfg {
  uint8_t id;
  bool enabled;
  char name[20];
  uint8_t gpio;
  uint16_t threshold;
  uint16_t maxLevel;
  float gain;
  uint8_t curve;       // 0=Linear, 1=Log, 2=Exp, 3=S-Curve, 4=Fixed
  uint8_t fixedVel;
  uint16_t scanMs;
  uint16_t maskMs;
  uint16_t retriggerMs;
  uint8_t xtalkGroup;  // 0=off, 1..4
  uint8_t xtalkPct;
  uint16_t noiseFloor;
  bool autoZero;
  bool invert;
  uint8_t mode;        // 0=OneShot, 1=Retrigger, 2=Choke, 3=Toggle, 4=Gate
  uint8_t sampleMode;  // 0=Single, 1=3-LayerVel, 2=RoundRobin
  char filePrimary[40];
  char fileMid[40];
  char fileSoft[40];
  uint8_t chokeTarget;
  uint8_t volPct;
  int8_t pan;
  uint8_t midiNote;
  int8_t pitchSemi;    // -12..+12 semitones
  int8_t pitchFine;    // -100..+100 cents
  float velToPitch;    // -12..+12 semitones across velocity
  uint8_t randPitchC;  // 0..50 cents random humanize
};

PiezoCfg pads[MAX_PIEZO_CH] = {
  { 1, true, "Kick", 1, 220, 3200, 1.00f, 0, 127, 4, 35, 15, 1, 25, 35, true, false, 1, 0, "/kick.wav", "/kick_mid.wav", "/kick_soft.wav", 0, 100, 0, 36, 0, 0, 0.00f, 0 },
  { 2, true, "Snare", 2, 220, 3200, 1.00f, 0, 127, 4, 35, 15, 1, 25, 35, true, false, 1, 0, "/snare.wav", "/snare_mid.wav", "/snare_soft.wav", 0, 100, 0, 38, 0, 0, 0.00f, 0 },
  { 3, true, "Hi-Hat", 3, 220, 3200, 1.00f, 0, 127, 4, 35, 15, 1, 25, 35, true, false, 0, 0, "/hihat.wav", "/hihat_mid.wav", "/hihat_soft.wav", 0, 100, 0, 42, 0, 0, 0.00f, 0 },
  { 4, true, "Tom 1", 4, 220, 3200, 1.00f, 0, 127, 4, 35, 15, 1, 25, 35, true, false, 0, 0, "/tom1.wav", "/tom1_mid.wav", "/tom1_soft.wav", 0, 100, 0, 48, 0, 0, 0.00f, 0 }
};

struct PiezoRuntime {
  int baseline;
  bool scanning;
  uint32_t scanStartMs;
  uint32_t maskUntilMs;
  int peak;
  uint8_t rrIndex;
  bool toggledOn;
} rt[MAX_PIEZO_CH];

// ---------------- PSRAM Preload Sample Cache ----------------
struct CachedSample {
  bool used;
  char path[40];
  int16_t* pcm;
  uint32_t frames;
  uint8_t channels;
};

CachedSample sampleCache[MAX_CACHE_SLOTS];
int psramCachedCount = 0;
uint32_t psramCachedBytes = 0;

// ---------------- Polyphonic Voice Mixer ----------------
struct Voice {
  bool active;
  bool fromRam;
  bool fadingOut;
  float fadeEnv;
  uint8_t chId;
  File file;
  int16_t* ramPcm;
  uint32_t ramFrames;
  uint32_t ramIdx;
  uint32_t dataEnd;
  uint32_t pos;
  float gainL;
  float gainR;
  uint8_t numChannels;
  float pitchRatio;
  float phase;
  int16_t curL, curR;
  int16_t nextL, nextR;
  uint8_t* streamBuf;
  uint16_t streamBufCap;
  uint16_t cachePos;
  uint16_t cacheLen;
};

Voice voices[MAX_VOICES];
bool readNextFrame(Voice& vc, int16_t& outL, int16_t& outR);

// FreeRTOS Synchronization & Telemetry
SemaphoreHandle_t audioMutex = nullptr;
SemaphoreHandle_t sdMutex = nullptr;
TaskHandle_t audioTaskHandle = nullptr;
volatile bool audioPaused = false;
volatile uint32_t audioUnderrunCount = 0;
volatile uint8_t activeVoiceCount = 0;
float curVolSmooth = 0.5f;

// Static DMA Mix Buffers (avoids heap fragmentation inside audio task)
static int32_t gMixL[MAX_DMA_FRAMES];
static int32_t gMixR[MAX_DMA_FRAMES];
static int16_t gOutBuf[MAX_DMA_FRAMES * 2];

bool sdMounted = false;
Preferences prefs;
WebServer server(80);

// Synthesized test tone (plays directly on PCM5102A I2S — works even WITHOUT SD card!)
volatile uint32_t toneRemainFrames = 0;
uint32_t toneTotalFrames = 1;
float tonePhase = 0.0f;
float toneFreqStart = 660.0f;
float toneFreqEnd = 660.0f;
float toneAmp = 0.45f;

#define SERVICE_UUID  "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_RX_UUID  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_TX_UUID  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
BLECharacteristic* pTxChar = nullptr;
bool bleClientConnected = false;
String bleRxBuffer = "";
std::vector<String> bleCmdQueue;
SemaphoreHandle_t bleMutex = nullptr;

void notifyTelemetry(const String& jsonLine) {
  Serial.println(jsonLine);
  if (pTxChar && bleClientConnected) {
    String msg = jsonLine + "\n";
    const size_t chunk = 160;
    for (size_t i = 0; i < msg.length(); i += chunk) {
      size_t n = min(chunk, msg.length() - i);
      pTxChar->setValue((uint8_t*)(msg.c_str() + i), n);
      pTxChar->notify();
      if (i + n < msg.length()) delay(6);
    }
  }
}

// ---------------- Soft-Knee Limiter (Prevents Harsh Clipping) ----------------
static inline int16_t softLimitSample(float x) {
  if (!cfgSoftLimiter) {
    if (x > 32767.0f) return 32767;
    if (x < -32768.0f) return -32768;
    return (int16_t)x;
  }
  float n = x * (1.0f / 32768.0f);
  float a = fabsf(n);
  if (a > 0.70f) {
    float excess = a - 0.70f;
    float compressed = 0.70f + (0.295f * excess) / (excess + 0.295f);
    n = (n < 0.0f) ? -compressed : compressed;
  }
  return (int16_t)(n * 32767.0f);
}

// ---------------- I2S PCM5102A Driver ----------------
void initI2S() {
  audioPaused = true;
  delay(25);
  i2s_driver_uninstall(I2S_NUM_0);
  int bufLen = constrain(cfgDmaBufLen, 32, MAX_DMA_FRAMES);
  int bufCnt = constrain(cfgDmaBufCount, 3, 12);
  i2s_config_t cfg = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
    .sample_rate = (uint32_t)constrain(cfgSampleRate, 16000, 96000),
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = bufCnt,
    .dma_buf_len = bufLen,
    .use_apll = cfgUseApll,
    .tx_desc_auto_clear = true
  };
  i2s_pin_config_t pinCfg = {
    .bck_io_num = pinBck,
    .ws_io_num = pinLck,
    .data_out_num = pinDin,
    .data_in_num = I2S_PIN_NO_CHANGE
  };
  i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &pinCfg);
  i2s_zero_dma_buffer(I2S_NUM_0);
  audioPaused = false;
  Serial.printf("[I2S] PCM5102A @ %dHz DMA %dx%d (~%.1fms) APLL=%d\n",
    cfgSampleRate, bufCnt, bufLen, (bufLen * bufCnt * 1000.0f) / cfgSampleRate, cfgUseApll ? 1 : 0);
}

void allocateVoiceBuffers() {
  uint16_t cap = psramFound() ? 8192 : 2048;
  for (int i = 0; i < MAX_VOICES; i++) {
    if (!voices[i].streamBuf) {
      voices[i].streamBuf = (uint8_t*)(psramFound() ? ps_malloc(cap) : malloc(cap));
      voices[i].streamBufCap = voices[i].streamBuf ? cap : 0;
    }
  }
}

void initSdCard() {
  if (sdMutex) xSemaphoreTake(sdMutex, portMAX_DELAY);
  SPI.end();
  SPI.begin(pinSdSck, pinSdMiso, pinSdMosi, pinSdCs);
  int mhz = constrain(cfgSdSpiMhz, 4, 40);
  sdMounted = SD.begin(pinSdCs, SPI, mhz * 1000000UL);
  if (sdMutex) xSemaphoreGive(sdMutex);
  Serial.printf("[SD] %s @ %dMHz\n", sdMounted ? "Mounted OK" : "Mount FAILED", mhz);
}

// ---------------- WAV Header Parser ----------------
bool openWavHeader(File& f, uint32_t& dataStart, uint32_t& dataSize, uint8_t& channels) {
  uint8_t hdr[44];
  if (f.read(hdr, 44) < 44) return false;
  if (memcmp(hdr, "RIFF", 4) != 0 || memcmp(hdr + 8, "WAVE", 4) != 0) return false;
  channels = hdr[22];
  if (channels < 1 || channels > 2) return false;
  uint32_t pos = 12;
  f.seek(pos);
  while (f.available() >= 8) {
    uint8_t chHdr[8];
    if (f.read(chHdr, 8) < 8) break;
    uint32_t sz = chHdr[4] | (chHdr[5] << 8) | (chHdr[6] << 16) | (chHdr[7] << 24);
    if (memcmp(chHdr, "data", 4) == 0) {
      dataStart = f.position();
      dataSize = sz;
      return true;
    }
    f.seek(f.position() + sz);
  }
  return false;
}

// ---------------- PSRAM Preload Cache ----------------
void clearPsramCache() {
  if (audioMutex) xSemaphoreTake(audioMutex, portMAX_DELAY);
  for (int i = 0; i < MAX_VOICES; i++) {
    if (voices[i].fromRam) {
      voices[i].active = false;
      voices[i].fromRam = false;
      voices[i].ramPcm = nullptr;
    }
  }
  for (int i = 0; i < MAX_CACHE_SLOTS; i++) {
    if (sampleCache[i].pcm) {
      free(sampleCache[i].pcm);
      sampleCache[i].pcm = nullptr;
    }
    sampleCache[i].used = false;
    sampleCache[i].frames = 0;
  }
  psramCachedCount = 0;
  psramCachedBytes = 0;
  if (audioMutex) xSemaphoreGive(audioMutex);
}

int findCachedSample(const char* path) {
  if (!path || strlen(path) < 2) return -1;
  for (int i = 0; i < MAX_CACHE_SLOTS; i++) {
    if (sampleCache[i].used && strcmp(sampleCache[i].path, path) == 0) return i;
  }
  return -1;
}

void tryCacheFileToPsram(const char* path) {
  if (!sdMounted || !psramFound() || !path || strlen(path) < 2) return;
  if (cfgPlaybackMode == 0) return; // SD Stream only
  if (findCachedSample(path) >= 0) return;
  int slot = -1;
  for (int i = 0; i < MAX_CACHE_SLOTS; i++) {
    if (!sampleCache[i].used) { slot = i; break; }
  }
  if (slot < 0) return;

  if (sdMutex) xSemaphoreTake(sdMutex, portMAX_DELAY);
  File f = SD.open(path, FILE_READ);
  if (!f) { if (sdMutex) xSemaphoreGive(sdMutex); return; }
  uint32_t dataStart = 0, dataSize = 0;
  uint8_t ch = 1;
  if (!openWavHeader(f, dataStart, dataSize, ch)) {
    f.close();
    if (sdMutex) xSemaphoreGive(sdMutex);
    return;
  }
  uint32_t maxBytes = (cfgPlaybackMode == 1)
    ? min((uint32_t)(ESP.getFreePsram() * 3 / 4), (uint32_t)(2048UL * 1024UL))
    : ((uint32_t)constrain(cfgPreloadMaxKb, 32, 2048) * 1024UL);
  if (dataSize == 0 || dataSize > maxBytes || dataSize > ESP.getFreePsram() - (256UL * 1024UL)) {
    f.close();
    if (sdMutex) xSemaphoreGive(sdMutex);
    return;
  }
  int16_t* buf = (int16_t*)ps_malloc(dataSize);
  if (!buf) {
    f.close();
    if (sdMutex) xSemaphoreGive(sdMutex);
    return;
  }
  f.seek(dataStart);
  uint32_t got = f.read((uint8_t*)buf, dataSize);
  f.close();
  if (sdMutex) xSemaphoreGive(sdMutex);

  if (got < (uint32_t)(ch * 4)) { free(buf); return; }
  CachedSample& cs = sampleCache[slot];
  strlcpy(cs.path, path, sizeof(cs.path));
  cs.pcm = buf;
  cs.channels = ch;
  cs.frames = got / (ch * 2);
  cs.used = true;
  psramCachedCount++;
  psramCachedBytes += got;
}

void rebuildPsramCache() {
  clearPsramCache();
  if (!sdMounted || !psramFound() || cfgPlaybackMode == 0) {
    notifyTelemetry("{\"evt\":\"cache_ready\",\"count\":0,\"kb\":0}");
    return;
  }
  for (int i = 0; i < MAX_PIEZO_CH; i++) {
    if (!pads[i].enabled) continue;
    tryCacheFileToPsram(pads[i].filePrimary);
    if (pads[i].sampleMode != 0) {
      tryCacheFileToPsram(pads[i].fileMid);
      tryCacheFileToPsram(pads[i].fileSoft);
    }
  }
  String msg = "{\"evt\":\"cache_ready\",\"count\":" + String(psramCachedCount) +
               ",\"kb\":" + String(psramCachedBytes / 1024) + "}";
  notifyTelemetry(msg);
}

// ---------------- Test Tone & NVS ----------------
void triggerTestTone(float fStart, float fEnd, int durationMs, float amp) {
  int clampedMs = constrain(durationMs, 40, 2000);
  uint32_t frames = (uint32_t)((cfgSampleRate * (uint64_t)clampedMs) / 1000ULL);
  if (frames == 0) frames = 1;
  toneFreqStart = constrain(fStart, 40.0f, 8000.0f);
  toneFreqEnd = constrain(fEnd, 40.0f, 8000.0f);
  toneAmp = constrain(amp, 0.05f, 0.9f);
  tonePhase = 0.0f;
  toneTotalFrames = frames;
  toneRemainFrames = frames;
}

void saveSettingsNvs() {
  if (!prefs.begin("espstudio", false)) {
    notifyTelemetry("{\"evt\":\"nvs_saved\",\"ok\":false}");
    return;
  }
  prefs.putInt("vol", cfgVolume);
  prefs.putInt("sr", cfgSampleRate);
  prefs.putBool("muted", cfgMuted);
  prefs.putBool("mono", cfgMono);
  prefs.putInt("spi", cfgSdSpiMhz);
  prefs.putInt("pmode", cfgPlaybackMode);
  prefs.putInt("dlen", cfgDmaBufLen);
  prefs.putInt("dcnt", cfgDmaBufCount);
  prefs.putInt("scache", cfgSdCacheBytes);
  prefs.putInt("hroom", cfgHeadroomPct);
  prefs.putBool("slim", cfgSoftLimiter);
  prefs.putBool("apll", cfgUseApll);
  prefs.putInt("acore", cfgAudioCore);
  prefs.putInt("pmaxkb", cfgPreloadMaxKb);
  prefs.putInt("gsens", cfgGlobalSensPct);
  prefs.putInt("gxt", cfgGlobalXtalkPct);
  prefs.putBool("ehits", cfgEmitHits);
  prefs.putInt("adcr", cfgAdcRateHz);
  prefs.putInt("pbck", pinBck);
  prefs.putInt("plck", pinLck);
  prefs.putInt("pdin", pinDin);
  prefs.putInt("pscs", pinSdCs);
  prefs.putInt("psck", pinSdSck);
  prefs.putInt("pmosi", pinSdMosi);
  prefs.putInt("pmiso", pinSdMiso);
  for (int i = 0; i < MAX_PIEZO_CH; i++) {
    String k = "p" + String(i);
    prefs.putBytes(k.c_str(), &pads[i], sizeof(PiezoCfg));
  }
  prefs.putUInt("pcfg_sz", (uint32_t)sizeof(PiezoCfg));
  prefs.end();
  notifyTelemetry("{\"evt\":\"nvs_saved\",\"ok\":true}");
}

void loadSettingsNvs() {
  if (!prefs.begin("espstudio", true)) return;
  cfgVolume = prefs.getInt("vol", cfgVolume);
  cfgSampleRate = prefs.getInt("sr", cfgSampleRate);
  cfgMuted = prefs.getBool("muted", cfgMuted);
  cfgMono = prefs.getBool("mono", cfgMono);
  cfgSdSpiMhz = prefs.getInt("spi", cfgSdSpiMhz);
  cfgPlaybackMode = prefs.getInt("pmode", cfgPlaybackMode);
  cfgDmaBufLen = constrain(prefs.getInt("dlen", cfgDmaBufLen), 32, MAX_DMA_FRAMES);
  cfgDmaBufCount = constrain(prefs.getInt("dcnt", cfgDmaBufCount), 3, 12);
  cfgSdCacheBytes = constrain(prefs.getInt("scache", cfgSdCacheBytes), 512, 8192);
  cfgHeadroomPct = constrain(prefs.getInt("hroom", cfgHeadroomPct), 30, 100);
  cfgSoftLimiter = prefs.getBool("slim", cfgSoftLimiter);
  cfgUseApll = prefs.getBool("apll", cfgUseApll);
  cfgAudioCore = constrain(prefs.getInt("acore", cfgAudioCore), 0, 1);
  cfgPreloadMaxKb = constrain(prefs.getInt("pmaxkb", cfgPreloadMaxKb), 32, 2048);
  cfgGlobalSensPct = prefs.getInt("gsens", cfgGlobalSensPct);
  cfgGlobalXtalkPct = prefs.getInt("gxt", cfgGlobalXtalkPct);
  cfgEmitHits = prefs.getBool("ehits", cfgEmitHits);
  cfgAdcRateHz = prefs.getInt("adcr", cfgAdcRateHz);
  pinBck = prefs.getInt("pbck", pinBck);
  pinLck = prefs.getInt("plck", pinLck);
  pinDin = prefs.getInt("pdin", pinDin);
  pinSdCs = prefs.getInt("pscs", pinSdCs);
  pinSdSck = prefs.getInt("psck", pinSdSck);
  pinSdMosi = prefs.getInt("pmosi", pinSdMosi);
  pinSdMiso = prefs.getInt("pmiso", pinSdMiso);
  if (prefs.getUInt("pcfg_sz", 0) == (uint32_t)sizeof(PiezoCfg)) {
    for (int i = 0; i < MAX_PIEZO_CH; i++) {
      String k = "p" + String(i);
      if (prefs.getBytesLength(k.c_str()) == sizeof(PiezoCfg)) {
        prefs.getBytes(k.c_str(), &pads[i], sizeof(PiezoCfg));
      }
    }
  }
  prefs.end();
}

// ---------------- Voice Management ----------------
void stopChannelVoices(uint8_t chId) {
  if (audioMutex) xSemaphoreTake(audioMutex, portMAX_DELAY);
  for (int i = 0; i < MAX_VOICES; i++) {
    if (voices[i].active && voices[i].chId == chId) {
      voices[i].fadingOut = true;
    }
  }
  if (audioMutex) xSemaphoreGive(audioMutex);
}

const char* pickSampleFile(int idx, uint8_t velocity) {
  PiezoCfg& p = pads[idx];
  if (p.sampleMode == 1) {
    if (velocity < 45 && strlen(p.fileSoft) > 1) return p.fileSoft;
    if (velocity < 90 && strlen(p.fileMid) > 1) return p.fileMid;
    return p.filePrimary;
  } else if (p.sampleMode == 2) {
    uint8_t r = rt[idx].rrIndex++ % 3;
    if (r == 1 && strlen(p.fileMid) > 1) return p.fileMid;
    if (r == 2 && strlen(p.fileSoft) > 1) return p.fileSoft;
    return p.filePrimary;
  }
  return p.filePrimary;
}

bool triggerVoice(int idx, uint8_t velocity, int peakAdc, const char* overridePath = nullptr) {
  PiezoCfg& p = pads[idx];
  if (p.mode == 2 && p.chokeTarget > 0 && !overridePath) {
    stopChannelVoices(p.chokeTarget);
    return true;
  }
  if (p.mode == 3 && !overridePath) {
    rt[idx].toggledOn = !rt[idx].toggledOn;
    if (!rt[idx].toggledOn) { stopChannelVoices(p.id); return true; }
  }
  if (p.mode == 1 && !overridePath) stopChannelVoices(p.id);

  const char* path = overridePath ? overridePath : pickSampleFile(idx, velocity);
  if (cfgEmitHits) {
    String evt = "{\"evt\":\"hit\",\"ch\":" + String(p.id) +
                 ",\"vel\":" + String(velocity) +
                 ",\"peak\":" + String(peakAdc) +
                 ",\"file\":\"" + String(path) + "\"}";
    notifyTelemetry(evt);
  }
  if (!path || strlen(path) < 2) return false;

  float vol = (p.volPct / 100.0f) * (velocity / 127.0f);
  float panNorm = (p.pan + 100) / 200.0f;
  float velTerm = ((velocity - 64) / 63.0f) * p.velToPitch;
  float randCents = (p.randPitchC > 0) ? (float)random(-p.randPitchC, p.randPitchC + 1) : 0.0f;
  float totalSemi = (float)p.pitchSemi + ((float)p.pitchFine + randCents) / 100.0f + velTerm;
  float ratio = constrain(powf(2.0f, totalSemi / 12.0f), 0.25f, 4.0f);

  // 1) Try PSRAM Preload Cache first (zero SD latency!)
  int cIdx = (cfgPlaybackMode != 0) ? findCachedSample(path) : -1;
  if (cIdx >= 0 && sampleCache[cIdx].pcm) {
    if (audioMutex) xSemaphoreTake(audioMutex, portMAX_DELAY);
    int slot = -1;
    for (int i = 0; i < MAX_VOICES; i++) {
      if (!voices[i].active) { slot = i; break; }
    }
    if (slot < 0) slot = 0;
    Voice& vc = voices[slot];
    if (vc.file) vc.file.close();
    vc.active = true;
    vc.fromRam = true;
    vc.fadingOut = false;
    vc.fadeEnv = 1.0f;
    vc.chId = p.id;
    vc.ramPcm = sampleCache[cIdx].pcm;
    vc.ramFrames = sampleCache[cIdx].frames;
    vc.ramIdx = 0;
    vc.numChannels = sampleCache[cIdx].channels;
    vc.pitchRatio = ratio;
    vc.phase = 0.0f;
    vc.curL = 0; vc.curR = 0; vc.nextL = 0; vc.nextR = 0;
    readNextFrame(vc, vc.curL, vc.curR);
    readNextFrame(vc, vc.nextL, vc.nextR);
    vc.gainL = cfgMono ? vol : vol * cosf(panNorm * 1.5708f);
    vc.gainR = cfgMono ? vol : vol * sinf(panNorm * 1.5708f);
    if (audioMutex) xSemaphoreGive(audioMutex);
    return true;
  }

  // 2) Fallback / Direct Stream from Micro SD Card
  if (!sdMounted) return false;
  if (sdMutex) xSemaphoreTake(sdMutex, portMAX_DELAY);
  File f = SD.open(path, FILE_READ);
  if (!f) {
    if (sdMutex) xSemaphoreGive(sdMutex);
    Serial.printf("[WAV] Missing file: %s\n", path);
    return false;
  }
  uint32_t dataStart = 0, dataSize = 0;
  uint8_t ch = 1;
  if (!openWavHeader(f, dataStart, dataSize, ch)) {
    f.close();
    if (sdMutex) xSemaphoreGive(sdMutex);
    Serial.printf("[WAV] Unsupported header: %s\n", path);
    return false;
  }
  if (sdMutex) xSemaphoreGive(sdMutex);

  if (audioMutex) xSemaphoreTake(audioMutex, portMAX_DELAY);
  int slot = -1;
  for (int i = 0; i < MAX_VOICES; i++) {
    if (!voices[i].active) { slot = i; break; }
  }
  if (slot < 0) slot = 0;
  Voice& vc = voices[slot];
  if (vc.file) {
    if (sdMutex && xSemaphoreTake(sdMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      vc.file.close();
      xSemaphoreGive(sdMutex);
    } else {
      vc.file.close();
    }
  }
  vc.active = true;
  vc.fromRam = false;
  vc.fadingOut = false;
  vc.fadeEnv = 1.0f;
  vc.chId = p.id;
  vc.file = f;
  vc.ramPcm = nullptr;
  vc.dataEnd = dataStart + dataSize;
  vc.pos = dataStart;
  vc.numChannels = ch;
  vc.pitchRatio = ratio;
  vc.phase = 0.0f;
  vc.cachePos = 0;
  vc.cacheLen = 0;
  vc.curL = 0; vc.curR = 0; vc.nextL = 0; vc.nextR = 0;
  readNextFrame(vc, vc.curL, vc.curR);
  readNextFrame(vc, vc.nextL, vc.nextR);
  vc.gainL = cfgMono ? vol : vol * cosf(panNorm * 1.5708f);
  vc.gainR = cfgMono ? vol : vol * sinf(panNorm * 1.5708f);
  if (audioMutex) xSemaphoreGive(audioMutex);
  return true;
}

bool readNextFrame(Voice& vc, int16_t& outL, int16_t& outR) {
  if (vc.fromRam) {
    if (!vc.ramPcm || vc.ramIdx >= vc.ramFrames) return false;
    if (vc.numChannels == 2) {
      uint32_t k = vc.ramIdx * 2;
      outL = vc.ramPcm[k];
      outR = vc.ramPcm[k + 1];
    } else {
      outL = vc.ramPcm[vc.ramIdx];
      outR = outL;
    }
    vc.ramIdx++;
    return true;
  }

  if (!vc.streamBuf || vc.streamBufCap < 4) return false;
  int bpf = vc.numChannels * 2;
  if (vc.cachePos + bpf > vc.cacheLen) {
    if (vc.pos >= vc.dataEnd) return false;
    uint32_t remain = vc.dataEnd - vc.pos;
    uint32_t want = min((uint32_t)constrain(cfgSdCacheBytes, 512, (int)vc.streamBufCap), (uint32_t)vc.streamBufCap);
    int toRead = (int)min(want, remain);
    toRead -= (toRead % bpf);
    if (toRead <= 0) return false;
    if (sdMutex && xSemaphoreTake(sdMutex, pdMS_TO_TICKS(15)) == pdTRUE) {
      vc.cacheLen = vc.file.read(vc.streamBuf, toRead);
      xSemaphoreGive(sdMutex);
    } else {
      audioUnderrunCount++;
      outL = 0; outR = 0;
      return true;
    }
    vc.cachePos = 0;
    if (vc.cacheLen < bpf) return false;
  }
  outL = (int16_t)(vc.streamBuf[vc.cachePos] | (vc.streamBuf[vc.cachePos + 1] << 8));
  if (vc.numChannels == 2) {
    outR = (int16_t)(vc.streamBuf[vc.cachePos + 2] | (vc.streamBuf[vc.cachePos + 3] << 8));
  } else {
    outR = outL;
  }
  vc.cachePos += bpf;
  vc.pos += bpf;
  return true;
}

// ---------------- Dedicated FreeRTOS Audio Task ----------------
void audioTaskLoop(void*) {
  while (true) {
    if (audioPaused) {
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }
    int frames = constrain(cfgDmaBufLen, 32, MAX_DMA_FRAMES);
    memset(gMixL, 0, frames * sizeof(int32_t));
    memset(gMixR, 0, frames * sizeof(int32_t));
    uint8_t runningVoices = 0;

    if (audioMutex && xSemaphoreTake(audioMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      for (int v = 0; v < MAX_VOICES; v++) {
        Voice& vc = voices[v];
        if (!vc.active) continue;
        runningVoices++;
        for (int i = 0; i < frames; i++) {
          float sL = vc.curL + (vc.nextL - vc.curL) * vc.phase;
          float sR = vc.curR + (vc.nextR - vc.curR) * vc.phase;
          float fenv = vc.fadeEnv;
          gMixL[i] += (int32_t)(sL * vc.gainL * fenv);
          gMixR[i] += (int32_t)(sR * vc.gainR * fenv);
          if (vc.fadingOut) {
            vc.fadeEnv -= 0.015f;
            if (vc.fadeEnv <= 0.0f) {
              vc.active = false;
              if (!vc.fromRam && vc.file) vc.file.close();
              break;
            }
          }
          vc.phase += vc.pitchRatio;
          while (vc.phase >= 1.0f) {
            vc.phase -= 1.0f;
            vc.curL = vc.nextL;
            vc.curR = vc.nextR;
            if (!readNextFrame(vc, vc.nextL, vc.nextR)) {
              vc.active = false;
              if (!vc.fromRam && vc.file) vc.file.close();
              break;
            }
          }
          if (!vc.active) break;
        }
      }
      xSemaphoreGive(audioMutex);
    }
    activeVoiceCount = runningVoices;

    if (toneRemainFrames > 0) {
      for (int i = 0; i < frames && toneRemainFrames > 0; i++) {
        float t = 1.0f - ((float)toneRemainFrames / (float)toneTotalFrames);
        float freq = toneFreqStart + (toneFreqEnd - toneFreqStart) * t;
        float env = 1.0f;
        if (t < 0.04f) env = t / 0.04f;
        else if (toneFreqEnd < toneFreqStart) env = (1.0f - t) * (1.0f - t);
        else if (t > 0.85f) env = (1.0f - t) / 0.15f;
        int32_t s = (int32_t)(sinf(tonePhase) * 26000.0f * toneAmp * env);
        gMixL[i] += s;
        gMixR[i] += s;
        tonePhase += 6.2831853f * freq / (float)cfgSampleRate;
        if (tonePhase >= 6.2831853f) tonePhase -= 6.2831853f;
        toneRemainFrames--;
      }
    }

    float targetGain = (cfgMuted ? 0.0f : (cfgVolume / 100.0f)) * (cfgHeadroomPct / 100.0f);
    for (int i = 0; i < frames; i++) {
      curVolSmooth += (targetGain - curVolSmooth) * 0.008f;
      gOutBuf[i * 2] = softLimitSample((float)gMixL[i] * curVolSmooth);
      gOutBuf[i * 2 + 1] = softLimitSample((float)gMixR[i] * curVolSmooth);
    }

    size_t byteCount = (size_t)frames * 4;
    size_t written = 0;
    esp_err_t err = i2s_write(I2S_NUM_0, gOutBuf, byteCount, &written, pdMS_TO_TICKS(25));
    if (err != ESP_OK || written < byteCount) {
      audioUnderrunCount++;
    }
  }
}

void startAudioTask() {
  if (audioTaskHandle) {
    vTaskDelete(audioTaskHandle);
    audioTaskHandle = nullptr;
  }
  int safeCore = (portNUM_PROCESSORS > 1) ? constrain(cfgAudioCore, 0, 1) : 0;
  xTaskCreatePinnedToCore(audioTaskLoop, "AudioTask", 6144, nullptr, 5, &audioTaskHandle, safeCore);
}

// ---------------- Piezo ADC Engine ----------------
uint8_t shapeVelocity(int peak, const PiezoCfg& p) {
  if (p.curve == 4) return p.fixedVel;
  float scaled = (peak - p.threshold) * p.gain * (cfgGlobalSensPct / 100.0f);
  float span = max(100.0f, (float)(p.maxLevel - p.threshold));
  float n = constrain(scaled / span, 0.01f, 1.0f);
  float s = n;
  if (p.curve == 1) s = log10f(1.0f + n * 9.0f);
  else if (p.curve == 2) s = n * n;
  else if (p.curve == 3) s = n * n * (3.0f - 2.0f * n);
  return (uint8_t)constrain((int)(s * 127.0f), 1, 127);
}

void calibratePiezo() {
  for (int i = 0; i < MAX_PIEZO_CH; i++) {
    if (!pads[i].enabled) continue;
    long sum = 0;
    for (int s = 0; s < 64; s++) {
      sum += analogRead(pads[i].gpio);
      delayMicroseconds(200);
    }
    rt[i].baseline = pads[i].autoZero ? (int)(sum / 64) : 0;
  }
  notifyTelemetry("{\"evt\":\"calibrated\",\"ok\":true}");
}

void scanPiezoPads() {
  uint32_t now = millis();
  int activeGroupPeak[5] = {0, 0, 0, 0, 0};
  int activeGroupIdx[5] = {-1, -1, -1, -1, -1};

  for (int i = 0; i < MAX_PIEZO_CH; i++) {
    PiezoCfg& p = pads[i];
    if (!p.enabled) continue;
    if (now < rt[i].maskUntilMs) continue;

    int raw = analogRead(p.gpio);
    int delta = p.invert ? (rt[i].baseline - raw) : (raw - rt[i].baseline);
    if (delta < 0) delta = -delta;
    if (delta <= p.noiseFloor) delta = 0;

    if (!rt[i].scanning) {
      if (delta >= p.threshold) {
        rt[i].scanning = true;
        rt[i].scanStartMs = now;
        rt[i].peak = delta;
      }
    } else {
      if (delta > rt[i].peak) rt[i].peak = delta;
      if (now - rt[i].scanStartMs >= p.scanMs) {
        rt[i].scanning = false;
        rt[i].maskUntilMs = now + p.maskMs;
        if (p.xtalkGroup >= 1 && p.xtalkGroup <= 4) {
          if (rt[i].peak > activeGroupPeak[p.xtalkGroup]) {
            activeGroupPeak[p.xtalkGroup] = rt[i].peak;
            activeGroupIdx[p.xtalkGroup] = i;
          }
        } else {
          uint8_t vel = shapeVelocity(rt[i].peak, p);
          triggerVoice(i, vel, rt[i].peak);
        }
      }
    }
  }

  for (int g = 1; g <= 4; g++) {
    int winner = activeGroupIdx[g];
    if (winner < 0) continue;
    PiezoCfg& wp = pads[winner];
    uint8_t vel = shapeVelocity(rt[winner].peak, wp);
    triggerVoice(winner, vel, rt[winner].peak);
    float rejectRatio = max((float)wp.xtalkPct, (float)cfgGlobalXtalkPct) / 100.0f;
    int suppressBelow = (int)(rt[winner].peak * rejectRatio);
    for (int i = 0; i < MAX_PIEZO_CH; i++) {
      if (i != winner && pads[i].xtalkGroup == g && rt[i].peak < suppressBelow) {
        rt[i].scanning = false;
        rt[i].maskUntilMs = now + pads[i].maskMs;
      }
    }
  }
}

void applyChannelJson(JsonObject o) {
  int idx = (o["id"] | 1) - 1;
  if (idx < 0 || idx >= MAX_PIEZO_CH) return;
  PiezoCfg& p = pads[idx];
  p.enabled = o["en"] | p.enabled;
  p.gpio = o["gpio"] | p.gpio;
  p.threshold = o["th"] | p.threshold;
  p.maxLevel = o["max"] | p.maxLevel;
  p.gain = o["gain"] | p.gain;
  p.curve = o["curve"] | p.curve;
  p.fixedVel = o["fvel"] | p.fixedVel;
  p.scanMs = o["scan"] | p.scanMs;
  p.maskMs = o["mask"] | p.maskMs;
  p.retriggerMs = o["ret"] | p.retriggerMs;
  p.xtalkGroup = o["xg"] | p.xtalkGroup;
  p.xtalkPct = o["xp"] | p.xtalkPct;
  p.noiseFloor = o["nf"] | p.noiseFloor;
  p.autoZero = o["az"] | p.autoZero;
  p.invert = o["inv"] | p.invert;
  p.mode = o["mode"] | p.mode;
  p.sampleMode = o["smode"] | p.sampleMode;
  p.chokeTarget = o["choke"] | p.chokeTarget;
  p.volPct = o["vol"] | p.volPct;
  p.pan = o["pan"] | p.pan;
  p.midiNote = o["midi"] | p.midiNote;
  p.pitchSemi = o["pitch"] | p.pitchSemi;
  p.pitchFine = o["fine"] | p.pitchFine;
  p.velToPitch = o["v2p"] | p.velToPitch;
  p.randPitchC = o["prand"] | p.randPitchC;
  if (o["f1"].is<const char*>()) strlcpy(p.filePrimary, o["f1"], sizeof(p.filePrimary));
  if (o["f2"].is<const char*>()) strlcpy(p.fileMid, o["f2"], sizeof(p.fileMid));
  if (o["f3"].is<const char*>()) strlcpy(p.fileSoft, o["f3"], sizeof(p.fileSoft));
}

void sendStatusTelemetry() {
  StaticJsonDocument<640> doc;
  doc["evt"] = "status";
  doc["chip"] = "S3 N16R8";
  doc["fw"] = "2.2.0-rt-audio";
  doc["free_heap_kb"] = ESP.getFreeHeap() / 1024;
  doc["free_psram_kb"] = ESP.getFreePsram() / 1024;
  doc["sd_mounted"] = sdMounted;
  doc["sd_total_mb"] = sdMounted ? (SD.totalBytes() / (1024 * 1024)) : 0;
  doc["sd_used_mb"] = sdMounted ? (SD.usedBytes() / (1024 * 1024)) : 0;
  doc["piezo_channels"] = MAX_PIEZO_CH;
  doc["vol"] = cfgVolume;
  doc["muted"] = cfgMuted;
  doc["xrun"] = audioUnderrunCount;
  doc["voices"] = activeVoiceCount;
  doc["mode"] = cfgPlaybackMode;
  doc["dma_len"] = cfgDmaBufLen;
  doc["dma_cnt"] = cfgDmaBufCount;
  doc["sd_cache"] = cfgSdCacheBytes;
  doc["cached_files"] = psramCachedCount;
  doc["cache_kb"] = psramCachedBytes / 1024;
  doc["rssi"] = WiFi.RSSI();
  doc["ip"] = WiFi.localIP().toString();
  String out; serializeJson(doc, out);
  notifyTelemetry(out);
}

void applyAudioJson(JsonObject a) {
  int oldSr = cfgSampleRate;
  int oldDmaLen = cfgDmaBufLen;
  int oldDmaCnt = cfgDmaBufCount;
  bool oldApll = cfgUseApll;
  int oldSpi = cfgSdSpiMhz;
  int oldCore = cfgAudioCore;

  cfgVolume = constrain((int)(a["volume"] | cfgVolume), 0, 100);
  cfgSampleRate = constrain((int)(a["sample_rate"] | cfgSampleRate), 16000, 96000);
  cfgMuted = a["muted"] | cfgMuted;
  cfgMono = a["mono"] | cfgMono;
  cfgSdSpiMhz = constrain((int)(a["sd_spi_mhz"] | cfgSdSpiMhz), 4, 40);
  cfgPlaybackMode = constrain((int)(a["playback_mode"] | cfgPlaybackMode), 0, 2);
  cfgDmaBufLen = constrain((int)(a["dma_buf_len"] | cfgDmaBufLen), 32, MAX_DMA_FRAMES);
  cfgDmaBufCount = constrain((int)(a["dma_buf_count"] | cfgDmaBufCount), 3, 12);
  cfgSdCacheBytes = constrain((int)(a["sd_cache"] | cfgSdCacheBytes), 512, 8192);
  cfgHeadroomPct = constrain((int)(a["headroom_pct"] | cfgHeadroomPct), 30, 100);
  cfgSoftLimiter = a["soft_limiter"] | cfgSoftLimiter;
  cfgUseApll = a["use_apll"] | cfgUseApll;
  cfgAudioCore = constrain((int)(a["audio_core"] | cfgAudioCore), 0, 1);
  cfgPreloadMaxKb = constrain((int)(a["preload_max_kb"] | cfgPreloadMaxKb), 32, 2048);

  if (cfgSdSpiMhz != oldSpi) initSdCard();
  if (cfgSampleRate != oldSr || cfgDmaBufLen != oldDmaLen || cfgDmaBufCount != oldDmaCnt || cfgUseApll != oldApll) {
    initI2S();
  }
  if (cfgAudioCore != oldCore && audioTaskHandle) startAudioTask();
}

// ---------------- JSON Command Handler (BLE + Wi-Fi + Serial) ----------------
void handleJsonCommand(const String& payload) {
  DynamicJsonDocument doc(6144);
  if (deserializeJson(doc, payload)) {
    notifyTelemetry("{\"evt\":\"json_err\"}");
    return;
  }
  String cmd = doc["cmd"] | "";

  if (cmd == "calibrate") { calibratePiezo(); return; }
  if (cmd == "save_nvs") { saveSettingsNvs(); return; }
  if (cmd == "get_status" || cmd == "status") { sendStatusTelemetry(); return; }
  if (cmd == "preload_cache") { rebuildPsramCache(); return; }
  if (cmd == "reset_xrun") { audioUnderrunCount = 0; sendStatusTelemetry(); return; }
  if (cmd == "apply_audio" || cmd == "reinit_audio") {
    initSdCard();
    initI2S();
    startAudioTask();
    audioUnderrunCount = 0;
    notifyTelemetry("{\"evt\":\"audio_applied\",\"dma_len\":" + String(cfgDmaBufLen) + ",\"dma_cnt\":" + String(cfgDmaBufCount) + "}");
    sendStatusTelemetry();
    return;
  }
  if (cmd == "sd_list") {
    DynamicJsonDocument resp(2048);
    resp["evt"] = "sd_files";
    JsonArray arr = resp.createNestedArray("files");
    if (sdMounted) {
      if (sdMutex) xSemaphoreTake(sdMutex, portMAX_DELAY);
      File root = SD.open("/");
      if (root) {
        File f = root.openNextFile();
        int count = 0;
        while (f && count < 24) {
          if (!f.isDirectory()) {
            JsonObject o = arr.createNestedObject();
            String n = String(f.name());
            o["name"] = n;
            o["path"] = n.startsWith("/") ? n : ("/" + n);
            o["size"] = (uint32_t)f.size();
            count++;
          }
          f = root.openNextFile();
        }
        root.close();
      }
      if (sdMutex) xSemaphoreGive(sdMutex);
    }
    String out; serializeJson(resp, out);
    notifyTelemetry(out);
    return;
  }
  if (cmd == "tone_test") {
    String kind = doc["type"] | "beep";
    float freq = doc["freq"] | (kind == "kick" ? 155.0f : 660.0f);
    float freqEnd = doc["freq_end"] | (kind == "kick" ? 45.0f : freq);
    int ms = doc["ms"] | (kind == "kick" ? 260 : 220);
    triggerTestTone(freq, freqEnd, ms, kind == "kick" ? 0.65f : 0.45f);
    notifyTelemetry("{\"evt\":\"tone_ok\",\"type\":\"" + kind + "\"}");
    return;
  }
  if (cmd == "set_ch") {
    applyChannelJson(doc.as<JsonObject>());
    int id = doc["id"] | 1;
    notifyTelemetry("{\"evt\":\"ch_updated\",\"id\":" + String(id) + "}");
    return;
  }
  if (cmd == "set_audio") {
    applyAudioJson(doc.as<JsonObject>());
    notifyTelemetry("{\"evt\":\"audio_updated\",\"vol\":" + String(cfgVolume) + ",\"dma_len\":" + String(cfgDmaBufLen) + ",\"dma_cnt\":" + String(cfgDmaBufCount) + "}");
    return;
  }
  if (cmd == "set_piezo_global") {
    cfgGlobalSensPct = doc["sens_pct"] | cfgGlobalSensPct;
    cfgGlobalXtalkPct = doc["xtalk_pct"] | cfgGlobalXtalkPct;
    cfgEmitHits = doc["emit_hits"] | cfgEmitHits;
    cfgAdcRateHz = doc["adc_rate_hz"] | cfgAdcRateHz;
    notifyTelemetry("{\"evt\":\"global_updated\"}");
    return;
  }
  if (cmd == "test_hit") {
    int ch = (doc["ch"] | 1) - 1;
    uint8_t vel = constrain((int)(doc["vel"] | 110), 1, 127);
    if (ch >= 0 && ch < MAX_PIEZO_CH) {
      bool ok = triggerVoice(ch, vel, (int)(vel * 25));
      if (!ok) {
        PiezoCfg& p = pads[ch];
        float baseF = 220.0f * powf(2.0f, (p.pitchSemi + ch * 2) / 12.0f);
        float amp = 0.2f + (vel / 127.0f) * 0.5f * (p.volPct / 100.0f);
        triggerTestTone(baseF, baseF * 0.6f, 140, amp);
        notifyTelemetry("{\"evt\":\"wav_missing\",\"ch\":" + String(ch + 1) + ",\"sd\":" + String(sdMounted ? "true" : "false") + "}");
      }
    }
    return;
  }
  if (cmd == "play") {
    const char* f = doc["value"] | "";
    if (strlen(f)) {
      if (!triggerVoice(0, 115, 2800, f)) {
        notifyTelemetry("{\"evt\":\"wav_missing\",\"file\":\"" + String(f) + "\",\"sd\":" + String(sdMounted ? "true" : "false") + "}");
      }
    } else {
      triggerTestTone(523.25f, 783.99f, 200, 0.45f);
      notifyTelemetry("{\"evt\":\"tone_ok\",\"type\":\"play_ping\"}");
    }
    return;
  }
  if (cmd == "stop" || cmd == "pause") {
    toneRemainFrames = 0;
    if (audioMutex) xSemaphoreTake(audioMutex, portMAX_DELAY);
    for (int i = 0; i < MAX_VOICES; i++) voices[i].fadingOut = true;
    if (audioMutex) xSemaphoreGive(audioMutex);
    return;
  }
  if (cmd == "mute") { cfgMuted = !cfgMuted; sendStatusTelemetry(); return; }
  if (cmd == "reboot") { delay(150); ESP.restart(); return; }

  if (doc.containsKey("audio")) applyAudioJson(doc["audio"].as<JsonObject>());
  if (doc.containsKey("piezo_global")) {
    JsonObject g = doc["piezo_global"];
    cfgGlobalSensPct = g["sens_pct"] | cfgGlobalSensPct;
    cfgGlobalXtalkPct = g["xtalk_pct"] | cfgGlobalXtalkPct;
    cfgEmitHits = g["emit_hits"] | cfgEmitHits;
    cfgAdcRateHz = g["adc_rate_hz"] | cfgAdcRateHz;
  }
  if (doc.containsKey("piezo_channels")) {
    JsonArray arr = doc["piezo_channels"].as<JsonArray>();
    for (JsonObject o : arr) applyChannelJson(o);
  }
  if (doc.containsKey("pins")) {
    JsonObject pn = doc["pins"];
    pinBck = pn["bck"] | pinBck; pinLck = pn["lck"] | pinLck; pinDin = pn["din"] | pinDin;
    pinSdCs = pn["sd_cs"] | pinSdCs; pinSdSck = pn["sd_sck"] | pinSdSck;
    pinSdMosi = pn["sd_mosi"] | pinSdMosi; pinSdMiso = pn["sd_miso"] | pinSdMiso;
    initI2S();
    initSdCard();
  }
  notifyTelemetry("{\"evt\":\"config_saved\",\"ok\":true}");
}

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override { bleClientConnected = true; }
  void onDisconnect(BLEServer* s) override {
    bleClientConnected = false;
    bleRxBuffer = "";
    s->getAdvertising()->start();
  }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* ch) override {
    const char* data = ch->getValue().c_str();
    size_t len = strlen(data);
    for (size_t i = 0; i < len; i++) {
      char c = data[i];
      if (c == '\n') {
        bleRxBuffer.trim();
        if (bleRxBuffer.length() > 0 && bleMutex) {
          if (xSemaphoreTake(bleMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
            if (bleCmdQueue.size() < 16) bleCmdQueue.push_back(bleRxBuffer);
            xSemaphoreGive(bleMutex);
          }
        }
        bleRxBuffer = "";
      } else if (c != '\r') {
        if (bleRxBuffer.length() < 6144) bleRxBuffer += c;
        else bleRxBuffer = "";
      }
    }
  }
};

void setupWebServer() {
  server.on("/api/status", HTTP_GET, []() {
    StaticJsonDocument<640> doc;
    doc["chip"] = "S3 N16R8";
    doc["fw"] = "2.2.0-rt-audio";
    doc["free_heap_kb"] = ESP.getFreeHeap() / 1024;
    doc["free_psram_kb"] = ESP.getFreePsram() / 1024;
    doc["sd_mounted"] = sdMounted;
    doc["sd_total_mb"] = sdMounted ? (SD.totalBytes() / (1024 * 1024)) : 0;
    doc["sd_used_mb"] = sdMounted ? (SD.usedBytes() / (1024 * 1024)) : 0;
    doc["piezo_channels"] = MAX_PIEZO_CH;
    doc["xrun"] = audioUnderrunCount;
    doc["voices"] = activeVoiceCount;
    doc["mode"] = cfgPlaybackMode;
    doc["dma_len"] = cfgDmaBufLen;
    doc["dma_cnt"] = cfgDmaBufCount;
    doc["sd_cache"] = cfgSdCacheBytes;
    doc["cached_files"] = psramCachedCount;
    doc["cache_kb"] = psramCachedBytes / 1024;
    doc["rssi"] = WiFi.RSSI();
    doc["ip"] = WiFi.localIP().toString();
    String out; serializeJson(doc, out);
    server.send(200, "application/json", out);
  });

  server.on("/api/config", HTTP_POST, []() {
    handleJsonCommand(server.arg("plain"));
    server.send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/api/audio/control", HTTP_POST, []() {
    handleJsonCommand(server.arg("plain"));
    server.send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/api/sd/files", HTTP_GET, []() {
    DynamicJsonDocument doc(2048);
    JsonArray arr = doc.to<JsonArray>();
    if (sdMounted) {
      if (sdMutex) xSemaphoreTake(sdMutex, portMAX_DELAY);
      File root = SD.open("/");
      if (root) {
        File f = root.openNextFile();
        while (f) {
          if (!f.isDirectory()) {
            JsonObject o = arr.createNestedObject();
            o["name"] = String(f.name());
            o["path"] = "/" + String(f.name());
            o["size"] = (uint32_t)f.size();
          }
          f = root.openNextFile();
        }
        root.close();
      }
      if (sdMutex) xSemaphoreGive(sdMutex);
    }
    String out; serializeJson(arr, out);
    server.send(200, "application/json", out);
  });

  server.on("/update", HTTP_POST, []() {
    server.send(200, "text/plain", Update.hasError() ? "FAIL" : "OK");
    delay(250);
    ESP.restart();
  }, []() {
    HTTPUpload& upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) { audioPaused = true; Update.begin(UPDATE_SIZE_UNKNOWN); }
    else if (upload.status == UPLOAD_FILE_WRITE) Update.write(upload.buf, upload.currentSize);
    else if (upload.status == UPLOAD_FILE_END) Update.end(true);
  });

  server.begin();
}

void setup() {
  Serial.begin(115200);
  randomSeed(esp_random());
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  audioMutex = xSemaphoreCreateMutex();
  sdMutex = xSemaphoreCreateMutex();

  loadSettingsNvs();
  allocateVoiceBuffers();

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(cfgApSsid.c_str(), cfgApPass.c_str());
  if (cfgWifiSsid.length() > 0) WiFi.begin(cfgWifiSsid.c_str(), cfgWifiPass.c_str());

  initSdCard();
  if (cfgPlaybackMode != 0 && psramFound()) rebuildPsramCache();
  initI2S();
  startAudioTask();

  calibratePiezo();
  setupWebServer();
  bleMutex = xSemaphoreCreateMutex();
  BLEDevice::init(cfgBleName.c_str());
  BLEServer* pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());
  BLEService* pService = pServer->createService(SERVICE_UUID);
  pTxChar = pService->createCharacteristic(CHAR_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pTxChar->addDescriptor(new BLE2902());
  BLECharacteristic* pRxChar = pService->createCharacteristic(
    CHAR_RX_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  pRxChar->setCallbacks(new RxCallbacks());
  pService->start();
  pServer->getAdvertising()->start();
  Serial.println("[BLE] Advertising as " + cfgBleName);
  Serial.printf("[READY] v2.2 %d Piezo pads | Mode=%d | DMA=%dx%d | PSRAM cache=%d (%luKB)\n",
    MAX_PIEZO_CH, cfgPlaybackMode, cfgDmaBufCount, cfgDmaBufLen, psramCachedCount, (unsigned long)(psramCachedBytes / 1024));
}

void loop() {
  scanPiezoPads();
  server.handleClient();
  if (bleMutex && !bleCmdQueue.empty()) {
    String cmdLine = "";
    if (xSemaphoreTake(bleMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      if (!bleCmdQueue.empty()) {
        cmdLine = bleCmdQueue.front();
        bleCmdQueue.erase(bleCmdQueue.begin());
      }
      xSemaphoreGive(bleMutex);
    }
    if (cmdLine.length() > 0) handleJsonCommand(cmdLine);
  }
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.startsWith("{")) handleJsonCommand(line);
  }
}
