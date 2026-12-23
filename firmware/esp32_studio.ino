/*
 * ESP32 Studio — Piezo Multi-Pad Audio Trigger Firmware
 * Target Board : ESP32-S3 N16R8 (16MB / 8MB OPI)
 * Flash / PSRAM: 16MB / 8MB OPI PSRAM
 * Piezo Inputs : 4 / 20 max ADC pins on S3 N16R8
 *                SAFETY: Put 1M ohm pull-down resistor + 3.3V Zener/BAT54S clamp on EVERY piezo pin!
 * Audio DAC    : PCM5102A (I2S: BCK=38, LCK=39, DIN=40)
 *                Wire SCK->GND, FMT->GND, FLT->GND, DEMP->GND, XSMT->3.3V
 * Micro SD 6Pin: SPI CS=41, SCK=42, MOSI=47, MISO=48
 * Format WAV   : 16-bit PCM Mono/Stereo @ 44100Hz on FAT32 Micro SD
 * Libraries    : ArduinoJson (v6/v7), ESP32 Board Core 3.x
 * Export BIN   : Arduino IDE -> Sketch -> Export Compiled Binary -> Flash via ESP32 Studio APK!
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
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

#define MAX_PIEZO_CH      4
#define MAX_VOICES        8
#define USE_PSRAM_CACHE   1
#define I2S_DMA_FRAMES    128

// Pin Mapping (S3 N16R8)
int pinBck    = 38;
int pinLck    = 39;
int pinDin    = 40;
int pinSdCs   = 41;
int pinSdSck  = 42;
int pinSdMosi = 47;
int pinSdMiso = 48;

// Audio & Global Piezo Settings
int cfgVolume         = 72;
int cfgSampleRate     = 44100;
int cfgBitDepth       = 16;
int cfgBassDb         = 2;
int cfgMidDb          = 0;
int cfgTrebleDb       = 1;
bool cfgMuted         = false;
bool cfgMono          = false;
int cfgSdSpiMhz       = 20;
int cfgGlobalSensPct  = 100;
int cfgGlobalXtalkPct = 89;
bool cfgEmitHits      = true;
int cfgAdcRateHz      = 11500;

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

// Polyphonic Voice Mixer (PCM 16-bit WAV + Linear Pitch Resampler)
struct Voice {
  bool active;
  uint8_t chId;
  File file;
  uint32_t dataEnd;
  uint32_t pos;
  float gainL;
  float gainR;
  uint8_t numChannels;
  float pitchRatio;
  float phase;
  int16_t curL, curR;
  int16_t nextL, nextR;
  uint8_t cache[256];
  uint16_t cachePos;
  uint16_t cacheLen;
};

Voice voices[MAX_VOICES];
bool readNextFrame(Voice& vc, int16_t& outL, int16_t& outR);
bool sdMounted = false;
Preferences prefs;
WebServer server(80);
#define SERVICE_UUID  "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_RX_UUID  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_TX_UUID  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
BLECharacteristic* pTxChar = nullptr;
bool bleClientConnected = false;
void notifyTelemetry(const String& jsonLine) {
  Serial.println(jsonLine);
  if (pTxChar && bleClientConnected) {
    String msg = jsonLine + "\n";
    pTxChar->setValue(msg.c_str());
    pTxChar->notify();
  }
}

// ---------------- I2S PCM5102A ----------------
void initI2S() {
  i2s_driver_uninstall(I2S_NUM_0);
  i2s_config_t cfg = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
    .sample_rate = (uint32_t)cfgSampleRate,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 6,
    .dma_buf_len = I2S_DMA_FRAMES,
    .use_apll = false,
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
  Serial.printf("[I2S] PCM5102A @ %dHz (BCK=%d LCK=%d DIN=%d)\n", cfgSampleRate, pinBck, pinLck, pinDin);
}

void initSdCard() {
  SPI.end();
  SPI.begin(pinSdSck, pinSdMiso, pinSdMosi, pinSdCs);
  sdMounted = SD.begin(pinSdCs, SPI, cfgSdSpiMhz * 1000000UL);
  Serial.println(sdMounted ? "[SD] Mounted OK" : "[SD] Mount FAILED — check 6-pin wiring & FAT32");
}

// ---------------- WAV Header Parser & Polyphonic Playback ----------------
bool openWavHeader(File& f, uint32_t& dataStart, uint32_t& dataSize, uint8_t& channels) {
  uint8_t hdr[44];
  if (f.read(hdr, 44) < 44) return false;
  if (memcmp(hdr, "RIFF", 4) != 0 || memcmp(hdr + 8, "WAVE", 4) != 0) return false;
  channels = hdr[22];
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

void stopChannelVoices(uint8_t chId) {
  for (int i = 0; i < MAX_VOICES; i++) {
    if (voices[i].active && voices[i].chId == chId) {
      voices[i].active = false;
      if (voices[i].file) voices[i].file.close();
    }
  }
}

const char* pickSampleFile(int idx, uint8_t velocity) {
  PiezoCfg& p = pads[idx];
  if (p.sampleMode == 1) { // Velocity 3-Layer
    if (velocity < 45 && strlen(p.fileSoft) > 1) return p.fileSoft;
    if (velocity < 90 && strlen(p.fileMid) > 1) return p.fileMid;
    return p.filePrimary;
  } else if (p.sampleMode == 2) { // Round-Robin
    uint8_t r = rt[idx].rrIndex++ % 3;
    if (r == 1 && strlen(p.fileMid) > 1) return p.fileMid;
    if (r == 2 && strlen(p.fileSoft) > 1) return p.fileSoft;
    return p.filePrimary;
  }
  return p.filePrimary;
}

void triggerVoice(int idx, uint8_t velocity, int peakAdc) {
  PiezoCfg& p = pads[idx];
  if (p.mode == 2 && p.chokeTarget > 0) { // Choke/Cut another channel
    stopChannelVoices(p.chokeTarget);
    return;
  }
  if (p.mode == 3) { // Toggle
    rt[idx].toggledOn = !rt[idx].toggledOn;
    if (!rt[idx].toggledOn) { stopChannelVoices(p.id); return; }
  }
  if (p.mode == 1) stopChannelVoices(p.id); // Retrigger cuts previous hit on same pad

  const char* path = pickSampleFile(idx, velocity);
  if (cfgEmitHits) {
    String evt = "{\"evt\":\"hit\",\"ch\":" + String(p.id) +
                 ",\"vel\":" + String(velocity) +
                 ",\"peak\":" + String(peakAdc) +
                 ",\"file\":\"" + String(path) + "\"}";
    notifyTelemetry(evt);
  }
  if (!sdMounted || !path || strlen(path) < 2) return;

  int slot = -1;
  for (int i = 0; i < MAX_VOICES; i++) {
    if (!voices[i].active) { slot = i; break; }
  }
  if (slot < 0) slot = 0; // Steal oldest voice slot
  if (voices[slot].file) voices[slot].file.close();

  File f = SD.open(path, FILE_READ);
  if (!f) {
    Serial.printf("[WAV] Missing file: %s\n", path);
    return;
  }
  uint32_t dataStart = 0, dataSize = 0;
  uint8_t ch = 1;
  if (!openWavHeader(f, dataStart, dataSize, ch)) {
    f.close();
    Serial.printf("[WAV] Unsupported header: %s\n", path);
    return;
  }
  float vol = (cfgMuted ? 0.0f : (cfgVolume / 100.0f)) * (p.volPct / 100.0f) * (velocity / 127.0f);
  float panNorm = (p.pan + 100) / 200.0f; // 0=L, 0.5=C, 1=R
  float velTerm = ((velocity - 64) / 63.0f) * p.velToPitch;
  float randCents = (p.randPitchC > 0) ? (float)random(-p.randPitchC, p.randPitchC + 1) : 0.0f;
  float totalSemi = (float)p.pitchSemi + ((float)p.pitchFine + randCents) / 100.0f + velTerm;
  float ratio = constrain(powf(2.0f, totalSemi / 12.0f), 0.25f, 4.0f);

  Voice& vc = voices[slot];
  vc.active = true;
  vc.chId = p.id;
  vc.file = f;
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
}

bool readNextFrame(Voice& vc, int16_t& outL, int16_t& outR) {
  int bpf = vc.numChannels * 2;
  if (vc.cachePos + bpf > vc.cacheLen) {
    if (vc.pos >= vc.dataEnd) return false;
    uint32_t remain = vc.dataEnd - vc.pos;
    int toRead = min((uint32_t)sizeof(vc.cache), remain);
    toRead -= (toRead % bpf);
    if (toRead <= 0) return false;
    vc.cacheLen = vc.file.read(vc.cache, toRead);
    vc.cachePos = 0;
    if (vc.cacheLen < bpf) return false;
  }
  outL = (int16_t)(vc.cache[vc.cachePos] | (vc.cache[vc.cachePos + 1] << 8));
  if (vc.numChannels == 2) {
    outR = (int16_t)(vc.cache[vc.cachePos + 2] | (vc.cache[vc.cachePos + 3] << 8));
  } else {
    outR = outL;
  }
  vc.cachePos += bpf;
  vc.pos += bpf;
  return true;
}

void mixAudioTick() {
  int32_t mixL[I2S_DMA_FRAMES];
  int32_t mixR[I2S_DMA_FRAMES];
  int16_t outBuf[I2S_DMA_FRAMES * 2];
  memset(mixL, 0, sizeof(mixL));
  memset(mixR, 0, sizeof(mixR));

  bool anyActive = false;

  for (int v = 0; v < MAX_VOICES; v++) {
    Voice& vc = voices[v];
    if (!vc.active) continue;
    anyActive = true;
    for (int i = 0; i < I2S_DMA_FRAMES; i++) {
      float sL = vc.curL + (vc.nextL - vc.curL) * vc.phase;
      float sR = vc.curR + (vc.nextR - vc.curR) * vc.phase;
      mixL[i] += (int32_t)(sL * vc.gainL);
      mixR[i] += (int32_t)(sR * vc.gainR);
      vc.phase += vc.pitchRatio;
      while (vc.phase >= 1.0f) {
        vc.phase -= 1.0f;
        vc.curL = vc.nextL;
        vc.curR = vc.nextR;
        if (!readNextFrame(vc, vc.nextL, vc.nextR)) {
          vc.active = false;
          vc.file.close();
          break;
        }
      }
      if (!vc.active) break;
    }
  }

  for (int i = 0; i < I2S_DMA_FRAMES; i++) {
    int32_t l = mixL[i];
    int32_t r = mixR[i];
    if (l > 32767) l = 32767; else if (l < -32768) l = -32768;
    if (r > 32767) r = 32767; else if (r < -32768) r = -32768;
    outBuf[i * 2] = anyActive ? (int16_t)l : 0;
    outBuf[i * 2 + 1] = anyActive ? (int16_t)r : 0;
  }
  size_t written = 0;
  i2s_write(I2S_NUM_0, outBuf, sizeof(outBuf), &written, 0);
}

// ---------------- Piezo ADC Engine ----------------
uint8_t shapeVelocity(int peak, const PiezoCfg& p) {
  if (p.curve == 4) return p.fixedVel;
  float scaled = (peak - p.threshold) * p.gain * (cfgGlobalSensPct / 100.0f);
  float span = max(100.0f, (float)(p.maxLevel - p.threshold));
  float n = constrain(scaled / span, 0.01f, 1.0f);
  float s = n;
  if (p.curve == 1) s = log10f(1.0f + n * 9.0f);            // Log
  else if (p.curve == 2) s = n * n;                          // Exp
  else if (p.curve == 3) s = n * n * (3.0f - 2.0f * n);      // S-Curve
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

  // Crosstalk rejection within each group
  for (int g = 1; g <= 4; g++) {
    int winner = activeGroupIdx[g];
    if (winner < 0) continue;
    PiezoCfg& wp = pads[winner];
    uint8_t vel = shapeVelocity(rt[winner].peak, wp);
    triggerVoice(winner, vel, rt[winner].peak);
    // Any other pad in same group that's below reject% stays suppressed automatically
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

// ---------------- JSON Command Handler (BLE + Wi-Fi + Serial) ----------------
void handleJsonCommand(const String& payload) {
  DynamicJsonDocument doc(4096);
  if (deserializeJson(doc, payload)) return;
  String cmd = doc["cmd"] | "";

  if (cmd == "calibrate") { calibratePiezo(); return; }
  if (cmd == "test_hit") {
    int ch = (doc["ch"] | 1) - 1;
    uint8_t vel = constrain((int)(doc["vel"] | 110), 1, 127);
    if (ch >= 0 && ch < MAX_PIEZO_CH) triggerVoice(ch, vel, (int)(vel * 25));
    return;
  }
  if (cmd == "play") {
    const char* f = doc["value"] | "";
    if (strlen(f)) {
      int old = 0;
      strlcpy(pads[0].filePrimary, f, sizeof(pads[0].filePrimary));
      triggerVoice(old, 115, 2800);
    }
    return;
  }
  if (cmd == "stop" || cmd == "pause") {
    for (int i = 0; i < MAX_VOICES; i++) { voices[i].active = false; if (voices[i].file) voices[i].file.close(); }
    return;
  }
  if (cmd == "mute") { cfgMuted = !cfgMuted; return; }
  if (cmd == "reboot") { delay(150); ESP.restart(); return; }

  if (doc.containsKey("audio")) {
    JsonObject a = doc["audio"];
    cfgVolume = a["volume"] | cfgVolume;
    cfgSampleRate = a["sample_rate"] | cfgSampleRate;
    cfgMuted = a["muted"] | cfgMuted;
    cfgMono = a["mono"] | cfgMono;
    cfgSdSpiMhz = a["sd_spi_mhz"] | cfgSdSpiMhz;
  }
  if (doc.containsKey("piezo_global")) {
    JsonObject g = doc["piezo_global"];
    cfgGlobalSensPct = g["sens_pct"] | cfgGlobalSensPct;
    cfgGlobalXtalkPct = g["xtalk_pct"] | cfgGlobalXtalkPct;
    cfgEmitHits = g["emit_hits"] | cfgEmitHits;
    cfgAdcRateHz = g["adc_rate_hz"] | cfgAdcRateHz;
  }
  if (doc.containsKey("piezo_channels")) {
    JsonArray arr = doc["piezo_channels"].as<JsonArray>();
    for (JsonObject o : arr) {
      int idx = (o["id"] | 1) - 1;
      if (idx < 0 || idx >= MAX_PIEZO_CH) continue;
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
    s->getAdvertising()->start();
  }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* ch) override {
    String rx = String(ch->getValue().c_str());
    rx.trim();
    if (rx.length() == 0) return;
    handleJsonCommand(rx);
  }
};

void setupWebServer() {
  server.on("/api/status", HTTP_GET, []() {
    StaticJsonDocument<512> doc;
    doc["chip"] = "S3 N16R8";
    doc["fw"] = "2.0.0-piezo";
    doc["free_heap_kb"] = ESP.getFreeHeap() / 1024;
    doc["free_psram_kb"] = ESP.getFreePsram() / 1024;
    doc["sd_mounted"] = sdMounted;
    doc["sd_total_mb"] = sdMounted ? (SD.totalBytes() / (1024 * 1024)) : 0;
    doc["sd_used_mb"] = sdMounted ? (SD.usedBytes() / (1024 * 1024)) : 0;
    doc["piezo_channels"] = MAX_PIEZO_CH;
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
      File root = SD.open("/");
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
    if (upload.status == UPLOAD_FILE_START) Update.begin(UPDATE_SIZE_UNKNOWN);
    else if (upload.status == UPLOAD_FILE_WRITE) Update.write(upload.buf, upload.currentSize);
    else if (upload.status == UPLOAD_FILE_END) Update.end(true);
  });

  server.begin();
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(cfgApSsid.c_str(), cfgApPass.c_str());
  if (cfgWifiSsid.length() > 0) WiFi.begin(cfgWifiSsid.c_str(), cfgWifiPass.c_str());

  initI2S();
  initSdCard();
  if (true) calibratePiezo();
  setupWebServer();
BLEDevice::init(cfgBleName.c_str());
BLEServer* pServer = BLEDevice::createServer();
pServer->setCallbacks(new ServerCallbacks());
BLEService* pService = pServer->createService(SERVICE_UUID);
pTxChar = pService->createCharacteristic(CHAR_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
pTxChar->addDescriptor(new BLE2902());
BLECharacteristic* pRxChar = pService->createCharacteristic(CHAR_RX_UUID, BLECharacteristic::PROPERTY_WRITE);
pRxChar->setCallbacks(new RxCallbacks());
pService->start();
pServer->getAdvertising()->start();
Serial.println("[BLE] Advertising as " + cfgBleName);
  Serial.printf("[READY] %d Piezo pads active. SoftAP: %s\n", MAX_PIEZO_CH, WiFi.softAPIP().toString().c_str());
}

void loop() {
  scanPiezoPads();
  mixAudioTick();
  server.handleClient();
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.startsWith("{")) handleJsonCommand(line);
  }
}
