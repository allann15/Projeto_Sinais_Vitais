#include <Wire.h>
#include "MAX30105.h"   // SparkFun MAX3010x (funciona com MAX30102)

#define ESP32_SDA 21
#define ESP32_SCL 22

MAX30105 sensor;

// ===== Config do sensor =====
const byte LED_BRIGHTNESS = 80;   // ajuste fino depois (60–120)
const byte SAMPLE_AVERAGE = 4;    // menos média = mais pico
const byte LED_MODE       = 2;    // 2 = RED+IR
const int  SAMPLE_RATE    = 100;  // Hz
const int  PULSE_WIDTH    = 411;  // resolução maior
const int  ADC_RANGE      = 16384;

// ===== Buffers =====
const int   BUF_LEN = 100; // 1 s a 100 Hz
uint32_t    redBuf[BUF_LEN];
uint32_t    irBuf[BUF_LEN];
int         bufIndex = 0;
bool        bufFull  = false;

// ===== Suavização de saída =====
float bpmEMA  = NAN;
float spo2EMA = NAN;
const float ALPHA = 0.22f;

// ===== Limites =====
const float MIN_BPM  = 40.0f;
const float MAX_BPM  = 180.0f;
const float MIN_SPO2 = 80.0f;
const float MAX_SPO2 = 100.0f;

// Detecção de dedo
const uint32_t IR_FINGER_THRESHOLD = 20000;

// ===== Detector de batimentos (adaptativo) =====
// Remove DC com EMA e calcula RMS para limiar dinâmico
float dcEMA_IR  = 0.0f;
float powEMA_IR = 0.0f;
float dcEMA_RED = 0.0f;
float powEMA_RED= 0.0f;

// Quanto de DC remover (0.0…1.0) -> 0.95 a 0.99 funciona bem
const float DC_ALPHA = 0.97f;
// EMA para potência (RMS^2)
const float POW_ALPHA = 0.90f;

// Limiar = k * RMS. k 0.5–1.0
const float THRESH_K = 0.7f;

// Refratário p/ não contar 2x o mesmo pico
const uint32_t REFRACT_MS = 300;

// Fallback se ficar muito tempo sem batida
const uint32_t FALLBACK_AFTER_MS = 5000;

uint32_t lastBeatMS = 0;
uint32_t lastPrint  = 0;
uint32_t lastBeatSeenAt = 0;

// util
template<typename T>
T clampv(T v, T lo, T hi){ return (v<lo)?lo:((v>hi)?hi:v); }

bool detectBeatSample(float s, float &rms, uint32_t now, bool &isBeat, uint32_t &lastBeat) {
  // HPF simples via remoção de DC (EMA)
  static float prevHP = 0.0f;
  float &dcEMA  = (rms == -1.0f) ? dcEMA_IR : dcEMA_RED;       // truque p/ escolher canal fora
  float &powEMA = (rms == -1.0f) ? powEMA_IR : powEMA_RED;

  dcEMA  = DC_ALPHA * dcEMA + (1.0f - DC_ALPHA) * s;
  float hp = s - dcEMA;                // componente AC
  powEMA = POW_ALPHA * powEMA + (1.0f - POW_ALPHA) * (hp * hp);
  float _rms = sqrtf(powEMA + 1e-9f);
  float thr  = THRESH_K * _rms;

  // Lógica de pico: cruzamento de limiar ascendente + refratário
  static bool above = false;
  bool rising = (hp > prevHP);
  isBeat = false;

  if (!above && hp > thr && rising) {
    if (now - lastBeat >= REFRACT_MS) {
      isBeat = true;
      lastBeat = now;
    }
    above = true;
  } else if (above && hp < 0) {
    // reset quando volta abaixo da linha base
    above = false;
  }
  prevHP = hp;
  rms = _rms;
  return isBeat;
}

void setup() {
  Serial.begin(115200);
  delay(200);

  Wire.begin(ESP32_SDA, ESP32_SCL);
  Wire.setClock(400000);

  if (!sensor.begin(Wire)) {
    Serial.println("Falha ao iniciar MAX30102. Verifique conexões.");
    while (1) delay(10);
  }

  sensor.setup(LED_BRIGHTNESS, SAMPLE_AVERAGE, LED_MODE, SAMPLE_RATE, PULSE_WIDTH, ADC_RANGE);
  sensor.setPulseAmplitudeRed(LED_BRIGHTNESS);
  sensor.setPulseAmplitudeIR(LED_BRIGHTNESS);
  sensor.enableFIFORollover();

  Serial.println("MAX30102 OK. Apoie o dedo firme cobrindo o sensor.");
}

void loop() {
  sensor.check();

  while (sensor.available()) {
    uint32_t red = sensor.getRed();
    uint32_t ir  = sensor.getIR();

    // buffers circulares
    redBuf[bufIndex] = red;
    irBuf[bufIndex]  = ir;
    bufIndex++;
    if (bufIndex >= BUF_LEN) { bufIndex = 0; bufFull = true; }

    // ====== BATIMENTO com detector adaptativo ======
    uint32_t now = millis();

    // Canal principal: IR
    float rmsFlag = -1.0f; // truque p/ selecionar IR nos estados estáticos
    bool beat = false;
    detectBeatSample((float)ir, rmsFlag, now, beat, lastBeatMS);

    // Fallback: se 5s sem batida e há dedo, tenta RED
    if (!beat && (now - lastBeatMS > FALLBACK_AFTER_MS)) {
      float dummy = 0.0f;
      bool beatR = false;
      detectBeatSample((float)red, dummy, now, beatR, lastBeatMS);
      beat = beatR;
    }

    if (beat) {
      if (lastBeatSeenAt != 0) {
        float delta = (float)(now - lastBeatSeenAt);
        float bpm = 60000.0f / delta;
        if (bpm >= MIN_BPM && bpm <= MAX_BPM) {
          bpmEMA = isnan(bpmEMA) ? bpm : (ALPHA * bpm + (1.0f - ALPHA) * bpmEMA);
        }
      }
      lastBeatSeenAt = now;
    }

    sensor.nextSample();
  }

  // ====== SpO2 estável (razão de razões simplificada) ======
  if (bufFull && millis() - lastPrint >= 250) {
    double meanIR = 0, meanRed = 0;
    for (int i = 0; i < BUF_LEN; i++) { meanIR += irBuf[i]; meanRed += redBuf[i]; }
    meanIR /= BUF_LEN; meanRed /= BUF_LEN;

    if (meanIR > IR_FINGER_THRESHOLD) {
      double varIR = 0, varRed = 0;
      for (int i = 0; i < BUF_LEN; i++) {
        double dIR = (double)irBuf[i] - meanIR;
        double dR  = (double)redBuf[i] - meanRed;
        varIR += dIR*dIR; varRed += dR*dR;
      }
      double acIR  = sqrt(varIR / BUF_LEN);
      double acRed = sqrt(varRed / BUF_LEN);

      double R = ( (acRed / (meanRed + 1e-9)) ) / ( (acIR / (meanIR + 1e-9)) );
      float spo2 = (float)(110.0 - 25.0 * R);
      spo2 = clampv(spo2, MIN_SPO2, MAX_SPO2);

      if (spo2 >= MIN_SPO2 && spo2 <= MAX_SPO2) {
        spo2EMA = isnan(spo2EMA) ? spo2 : (ALPHA * spo2 + (1.0f - ALPHA) * spo2EMA);
      }
    }

    Serial.print("BPM: ");
    if (isnan(bpmEMA)) Serial.print("--"); else Serial.print(bpmEMA, 1);

    Serial.print(" | SpO2: ");
    if (isnan(spo2EMA)) Serial.print("--"); else { Serial.print(spo2EMA, 1); Serial.print("%"); }

    Serial.print(" | IR(avg): "); Serial.print((uint32_t)meanIR);
    if (meanIR <= IR_FINGER_THRESHOLD) Serial.print("  (posicione o dedo)");

    Serial.println();
    lastPrint = millis();
  }
}
