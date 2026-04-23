#include <Arduino.h>

// ===================== Pines =====================
// MUX CD4051 (selectores)
static const int MUX_S0_PIN = 16;  // A (LSB)
static const int MUX_S1_PIN = 17;  // B
static const int MUX_S2_PIN = 19;  // C (MSB)  <-- CORREGIDO

// Entradas ADC
static const int ADC_AFTER_FILTER  = 25;  // ECG después del filtro
static const int ADC_BEFORE_FILTER = 26;  // ECG antes del filtro (opcional)

// ===================== Config =====================
static const uint32_t BAUDRATE    = 115200;
static const uint32_t SAMPLE_RATE = 1000;  // Hz
static const uint32_t PERIOD_US   = 1000000UL / SAMPLE_RATE;

// Tras cambiar el MUX, descarta muestras para evitar "cuadras" por asentamiento
static const int SETTLE_DISCARD_SAMPLES = 30;

// 0 = imprime solo ADC25 (compatible con tu Python actual)
// 1 = imprime "adc25,adc26" (si algún día quieres graficar ambos)
#define SEND_BOTH_CHANNELS 0

static volatile int currentState = 0;
static volatile int discardLeft  = 0;

// ===================== MUX =====================
static void setMuxState(int state) {
  state = constrain(state, 0, 7);
  currentState = state;

  digitalWrite(MUX_S0_PIN, (state >> 0) & 0x01);
  digitalWrite(MUX_S1_PIN, (state >> 1) & 0x01);
  digitalWrite(MUX_S2_PIN, (state >> 2) & 0x01);

  discardLeft = SETTLE_DISCARD_SAMPLES;
}

// ===================== Parser comandos =====================
// Acepta: "3", "STATE_3", "STATE3", "MUX:3"
static int parseState(String s) {
  s.trim();
  s.replace("STATE_", "");
  s.replace("STATE", "");
  s.replace("MUX:", "");
  s.trim();
  if (s.length() == 0) return -1;

  for (size_t i = 0; i < s.length(); i++) {
    if (!isDigit(s[i])) return -1;
  }
  return s.toInt();
}

void setup() {
  Serial.begin(BAUDRATE);
  Serial.setTimeout(5);

  pinMode(MUX_S0_PIN, OUTPUT);
  pinMode(MUX_S1_PIN, OUTPUT);
  pinMode(MUX_S2_PIN, OUTPUT);

  // ADC (dejar explícito que son entradas)
  pinMode(ADC_AFTER_FILTER, INPUT);
  pinMode(ADC_BEFORE_FILTER, INPUT);

  analogReadResolution(12); // 0..4095
  analogSetPinAttenuation(ADC_AFTER_FILTER, ADC_11db);
  analogSetPinAttenuation(ADC_BEFORE_FILTER, ADC_11db);

  setMuxState(0);

  delay(200);
  Serial.println("ESP32 ECG READY");
}

void loop() {
  // ========= 1) Leer comandos serial =========
  while (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    int st = parseState(cmd);
    if (st >= 0 && st <= 7) {
      setMuxState(st);
      // Opcional debug:
      // Serial.printf("MUX=%d\n", st);
    }
  }

  // ========= 2) Muestreo estable =========
  static uint32_t next_us = micros();
  uint32_t now = micros();

  if ((int32_t)(now - next_us) >= 0) {
    next_us += PERIOD_US;

    int adc_after  = analogRead(ADC_AFTER_FILTER);
    int adc_before = analogRead(ADC_BEFORE_FILTER);

    if (discardLeft > 0) {
      discardLeft--;
      return;
    }

#if SEND_BOTH_CHANNELS
    Serial.print(adc_after);
    Serial.print(",");
    Serial.println(adc_before);
#else
    // Por ahora solo mandamos el AFTER (25) para tu app Python
    Serial.println(adc_after);
#endif
  }
}
