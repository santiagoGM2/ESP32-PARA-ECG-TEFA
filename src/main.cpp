#include <Arduino.h>

// =================================================================
//  ECG + MARCAPASOS BIFASICO con WATCHDOG FAIL-SAFE
// -----------------------------------------------------------------
//  HARDWARE / SEGURIDAD CLINICA
//  - El voltaje del marcapasos es EXTERNO Y FIJO (PACE_VOLTAGE_FIXED_V
//    en config.py de la app Python). Este firmware NO controla voltaje.
//  - La CORRIENTE entregada al tejido es regulada por una FUENTE
//    ANALOGICA EXTERNA controlada por el operador clinico.
//  - El firmware solo genera el TIMING bifasico (fase +, pausa, fase -).
//  - El delay() del pulso bloquea ~25 ms de muestreo ADC. Es una
//    decision deliberada: la SEGURIDAD DEL PACIENTE prima sobre la
//    continuidad del muestreo durante ese instante.
//  - El WATCHDOG dispara un pulso de respaldo si la app deja de enviar
//    'R\n' (latido propio) durante WATCHDOG_TIMEOUT_MS. Asi el corazon
//    queda protegido si la app o el enlace serial se caen.
// =================================================================

// ===================== Pines =====================
// MUX CD4051 (selectores)
static const int MUX_S0_PIN = 16;  // A (LSB)
static const int MUX_S1_PIN = 17;  // B
static const int MUX_S2_PIN = 19;  // C (MSB)

// Entradas ADC
static const int ADC_AFTER_FILTER  = 25;  // ECG después del filtro
static const int ADC_BEFORE_FILTER = 26;  // ECG antes del filtro (opcional)

// Salidas del marcapasos (etapa de potencia externa)
//   PACE_POS_PIN -> fase positiva
//   PACE_NEG_PIN -> fase negativa
static const int PACE_POS_PIN = 32;
static const int PACE_NEG_PIN = 33;

// ===================== Config =====================
static const uint32_t BAUDRATE    = 115200;
static const uint32_t SAMPLE_RATE = 1000;  // Hz
static const uint32_t PERIOD_US   = 1000000UL / SAMPLE_RATE;

// Tras cambiar el MUX, descarta muestras para evitar "cuadras" por asentamiento
static const int SETTLE_DISCARD_SAMPLES = 30;

// 0 = imprime solo ADC25 (compatible con tu Python actual)
// 1 = imprime "adc25,adc26" (si algún día quieres graficar ambos)
#define SEND_BOTH_CHANNELS 0

// ===================== Marcapasos =====================
// Duracion total del pulso bifasico (ms). El operador la ajusta via 'D:<ms>'.
// Limites duros: 6..60 ms (el rango clinico util es 20..40).
static const uint32_t INTERPHASE_MS         = 5;     // pausa entre fases
static const uint32_t WATCHDOG_TIMEOUT_MS   = 3000;  // sin 'R' -> autopulso
static const uint32_t PACE_REENTRY_GUARD_MS = 250;   // anti-doble-disparo

// Estado del marcapasos (volatil porque setMuxState/parsers pueden tocar)
static volatile int currentState   = 0;
static volatile int discardLeft    = 0;
static volatile uint32_t pulseTotalMs   = 25;
static volatile uint32_t lastBeatMs     = 0;
static volatile uint32_t lastPaceFireMs = 0;
static volatile bool     watchdogArmed  = false;

// Buffer de comando ASCII (anti-overflow)
static const size_t CMD_BUFFER_MAX = 32;
static String cmdBuffer;

// ===================== MUX =====================
static void setMuxState(int state) {
  state = constrain(state, 0, 7);
  currentState = state;

  digitalWrite(MUX_S0_PIN, (state >> 0) & 0x01);
  digitalWrite(MUX_S1_PIN, (state >> 1) & 0x01);
  digitalWrite(MUX_S2_PIN, (state >> 2) & 0x01);

  discardLeft = SETTLE_DISCARD_SAMPLES;
}

// ===================== Marcapasos: disparo bifasico =====================
static void firePacePulse() {
  uint32_t now = millis();

  // Anti-reentrada: no permitir dos pulsos en menos de 250 ms
  if ((now - lastPaceFireMs) < PACE_REENTRY_GUARD_MS) {
    return;
  }
  lastPaceFireMs = now;

  // halfPhase = (total - pausa) / 2
  uint32_t total = pulseTotalMs;
  if (total < (INTERPHASE_MS + 2)) total = INTERPHASE_MS + 2;
  uint32_t halfPhase = (total - INTERPHASE_MS) / 2;

  // Fase +: POS=HIGH, NEG=LOW
  digitalWrite(PACE_POS_PIN, HIGH);
  digitalWrite(PACE_NEG_PIN, LOW);
  delay(halfPhase);

  // Pausa interfase: ambos LOW
  digitalWrite(PACE_POS_PIN, LOW);
  digitalWrite(PACE_NEG_PIN, LOW);
  delay(INTERPHASE_MS);

  // Fase -: POS=LOW, NEG=HIGH
  digitalWrite(PACE_POS_PIN, LOW);
  digitalWrite(PACE_NEG_PIN, HIGH);
  delay(halfPhase);

  // Apagado seguro
  digitalWrite(PACE_POS_PIN, LOW);
  digitalWrite(PACE_NEG_PIN, LOW);

  // Cuenta como un latido (el pulso despolariza el tejido)
  lastBeatMs = millis();

  Serial.println("PACE:FIRED");
}

// ===================== Parser comandos =====================
// Acepta: "3", "STATE_3", "STATE3", "MUX:3", "P", "R", "D:<ms>"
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

static void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  // Comandos del marcapasos (caso-insensible para la primera letra)
  String up = cmd;
  up.toUpperCase();

  // Disparo inmediato del marcapasos
  if (up == "P") {
    firePacePulse();
    return;
  }

  // Reset del watchdog: la app reporta un latido propio
  if (up == "R") {
    lastBeatMs    = millis();
    watchdogArmed = true;
    return;
  }

  // Configurar duracion del pulso: "D:<ms>"
  if (up.startsWith("D:")) {
    String num = up.substring(2);
    num.trim();
    if (num.length() == 0) return;
    long ms = num.toInt();
    if (ms <= 0) return;
    pulseTotalMs = (uint32_t) constrain(ms, 6, 60);
    return;
  }

  // Cambio de derivada (numerico / STATE_n / MUX:n)
  int st = parseState(cmd);
  if (st >= 0 && st <= 7) {
    setMuxState(st);
  }
}

// ===================== Lectura serial caracter a caracter =====================
static void serviceSerial() {
  while (Serial.available()) {
    char ch = (char) Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      if (cmdBuffer.length() > 0) {
        handleCommand(cmdBuffer);
        cmdBuffer = "";
      }
      continue;
    }
    if (cmdBuffer.length() >= CMD_BUFFER_MAX) {
      // Overflow: descartar buffer para no quedar atrapado en basura
      cmdBuffer = "";
      continue;
    }
    cmdBuffer += ch;
  }
}

void setup() {
  Serial.begin(BAUDRATE);
  Serial.setTimeout(5);

  pinMode(MUX_S0_PIN, OUTPUT);
  pinMode(MUX_S1_PIN, OUTPUT);
  pinMode(MUX_S2_PIN, OUTPUT);

  // Salidas del marcapasos: ambos LOW al boot (estado seguro)
  pinMode(PACE_POS_PIN, OUTPUT);
  pinMode(PACE_NEG_PIN, OUTPUT);
  digitalWrite(PACE_POS_PIN, LOW);
  digitalWrite(PACE_NEG_PIN, LOW);

  // ADC (dejar explícito que son entradas)
  pinMode(ADC_AFTER_FILTER, INPUT);
  pinMode(ADC_BEFORE_FILTER, INPUT);

  analogReadResolution(12); // 0..4095
  analogSetPinAttenuation(ADC_AFTER_FILTER, ADC_11db);
  analogSetPinAttenuation(ADC_BEFORE_FILTER, ADC_11db);

  setMuxState(0);

  // Watchdog desarmado al boot: se arma cuando llega el primer 'R'
  watchdogArmed = false;
  lastBeatMs    = millis();
  cmdBuffer.reserve(CMD_BUFFER_MAX + 1);

  delay(200);
  Serial.println("ESP32 ECG READY");
}

void loop() {
  // ========= 1) Servir comandos serial caracter a caracter =========
  serviceSerial();

  // ========= 2) Watchdog del marcapasos (fail-safe) =========
  // Si la app dejo de reportar latidos durante WATCHDOG_TIMEOUT_MS,
  // disparar un pulso de respaldo automaticamente.
  if (watchdogArmed && (millis() - lastBeatMs) >= WATCHDOG_TIMEOUT_MS) {
    Serial.println("WATCHDOG:FIRE");
    firePacePulse();
    lastBeatMs = millis();
  }

  // ========= 3) Muestreo estable =========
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
