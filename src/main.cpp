#include <Arduino.h>

// =====================================================================
//  ECG + MARCAPASOS BIFÁSICO con watchdog FAIL-SAFE
//
//  Comandos serial aceptados (terminados en '\n'):
//    "STATE_n" | "STATEn" | "MUX:n" | "n"   → cambia derivación MUX (0..7)
//    "P"                                    → DISPARA pulso bifásico ya
//    "R"                                    → resetea watchdog (latido OK)
//    "D:<ms>"                               → fija duración total (ms)
//
//  Watchdog: si pasan WATCHDOG_TIMEOUT_MS sin recibir 'R' (Python caído o
//  paciente sin latido), el firmware DISPARA el marcapasos por su cuenta.
//  El watchdog se "arma" solo después de recibir el primer 'R' (evita
//  disparos espurios al arrancar antes de conectar Python).
//
//  Amplitud: el ESP32 sólo genera el TIMING del pulso. La corriente
//  terapéutica se ajusta por una fuente analógica externa (V = 20 V fijo).
// =====================================================================

// ===================== Pines =====================
// MUX CD4051 (selectores)
static const int MUX_S0_PIN = 16;  // A (LSB)
static const int MUX_S1_PIN = 17;  // B
static const int MUX_S2_PIN = 19;  // C (MSB)

// Entradas ADC
static const int ADC_AFTER_FILTER  = 25;  // ECG después del filtro
static const int ADC_BEFORE_FILTER = 26;  // ECG antes del filtro (opcional)

// Marcapasos — puente H / driver de MOSFETs
static const int PACE_POS_PIN = 32;  // Fase positiva
static const int PACE_NEG_PIN = 33;  // Fase negativa

// ===================== Config =====================
static const uint32_t BAUDRATE    = 115200;
static const uint32_t SAMPLE_RATE = 1000;  // Hz
static const uint32_t PERIOD_US   = 1000000UL / SAMPLE_RATE;

// Tras cambiar el MUX, descarta muestras para evitar transientes
static const int SETTLE_DISCARD_SAMPLES = 30;

// 0 = imprime sólo ADC25 (compatible con la app Python actual)
// 1 = imprime "adc25,adc26"
#define SEND_BOTH_CHANNELS 0

// ── Marcapasos ────────────────────────────────────
static const uint32_t WATCHDOG_TIMEOUT_MS = 3000;  // ~asistolia (> 2 s RR)
static const uint16_t PULSE_DEFAULT_MS    = 25;    // duración total del bifásico
static const uint16_t PULSE_MIN_MS        = 6;     // límite inferior firmware
static const uint16_t PULSE_MAX_MS        = 60;    // límite superior firmware
static const uint16_t INTERPHASE_MS       = 5;     // pausa entre fase + y fase −
static const uint32_t PACE_MIN_INTERVAL_MS = 250;  // anti-reentrada / anti-flood

// ===================== Estado interno =====================
static volatile int      currentState     = 0;
static volatile int      discardLeft      = 0;

static volatile uint16_t pulseTotalMs     = PULSE_DEFAULT_MS;
static volatile uint32_t lastBeatMs       = 0;     // último 'R' recibido
static volatile uint32_t lastPaceFireMs   = 0;     // último pulso disparado
static volatile bool     watchdogArmed    = false; // se arma con el primer 'R'

static String            cmdBuffer        = "";    // buffer de línea serial

// ===================== Helpers MUX =====================
static void setMuxState(int state) {
  state = constrain(state, 0, 7);
  currentState = state;

  digitalWrite(MUX_S0_PIN, (state >> 0) & 0x01);
  digitalWrite(MUX_S1_PIN, (state >> 1) & 0x01);
  digitalWrite(MUX_S2_PIN, (state >> 2) & 0x01);

  discardLeft = SETTLE_DISCARD_SAMPLES;
}

// ===================== Marcapasos =====================
static inline void paceOutputsOff() {
  digitalWrite(PACE_POS_PIN, LOW);
  digitalWrite(PACE_NEG_PIN, LOW);
}

// Pulso bifásico bloqueante. Para una duración total T:
//   - fase positiva  = (T - pausa) / 2
//   - pausa          = INTERPHASE_MS
//   - fase negativa  = (T - pausa) / 2
//
// NOTA: bloquea el loop ~T ms y pierde T ms de ECG. Aceptable: la pausa
// de muestreo es mucho más corta que la ventana clínica relevante y la
// seguridad del paciente prima sobre la continuidad de la señal.
static void firePacePulse() {
  uint32_t now = millis();
  if ((now - lastPaceFireMs) < PACE_MIN_INTERVAL_MS) {
    return;  // anti-reentrada
  }
  lastPaceFireMs = now;

  uint16_t total = constrain(pulseTotalMs, PULSE_MIN_MS, PULSE_MAX_MS);
  uint16_t halfPhase = (total > INTERPHASE_MS) ? (total - INTERPHASE_MS) / 2 : 1;
  if (halfPhase < 1) halfPhase = 1;

  // Fase positiva
  digitalWrite(PACE_POS_PIN, HIGH);
  digitalWrite(PACE_NEG_PIN, LOW);
  delay(halfPhase);

  // Pausa interfásica (descarga capacitiva del tejido)
  paceOutputsOff();
  delay(INTERPHASE_MS);

  // Fase negativa
  digitalWrite(PACE_POS_PIN, LOW);
  digitalWrite(PACE_NEG_PIN, HIGH);
  delay(halfPhase);

  // Apagado seguro
  paceOutputsOff();

  // Reiniciamos el reloj del watchdog: acabamos de "dar un latido"
  lastBeatMs = millis();

  Serial.println("PACE:FIRED");
}

// ===================== Parsers =====================
static int parseStateNumeric(String s) {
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

// Procesa una línea de comando ya recibida (sin '\n')
static void handleCommand(const String &raw) {
  String s = raw;
  s.trim();
  if (s.length() == 0) return;

  // Comandos cortos del marcapasos / watchdog
  if (s == "P") {
    firePacePulse();
    return;
  }
  if (s == "R") {
    lastBeatMs   = millis();
    watchdogArmed = true;  // primera 'R' arma el watchdog
    return;
  }
  if (s.startsWith("D:")) {
    int ms = s.substring(2).toInt();
    pulseTotalMs = constrain((uint16_t)ms, PULSE_MIN_MS, PULSE_MAX_MS);
    Serial.print("PULSE_MS=");
    Serial.println(pulseTotalMs);
    return;
  }

  // Si no es comando de pace, intentar parsearlo como cambio de MUX
  int st = parseStateNumeric(s);
  if (st >= 0 && st <= 7) {
    setMuxState(st);
  }
}

// Lee bytes del UART y arma líneas terminadas en '\n'
static void readSerialCommands() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdBuffer.length() > 0) {
        handleCommand(cmdBuffer);
        cmdBuffer = "";
      }
    } else {
      if (cmdBuffer.length() < 32) {
        cmdBuffer += c;
      } else {
        // Línea demasiado larga → descartar
        cmdBuffer = "";
      }
    }
  }
}

// ===================== Setup / Loop =====================
void setup() {
  Serial.begin(BAUDRATE);
  Serial.setTimeout(5);

  pinMode(MUX_S0_PIN, OUTPUT);
  pinMode(MUX_S1_PIN, OUTPUT);
  pinMode(MUX_S2_PIN, OUTPUT);

  pinMode(PACE_POS_PIN, OUTPUT);
  pinMode(PACE_NEG_PIN, OUTPUT);
  paceOutputsOff();

  pinMode(ADC_AFTER_FILTER,  INPUT);
  pinMode(ADC_BEFORE_FILTER, INPUT);

  analogReadResolution(12);
  analogSetPinAttenuation(ADC_AFTER_FILTER,  ADC_11db);
  analogSetPinAttenuation(ADC_BEFORE_FILTER, ADC_11db);

  setMuxState(0);
  cmdBuffer.reserve(48);

  delay(200);
  Serial.println("ESP32 ECG READY");
}

void loop() {
  // 1) Comandos serial
  readSerialCommands();

  // 2) Watchdog: si está armado y se venció el timeout, dispara solo
  if (watchdogArmed) {
    uint32_t now = millis();
    if ((now - lastBeatMs) >= WATCHDOG_TIMEOUT_MS) {
      Serial.println("WATCHDOG:FIRE");
      firePacePulse();          // dispara
      lastBeatMs = millis();    // reset para no martillar
    }
  }

  // 3) Muestreo estable del ECG
  static uint32_t next_us = micros();
  uint32_t now_us = micros();

  if ((int32_t)(now_us - next_us) >= 0) {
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
    Serial.println(adc_after);
#endif
  }
}
