/*
  PENDULO INVERTIDO ROTATORIO (Furuta) - Arduino Nano
  AS5600 (I2C) mide el angulo del pendulo | DRV8825 + NEMA17 mueven el brazo
  Microstepping 1/32 (M0, M1, M2 a 5V)

  Secuencia:
   1) Al encender: 5 s quieto, mide la posicion de reposo (pendulo colgando)
   2) Swing-up: el brazo bombea energia hasta llevar el pendulo arriba
   3) Balanceo: control PD + posicion/velocidad del brazo
   4) Si se cae o lo empujan mucho -> vuelve solo al paso 2

  Ajuste en vivo por Serial (115200, "Nueva linea"): p4000  d250  x1  v1.5  g
*/

#include <Wire.h>

// ===================== PINES (cambialos a los tuyos) =====================
#define PIN_STEP    3
#define PIN_DIR     2
#define PIN_ENABLE  -1

// ===================== AJUSTES =====================
#define ENC_SIGN        1

const float STEPS_REV   = 200.0f * 32.0f;
const float W0          = 11.0f;            // rad/s. Mide: w0 = 2*pi/T
const float E_TARGET    = 1.6f;             // objetivo de energia

// --- Swing-up ---
const float SWING_K         = 400.0f;
const float SWING_ACC_MAX   = 90000.0f;
const float SWING_V_MAX     = 9000.0f;
const float ARM_SWING_LIM   = 3000.0f;
const float KC              = 2.0f;
const float KCV             = 0.5f;
const float CATCH_DEG       = 45.0f;        // antes 35: captura mas temprano
const float CATCH_RATE      = 700.0f;       // antes 500

// --- Balanceo ---
float KP = 6000.0f;                         // antes 4000
float KD = 375.0f;                          // antes 250
float KX = 1.0f;
float KV = 1.5f;
const float BAL_ACC_MAX = 180000.0f;        // antes 120000
const float BAL_V_MAX   = 9000.0f;
const float FALL_DEG    = 70.0f;            // antes 50
const float ARM_BAL_LIM = 3200.0f;

// Tiempos
const unsigned long CAL_MS = 5000;
const unsigned long DT_US  = 4000;          // antes 5000: lazo a 250 Hz

// ===================== GENERACION DE PASOS (Timer1) =====================
#define ISR_HZ 20000.0f
volatile uint16_t stepInc  = 0;
volatile bool     dirFwd   = true;
volatile bool     stepHigh = false;
volatile long     armSteps = 0;

ISR(TIMER1_COMPA_vect) {
  static uint16_t phase = 0;
  if (stepHigh) { digitalWrite(PIN_STEP, LOW); stepHigh = false; }
  uint16_t prev = phase;
  phase += stepInc;
  if (phase < prev) {
    digitalWrite(PIN_STEP, HIGH);
    stepHigh = true;
    armSteps += dirFwd ? 1 : -1;
  }
}

void setArmVelocity(float v) {
  bool fwd = (v >= 0);
  float a = fabs(v);
  if (a > 9000.0f) a = 9000.0f;
  uint16_t inc = (uint16_t)(a * 65536.0f / ISR_HZ);
  noInterrupts();
  if (fwd != dirFwd) { digitalWrite(PIN_DIR, fwd ? HIGH : LOW); dirFwd = fwd; }
  stepInc = inc;
  interrupts();
}

long getArmSteps() { noInterrupts(); long s = armSteps; interrupts(); return s; }

// ===================== AS5600 =====================
float lastDeg = 0;
float readAngleDeg() {
  Wire.beginTransmission(0x36);
  Wire.write(0x0C);
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom(0x36, 2) == 2) {
    uint8_t hi = Wire.read(), lo = Wire.read();
    lastDeg = (((hi & 0x0F) << 8) | lo) * (360.0f / 4096.0f);
  }
  return lastDeg;
}

float wrap180(float a) {
  while (a > 180.0f)  a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

// ===================== ESTADO =====================
enum Mode { SWING, BALANCE };
Mode  mode = SWING;
float downDeg = 0;
float thetaPrev = 0, thetaDot = 0;
float vCmd = 0;
float ampMax = 0, ampShown = 0;
unsigned long tLast = 0, tPrint = 0, tHold = 0, tAmp = 0;
char  cmdBuf[16];
uint8_t cmdLen = 0;

float sgn(float x) { return x >= 0 ? 1.0f : -1.0f; }

// ---- Ajuste de ganancias en vivo (no bloqueante) ----
void printGains() {
  Serial.print(F("KP=")); Serial.print(KP, 1);
  Serial.print(F(" KD=")); Serial.print(KD, 1);
  Serial.print(F(" KX=")); Serial.print(KX, 2);
  Serial.print(F(" KV=")); Serial.println(KV, 2);
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = 0;
        float val = atof(cmdBuf + 1);
        switch (cmdBuf[0]) {
          case 'p': KP = val; break;
          case 'd': KD = val; break;
          case 'x': KX = val; break;
          case 'v': KV = val; break;
        }
        printGains();
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);
  if (PIN_ENABLE >= 0) { pinMode(PIN_ENABLE, OUTPUT); digitalWrite(PIN_ENABLE, LOW); }
  Wire.begin();
  Wire.setClock(400000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif

  noInterrupts();
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS11);
  OCR1A  = (uint16_t)(16000000UL / 8 / 20000UL) - 1;
  TIMSK1 = (1 << OCIE1A);
  interrupts();

  Serial.println(F("Calibrando 5 s: no toques el pendulo..."));
  float sx = 0, sy = 0; int n = 0;
  float first = readAngleDeg(), dmax = 0;
  unsigned long t0 = millis(), tSec = 0;
  while (millis() - t0 < CAL_MS) {
    float a = readAngleDeg();
    sx += cos(a * DEG_TO_RAD); sy += sin(a * DEG_TO_RAD); n++;
    float d = fabs(wrap180(a - first)); if (d > dmax) dmax = d;
    if (millis() - tSec >= 1000) { tSec = millis(); Serial.print(F("  ")); Serial.println(5 - (millis() - t0) / 1000); }
    delay(10);
  }
  downDeg = atan2(sy, sx) * RAD_TO_DEG;
  Serial.print(F("Reposo (abajo) = ")); Serial.print(downDeg, 2);
  Serial.print(F(" deg | ruido/movimiento = ")); Serial.print(dmax, 2); Serial.println(F(" deg"));
  if (dmax > 3.0f) Serial.println(F("AVISO: el pendulo se movio durante la calibracion. Reinicia."));

  noInterrupts(); armSteps = 0; interrupts();
  float alpha = wrap180(ENC_SIGN * (readAngleDeg() - downDeg));
  thetaPrev = wrap180(alpha + 180.0f);
  tLast = micros();
  printGains();
  Serial.println(F("Iniciando swing-up"));
}

void loop() {
  handleSerial();

  unsigned long now = micros();
  if (now - tLast < DT_US) return;
  float dt = (now - tLast) * 1e-6f;
  tLast = now;

  float alphaDeg = wrap180(ENC_SIGN * (readAngleDeg() - downDeg));
  float thetaDeg = wrap180(alphaDeg + 180.0f);
  float raw = wrap180(thetaDeg - thetaPrev) / dt;
  thetaDot = 0.5f * thetaDot + 0.5f * raw;                  // antes 0.6 / 0.4: menos retraso
  thetaPrev = thetaDeg;

  if (fabs(alphaDeg) > ampMax) ampMax = fabs(alphaDeg);
  if (millis() - tAmp > 600) { tAmp = millis(); ampShown = ampMax; ampMax = 0; }

  float arm = (float)getArmSteps();
  float u = 0, vMax;

  if (mode == SWING) {
    float al = alphaDeg * DEG_TO_RAD;
    float ad = thetaDot * DEG_TO_RAD;
    float E  = 0.5f * ad * ad - W0 * W0 * cos(al);
    float s  = (fabs(ad) < 0.5f) ? 1.0f : sgn(ad * cos(al));
    u = SWING_K * (E_TARGET * W0 * W0 - E) * s;
    u = constrain(u, -SWING_ACC_MAX, SWING_ACC_MAX);
    u += -KC * arm - KCV * vCmd;
    vMax = SWING_V_MAX;

    if ((arm >  ARM_SWING_LIM && vCmd > 0) || (arm < -ARM_SWING_LIM && vCmd < 0)) vCmd = 0;

    if (fabs(thetaDeg) < CATCH_DEG && fabs(thetaDot) < CATCH_RATE && millis() - tHold > 500) {
      mode = BALANCE;
      Serial.println(F("Capturado -> balanceando"));
    }
  } else {
    u = KP * thetaDeg + KD * thetaDot + KX * arm + KV * vCmd;
    u = constrain(u, -BAL_ACC_MAX, BAL_ACC_MAX);
    vMax = BAL_V_MAX;

    if (fabs(thetaDeg) > FALL_DEG || fabs(arm) > ARM_BAL_LIM) {
      mode = SWING;
      tHold = millis();
      Serial.println(F("Perdido -> swing-up"));
    }
  }

  vCmd += u * dt;
  vCmd = constrain(vCmd, -vMax, vMax);
  setArmVelocity(vCmd);

  if (millis() - tPrint > 100) {
    tPrint = millis();
    Serial.print(F("theta:")); Serial.print(thetaDeg, 1);
    Serial.print(F(",amp:")); Serial.print(ampShown, 0);
    Serial.print(F(",arm_pasos:")); Serial.print(arm, 0);
    Serial.print(F(",vel:")); Serial.println(vCmd, 0);
  }
}