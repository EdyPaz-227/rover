// imu.h — MPU6050 (GY-87) por I2C directo, sin librería: giroscopio Z (integra θ) y acelerómetro X/Y
// (confirma que el chasis de verdad se mueve cuando los encoders dicen que sí).
#pragma once
#include <Wire.h>
#include <algorithm>
#include "config.h"
#include "ruedas.h"

const uint8_t MPU = 0x68;
float biasZ = 0, wz = 0, theta = 0;  // [rad/s], [rad/s], [rad]
float ax = 0, ay = 0, axB = 0, ayB = 0;  // [m/s²] aceleración horizontal (sin reposo) y su valor en reposo
float vxAcc = 0, vyAcc = 0;              // [m/s] integral de la aceleración (vigilarAvance la reinicia)
uint32_t tImu = 0;
int fallosImu = 0;

bool escribirReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// Giro Z crudo [rad/s] (con bias) y aceleración X/Y cruda [m/s²], en una sola lectura de 14 bytes.
bool leerImu(float &w, float &x, float &y) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);  // ACCEL_XOUT_H .. GYRO_ZOUT_L
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU, (uint8_t)14) != 14) return false;
  int16_t r[7];
  for (auto &v : r) {
    uint8_t alto = Wire.read();   // por separado: en "a() << 8 | a()" C++ no garantiza el orden
    v = (int16_t)(alto << 8 | Wire.read());
  }
  x = r[0] * 9.81f / 16384;                    // ±2 g => 16384 LSB por g
  y = r[1] * 9.81f / 16384;
  w = GYRO_SIGNO * r[6] / 65.5f * DEG_TO_RAD;  // ±500 °/s => 65.5 LSB por °/s
  return true;
}

bool iniciarIMU() {
  Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ);
  Wire.setTimeOut(50);   // [ms] si algo del bus se cuelga, no bloquear el loop más de esto
  return escribirReg(0x6B, 0x01)    // despertar, reloj del giroscopio X (más estable)
      && escribirReg(0x1A, 0x03)    // filtro pasa-bajas ~44 Hz
      && escribirReg(0x1B, 0x08)    // ±500 °/s (giro en su lugar a 0.85 m/s ≈ 375 °/s)
      && escribirReg(0x1C, 0x00);   // acelerómetro ±2 g
}

// Promedia el giro Z en reposo durante BIAS_MS y pone θ = 0. Bloquea; solo con motores parados.
bool medirBias() {
  float suma = 0, sx = 0, sy = 0, w, x, y;
  int n = 0;
  for (uint32_t t0 = millis(); millis() - t0 < BIAS_MS; delay(2))
    if (leerImu(w, x, y)) { suma += w; sx += x; sy += y; n++; }
  if (n < 10) return false;
  biasZ = suma / n;
  axB = sx / n;
  ayB = sy / n;
  theta = 0;
  tImu = micros();
  return true;
}

// Llamar en cada loop: lee a IMU_DT_US e integra θ. Paro si la IMU deja de responder.
void actualizarIMU() {
  uint32_t ahora = micros();
  if (ahora - tImu < IMU_DT_US) return;
  float dt = (ahora - tImu) * 1e-6f, w, x, y;
  tImu = ahora;
  if (!leerImu(w, x, y)) {
    if (++fallosImu >= IMU_FALLOS_MAX) activarParo("IMU no responde");
    return;
  }
  fallosImu = 0;
  wz = w - biasZ;
  theta += wz * dt;  // ponytail: Euler a 200 Hz; basta para giros de pocos segundos
  // Quieto: el "cero" del acelerómetro sigue a la lectura (absorbe la inclinación del piso y la deriva).
  if (!moviendo()) { axB += (x - axB) * dt / ACC_TAU; ayB += (y - ayB) * dt / ACC_TAU; }
  ax = x - axB;
  ay = y - ayB;
  vxAcc += ax * dt;
  vyAcc += ay * dt;
}

// ---------- Confirmación de movimiento con el acelerómetro ----------
// Al arrancar (andando pasa a true: M o A con las 4 ruedas hacia el mismo lado) integra la aceleración
// horizontal MOV_VENTANA_MS. Si los encoders dicen > MOV_V_MIN y el chasis ganó < MOV_FRAC de esa velocidad,
// los motores giran pero el rover no avanza (llanta suelta o patinando) => paro.
// Usa |(vx, vy)|: no importa cómo esté girada la IMU en el plano.
// ponytail: solo revisa arranques; en crucero la aceleración es ~0 y no distingue. Para eso, el aviso
// de rueda suelta (una rueda mucho más rápida que las otras con el mismo PWM = gira sin carga).
bool vigilando = false, andandoAnt = false;
uint32_t tVig = 0, tSuelta = 0, tAvisoSuelta = 0;

void vigilarAvance(uint32_t ahora, bool andando) {
  if (andando && !andandoAnt) { vigilando = true; tVig = tSuelta = ahora; vxAcc = vyAcc = 0; }
  andandoAnt = andando;
  if (!andando) { vigilando = false; return; }

  float v[4], vEnc = 0;
  for (int i = 0; i < 4; i++) { v[i] = fabsf(vMed[i]); vEnc += v[i] / 4; }

  if (vigilando && ahora - tVig >= MOV_VENTANA_MS) {
    vigilando = false;
    float vImu = hypotf(vxAcc, vyAcc);
    enviar("# avance: encoders %.2f m/s, acelerómetro %.2f m/s\n", vEnc, vImu);
    if (vEnc > MOV_V_MIN && vImu < MOV_FRAC * vEnc)
      activarParo("no avanza: los motores giran pero el acelerómetro no ve movimiento (¿llanta suelta o patina?)");
  }

  // Rueda suelta: más rápida que MOV_SUELTA × la mediana por más de 1 s (solo aviso; el rover sigue).
  float o[4] = {v[0], v[1], v[2], v[3]};
  std::sort(o, o + 4);
  float mediana = (o[1] + o[2]) / 2;
  int suelta = -1;
  for (int i = 0; i < 4; i++) if (mediana > MOV_V_MIN / 2 && v[i] > MOV_SUELTA * mediana) suelta = i;
  if (suelta < 0) tSuelta = ahora;
  else if (ahora - tSuelta > 1000 && ahora - tAvisoSuelta > 5000) {
    tAvisoSuelta = ahora;
    const char *nom[] = {"DI", "TI", "DD", "TD"};
    enviar("# aviso: rueda %s gira a %.2f m/s y las demás ~%.2f: ¿llanta suelta?\n", nom[suelta], v[suelta], mediana);
  }
}
