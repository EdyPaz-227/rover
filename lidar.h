// lidar.h — TF-Luna por I2C (mismo bus que el GY-87, 21/22) + torreta con stepper (A4988) y espejo FIJO
// => escaneo 2D. Barre de ida y vuelta ±LIDAR_BARRIDO al frente (0 = vuelta completa).
// El ángulo sale de contar pasos (sin sensor de cero): el 0 se fija a mano con J/Z y la torreta se
// estaciona en 0 al apagarse. Si el motor pierde pasos, el 0 se corre.
// Ángulo: 0 = frente, + = izquierda (antihorario visto desde arriba, como θ de la IMU).
// Salida (solo con flujo L): "L,a,d,a,d,..." con LIDAR_PTS_LINEA puntos; a = ángulo en décimas de grado
// (-1800..1800), d = distancia [cm] ya corregida por RHO_OFS_CM. Si el Luna no responde solo avisa.
// Además guarda la última distancia por sector de SECTOR_DEG (la usa esquive.h).
#pragma once
#include <Wire.h>
#include "config.h"
#include "enlace.h"

hw_timer_t *timerPasos;
volatile int32_t pos = 0;      // posición de la torreta en pulsos; 0 = frente
volatile int8_t sentido = 1;   // +1 = hacia la izquierda (ángulo creciente)
volatile bool nivelStep = false;
bool lidarActivo = false;      // leyendo el Luna (y la torreta encendida)
bool pausado = false;          // J: torreta quieta para ajustar el 0; el Luna sigue leyendo
uint32_t tArranque, tRampa, tLuna, tLecturaLuna;
bool avisoLuna = false;
char lineaLidar[251];
int nPts = 0, largo = 0;

const float PERIODO_US = MS_VUELTA * 1000.0f / (2 * PASOS_VUELTA);  // media onda de STEP a velocidad final
const int32_t LIM_BARRIDO = (int32_t)PASOS_VUELTA * LIDAR_BARRIDO / 360;  // 0 => vuelta completa

// Memoria de obstáculos: último punto por sector (ángulo exacto, distancia y cuándo).
const int N_SECT = 360 / SECTOR_DEG;
float angSect[N_SECT];   // [°]
int   distSect[N_SECT];  // [cm]
uint32_t tSect[N_SECT];

void IRAM_ATTR ponerDirPin() { digitalWrite(PIN_DIR, (sentido > 0) == DIR_LIDAR); }

// Media onda del STEP. ponytail: timer + digitalWrite (opción simple); STEP por LEDC/RMT si da tirones.
// ponytail: invierte en seco al llegar al límite; si pierde pasos ahí, agregar frenado o bajar MS_VUELTA.
void IRAM_ATTR alTimerPasos() {
  nivelStep = !nivelStep;
  digitalWrite(PIN_STEP, nivelStep);
  if (!nivelStep) return;
  pos += sentido;
  if (LIM_BARRIDO && ((pos >= LIM_BARRIDO && sentido > 0) || (pos <= -LIM_BARRIDO && sentido < 0))) {
    sentido = -sentido;
    ponerDirPin();
  }
}

float anguloTorreta() { return remainderf(pos * 360.0f / PASOS_VUELTA + THETA_OFS_LIDAR, 360.0f); }

// Lee distancia [cm] y fuerza del TF-Luna (registros 0x00..0x03). false si no responde.
bool leerLuna(int &dist, int &fuerza) {
  Wire.beginTransmission(LUNA_DIR);
  Wire.write((uint8_t)0x00);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(LUNA_DIR, (uint8_t)4) != 4) return false;
  uint8_t b[4];
  for (auto &x : b) x = Wire.read();
  dist = b[0] | b[1] << 8;
  fuerza = b[2] | b[3] << 8;
  return true;
}

// Agrega un punto a la línea "L,..." y la manda al juntar LIDAR_PTS_LINEA.
// ponytail: la lectura va ~1 periodo atrás del ángulo (y al ir y venir, para cada lado); si sale "doble",
// ajusta THETA_OFS_LIDAR o promedia ida y vuelta.
void agregarPunto(float ang, int dist) {
  if (nPts == 0) largo = snprintf(lineaLidar, sizeof(lineaLidar), "L");
  largo += snprintf(lineaLidar + largo, sizeof(lineaLidar) - largo, ",%d,%d", (int)(ang * 10), dist);
  if (++nPts == LIDAR_PTS_LINEA) { enviar("%s\n", lineaLidar); nPts = 0; }
}

// Guarda en su sector. En la misma pasada se queda con el más cercano (que un poste delgado no se pierda).
void guardarSector(float ang, int dist, uint32_t ahora) {
  int s = (int)((ang + 180.0f) / SECTOR_DEG) % N_SECT;
  if (ahora - tSect[s] > 200 || dist < distSect[s]) { angSect[s] = ang; distSect[s] = dist; }
  tSect[s] = ahora;
}

// Llamar después de iniciarIMU() (ahí se hace Wire.begin).
void iniciarLidar() {
  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);
  pinMode(PIN_STEP_EN, OUTPUT);
  ponerDirPin();
  digitalWrite(PIN_STEP_EN, HIGH);   // EN activo en BAJO: apagado hasta pedirlo
  timerPasos = timerBegin(1000000);  // 1 MHz => alarma en µs (API core 3.x)
  timerAttachInterrupt(timerPasos, &alTimerPasos);
  timerStop(timerPasos);
  for (auto &t : tSect) t = 0;
  int d, f;
  enviar("# lidar: %d pulsos/vuelta (%d micropasos, %d:%d dientes), %.1f s/vuelta, barrido ±%d°, TF-Luna I2C 0x%02X %s\n",
         PASOS_VUELTA, MICROPASOS, DIENTES_ESPEJO, DIENTES_MOTOR, MS_VUELTA / 1000, LIDAR_BARRIDO, LUNA_DIR,
         leerLuna(d, f) ? "ok" : "NO RESPONDE");
}

// Periodo de media onda según la rampa de arranque (velocidad lineal de 10 % a 100 % en RAMPA_MS).
void ponerPeriodo(float frac) {
  timerWrite(timerPasos, 0);   // si el contador ya pasó la nueva alarma, no dispararía nunca
  timerAlarm(timerPasos, (uint64_t)(PERIODO_US / frac), true, 0);
}

void arrancarBarrido() {
  pausado = false;
  digitalWrite(PIN_STEP_EN, LOW);
  tArranque = tRampa = millis();
  ponerPeriodo(0.1f);
  timerStart(timerPasos);
}

// Mueve la torreta n pulsos a paso lento (+ = izquierda), con el barrido detenido. Bloquea ~n·2·PERIODO_US.
void moverPulsos(int32_t n) {
  timerStop(timerPasos);
  digitalWrite(PIN_STEP_EN, LOW);
  nivelStep = false;
  digitalWrite(PIN_STEP, LOW);
  sentido = n > 0 ? 1 : -1;
  ponerDirPin();
  delayMicroseconds(5);
  for (int32_t k = 0; k < abs(n); k++) {
    digitalWrite(PIN_STEP, HIGH);
    delayMicroseconds((uint32_t)PERIODO_US);
    digitalWrite(PIN_STEP, LOW);
    delayMicroseconds((uint32_t)PERIODO_US);
    pos += sentido;
  }
}

// Comando J <pulsos>: pausa el barrido y mueve (para poner el espejo al frente). J sin número: reanuda.
void ajustarTorreta(int32_t n, bool reanudar) {
  if (reanudar) {
    if (lidarActivo && pausado) arrancarBarrido();
    enviar("# lidar: barrido %s\n", lidarActivo ? "reanudado" : "apagado (se reanuda con F L)");
    return;
  }
  pausado = true;
  moverPulsos(n);
  if (!lidarActivo) digitalWrite(PIN_STEP_EN, HIGH);
  enviar("# lidar: torreta en %.1f° (pausada; J reanuda, Z fija aquí el 0)\n", anguloTorreta());
}

// Comando Z: la posición actual pasa a ser el 0 (frente del rover).
void fijarCeroTorreta() {
  noInterrupts();
  pos = 0;
  interrupts();
  for (auto &t : tSect) t = 0;   // lo guardado tenía el 0 anterior
  enviar("# lidar: 0 fijado aquí\n");
}

// Estaciona en el 0 por el camino corto, para que el cero siga valiendo al apagar/reiniciar.
void estacionarTorreta() {
  int32_t p = pos % PASOS_VUELTA;
  if (p > PASOS_VUELTA / 2) p -= PASOS_VUELTA;
  if (p < -PASOS_VUELTA / 2) p += PASOS_VUELTA;
  if (p) moverPulsos(-p);
  pos = 0;
}

void encenderLidar(bool on) {
  if (on == lidarActivo) return;
  lidarActivo = on;
  if (on) {
    tLuna = millis();
    avisoLuna = false;
    nPts = 0;
    arrancarBarrido();
  } else {
    estacionarTorreta();
    pausado = false;
    digitalWrite(PIN_STEP_EN, HIGH);
  }
}

// Llamar en cada loop: rampa del motor, lee el Luna cada LUNA_PERIODO_MS, guarda sectores y,
// si mandar (flujo L), manda los puntos en grupos.
void actualizarLidar(bool mandar) {
  if (!lidarActivo) return;

  uint32_t ahora = millis(), t = ahora - tArranque;
  if (!pausado && t <= RAMPA_MS + 50 && ahora - tRampa >= 50) {   // ajusta la velocidad cada 50 ms en la rampa
    tRampa = ahora;
    ponerPeriodo(constrain((float)t / RAMPA_MS, 0.1f, 1.0f));
  }

  int dist, fuerza;
  if (ahora - tLecturaLuna >= LUNA_PERIODO_MS) {
    tLecturaLuna = ahora;
    if (leerLuna(dist, fuerza)) {
      tLuna = ahora;
      avisoLuna = false;
      float ang = anguloTorreta();
      if (dist > 0 && fuerza >= FUERZA_MIN && fuerza != 65535) {
        int d = dist - RHO_OFS_CM;
        guardarSector(ang, d, ahora);
        if (mandar) agregarPunto(ang, d);
      } else if (fuerza < FUERZA_MIN) {
        guardarSector(ang, LIDAR_LEJOS_CM, ahora);  // ponytail: sin eco = libre; un objeto muy oscuro también da esto
      }                                             // 65535 = saturado (muy cerca o reflejante): se ignora
    }
  }

  if (!avisoLuna && ahora - tLuna > LUNA_TIMEOUT_MS) {
    enviar("# lidar: TF-Luna no responde por I2C (pin 5 del Luna a GND? SDA/SCL en %d/%d? 5 V?)\n",
           PIN_SDA, PIN_SCL);
    avisoLuna = true;
  }
}
