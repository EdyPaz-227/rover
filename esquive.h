// esquive.h — AUTONOMÍA: "A <pwm> [1]" o el botón BOOT. Avanza manteniendo el rumbo (giroscopio) y esquiva
// con el lidar. Dos modos (tú eliges; se puede cambiar en marcha reenviando A):
//   A <pwm>     SUPERVISADO: se ve y se controla desde la PC; reenviar < 1 s, si se pierde el enlace => paro.
//   A <pwm> 1   COMPLETAMENTE AUTÓNOMO: sigue solo aunque se pierda el enlace. El botón BOOT arranca así.
//   AVANZA   GIRADOR para sostener θ = rumboRef. Algo en el pasillo del frente a < ESQ_DIST => ESQUIVA.
//   ESQUIVA  sostiene θ = rumboRef ± ESQ_ANGULO hacia el lado más libre. Cuando el pasillo en la dirección
//            del rumbo ORIGINAL queda libre y avanzó ESQ_EXTRA => AVANZA (vuelve al rumbo, desplazado).
//   PARADO   algo a < ESQ_PARO: ruedas en 0. Si sigue ahí ESQ_ESPERA_MS => REVERSA.
//   REVERSA  retrocede ESQ_REVERSA recto y luego ESQUIVA hacia el lado más libre.
//   ESPERA   el lidar aún no tiene datos frescos (o dejó de responder): ruedas en 0.
// Pasillo = rectángulo del ancho del rover (B_DEL) + ESQ_MARGEN por lado, medido desde el lidar.
// Se mueve con manejar() (las 4 ruedas al mismo PWM, provisional como el comando M).
// Lo apagan S, BOOT o cualquier mando manual (V/P/M/G/B/J/Z/R). Los paros de seguridad también.
#pragma once
#include "config.h"
#include "ruedas.h"
#include "imu.h"
#include "lidar.h"
#include "girador.h"

enum EstadoEsq { E_APAGADO, E_ESPERA, E_AVANZA, E_ESQUIVA, E_PARADO, E_REVERSA };
const char *NOMBRE_ESQ[] = {"apagado", "esperando lidar", "avanza", "esquiva", "parado (obstáculo cerca)", "reversa"};
EstadoEsq estEsq = E_APAGADO;
float rumboRef = 0, ladoEsq = 1, recorrido = 0;  // ladoEsq: +1 izquierda, -1 derecha; recorrido [m]
bool caminoLibre = false;
int pwmEsq = 0;
bool autoCompleto = false;   // true = no para por pérdida de enlace
uint32_t tEsq = 0, tParado = 0;

bool esquivando() { return estEsq != E_APAGADO; }

void cambiarEsq(EstadoEsq e, const char *detalle = "") {
  if (e == estEsq) return;
  estEsq = e;
  enviar("# auto: %s %s (rumbo %.0f°, θ %.0f°)\n", NOMBRE_ESQ[e], detalle, rumboRef * RAD_TO_DEG, theta * RAD_TO_DEG);
}

// Distancia [m] al punto más cercano dentro del pasillo en la dirección phi [rad, marco del rover],
// hasta "largo" [m]. INFINITY si está libre. yCerca: su posición lateral (+ = izquierda).
float pasillo(float phi, float largo, uint32_t ahora, float *yCerca = nullptr) {
  float cerca = INFINITY;
  for (int s = 0; s < N_SECT; s++) {
    if (ahora - tSect[s] > ESQ_DATO_MS) continue;
    float a = angSect[s] * DEG_TO_RAD - phi, d = distSect[s] / 100.0f;
    float x = d * cosf(a), y = d * sinf(a);
    if (x > 0 && x < largo && fabsf(y) < B_DEL / 2 + ESQ_MARGEN && x < cerca) {
      cerca = x;
      if (yCerca) *yCerca = y;
    }
  }
  return cerca;
}

int sectoresFrescos(uint32_t ahora) {
  int n = 0;
  for (auto t : tSect) n += ahora - t <= ESQ_DATO_MS;
  return n;
}

// Lado más libre: compara el pasillo a ±ESQ_ANGULO del rumbo original. Empate: lejos del obstáculo (yObs).
void esquivarHaciaLibre(float yObs, uint32_t ahora, const char *porque) {
  float base = rumboRef - theta, ang = ESQ_ANGULO * DEG_TO_RAD;
  float izq = pasillo(base + ang, 2 * ESQ_DIST, ahora), der = pasillo(base - ang, 2 * ESQ_DIST, ahora);
  ladoEsq = izq > der ? 1 : izq < der ? -1 : (yObs > 0 ? -1 : 1);
  caminoLibre = false;
  char m[64];
  snprintf(m, sizeof(m), "a la %s, %s", ladoEsq > 0 ? "izquierda" : "derecha", porque);
  cambiarEsq(E_ESQUIVA, m);
}

// Comando A / botón. La primera vez espera "espera" ms (quitar la mano), mide el bias (quieto, 1 s) y toma
// el rumbo actual como referencia. Repetirlo con el rover ya andando solo cambia el PWM y el modo.
// El panel lee el modo de estos mensajes "# auto: ...".
void reportarEsquive() {
  enviar("# auto: %s, %s\n", NOMBRE_ESQ[estEsq], autoCompleto ? "COMPLETAMENTE AUTONOMO" : "supervisado por la PC");
}

void iniciarEsquive(int pwmAvance, bool completo, uint32_t espera = 0) {
  if (paro) return;
  pwmEsq = constrain(pwmAvance, 0, 255);
  bool cambio = completo != autoCompleto;
  autoCompleto = completo;
  if (esquivando()) { if (cambio) reportarEsquive(); return; }
  if (moviendo()) pararMotores();
  if (espera) delay(espera);
  if (!medirBias()) { activarParo("IMU no responde al medir bias"); return; }
  rumboRef = theta;
  sostenerRumbo = false;   // el esquive manda su propio δ
  tEsq = millis();
  cambiarEsq(E_ESPERA);
  reportarEsquive();
}

void detenerEsquive() {
  if (!esquivando()) return;
  estEsq = E_APAGADO;
  manejando = false;
  pararMotores();
  enviar("# auto: apagado\n");
}

void actualizarEsquive(uint32_t ahora) {
  if (!esquivando()) return;
  if (paro) { estEsq = E_APAGADO; manejando = false; return; }
  float dt = (ahora - tEsq) / 1000.0f;
  tEsq = ahora;
  recorrido += (fabsf(vMed[0]) + fabsf(vMed[1]) + fabsf(vMed[2]) + fabsf(vMed[3])) / 4 * dt;

  int esperados = LIM_BARRIDO ? 2 * LIDAR_BARRIDO / SECTOR_DEG : N_SECT;
  if (sectoresFrescos(ahora) < ESQ_FRESCOS * esperados) {
    cambiarEsq(E_ESPERA);
    manejar(0, deltaActual());
    return;
  }

  float yObs = 0, frente = pasillo(0, ESQ_DIST, ahora, &yObs);
  if (estEsq == E_REVERSA) {
    if (recorrido < ESQ_REVERSA) { manejar(-pwmEsq, 0); return; }
    esquivarHaciaLibre(yObs, ahora, "después de retroceder");
  } else if (frente < ESQ_PARO) {
    if (estEsq != E_PARADO) tParado = ahora;
    char m[32];
    snprintf(m, sizeof(m), "a %.0f cm", frente * 100);
    cambiarEsq(E_PARADO, m);
    if (ahora - tParado > ESQ_ESPERA_MS) { recorrido = 0; cambiarEsq(E_REVERSA); }
    manejar(0, deltaActual());
    return;
  } else if (estEsq == E_ESPERA || estEsq == E_PARADO) {
    cambiarEsq(E_AVANZA);
  }

  if (estEsq == E_AVANZA && frente < ESQ_DIST) {
    char m[40];
    snprintf(m, sizeof(m), "obstáculo a %.0f cm", frente * 100);
    esquivarHaciaLibre(yObs, ahora, m);
  } else if (estEsq == E_ESQUIVA) {
    bool libre = pasillo(rumboRef - theta, ESQ_DIST, ahora) == INFINITY;  // camino en el rumbo original
    if (libre && !caminoLibre) recorrido = 0;
    caminoLibre = libre;
    if (libre && recorrido >= ESQ_EXTRA) cambiarEsq(E_AVANZA, "- regresa al rumbo");
  }

  float meta = rumboRef + (estEsq == E_ESQUIVA ? ladoEsq * ESQ_ANGULO * DEG_TO_RAD : 0);
  manejar(pwmEsq, constrain(ESQ_KP * (meta - theta) * RAD_TO_DEG, -DELTA_MAX, DELTA_MAX));
}
