// girador.h — FASE 1 del giro con el GIRADOR (ver rover_giro_girador_2026-11-29_2122.md).
// Rover quieto: el servo lleva el GIRADOR a δ a pasos de 1°, a ω fija, y las motrices delanteras
// lo acompañan en sentidos opuestos a ω·B_DEL/2 (PID con encoders). Traseras con PWM 0.
// δ > 0 = izquierda: DI hacia atrás, DD hacia adelante.
// ponytail: las traseras quedan LIBRES, no frenadas: comparten IN1/IN2 con la delantera de su lado,
// y frenarlas (IN1 = IN2) frenaría también la delantera.
#pragma once
#include "config.h"
#include "ruedas.h"
#include "imu.h"

enum EstadoGirador { G_QUIETO, G_ARRANQUE, G_GIRANDO };
EstadoGirador estGir = G_QUIETO;
float deltaMeta = 0, dirGir = 0;
uint32_t tGir = 0, pasoGirMs = 0;

float deltaActual() { return (servoGrados - SERVO_CENTRO) / GIRADOR_SIGNO; }
float servoDe(float delta) { return SERVO_CENTRO + GIRADOR_SIGNO * delta; }
bool girando() { return estGir != G_QUIETO; }

void cancelarGirador() { estGir = G_QUIETO; }

// Comando "G <δ°> [°/s] [pwmMin]". No bloquea: lo avanza actualizarGirador() desde loop().
void girarGirador(float delta, float gradosPorSeg, int piso) {
  if (paro) return;
  deltaMeta = constrain(delta, -DELTA_MAX, DELTA_MAX);
  gradosPorSeg = constrain(gradosPorSeg, GIRO_VEL_MIN, GIRO_VEL_MAX);
  float d0 = deltaActual();
  if (fabsf(deltaMeta - d0) < 1.0f) { ponerServo(servoDe(deltaMeta)); enviar("# G: ya en %.1f°\n", deltaMeta); return; }
  dirGir = deltaMeta > d0 ? 1 : -1;
  float v = gradosPorSeg * DEG_TO_RAD * B_DEL / 2;            // [m/s] de cada motriz delantera
  fijarVelocidades(-dirGir * v, dirGir * v, servoGrados);  // soloDel: traseras PWM 0, servo donde está
  pwmMin = constrain(piso, 0, 255);                         // fuerza: el PID nunca baja de aquí
  pasoGirMs = (uint32_t)(1000.0f / gradosPorSeg);          // 1° por paso
  tGir = millis();
  estGir = G_ARRANQUE;
  enviar("# G: %.1f° -> %.1f° a %.0f °/s, delanteras %.3f m/s, PWM >= %d\n", d0, deltaMeta, gradosPorSeg, v, pwmMin);
}

// ---------- Manejo simple (comando "M <pwm> <δ°>"), provisional hasta calibrar la fase 2 ----------
// Las 4 ruedas al mismo PWM, sin PID, y el GIRADOR va hacia δ a GIRO_VEL_DEF °/s (despacio).
// ponytail: sin velocidad por rueda según su radio de giro (fase 2): en curva las ruedas se arrastran.
bool manejando = false;
float deltaManejo = 0;
uint32_t tManejo = 0;

void manejar(int pwmTodas, float delta) {
  if (paro) return;
  fijarPwm(pwmTodas, pwmTodas, servoGrados);  // el servo se queda donde está...
  soloDel = false;                            // ...pero se mueven las 4 ruedas
  deltaManejo = constrain(delta, -DELTA_MAX, DELTA_MAX);
  if (!manejando) tManejo = millis();
  manejando = true;
}

// Sostener rumbo en M: con δ = 0 y avanzando, si θ se aleja más de RUMBO_TOL del rumbo con el que
// arrancó derecho, el GIRADOR corrige RUMBO_KP·(exceso). Compensa el juego mecánico del servo.
// Solo para el comando M: la autonomía (esquive) ya manda su propio δ con sostenerRumbo = false.
bool sostenerRumbo = false, rumboFijado = false;
float rumboManejo = 0;

void actualizarManejo(uint32_t ahora) {
  if (!manejando) return;
  if (paro) { manejando = false; return; }
  float paso = GIRO_VEL_DEF * (ahora - tManejo) / 1000.0f;
  tManejo = ahora;
  float meta = deltaManejo;
  int sentido = (pwmLado[0] > 0) - (pwmLado[0] < 0);
  if (sostenerRumbo && deltaManejo == 0 && sentido != 0) {
    if (!rumboFijado) { rumboManejo = theta; rumboFijado = true; }
    float err = (rumboManejo - theta) * RAD_TO_DEG;
    float exceso = err - constrain(err, -RUMBO_TOL, RUMBO_TOL);   // 0 dentro de la banda muerta
    meta = constrain(sentido * RUMBO_KP * exceso, -DELTA_MAX, DELTA_MAX);  // en reversa el giro se invierte
  } else {
    rumboFijado = false;   // al girar a propósito o detenerse, el siguiente tramo recto toma rumbo nuevo
  }
  float d = deltaActual();
  ponerServo(servoDe(d + constrain(meta - d, -paso, paso)));
}

void actualizarGirador(uint32_t ahora) {
  if (estGir == G_QUIETO) return;
  if (paro) { estGir = G_QUIETO; return; }
  if (estGir == G_ARRANQUE) {                              // deja que las ruedas arranquen antes de mover el servo
    if (ahora - tGir >= GIRO_ARRANQUE_MS) { estGir = G_GIRANDO; tGir = ahora; }
    return;
  }
  if (ahora - tGir < pasoGirMs) return;
  tGir += pasoGirMs;
  float d = deltaActual() + dirGir;
  bool fin = dirGir > 0 ? d >= deltaMeta : d <= deltaMeta;
  if (fin) d = deltaMeta;
  ponerServo(servoDe(d));
  if (fin) {
    fijarVelocidades(0, 0, servoGrados);                   // ruedas a 0, el servo se queda en δ
    estGir = G_QUIETO;
    enviar("# G: listo en %.1f°\n", d);
  }
}
