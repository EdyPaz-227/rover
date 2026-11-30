# Giro del rover con el GIRADOR

Contexto para Claude Code: **solo el problema del giro y su solución**. El resto del firmware del rover ya está hecho; esto es únicamente la lógica para dar vuelta. El código de abajo es un primer borrador sin compilar ni probar.

## Configuración relevante para el giro

- **Adelante:** el GIRADOR, un módulo que gira sobre un eje vertical movido por un servo. Lleva un bogie por lado (pivote libre), cada uno con dos llantas:
  - la motriz, la más adelantada;
  - la pasiva, la del medio, sin motor.
- **Atrás:** 2 llantas motrices fijas al chasis.
- 4 motores DC en total: TI, TD (traseras) y DI, DD (delanteras del GIRADOR), con puentes H tipo L298N.

## El problema

Al girar "a lo tanque" (un lado hacia adelante y el otro hacia atrás), las patas del GIRADOR se mueven raro y a veces se levantan.

**Causa 1: la tracción voltea el bogie.** La motriz empuja el piso a una altura h por debajo del pivote del bogie, y eso hace girar el bogie:

```
N_pasiva − N_motriz = 2·F·h / L
```

h = altura del pivote sobre el piso, L = distancia entre los ejes de las dos llantas del bogie, F = fuerza de tracción.

- **Lado que avanza:** la motriz se descarga y patina. Este efecto se limita solo.
- **Lado que retrocede:** la motriz se carga más, agarra más, empuja más y se carga todavía más. Si μ·h/L ≥ 1, el bogie gira hasta levantar la pasiva (μ es la fricción llanta-piso, 0.7 a 1 con hule).
- En un giro a lo tanque siempre hay un lado en reversa. Por eso un bogie se va para un lado y el otro para el lado contrario.

**Causa 2: el giro a lo tanque arrastra las llantas.** Con 6 llantas y un rover largo, casi todas se arrastran de lado. Los motores piden mucha fuerza para vencer ese arrastre, F crece y la causa 1 empeora. Además, el arrastre lateral empuja el GIRADOR, fuerza el servo y tuerce las juntas que tengan juego.

## Soluciones (sin hacer rígidas las patas)

1. **Girar con el servo y no a lo tanque**, con la velocidad de cada motor según su radio de giro. Es la que se implementa aquí.
2. **Rampa de aceleración** en el PWM, sobre todo en el lado que va en reversa: el pico de arranque es lo que más voltea los bogies. Incluida en el código.
3. Topes de ±15 a 20° en el pivote del bogie (mecánico).
4. Rondana de fricción o resorte de centrado en el pivote (mecánico).
5. Rodamiento tipo lazy susan para que el servo solo dé el giro y no cargue peso (mecánico).
6. Bajar el pivote o alargar el bogie para que μ·h/L < 0.6 (rediseño).

Las 3 a 6 son mecánicas y no tocan el código.

## Maniobra en dos fases

### Fase 1: girar el GIRADOR con el rover quieto
- Traseras frenadas: freno activo del L298N, IN1 = IN2 = HIGH.
- El servo se mueve **1° por paso** a una velocidad fija ω (por defecto 40 °/s) para conocer su velocidad.
- Las motrices delanteras **no se quedan quietas**. Recorren un arco de radio b/2 alrededor del eje del servo, así que van en sentidos opuestos a **ω·b/2**.
  - Giro a la izquierda (δ > 0): DI hacia atrás, DD hacia adelante.
  - Si se quedaran quietas, el servo tendría que arrastrar las 4 llantas del GIRADOR contra el piso.
- Queda un arrastre lateral residual de ω·e, porque las llantas están a una distancia e del eje del servo.

### Fase 2: avanzar con el GIRADOR fijo en δ
Con v = velocidad del centro del eje trasero:

```
R   = Lw / tan(δ)        // centro de giro sobre la línea del eje trasero (+ = izquierda)
rho = Lw / sin(δ)        // distancia del centro de giro al eje del servo
w   = v / R
TI = w·(R − b/2)    TD = w·(R + b/2)
DI = w·(rho − b/2)  DD = w·(rho + b/2)
```

- El desfase e de las motrices delanteras **no cambia** la velocidad de avance que hay que mandarles, porque el centro de giro está sobre la línea perpendicular al GIRADOR que pasa por su eje. Ese desfase solo agrega arrastre lateral.
- Radio mínimo de giro: Lw / tan(δ_max). Con esta maniobra no hay giro sobre su propio eje.
- Para enderezar se usa la misma fase 1 con δ = 0.

## Parámetros a ajustar

| Parámetro | Qué es | Valor actual |
|---|---|---|
| `LW` | eje trasero → eje vertical del servo (mm) | 300 (estimado) |
| `B` | ancho entre centros de llantas (mm) | 260 (estimado) |
| `E` | eje del servo → eje de la motriz delantera (mm) | 50 (estimado) |
| `V_MAX_MM_S` | velocidad de la llanta con PWM al 100 % | 300 (por medir) |
| `PWM_MIN` | PWM con el que el motor apenas arranca | 90 (por medir) |
| `RAMPA` | cambio máximo de comando cada 10 ms | 0.03 (~330 ms de 0 a 1) |
| `SERVO_CENTRO` | grados del servo con el GIRADOR derecho | 90 |
| `SERVO_SIGNO` | −1 si el GIRADOR gira al revés | 1 |
| `DELTA_MAX` | límite mecánico del GIRADOR (°) | 40 |
| `PINES` | {IN1, IN2, EN} por motor | de ejemplo |
| `SIGNO_MOTOR` | −1 en el motor que gire al revés | todos 1 |

## Qué falta para el giro

1. Integrar `girarGirador()`, `avanzarCurva()` y `detener()` en el firmware existente, usando sus pines y su manejo de motores y servo en vez de los de este borrador.
2. Compilar y revisar la API de LEDC del core 3.x (`ledcAttach(pin, freq, res)`, `ledcWrite(pin, duty)`).
3. Probar con el rover levantado: sentidos de giro, signos y que en la fase 1 las motrices delanteras acompañen al servo.
4. Sin encoders, el mismo PWM no da la misma velocidad en los 4 motores: si en la fase 2 sigue arrastrando, calibrar cada motor (PWM → mm/s).

## Código borrador (`rover_giro_girador_2026-11-29_2117.ino`)

```cpp
// Rover de Horak - giro en dos fases con el GIRADOR
// Fase 1: traseras frenadas, el servo gira el GIRADOR y las 2 motrices
//         delanteras giran en sentidos opuestos para acompañar el giro.
// Fase 2: las 4 motrices avanzan, cada una a la velocidad de su radio de giro.
// ESP32 (core Arduino 3.x) + puentes H tipo L298N. Servo por LEDC, sin librerías.

#include <Arduino.h>

// ---------- GEOMETRÍA (mm) - mídela en Fusion ----------
const float LW = 300.0;   // eje trasero -> eje vertical del servo
const float B  = 260.0;   // ancho entre centros de llantas (izq-der)
const float E  = 50.0;    // eje del servo -> eje de la motriz delantera, a lo largo del GIRADOR

// ---------- CALIBRACIÓN ----------
const float V_MAX_MM_S = 300.0;  // velocidad de la llanta con PWM al 100 % (mídela)
const int   PWM_MIN    = 90;     // PWM (0-255) por debajo del cual el motor no arranca
const float RAMPA      = 0.03;   // cambio máximo de comando por ciclo de 10 ms (~330 ms de 0 a 1)

// ---------- SERVO DEL GIRADOR ----------
const int   SERVO_PIN    = 13;   // AJUSTA
const float SERVO_CENTRO = 90.0; // grados del servo con el GIRADOR derecho
const float SERVO_SIGNO  = 1.0;  // pon -1 si al pedir giro a la izquierda gira a la derecha
const float DELTA_MAX    = 40.0; // límite mecánico del GIRADOR (grados)

// ---------- MOTORES: {IN1, IN2, EN} - AJUSTA ----------
enum { TI = 0, TD, DI, DD };     // trasera izq, trasera der, delantera izq, delantera der
const int PINES[4][3] = {
  {25, 26, 32},  // TI
  {27, 14, 33},  // TD
  {18, 19, 4},   // DI
  {21, 22, 5}    // DD
};
const float SIGNO_MOTOR[4] = {1, 1, 1, 1}; // pon -1 en el que gire al revés

float cmdActual[4] = {0, 0, 0, 0};   // -1 .. 1 (+ = hacia adelante)
float cmdMeta[4]   = {0, 0, 0, 0};
bool  freno[4]     = {false, false, false, false};
float deltaActual  = 0;              // grados, + = giro a la izquierda

// ---------- BAJO NIVEL ----------
void servoGrados(float delta) {
  float g = SERVO_CENTRO + SERVO_SIGNO * delta;
  float us = 500.0 + g / 180.0 * 2000.0;
  ledcWrite(SERVO_PIN, (uint32_t)(us / 20000.0 * 16383.0));   // 50 Hz, 14 bits
}

void aplicarMotor(int i) {
  const int *p = PINES[i];
  if (freno[i]) {                       // freno activo del L298N: IN1 = IN2 = HIGH
    digitalWrite(p[0], HIGH); digitalWrite(p[1], HIGH); ledcWrite(p[2], 255);
    return;
  }
  float c = cmdActual[i] * SIGNO_MOTOR[i];
  int pwm = 0;
  if (fabs(c) > 0.01) pwm = PWM_MIN + (int)((255 - PWM_MIN) * min(1.0f, fabsf(c)));
  digitalWrite(p[0], c > 0 ? HIGH : LOW);
  digitalWrite(p[1], c < 0 ? HIGH : LOW);
  ledcWrite(p[2], pwm);
}

// Llamar cada 10 ms: acerca cada motor a su meta con rampa
void actualizar() {
  for (int i = 0; i < 4; i++) {
    float d = cmdMeta[i] - cmdActual[i];
    cmdActual[i] += constrain(d, -RAMPA, RAMPA);
    aplicarMotor(i);
  }
}

void esperar(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) { actualizar(); delay(10); }
}

void velocidadLlanta(int i, float mm_s) {   // mm/s con signo -> comando -1..1
  freno[i] = false;
  cmdMeta[i] = constrain(mm_s / V_MAX_MM_S, -1.0, 1.0);
}

void frenar(int i) { cmdMeta[i] = 0; cmdActual[i] = 0; freno[i] = true; }

// ---------- FASE 1: girar el GIRADOR con el rover detenido ----------
// El servo se mueve a pasos de 1° para conocer su velocidad (omega).
// Cada motriz delantera recorre un arco de radio B/2 alrededor del eje del servo,
// así que va a omega·B/2, una hacia atrás y otra hacia adelante.
// Queda un arrastre lateral de omega·E en las 4 llantas del GIRADOR (pequeño si E es chico).
void girarGirador(float deltaMeta, float gradosPorSeg) {
  deltaMeta = constrain(deltaMeta, -DELTA_MAX, DELTA_MAX);
  frenar(TI); frenar(TD);
  float dir = deltaMeta > deltaActual ? 1 : -1;          // + = el GIRADOR gira a la izquierda
  float omega = gradosPorSeg * DEG_TO_RAD;               // rad/s
  float v = omega * B / 2.0;                             // mm/s de cada motriz delantera
  velocidadLlanta(DI, -dir * v);                         // giro a la izq: la izquierda retrocede
  velocidadLlanta(DD,  dir * v);                         //               la derecha avanza
  esperar(250);                                          // deja que la rampa llegue antes de mover el servo
  uint32_t paso_ms = (uint32_t)(1000.0 / gradosPorSeg);  // 1° por paso
  while (fabs(deltaMeta - deltaActual) >= 1.0) {
    deltaActual += dir;
    servoGrados(deltaActual);
    esperar(paso_ms);
  }
  deltaActual = deltaMeta; servoGrados(deltaActual);
  velocidadLlanta(DI, 0); velocidadLlanta(DD, 0);
  esperar(300);
  frenar(DI); frenar(DD);
}

// ---------- FASE 2: avanzar en curva con el GIRADOR fijo ----------
// v = velocidad del centro del eje trasero (mm/s). El CIR queda en la línea del eje trasero
// a R = LW / tan(delta); el GIRADOR está a rho = LW / sin(delta) del CIR.
// La velocidad de avance de cada motriz es exacta aunque esté a E del eje del servo:
// ese desfase solo agrega arrastre lateral, no cambia la velocidad que hay que mandar.
void avanzarCurva(float v, uint32_t ms) {
  for (int i = 0; i < 4; i++) freno[i] = false;
  if (fabs(deltaActual) < 0.5) {                         // recto
    for (int i = 0; i < 4; i++) velocidadLlanta(i, v);
  } else {
    float d = deltaActual * DEG_TO_RAD;
    float R = LW / tan(d);                               // + = CIR a la izquierda
    float rho = LW / sin(d);
    float w = v / R;                                     // rad/s del rover
    velocidadLlanta(TI, w * (R - B / 2));
    velocidadLlanta(TD, w * (R + B / 2));
    velocidadLlanta(DI, w * (rho - B / 2));
    velocidadLlanta(DD, w * (rho + B / 2));
  }
  esperar(ms);
}

void detener() {
  for (int i = 0; i < 4; i++) velocidadLlanta(i, 0);
  esperar(400);
  for (int i = 0; i < 4; i++) frenar(i);
  actualizar();
}

void setup() {
  for (int i = 0; i < 4; i++) {
    pinMode(PINES[i][0], OUTPUT); pinMode(PINES[i][1], OUTPUT);
    ledcAttach(PINES[i][2], 20000, 8);                  // 20 kHz, 8 bits
  }
  ledcAttach(SERVO_PIN, 50, 14);
  servoGrados(0);
  delay(1500);

  // Prueba: girar 30° a la izquierda, avanzar 2 s, enderezar y avanzar recto
  girarGirador(30, 40);      // 40 °/s
  avanzarCurva(120, 2000);   // 120 mm/s
  detener();
  girarGirador(0, 40);
  avanzarCurva(120, 1500);
  detener();
}

void loop() {}
```
