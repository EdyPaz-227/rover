// lidar_pasos.ino — Prueba por pasos de la torreta LiDAR (ESP32 + A4988 + NEMA17 + TF-Luna por I2C).
// Cambia PASO, sube el sketch y abre el Monitor Serie a 115200 (fin de línea: "Sin ajuste de línea").
//   PASO 1: solo el motor. Los engranes giran a 1 vuelta/s (sin sensor).
//   PASO 2: solo el TF-Luna por I2C. Driver apagado (motor libre). Imprime la distancia en cm.
//   PASO 3: las dos cosas. Gira mientras lee e imprime ángulo + distancia.
//
// Comandos por el Monitor Serie (PASO 1 y 3):
//   e = habilitar driver (motor con fuerza)      d = deshabilitar driver (motor libre, se gira a mano)
//   c = girar continuo (con rampa)               p = parar (el motor se queda frenado)
//   v = dar UNA vuelta exacta y parar (calibrar PASOS_VUELTA)
//   z = el ángulo actual pasa a ser 0° (calibrar el frente del rover)
//
// Core esp32 3.x.
#include <Wire.h>
// #include <ESP32Servo.h>   // SERVO: descomentar cuando se use (instalar "ESP32Servo" en el Library Manager)

const int PASO = 3;

// ---------- Pines (ESP32 DevKit) ----------
const int PIN_SDA  = 21, PIN_SCL = 22;   // I2C del TF-Luna        (H3 pin 8 y 7)
const int PIN_STEP = 23;                  // STEP del A4988         (H3 pin 5)
const int PIN_DIR  = 5;                 // DIR del A4988          (H3 pin 4)
const int PIN_EN   = 16;                 // ENABLE del A4988       (H3 pin 6) activo en BAJO: LOW = encendido
const int PIN_SERVO = 17;                // SERVO: señal           (H3 pin 9) — aún sin usar

// ---------- TF-Luna (I2C, pin 5 del Luna a GND) ----------
const uint8_t LUNA_ADDR  = 0x10;
const int     FUERZA_MIN = 100;      // < 100 o 65535 => lectura no confiable (no mide bien a menos de ~20 cm)

// ---------- Mecánica (CALIBRAR) ----------
// A4988: MS1=ON, MS2=ON, MS3=OFF => 1/8 de micropaso.
const int      MICROPASOS     = 2;               // 1 = paso completo, 2, 4, 8 o 16 (debe coincidir con el DIP)
const int      DIENTES_MOTOR  = 20;              // engrane en el eje del NEMA
const int      DIENTES_ESPEJO = 30;              // engrane del espejo
const int      PASOS_VUELTA   = 200 * MICROPASOS * DIENTES_ESPEJO / DIENTES_MOTOR;   // pulsos por vuelta del ESPEJO (= 2400)
const float    MS_VUELTA      = 3000.0f;         // [ms] por vuelta del espejo (3 s = 20 rpm). Menor = más rápido
const uint32_t RAMPA_MS       = 1000;            // arranque suave
const float    RHO_OFS_CM     = 4.7f;            // [cm] distancia Luna -> espejo (47 mm); se resta a TODA lectura
const bool     DIR_NORMAL   = true;              // false = invierte el sentido de giro

// ---------- SERVO (sección reservada, sin usar) ----------
// const int SERVO_NEUTRO = 90;     // [°] posición de reposo
// const int SERVO_MIN = 50, SERVO_MAX = 130;   // límites de barrido
// Servo servo;

const float PERIODO_US = MS_VUELTA * 1000.0f / (2 * PASOS_VUELTA);

hw_timer_t *timer;
volatile uint32_t pasos = 0;
volatile uint32_t objetivo = 0;   // 0 = sin límite; si no, el ISR deja de dar pasos al llegar
volatile bool nivel = false;
bool girando = false, habilitado = false;
uint32_t ceroPasos = 0;           // posición que se toma como 0°
uint32_t tArranque;

void IRAM_ATTR alTimer() {
  if (objetivo && pasos >= objetivo) return;   // modo "una vuelta": ya llegó
  nivel = !nivel;
  digitalWrite(PIN_STEP, nivel);
  if (nivel) pasos++;
}

void ponerPeriodo(float frac) {
  timerWrite(timer, 0);
  timerAlarm(timer, (uint64_t)(PERIODO_US / frac), true, 0);
}

void habilitar(bool on) {
  habilitado = on;
  digitalWrite(PIN_EN, on ? LOW : HIGH);   // EN activo en BAJO
}

void arrancar(uint32_t limite) {   // limite = pasos a dar (0 = continuo)
  habilitar(true);
  objetivo = limite ? pasos + limite : 0;
  tArranque = millis();
  ponerPeriodo(0.1f);
  timerStart(timer);
  girando = true;
}

void parar() {
  timerStop(timer);
  girando = false;
  objetivo = 0;
}

float anguloActual() {
  uint32_t p = pasos;
  return ((p + PASOS_VUELTA - ceroPasos % PASOS_VUELTA) % PASOS_VUELTA) * 360.0f / PASOS_VUELTA;
}

bool leerLuna(int &dist, int &fuerza) {
  Wire.beginTransmission(LUNA_ADDR);
  Wire.write((uint8_t)0x00);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)LUNA_ADDR, 4) != 4) return false;
  uint8_t b[4];
  for (int i = 0; i < 4; i++) b[i] = Wire.read();
  dist = b[0] | b[1] << 8;
  fuerza = b[2] | b[3] << 8;
  return true;
}

void escanearI2C() {
  Serial.print("# I2C encontrados:");
  bool luna = false;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); if (a == LUNA_ADDR) luna = true; }
  }
  Serial.println();
  Serial.println(luna ? "# TF-Luna detectado en 0x10" : "# NO aparece 0x10: pin 5 a GND? SDA/SCL? 5 V? pull-ups 4.7k a 3V3?");
}

void atenderComandos() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (PASO == 2) return;   // en el PASO 2 el motor no se usa
  switch (c) {
    case 'e': habilitar(true);  Serial.println("# driver HABILITADO (motor con fuerza)"); break;
    case 'd': parar(); habilitar(false); Serial.println("# driver DESHABILITADO (motor libre)"); break;
    case 'c': arrancar(0); Serial.println("# girando continuo"); break;
    case 'p': parar(); Serial.println("# parado (frenado)"); break;
    case 'v': arrancar(PASOS_VUELTA); Serial.printf("# dando 1 vuelta (%d pasos)...\n", PASOS_VUELTA); break;
    case 'z': ceroPasos = pasos; Serial.println("# este ángulo ahora es 0°"); break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.printf("# PASO %d\n", PASO);

  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);
  pinMode(PIN_EN, OUTPUT);
  digitalWrite(PIN_DIR, DIR_NORMAL ? HIGH : LOW);
  habilitar(false);                  // arranca apagado

  if (PASO >= 2) {
    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(100000);
    Wire.setTimeOut(50);
    escanearI2C();
  }

  // SERVO: descomentar cuando se use
  // servo.attach(PIN_SERVO);
  // servo.write(SERVO_NEUTRO);

  if (PASO != 2) {
    timer = timerBegin(1000000);     // 1 MHz => alarma en µs (API core 3.x)
    timerAttachInterrupt(timer, &alTimer);
    timerStop(timer);
    arrancar(0);                     // gira continuo desde el inicio
    Serial.printf("# %d pulsos por vuelta del espejo (%d micropasos, %d:%d dientes), %.1f s por vuelta\n",
                  PASOS_VUELTA, MICROPASOS, DIENTES_ESPEJO, DIENTES_MOTOR, MS_VUELTA / 1000);
    Serial.println("# comandos: e d c p v z");
  }
}

void loop() {
  static uint32_t tRampa = 0, tLuna = 0, tPrint = 0;
  static int dist = 0, fuerza = 0;
  static bool valida = false, i2cOk = true;
  uint32_t ahora = millis();

  atenderComandos();

  if (PASO != 2 && girando) {
    // Rampa del motor
    uint32_t t = ahora - tArranque;
    if (t <= RAMPA_MS + 50 && ahora - tRampa >= 50) {
      tRampa = ahora;
      ponerPeriodo(constrain((float)t / RAMPA_MS, 0.1f, 1.0f));
    }
    // Fin del modo "una vuelta"
    if (objetivo && pasos >= objetivo) {
      parar();
      Serial.println("# vuelta terminada: ¿el engrane/espejo quedó justo donde empezó?");
    }
  }

  // SERVO: aquí iría el barrido o el control del servo
  // servo.write(...);

  // Lectura del Luna a 100 Hz (PASO 2 y 3)
  if (PASO >= 2 && ahora - tLuna >= 10) {
    tLuna = ahora;
    int d, f;
    i2cOk = leerLuna(d, f);
    valida = i2cOk && d > 0 && f >= FUERZA_MIN && f != 65535;
    if (valida) { dist = d; fuerza = f; }
  }

  // Impresión legible: 5 veces por segundo
  if (ahora - tPrint >= 200) {
    tPrint = ahora;
    if (PASO == 1) {
      Serial.printf("# %s, %s, angulo %.1f°\n", habilitado ? "habilitado" : "libre",
                    girando ? "girando" : "quieto", anguloActual());
    } else if (!i2cOk) {
      Serial.println("# TF-Luna no responde por I2C");
    } else if (!valida) {
      Serial.println("Sin lectura valida (muy cerca, muy lejos o señal debil)");
    } else {
      float real = dist - RHO_OFS_CM;   // el Luna mide Luna->espejo->objeto; se quita el tramo Luna->espejo
      if (PASO == 2) Serial.printf("Distancia: %.1f cm (bruta %d cm, fuerza %d)\n", real, dist, fuerza);
      else Serial.printf("Angulo: %5.1f grados | Distancia: %.1f cm\n", anguloActual(), real);
    }
  }
}
