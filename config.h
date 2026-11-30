// config.h — TODOS los parámetros del rover. Nada de números mágicos en la lógica.
#pragma once

// ---------- Geometría ----------
const float L = 0.35f;   // eje trasero -> eje de las motrices delanteras [m] (medido 2026-11-30)
const float B = 0.3225f; // ancho de vía [m]: promedio de trasero (0.305) y delantero (B_DEL), para χ
const float B_DEL = 0.34f; // ancho de vía delantero [m] (GIRADOR), centro a centro de huella
const float LW = 0.24f;  // eje trasero -> eje vertical del servo del GIRADOR [m] (medido 2026-11-30)
const float E = L - LW;  // eje del servo -> eje de las motrices delanteras [m] (= 0.11, se deriva de L y LW)
const float R = 0.041f; // radio de llanta [m] (diámetro 82 mm medido 2026-11-30; confirmar rodando 10 vueltas)

// ---------- Encoder (GM25-370, 1 solo canal) ----------
// Hoja de datos: 493.9 PPR en la flecha de salida (11 PPR x 45:1), ±10%.
// Contamos AMBOS flancos (CHANGE) del canal A => CPR = 2 * 493.9.
// Si la distancia medida no cuadra, dale 10 vueltas a mano a la llanta y ajusta.
const float CPR = 2 * 493.9f;  // cuentas por vuelta de LLANTA

// ---------- Calibración de χ (se usará en la rutina de calibración) ----------
const float SPEEDS[] = {0.15f, 0.25f, 0.35f};  // [m/s]
const float T_TURN = 3.0f;                     // [s]
const int   N_REPS = 3;

// ---------- Control ----------
const float V_MAX     = 0.49f;  // [m/s] PWM 255, ruedas al aire (2026-11-16: 0.72 con R=0.06, reescalado a R=0.041)
// Valores de fábrica. Las ganancias por rueda se ajustan desde panel.py y se guardan en flash (W);
// "D" vuelve a estos valores. Sintonizados 2026-11-16 (ruedas al aire): sobrepaso <= 12 %, error < 1.3 %.
// KFF NO es 255/V_MAX: la curva PWM->v no es lineal (zona muerta ~50-75 PWM); 230 es el mejor valor único.
// 2026-11-30: KFF/KP/KI reescalados ×0.06/0.041 al corregir R (mismo comportamiento físico).
const float KFF       = 337.0f;  // feedforward PWM por m/s (antes 230 con R=0.06)
const float KP        = 293.0f;  // antes 200
const float KI        = 878.0f;  // antes 600
const uint32_t DT_MS  = 50;      // periodo de control (20 Hz; con 1 canal más rápido = poca resolución)

// ---------- Seguridad ----------
const int      PWM_MOVER       = 120;   // PWM con el que la rueda YA debería girar
const uint32_t ENC_TIMEOUT_MS  = 500;   // encoder sin cuentas con PWM >= PWM_MOVER => paro
const uint32_t SAT_TIMEOUT_MS  = 300;   // PWM al tope y sin llegar al setpoint => saturada
const float    SAT_TOL         = 0.05f; // [m/s] tolerancia para "alcanzó setpoint"
const uint32_t CMD_TIMEOUT_MS  = 1000;  // sin comandos (Serial o ESP-NOW) => paro (se pierde el enlace)
const int      IMU_FALLOS_MAX  = 5;     // lecturas I2C fallidas seguidas => paro

// ---------- IMU GY-87 (MPU6050: giro Z. Magnetómetro: mag.h, calibración desde panel.py) ----------
const uint32_t IMU_DT_US = 5000;   // lectura del giroscopio a 200 Hz (DLPF a 44 Hz)
const uint32_t BIAS_MS   = 1000;   // tiempo en reposo para medir el bias antes de cada prueba
const float GYRO_SIGNO   = 1.0f;   // +1 si Z de la IMU apunta hacia ARRIBA; -1 si está de cabeza
                                   // (antihorario visto desde arriba = θ positivo)

// ---------- Lidar TF-Luna en torreta (espejo FIJO a 45° => escaneo 2D horizontal) ----------
// A4988: MS1=H, MS2=L, MS3=L => 1/2 micropaso (MICROPASOS debe coincidir). SLEEP puenteado con RESET. Vref según tu placa.
// El motor solo gira con el flujo L activo (F L); en los demás flujos el driver queda apagado.
// Valores probados en hardware con lidar_pasos3.ino.
const int      MICROPASOS      = 2;                // 1, 2, 4, 8 o 16 (igual que MS1..MS3 del A4988)
const int      DIENTES_MOTOR   = 20;               // engrane en el eje del NEMA
const int      DIENTES_ESPEJO  = 30;               // engrane del espejo
const int      PASOS_VUELTA    = 200 * MICROPASOS * DIENTES_ESPEJO / DIENTES_MOTOR;  // pulsos por vuelta del ESPEJO (600)
const float    MS_VUELTA       = 3000.0f;          // [ms] por vuelta del espejo (3 s = 20 rpm). Menor = más rápido
const bool     DIR_LIDAR       = true;             // false = invierte el sentido de giro de la torreta
const uint32_t RAMPA_MS        = 1000;             // arranque suave del stepper (si pierde pasos, súbelo)
const float    THETA_OFS_LIDAR = 0.0f;             // [°] ajuste fino del 0 (el grueso se hace con J/Z)
const float    RHO_OFS_CM      = 4.7f;             // [cm] distancia del Luna al espejo (47 mm); se resta a toda lectura
const uint32_t LUNA_PERIODO_MS = 10;               // lectura I2C cada 10 ms (el Luna mide a 100 Hz)
const int      FUERZA_MIN      = 100;              // hoja de datos: < 100 o 65535 => lectura no confiable
const uint32_t LUNA_TIMEOUT_MS = 500;              // sin respuesta I2C => aviso (no detiene el rover)
const int      LIDAR_PTS_LINEA = 10;               // puntos por línea "L,..." (menos líneas por el enlace)
// Barrido de ida y vuelta al frente, ±LIDAR_BARRIDO grados desde el 0 (a la velocidad de MS_VUELTA:
// ±60° => 1 s por pasada, el frente se ve ~3 veces más seguido que dando la vuelta). 0 = vuelta completa.
// El 0 (frente) se pone a mano: panel, pestaña Lidar, botones ◀ ▶ y "Fijar 0" (comandos J y Z).
// Al apagar el lidar la torreta se estaciona en 0, así el cero sobrevive a un reinicio.
// Si un objeto a la IZQUIERDA del rover sale abajo (y < 0) en el panel, cambia DIR_LIDAR.
const int      LIDAR_BARRIDO   = 60;               // [°] a cada lado del frente
const int      SECTOR_DEG      = 5;                // [°] sectores de la "memoria" de obstáculos del esquive
const int      LIDAR_LEJOS_CM  = 800;              // lectura sin eco (fuerza baja) = libre hasta aquí

// ---------- Enlace ----------
const bool USAR_ESPNOW = true;    // true = USB y ESP-NOW a la vez. false = solo USB.

// ---------- ESP-NOW ----------
// MAC del maestro (el ESP conectado a la PC). FF:FF... = broadcast: funciona sin configurar nada.
// Con la MAC real (la imprime el maestro al arrancar) ESP-NOW confirma la entrega y reintenta.
uint8_t MAC_MAESTRO[6] = {0x1C, 0xC3, 0xAB, 0xB4, 0xE4, 0x8C};  // maestro actual (2026-11-30; antes 20:50:0D:31:07:C8)

// ---------- Pines ESP32 DevKit 30 pines ----------
// Un L298N por lado. IN1+IN3 puenteados a un pin, IN2+IN4 a otro, ENA y ENB separados (PWM por rueda).
// Quitar los jumpers de ENA/ENB del L298N. GND común ESP32 <-> L298N.
const int PIN_IZQ_A  = 25;  // IN1+IN3 lado izquierdo
const int PIN_IZQ_B  = 26;  // IN2+IN4 lado izquierdo
// Lado derecho invertido en software (sus motores giraban al revés): A=33, B=32. El cableado no cambia.
const int PIN_DER_A  = 33;  // IN2+IN4 lado derecho
const int PIN_DER_B  = 32;  // IN1+IN3 lado derecho
// Orden de ruedas en todos los arreglos: 0=DI (del. izq), 1=TI (tras. izq), 2=DD (del. der), 3=TD (tras. der)
const int PIN_EN[4]  = {27, 14, 13, 4};
// 34/35/36/39 son solo-entrada y SIN pull-up interno: si el encoder no trae pull-up, poner 10k a 3.3V.
const int PIN_ENC[4] = {34, 35, 36, 39};
// Bus I2C compartido: GY-87 (MPU6050 0x68 + magnetómetro por bypass) y TF-Luna (0x10).
const int PIN_SDA = 21, PIN_SCL = 22;
const uint32_t I2C_HZ = 100000;  // 100 kHz: así jaló el TF-Luna en lidar_pasos3.ino
const uint8_t LUNA_DIR = 0x10;  // TF-Luna en modo I2C: su pin 5 (CFG) a GND => arranca en I2C
// A4988. 5 es pin de arranque (DIR sin pulsos no mueve nada). EN en 16: sin función de arranque.
const int PIN_STEP = 23, PIN_DIR = 5, PIN_STEP_EN = 16;
// GPS GT-U7 en UART1.
const int PIN_GPS_RX = 19;        // RX del ESP32 <- TX del GPS
const int PIN_GPS_TX = 18;        // TX del ESP32 -> RX del GPS (opcional)
const uint32_t GPS_BAUD = 9600;   // fábrica del GT-U7
// Servo MG995 (180°) de giro, montado de cabeza. Alimentarlo con 5-6 V APARTE (GND común), no del ESP32.
const int PIN_SERVO = 17;
// 0 = botón BOOT y 2 = LED de la placa: autonomía (ver abajo). NO usar 12 (en alto no bootea) ni 15.

// ---------- Servo de giro (teclas A/D del panel) ----------
// Con A/D el panel manda "V vL vR <grados>": servo a ese ángulo, solo giran las DELANTERAS, traseras PWM 0.
// Sin ángulo (W/S, S, paro, calibración) el servo vuelve a SERVO_CENTRO.
const float    SERVO_CENTRO = 90.0f;  // [°] reposo
const float    SERVO_GIRO   = -45.0f; // [°] desde el centro con A (D = el opuesto). Negativo si gira al revés
                                      // (está de cabeza). El panel lo lee de aquí y se ajusta en vivo.
const uint32_t SERVO_US_MIN = 500;    // [µs] pulso a 0°   (MG995: ~500-2500; si zumba en un extremo, ciérralo)
const uint32_t SERVO_US_MAX = 2500;   // [µs] pulso a 180°

// ---------- GIRADOR, fase 1 (comando G, girador.h): girar el GIRADOR con el rover quieto ----------
const float    GIRADOR_SIGNO    = -1.0f;  // +1 si "G 20" gira el GIRADOR a la IZQUIERDA; -1 si va a la derecha
const float    DELTA_MAX        = 40.0f;  // [°] límite mecánico del GIRADOR desde el centro
const float    GIRO_VEL_DEF     = 40.0f;  // [°/s] velocidad del servo si G no la trae
const float    GIRO_VEL_MIN     = 10.0f;  // [°/s] límites (la maniobra no se corta por falta de enlace)
const float    GIRO_VEL_MAX     = 90.0f;
const uint32_t GIRO_ARRANQUE_MS = 250;    // [ms] delanteras girando antes de mover el servo
const int      GIRO_PWM_MIN     = 220;    // PWM mínimo de las delanteras durante G mientras van más lentas que su
                                          // setpoint (fuerza de arranque). A ω·B/2 ≈ 0.12 m/s el PID solo no las mueve;
                                          // en el piso arrancan desde 0.35 m/s = KFF·0.35 + KP·0.35 ≈ 220 (2026-11-30).
                                          // El 3er número de G lo cambia sin reflashear.

// ---------- Sostener rumbo en manejo simple (comando M con δ = 0, girador.h) ----------
// El servo tiene juego y el rover se va de lado. Con δ = 0 el giroscopio vigila θ: dentro de ±RUMBO_TOL
// no hace nada; fuera, el GIRADOR corrige RUMBO_KP grados por cada grado de exceso (hasta DELTA_MAX).
// Si en vez de corregir se tuerce MÁS, pon RUMBO_KP negativo. "B" con el rover quieto reduce la deriva.
const float    RUMBO_TOL = 5.0f;   // [°] banda muerta (desvío tolerado sin corregir)
const float    RUMBO_KP  = 1.5f;   // [° de GIRADOR por ° de desvío fuera de la banda]

// ---------- Esquive autónomo (comando A, esquive.h) ----------
// Avanza manteniendo el rumbo (giroscopio). Si hay algo en el pasillo del frente, gira ESQ_ANGULO hacia el
// lado más libre; cuando el camino en el rumbo ORIGINAL queda libre y avanzó ESQ_EXTRA, vuelve a ese rumbo
// y sigue derecho, desplazado (no regresa a la línea de antes).
const float    ESQ_DIST    = 0.80f;   // [m] obstáculo en el pasillo a menos de esto => esquivar
const float    ESQ_PARO    = 0.30f;   // [m] obstáculo a menos de esto => frena y espera a que se quite
const float    ESQ_MARGEN  = 0.10f;   // [m] a cada lado del ancho del rover (B_DEL) en el pasillo
const float    ESQ_ANGULO  = 45.0f;   // [°] cuánto se desvía del rumbo para esquivar (< LIDAR_BARRIDO)
const float    ESQ_EXTRA   = 0.35f;   // [m] avance extra con el camino ya libre antes de regresar (~L)
const float    ESQ_KP      = 1.0f;    // [° de GIRADOR por ° de error de rumbo]
const uint32_t ESQ_DATO_MS = 2500;    // sector del lidar más viejo que esto no cuenta
const float    ESQ_FRESCOS = 0.7f;    // fracción de sectores frescos para moverse (si no, espera al lidar)
const uint32_t ESQ_ESPERA_MS = 2000;  // parado por obstáculo más de esto => se hace para atrás
const float    ESQ_REVERSA = 0.30f;   // [m] cuánto retrocede (recto, a ciegas: el lidar solo ve al frente)

// ---------- Autonomía sin PC ----------
// Botón BOOT de la placa: inicia/detiene la autonomía (si hay paro, lo rearma y arranca). No apretarlo al
// encender (entra a modo descarga). Autónomo, el rover NO para si se pierde el enlace; sí con S/Esc o BOOT.
const int      PIN_BOTON      = 0;     // botón BOOT del DevKit
const int      PIN_LED        = 2;     // LED de la placa: prendido = autónomo, parpadea = paro
const int      AUTO_PWM       = 200;   // PWM de avance al arrancar con el botón
const uint32_t AUTO_ESPERA_MS = 1500;  // tras apretar BOOT, para quitar la mano antes de medir el bias

// ---------- Confirmación de movimiento (acelerómetro del MPU6050, imu.h) ----------
const uint32_t MOV_VENTANA_MS = 1000;  // al arrancar, integra la aceleración este tiempo
const float    MOV_V_MIN      = 0.10f; // [m/s] solo juzga si los encoders dicen más que esto
const float    MOV_FRAC       = 0.30f; // el chasis debe ganar al menos esta fracción de la vel. de encoders
const float    MOV_SUELTA     = 1.5f;  // rueda > esto × la mediana con el mismo PWM => aviso de llanta suelta
const float    ACC_TAU        = 0.5f;  // [s] el "cero" del acelerómetro se reajusta solo cuando está quieto
