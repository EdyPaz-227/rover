# Conexiones — Rover de Horak

Fuente de verdad de los pines: `config.h`. Si cambias un pin allá, actualiza esta hoja.
Placa: **ESP32 DevKit 30 pines**. **GND común entre todo** (ESP32, L298N, A4988, servo, GPS, sensores).

## Resumen por pin del ESP32

| GPIO | Va a | Notas |
|---|---|---|
| 4  | EN rueda TD (L298N der.) | PWM |
| 5  | DIR A4988 | pin de arranque; sin pulsos no mueve nada |
| 13 | EN rueda DD (L298N der.) | PWM |
| 14 | EN rueda TI (L298N izq.) | PWM |
| 16 | EN A4988 | activo en BAJO |
| 17 | Señal servo MG995 | servo alimentado aparte |
| 18 | RX del GPS | TX del ESP32 (opcional) |
| 19 | TX del GPS | RX del ESP32 (UART1, 9600) |
| 21 | SDA | GY-87 + TF-Luna |
| 22 | SCL | GY-87 + TF-Luna |
| 23 | STEP A4988 | |
| 25 | IN1+IN3 L298N izq. | |
| 26 | IN2+IN4 L298N izq. | |
| 27 | EN rueda DI (L298N izq.) | PWM |
| 32 | IN1+IN3 L298N der. | |
| 33 | IN2+IN4 L298N der. | |
| 34 | Encoder A rueda DI | solo entrada, sin pull-up |
| 35 | Encoder A rueda TI | solo entrada, sin pull-up |
| 36 (VP) | Encoder A rueda DD | solo entrada, sin pull-up |
| 39 (VN) | Encoder A rueda TD | solo entrada, sin pull-up |
| 0  | Botón BOOT de la placa | inicia/detiene la autonomía; no apretarlo al encender |
| 2  | LED de la placa | prendido = autónomo, parpadea = paro |
| 12, 15 | **no usar** | 12 en alto no bootea |

Ruedas: **DI** = delantera izq., **TI** = trasera izq., **DD** = delantera der., **TD** = trasera der.

## Motores — 2× L298N (uno por lado)

| L298N izquierdo | ESP32 | | L298N derecho | ESP32 |
|---|---|---|---|---|
| IN1 + IN3 (puenteados) | 25 | | IN1 + IN3 (puenteados) | 32 |
| IN2 + IN4 (puenteados) | 26 | | IN2 + IN4 (puenteados) | 33 |
| ENA → motor DI | 27 | | ENA → motor DD | 13 |
| ENB → motor TI | 14 | | ENB → motor TD | 4 |
| GND | GND | | GND | GND |

- **Quita los jumpers de ENA/ENB.**
- OUT1/OUT2 = motor delantero, OUT3/OUT4 = motor trasero. Si una rueda gira al revés, invierte sus 2 cables en el OUT.
- 12 V de la batería a la entrada de 12 V de cada L298N.

## Encoders GM25-370 (solo canal A)

| Encoder | Conexión |
|---|---|
| VCC | 3.3 V (así la señal no pasa de 3.3 V) |
| GND | GND |
| Canal A | GPIO 34 / 35 / 36 / 39 (DI / TI / DD / TD) |
| Canal B | sin conectar |

- Si el encoder no trae pull-up: **10 kΩ del canal A a 3.3 V** (estos pines no tienen pull-up interno).

## Bus I2C (21 SDA / 22 SCL)

| GY-87 | ESP32 |
|---|---|
| VCC | 5 V o 3.3 V (trae regulador) |
| GND | GND |
| SDA | 21 |
| SCL | 22 |

| TF-Luna (pin) | Conexión |
|---|---|
| 1 — VCC | 5 V |
| 2 — SDA | 21 |
| 3 — SCL | 22 |
| 4 — GND | GND |
| 5 — CFG | **GND** (para que arranque en modo I2C, dir. 0x10) |
| 6 — MUX | sin conectar |

Direcciones: MPU6050 0x68, magnetómetro por el bypass del MPU (QMC 0x0D / HMC 0x1E), TF-Luna 0x10.

## Lidar — A4988 (stepper de la torreta)

| A4988 | Conexión |
|---|---|
| STEP | 23 |
| DIR | 5 |
| ENABLE | 16 |
| MS1 | VDD (alto) |
| MS2 | GND (bajo) |
| MS3 | GND (bajo) → 1/2 micropaso (`MICROPASOS = 2` en config.h) |
| RESET ↔ SLEEP | puenteados entre sí |
| VDD / GND | 3.3 V / GND |
| VMOT / GND | alimentación del motor + capacitor de 100 µF cerca |
| 1A 1B / 2A 2B | bobinas del stepper |

- Ajusta el Vref según tu placa antes de conectar el motor.

## GPS GT-U7 (UART1, 9600)

| GT-U7 | ESP32 |
|---|---|
| VCC | 5 V o 3.3 V |
| GND | GND |
| TX | 19 |
| RX | 18 (opcional) |

## Servo MG995 de giro

| Servo | Conexión |
|---|---|
| Señal (naranja) | 17 |
| + (rojo) | **5–6 V aparte**, no del ESP32 |
| − (café) | GND común |

## Maestro (puente con la PC)

Solo un ESP32 conectado a la PC por USB. No lleva más conexiones.
