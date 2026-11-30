# Rover de Horak â€” calibraciÃ³n de Ï‡ (skid-steer 4WD)

## Contexto
Rover lunar de 4 ruedas, 4 motores DC con encoder, direcciÃ³n **skid-steer** (los 2 motores de cada lado reciben el mismo setpoint). SuspensiÃ³n: eje delantero pivotante sobre perno longitudinal (no afecta la cinemÃ¡tica en el plano). IMU montada en el **chasis**.

Modelo cinemÃ¡tico:
- v = (vR + vL) / 2
- Ï‰ = (vR âˆ’ vL) / (Ï‡ Â· B)
- Inversa: vL = v âˆ’ Ï‰Â·Ï‡Â·B/2, vR = v + Ï‰Â·Ï‡Â·B/2

Ï‡ â‰¥ 1 absorbe el derrape lateral al girar. Se calibra experimentalmente.

## Objetivo del cÃ³digo
Programa que calibre Ï‡ con giros en su lugar y guarde los resultados.

1. Ordenar vL = âˆ’vR durante t segundos (giro en su lugar).
2. Medir el Ã¡ngulo real Î¸ integrando el giroscopio Z de la IMU (restar bias medido en reposo antes de cada prueba).
3. Calcular Ï‡ = (vR âˆ’ vL)Â·t / (BÂ·Î¸), usando la velocidad **medida** por encoders, no la comandada.
4. Repetir N veces, en ambos sentidos (horario/antihorario) y a varias velocidades.
5. Reportar Ï‡ promedio, desviaciÃ³n estÃ¡ndar y Ï‡ por velocidad.

## ParÃ¡metros (todos variables en un solo archivo de config, nunca hardcodeados en la lÃ³gica)
- `L` â€” distancia entre ejes [m] (placeholder: 0.30)
- `B` â€” ancho de vÃ­a [m] (placeholder: 0.26)
- `r` â€” radio de llanta [m] (placeholder: 0.06)
- `CPR` â€” cuentas por revoluciÃ³n del encoder (incluye reducciÃ³n)
- `SPEEDS` â€” lista de velocidades de prueba [m/s]
- `T_TURN` â€” duraciÃ³n de cada giro [s]
- `N_REPS` â€” repeticiones por velocidad y sentido

AdemÃ¡s calcular y mostrar la relaciÃ³n L/B, porque entre mayor sea L/B, mayor es el Ï‡ esperado.

## Hardware confirmado
- MCU: **ESP32 DevKit 30 pines**, core Arduino esp32 3.3.x (compila con `arduino-cli compile --fqbn esp32:esp32:esp32 .`).
- Motores: 4Ã— GM25-370 12V 140 rpm, reducciÃ³n 45:1, encoder 493.9 PPR en la salida, stall â‰¤ 2 A. Se usa **solo 1 canal** del encoder (sin sentido â†’ el signo sale del comando). Se cuentan ambos flancos (CHANGE) â†’ CPR = 987.8.
- IMU: **GY-87** en el chasis; solo el MPU6050 (giro Z, Â±500 Â°/s, 200 Hz). MagnetÃ³metro: **siempre con la librerÃ­a `..\libraries\magnetometro_gy87`** (autodetecta QMC/HMC; iniciar el MPU antes que el mag por el bypass). Pendiente de calibrar.
- Lidar: **TF-Luna** en torreta giratoria impresa, basada en el MK2 de Charles Grassin (MIT): copia en `lidar/3d_lidar_CGrassin/` (firmware STM32, visor Processing, STL). **Ahora integrado en el ESP32 del rover** (`lidar.h`, TF-Luna por **I2C** en el bus del GY-87 con su pin 5 a GND, espejo fijo, A4988) por falta de espacio. VersiÃ³n previa en 2Âº ESP32: `lidar/lidar_torreta/` (TF-Luna UART2 16/17, DRV8825 STEP 25/DIR 26/EN 27, servos 32/33; salida USB `x\ty\tz\tfuerza` en cm). Visor: `lidar/ver_nube.py` o el LidarViewer original. Pendiente: probar en hardware y enlazarlo con el rover.
- GPS: GT-U7 a 9600 (TinyGPSPlus), probado antes en el CanSat Delphinus.
- Enlace: **ESP-NOW maestro/esclavo**. Esclavo = rover (`rover.ino`); maestro = puente USBâ†”ESP-NOW (`maestro/maestro.ino`) conectado a la PC. MACs reales configuradas (FF:FFâ€¦ = broadcast si se cambia de placa). Todo sketch con ESP-NOW imprime su MAC al arrancar. El rover tambiÃ©n acepta los mismos comandos por USB directo.
- PC: Python con pyserial en `..\.venv`. PatrÃ³n de referencia: `..\control_rover.py`.
- Drivers: 2Ã— L298N, **uno por lado**. IN1+IN3 a un pin, IN2+IN4 a otro (direcciÃ³n compartida por lado); ENA/ENB separados â†’ PWM y PID por rueda. Jumpers de ENA/ENB quitados.
- Pines: ver `config.h`; cableado completo en `CONEXIONES.md` (actualizarlo si cambia un pin). I2C 21/22 compartido (GY-87 + TF-Luna 0x10), GPS UART1 RX=19/TX=18, A4988 STEP 23/DIR 5/EN 16, servo MG995 de giro en 17 (5-6 V aparte). GPIO0 = botón BOOT (autonomía), GPIO2 = LED de estado. No usar 12 ni 15.

## Estado del cÃ³digo
- [x] `config.h` â€” parÃ¡metros y pines.
- [x] `ruedas.h` â€” L298N, encoders, PID por rueda (feedforward + PI), detecciÃ³n de saturaciÃ³n, paro si un encoder no cuenta.
- [x] `enlace.h` â€” Serial + ESP-NOW; `enviar()` sale por ambos.
- [x] `imu.h` â€” MPU6050 por I2C sin librerÃ­a, bias (`B`), integraciÃ³n de Î¸, paro si la IMU no responde.
- [x] `rover.ino` â€” comandos `V vL vR [servo°]`, `P pL pR [servo°]` (PWM directo; con ángulo = servo de giro + solo delanteras, traseras PWM 0; teclas A/D del panel), `M pwm δ°` (manejo simple provisional: 4 ruedas mismo PWM + GIRADOR despacio; casilla "Manejo simple" del panel, WASD), `S`, `B`, `R`, `F M|I|G|L|P|N` (flujo de datos a pedido), `K` (ganancias PID por rueda), `C` (cal. magnetÃ³metro), `W` (guardar en flash), `D` (config.h), `X 1|0` (depuraciÃ³n: fallos de encoder/IMU solo avisan; el paro por enlace sigue). Flujo M = telemetrÃ­a CSV `t_ms,spL,spR,vDI,vTI,vDD,vTD,pwmÃ—4,wz,theta,sat,paro` (por defecto); paro si no llegan comandos en 1 s. `USAR_ESPNOW=false` en config.h = solo USB.
- [x] `mag.h` â€” magnetÃ³metro con `magnetometro_gy87`; calibraciÃ³n desde el panel, guardada en flash.
- [x] `lidar.h` â€” TF-Luna I2C 0x10 (21/22) + A4988 (STEP 23, DIR 5, EN 16, 1/2 micropaso, 3 s/vuelta, I2C a 100 kHz, timer con rampa), espejo fijo a 45Â° â†’ 2D. El stepper gira con `F L` o con el esquive (`A`), de ida y vuelta ±LIDAR_BARRIDO al frente. Reemplaza al 2Âº ESP32 (`lidar/lidar_torreta/` queda como referencia; prueba por pasos que sí jaló: `pruebas/lidar_pasos3/`).
- [x] `esquive.h` — AUTONOMÍA: `A <pwm>` = supervisado (latido < 1 s; se ve y controla desde el panel, para si se pierde el enlace), `A <pwm> 1` = completamente autónomo (sigue sin enlace; casilla del panel, se cambia en marcha) o botón BOOT (= completo) (GPIO0; LED GPIO2 prendido = autónomo, parpadea = paro). Avanza sosteniendo el rumbo (θ del giroscopio + GIRADOR); obstáculo en el pasillo (B_DEL + margen) a < ESQ_DIST => desvía ESQ_ANGULO al lado más libre; cuando el pasillo en el rumbo original queda libre y avanzó ESQ_EXTRA, vuelve al rumbo y sigue (no regresa a la línea). < ESQ_PARO frena; atorado ESQ_ESPERA_MS => retrocede ESQ_REVERSA y esquiva. El panel ya no manda S al conectarse ni al cambiar de pestaña durante la autonomía (sincroniza sus casillas con los mensajes "# auto:"); Esc sí lo para. Lidar barre ±LIDAR_BARRIDO; 0 de la torreta a mano con `J <pulsos>`/`Z` (se estaciona en 0 al apagarse). `imu.h` lee también el acelerómetro: al arrancar en M/A compara la velocidad integrada con la de encoders (paro "no avanza") y avisa si una rueda gira mucho más rápido que las demás (llanta suelta). Panel: pestaña Lidar / esquive. Sin probar en hardware.
- [x] `panel.py` + `interfaz/` â€” GUI PySide6/pyqtgraph por pestaÃ±as (motores/PID, IMU, magnetÃ³metro con hierro duro/suave en `magcal.py`, lidar). Cada pestaÃ±a pide solo su flujo. Graba en `datos/panel_<flujo>_YYYYMMDD_HHMMSS.csv`. Autoprueba: `--test`.
- [x] `maestro/maestro.ino` â€” puente USBâ†”ESP-NOW.
- [x] `calibrar_chi.py` â€” corre las pruebas, guarda `datos/calib_chi_YYYYMMDD_HHMMSS.csv` (+ `_resumen.csv`), descarta saturadas, reporta Ï‡ global/por velocidad/por sentido. Lee parÃ¡metros de `config.h`. Autoprueba: `--test`.
- [x] `banco.py` â€” escalones de velocidad con ruedas al aire; mÃ©tricas por rueda (subida, sobrepaso, error, SAT) + grÃ¡fica. Autoprueba: `--test`.
- [x] `odometria.py` — avanza N m según encoders (V reenviado), pide la distancia de la cinta y da R corregido. Autoprueba: `--test`.
- [x] `pruebas/sensores/sensores.ino` â€” escaneo I2C + MPU6050 + magnetÃ³metro + BMP180 + GPS, CSV a 10 Hz. `capturar.py` guarda el serial en `datos/`.
- [ ] Calibrar magnetÃ³metro (P-02) con el rover armado â†’ `CAL_MAG`; anÃ¡lisis con `..\pruebas_navegacion\analisis\analisis_calibracion_magnetometro.py`.
- [x] GPS en UART1 RX=19/TX=18 (`gps.h`): línea `P,t_ms,fix,lat,lon,sats,hdop` a 1 Hz con cualquier flujo menos N; el panel la muestra en la barra de arriba.
- [ ] Probar en hardware: sentido de motores, GYRO_SIGNO, pull-ups de encoders, sintonizar KP/KI.
- [x] MACs reales: rover 68:25:DD:32:08:78 (antes era el maestro; el rover EC:64:C9:85:8F:B0 se perdió). maestro 1C:C3:AB:B4:E4:8C (de vuelta 2026-11-30; 20:50:0D:31:07:C8 ya no se usa).

## Reglas
- Plataforma: firmware en ESP32 (core 3.3.x); registro y anÃ¡lisis en PC con Python. Pregunta antes de asumir lo demÃ¡s.
- Separar en mÃ³dulos: config, control de motores (PID por rueda), lectura de IMU/encoders, rutina de calibraciÃ³n y anÃ¡lisis.
- Guardar cada corrida en CSV con **fecha y hora en el nombre del archivo** (`calib_chi_YYYYMMDD_HHMMSS.csv`). Columnas: t, setpoints, velocidades medidas por rueda, Ï‰ de la IMU y Î¸ acumulado.
- Descartar pruebas donde alguna rueda no alcanzÃ³ su setpoint (saturaciÃ³n) y marcarlas en el log.
- Hacer un paro seguro si se pierde la IMU o si un encoder deja de contar.
- Comentarios y mensajes en espaÃ±ol.
- Es un prototipo: prioriza cÃ³digo simple y fÃ¡cil de probar.
