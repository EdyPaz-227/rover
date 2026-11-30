# Calibraciones para la navegación autónoma

Tachar (`[x]`) conforme se vayan haciendo. Anotar el valor obtenido y la fecha al lado.
Orden recomendado: cada bloque usa lo que salió del anterior.

## 0. Geometría (se mide con flexómetro o en Fusion, en metros)

| Parámetro | Qué es exactamente | Cómo medirlo | Valor |
|---|---|---|---|
| `L` | Distancia entre ejes: del centro del eje **trasero** al centro del eje de las **motrices delanteras** (GIRADOR derecho), vista de lado | Centro de llanta trasera → centro de llanta motriz delantera, del mismo lado | **0.35** (2026-11-30) |
| `B` | Ancho de vía: de centro a centro de las huellas izquierda y derecha (a la mitad del ancho de cada llanta, **no** por fuera) | Medir en el eje trasero. Si el delantero es distinto, anotar los dos | **trasero 0.305, delantero 0.34** (2026-11-30). En `config.h`: `B` = 0.3225 (promedio, para χ) y `B_DEL` = 0.34 (GIRADOR) |
| `R` | Radio **efectivo** de la llanta, con el rover cargado y en el piso | Marcar la llanta, rodar 10 vueltas en línea recta, medir la distancia d → `R = d / (2π·10)`. Se cruza con el punto 1.3 | **0.041** (diámetro 82 mm, 2026-11-30; falta confirmarlo rodando) |
| `LW` | Del eje trasero al eje **vertical** del servo del GIRADOR | Vista de lado, eje trasero → eje del servo | **0.24** (2026-11-30) |
| `E` | Del eje del servo al eje de las motrices delanteras, a lo largo del GIRADOR | `E = L − LW` (GIRADOR derecho) | **0.11** (derivado, 2026-11-30) |

- [x] `L` medido = 0.35 m (2026-11-30)
- [x] `B` medido: trasero 0.305 m, delantero 0.34 m (2026-11-30)
- [x] `R` medido directo = 0.041 m, diámetro 82 mm (2026-11-30)
- [x] `R` confirmado rodando 10 vueltas
- [x] `LW` medido = 0.24 m (2026-11-30)
- [x] `E` = L − LW = 0.11 m (2026-11-30; falta confirmarlo midiendo directo)
- [x] Posición de IMU, antena GPS y lidar respecto al centro del eje trasero (x hacia adelante, y a la izquierda)

## 1. Motores y encoders

- [x] Cada motor gira hacia donde se le ordena (2026-11-30)
- [x] Cada encoder cuenta; traen pull-up integrada, no hacen falta las de 10 kΩ (2026-11-30)
- [x] **Escala de la odometría**: avanzar 5 m medidos con cinta y comparar con los encoders → corregir `R` o `CPR` (P-13). Con `odometria.py`
- [x] Curva PWM → velocidad, zona muerta, `KFF`, `V_MAX` con las ruedas al aire (2026-11-16). Reescalados a R = 0.041 el 2026-11-30: `V_MAX` 0.49, `KFF` 337
- [x] Repetir la curva PWM → velocidad en el piso, cargado
- [x] PID por rueda (`KP`, `KI`) al aire (2026-11-16: sobrepaso ≤ 12 %, error < 1.3 %). Reescalados a R = 0.041: `KP` 293, `KI` 878
- [x] PID por rueda en el piso
- [x] Umbrales de seguridad en el piso: `PWM_MOVER`, `ENC_TIMEOUT_MS`, `SAT_TOL`

## 2. IMU (giroscopio)

- [x] `GYRO_SIGNO`: giro antihorario visto desde arriba → θ positivo (2026-11-30: se fue a la izquierda en `odometria.py` y θ subió +61°)
- [x] Bias automático antes de cada prueba (comando `B`)
- [x] Factor de escala: 5 vueltas exactas contra marca en el piso, comparar con θ
- [x] Deriva del giroscopio (P-15) → `DERIVA_GIRO_MAX`

## 3. Giro

- [ ] **χ skid-steer** con `calibrar_chi.py`, varias velocidades y ambos sentidos (P-14)
- [ ] GIRADOR: `SERVO_CENTRO` (queda derecho)
- [x] GIRADOR: `GIRADOR_SIGNO` = −1 (2026-11-30: con +1, `G 20` giraba a la derecha). `SERVO_GIRO` del panel sin revisar
- [ ] GIRADOR: `SERVO_US_MIN/MAX` (no zumba en los extremos)
- [ ] GIRADOR: `DELTA_MAX` real
- [ ] GIRADOR: relación grados del servo → ángulo δ real
- [ ] Radio mínimo de giro medido vs teórico `LW / tan(δ)`
- [ ] Fase 1: velocidad de las delanteras vs `GIRO_VEL` (acompañan al servo sin arrastrar)

## 4. Magnetómetro

- [ ] **P-02** hierro duro/suave con el rover armado → `CAL_MAG` (panel, `magcal.py`)
- [ ] **P-03** interferencia de los motores → decide `USAR_MAGNETOMETRO`
- [ ] Desfase de montaje: 0° del mag = frente del rover
- [ ] Declinación magnética de Puebla para la fecha (P-05)
- [ ] Compensación de inclinación (P-06), solo si el terreno no es plano

## 5. GPS

- [x] P-07 deriva estática
- [x] P-08 error relativo en ventana corta
- [x] P-09 tiempo de promediado del origen → `SEGUNDOS_PROMEDIO_ORIGEN`
- [x] P-10 tiempo hasta el primer fix
- [x] `HDOP_MAXIMO`
- [x] P-11 altura de la antena sobre el suelo
- [x] P-12 rumbo por desplazamiento → `DISTANCIA_MINIMA_RUMBO_M`, `VELOCIDAD_MINIMA_COG_MS`

## 6. Lidar

- [x] Velocidad, rampa y micropasos de la torreta (`lidar_pasos3`)
- [ ] `THETA_OFS_LIDAR`: 0° del escaneo = frente del rover
- [ ] `RHO_OFS_CM` contra paredes a 0.5, 1 y 2 m (hoy 4.7 cm)
- [ ] Espejo a 45° (no ve el piso ni el cielo)
- [ ] `FUERZA_MIN` en exteriores con sol
- [ ] Homing / sensor de cero (pin 2 libre)

## 7. Navegación integrada

- [ ] `RADIO_LLEGADA_M`
- [ ] `TOLERANCIA_GIRO_GRADOS`
- [ ] `TRAMO_AVANCE_M`
- [ ] Ganancias del control de rumbo, sin oscilar (P-22)
- [ ] Distancia de paro/esquive de obstáculos con el lidar
- [ ] `UMBRAL_ATASCADO_M`: encoders vs GPS (P-21)
- [ ] Peso de giroscopio / magnetómetro / rumbo GPS en la fusión (depende de P-03 y P-15)

## 8. Energía

- [x] P-16 consumo y autonomía
- [x] `V_MAX` con la batería a media carga
