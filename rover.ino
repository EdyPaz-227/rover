// rover.ino — Rover de Horak (esclavo), skid-steer 4WD en ESP32 DevKit 30 pines.
// Recibe comandos por Serial (USB) o ESP-NOW (si USAR_ESPNOW); responde por ambos.
//
// Comandos:
//   V <vL> <vR>     velocidades por lado [m/s] con PID, ej. "V 0.2 -0.2". Reenviar < 1 s.
//   P <pL> <pR>     PWM directo por lado (-255..255), sin PID. Reenviar < 1 s.
//   V/P ... <grados> con un 3er número: servo de giro (17) a ese ángulo y SOLO las delanteras
//                   (traseras PWM 0). Sin él: servo al centro y las 4 ruedas. S y paro => centro.
//   G <δ°> [°/s] [pwmMin]  FASE 1 del GIRADOR: rover quieto, servo a δ a pasos de 1° (δ>0 izquierda,
//                   |δ|<=DELTA_MAX) y delanteras acompañando a ω·B/2 con PWM >= pwmMin (def. GIRO_PWM_MIN). "G 0" endereza. V, P, S o R lo cancelan.
//   M <pwm> <δ°>    MANEJO SIMPLE (provisional): las 4 ruedas al mismo PWM sin PID y el GIRADOR va
//                   hacia δ despacio (GIRO_VEL_DEF °/s). Reenviar < 1 s. "M 0 0" endereza parado.
//                   Con δ = 0 sostiene el rumbo: si θ se desvía > RUMBO_TOL, el GIRADOR corrige.
//   A <pwm> [1]     AUTONOMÍA (esquive.h): avanza al PWM manteniendo el rumbo y esquiva con el lidar.
//                   La 1ª vez mide bias (1 s quieto). Sin el 1 = SUPERVISADO: reenviar < 1 s (si no, paro).
//                   Con 1 = COMPLETAMENTE AUTÓNOMO: sigue aunque se pierda el enlace. Reenviar A cambia PWM/modo.
//                   S, BOOT o cualquier mando manual lo apaga. Botón BOOT = "A AUTO_PWM 1" (y rearma si hay paro).
//   J <pulsos>      lidar: pausa el barrido y mueve la torreta (+ = izquierda, |n| <= 100). J solo: reanuda.
//   Z               lidar: la posición actual de la torreta = 0 (frente del rover)
//   S               parar
//   B               medir bias del giroscopio en reposo (1 s) y poner θ = 0
//   R               rearmar después de un paro de seguridad
//   F <M|I|G|L|P|N> flujo de datos: M motores, I IMU, G magnetómetro, L lidar, P GPS, N nada
//   K               reporta ganancias y calibración del magnetómetro ("K,..." y "C,...")
//   K <i> <kp> <ki> <kff>          ganancias de la rueda i (0=DI 1=TI 2=DD 3=TD)
//   C <ox> <oy> <oz> <sx> <sy> <sz> calibración del magnetómetro (desplazamiento y escala)
//   W               guarda ganancias + calibración del mag en flash
//   D               vuelve a los valores de config.h (y borra la flash)
//   X <1|0>         modo depuración: fallos de encoder/IMU solo avisan, no paran (ruedas AL AIRE).
//                   El paro por "sin comandos" sigue activo. Arranca en 0; no se guarda en flash.
//
// Flujos (uno a la vez, para no saturar el enlace):
//   M  t_ms,spL,spR,vDI,vTI,vDD,vTD,pwmDI,pwmTI,pwmDD,pwmTD,wz,theta,sat,paro   (sin prefijo: lo usan
//      calibrar_chi.py y banco.py; es el flujo por defecto al arrancar)
//   I  I,t_ms,wz,theta
//   G  G,t_ms,mag_x,mag_y,mag_z,rumbo     (crudos, para calibrar; rumbo plano ya calibrado)
//   L  L,a,d,a,d,...                      (ver lidar.h; enciende el stepper; el esquive también)
//   P  P,t_ms,fix,lat,lon,sats,hdop       (a 1 Hz; esta línea sale con CUALQUIER flujo menos N)
// Mensajes: líneas que empiezan con '#'.
#include <Preferences.h>
#include "config.h"
#include "enlace.h"
#include "ruedas.h"
#include "imu.h"
#include "mag.h"
#include "lidar.h"
#include "gps.h"
#include "girador.h"
#include "esquive.h"

uint32_t tCtrl = 0, tCmd = 0, tGPS = 0;
char flujo = 'M';
Preferences prefs;

void reportarAjustes() {
  for (int i = 0; i < 4; i++) enviar("K,%d,%.4f,%.4f,%.4f\n", i, kp[i], ki[i], kff[i]);
  enviar("C,%.2f,%.2f,%.2f,%.5f,%.5f,%.5f\n", calMag.desplazamiento[0], calMag.desplazamiento[1],
         calMag.desplazamiento[2], calMag.escala[0], calMag.escala[1], calMag.escala[2]);
}

void cargarAjustes() {
  if (!prefs.begin("rover", true)) return;   // no existe todavía: se queda con config.h
  if (prefs.getBytesLength("kp") == sizeof(kp)) {
    prefs.getBytes("kp", kp, sizeof(kp));
    prefs.getBytes("ki", ki, sizeof(ki));
    prefs.getBytes("kff", kff, sizeof(kff));
  }
  CalibracionMagnetica c;
  if (prefs.getBytes("mag", &c, sizeof(c)) == sizeof(c)) fijarCalMag(c);
  prefs.end();
}

void guardarAjustes() {
  prefs.begin("rover", false);
  prefs.putBytes("kp", kp, sizeof(kp));
  prefs.putBytes("ki", ki, sizeof(ki));
  prefs.putBytes("kff", kff, sizeof(kff));
  prefs.putBytes("mag", &calMag, sizeof(calMag));
  prefs.end();
  enviar("# ajustes guardados en flash\n");
}

void ajustesDeFabrica() {
  prefs.begin("rover", false);
  prefs.clear();
  prefs.end();
  for (int i = 0; i < 4; i++) { kp[i] = KP; ki[i] = KI; kff[i] = KFF; }
  fijarCalMag({{0, 0, 0}, {1, 1, 1}});
  enviar("# valores de config.h restaurados (flash borrada)\n");
  reportarAjustes();
}

void procesar(const String &l) {
  tCmd = millis();
  const char *a = l.c_str() + 1;
  char c = toupper(l[0]);
  if (strchr("VPSRMA", c)) cancelarGirador();
  if (strchr("VPSRMGBJZ", c)) detenerEsquive();
  if (strchr("VPSRG", c)) manejando = false;
  if (c == 'A') {
    int p = 0;
    int completo = 0;
    if (sscanf(a, "%d %d", &p, &completo) >= 1) iniciarEsquive(p, completo);
    else enviar("# error: usa A <pwm>\n");
  } else if (c == 'J') {
    int n = 0;
    bool num = sscanf(a, "%d", &n) == 1;
    ajustarTorreta(constrain(n, -100, 100), !num);
  } else if (c == 'Z') {
    fijarCeroTorreta();
  } else if (c == 'M') {
    int p = 0;
    float d = 0;
    if (sscanf(a, "%d %f", &p, &d) == 2) { manejar(p, d); sostenerRumbo = true; }
    else enviar("# error: usa M <pwm> <delta°>\n");
  } else if (c == 'G') {
    float d, w = GIRO_VEL_DEF;
    int piso = GIRO_PWM_MIN;
    if (sscanf(a, "%f %f %d", &d, &w, &piso) >= 1) girarGirador(d, w, piso);
    else enviar("# error: usa G <delta°> [°/s] [pwmMin]\n");
  } else if (c == 'V') {
    float vL = 0, vR = 0, g = -1;
    if (sscanf(a, "%f %f %f", &vL, &vR, &g) >= 2) fijarVelocidades(vL, vR, g);
    else enviar("# error: usa V <vL> <vR> [servo°]\n");
  } else if (c == 'P') {
    int pL = 0, pR = 0;
    float g = -1;
    if (sscanf(a, "%d %d %f", &pL, &pR, &g) >= 2) fijarPwm(pL, pR, g);
    else enviar("# error: usa P <pwmL> <pwmR> [servo°]\n");
  } else if (c == 'S') {
    pararMotores();
  } else if (c == 'B') {
    if (moviendo()) enviar("# error: B solo con el rover parado\n");
    else if (medirBias()) enviar("# bias %.5f rad/s\n", biasZ);
    else activarParo("IMU no responde al medir bias");
  } else if (c == 'R') {
    paro = false;
    pararMotores();
    enviar("# rearmado\n");
  } else if (c == 'F') {
    char f = ' ';
    sscanf(a, " %c", &f);
    f = toupper(f);
    if (!strchr("MIGLPN", f)) { enviar("# error: usa F <M|I|G|L|P|N>\n"); return; }
    flujo = f;   // el lidar lo prende loop() si el flujo es L o hay esquive
    if (flujo == 'G' && !okMag) enviar("# magnetómetro no detectado\n");
    enviar("# flujo %c\n", flujo);
  } else if (c == 'K') {
    int i;
    float p, in, ff;
    if (sscanf(a, "%d %f %f %f", &i, &p, &in, &ff) == 4 && i >= 0 && i < 4) {
      kp[i] = p; ki[i] = in; kff[i] = ff; integ[i] = 0;
    }
    reportarAjustes();
    if (esquivando()) reportarEsquive();   // el panel lo pide al conectarse: así ve si ya iba en autónomo
  } else if (c == 'C') {
    CalibracionMagnetica m;
    if (sscanf(a, "%f %f %f %f %f %f", &m.desplazamiento[0], &m.desplazamiento[1], &m.desplazamiento[2],
               &m.escala[0], &m.escala[1], &m.escala[2]) == 6) fijarCalMag(m);
    else enviar("# error: usa C <ox> <oy> <oz> <sx> <sy> <sz>\n");
    reportarAjustes();
  } else if (c == 'X') {
    int on = 0;
    sscanf(a, "%d", &on);
    depuracion = on;
    if (depuracion && paro) { paro = false; pararMotores(); }   // rearma para poder mover
    enviar(depuracion ? "# DEPURACION ON: fallos de encoder/IMU NO paran (el paro por enlace sigue)\n"
                      : "# depuracion OFF: paros de seguridad activos\n");
  } else if (c == 'W') {
    guardarAjustes();
  } else if (c == 'D') {
    ajustesDeFabrica();
  } else {
    enviar("# comando desconocido: %s\n", l.c_str());
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  iniciarEnlace();
  iniciarRuedas();
  if (!iniciarIMU() || !medirBias()) activarParo("IMU no encontrada (GY-87 en 21/22?)");
  if (!iniciarMag()) enviar("# magnetómetro no detectado (sigue sin él)\n");
  else enviar("# magnetómetro %s\n", mag.nombreTipo());
  cargarAjustes();
  iniciarLidar();
  iniciarGPS();
  pinMode(PIN_BOTON, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  enviar("# Rover listo. L/B = %.2f (mayor L/B => mayor chi esperado)\n", L / B);
  reportarAjustes();
  enviar("t_ms,spL,spR,vDI,vTI,vDD,vTD,pwmDI,pwmTI,pwmDD,pwmTD,wz,theta,sat,paro\n");
}

// Botón BOOT: alterna la autonomía. Si hay paro, lo rearma y arranca (es una acción a propósito).
void revisarBoton(uint32_t ahora) {
  static bool ant = HIGH;
  static uint32_t t = 0;
  bool b = digitalRead(PIN_BOTON);
  if (b == ant || ahora - t < 50) return;   // antirrebote
  ant = b;
  t = ahora;
  if (b != LOW) return;
  if (esquivando()) { detenerEsquive(); return; }
  if (paro) { paro = false; pararMotores(); enviar("# rearmado (BOOT)\n"); }
  enviar("# auto: arranca en %.1f s, quita la mano\n", AUTO_ESPERA_MS / 1000.0f);
  iniciarEsquive(AUTO_PWM, true, AUTO_ESPERA_MS);   // sin PC: completamente autónomo
  tCmd = millis();
}

void loop() {
  String l = recibir();
  if (l.length()) procesar(l);

  actualizarIMU();
  encenderLidar(flujo == 'L' || esquivando());
  actualizarLidar(flujo == 'L');
  actualizarGPS();
  uint32_t ahora = millis();
  revisarBoton(ahora);
  digitalWrite(PIN_LED, paro ? (ahora / 250) % 2 : esquivando());  // prendido = autónomo, parpadea = paro

  // Paro si se pierde el enlace con la PC mientras el rover se mueve
  // (la fase 1 del GIRADOR está exenta: dura poco y termina sola)
  // La autonomía supervisada también (aunque esté parada esperando); solo la COMPLETA sigue sin enlace.
  if ((moviendo() || esquivando()) && !girando() && !(esquivando() && autoCompleto) && ahora - tCmd > CMD_TIMEOUT_MS)
    activarParo("sin comandos", true);

  if (flujo != 'N' && ahora - tGPS >= 1000) {   // GPS a 1 Hz con cualquier flujo (es 1 línea corta)
    tGPS = ahora;
    enviar("P,%lu,%d,%.7f,%.7f,%lu,%.1f\n", ahora, gps.location.isValid(), gps.location.lat(),
           gps.location.lng(), gps.satellites.value(), gps.hdop.hdop());
  }

  if (ahora - tCtrl < DT_MS) return;
  tCtrl = ahora;
  actualizarGirador(ahora);
  actualizarEsquive(ahora);
  actualizarManejo(ahora);
  actualizarRuedas(ahora);
  vigilarAvance(ahora, manejando && pwmLado[0] * pwmLado[1] > 0);  // M o A, las 4 al mismo lado

  if (flujo == 'M') {
    int sat = 0;
    for (int i = 0; i < 4; i++) sat |= saturada[i] << i;
    enviar("%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%d,%d,%d,%.4f,%.4f,%d,%d\n",
           ahora, sp[0], sp[1], vMed[0], vMed[1], vMed[2], vMed[3],
           pwm[0], pwm[1], pwm[2], pwm[3], wz, theta, sat, paro);
  } else if (flujo == 'I') {
    enviar("I,%lu,%.4f,%.4f\n", ahora, wz, theta);
  } else if (flujo == 'G' && okMag) {
    int16_t x, y, z;
    float mx, my, mz;
    if (mag.leerCrudo(x, y, z)) {
      mag.calibrarValores(x, y, z, mx, my, mz);
      enviar("G,%lu,%d,%d,%d,%.1f\n", ahora, x, y, z, mag.rumboPlanoDe(mx, my));
    }
  }
}
