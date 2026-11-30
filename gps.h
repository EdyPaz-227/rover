// gps.h — GPS GT-U7 por UART1 (TinyGPSPlus). Solo lee y reporta; si no hay datos, avisa (no detiene el rover).
#pragma once
#include <TinyGPSPlus.h>
#include "config.h"
#include "enlace.h"

TinyGPSPlus gps;
HardwareSerial SerialGPS(1);
bool avisoGPS = false;

void iniciarGPS() {
  SerialGPS.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
}

// Llamar en cada loop: alimenta el parser NMEA.
void actualizarGPS() {
  while (SerialGPS.available()) gps.encode(SerialGPS.read());
  if (!avisoGPS && millis() > 5000 && gps.charsProcessed() < 10) {
    enviar("# GPS sin datos: TX del GPS -> GPIO%d? %lu bps?\n", PIN_GPS_RX, GPS_BAUD);
    avisoGPS = true;
  }
}
