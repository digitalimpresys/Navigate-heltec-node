// Shared state of Navigate Core Basic P4: written by the modem task, read by the screen and the black box.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"

#define NAV_VERSION "0.2.0-p4"

typedef struct {
  // Modem (Heltec V4 with the Navigate Core modem firmware, on the UART)
  bool modemReady;
  char modemVersion[16];
  uint32_t modemId;
  float loraMhz;
  int64_t modemLastUs;        // esp_timer_get_time() of the last line from the modem, 0 = never
  uint32_t rxPackets, txOk, txErr;
  int lastRssi;
  float lastSnr;
  char modemVia[8];           // "USB" or "UART": where the last line came from
  char modemVia[8];           // "USB" or "UART": where the last line came from
  // GPS (RMC and GGA from the modem)
  bool gpsFix;
  double lat, lon;
  float sog, cog;             // knots, degrees (cog < 0 = unknown)
  int sats;
  float hdop;
  int utcH, utcM, utcS;
  bool utcValid;
  int64_t gpsLastUs;
  // Compass (Giroscopio Esp-Now heard by the Heltec, passed on as IMU lines)
  bool hdgValid;
  float hdg, pitch, roll, rot; // degrees, degrees per minute
  int imuCal;
  int64_t imuLastUs;
  // Storage
  bool sdOk;
  uint32_t boxLines;
} nav_state_t;

extern nav_state_t g_nav;
extern portMUX_TYPE g_navMux;

// A consistent copy of the state
static inline nav_state_t nav_snapshot(void) {
  nav_state_t s;
  portENTER_CRITICAL(&g_navMux);
  s = g_nav;
  portEXIT_CRITICAL(&g_navMux);
  return s;
}

#define NAV_LOCK() portENTER_CRITICAL(&g_navMux)
#define NAV_UNLOCK() portEXIT_CRITICAL(&g_navMux)

// modem.c
void modem_start(void);
// nmea.c: one sentence ("$GNRMC,..."), checksum checked; updates g_nav (call with the lock NOT held)
bool nmea_checksum_ok(const char* s);
void nmea_gps(const char* s);
void nmea_imu(const char* s);
// ui.c
void ui_start(void);
// blackbox.c
void blackbox_start(void);
