// The Heltec V4 modem on a UART: lines of text ending in \n (see firmware/heltec-modem/README.md in
// Navigate-Core). Modem -> P4: READY, RX, TXOK/TXERR, GPS <nmea>, IMU <nmea>, "# ..." diagnostics.
// P4 -> modem: INFO (asks READY again), sent every 3 s until the modem has answered.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include "nav.h"

#define MODEM_UART UART_NUM_1
#define MODEM_LINE_MAX 640

static const char* TAG = "modem";

static void handle_line(char* line) {
  int64_t now = esp_timer_get_time();
  NAV_LOCK();
  g_nav.modemLastUs = now;
  NAV_UNLOCK();
  if(strncmp(line, "READY ", 6) == 0) {
    char ver[16] = "";
    unsigned long id = 0;
    float mhz = 0;
    sscanf(line + 6, "%15s %lx %f", ver, &id, &mhz);
    NAV_LOCK();
    g_nav.modemReady = true;
    strncpy(g_nav.modemVersion, ver, sizeof(g_nav.modemVersion) - 1);
    g_nav.modemId = id;
    g_nav.loraMhz = mhz;
    NAV_UNLOCK();
    ESP_LOGI(TAG, "modem %s, id %08lX, %.3f MHz", ver, id, mhz);
  } else if(strncmp(line, "RX ", 3) == 0) {
    // RX <hex> <rssi> <snr>: the packet itself is decoded in a later step (boats, chat, mesh)
    char* sp = strchr(line + 3, ' ');
    int rssi = 0;
    float snr = 0;
    if(sp) sscanf(sp + 1, "%d %f", &rssi, &snr);
    NAV_LOCK();
    g_nav.modemReady = true;
    g_nav.rxPackets++;
    g_nav.lastRssi = rssi;
    g_nav.lastSnr = snr;
    NAV_UNLOCK();
  } else if(strncmp(line, "GPS ", 4) == 0) {
    nmea_gps(line + 4);
  } else if(strncmp(line, "IMU ", 4) == 0) {
    nmea_imu(line + 4);
  } else if(strcmp(line, "TXOK") == 0) {
    NAV_LOCK(); g_nav.txOk++; NAV_UNLOCK();
  } else if(strncmp(line, "TXERR", 5) == 0) {
    NAV_LOCK(); g_nav.txErr++; NAV_UNLOCK();
  } else if(line[0] == '#') {
    ESP_LOGI(TAG, "%s", line);
  }
}

static void modem_task(void* arg) {
  static char line[MODEM_LINE_MAX];
  size_t len = 0;
  bool tooLong = false;
  uint8_t buf[256];
  int64_t nextInfo = 0;
  for(;;) {
    int n = uart_read_bytes(MODEM_UART, buf, sizeof(buf), pdMS_TO_TICKS(100));
    for(int i = 0; i < n; i++) {
      char c = (char)buf[i];
      if(c == '\r') continue;
      if(c == '\n') {
        if(!tooLong && len) { line[len] = '\0'; handle_line(line); }
        len = 0;
        tooLong = false;
      } else if(len < MODEM_LINE_MAX - 1) {
        line[len++] = c;
      } else {
        tooLong = true;
      }
    }
    int64_t now = esp_timer_get_time();
    nav_state_t s = nav_snapshot();
    bool silent = !s.modemLastUs || now - s.modemLastUs > 10000000;
    if(silent && s.modemReady) {
      NAV_LOCK(); g_nav.modemReady = false; NAV_UNLOCK();
      ESP_LOGW(TAG, "modem silent for 10 s");
    }
    if(!s.modemReady && now >= nextInfo) {
      uart_write_bytes(MODEM_UART, "INFO\n", 5);
      nextInfo = now + 3000000;
    }
  }
}

void modem_start(void) {
  const uart_config_t cfg = {
    .baud_rate = CONFIG_NAV_MODEM_BAUD,
    .data_bits = UART_DATA_8_BITS,
    .parity = UART_PARITY_DISABLE,
    .stop_bits = UART_STOP_BITS_1,
    .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    .source_clk = UART_SCLK_DEFAULT,
  };
  ESP_ERROR_CHECK(uart_driver_install(MODEM_UART, 4096, 1024, 0, NULL, 0));
  ESP_ERROR_CHECK(uart_param_config(MODEM_UART, &cfg));
  ESP_ERROR_CHECK(uart_set_pin(MODEM_UART, CONFIG_NAV_MODEM_UART_TX, CONFIG_NAV_MODEM_UART_RX,
                               UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
  ESP_LOGI(TAG, "modem UART: P4 TX GPIO%d -> Heltec 44, P4 RX GPIO%d <- Heltec 43, %d baud",
           CONFIG_NAV_MODEM_UART_TX, CONFIG_NAV_MODEM_UART_RX, CONFIG_NAV_MODEM_BAUD);
  xTaskCreate(modem_task, "modem", 6144, NULL, 5, NULL);
}
