// The Heltec V4 modem, by USB or on a UART: lines of text ending in \n (see firmware/heltec-modem/README.md in
// Navigate-Core). Modem -> P4: READY, RX, TXOK/TXERR, GPS <nmea>, IMU <nmea>, "# ..." diagnostics.
// P4 -> modem: INFO (asks READY again), sent every 3 s until the modem has answered.
//
// USB: the Heltec V4 in the P4's USB-A port (host). Its ESP32-S3 USB port is a CDC-ACM serial port, the same
// lines as on a computer, and the cable powers the Heltec too.
// UART: Heltec GPIO43 (TX) -> P4 RX, Heltec GPIO44 (RX) <- P4 TX; the modem repeats every line there.
// WiFi (modem 0.5.0 or later): the Heltec, on a power supply of its own, joins the node's own network
// ("Navigate-<name>", 192.168.4.1) and sends the same lines in UDP datagrams to port 4211; commands go back
// to the address they came from. The P4 cannot hear ESP-NOW (its C6 does not offer it), hence the WiFi.
// All three are read all the time; commands go to the USB when the Heltec is plugged in there, otherwise to the
// WiFi while the Heltec is heard there, otherwise to the UART.
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include "usb/usb_host.h"
#include "usb/cdc_acm_host.h"
#include "lwip/sockets.h"
#include "nav.h"

#define MODEM_UART UART_NUM_1
#define MODEM_LINE_MAX 640
#define MODEM_UDP_PORT 4211
#define MODEM_UDP_FRESH_US 10000000   // the Heltec heard over WiFi in the last 10 s

static const char* TAG = "modem";

typedef struct {
  char buf[MODEM_LINE_MAX];
  size_t len;
  bool tooLong;
} line_rx_t;

static line_rx_t uartRx, usbRx, udpRx;
static int udpSock = -1;
static struct sockaddr_in udpPeer;
static volatile int64_t udpLastUs = 0;
static volatile uint32_t udpBytes = 0;
static cdc_acm_dev_hdl_t usbDev = NULL;
static volatile bool usbGone = false;
static volatile uint32_t usbBytes = 0, uartBytes = 0, usbTxErr = 0;

static void handle_line(char* line, const char* via) {
  if(!settings_get().useHeltec) return;  // Heltec not ticked in Options: ignored
  int64_t now = esp_timer_get_time();
  NAV_LOCK();
  g_nav.modemLastUs = now;
  strncpy(g_nav.modemVia, via, sizeof(g_nav.modemVia) - 1);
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
    ESP_LOGI(TAG, "modem %s, id %08lX, %.3f MHz, via %s", ver, id, mhz, via);
  } else if(strncmp(line, "RX ", 3) == 0) {
    // RX <hex> <rssi> <snr>: the packet itself is decoded in a later step (boats, chat, mesh)
    char* sp = strchr(line + 3, ' ');
    int rssi = 0;
    float snr = 0;
    if(sp) sscanf(sp + 1, "%d %f", &rssi, &snr);
    traffic_rx(line + 3, rssi);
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
    traffic_tx_result(true);
  } else if(strncmp(line, "TXERR", 5) == 0 || strcmp(line, "BUSY") == 0 || strcmp(line, "DUTY") == 0) {
    NAV_LOCK(); g_nav.txErr++; NAV_UNLOCK();
    traffic_tx_result(false);
    if(line[0] != 'T') ESP_LOGW(TAG, "modem: %s", line);
  } else if(line[0] == '#') {
    if(strcmp(line, "# alive") != 0) ESP_LOGI(TAG, "%s", line);  // "# alive": the WiFi heartbeat, every 2 s
  }
}

static void feed(line_rx_t* rx, const uint8_t* data, size_t n, const char* via) {
  for(size_t i = 0; i < n; i++) {
    char c = (char)data[i];
    if(c == '\r') continue;
    if(c == '\n') {
      if(!rx->tooLong && rx->len) { rx->buf[rx->len] = '\0'; handle_line(rx->buf, via); }
      rx->len = 0;
      rx->tooLong = false;
    } else if(rx->len < MODEM_LINE_MAX - 1) {
      rx->buf[rx->len++] = c;
    } else {
      rx->tooLong = true;
    }
  }
}

void modem_send(const char* text) {
  cdc_acm_dev_hdl_t dev = usbDev;
  if(dev) {
    esp_err_t err = cdc_acm_host_data_tx_blocking(dev, (const uint8_t*)text, strlen(text), 200);
    if(err == ESP_OK) return;
    if(usbTxErr++ < 5) ESP_LOGW(TAG, "USB send failed (%s)", esp_err_to_name(err));
  }
  int64_t last = udpLastUs;
  if(udpSock >= 0 && last && esp_timer_get_time() - last < MODEM_UDP_FRESH_US) {
    struct sockaddr_in to = udpPeer;
    if(sendto(udpSock, text, strlen(text), 0, (struct sockaddr*)&to, sizeof(to)) > 0) return;
  }
  uart_write_bytes(MODEM_UART, text, strlen(text));
}

// ---- WiFi: UDP datagrams of whole lines from the Heltec ----

static void udp_task(void* arg) {
  static uint8_t buf[1472];
  for(;;) {
    int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(MODEM_UDP_PORT), .sin_addr.s_addr = htonl(INADDR_ANY)};
    if(s < 0 || bind(s, (struct sockaddr*)&a, sizeof(a)) < 0) {
      ESP_LOGW(TAG, "UDP %d for the Heltec not open (errno %d)", MODEM_UDP_PORT, errno);
      if(s >= 0) close(s);
      vTaskDelay(pdMS_TO_TICKS(5000));
      continue;
    }
    udpSock = s;
    ESP_LOGI(TAG, "Heltec over WiFi: listening on UDP %d", MODEM_UDP_PORT);
    for(;;) {
      struct sockaddr_in from;
      socklen_t fl = sizeof(from);
      int n = recvfrom(s, buf, sizeof(buf), 0, (struct sockaddr*)&from, &fl);
      if(n <= 0) continue;
      // The Heltec in the USB-A port as well: the same lines arrive there, they are not taken twice
      if(usbDev) continue;
      int64_t now = esp_timer_get_time();
      bool fresh = udpLastUs && now - udpLastUs < MODEM_UDP_FRESH_US;
      bool newPeer = !fresh || from.sin_addr.s_addr != udpPeer.sin_addr.s_addr || from.sin_port != udpPeer.sin_port;
      udpPeer = from;
      udpLastUs = now;
      if(newPeer) {
        char ip[16];
        inet_ntoa_r(from.sin_addr, ip, sizeof(ip));
        ESP_LOGI(TAG, "Heltec heard over WiFi from %s", ip);
        udpRx.len = 0;
        udpRx.tooLong = false;
        // An answer at once: the Heltec then knows this network has a Navigate P4 and keeps it; READY follows
        sendto(s, "INFO\n", 5, 0, (struct sockaddr*)&from, sizeof(from));
      }
      udpBytes += n;
      feed(&udpRx, buf, n, "WiFi");
      // a datagram holds whole lines: a missing last \n does not glue it to the next datagram
      if(udpRx.len) { uint8_t nl = '\n'; feed(&udpRx, &nl, 1, "WiFi"); }
    }
  }
}

void modem_wifi_start(void) {
  static bool started = false;
  if(started) return;
  started = true;
  xTaskCreate(udp_task, "modem_udp", 4096, NULL, 5, NULL);
}

// ---- USB ----

static bool usb_rx(const uint8_t* data, size_t len, void* arg) {
  if(usbBytes == 0) ESP_LOGI(TAG, "first bytes from the USB: %.*s", (int)(len > 60 ? 60 : len), (const char*)data);
  usbBytes += len;
  feed(&usbRx, data, len, "USB");
  return true;
}

static void usb_event(const cdc_acm_host_dev_event_data_t* event, void* arg) {
  if(event->type == CDC_ACM_HOST_DEVICE_DISCONNECTED) usbGone = true;
  else if(event->type == CDC_ACM_HOST_ERROR) ESP_LOGW(TAG, "USB error %d", event->data.error);
}

// The USB host library: its events, and freeing the devices when the last client is gone
static void usb_lib_task(void* arg) {
  for(;;) {
    uint32_t flags = 0;
    usb_host_lib_handle_events(portMAX_DELAY, &flags);
    if(flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) usb_host_device_free_all();
  }
}

// Opens the Heltec when it is plugged in, closes it when it is pulled out
static void usb_task(void* arg) {
  const cdc_acm_host_device_config_t cfg = {
    .connection_timeout_ms = 1000,
    .out_buffer_size = 1024,
    .in_buffer_size = 2048,
    .event_cb = usb_event,
    .data_cb = usb_rx,
    .user_arg = NULL,
  };
  for(;;) {
    if(!usbDev) {
      cdc_acm_dev_hdl_t dev = NULL;
      if(cdc_acm_host_open(CDC_HOST_ANY_VID, CDC_HOST_ANY_PID, 0, &cfg, &dev) == ESP_OK) {
        // DTR on, RTS off: what a terminal does; RTS on would hold the ESP32-S3 in reset
        cdc_acm_host_desc_print(dev);
        esp_err_t e = cdc_acm_host_set_control_line_state(dev, true, false);
        if(e != ESP_OK) ESP_LOGW(TAG, "USB DTR not set (%s)", esp_err_to_name(e));
        usbRx.len = 0;
        usbRx.tooLong = false;
        usbGone = false;
        usbDev = dev;
        NAV_LOCK(); g_nav.modemReady = false; NAV_UNLOCK(); // ask READY again, now over USB
        ESP_LOGI(TAG, "Heltec plugged in by USB");
      }
    } else if(usbGone) {
      cdc_acm_dev_hdl_t dev = usbDev;
      usbDev = NULL;
      cdc_acm_host_close(dev);
      ESP_LOGW(TAG, "Heltec unplugged from USB");
    }
    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

static void usb_start(void) {
  const usb_host_config_t host = {
    .skip_phy_setup = false,
    .intr_flags = ESP_INTR_FLAG_LEVEL1,
  };
  esp_err_t err = usb_host_install(&host);
  if(err != ESP_OK) {
    ESP_LOGW(TAG, "USB host did not start (%s): UART only", esp_err_to_name(err));
    return;
  }
  xTaskCreate(usb_lib_task, "usb_lib", 4096, NULL, 10, NULL);
  err = cdc_acm_host_install(NULL);
  if(err != ESP_OK) {
    ESP_LOGW(TAG, "USB serial driver did not start (%s): UART only", esp_err_to_name(err));
    return;
  }
  xTaskCreate(usb_task, "usb_modem", 4096, NULL, 5, NULL);
  ESP_LOGI(TAG, "USB host on: the Heltec V4 can go in the USB-A port");
}

// ---- UART, and the INFO requests ----

static void modem_task(void* arg) {
  uint8_t buf[256];
  int64_t nextInfo = 0;
  for(;;) {
    int n = uart_read_bytes(MODEM_UART, buf, sizeof(buf), pdMS_TO_TICKS(100));
    if(n > 0) { uartBytes += n; feed(&uartRx, buf, n, "UART"); }
    int64_t now = esp_timer_get_time();
    nav_state_t s = nav_snapshot();
    bool silent = !s.modemLastUs || now - s.modemLastUs > 10000000;
    if(silent && s.modemReady) {
      NAV_LOCK(); g_nav.modemReady = false; NAV_UNLOCK();
      ESP_LOGW(TAG, "modem silent for 10 s");
    }
    if(!s.modemReady && now >= nextInfo) {
      modem_send("INFO\n");
      nextInfo = now + 3000000;
      ESP_LOGI(TAG, "waiting for the modem: %lu bytes from the USB (%s), %lu from the UART, %lu from the WiFi",
               (unsigned long)usbBytes, usbDev ? "plugged in" : "nothing plugged in", (unsigned long)uartBytes,
               (unsigned long)udpBytes);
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
  usb_start();
  xTaskCreate(modem_task, "modem", 6144, NULL, 5, NULL);
}
