# Navigate Core Basic on ESP32-P4

Firmware (ESP-IDF 5.5) for the **Waveshare ESP32-P4-Module-DEV-KIT** with the **10.1-DSI-TOUCH-A** screen
(800 x 1280, touch GT9271). The P4 has no LoRa radio, and its ESP32-C6 does not do ESP-NOW through ESP-Hosted,
so a **Heltec V4** with the Navigate Core modem firmware (0.4.0 or later, `Navigate-Core/firmware/heltec-modem`)
does the radio work on a UART: LoRa, its GPS and the Giroscopio Esp-Now (ESP-NOW compass).

## Step 0.1 (this one)

- screen and touch, status strip (LoRa, GPS, compass, microSD) and instruments: speed, course, heading, heel,
  rate of turn, LoRa packets, position;
- black box on the microSD: `/navigate/box.csv`, one line every 10 s with a GPS fix;
- not yet: chart, other boats from the LoRa packets, collision alarm, WiFi and the web app.

## Connecting the Heltec V4

**USB (0.2):** the Heltec V4 in the P4 board's USB-A port. Its ESP32-S3 USB is a CDC-ACM serial port; the
cable also powers the Heltec. Plugged in or out at any time.

**Or three wires:**

The modem repeats every line on its UART0 (115200 baud) as well as on USB.

| Heltec V4 | ESP32-P4 board |
|---|---|
| GPIO43 (TX) | GPIO5 (RX) |
| GPIO44 (RX) | GPIO4 (TX) |
| GND | GND |
| 5V | 5V (or the Heltec on its own USB supply) |

Other pins: `idf.py menuconfig` > Navigate P4.

**Or without wires (P4 0.11, modem 0.5.0 or later):** the Heltec on a power supply of its own joins the
node's own WiFi network (`Navigate-<name>`, password `navigate`) and sends the same lines in UDP to
192.168.4.1 port 4211; the P4 answers to the address they came from. The first time the modem finds the
network by itself (the strongest `Navigate-...` network where a P4 answers) and keeps it; `NET SSID <name>`
over the modem's USB chooses one, `NET OFF` forgets it. The automatic search stops as soon as a command comes
over the cable. The P4 cannot use ESP-NOW (its ESP32-C6 does not offer it through ESP-Hosted), hence the WiFi.
The Giroscopio Esp-Now is on channel 1: keep the boat's router on channel 1 too, since the node's network
follows the router's channel.

## Image

GitHub Actions (`.github/workflows/p4.yml`) builds `navigate-p4.bin`, one file to write at **0x0**, in the
pre-release `p4-<branch>`.

`components/esp32_p4_module_dev_kit` is a copy of the `cfscn/esp32_p4_module_dev_kit` 1.1.8 board support
package (Apache-2.0) without the FT6x36 touch requirement, which is missing from its registry dependencies.
