# Navigate node for Heltec WiFi LoRa 32 V4, V3 and V2

Firmware for a **Heltec WiFi LoRa 32 (868 MHz)**: the newer **V4**, the **V3** or the older **V2**, with a GPS module. One source for the three boards: the differences are listed just below. The board has no chart screen, so it does the navigation work and a phone, tablet or computer shows it in a browser:

- reads the GPS;
- exchanges name, position, course and speed with the other nodes over LoRa, using the same packet as the T-Deck plotter, and relays packets (mesh);
- computes the collision alarm (closest point of approach);
- creates its own WiFi network and serves a web app.

The user interface is written in English and translated into Italian; the language is chosen in the Setup page.

## V4, V3 or V2: which one do I have, and what changes

The version is printed on the board. The V4 is the only one with a connector for a GPS module on the board; the V2 is the only one with micro USB.

| | **Heltec V4** (V4.2, V4.3) | **Heltec V3** | **Heltec V2** |
|---|---|---|---|
| Chip, USB | ESP32-S3, USB-C straight to the chip | ESP32-S3, USB-C through a CP2102 | ESP32, micro USB |
| Radio | SX1262 + amplifier, 22 dBm at the antenna | SX1262, 22 dBm | SX1276, 20 dBm |
| Talks with the other Navigate nodes | yes | yes | yes (same packet, same air settings) |
| Image on the flasher page | `heltec-v4-node.bin` ("Heltec V4 — node") | `heltec-v3-node.bin` ("Heltec V3 — node") | `heltec-v2-node.bin` ("Heltec V2 — node") |
| PlatformIO environment | `heltec_wifi_lora_32_V4` | `heltec_wifi_lora_32_V3` (the default) | `heltec_wifi_lora_32_V2` |
| GPS | the Heltec GPS module (L76K) on the board's GPS connector | external module on pins 47 / 48 | external module on pins 17 / 23 |
| Buzzer (optional) | pin 3 | pin 2 | pin 13 |
| SD card with charts (optional) | yes, other pins than the V3 | yes | no |
| Compass: Giroscopio Esp-Now or wired BNO08x (optional) | yes (wired one on other pins) | yes | no: heading from the GPS course |
| Black box on SD | yes | yes | no |
| Dead reckoning without GPS | yes | yes | yes (GPS only, no compass) |
| Battery voltage in Setup | yes | yes | no ("-") |
| Tried on a real board | **not yet** | yes | one board: start-up, radio, WiFi (its display did not answer) |

Everything else (web app, LoRa traffic and mesh, collision alarm, messages, waypoints and routes, track, anchor watch, MOB, weather) is the same on the three. The pins of each board are at the top of `src/main.cpp`: the V4 is the `BOARD_HELTEC_V4` block, the V2 the `BOARD_HELTEC_V2` parts; the V4 pins of radio, amplifier and GPS are the ones of the Navplotter-Linux modem for the V4.

**V4 not tried yet**: the build is checked, the board has not been seen working. On the serial port it says at start which amplifier it found (`Radio front end GC1109 (Heltec V4.2)` or `KCT8103L (Heltec V4.3)`).

## Using it

1. Power the board. The OLED shows the WiFi network name and the address.
2. Join the WiFi network `Navigate-<node name>` (default password `navigate`, change it in Setup).
3. Open `http://192.168.4.1` in the browser. It can be added to the home screen.

Pages:

| Page | What it does |
|---|---|
| Map | own position, other nodes, waypoints, line to the destination. Drag to pan, pinch or +/− to zoom, the ring button follows the boat. Tap a node or waypoint for details, long press to add a waypoint. |
| Compass | heading-up compass with the bearing of the destination. Heading is the compass when there is one, else the GPS course. |
| Nearby | list of received nodes with distance, bearing, closest approach and signal. |
| Waypoints | add, rename, delete, go to. The Routes tab builds ordered lists of waypoints; following a route moves the destination to the next waypoint on arrival (within 0.05 NM) and shows the distance still to go. Stored on the board. |
| Setup | language, node name, node type, alarm range, alarm sound, chart source, WiFi password, status. |

### Connection

The Setup page offers three scenarios:

| Scenario | Node | Phone | Charts |
|---|---|---|---|
| Off-grid | creates its own WiFi | joins the node WiFi | SD card on the node |
| Node WiFi, online charts | creates its own WiFi | joins the node WiFi, uses mobile data for charts | online |
| Boat WiFi | joins the boat WiFi (name and password entered in Setup) | joins the boat WiFi | online, through the boat router |

On the boat WiFi the node is reached at `http://<node name>.local` or at the address shown on its display. The node's own WiFi stays on in every scenario, so the node can always be reached at `http://192.168.4.1` even if the boat WiFi is off or the password is wrong. Choosing a scenario presets the chart source, which can still be changed.

### Privacy

The **Share my position over LoRa** option in Setup decides whether the node transmits its own position. When it is off the node is invisible to the others, but it still receives them, raises the collision alarm and relays their packets through the mesh.

### Node type

A node can be a **boat**, a **person** or an **object** (for example a crew member's beacon, a tender, a buoy). The type is sent over LoRa and each type has its own symbol: arrow, ring with a dot, diamond.

### Alarms

The collision alarm fires when a node inside the **alarm range** (3, 6 or 12 NM) is predicted to pass closer than 0.1 NM within 5 minutes. The banner turns red and, if enabled, the phone beeps and vibrates (tap the page once after opening it, browsers only allow sound after a touch). The **Silence** button on the red banner mutes the current alarm only, without changing the Setup option: it lasts while those nodes stay in alarm, and a new node in alarm sounds again.

### Charts

- **Online**: OpenStreetMap tiles, needs internet on the phone.
- **SD card on the node**: tiles in `/tiles/z/x/y.jpg`, the same card layout as the T-Deck. Needs a micro SD SPI module (V4 and V3). Ready-made charts of the whole Adriatic, and how to put them on the card step by step: [Navigate-carte](https://github.com/digitalimpresys/Navigate-carte).
- **None**: plain background.

## Messages

Short texts (63 characters at most) between Navigate nodes, over LoRa and through the mesh, next to the positions:

- to **one node**: the message is repeated until that node confirms it has arrived ("received"), and the sender is told again when somebody there has read it ("read"). After four tries without a confirmation it shows "NO ANSWER";
- to **everybody** in range: sent twice, no confirmation asked.

The node has no chart screen: messages are written and read from the **Chat** page of the web app, also reached from a node's pop-up on the map and from the Nearby page.

An incoming message comes up over whatever page is open, with a sound repeated until it is closed. Only nodes with this firmware, switched on and in range, receive anything, and a packet can be lost: this is a convenience, not a safety system. Messages are kept in memory (the last 12) and are lost at power-off. A beacon asleep (Segnalatore) receives nothing.

The protocol is in `include/nav_messages.h`, which must be the same file in every Navigate that has messages. The web app reads and writes them through `/api/messages`.

## MOB and weather

The web app also has the two modules of the Android app and of the Linux node, the same files as `web/` of Navplotter-Linux:

- **MOB** (`web/navplotter-mob.js`): the red man-overboard button over every page. A tap puts a waypoint with a lifebuoy at the boat's position, makes it the destination and sounds an alarm until that waypoint is deleted.
- **Weather and passage planning** (`web/navplotter-meteo.js`): wind, current and thunderstorms on the chart, and the Plan tab in Waypoints (times, wind, current and waves for each leg of a route, tacks from the boat's polar). The forecasts come from Open-Meteo and are downloaded by the phone, so it needs internet of its own: on the boat WiFi, or on mobile data while joined to the node WiFi. The node does not download them.

## Wiring

| Function | V4 pin | V3 pin | V2 pin |
|---|---|---|---|
| GPS module RX (board TX) | GPS connector (38) | 47 | 17 |
| GPS module TX (board RX) | GPS connector (39) | 48 | 23 |
| SD module SCK / MOSI / MISO / CS (optional) | 47 / 6 / 48 / 4 | 5 / 6 / 7 / 4 | not available |
| Wired compass BNO08x SDA / SCL (optional) | 43 / 44 | 41 / 42 | not available |
| Buzzer (optional) | 3 | 2 | 13 |

On the V4 the pins 2, 5, 7 and 46 drive the radio amplifier and 34, 38-42 the GPS connector: nothing else must go there, which is why the SD card, the wired compass and the buzzer are on other pins than on the V3.

The GPS speed is detected automatically.

## Repository

This node used to live in the folder `navplotter-heltec/` of the T-Deck repository ([Navigate-lilygo-tdeck-plus](https://github.com/digitalimpresys/Navigate-lilygo-tdeck-plus)); it has its own repository now, with its whole git history. The T-Deck plotter, the simulators and the chart tools stay there. The ESP-NOW transmitters and receivers are in [Esp-Now](https://github.com/digitalimpresys/Esp-Now).

## Building

```
~/.platformio/penv/bin/pio run -e heltec_wifi_lora_32_V4 -t upload   # V4
~/.platformio/penv/bin/pio run -e heltec_wifi_lora_32_V3 -t upload   # V3
~/.platformio/penv/bin/pio run -e heltec_wifi_lora_32_V2 -t upload   # V2
```

Without `-e` PlatformIO builds the V3. The easier way, without a compiler, is the flasher page: pick "Heltec V4 — node", "Heltec V3 — node" or "Heltec V2 — node". If a V4 does not get into upload mode: hold the PRG key (BOOT) while plugging the cable in.

The workflow **Firmware nodo Heltec** (`.github/workflows/firmware.yml`) builds the V4, the V3 and the V2 on every change, merges each into one image (`heltec-v4-node.bin`, `heltec-v3-node.bin`, `heltec-v2-node.bin`) and leaves them in the `firmware` branch, from where they go to the [Navigate flasher page](https://github.com/digitalimpresys/Navplotter-Flasher).

The web app is `web/index.html`; `tools/embed_web.py` puts `web/navplotter-meteo.js` and `web/navplotter-mob.js` inside it and compresses it into `src/web_page.h` before every build. When those two files change in Navplotter-Linux, copy them here. `web/index.html` and the other `web/navplotter-*.js` modules are shared with the T-Deck plotter (`web/` in Navigate-lilygo-tdeck-plus): keep the copies the same.
`include/traffic_packet.h` (packet, radio settings, mesh) must stay identical to the copies in the T-Deck plotter and in the simulators.

## Track

The node records the boat's track by itself: a point every 25 metres made good, none while the boat is still, also with the phone off. The points are kept in memory (4000 at most, about 54 nautical miles; when full the oldest quarter is dropped) and saved to the internal storage every couple of minutes, so they survive a restart. In the web app, page Waypoints, tab **Track**: length, start and duration, show on the map, **Save as GPX** (for OpenCPN, Google Earth and the like), **New track**. The web app reads it through `/api/track`, `/api/track.gpx` and `/api/track/new`; the code is in `include/nav_track.h`. On the serial port: `track`, `tracknew`, and `tracktest` to add made-up points on the desk.

## Anchor watch

The ⚓ button of the web app (under the MOB one) sets the anchor at the boat's position with a swinging radius (20-150 m, or any from 10 to 500). The node keeps point and radius on its flash and checks the distance once a second, also with the phone off; after a restart the watch goes on. Outside the circle for 8 seconds in a row, or without a GPS position for a minute, the alarm goes on: red banner and sound in the web app, `ANCHOR DRAG` on the bottom line of the display, and on the optional buzzer five beeps every two seconds, also with the alarm sound switched off. Back inside for 20 seconds it ends on its own. The **PRG** key, or Silence in the web app, quiets it for five minutes. Weigh anchor from the web app.

## Compass, dead reckoning and black box

The same as on the Linux node (Navplotter-Linux, `navplotter/imu.py`, `stima.py`, `blackbox.py`): the filter and the compass reader are ported line by line, with the same numbers, and were checked against the Python ones on a simulated passage (same results to the last digit). V3 and V4 only for the compass and the black box; the dead reckoning runs on the V2 too, with the GPS alone.

**The compass is optional**: the node is used only when it finds one, and without it everything works as before, with the GPS course as heading. Two kinds, the wired one wins when both are there.

**ESP-NOW compass** ("Giroscopio Esp-Now", source in the [Esp-Now](https://github.com/digitalimpresys/Esp-Now) repository, folder `giroscopio-bno08x`, also on the Navigate flasher page; the same transmitter the T-Deck uses; `include/nav_imu.h`): an ESP32 with a BNO08x that broadcasts heading, heel, pitch and rate of turn on WiFi channel 1. The node hears it on its own WiFi, at no cost; one transmitter serves the T-Deck and the node together. While the node is joined to the boat WiFi the radio follows the router's channel and the compass is not heard. If the WiFi goes off (an object set to switch it off), the node keeps the radio on for 2 minutes looking for the compass and then switches it off if nothing is heard. On the Compass page of the web app it shows as **Giroscopio Esp-Now · Cal x/3** (green from 2/3).

**Wired compass (BNO08x: BNO080, BNO085, BNO086)** on its own I2C bus, so that it does not disturb the display: **3V3** (not Ve), **GND**, **SDA to GPIO 41**, **SCL to GPIO 42** (V4: **43** and **44**), short wires. Address 0x4A or 0x4B, found by itself; no library. The node looks for it at start and every 10 seconds, so it can be plugged in later. Board flat, chip up, X arrow towards the bow, away from iron, speakers and cables with current. It calibrates itself: after some slow turns the calibration in Setup goes to 2 or 3. On the serial port `imu` shows what it reads (both kinds); `set imuoffset 90` adds 90 degrees to the heading if the board is mounted turned (the dead reckoning uses only the changes of the heading, so it does not need it). With the compass the display shows `GPS 9 sat  HDG 118`.

**Compass in the web app** (`web/navplotter-bussola.js`). The Compass page turns with the compass heading (magnetic) when there is one, else with the GPS course, else, without a fix, with the estimated course, and says which under the number. On the chart a small see-through compass rose, heading up, shows the same heading (`M` compass, `COG` GPS, `STIMA` estimate in amber; `M ?` while the compass is not calibrated yet): a long press moves it, a tap opens the Compass page.

**Dead reckoning.** While the GPS has a fix a Kalman filter follows it in its shadow. Without a fix for 5 seconds the web app draws the boat at the estimated position, in amber, inside the ellipse that holds it 95 times in 100, with a banner; with the compass it follows the turns. After 30 minutes, or with an ellipse wider than two miles, it is declared not reliable. The display shows `NO GPS 3:20 DR 340m` (` H` when the compass steers it). The estimate never goes into the node's own position: it is not transmitted, not added to the track. `dr` on the serial port shows it.

**Black box** on the SD card, in `/log`, one file a day (`2026-11-26.jsonl`) in the same format as the Linux node, so `tools/stima_replay.py` there replays it: GPS once a second when moving (once a minute when still), compass the same, dead reckoning every 10 seconds. Nothing is written before the GPS has given the date once (the board has no clock). Days older than 30 are deleted; closed days are not compressed. Setup > Download the recordings gives them all in a zip (`/api/log.zip`, or `/api/log.zip?day=2026-11-26` for one day); it is slow over WiFi, about 11 MB per day of sailing, and the black box pauses during the download. `log` on the serial port shows its state.

## NMEA 2000 instruments and AIS (optional)

An ESP32 with a CAN transceiver, the **NMEA 2000 bridge** (repository [Esp-Now](https://github.com/digitalimpresys/Esp-Now), folder `ponte-nmea2000`, image `ponte-n2k-espnow.bin` on the flasher page), listens to the boat's NMEA 2000 network without transmitting and broadcasts over ESP-NOW, on the same channel as the Giroscopio Esp-Now, the instruments once a second and the AIS ships as they arrive. The node needs no setting: when the bridge is heard, `/api/state` has

- `n2k`: `{"ok":true,"age":0,"rate":45,"depth":12.7,"stw":5.20,"aws":14.2,"awa":42,"tws":10.1,"twa":61,"twd":301,"twdMag":false,"waterTemp":17.5,"airTemp":21.0,"pressure":1013.2,"battery":12.60}` in knots, degrees, metres, °C, hPa and volts, only the values heard in the last ten seconds; `null` if the bridge was never heard. `depth` already includes the transducer offset (from the waterline or under the keel, as the instruments show it). When the bridge sends no true wind direction (no heading on the network) the node adds the true wind angle to its own heading: the compass (magnetic, `twdMag` true) or the GPS course.
- `ais`: the ships, `{"mmsi","name","call","shipType","cls":"A"|"B","len","beam","lat","lon","sog","cog","hdg","age","stale","dist","brg","cpaValid","cpa","tcpa","alarm","muted"}` (sog, cog, hdg `null` when not available). AIS ships have the same collision alarm as LoRa boats (same profile, Silence button, OLED and buzzer); at most 40, the one heard least recently makes room.

Like the compass, the bridge is heard only while the node's radio is on channel 1, that is with the node's own network (not while it is joined to the boat WiFi). Serial command `n2k`: bridge status, AIS counters and the values.

## Buzzer

An optional buzzer on **pin 2** (pin 3 on the V4, pin 13 on the V2) gives the collision alarm a voice that does not need the phone: three beeps every three seconds while a node is on a collision course, and two beeps when a message comes in. The pin gives a 2.7 kHz square wave at 3.3 V: a passive piezo buzzer goes straight between the pin and GND; anything that takes more than a few milliamps needs a transistor. It follows the "alarm sound" setting, and the Silence button of the web app quiets it for a minute. On the serial port, `beep` gives three beeps and `sd` lists what is on the card.

## Notes on the Heltec V2

The differences are in the table at the top. On the V2 the GPS is optional (without it the node still receives, relays and raises the collision alarm from the other nodes), and if the display does not answer the node works without it: on the one V2 tried the display did not answer, so the display on a V2 has not been seen working yet.

## Not done yet

SD card tiles tested on real hardware, NMEA output for other navigation apps.

## USB cable link

An Android tablet or phone plugged into the node with a USB cable uses it without WiFi: the Navigate
Core Junior app sends the same requests as over WiFi down the cable (`include/nav_cavo.h`, the same file
as in the T-Deck firmware) and falls back to WiFi when the cable does not answer. WiFi and ESP-NOW
(compass, instrument bridge) stay on. iPhone and iPad cannot use the cable and stay on WiFi. If the
tablet does not power the board through a C-to-C cable (some Samsung tablets with the Heltec V3), use a
USB-C to USB-A OTG adapter and a USB-A to USB-C cable. Since 0.16.0 the WiFi runs at 11 dBm without power
saving, which keeps phones connected.
