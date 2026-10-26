on app.py 

# CanSat Control System (Team Vikram)

ESP32 CanSat transmitter + Glyph C6 ground receiver, linked by E220 LoRa, with a Flask web dashboard.

```
CanSat (ESP32 TX)  --LoRa JSON-->  Ground receiver (Glyph C6)  --WiFi HTTP-->  Flask dashboard (browser)
        ^                                    |                                        |
        +------ LoRa commands <--------------+<--- polls /api/commands every 1 s <-----+
```

| Folder                 | Board                        | Purpose                                                                                         |
| ---------------------- | ---------------------------- | ----------------------------------------------------------------------------------------------- |
| `tx_esp32/`          | ESP32 DevKit (30-pin, USB-C) | CanSat flight computer: sensors, GPS, SD log, calibration, apogee servo, buzzer, relay, LoRa TX |
| `rx_glyph_c6/`       | Glyph C6                     | Ground receiver: LoRa RX, WiFi, posts packets to the dashboard, forwards commands to the CanSat |
| `tx_telemetry_test/` | ESP32 DevKit                 | Sensors only, prints to the Serial Monitor (no LoRa). For checking wiring and sensors           |
| `dashboard/`         | PC                           | Flask backend + offline web dashboard                                                           |
| `refweb/`            | -                            | Reference web project (design only, ignored by git)                                             |

LoRa settings (both E220): 868.125 MHz, channel 18, 2.4 kbps, UART 9600 8N1, transparent mode (M0 = M1 = GND).

## Contents

1. [Quick start](#quick-start)
2. [Arduino IDE setup](#arduino-ide-setup)
3. [TX wiring](#tx-wiring-esp32-devkit) / [RX wiring](#rx-wiring-glyph-c6)
4. [Packet format and commands](#packet-format-and-commands)
5. [Calibration (BMP180 altitude, accelerometer, others)](#calibration)
6. [Flight control (apogee, servo, landing, buzzer)](#flight-control)
7. [Web dashboard](#web-dashboard)
8. [Receiver firmware](#receiver-firmware)
9. [Troubleshooting](#troubleshooting)

---

## Quick start

1. **Wire the TX** as in [TX wiring](#tx-wiring-esp32-devkit). Check sensors first with `tx_telemetry_test/` (Serial Monitor, 115200).
2. **Upload `tx_esp32/tx_esp32.ino`** to the ESP32 (board: ESP32 Dev Module).
3. **Wire the RX** and set `WIFI_SSID`, `WIFI_PASS`, `SERVER` in `rx_glyph_c6/rx_glyph_c6.ino`, then upload it (board: ESP32C6 Dev Module, USB CDC On Boot: Enabled).
4. **Start the dashboard** on the PC:
   ```
   cd dashboard
   pip install -r requirements.txt
   python app.py
   ```
5. Open `http://localhost:5000`. When the receiver polls the server the header shows the receiver online; when the first LoRa packet arrives it shows CONNECTED.
6. **On the launch pad**, with the CanSat standing still: press **Calibrate & re-arm**, then enter the **Target apogee** (metres) and press **Set**.

---

## Arduino IDE setup

**TX (ESP32 DevKit)**

- Board: **ESP32 Dev Module**, Serial Monitor 115200 baud.
- If upload stops at "Connecting....": hold **BOOT**, tap **EN**, release BOOT when "Writing" starts.

**RX (Glyph C6)**

- Board: **ESP32C6 Dev Module** (ESP32 Arduino core 3.x), Tools -> **USB CDC On Boot: Enabled**, Serial Monitor 115200 baud.

**Libraries** (Library Manager)

- DHT sensor library + Adafruit Unified Sensor
- Adafruit BMP085 Library (works for BMP180)
- MPU6050 by Electronic Cats (search "MPU6050"; also installs I2Cdev). Do not also install the Adafruit MPU6050 library: both define a class named `MPU6050`
- Adafruit INA219
- TinyGPSPlus
- ESP32Servo
- ArduinoJson (v7), used by TX and RX

---

## TX wiring (ESP32 DevKit)

The DevKit's **VIN** pin carries the 5 V from USB (or accepts 5 V from a battery boost). VIN powers everything that needs 5 V.

### Pin map

| Board pin | GPIO | Used for                                          |
| --------- | ---- | ------------------------------------------------- |
| `D21`   | 21   | I2C SDA (BMP180, MPU6050, INA219)                 |
| `D22`   | 22   | I2C SCL (BMP180, MPU6050, INA219)                 |
| `RX2`   | 16   | E220 TXD                                          |
| `TX2`   | 17   | E220 RXD                                          |
| `D25`   | 25   | GPS TX -> ESP32 RX                                |
| `D26`   | 26   | GPS RX <- ESP32 TX                                |
| `D18`   | 18   | SD SCK                                            |
| `D19`   | 19   | SD MI (MISO)                                      |
| `D23`   | 23   | SD MO (MOSI)                                      |
| `D5`    | 5    | SD CS                                             |
| `D34`   | 34   | MQ135 AO (through a divider; input-only ADC1 pin) |
| `D4`    | 4    | DHT11 data (see `DHT_PIN` in the sketch)        |
| `D13`   | 13   | Relay transistor (BC547 base via 1k)              |
| `D27`   | 27   | Servo signal                                      |
| `D33`   | 33   | Buzzer (+)                                        |
| `3V3`   | -    | 3.3 V sensors                                     |
| `VIN`   | -    | 5 V: E220, MQ135, servo, relay coil               |
| `GND`   | -    | common ground                                     |

The pin numbers are `#define`s at the top of `tx_esp32.ino`; if you move a wire, change the define. Leave `D0, D2, D12, D15` (boot strapping) and `RX0/TX0` (USB serial) free.

### I2C modules (shared bus, power from 3V3)

| Module         | VCC     | GND     | SCL     | SDA     | Address                                    |
| -------------- | ------- | ------- | ------- | ------- | ------------------------------------------ |
| BMP180 (GY-68) | `3V3` | `GND` | `D22` | `D21` | 0x77                                       |
| MPU6050        | `3V3` | `GND` | `D22` | `D21` | 0x68 (0x69 if AD0 is high; both are tried) |
| INA219         | `3V3` | `GND` | `D22` | `D21` | 0x40                                       |

INA219 current sensing: Vin+ to the battery positive, Vin- to the load / supply input, so the current flows through its shunt.

### E220 LoRa

| E220   | ESP32            |
| ------ | ---------------- |
| VCC    | `VIN` (5 V)    |
| GND    | `GND`          |
| TXD    | `RX2` (GPIO16) |
| RXD    | `TX2` (GPIO17) |
| M0, M1 | `GND`          |
| AUX    | not connected    |

Attach the antenna before powering on. A 30 dBm E220 draws large current bursts when it transmits: if the TX board keeps rebooting (the boot banner repeats in the Serial Monitor), give the E220 its own 5 V supply (at least 1 A, shared GND) with a 470 uF capacitor at its VCC.

### GPS NEO-6M

VCC `3V3`, GND `GND`, module TX -> `D25`, module RX -> `D26`.

### SD card (G-MOD)

3V3 `3V3`, GND `GND`, SCK `D18`, MO `D23`, MI `D19`, CS `D5`. D1, D2, CD not connected.

### DHT11

VCC `3V3`, GND `GND`, DATA -> the `DHT_PIN` pin (10k pull-up to 3V3 if the module has none).

### MQ135 (needs a voltage divider)

VCC `VIN` (5 V), GND `GND`. AO -> 10k -> `D34`, and `D34` -> 15k -> `GND`. The module outputs up to 5 V but the ESP32 ADC pin must stay under about 3.1 V. Let it warm up for a few minutes. The value is a raw ADC number (0 to 4095), not ppm.

### Relay with BC547

```
GPIO13 (D13) --[1k]-- BC547 base
BC547 emitter --------- GND
BC547 collector ------- relay coil pin 1
relay coil pin 2 ------ 5V (VIN)
1N4007 across the coil: stripe (cathode) to the 5V side
load on the relay COM / NO contacts
```

BC547 pinout (flat side facing you, legs down): C - B - E.

### Servo (parachute / payload release)

Signal `D27`, VCC 5 V (`VIN` or a separate 5 V supply), GND `GND`. Add a 470 uF capacitor across servo 5 V/GND; if the board resets when the servo moves, use a separate 5 V supply with common GND. The servo starts **locked at 0 degrees** and turns to **90 degrees** at apogee. Mount the horn so 0 degrees holds the release and 90 degrees frees it.

### Buzzer (active)

Long leg -> `D33`, other leg -> `GND`. Use an **active** buzzer (3 to 5 V). A small one is driven directly by the pin; for a louder one use a BC547 like the relay.

### Power summary

- `3V3`: BMP180, MPU6050, INA219, DHT11, GPS, SD.
- `VIN` (5 V): E220, MQ135, servo, relay coil.
- On battery, feed 5 V into `VIN` and `GND` from a boost / regulator. Do not feed VIN and USB 5 V at the same time unless the board has a protection diode.

## RX wiring (Glyph C6)

| E220   | Glyph C6        |
| ------ | --------------- |
| VCC    | `USB` (5 V)   |
| GND    | `GND`         |
| TXD    | `RX` (GPIO17) |
| RXD    | `TX` (GPIO16) |
| M0, M1 | `GND`         |

If nothing is received, swap the TXD / RXD wires.

---

## Packet format and commands

The TX sends one JSON line every 2 s (`SEND_MS`), about 190 bytes, with short keys to stay inside the E220's 200-byte sub-packet:

```json
{"n":12,"bt":25.3,"p":100800,"a":12.3,"dt":26,"h":48,"mq":512,"ax":0.12,"ay":0.03,"az":9.81,
 "la":12.345678,"lo":77.123456,"ga":123,"s":8,"v":4.95,"i":120,"r":0,"sv":0,"st":1,"ad":1,"tg":500}
```

| Key                    | Meaning                                                 | Key            | Meaning                         |
| ---------------------- | ------------------------------------------------------- | -------------- | ------------------------------- |
| `n`                  | packet number (used to count lost packets)              | `la`, `lo` | GPS latitude, longitude         |
| `bt`                 | BMP180 temperature, C                                   | `ga`         | GPS altitude above sea level, m |
| `p`                  | filtered absolute pressure, Pa                          | `s`          | GPS satellites                  |
| `a`                  | **altitude above the launch pad, m (calibrated)** | `v`          | INA219 bus voltage, V           |
| `dt`, `h`          | DHT11 temperature C, humidity %                         | `i`          | INA219 current, mA              |
| `mq`                 | MQ135 raw ADC                                           | `r`          | relay state                     |
| `ax`, `ay`, `az` | acceleration m/s2, calibrated (gyro is not sent)        | `sv`         | servo angle, degrees            |
| `st`                 | flight state 0 pad, 1 ascent, 2 descent, 3 landed       | `ad`         | auto deploy 1 on / 0 off        |
| `tg`                 | target apogee, m (0 = off)                              |                |                                 |

**A value that is not available is left out of the packet** (and is an empty cell in the CSV), never sent as 0: `la`, `lo`, `ga` only while the GPS has a fix younger than 5 s; `ax`, `ay`, `az` only if the MPU6050 answers; `bt`, `p`, `a` only if the BMP180 works; `dt`, `h` only if the DHT11 read succeeds; `v`, `i` only if the INA219 is present.

The same data is appended to `/flight.csv` on the SD card (columns: `seq,ms,bmpT,press,alt,dhtT,dhtH,mq,ax,ay,az,lat,lon,gpsAlt,sats,busV,mA,relay,servo,state,autoDeploy,targetApogee`). If an older `/flight.csv` with a different header is on the card, delete it.

### Uplink commands (dashboard -> receiver -> CanSat, JSON lines)

| Command                     | Action                                                                                             |
| --------------------------- | -------------------------------------------------------------------------------------------------- |
| `{"cal":1}`               | Calibrate altitude + accelerometer and re-arm (refused in flight)                                  |
| `{"tg":500}`              | Set the target apogee in metres above the pad, 0 = off (accepted only on the pad or after landing) |
| `{"dep":1}`               | Move the servo to the deploy position now                                                          |
| `{"ad":1}` / `{"ad":0}` | Auto deploy at apogee on / off                                                                     |
| `{"sv":90}`               | Move the servo to an angle (0 to 180)                                                              |
| `{"r":1}` / `{"r":0}`   | Relay on / off                                                                                     |
| `{"bz":1}` / `{"bz":0}` | Buzzer beacon on / off                                                                             |

---

## Calibration

Everything below runs automatically at power-on and again when you press **Calibrate & re-arm** on the dashboard. **Do it on the launch pad, CanSat standing still, MPU6050 Z axis vertical.** It is refused while the CanSat is in flight.

### How the BMP180 altitude is calibrated

The BMP180 measures air pressure; altitude is worked out from how much the pressure has dropped since the pad. The result is **height above the launch pad**, not above sea level, so the weather and the launch site's elevation do not matter.

1. **Factory calibration (automatic).** Each BMP180 stores its own correction coefficients (AC1..MD) in its internal memory. The Adafruit library reads them at `bmp.begin()` and uses them to turn the raw sensor values into temperature and pressure. Nothing for you to do. The sketch starts the sensor in **ultra-high-resolution mode** (the sensor averages 8 internal samples per reading, about 26 ms each).
2. **Pad calibration (`initBaro()` at boot, `calibrateBaro()` on command).** The TX takes 40 pressure readings, 20 ms apart (about 2 s). Readings outside 300 to 1100 hPa are thrown away. The rest are sorted, the lowest quarter and highest quarter are discarded (they are the noisy ones), and the middle half is averaged. That average is the **pad pressure** `P_pad`. It is printed as `Altitude zeroed at boot: pad pressure 1008.xx hPa` and saved to the ESP32's flash (key `p0`).
3. **Live filtering.** During operation the pressure is read every 100 ms (`BARO_SAMPLE_MS`) and the **median of the last 5 readings** is used (`BARO_MEDIAN_N`). A median removes single bad readings without smearing the signal: about 0.25 s delay, and spikes are ignored.
4. **Altitude.** With the filtered pressure `P`:

   ```
   altitude = 44330 * (1 - (P / P_pad) ^ 0.190295)     [metres above the pad]
   ```

   This is the standard barometric formula, but with `P_pad` in place of the sea-level pressure. Near the ground the pressure falls about 12 Pa (0.12 hPa) per metre, so 1 m of height is about 0.12 hPa.
5. **What is sent.** `a` = this altitude (1 decimal). `p` = the filtered pressure in Pa. The altitude at the pad should read about 0 m; indoors it moves by about +-0.5 to 1 m from air movement and sensor noise.
6. **Re-zero.** *Calibrate & re-arm* repeats step 2 and saves the new `P_pad`. Do it just before launch: weather changes the pressure by about 1 hPa per hour (roughly 8 m of drift per hour), so a calibration done an hour earlier is already off.
7. **Reset protection.** If the board resets in flight, it would otherwise zero itself in mid-air. At boot the TX compares the new pressure with the saved `P_pad`: if they differ by more than 3 hPa (`RESET_KEEP_PA`, about 25 m) it assumes a reset in flight and keeps the saved pad pressure. If you simply move to a site more than about 25 m different in height, press Calibrate & re-arm once.
8. **Check it.** In the Serial Monitor look for the `Altitude zeroed` line at boot. At rest the altitude should stay within about +-1 m of 0. Lift the CanSat 1 m and the reading should rise by about 1 m; carry it up a flight of stairs (about 3 m per floor) and check.

Accuracy: a BMP180 resolves about 0.25 m (noise) and is good to roughly 1 m in practice. The temperature offset constant `CAL_BMP_TEMP_OFFSET_C` only changes the reported temperature, not the altitude.

### Accelerometer (MPU6050)

With the CanSat still, the sketch averages 100 readings (1 s) and computes offsets so that **X = 0, Y = 0, Z = 1 g (9.81 m/s2)**. The offsets are saved to flash and subtracted from every reading, so pitch, roll and total acceleration on the dashboard start from a correct zero.

- It is skipped (and the saved offsets are used) if the CanSat is moving (noise above 0.35 m/s2) or the Z axis is not vertical. The Serial Monitor says which.
- Range is +-8 g (4096 LSB per g), so a ground impact and the launch acceleration are not clipped.

### Other sensors (fixed corrections)

At the top of `tx_esp32.ino`. Measure the sensor against a trusted reference and enter `reference - reading`:

| Constant                                          | Corrects                                                            |
| ------------------------------------------------- | ------------------------------------------------------------------- |
| `CAL_BMP_TEMP_OFFSET_C`                         | BMP180 temperature                                                  |
| `CAL_DHT_TEMP_OFFSET_C`, `CAL_DHT_HUM_OFFSET` | DHT11 temperature and humidity                                      |
| `CAL_PRESS_OFFSET_PA`                           | reported pressure only (altitude is unaffected)                     |
| `CAL_VOLT_SCALE`, `CAL_VOLT_OFFSET`           | INA219 voltage = reading * scale + offset (check with a multimeter) |
| `CAL_CURRENT_OFFSET_MA`                         | INA219 current zero offset                                          |

The MQ135 value stays a raw ADC reading (no ppm calibration).

---

## Flight control

The TX follows the flight with the calibrated altitude (10 samples per second). The state is sent in every packet (`st`) and shown on the dashboard.

| State        | Meaning                                        | How it is detected                                                                                                                                                                                                                                                                                                                 |
| ------------ | ---------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 0 Pre-launch | armed, servo locked at 0 deg                   | after power-on or Calibrate & re-arm                                                                                                                                                                                                                                                                                               |
| 1 Ascent     | launched                                       | altitude above `LAUNCH_ALT_M` (15 m)                                                                                                                                                                                                                                                                                             |
| 2 Descent    | apogee passed, **servo turns to 90 deg** | (a) the altitude reaches the **target apogee** you entered, or (b) the altitude has stayed more than `APOGEE_DROP_M` (3 m) below its highest point for `APOGEE_CONFIRM` (5) samples (0.5 s). Whichever happens first.                                                                                                    |
| 3 Landed     | on the ground, buzzer starts                   | **Impact:** total acceleration above `IMPACT_G` (3 g), checked every 20 ms. **Or** the altitude has stopped changing (under 1 m per 2 s) for `LAND_STEADY_MS` (2.5 s). Both only count after falling at least 20 m below the apogee (60% of it on low flights), so the apogee itself is never taken for a landing. |

### Target apogee (entered on the web)

Type the altitude in metres in *Command & Control > Target apogee* and press **Set**.

- The CanSat saves it in flash and reports it back in every packet (`tg`). The dashboard shows it in the Status card, in the Flight State Machine card, as a dashed line on the altitude chart, and logs "ACK target apogee ... confirmed by CanSat" in the event log when the CanSat confirms.
- During ascent, the moment the calibrated altitude reaches the target, the state goes to *Descent* and the servo turns to 90 deg. The natural apogee detection stays on as a backup.
- **Disable** (or 0) turns the target off: only the natural detection is used.
- It cannot be changed in flight (the CanSat refuses it). The dashboard accepts 0 to 10000 m.
- A target below 15 m deploys at about 15 m, because the CanSat counts as launched only above `LAUNCH_ALT_M`. Lower that define to test at low altitude.

### Safety

- Auto deploy cannot trigger on the pad: it is armed only after the altitude has risen above 15 m.
- The deployed state is saved in flash. If the board resets after deployment, the servo stays at 90 deg and does not re-lock. Calibrate & re-arm (on the pad) locks it again.
- Calibrate & re-arm is refused in flight, so a mistaken click cannot re-lock the servo.
- *Deploy now* tests the servo on the ground. *Auto deploy Off* disables the servo move but the flight state still follows the flight.
- A BMP180 reads to about 1 m at best, which is why the apogee drop is 3 m and must hold for half a second.

### Buzzer

- **Boot self-test:** one long beep = BMP180, MPU6050 and INA219 all found. Three short beeps = at least one is missing (see the Serial Monitor).
- **Landing beacon:** "beep beep" (two short beeps, a pause, repeat) as soon as the state becomes *Landed*, until you press Buzzer Off or re-arm.
- **From the dashboard:** Buzzer Beacon on / Off. Off also silences the automatic landing beacon.

All thresholds are `#define`s at the top of `tx_esp32.ino`; adjust them to your flight.

---

## Web dashboard

Start it with `python app.py` in `dashboard/`, then open `http://localhost:5000` (or `http://<PC-IP>:5000` from a phone on the same WiFi). Set another port with `PORT=5055 python app.py`.

- **Fully offline.** Chart.js, three.js, the fonts, the logo and the background image are in `dashboard/static/`. The 3D model is generated in code and the GPS track is drawn locally. No internet, no map tiles, no API keys.
- **Only real data.** The dashboard shows only what the CanSat transmitted. There is no simulator and no placeholder value: anything missing is shown as `-`.
- **Look.** Team Vikram branding (logo, mission strip, tabs) from the reference ground station, on the **Red Horizon** background (`static/assets/red-horizon-bg.webp`): black glass panels, red accents, HUD corner brackets. The **Light theme** button in the header switches to a light version; the choice is remembered in the browser.

### Header and mission strip

- **Status pill:** RECEIVER OFFLINE (the receiver has not polled for 5 s), WAITING FOR DATA, CONNECTED, or LINK LOST (no packet for 10 s, also shown as a red banner).
- **Counters:** packets received, packets lost (counted from gaps in the packet number `n`), mission time (since the first packet).
- **Strip:** max altitude, max vertical speed, duration, packet success (received / (received + lost)), current phase, packet loss.
- **Export CSV** downloads the log of the current server session.

### Dashboard tab

- **Left sidebar:** live telemetry (mission time, altitude, vertical speed, acceleration), GPS (latitude, longitude, GPS altitude, satellites), status (servo angle, auto deploy, target apogee, relay), angles (roll, pitch from the accelerometer).
- **Time vs Altitude:** altitude above the pad, plus the target apogee as a dashed line.
- **3D Orientation:** the 3D CanSat tilts with the real roll and pitch; drag to rotate, scroll to zoom. It opens its parachute in the descent state and lights an LED when the relay is on. If the browser has no WebGL it shows a simplified 2D view instead.
- **Charts:** vertical speed, temperature (BMP180 and DHT11), pressure, acceleration (X, Y, Z), air quality (MQ135), battery voltage and current.
- **Cards:** environment (temperatures, humidity, pressure, air quality), power (voltage, current, power), flight state machine (Pre-launch, Ascent, Apogee -> Descent, Landed) with the apogee and target apogee.
- **Command & Control · Uplink:**
  - *Calibrate & re-arm* (asks for confirmation; only on the pad)
  - *Deploy now (90 deg)* and *Auto deploy* On / Off
  - *Target apogee* (metres) Set / Disable
  - *Servo angle* slider + Send
  - *Relay* On / Off, *Buzzer* Off / Beacon on
    A command is queued on the server and sent to the CanSat at the receiver's next poll (about 1 s). When the CanSat's next packet reports the new value (servo angle, relay, auto deploy, target apogee) the event log shows an ACK line.

### Live Location tab

The GPS track in metres relative to the first fix (north up, range rings, scale), with latitude, longitude, GPS altitude, ground speed, distance from start and satellite count. *Clear trail* resets the start point.

### Data & Events tab

The last 100 packets (time, number, altitude, temperature, humidity, pressure, ax, ay, az, voltage, current, satellites, position, state, servo) and the mission event log: phase changes, packet gaps, signal acquired / lost, receiver online / offline, commands queued and acknowledged.

### Derived values (computed from real packets only)

- **Vertical speed** = change in altitude between two consecutive packets, divided by their time gap (not smoothed; not computed across a gap longer than 10 s).
- **Roll / pitch** (backend) from the calibrated acceleration: `roll = atan2(ay, az)`, `pitch = atan2(-ax, sqrt(ay^2 + az^2))`.
- **Total acceleration** = `sqrt(ax^2 + ay^2 + az^2) / 9.80665` in g. **Power** = voltage * current.

### Data logging

Every packet is written to `dashboard/logs/telemetry_<start time>.csv` (one file per server start; fixed columns, empty cells for missing values). The server keeps the last 3000 packets in memory; restarting it clears that history, so export the CSV or save `/api/history` first if you need it.

### API

| Endpoint                   | Used by   | Purpose                                                                                                                                                     |
| -------------------------- | --------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `POST /api/telemetry`    | receiver  | one compact JSON packet from the CanSat                                                                                                                     |
| `GET /api/commands`      | receiver  | pending commands; also the receiver's heartbeat                                                                                                             |
| `POST /api/command`      | dashboard | queue a command: `{"relay":0\|1}`, `{"servo":0-180}`, `{"cal":1}`, `{"deploy":1}`, `{"autodeploy":0\|1}`, `{"apogee":metres}`, `{"buzzer":0\|1}` |
| `GET /api/stream`        | dashboard | Server-Sent Events: live telemetry and status                                                                                                               |
| `GET /api/history?n=300` | dashboard | recent packets (up to 3000)                                                                                                                                 |
| `GET /api/status`        | dashboard | link, receiver, packet / loss counters                                                                                                                      |
| `GET /api/export`        | dashboard | download the current CSV log                                                                                                                                |

---

## Receiver firmware

`rx_glyph_c6/rx_glyph_c6.ino`:

1. Set `WIFI_SSID`, `WIFI_PASS` and `SERVER` (`http://<PC-IP>:5000`, find the IP with `ipconfig`). The Glyph C6 uses 2.4 GHz WiFi. The PC and the receiver must be on the same network, and that network must let devices talk to each other (campus / office WiFi sometimes blocks it; a phone hotspot works).
2. The receiver reads LoRa bytes without blocking, so WiFi problems never stop LoRa reception. It validates each line as JSON (must contain `n`), posts it to `/api/telemetry`, and every second asks `/api/commands` for commands to forward over LoRa. If the server is unreachable it skips HTTP for 4 s at a time.
3. Every 5 s it prints a status line, e.g. `[status] LoRa bytes=2310 good=12 bad=0 | WiFi=192.168.0.50 | dashboard failures=0`.
4. WiFi name, password and server address are written in the sketch: move them to a separate ignored file before pushing to GitHub.

---

## Troubleshooting

| Symptom                                         | Check                                                                                                                                                                                                                              |
| ----------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Receiver status shows `LoRa bytes=0`          | Nothing arrives from the E220: wiring (E220 TXD -> RX GPIO17), M0 and M1 to GND, antenna, power, and that the TX board is running (TX Serial Monitor prints `Sent (...)`). If the TX keeps rebooting, power the E220 separately. |
| Bytes arrive but `bad` rises                  | Garbled data: E220 channel / air rate / address differ between the two modules.                                                                                                                                                    |
| `good` rises but `dashboard failures` rises | WiFi or server: PC IP changed (run `ipconfig`, update `SERVER`), Windows Firewall blocks Python, or the WiFi isolates devices.                                                                                                 |
| Dashboard shows nothing / old page              | Press Ctrl+F5. After a code change restart `app.py` (the old server keeps the old backend).                                                                                                                                      |
| Target apogee box missing or Set does nothing   | Hard-refresh the page and restart `app.py`; upload the latest `tx_esp32.ino`; the LoRa link must be working (ACK appears in the event log).                                                                                    |
| No `la` / `lo` / `s` in the packet        | GPS wiring or power (GPS TX -> `D25`). Run `tx_telemetry_test` and read the `GPS chars` count: 0 = no data from the GPS. A first fix can take minutes and needs a view of the sky.                                           |
| MPU6050 not found                               | I2C scan in the Serial Monitor must list 0x68; check VCC `3V3`, SDA `D21`, SCL `D22`; remove the Adafruit MPU6050 library if installed.                                                                                      |
| `Accel calibration skipped`                   | The CanSat was moving or its Z axis was not vertical; stand it still and press Calibrate & re-arm.                                                                                                                                 |
| Altitude drifts                                 | Normal slow drift from weather (about 8 m per hour); press Calibrate & re-arm just before launch.                                                                                                                                  |
| No `dt` / `h`                               | DHT11 wiring, `DHT_PIN` define, and the pull-up.                                                                                                                                                                                 |
| `v` is about 0.9 V, `i` about 1 mA          | The INA219 is not in series with the battery / supply.                                                                                                                                                                             |
| Servo does not deploy at apogee                 | Auto deploy must be On, the CanSat must have climbed above 15 m, and the servo needs enough current (separate 5 V supply, 470 uF capacitor).                                                                                       |
| 3D model missing                                | The browser may have WebGL off; a simplified 2D view is shown instead. Turn on hardware acceleration.                                                                                                                              |

## Git

`.gitignore` excludes `refweb/` (reference project), `dashboard/logs/`, Python caches and editor folders.
