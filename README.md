# CanSat Control System (Team Vikram)

ESP32 CanSat flight computer + Glyph C6 ground receiver, linked by E220 LoRa, with a Flask web dashboard.

## The mission

1. A **drone picks up the CanSat** (primary parachute already packed on it) and climbs to about **1000 m**.
2. The drone **drops** it. The CanSat falls freely.
3. After falling **200 m, at 800 m above the ground**, the servo turns from **0 deg to 90 deg** and the **parachute is ejected**.
4. The CanSat lands under the parachute, the buzzer beeps so it can be found.
5. During the whole flight **all sensor data is sent to the ground receiver** (every 2 s) and logged to the SD card.

**The parachute can not be ejected on the way up.** Automatic release needs a real free fall *and* a real fall in altitude *and* the CanSat going down; manual release from the dashboard is refused while the CanSat is being carried up (details in [Flight control](#flight-control)).

```
CanSat (ESP32 TX)  --LoRa JSON-->  Ground receiver (Glyph C6)  --WiFi HTTP-->  Flask dashboard (browser)
        ^                                    |                                        |
        +------ LoRa commands <--------------+<--- polls /api/commands every 1 s <-----+
```

| Folder | Board | Purpose |
|---|---|---|
| `tx_esp32/` | ESP32 DevKit (30-pin, USB-C) | CanSat flight computer: sensors, GPS, SD log, calibration, drop detection, parachute servo, buzzer, LoRa TX |
| `rx_glyph_c6/` | Glyph C6 | Ground receiver: LoRa RX, WiFi, OLED, posts packets to the dashboard, forwards commands to the CanSat |
| `tx_telemetry_test/` | ESP32 DevKit | Sensors only, prints to the Serial Monitor (no LoRa, no flight logic). For checking wiring and sensors |
| `dashboard/` | PC | Flask backend + offline web dashboard |
| `refweb/` | - | Reference web project (design only, ignored by git) |

LoRa settings (both E220): 868.125 MHz, channel 18, 2.4 kbps, UART 9600 8N1, transparent mode (M0 = M1 = GND).

## Contents
1. [Quick start](#quick-start)
2. [Arduino IDE setup](#arduino-ide-setup)
3. [TX wiring](#tx-wiring-esp32-devkit) / [RX wiring](#rx-wiring-glyph-c6)
4. [Packet format and commands](#packet-format-and-commands)
5. [Calibration (BMP180 altitude, accelerometer, others)](#calibration)
6. [Flight control (drone drop, parachute release, landing, buzzer)](#flight-control)
7. [Pre-flight checklist](#pre-flight-checklist)
8. [Web dashboard](#web-dashboard)
9. [Receiver firmware](#receiver-firmware)
10. [Troubleshooting](#troubleshooting)

---

## Quick start

1. **Wire the TX** as in [TX wiring](#tx-wiring-esp32-devkit). Check the sensors first with `tx_telemetry_test/` (Serial Monitor, 115200).
2. **Upload `tx_esp32/tx_esp32.ino`** to the ESP32 (board: ESP32 Dev Module). The Serial Monitor boot text must show `firmware: drone-drop v4` and `parachute release altitude 800 m` (if not, an older build is running).
3. **Wire the RX**, set `WIFI_SSID`, `WIFI_PASS`, `SERVER` in `rx_glyph_c6/rx_glyph_c6.ino`, then upload it (board: ESP32C6 Dev Module, USB CDC On Boot: Enabled).
4. **Start the dashboard** on the PC:
   ```
   cd dashboard
   pip install -r requirements.txt
   python app.py
   ```
5. Open `http://localhost:5000`. The header shows CONNECTED when LoRa packets arrive.
6. **Team ID:** it is `CAN7USAT_048`, set in `#define TEAM_ID` at the top of `tx_esp32.ino` and in `TEAM_ID` at the top of `dashboard/app.py` (or the environment variable `TEAM_ID`). It is written into the TEAM ID column and into the file names.
7. **On the ground**, with the CanSat standing still: press **Delete SD log** (optional), press **Calibrate & re-arm**, check that the **Pre-flight check** card says **READY** (it also shows the release altitude, 800 m by default; change it with *Parachute release altitude > Set* if needed).
8. The drone takes the CanSat up. The release altitude can still be changed while it is carried.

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
- **MPU6050 by Electronic Cats** (the sketch uses `#include <MPU6050.h>`; it also installs I2Cdev). The Adafruit MPU6050 library is a different library and is not used here.
- Adafruit INA219
- TinyGPSPlus
- ESP32Servo
- ArduinoJson (v7), used by TX and RX
- Adafruit SSD1306 + Adafruit GFX Library (RX only, for the 0.96" OLED)

---

## TX wiring (ESP32 DevKit)

The DevKit's **VIN** pin carries the 5 V from USB (or accepts 5 V from a battery boost). VIN powers everything that needs 5 V.

### Pin map

| Board pin | GPIO | Used for |
|---|---|---|
| `D21` | 21 | I2C SDA (BMP180, MPU6050, INA219) |
| `D22` | 22 | I2C SCL (BMP180, MPU6050, INA219) |
| `RX2` | 16 | E220 TXD |
| `TX2` | 17 | E220 RXD |
| `D25` | 25 | GPS TX -> ESP32 RX |
| `D26` | 26 | GPS RX <- ESP32 TX |
| `D18` | 18 | SD SCK |
| `D19` | 19 | SD MI (MISO) |
| `D23` | 23 | SD MO (MOSI) |
| `D5` | 5 | SD CS |
| `D34` | 34 | MQ135 AO (through a divider; input-only ADC1 pin) |
| `D4` | 4 | DHT11 data (`#define DHT_PIN 4`) |
| `D27` | 27 | Servo signal |
| `D33` | 33 | Buzzer (+) |
| `3V3` | - | 3.3 V sensors |
| `VIN` | - | 5 V: E220, MQ135, servo |
| `GND` | - | common ground |

There is no relay in this build. The pin numbers are `#define`s at the top of `tx_esp32.ino`; if you move a wire, change the define. Leave `D0, D2, D12, D15` (boot strapping) and `RX0/TX0` (USB serial) free.

### I2C modules (shared bus, power from 3V3)

| Module | VCC | GND | SCL | SDA | Address |
|---|---|---|---|---|---|
| BMP180 (GY-68) | `3V3` | `GND` | `D22` | `D21` | 0x77 |
| MPU6050 | `3V3` | `GND` | `D22` | `D21` | 0x68 (0x69 if AD0 is high; both are tried) |
| INA219 | `3V3` | `GND` | `D22` | `D21` | 0x40 |

INA219 current sensing: Vin+ to the battery positive, Vin- to the load / supply input, so the current flows through its shunt.

### E220 LoRa

| E220 | ESP32 |
|---|---|
| VCC | `VIN` (5 V) |
| GND | `GND` |
| TXD | `RX2` (GPIO16) |
| RXD | `TX2` (GPIO17) |
| M0, M1 | `GND` |
| AUX | not connected |

Attach the antenna before powering on. A 30 dBm E220 draws large current bursts when it transmits: if the TX board keeps rebooting (the boot banner repeats in the Serial Monitor), give the E220 its own 5 V supply (at least 1 A, shared GND) with a 470 uF capacitor at its VCC.

### GPS NEO-6M
VCC `3V3`, GND `GND`, module TX -> `D25`, module RX -> `D26`.

### SD card (G-MOD)
3V3 `3V3`, GND `GND`, SCK `D18`, MO `D23`, MI `D19`, CS `D5`. D1, D2, CD not connected.

### DHT11
VCC `3V3`, GND `GND`, DATA -> the `DHT_PIN` pin (10k pull-up to 3V3 if the module has none).

### MQ135 (needs a voltage divider)
VCC `VIN` (5 V), GND `GND`. AO -> 10k -> `D34`, and `D34` -> 15k -> `GND`. The module outputs up to 5 V but the ESP32 ADC pin must stay under about 3.1 V. Let it warm up for a few minutes. The value is a raw ADC number (0 to 4095), not ppm.

### Servo (parachute release)
Signal `D27`, VCC 5 V (`VIN` or a separate 5 V supply), GND `GND`. Add a 470 uF capacitor across servo 5 V/GND; if the board resets when the servo moves, use a separate 5 V supply with common GND. The servo starts **locked at 0 degrees** and turns to **90 degrees** to eject the parachute. Mount the horn so 0 degrees holds the parachute and 90 degrees frees it.

### Buzzer (active)
Long leg -> `D33`, other leg -> `GND`. Use an **active** buzzer (3 to 5 V). A small one is driven directly by the pin; for a louder one drive it through a BC547 (D33 -> 1k -> base, emitter to GND, buzzer between VIN and collector).

### Power summary
- `3V3`: BMP180, MPU6050, INA219, DHT11, GPS, SD.
- `VIN` (5 V): E220, MQ135, servo.
- On battery, feed 5 V into `VIN` and `GND` from a boost / regulator. Do not feed VIN and USB 5 V at the same time unless the board has a protection diode.

## RX wiring (Glyph C6)

| E220 | Glyph C6 |
|---|---|
| VCC | `USB` (5 V) |
| GND | `GND` |
| TXD | `RX` (GPIO17) |
| RXD | `TX` (GPIO16) |
| M0, M1 | `GND` |

If nothing is received, swap the TXD / RXD wires.

**0.96" OLED (SSD1306, 128x64, I2C, 4 pins):** VCC -> `3V3`, GND -> `GND`, SDA -> `SDA` (GPIO4), SCL -> `SCL` (GPIO5). I2C address 0x3C (0x3D is tried too). The screen shows **RECEIVER** with the WiFi address, the packet count, bad packets, the time since the last packet and the dashboard status; for 1.5 s after every valid LoRa packet it shows **PACKET RECEIVED** with the packet number, the altitude and the flight phase. If the OLED is not found the Serial Monitor says so and the receiver works normally without it.

---

## Packet format and commands

The TX sends **all its data in one JSON line every 2 s** (`SEND_MS`), about 150 to 235 bytes depending on which sensors have data, with short keys:

```json
{"n":12,"t":37,"bt":25.3,"p":89400,"a":1000.1,"mx":1000.4,"vs":-45.2,"dt":26,"h":48,"mq":512,"ax":0.12,"ay":0.03,"az":9.81,
 "gt":50412,"la":12.345678,"lo":77.123456,"ga":1123.4,"s":8,"v":7.40,"i":120,"sv":0,"st":2,"ad":1,"tg":800,"sc":0}
```

| Key | Meaning | Key | Meaning |
|---|---|---|---|
| `n` | packet number = PACKET COUNT (first packet is 1; used to count lost packets) | `la`, `lo` | GPS latitude, longitude |
| `t` | seconds since the CanSat was powered on = TIME STAMPING | `gt` | GNSS time: UTC seconds since midnight |
| `bt` | BMP180 temperature, C | `ga` | GPS altitude above sea level, m |
| `p` | filtered absolute pressure, Pa | `s` | GPS satellites |
| `a` | **altitude above the launch pad, m (calibrated)** | `v` | INA219 bus voltage, V |
| `mx` | highest altitude so far = the drop altitude, m (measured on the CanSat, survives lost packets) | `i` | INA219 current, mA |
| `vs` | vertical speed, m/s, positive = up (measured on the CanSat at 10 Hz) | `sv` | servo angle, degrees |
| `dt`, `h` | DHT11 temperature C, humidity % | `st` | flight state 0 pad, 1 carried, 2 falling, 3 parachute, 4 landed, 5 servo open (re-arm needed) |
| `mq` | MQ135 raw ADC | `ad` | auto release 1 on / 0 off |
| `ax`, `ay`, `az` | acceleration m/s2, calibrated (gyro is not sent) | `tg` | parachute release altitude, m above the pad (0 = open right after the drop) |
| | | `sc` | SD log clears since boot, -1 = no SD card |

**A value that is not available is left out of the packet** (and is an empty cell in the CSV), never sent as 0: `la`, `lo`, `ga` only while the GPS has a fix younger than 5 s; `ax`, `ay`, `az` only if the MPU6050 answers; `bt`, `p`, `a`, `mx`, `vs` only if the BMP180 works; `dt`, `h` only if the DHT11 read succeeded in the last 15 s; `v`, `i` only if the INA219 is present.

A full packet can reach about 235 bytes, a little over the E220's default 200-byte sub-packet. The E220 then sends it as two radio packets and the receiver reassembles the line, so this works; if you prefer one radio packet per line, set the E220 sub-packet size to 240 bytes with the Ebyte configuration tool.

### Competition telemetry file (CSV)

The competition asks for the telemetry in a fixed table and a file named **`Flight_<TEAM_ID>.csv`**, for example `Flight_CAN7USAT_048.csv`. Both the CanSat's SD card and the dashboard write this file in the same format (the header row is the first line):

| # | Parameter (CSV column) | Content | Resolution / format |
|---|---|---|---|
| 1 | `TEAM ID` | team number | `CAN7USAT_048` (set `TEAM_ID`) |
| 2 | `TIME STAMPING` | time since the CanSat was powered on | seconds |
| 3 | `PACKET COUNT` | count of transmitted packets | integer (first packet = 1) |
| 4 | `ALTITUDE` | altitude relative to the ground (the calibrated pad) | 0.1 m |
| 5 | `PRESSURE` | atmospheric pressure | 1 Pa |
| 6 | `TEMP` | temperature (BMP180) | 0.1 C |
| 7 | `VOLTAGE` | voltage of the power bus (INA219) | 0.01 V |
| 8 | `GNSS TIME` | time from the GNSS receiver: UTC seconds since midnight | seconds |
| 9 | `GNSS LATITUDE` | latitude | 0.0001 deg |
| 10 | `GNSS LONGITUDE` | longitude | 0.0001 deg |
| 11 | `GNSS ALTITUDE` | altitude from the GNSS receiver | 0.1 m |
| 12 | `GNSS SATS` | satellites connected | integer |
| 13 | `ACCEL X`, `ACCEL Y`, `ACCEL Z`, `ROLL`, `PITCH` | accelerometer data: acceleration, and roll and pitch from it | m/s2 (2 decimals); deg (0.1) |
| 14 | `GYRO SPIN RATE` | spin rate of a mechanical gyro | deg/s. **Empty: this CanSat has no mechanical gyro** |
| 15 | `FLIGHT SOFTWARE STATE` | `BOOT` (first 6 s), `IDLE` (on the ground), `LAUNCH_DETECT` (carried by the drone), `RELEASED` (falling), `DEPLOY` (servo at 90 deg), `LANDED`, `REARM_NEEDED` (started with the servo open) | text |
| 16 | `OPTIONAL DATA` | optional objectives: humidity and air quality, e.g. `RH=76;AQ=1702` | text |
| | `TEMP DHT11`, `CURRENT MA`, `VERTICAL SPEED`, `MAX ALTITUDE`, `SERVO ANGLE`, `AUTO RELEASE`, `RELEASE ALTITUDE` | additional fields appended after the required ones | |

A value that is not available (for example GPS without a fix) is an **empty cell**, never a made-up number.

- **On the CanSat:** the SD card log is `/Flight_<TEAM_ID>.csv` (if the card refuses the long name, `/flight.csv` is used; the Serial Monitor prints `SD log file: ...`). One row is written for every packet sent (every 2 s).
- **On the PC:** the dashboard writes `dashboard/logs/Flight_<TEAM_ID>.csv` from the received packets and **Download Flight CSV** (in the dashboard header) saves it with the correct name. **New flight file** archives the current file (`Flight_<TEAM_ID>_archived_<time>.csv`) and starts a fresh one; every dashboard start also starts a fresh file and keeps the old one. A second file `raw_<start time>.csv` with every field as received is kept for debugging (`/api/export_raw`).
- The SD file has every packet the CanSat sent; the PC file only has the packets that arrived over LoRa. The competition grades the transmitted telemetry; the SD file is the backup for the post-flight review.

### SD card log (delete from the dashboard)
**Deleting the SD log without a card reader:** press *Delete SD log* in *Command & Control* (it asks for confirmation). The CanSat deletes its log file (and older log names) and starts a new file with a fresh header. The event log shows "ACK SD log deleted and recreated" when it is done, and the Status card shows `SD log: logging (cleared 1x)`. It is refused while the CanSat is carried, falling or under the parachute, and the dashboard says "no card" if the CanSat reports no SD card. Do it on the ground before a flight so the log only holds that flight. It does not touch the PC logs in `dashboard/logs/`. A log from an older firmware (different columns) is replaced by one press.

### Uplink commands (dashboard -> receiver -> CanSat, JSON lines)

LoRa is half-duplex: the CanSat's radio cannot hear a command while it is transmitting its own telemetry (about half of the time). So:
- The **receiver holds each command and sends it right after it receives a telemetry packet**, the moment the CanSat's radio has just finished transmitting and is listening.
- The **dashboard server re-sends a command every 4 s until the CanSat confirms it** in a telemetry packet, up to 8 tries. Servo angle, auto release, release altitude, deploy and SD clear are confirmed this way. If a command is never confirmed the event log says "Command NOT confirmed". Calibrate and Buzzer cannot be confirmed from telemetry, so they are sent twice.

| Command | Action | Accepted when |
|---|---|---|
| `{"cal":1}` | Calibrate altitude + accelerometer, lock the servo, re-arm | pad, landed, servo open (refused while carried / falling / parachute) |
| `{"tg":800}` | Set the parachute release altitude in metres above the pad, 0 = open right after the drop | pad, carried, landed, servo open (not while falling) |
| `{"dep":1}` | Move the servo to 90 deg now | **refused while the CanSat is carried up** (accepted on the ground and while falling) |
| `{"sv":90}` | Move the servo to an angle (0 to 180) | same as `dep` |
| `{"ad":1}` / `{"ad":0}` | Auto release of the parachute on / off | always |
| `{"bz":1}` / `{"bz":0}` | Buzzer beacon on / off | always |
| `{"sdc":1}` | Delete the SD log and start a new one | not while carried / falling / parachute |

---

## Calibration

Everything below runs automatically at power-on and again when you press **Calibrate & re-arm** on the dashboard. **Do it on the ground where the drone will take off (the "pad"), with the CanSat standing still in its flight position.**

### How the BMP180 altitude is calibrated

The BMP180 measures air pressure; altitude is worked out from how much the pressure has dropped since the pad. The result is **height above the launch pad**, not above sea level, so the weather and the launch site's elevation do not matter. The 800 m release altitude is therefore 800 m above the pad.

1. **Factory calibration (automatic).** Each BMP180 stores its own correction coefficients (AC1..MD) in its internal memory. The Adafruit library reads them at `bmp.begin()` and uses them to turn the raw sensor values into temperature and pressure. Nothing for you to do. The sketch starts the sensor in **ultra-high-resolution mode** (the sensor averages 8 internal samples per reading, about 26 ms each).
2. **Pad calibration (`initBaro()` at boot, `calibrateBaro()` on command).** The TX takes 40 pressure readings, 20 ms apart (about 2 s). Readings outside 300 to 1100 hPa are thrown away. The rest are sorted, the lowest quarter and highest quarter are discarded (they are the noisy ones), and the middle half is averaged. That average is the **pad pressure** `P_pad`. It is printed as `Altitude zeroed at boot: pad pressure 1008.xx hPa` and saved to the ESP32's flash (key `p0`).
3. **Live filtering.** During operation the pressure is read every 100 ms (`BARO_SAMPLE_MS`) and the **median of the last 5 readings** is used (`BARO_MEDIAN_N`). A median removes single bad readings without smearing the signal: about 0.2 s delay, and spikes are ignored.
4. **Altitude.** With the filtered pressure `P`:
   ```
   altitude = 44330 * (1 - (P / P_pad) ^ 0.190295)     [metres above the pad]
   ```
   This is the standard barometric formula, but with `P_pad` in place of the sea-level pressure. Near the ground the pressure falls about 12 Pa (0.12 hPa) per metre, so 1 m of height is about 0.12 hPa.
5. **What is sent.** `a` = this altitude (1 decimal). `p` = the filtered pressure in Pa. The altitude at the pad should read about 0 m; indoors it moves by about +-0.5 to 1.5 m from air movement and sensor noise (spikes to 3 m were seen on a desk).
6. **Re-zero.** *Calibrate & re-arm* repeats step 2 and saves the new `P_pad`. Do it just before the drone takes off: weather changes the pressure by about 1 hPa per hour (roughly 8 m of drift per hour), so a calibration done an hour earlier is already off by several metres.
7. **Reset protection.** If the board resets in flight, it would otherwise zero itself in mid-air. At boot the TX compares the new pressure with the saved `P_pad`: if they differ by more than 3 hPa (`RESET_KEEP_PA`, about 25 m) it assumes a reset away from the ground and keeps the saved pad pressure.
8. **Ground = 0.** While the CanSat stands on the ground in Pre-launch, any altitude within +-1.5 m (`GROUND_DEADBAND_M`) is sent as exactly 0, the vertical speed within +-1.5 m/s as 0, and the maximum altitude stays 0, so barometer noise never shows as negative altitudes or a fake "max altitude". Also on the ground, the pad pressure slowly follows the weather (time constant about 50 s, only while the altitude is within +-3 m of the pad), so a CanSat left armed for hours does not slowly "climb" with the weather, and it can never re-zero itself in the air.
9. **Check it.** In the Serial Monitor look for the `Altitude zeroed` line at boot. At rest the altitude should stay within about +-1.5 m of 0. Lift the CanSat 1 m and the reading should rise by about 1 m; carry it up a flight of stairs (about 3 m per floor) and check.

Accuracy: a BMP180 resolves about 0.25 m (noise) and is good to roughly 1 m in practice, plus the slow weather drift. The temperature offset constant `CAL_BMP_TEMP_OFFSET_C` only changes the reported temperature, not the altitude.

### Accelerometer (MPU6050) and how it is mounted
The MPU6050 can sit in the CanSat in any orientation. Set `MPU_MOUNT` at the top of `tx_esp32.ino` to the sensor axis that points **up** when the CanSat stands in its flight position (default `1` = the sensor's **-Y** points up, i.e. gravity reads -1 g on Y; this is how it is mounted now):

| `MPU_MOUNT` | Sensor axis pointing up |
|---|---|
| 0 | +Z (board lying flat) |
| 1 | -Y |
| 2 | +Y |
| 3 | +X |
| 4 | -X |
| 5 | -Z (upside down) |

The readings are remapped so the CanSat's own Z axis always points up. Check it with the CanSat standing upright: the packet should show `az` about +9.8 and `ax`, `ay` about 0, and the dashboard roll and pitch about 0 with the 3D model upright. If the model lies on its side or `az` is about -9.8 or 0, try another mounting number.

With the CanSat still, the sketch averages 100 readings (1 s) and computes offsets so that **X = 0, Y = 0, Z = 1 g (9.81 m/s2)**. The offsets are saved to flash and subtracted from every reading, so pitch, roll and total acceleration on the dashboard start from a correct zero.
- It is skipped (and the saved offsets are used) if the CanSat is moving (noise above 0.35 m/s2) or is not standing in its flight position (for example lying on its side). The Serial Monitor says which.
- Free-fall and landing detection use the **total** acceleration, so they work in any orientation.
- Range is +-8 g (4096 LSB per g), so a ground impact and the parachute shock are not clipped.
- Some GY-521 clones report `WHO_AM_I=0x70` (an MPU6500). They work the same for acceleration.

### Other sensors (fixed corrections)
At the top of `tx_esp32.ino`. Measure the sensor against a trusted reference and enter `reference - reading`:

| Constant | Corrects |
|---|---|
| `CAL_BMP_TEMP_OFFSET_C` | BMP180 temperature |
| `CAL_DHT_TEMP_OFFSET_C`, `CAL_DHT_HUM_OFFSET` | DHT11 temperature and humidity |
| `CAL_PRESS_OFFSET_PA` | reported pressure only (altitude is unaffected) |
| `CAL_VOLT_SCALE`, `CAL_VOLT_OFFSET` | INA219 voltage = reading * scale + offset (check with a multimeter) |
| `CAL_CURRENT_OFFSET_MA` | INA219 current zero offset |

The MQ135 value stays a raw ADC reading (no ppm calibration).

---

## Flight control

The TX follows the flight with the calibrated altitude (10 samples per second, with the real sample times) and the accelerometer (50 per second). The state is sent in every packet (`st`) and shown on the dashboard.

| State | Meaning | How it is detected |
|---|---|---|
| 0 Pre-launch | on the ground, armed, servo locked at 0 deg | after power-on or Calibrate & re-arm |
| 1 Carried | lifted by the drone | altitude above 15 m (`LAUNCH_ALT_M`) **continuously for 3 s** (`CARRY_HOLD_MS`), so a barometer spike on a desk never counts |
| 2 Falling | **released from the drone** | **free fall:** total acceleration below 0.45 g (`FREEFALL_G`) for 250 ms (`FREEFALL_MS`). While it hangs on the drone it always reads about 1 g; falling it reads about 0 g. **Backup** (if the accelerometer fails): going down faster than 8 m/s (`FALL_SPEED_MPS`) for 1 s **and** at least 20 m below the highest altitude (`FALL_MIN_DROP_M`). |
| 3 Parachute | **servo at 90 deg, parachute ejected** | while Falling, **all** of: auto release is on; the CanSat is going **down** faster than 2 m/s (`MIN_DESCENT_MPS`); it has really lost at least 10 m since its highest point (`DEPLOY_MIN_LOSS_M`); and its altitude, projected 0.4 s ahead (`DEPLOY_LEAD_S`), is at or below the release altitude (800 m) |
| 4 Landed | on the ground, buzzer starts | the altitude has stopped changing (under 1 m per 2 s) for 2.5 s, **or** a jolt of more than 3 g (`IMPACT_G`) followed by standing still (altitude steady 1.3 s later). A jolt within 2 s after the parachute opened is ignored (that is the parachute opening shock). Both only count after falling at least 20 m below the drop altitude. |
| 5 Servo open | **not a flight state:** the board was powered on with the servo still open (saved in flash) while on the ground | after a restart near the saved pad pressure. The dashboard shows "SERVO OPEN - RE-ARM" and no phase is marked done. Press **Calibrate & re-arm** to lock the servo. |

### Parachute release altitude (entered on the web)
The default is **800 m above the pad** (`DEFAULT_RELEASE_ALT_M`: the drop at 1000 m minus 200 m). Change it in *Command & Control > Parachute release altitude* and press **Set**.
- The CanSat saves it in flash (key `rel`) and reports it back in every packet (`tg`). The dashboard shows it in the Status card, the Pre-flight check, the Flight State Machine card and as a dashed line on the altitude chart, and logs "ACK parachute release altitude ... confirmed by CanSat" when the CanSat confirms. An older release altitude saved by earlier firmware is ignored (it used a different key), so after the first upload the value is 800 m.
- **0 / Disable:** the parachute opens right after the drop is detected (after the 10 m altitude-loss check). A real release altitude is the safer choice.
- If the CanSat is dropped at or below the release altitude, the servo opens right after the drop is detected.
- It can be changed **on the ground, while the drone is carrying the CanSat up (LoRa works in the air), and after landing**, but not once it is falling. The dashboard accepts 0 or 4 to 10000 m.
- The altitude is measured from the pad where you calibrated. If the landing field is higher or lower than the pad, the CanSat still opens at the altitude above the *pad*.
- **Why it opens 0.4 s early:** the barometer filter lags about 0.2 s and the servo needs about 0.25 s to move. At 40 m/s that is about 16 m, so the trigger is projected ahead; in the simulation the servo reached 90 deg at a true altitude of about 794 m for an 800 m setting.

### Safety: no ejection while going up
- **Automatic release** only works in the *Falling* state, which needs a real free fall (or the backup's 8 m/s and 20 m drop), and then also needs the CanSat **moving down** at more than 2 m/s and a real **altitude loss of 10 m**. While climbing with the drone none of this can be true.
- **A false free-fall reading while still on the drone** (air pocket, bump), even when it happens while climbing through 800 m, therefore can not open the parachute. If the CanSat keeps climbing for 2 s after such a false "release", the state returns to *Carried* by itself. (Tested in simulation, including a glitch at 800 m on the way up and in the hover at 1000 m.)
- **Manual release is refused while the CanSat is carried up:** *Deploy now* and the servo slider are refused in the *Carried* state, and in the first seconds of the climb (above 5 m before *Carried* is declared), unless the CanSat is going down faster than 3 m/s. On the ground and while falling they work, so the manual backup stays available during the fall.
- **On the ground at power-on** the servo always starts at 0 deg (locked), unless the saved "already deployed" state says otherwise (see below).
- The deployed state is saved in flash. If the board resets or is powered off after the parachute opened, the servo stays at 90 deg and does not re-lock by itself. After a restart **on the ground** the CanSat reports *Servo open* (state 5) so you can press **Calibrate & re-arm** to lock the servo again; after a reset **in the air** (pressure far from the saved pad pressure) it keeps tracking the descent.
- If the board resets while falling and before the parachute opened, the saved pad pressure is kept and the fast-descent backup still detects the fall.
- *Calibrate & re-arm* and *Delete SD log* are refused while carried, falling or under the parachute.
- The automatic release depends on the altitude sensor (BMP180). If it fails the CanSat can not release by itself (three short beeps at boot warn you); you can still press *Deploy now* once it is falling.

### Reliability features in the firmware
- **Watchdog:** if `loop()` hangs for 5 s the board restarts itself (the saved flight state and pad pressure are kept).
- **I2C recovery:** after 1.5 s of garbage pressure readings the I2C bus and the BMP180 are restarted.
- **DHT11 is not read while Falling** (a slow read must not delay the altitude samples that matter then); the last good value (up to 15 s old) is sent instead.
- **Timestamped speed:** the vertical speed uses the real time between altitude samples, so a slow loop never distorts it.

### If the servo opened by itself
The servo can only open after the state reaches *Falling*, which needs a real free fall. If it moved on your desk, check the Serial Monitor: it prints `CARRIED`, `RELEASED from the drone (...)` and `PARACHUTE` with the reason. Then press **Calibrate & re-arm** to lock it again. The boot line `firmware: drone-drop v4` shows which code is running; older code with "apogee" detection could trigger from barometer wander.

### Buzzer
- **Boot self-test:** one long beep = BMP180, MPU6050 and INA219 all found. Three short beeps = at least one is missing (see the Serial Monitor).
- **Landing beacon:** "beep beep" (two short beeps, a pause, repeat) as soon as the state becomes *Landed*, until you press Buzzer Off or re-arm.
- **From the dashboard:** Buzzer Beacon on / Off. Off also silences the automatic landing beacon.

All thresholds are `#define`s at the top of `tx_esp32.ino`.

---

## Pre-flight checklist

The dashboard's **Pre-flight check** card (left sidebar) turns green item by item and shows **READY** when everything required is right: LoRa link, altitude sensor, accelerometer calibrated and upright (az = +1 g, ax and ay = 0), servo locked at 0 deg, auto release ON, release altitude set, phase Pre-launch and SD card. Altitude zero, GPS fix and battery voltage are shown as advice (amber when not OK).

Before the first real flight:
1. Upload the latest `tx_esp32.ino` and `rx_glyph_c6.ino`; the TX boot text shows `firmware: drone-drop v4` and `parachute release altitude 800 m`.
2. **Sensors:** the Serial Monitor shows `BMP180:1 MPU6050:1 INA219:1 SD:1` and one long beep. Altitude reads about 0 m at rest.
3. **Servo:** press *Deploy now (90 deg)* on the ground and check the parachute mechanism is freed (0 deg holds, 90 deg frees). Then *Calibrate & re-arm* and check it locks again.
4. **Bench drop:** set a release altitude of 5 to 8 m. Calibrate on the floor, carry the CanSat up more than 5 m and hold it there for 3 s (stairs / balcony; the Serial Monitor must print `CARRIED`), then drop it **onto something soft** (a pillow, a mattress; a free fall of about 0.6 s from 2 m is enough). The Serial Monitor prints `RELEASED from the drone ... (free fall)`, `PARACHUTE` and `LANDED`; the dashboard phases follow. Never drop it on a hard floor. This is the only test of the free-fall detector. Afterwards set the release altitude back to 800 m.
5. **Climb safety test:** while carrying it up the stairs, press *Deploy now*: the Serial Monitor must print `Manual servo command refused`, and the servo must not move.
6. **Link:** test the LoRa link at a few hundred metres, and the GPS fix outdoors with a view of the sky (a first fix takes minutes).
7. **Power:** run everything from the flight battery. If the board resets when the radio transmits or the servo moves, give those parts their own 5 V supply.
8. **Final steps on the ground at the launch site:** *Delete SD log*, *Calibrate & re-arm* (CanSat standing still), check **READY**, check the release altitude shows 800 m.
9. Keep *Deploy now* ready on the ground station as a manual backup while it falls (it works once the CanSat is going down; needs the radio link), and make sure the mechanical release works without software.

---

## Web dashboard

Start it with `python app.py` in `dashboard/`, then open `http://localhost:5000` (or `http://<PC-IP>:5000` from a phone on the same WiFi). Set another port with `PORT=5055 python app.py`. After changing any dashboard file restart `app.py` and press Ctrl+F5 in the browser.

- **Fully offline.** Chart.js, three.js, the fonts, the logo and the background image are in `dashboard/static/`. The 3D model is generated in code and the GPS track is drawn locally. No internet, no map tiles, no API keys.
- **Only real data.** The dashboard shows only what the CanSat transmitted. There is no simulator and no placeholder value: anything missing is shown as `-`.
- **Look.** Team Vikram branding (logo, mission strip, tabs) from the reference ground station, on the **Red Horizon** background (`static/assets/red-horizon-bg.webp`): black glass panels, red accents, HUD corner brackets. The **Light theme** button in the header switches to a light version; the choice is remembered in the browser.

### Header and mission strip
- **Status pill:** RECEIVER OFFLINE (the receiver has not polled for 5 s), WAITING FOR DATA, CONNECTED, or LINK LOST (no packet for 10 s, also shown as a red banner).
- **Counters:** packets received, packets lost (counted from gaps in the packet number `n`), mission time (since the first packet).
- **Strip:** max altitude (the CanSat's own `mx`), max vertical speed, duration, packet success (received / (received + lost)), current phase, packet loss.
- **Download Flight CSV** saves the competition file `Flight_<TEAM_ID>.csv`; **New flight file** archives it and starts a fresh one.

### Dashboard tab
- **Left sidebar:** live telemetry (mission time, altitude, vertical speed, acceleration), GPS (latitude, longitude, GPS altitude, satellites), status (servo angle, auto release, parachute release altitude, SD log), **Pre-flight check**, angles (roll, pitch from the accelerometer).
- **Time vs Altitude:** altitude above the pad, plus the parachute release altitude as a dashed line.
- **3D Orientation:** the 3D CanSat tilts with the real roll and pitch; drag to rotate, scroll to zoom. It shows the parachute open in the Parachute and Landed states and lights an LED while the servo is open. If the browser has no WebGL it shows a simplified 2D view instead.
- **Charts:** vertical speed, temperature (BMP180 and DHT11), pressure, acceleration (X, Y, Z), air quality (MQ135), battery voltage and current.
- **Cards:** environment (temperatures, humidity, pressure, air quality), power (voltage, current, power), flight state machine (Pre-launch, Carried by drone, Released / falling, Parachute open, Landed) with the drop altitude and the parachute release altitude. In the *Servo open* state no step is highlighted and an orange hint says to press Calibrate & re-arm; after a real landing the hint says the same to prepare another flight.
- **Command & Control · Uplink:**
  - *Calibrate & re-arm* (asks for confirmation; only on the ground)
  - *Deploy now (90 deg)* and *Auto release parachute* On / Off
  - *Parachute release altitude* (metres) Set / Disable
  - *SD card log* Delete (wipes the CanSat's SD log, no card reader needed)
  - *Servo angle* slider + Send
  - *Buzzer* Off / Beacon on

  A command is queued on the server, handed to the receiver at its next poll, and re-sent every 4 s until a telemetry packet shows the new value (see [Uplink commands](#uplink-commands-dashboard---receiver---cansat-json-lines)). The event log shows an ACK line when the CanSat confirms it, or "Command NOT confirmed" after 8 tries.

### Live Location tab
The GPS track in metres relative to the first fix (north up, range rings, scale), with latitude, longitude, GPS altitude, ground speed, distance from start and satellite count. *Clear trail* resets the start point.

### Data & Events tab
The last 100 packets (time, number, altitude, temperature, humidity, pressure, ax, ay, az, voltage, current, satellites, position, state, servo) and the mission event log: phase changes (carried, released, parachute, landed), packet gaps, signal acquired / lost, receiver online / offline, commands queued and acknowledged.

### Derived values
- **Vertical speed, max altitude:** taken from the CanSat's own `vs` and `mx` when present (more accurate, and the max survives lost packets); if they are missing the dashboard falls back to the difference between two consecutive packets.
- **Roll / pitch** (backend) from the calibrated acceleration: `roll = atan2(ay, az)`, `pitch = atan2(-ax, sqrt(ay^2 + az^2))`.
- **Total acceleration** = `sqrt(ax^2 + ay^2 + az^2) / 9.80665` in g. **Power** = voltage * current.

### Data logging
Every received packet is written to `dashboard/logs/Flight_<TEAM_ID>.csv` in the competition format (see [Competition telemetry file](#competition-telemetry-file-csv)) and to `dashboard/logs/raw_<start time>.csv` with every field as received. The server keeps the last 3000 packets in memory; restarting it clears that history, but the files stay (the previous Flight file is renamed with `_archived_<time>`).

### API
| Endpoint | Used by | Purpose |
|---|---|---|
| `POST /api/telemetry` | receiver | one compact JSON packet from the CanSat |
| `GET /api/commands` | receiver | commands that are due (re-sent every 4 s until confirmed); also the receiver's heartbeat |
| `POST /api/command` | dashboard | queue a command: `{"servo":0-180}`, `{"cal":1}`, `{"deploy":1}`, `{"autodeploy":0\|1}`, `{"release":metres}` (0 or 4 to 10000), `{"sdclear":1}`, `{"buzzer":0\|1}` |
| `GET /api/stream` | dashboard | Server-Sent Events: live telemetry and status |
| `GET /api/history?n=300` | dashboard | recent packets (up to 3000) |
| `GET /api/status` | dashboard | link, receiver, packet / loss counters, pending and failed commands |
| `GET /api/export` | dashboard | download `Flight_<TEAM_ID>.csv` (competition format) |
| `GET /api/export_raw` | dashboard | download the raw log (every field) |
| `POST /api/newfile` | dashboard | archive the current Flight file and start a new one |

---

## Receiver firmware

`rx_glyph_c6/rx_glyph_c6.ino`:
1. Set `WIFI_SSID`, `WIFI_PASS` and `SERVER` (`http://<PC-IP>:5000`, find the IP with `ipconfig`; no spaces inside the address). The Glyph C6 uses 2.4 GHz WiFi. The PC and the receiver must be on the same network, and that network must let devices talk to each other (campus / office WiFi sometimes blocks it; a phone hotspot works).
2. The receiver reads LoRa bytes without blocking, so WiFi problems never stop LoRa reception. It validates each line as JSON (must contain `n`) and posts it to `/api/telemetry`. If the server is unreachable it skips HTTP for 4 s at a time.
3. Every second it asks `/api/commands` for due commands and **queues** them; the queue is sent over LoRa right after the next telemetry packet arrives (when the CanSat is listening). If no telemetry arrives for 6 s it tries every 3 s anyway.
4. The OLED shows **RECEIVER** and, for 1.5 s after each valid packet, **PACKET RECEIVED**.
5. Every 5 s it prints a status line, e.g. `[status] LoRa bytes=2310  good=12  bad=0 | WiFi=192.168.0.50 | dashboard failures=0`, and `Uplink -> {...}` whenever it sends a command.
6. WiFi name, password and server address are written in the sketch: move them to a separate ignored file before pushing to GitHub.

---

## Troubleshooting

| Symptom | Check |
|---|---|
| Receiver status shows `LoRa bytes=0` | Nothing arrives from the E220: wiring (E220 TXD -> RX GPIO17), M0 and M1 to GND, antenna, power, and that the TX board is running (TX Serial Monitor prints `Sent (...)`). If the TX keeps rebooting, power the E220 separately. |
| Bytes arrive but `bad` rises | Garbled data: E220 channel / air rate / address differ between the two modules. |
| `good` rises but `dashboard failures` rises | WiFi or server: PC IP changed (run `ipconfig`, update `SERVER`), Windows Firewall blocks Python, or the WiFi isolates devices. |
| Dashboard shows nothing / old page / buttons missing | Press Ctrl+F5. After a code change restart `app.py` (the old server keeps the old backend). |
| "Command NOT confirmed" in the event log | The command never reached the CanSat or was refused (for example while carried or falling). Check `Uplink -> ...` lines on the receiver, the LoRa link, and that the latest `tx_esp32.ino` is uploaded. |
| *Deploy now* / servo slider does nothing | The Serial Monitor says `Manual servo command refused`: the CanSat is carried or above 5 m and not falling. This is the protection against ejecting during the climb. |
| Release altitude Set does nothing | Hard-refresh the page, restart `app.py`, upload the latest `tx_esp32.ino`, and check the LoRa link (the ACK line must appear). |
| Pre-flight check says NOT READY | Read the red rows: servo not 0 deg, auto release off, release altitude 0, phase not Pre-launch (press Calibrate & re-arm), accelerometer not 1 g (CanSat not standing, MPU6050 missing) or SD card missing. |
| Phase shows "SERVO OPEN - RE-ARM" | The servo was open when the CanSat started (saved in flash). Hold it still and press Calibrate & re-arm. |
| Servo opened by itself | See [If the servo opened by itself](#if-the-servo-opened-by-itself). |
| Servo does not open the parachute | Auto release must be On; the state must have reached Falling (the Serial Monitor prints `RELEASED from the drone`); the altitude must have dropped by 10 m and be at or below the release altitude; the BMP180 must work; the servo needs enough current (separate 5 V supply, 470 uF capacitor). |
| No `la` / `lo` / `s` in the packet | GPS wiring or power (GPS TX -> `D25`). Run `tx_telemetry_test` and read the `GPS chars` count: 0 = no data from the GPS. A first fix can take minutes and needs a view of the sky. |
| MPU6050 not found | The I2C scan in the Serial Monitor must list 0x68; check VCC `3V3`, SDA `D21`, SCL `D22`; make sure the Electronic Cats MPU6050 library is installed. |
| `Accel calibration skipped` | The CanSat was moving or not standing in its flight position; stand it upright and still and press Calibrate & re-arm. |
| Pre-flight check: "Accelerometer calibrated, upright" is red | `az` must read about +9.8 and `ax`, `ay` about 0. Stand the CanSat upright and still and press Calibrate & re-arm; if `az` is about -9.8 or 0 even then, change `MPU_MOUNT`. |
| Altitude drifts | Normal slow drift from weather (about 8 m per hour); press Calibrate & re-arm just before launch. |
| No `dt` / `h` | DHT11 wiring, `DHT_PIN` define, and the pull-up. |
| `v` is about 0.9 V, `i` about 1 mA | The INA219 is not in series with the battery / supply. |
| SD log button says no card | The SD module is not detected (wiring, 3V3, card format FAT32); the boot text shows `SD:0`. |
| 3D model missing | The browser may have WebGL off; a simplified 2D view is shown instead. Turn on hardware acceleration. |
| Flight CSV has empty cells | An empty cell means the CanSat did not send that value (GPS without a fix, a sensor that is missing). GYRO SPIN RATE is always empty (no mechanical gyro). |
| "New flight file" says it could not archive | The CSV is open in another program (for example Excel): close it and try again. |
| OLED stays blank | Wiring (VCC 3V3, GND, SDA GPIO4, SCL GPIO5) and the Adafruit SSD1306 library; the Serial Monitor says `OLED not found` if the address 0x3C / 0x3D does not answer. |

## Git
`.gitignore` excludes `refweb/` (reference project), `tx_telemetry_test/` (bench sensor test, kept locally), `dashboard/logs/` and Python caches / virtual environments. Do not commit real WiFi passwords.
