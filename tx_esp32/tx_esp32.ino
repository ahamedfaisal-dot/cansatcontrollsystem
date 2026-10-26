#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <DHT.h>
#include <Adafruit_BMP085.h>   // works for BMP180
#include <MPU6050.h>           // "MPU6050" by Electronic Cats
#include <Adafruit_INA219.h>
#include <TinyGPSPlus.h>
#include <ESP32Servo.h>
#include <ArduinoJson.h>
#include <Preferences.h>

// ---------------- Pins (ESP32 DevKit, 30-pin) ----------------
#define LORA_RX    16   // E220 TXD -> RX2 (GPIO16)
#define LORA_TX    17   // E220 RXD -> TX2 (GPIO17)
#define GPS_RX     25   // GPS TX  -> D25
#define GPS_TX     26   // GPS RX  -> D26
#define I2C_SDA    21   // BMP180, MPU6050, INA219
#define I2C_SCL    22
#define SD_SCK     18
#define SD_MISO    19
#define SD_MOSI    23
#define SD_CS       5
#define MQ_PIN     34   // VN/ D34, ADC1 input-only (via voltage divider!)
#define DHT_PIN    4   // D14
#define RELAY_PIN  13   // D13 -> 1k -> BC547 base
#define SERVO_PIN  27   // D27
#define BUZZER_PIN 33   // D33 -> active buzzer (+), buzzer (-) -> GND

#define SEND_MS      2000

// SD card log (no card reader needed: it is cleared from the dashboard with the {"sdc":1} command)
#define SD_LOG    "/flight.csv"
#define SD_OLDLOG "/cansat.csv"     // log file of older versions, removed together with the current one
#define SD_HEADER "seq,ms,bmpT,press,alt,dhtT,dhtH,mq,ax,ay,az,lat,lon,gpsAlt,sats,busV,mA,relay,servo,state,autoDeploy,releaseAlt,sdClears"

// ---------------- Flight control: drone drop ----------------
// Mission: a drone carries the CanSat up (about 1 km) and releases it. While the CanSat falls, the servo opens the
// parachute at the "release altitude" entered on the dashboard (metres above the launch pad).
//   Pre-launch -> Carried (lifted by the drone) -> Falling (released) -> Parachute (servo at 90 deg) -> Landed
#define SERVO_LOCK_ANGLE     0      // servo position while the parachute is held
#define SERVO_DEPLOY_ANGLE   90     // servo position that frees the parachute
#define LAUNCH_ALT_M         15.0f  // above this height the CanSat counts as "carried by the drone"
#define DEPLOY_MIN_LOSS_M    10.0f  // the parachute only opens after the CanSat has really lost this much altitude since its highest point (1.5 m minimum on tiny bench drops)
#define CARRY_HOLD_MS        3000   // the altitude must stay above the carry altitude this long (a barometer spike is not a lift)
#define CARRY_MIN_ALT_M      5.0f   // lowest "carried" altitude, even for a small release altitude (barometer wander on a desk reaches 3 m)
#define FW_NAME              "drone-drop v3"
#define MIN_RELEASE_ALT_M    4.0f   // smallest release altitude accepted (the barometer wanders about +-1.5 m on its own)
#define FREEFALL_G           0.45f  // released from the drone = total acceleration below this ...
#define FREEFALL_MS          250    // ... for this long (free fall reads about 0 g; hanging on the drone it is always about 1 g)
#define FALL_SPEED_MPS       8.0f   // backup detector: going down faster than this ...
#define FALL_SPEED_HOLD      10     // ... for this many altitude samples in a row (1 s). A drone never descends this fast.
#define FALL_MIN_DROP_M      20.0f  // ... and the CanSat is at least this far below the highest altitude reached (rotor wash / hover wobble can not do that)
#define IMPACT_G             3.0f   // ground impact = total acceleration above this while falling (sensor range is +-8 g)
#define LAND_STEADY_MS       2500   // or: altitude not changing (less than 1 m per 2 s) for this long while falling
#define LAND_MIN_DESCENT_M   20.0f  // landing only counts after falling this far below the drop altitude (60% of it on low drops)

// ---------------- Sensor calibration constants ----------------
// Altitude and the accelerometer are calibrated automatically (see calibrateAll()).
// The rest are fixed corrections: measure against a trusted reference, then enter  (reference - reading)  here.
#define CAL_BMP_TEMP_OFFSET_C    0.0f   // BMP180 temperature offset  (C)
#define CAL_DHT_TEMP_OFFSET_C    0.0f   // DHT11 temperature offset   (C)
#define CAL_DHT_HUM_OFFSET       0.0f   // DHT11 humidity offset      (% RH)
#define CAL_PRESS_OFFSET_PA      0.0f   // BMP180 pressure offset     (Pa), affects reported pressure only
#define CAL_VOLT_SCALE           1.0f   // INA219 bus voltage = reading * scale + offset
#define CAL_VOLT_OFFSET          0.0f
#define CAL_CURRENT_OFFSET_MA    0.0f   // INA219 current zero offset (mA)

DHT dht(DHT_PIN, DHT11);
Adafruit_BMP085 bmp;
MPU6050 *mpu = nullptr;   // created once we know the I2C address (0x68 or 0x69)
uint8_t mpuAddr = 0;
Adafruit_INA219 ina;
TinyGPSPlus gps;
Servo servo;
Preferences prefs;

bool okBmp = false, okMpu = false, okIna = false, okSd = false;
int relayState = 0;
int servoAngle = SERVO_LOCK_ANGLE;
unsigned long seq = 0, lastSend = 0;
String cmdBuf;
int sdClears = 0;                  // how many times the SD log was cleared since boot (reported to the dashboard as confirmation)

// ---------------- Flight state ----------------
// ST_SERVO_OPEN = the board started with the servo still open (saved in flash) while it is on the ground: nothing is
// flying, the servo just needs to be locked again with "Calibrate & re-arm". It is not a landing.
enum FlightState { ST_PAD = 0, ST_CARRIED = 1, ST_FALLING = 2, ST_PARACHUTE = 3, ST_LANDED = 4, ST_SERVO_OPEN = 5 };
int flightState = ST_PAD;
bool autoDeploy = true;            // servo opens the parachute by itself
float releaseAlt = 0;              // parachute release altitude, metres above the pad, set from the dashboard; 0 = open right after the drop
bool deployed = false;
float maxAlt = 0;
unsigned long carrySince = 0;       // when the altitude first went above the carry altitude (0 = not above)
bool bootDeployed = false;         // the servo was already open when the board started (saved in flash)
bool resetInAir = false;           // set at boot when the saved pad pressure was kept (the board was reset away from the ground)
unsigned long freeFallSince = 0;   // when the free-fall condition started (0 = not in free fall)
int fastCount = 0;                 // consecutive altitude samples going down faster than FALL_SPEED_MPS
float altHist[10];                 // last second of altitude samples
int histIdx = 0, histN = 0;
unsigned long stillSince = 0, landRefMs = 0;
float landRef = 0;
bool manualBeacon = false, beaconMuted = false;

// ---------------- Barometric altitude (calibrated, relative to the launch pad) ----------------
// Altitude = height above the pressure measured at the pad (basePa), NOT above sea level, so weather and site
// altitude do not matter. basePa is averaged at boot, re-zeroed by {"cal":1} (dashboard "Zero altitude"), and saved
// to flash so a reset in flight does not lose the pad reference.
#define BARO_SAMPLE_MS   100     // sample rate for the filter
#define BARO_MEDIAN_N    5       // median of the last N samples rejects spikes
#define RESET_KEEP_PA    300.0f  // boot pressure differs from saved by >3 hPa (~25 m) -> assume reset in flight

float basePa = 101325.0f;
float pBuf[BARO_MEDIAN_N];
int pIdx = 0, pCount = 0;
float pFilt = 0;
unsigned long lastBaroMs = 0;

float medianOf(const float *a, int n)
{
  float t[BARO_MEDIAN_N];
  memcpy(t, a, n * sizeof(float));
  for (int i = 1; i < n; i++)                       // insertion sort
  {
    float v = t[i]; int j = i - 1;
    while (j >= 0 && t[j] > v) { t[j + 1] = t[j]; j--; }
    t[j + 1] = v;
  }
  return t[n / 2];
}

float baroAltitude()                                // metres above the pad
{
  if (pCount == 0) return 0;
  return 44330.0f * (1.0f - powf(pFilt / basePa, 0.190295f));
}

// ---------------- Buzzer (active buzzer on D33) ----------------
// Boot self-test: 1 long beep = BMP180, MPU6050 and INA219 all found; 3 short beeps = at least one missing.
// Landing beacon: "beep beep" (two short beeps, then a pause) starts the moment the CanSat hits the ground,
// or on command {"bz":1}.
void beep(int times, int ms)
{
  for (int i = 0; i < times; i++)
  {
    digitalWrite(BUZZER_PIN, HIGH); delay(ms);
    digitalWrite(BUZZER_PIN, LOW);  delay(ms);
  }
}

void updateBuzzer()                                  // non-blocking
{
  bool beacon = manualBeacon || (flightState == ST_LANDED && !beaconMuted);
  unsigned long t = millis() % 1500;                 // 0-150 beep, 300-450 beep, then silence
  digitalWrite(BUZZER_PIN, beacon && (t < 150 || (t >= 300 && t < 450)) ? HIGH : LOW);
}

// ---------------- Servo / deployment ----------------
void moveServo(int a)
{
  servoAngle = constrain(a, 0, 180);
  servo.write(servoAngle);
}

void deployServo(const char *why)
{
  moveServo(SERVO_DEPLOY_ANGLE);
  deployed = true;
  prefs.putBool("dep", true);                       // remembered in flash: a reset in flight must not re-lock the servo
  Serial.printf("SERVO DEPLOY -> %d deg (%s), drop altitude %.1f m\n", SERVO_DEPLOY_ANGLE, why, maxAlt);
}

// how far below the drop altitude the CanSat must be before a landing can be declared
float landGuard()
{
  if (bootDeployed) return 0;                       // restarted after the parachute opened: the drop altitude is unknown, a steady altitude is enough
  return fminf(LAND_MIN_DESCENT_M, maxAlt * 0.6f);
}

// Altitude that counts as "carried by the drone". With a small release altitude set (bench test) it scales down to
// half of it, never below CARRY_MIN_ALT_M (well above the barometer's own wander) and never above LAUNCH_ALT_M.
float carryAlt()
{
  if (releaseAlt > 0) return constrain(releaseAlt * 0.5f, CARRY_MIN_ALT_M, LAUNCH_ALT_M);
  return LAUNCH_ALT_M;
}

// Altitude the CanSat must have really lost since its highest point before the parachute may open. Stops a false free-fall
// reading (air pocket, bump) while it is still hanging on the drone from opening the parachute.
float deployLoss()
{
  return constrain(maxAlt * 0.1f, 1.5f, DEPLOY_MIN_LOSS_M);
}

// Free-fall detector, fed with the total acceleration every 20 ms while the CanSat is carried
void checkFreeFall(float mag)
{
  if (mag < FREEFALL_G * 9.80665f) { if (!freeFallSince) freeFallSince = millis(); }
  else freeFallSince = 0;
}

void startFalling(const char *how, float alt)
{
  flightState = ST_FALLING;
  Serial.printf("RELEASED from the drone at %.1f m (%s)\n", alt, how);
}

// Runs on every new filtered altitude sample (10 per second)
void updateFlight(float alt)
{
  if (alt > maxAlt) maxAlt = alt;

  // speed going down over the last second, from the altitude history
  altHist[histIdx] = alt;
  histIdx = (histIdx + 1) % 10;
  if (histN < 10) histN++;
  float downSpeed = (histN >= 10) ? (altHist[histIdx] - alt) / 0.9f : 0;   // histIdx now points at the oldest sample
  if (downSpeed > FALL_SPEED_MPS) fastCount++; else fastCount = 0;

  switch (flightState)
  {
    case ST_PAD:
      if (alt > carryAlt())
      {
        if (!carrySince) carrySince = millis();
        if (millis() - carrySince >= CARRY_HOLD_MS)       // sustained, not a single spike
        {
          flightState = ST_CARRIED; maxAlt = alt; freeFallSince = 0; fastCount = 0;
          Serial.printf("CARRIED: %.1f m above the pad, waiting for the release\n", alt);
        }
      }
      else carrySince = 0;
      break;

    case ST_CARRIED:
      // released = free fall (accelerometer) or, as a backup, a fast sustained descent (barometer)
      if (freeFallSince && millis() - freeFallSince >= FREEFALL_MS) startFalling("free fall", alt);
      else if (fastCount >= FALL_SPEED_HOLD && (maxAlt - alt) > FALL_MIN_DROP_M) startFalling("fast descent", alt);
      if (flightState != ST_FALLING) break;
      // fall through: open at once if the release already happened at or below the release altitude

    case ST_FALLING:
      if (autoDeploy && (maxAlt - alt) > deployLoss() && (releaseAlt <= 0 || alt <= releaseAlt))
      {
        Serial.printf("PARACHUTE: %.1f m (release altitude %.0f m)\n", alt, releaseAlt);
        deployServo(releaseAlt > 0 ? "release altitude" : "released from the drone");
        flightState = ST_PARACHUTE;
      }
      break;

    default: break;
  }

  // landed: altitude steady while falling / under the parachute (the impact check in loop() is faster)
  if (flightState == ST_FALLING || flightState == ST_PARACHUTE)
  {
    if (millis() - landRefMs >= 2000)
    {
      landRefMs = millis();
      if (fabsf(alt - landRef) < 1.0f && (maxAlt - alt) > landGuard()) { if (!stillSince) stillSince = millis(); }
      else stillSince = 0;
      landRef = alt;
    }
    if (stillSince && millis() - stillSince > LAND_STEADY_MS)
    {
      flightState = ST_LANDED;
      Serial.println("LANDED (altitude steady): buzzer beacon on");
    }
  }
}

void sampleBaro()
{
  if (!okBmp || millis() - lastBaroMs < BARO_SAMPLE_MS) return;
  lastBaroMs = millis();
  float p = bmp.readPressure();
  if (p < 30000 || p > 110000) return;              // reject garbage reads
  pBuf[pIdx] = p; pIdx = (pIdx + 1) % BARO_MEDIAN_N;
  if (pCount < BARO_MEDIAN_N) pCount++;
  pFilt = medianOf(pBuf, pCount);
  if (pCount >= BARO_MEDIAN_N) updateFlight(baroAltitude());
}

// average of n readings with the highest and lowest quarter discarded
float averagePressure(int n)
{
  float v[60];
  if (n > 60) n = 60;
  int c = 0;
  for (int i = 0; i < n; i++)
  {
    float p = bmp.readPressure();
    if (p > 30000 && p < 110000) v[c++] = p;
    delay(20);
  }
  if (c < 5) return 0;
  for (int i = 1; i < c; i++)
  {
    float x = v[i]; int j = i - 1;
    while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; }
    v[j + 1] = x;
  }
  int lo = c / 4, hi = c - c / 4;
  float sum = 0;
  for (int i = lo; i < hi; i++) sum += v[i];
  return sum / (hi - lo);
}

bool calibrateBaro()                                // zero altitude at the current pressure
{
  if (!okBmp) return false;
  float p = averagePressure(40);
  if (p <= 0) return false;
  basePa = p;
  prefs.putFloat("p0", basePa);
  pCount = 0;                                       // restart the filter
  Serial.printf("Altitude zeroed: pad pressure %.2f hPa\n", basePa / 100.0f);
  return true;
}

void initBaro()
{
  float saved = prefs.getFloat("p0", 0);
  float fresh = averagePressure(40);
  if (fresh <= 0) return;
  if (saved > 30000 && fabsf(fresh - saved) > RESET_KEEP_PA)
  {
    basePa = saved;                                 // looks like a reset in flight: keep the old pad reference
    resetInAir = true;
    Serial.printf("Big pressure change since last zero (%.1f hPa): keeping saved pad reference %.2f hPa\n",
                  (fresh - saved) / 100.0f, saved / 100.0f);
  }
  else
  {
    basePa = fresh;
    prefs.putFloat("p0", basePa);
    Serial.printf("Altitude zeroed at boot: pad pressure %.2f hPa\n", basePa / 100.0f);
  }
}

// ---------------- Accelerometer calibration ----------------
// Done with the CanSat standing still on the pad with the MPU6050 Z axis vertical: X and Y must read 0 and
// Z must read exactly 1 g. The measured offsets are stored in flash and subtracted from every reading.
float axo = 0, ayo = 0, azo = 0;

bool readAccelRaw(float &x, float &y, float &z)
{
  if (!okMpu) return false;
  int16_t rx, ry, rz;
  mpu->getAcceleration(&rx, &ry, &rz);
  x = rx * 9.80665f / 4096.0f; y = ry * 9.80665f / 4096.0f; z = rz * 9.80665f / 4096.0f;   // +-8 g range: 4096 LSB per g
  return true;
}

void loadAccelCal()
{
  axo = prefs.getFloat("axo", 0); ayo = prefs.getFloat("ayo", 0); azo = prefs.getFloat("azo", 0);
}

bool calibrateAccel()
{
  if (!okMpu) return false;
  const int N = 100;
  double sx = 0, sy = 0, sz = 0, sxx = 0, syy = 0, szz = 0;
  for (int i = 0; i < N; i++)
  {
    float x, y, z; readAccelRaw(x, y, z);
    sx += x; sy += y; sz += z; sxx += x * x; syy += y * y; szz += z * z;
    delay(10);
  }
  float mx = sx / N, my = sy / N, mz = sz / N;
  float sd = sqrtf(fmaxf(0, (float)(sxx / N - mx * mx)) + fmaxf(0, (float)(syy / N - my * my)) + fmaxf(0, (float)(szz / N - mz * mz)));
  if (sd > 0.35f)       { Serial.printf("Accel calibration skipped: CanSat is moving (noise %.2f m/s2)\n", sd); return false; }
  if (fabsf(mz) < 8.0f) { Serial.printf("Accel calibration skipped: MPU6050 Z axis is not vertical (az %.2f m/s2)\n", mz); return false; }
  axo = mx; ayo = my; azo = mz - copysignf(9.80665f, mz);
  prefs.putFloat("axo", axo); prefs.putFloat("ayo", ayo); prefs.putFloat("azo", azo);
  Serial.printf("Accel calibrated: offsets x %.3f  y %.3f  z %.3f m/s2\n", axo, ayo, azo);
  return true;
}

// ---------------- Calibrate everything + re-arm for a new flight ----------------
bool calibrateAll()
{
  if (flightState == ST_CARRIED || flightState == ST_FALLING || flightState == ST_PARACHUTE)
  {
    Serial.println("Calibration refused: CanSat is in flight");
    return false;
  }
  bool ok = calibrateBaro();
  calibrateAccel();
  flightState = ST_PAD; maxAlt = 0; stillSince = 0; landRefMs = 0; freeFallSince = 0; fastCount = 0; histN = 0; carrySince = 0;
  deployed = false; bootDeployed = false; prefs.putBool("dep", false);
  beaconMuted = false;
  moveServo(SERVO_LOCK_ANGLE);                      // servo back to the locked position, ready for the next flight
  Serial.println("Re-armed: servo locked, waiting for launch");
  return ok;
}

// Delete the SD log and start a new one with a fresh header (refused while the CanSat is in flight)
bool clearSdLog()
{
  if (flightState == ST_CARRIED || flightState == ST_FALLING || flightState == ST_PARACHUTE)
  {
    Serial.println("SD clear refused: CanSat is in flight");
    return false;
  }
  if (!okSd) { Serial.println("SD clear: no SD card detected"); return false; }
  SD.remove(SD_LOG);
  SD.remove(SD_OLDLOG);                             // returns false if the old file does not exist: harmless
  File f = SD.open(SD_LOG, FILE_WRITE);
  if (!f) { Serial.println("SD clear: could not create a new log file"); return false; }
  f.println(SD_HEADER);
  f.close();
  sdClears++;
  Serial.printf("SD log deleted and recreated (%d time%s since boot)\n", sdClears, sdClears == 1 ? "" : "s");
  return true;
}

// Uplink commands are JSON lines:
//   {"r":1} relay | {"sv":90} servo angle | {"cal":1} calibrate + re-arm | {"bz":1} buzzer beacon
//   {"sdc":1} delete the SD log | {"dep":1} deploy servo now | {"ad":0} auto deploy off, {"ad":1} on | {"tg":500} parachute release altitude in metres (0 = open right after the drop)
void handleCommand(const String &c)
{
  JsonDocument d;
  if (deserializeJson(d, c)) return;

  if (!d["r"].isNull())
  {
    relayState = d["r"].as<int>() ? 1 : 0;
    digitalWrite(RELAY_PIN, relayState ? HIGH : LOW);
  }
  if (!d["sv"].isNull())  moveServo(d["sv"].as<int>());
  if (!d["dep"].isNull()) deployServo("command");
  if (!d["ad"].isNull())  autoDeploy = d["ad"].as<int>() != 0;
  if (!d["cal"].isNull()) calibrateAll();
  if (!d["tg"].isNull())
  {
    // can be changed on the pad, while the drone is carrying the CanSat up, and after landing; not while falling
    if (flightState == ST_PAD || flightState == ST_CARRIED || flightState == ST_LANDED || flightState == ST_SERVO_OPEN)
    {
      float t = d["tg"].as<float>();
      if (t > 0 && t < MIN_RELEASE_ALT_M) { t = MIN_RELEASE_ALT_M; Serial.println("Release altitude raised to the 4 m minimum (barometer noise)"); }
      releaseAlt = constrain(t, 0.0f, 10000.0f);
      prefs.putFloat("tgt", releaseAlt);
      Serial.printf("Parachute release altitude set to %.0f m%s\n", releaseAlt, releaseAlt > 0 ? "" : " (off: opens right after the drop)");
    }
    else Serial.println("Release altitude change refused: the CanSat is already falling");
  }
  if (!d["sdc"].isNull()) clearSdLog();
  if (!d["bz"].isNull())
  {
    manualBeacon = d["bz"].as<int>() != 0;
    beaconMuted = !manualBeacon;                    // "off" also silences the automatic landing beacon
  }
}

bool i2cPresent(uint8_t a)
{
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

uint8_t i2cRead(uint8_t addr, uint8_t reg)
{
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0xFF;
}

void i2cScan()
{
  Serial.print("I2C scan:");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++)
    if (i2cPresent(a)) { Serial.printf(" 0x%02X", a); n++; }
  Serial.println(n ? "" : " nothing found - check SDA/SCL wiring and 3V3/GND");
}

void initMpu()
{
  for (uint8_t a : {0x68, 0x69})
    if (i2cPresent(a)) { mpuAddr = a; break; }
  if (!mpuAddr)
  {
    Serial.println("MPU6050: no response at 0x68/0x69 (check VCC=3V3, GND, SDA=D21, SCL=D22)");
    return;
  }
  mpu = new MPU6050(mpuAddr);
  mpu->initialize();
  mpu->setFullScaleAccelRange(MPU6050_ACCEL_FS_8);   // +-8 g (default +-2 g would clip at a hard landing)
  uint8_t who = i2cRead(mpuAddr, 0x75);   // WHO_AM_I: 0x68 MPU6050, 0x70/0x71/0x72 clones/MPU6500
  Serial.printf("MPU6050 found at 0x%02X, WHO_AM_I=0x%02X\n", mpuAddr, who);
  okMpu = true;
}

void setup()
{
  Serial.begin(115200);                                   // USB serial
  Serial2.begin(9600, SERIAL_8N1, LORA_RX, LORA_TX);      // E220
  Serial1.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);        // NEO-6M

  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, LOW);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  prefs.begin("cansat", false);
  releaseAlt = prefs.getFloat("tgt", 0);

  // If the board reset after the servo had already deployed, keep it deployed (never re-lock in flight).
  if (prefs.getBool("dep", false))
  {
    deployed = true; bootDeployed = true; flightState = ST_PARACHUTE; servoAngle = SERVO_DEPLOY_ANGLE;
    Serial.println("Saved state: servo already DEPLOYED.");
  }
  servo.attach(SERVO_PIN);
  servo.write(servoAngle);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);   // 100 kHz: more reliable with jumper wires
  i2cScan();
  dht.begin();
  okBmp = bmp.begin(BMP085_ULTRAHIGHRES);
  if (okBmp) initBaro();
  // If the parachute servo had already opened (saved in flash): near the pad pressure = it is on the ground (SERVO OPEN:
  // "Calibrate & re-arm" locks it again); far from the pad pressure = it was reset while descending (PARACHUTE).
  if (deployed)
  {
    flightState = resetInAir ? ST_PARACHUTE : ST_SERVO_OPEN;
    Serial.println(resetInAir ? "Reset in the air with the parachute open: tracking the descent"
                              : "Parachute servo is still open from the last flight. Press 'Calibrate & re-arm' on the dashboard to lock it again.");
  }
  initMpu();
  if (okMpu)
  {
    loadAccelCal();                                       // saved offsets, used if the CanSat is not standing still now
    if (!calibrateAccel()) Serial.printf("Using saved accel offsets x %.3f y %.3f z %.3f\n", axo, ayo, azo);
  }
  okIna = ina.begin();

  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  okSd = SD.begin(SD_CS);
  if (okSd)
  {
    File f = SD.open(SD_LOG, FILE_APPEND);
    if (f)
    {
      if (f.size() == 0)
        f.println(SD_HEADER);
      f.close();
    }
  }

  delay(500);
  Serial.println();
  Serial.println("==============================");
  Serial.println("  E220 TRANSMITTER (ESP32)");
  Serial.println("  firmware: " FW_NAME);
  Serial.println("==============================");
  Serial.printf("BMP180:%d MPU6050:%d INA219:%d SD:%d\n", okBmp, okMpu, okIna, okSd);
  Serial.printf("Servo %d deg (locked=%d, deploy=%d), auto deploy %s, release altitude %.0f m\n", servoAngle, SERVO_LOCK_ANGLE, SERVO_DEPLOY_ANGLE, autoDeploy ? "ON" : "OFF", releaseAlt);
  if (okBmp && okMpu && okIna) beep(1, 400); else beep(3, 120);   // boot self-test
}

void loop()
{
  // feed GPS
  while (Serial1.available()) gps.encode(Serial1.read());
  sampleBaro();
  updateBuzzer();

  // fast accelerometer checks every 20 ms (the 2 s telemetry period would miss both events):
  //   carried -> free fall = released from the drone;  falling / parachute -> impact = landed
  static unsigned long lastFastCheck = 0;
  if (okMpu && flightState >= ST_CARRIED && flightState <= ST_PARACHUTE && millis() - lastFastCheck >= 20)
  {
    lastFastCheck = millis();
    float ix, iy, iz;
    readAccelRaw(ix, iy, iz);
    float mag = sqrtf(ix * ix + iy * iy + iz * iz);
    if (flightState == ST_CARRIED) checkFreeFall(mag);
    else if (mag > IMPACT_G * 9.80665f && (maxAlt - baroAltitude()) > landGuard())
    {
      flightState = ST_LANDED;
      Serial.printf("IMPACT %.1f g: LANDED, buzzer beacon on\n", mag / 9.80665f);
    }
  }

  // commands from ground (JSON lines)
  while (Serial2.available())
  {
    char ch = Serial2.read();
    if (ch == '\n') { handleCommand(cmdBuf); cmdBuf = ""; }
    else if (cmdBuf.length() < 64) cmdBuf += ch;
  }

  if (millis() - lastSend < SEND_MS) return;
  lastSend = millis();

  // ---- read sensors (with calibration); anything not available is left out of the packet ----
  bool bmpOk = okBmp && pCount > 0;
  float bmpT = 0, press = 0, alt = 0;
  if (bmpOk)
  {
    bmpT = bmp.readTemperature() + CAL_BMP_TEMP_OFFSET_C;
    press = pFilt + CAL_PRESS_OFFSET_PA;   // filtered absolute pressure (Pa)
    alt = baroAltitude();                  // metres above the pad (calibrated)
  }

  float dhtT = dht.readTemperature();
  float dhtH = dht.readHumidity();
  bool dhtOk = !isnan(dhtT) && !isnan(dhtH);
  if (dhtOk) { dhtT += CAL_DHT_TEMP_OFFSET_C; dhtH = constrain(dhtH + CAL_DHT_HUM_OFFSET, 0.0f, 100.0f); }

  int mq = analogRead(MQ_PIN);

  float ax = 0, ay = 0, az = 0;
  if (okMpu)
  {
    readAccelRaw(ax, ay, az);
    ax -= axo; ay -= ayo; az -= azo;       // calibrated: ~0, ~0, ~9.81 at rest
  }

  float busV = 0, mA = 0;
  if (okIna)
  {
    busV = ina.getBusVoltage_V() * CAL_VOLT_SCALE + CAL_VOLT_OFFSET;
    mA = ina.getCurrent_mA() + CAL_CURRENT_OFFSET_MA;
  }

  bool fixOk = gps.location.isValid() && gps.location.age() < 5000;
  bool altOk = gps.altitude.isValid() && gps.altitude.age() < 5000;
  bool satOk = gps.satellites.isValid();

  // ---- compact JSON (short keys) for LoRa + the same fields as CSV for the SD card ----
  char json[260], csv[220];
  size_t jn = 0, cn = 0;
  jn += snprintf(json, sizeof(json), "{\"n\":%lu", seq);
  cn += snprintf(csv, sizeof(csv), "%lu,%lu", seq, millis());
  auto add = [&](const char *key, bool valid, double v, int dec)
  {
    if (jn > sizeof(json) - 24 || cn > sizeof(csv) - 20) return;
    if (valid)
    {
      jn += snprintf(json + jn, sizeof(json) - jn, ",\"%s\":%.*f", key, dec, v);
      cn += snprintf(csv + cn, sizeof(csv) - cn, ",%.*f", dec, v);
    }
    else
      cn += snprintf(csv + cn, sizeof(csv) - cn, ",");     // empty CSV cell, key omitted from JSON
  };
  add("bt", bmpOk,  bmpT,   1);
  add("p",  bmpOk,  press,  0);
  add("a",  bmpOk,  alt,    1);
  add("dt", dhtOk,  dhtT,   0);
  add("h",  dhtOk,  dhtH,   0);
  add("mq", true,   mq,     0);
  add("ax", okMpu,  ax,     2);
  add("ay", okMpu,  ay,     2);
  add("az", okMpu,  az,     2);
  add("la", fixOk,  fixOk ? gps.location.lat() : 0, 6);
  add("lo", fixOk,  fixOk ? gps.location.lng() : 0, 6);
  add("ga", altOk,  altOk ? gps.altitude.meters() : 0, 0);
  add("s",  satOk,  satOk ? gps.satellites.value() : 0, 0);
  add("v",  okIna,  busV,   2);
  add("i",  okIna,  mA,     0);
  add("r",  true,   relayState, 0);
  add("sv", true,   servoAngle, 0);
  add("st", true,   flightState, 0);
  add("ad", true,   autoDeploy ? 1 : 0, 0);
  add("tg", true,   releaseAlt, 0);
  add("sc", true,   okSd ? sdClears : -1, 0);      // SD log clears since boot, -1 = no SD card
  snprintf(json + jn, sizeof(json) - jn, "}");

  Serial2.println(json);   // LoRa
  Serial.print("Sent (");
  Serial.print(strlen(json));
  Serial.print(" B): ");
  Serial.println(json);

  if (okSd)
  {
    File f = SD.open(SD_LOG, FILE_APPEND);
    if (f) { f.println(csv); f.close(); }
  }
  seq++;
}
