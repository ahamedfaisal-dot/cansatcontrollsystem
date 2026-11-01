// =====================================================================================================
//  CanSat flight computer (ESP32 DevKit) - Team Vikram
//
//  MISSION: a drone carries the CanSat (primary parachute packed on it) up to about 1000 m and drops it.
//  After falling 200 m, at 800 m above the ground, the servo turns from 0 deg to 90 deg and the parachute is
//  ejected. All sensor data is sent to the ground receiver over LoRa every 2 s and logged to the SD card.
//
//  Servo: 0 deg = locked (start), 90 deg = parachute released.
//  The parachute can NOT be ejected on the way up: automatic release needs a real free fall and a real fall
//  in altitude; manual release is refused while the CanSat is still climbing (see manualMoveAllowed()).
// =====================================================================================================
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

#define FW_NAME "drone-drop v4"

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
#define MQ_PIN     34   // D34, ADC1 input-only (via voltage divider!)
#define DHT_PIN     4   // D4
#define SERVO_PIN  27   // D27
#define BUZZER_PIN 33   // D33 -> active buzzer (+), buzzer (-) -> GND

#define SEND_MS      2000

// ---------------- Competition telemetry file (IN-SPACe CanSat India 2026) ----------------
// The CSV on the SD card follows the competition table and is named  Flight_<TEAM_ID>.csv
#define TEAM_ID   "CAN7USAT_048"     // our team ID (the dashboard has the same setting): it names the file and fills the TEAM ID column
#define SD_LOG    "/Flight_" TEAM_ID ".csv"
#define SD_SHORT  "/flight.csv"                     // used instead if the card refuses the long file name
#define SD_OLDLOG "/cansat.csv"                     // file of very old versions, removed together with the current one
// Required parameters 1-16 first (ACCELEROMETER DATA = ACCEL X, Y, Z m/s2 + ROLL, PITCH deg), then our additional fields.
#define SD_HEADER "TEAM ID,TIME STAMPING,PACKET COUNT,ALTITUDE,PRESSURE,TEMP,VOLTAGE,GNSS TIME,GNSS LATITUDE,GNSS LONGITUDE,GNSS ALTITUDE,GNSS SATS,ACCEL X,ACCEL Y,ACCEL Z,ROLL,PITCH,GYRO SPIN RATE,FLIGHT SOFTWARE STATE,OPTIONAL DATA,TEMP DHT11,CURRENT MA,VERTICAL SPEED,MAX ALTITUDE,SERVO ANGLE,AUTO RELEASE,RELEASE ALTITUDE"

// ---------------- Mission / flight control ----------------
//   Pre-launch -> Carried (lifted by the drone) -> Falling (released) -> Parachute (servo 90 deg) -> Landed
#define DEFAULT_RELEASE_ALT_M 800.0f // parachute release altitude, metres above the pad (drop at 1000 m - 200 m). Changeable from the dashboard.
#define SERVO_LOCK_ANGLE     0       // servo position while the parachute is held
#define SERVO_DEPLOY_ANGLE   90      // servo position that ejects the parachute
#define LAUNCH_ALT_M         15.0f   // above this height the CanSat counts as "carried by the drone"
#define GROUND_DEADBAND_M    1.5f    // on the ground (Pre-launch) altitude within +-this is reported as exactly 0 (the barometer wanders about +-1 m)
#define GROUND_VS_DEADBAND   1.5f    // ... and vertical speed within +-this is reported as 0
#define GROUND_TRACK_ALPHA   0.002f  // on the ground the pad pressure slowly follows the weather: time constant about 50 s (10 samples/s)
#define GROUND_TRACK_RANGE_M 3.0f    // ... but only while the altitude is within +-3 m of the pad, so it can never "re-zero" in the air
#define CARRY_HOLD_MS        3000    // ... continuously for this long (a barometer spike is not a lift)
#define CARRY_MIN_ALT_M      5.0f    // lowest "carried" altitude, even for a small release altitude (barometer wander on a desk reaches 3 m)
#define MIN_RELEASE_ALT_M    4.0f    // smallest release altitude accepted (the barometer wanders about +-1.5 m on its own)
#define FREEFALL_G           0.45f   // released from the drone = total acceleration below this ...
#define FREEFALL_MS          250     // ... for this long (free fall reads about 0 g; hanging on the drone it is always about 1 g)
#define FALL_SPEED_MPS       8.0f    // backup detector: going down faster than this ...
#define FALL_SPEED_HOLD_MS   1000    // ... for this long ...
#define FALL_MIN_DROP_M      20.0f   // ... and at least this far below the highest altitude (rotor wash / hover wobble can not do that)
#define MIN_DESCENT_MPS      2.0f    // the parachute may only open while the CanSat is really going DOWN faster than this (never while climbing)
#define DEPLOY_LEAD_S        0.4f    // open this many seconds early: barometer filter lag + servo travel (at 40 m/s that is about 16 m)
#define DEPLOY_MIN_LOSS_M    10.0f   // ... and only after really losing this much altitude since the highest point (1.5 m minimum on tiny bench drops)
#define FALSE_RELEASE_UP_MPS 2.0f    // a "release" followed by climbing at this speed ...
#define FALSE_RELEASE_UP_MS  2000    // ... for this long was false: back to Carried
#define IMPACT_G             3.0f    // ground impact = total acceleration above this while falling (sensor range is +-8 g) ...
#define IMPACT_IGNORE_MS     2000    // ... but not within this long after the parachute opened (the opening shock is a big jolt too)
#define IMPACT_SETTLE_MS     1300    // ... and the CanSat must then be standing still (altitude steady) after this long
#define IMPACT_GIVEUP_MS     4000    // a jolt that is not followed by standing still (gust, shock) is forgotten after this long
#define LAND_STEADY_MS       2500    // or: altitude not changing (less than 1 m per 2 s) for this long while falling
#define LAND_MIN_DESCENT_M   20.0f   // landing only counts after falling this far below the drop altitude (60% of it on low drops)
#define MANUAL_OK_DOWN_MPS   3.0f    // manual deploy / servo moves are refused while Carried unless the CanSat is going down this fast

// ---------------- MPU6050 mounting ----------------
// Which sensor axis points UP when the CanSat stands in its flight position. The readings are remapped so that the
// CanSat's own axes are X, Y and Z with Z pointing up (right-handed). Check it with the CanSat standing upright:
// calibrated az must read about +9.8 and ax, ay about 0 (dashboard: roll and pitch near 0, 3D model upright).
//   0 = sensor +Z up (board lying flat)      1 = sensor -Y up (gravity reads -1 g on Y)     2 = sensor +Y up
//   3 = sensor +X up                         4 = sensor -X up                               5 = sensor -Z up (upside down)
#define MPU_MOUNT 1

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
int servoAngle = SERVO_LOCK_ANGLE;
unsigned long seq = 1, lastSend = 0;     // PACKET COUNT: the first packet is number 1
String sdPath = SD_LOG;                // file actually used on the SD card (SD_LOG, or SD_SHORT as a fallback)
String cmdBuf;
int sdClears = 0;                  // how many times the SD log was cleared since boot (reported to the dashboard as confirmation)

// ---------------- Flight state ----------------
// ST_SERVO_OPEN = the board started with the servo still open (saved in flash) while it is on the ground: nothing is
// flying, the servo just needs to be locked again with "Calibrate & re-arm". It is not a landing.
enum FlightState { ST_PAD = 0, ST_CARRIED = 1, ST_FALLING = 2, ST_PARACHUTE = 3, ST_LANDED = 4, ST_SERVO_OPEN = 5 };
int flightState = ST_PAD;
bool autoDeploy = true;            // servo opens the parachute by itself
float releaseAlt = DEFAULT_RELEASE_ALT_M;   // metres above the pad; 0 = open right after the drop
bool deployed = false;
float maxAlt = 0;                  // highest altitude reached = the drop altitude (sent in every packet)
unsigned long carrySince = 0;      // when the altitude first went above the carry altitude (0 = not above)
bool bootDeployed = false;         // the servo was already open when the board started (saved in flash)
bool resetInAir = false;           // set at boot when the saved pad pressure was kept (the board was reset away from the ground)
unsigned long freeFallSince = 0;   // when the free-fall condition started (0 = not in free fall)
unsigned long fastSince = 0;       // when the fast-descent condition started
unsigned long upSince = 0;         // when a (possibly false) "falling" state started climbing
#define HIST_N 10
float altHist[HIST_N];             // last second of altitude samples ...
unsigned long histT[HIST_N];       // ... and when each was taken
int histIdx = 0, histN = 0;
float downSpeed = 0;               // metres per second going DOWN (negative = climbing), from the last second of samples
bool speedOk = false;
unsigned long stillSince = 0, landRefMs = 0, impactAt = 0, deployMs = 0;
float landRef = 0;
bool manualBeacon = false, beaconMuted = false;

// ---------------- Barometric altitude (calibrated, relative to the launch pad) ----------------
// Altitude = height above the pressure measured at the pad (basePa), NOT above sea level, so weather and site
// altitude do not matter. basePa is averaged at boot, re-zeroed by {"cal":1} (dashboard "Calibrate & re-arm"), and
// saved to flash so a reset in flight does not lose the pad reference.
#define BARO_SAMPLE_MS   100     // sample rate for the filter
#define BARO_MEDIAN_N    5       // median of the last N samples rejects spikes
#define RESET_KEEP_PA    300.0f  // boot pressure differs from saved by >3 hPa (~25 m) -> assume reset in flight

float basePa = 101325.0f;
float pBuf[BARO_MEDIAN_N];
int pIdx = 0, pCount = 0, baroFail = 0;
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
  moveServo(SERVO_DEPLOY_ANGLE);                    // first the servo ...
  deployed = true; deployMs = millis();
  prefs.putBool("dep", true);                       // ... then remember it in flash: a reset in flight must not re-lock the servo
  Serial.printf("SERVO DEPLOY -> %d deg (%s), drop altitude %.1f m\n", SERVO_DEPLOY_ANGLE, why, maxAlt);
}

// Manual deploy / servo moves from the dashboard: refused while the CanSat is Carried (on its way up with the drone)
// unless it is really falling, so a wrong click can never eject the parachute during the climb.
bool manualMoveAllowed()
{
  // "lifted" = Carried, or still Pre-launch but already above 5 m (the first seconds of the climb, before Carried is declared)
  bool lifted = (flightState == ST_CARRIED) || (flightState == ST_PAD && pCount > 0 && baroAltitude() > CARRY_MIN_ALT_M);
  if (!lifted) return true;
  if (speedOk && downSpeed > MANUAL_OK_DOWN_MPS) return true;
  Serial.println("Manual servo command refused: the CanSat is being carried (not falling)");
  return false;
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
  flightState = ST_FALLING; upSince = 0;
  Serial.printf("RELEASED from the drone at %.1f m (%s)\n", alt, how);
}

// Runs on every new filtered altitude sample (10 per second)
void updateFlight(float alt)
{
  unsigned long now = millis();
  if (alt > maxAlt) maxAlt = alt;

  // vertical speed over the last second, from the altitude history with the real sample times
  altHist[histIdx] = alt; histT[histIdx] = now;
  histIdx = (histIdx + 1) % HIST_N;
  if (histN < HIST_N) histN++;
  speedOk = false; downSpeed = 0;
  if (histN >= HIST_N)                              // histIdx now points at the oldest sample
  {
    float dt = (now - histT[histIdx]) / 1000.0f;
    if (dt > 0.3f) { downSpeed = (altHist[histIdx] - alt) / dt; speedOk = true; }
  }
  if (speedOk && downSpeed > FALL_SPEED_MPS) { if (!fastSince) fastSince = now; } else fastSince = 0;
  bool fastFall = fastSince && now - fastSince >= FALL_SPEED_HOLD_MS;

  switch (flightState)
  {
    case ST_PAD:
      maxAlt = 0;                                       // nothing has flown yet: noise must not show up as a "maximum altitude"
      if (fabsf(alt) < GROUND_TRACK_RANGE_M)            // standing on the ground: follow the slow weather drift of the pressure
        basePa += (pFilt - basePa) * GROUND_TRACK_ALPHA;
      if (alt > carryAlt())
      {
        if (!carrySince) carrySince = now;
        if (now - carrySince >= CARRY_HOLD_MS)            // sustained, not a single spike
        {
          flightState = ST_CARRIED; maxAlt = alt; freeFallSince = 0; fastSince = 0;
          Serial.printf("CARRIED: %.1f m above the pad, waiting for the release (parachute release at %.0f m)\n", alt, releaseAlt);
        }
      }
      else carrySince = 0;
      break;

    case ST_CARRIED:
      // released = free fall (accelerometer) or, as a backup, a fast sustained descent (barometer)
      if (freeFallSince && now - freeFallSince >= FREEFALL_MS) startFalling("free fall", alt);
      else if (fastFall && (maxAlt - alt) > FALL_MIN_DROP_M)   startFalling("fast descent", alt);
      if (flightState != ST_FALLING) break;
      // fall through: the release altitude may already be reached

    case ST_FALLING:
    {
      bool descending = speedOk && downSpeed > MIN_DESCENT_MPS;                 // never while climbing
      float predicted = alt - fmaxf(0.0f, downSpeed) * DEPLOY_LEAD_S;           // where we will be when the servo has moved
      if (autoDeploy && descending && (maxAlt - alt) > deployLoss() && (releaseAlt <= 0 || predicted <= releaseAlt))
      {
        Serial.printf("PARACHUTE: %.1f m, going down %.1f m/s (release altitude %.0f m)\n", alt, downSpeed, releaseAlt);
        deployServo(releaseAlt > 0 ? "release altitude" : "released from the drone");
        flightState = ST_PARACHUTE;
      }
      else if (speedOk && downSpeed < -FALSE_RELEASE_UP_MPS)                    // "falling" but climbing: it was a false release
      {
        if (!upSince) upSince = now;
        if (now - upSince >= FALSE_RELEASE_UP_MS)
        {
          flightState = ST_CARRIED; freeFallSince = 0; fastSince = 0; upSince = 0;
          Serial.println("False release (the CanSat is climbing): back to CARRIED");
        }
      }
      else upSince = 0;
      break;
    }

    case ST_SERVO_OPEN:
      maxAlt = 0;                                       // on the ground, nothing is flying
      break;

    default: break;
  }

  // landed: altitude steady while falling / under the parachute (the impact check in loop() is faster)
  if (flightState == ST_FALLING || flightState == ST_PARACHUTE)
  {
    if (now - landRefMs >= 2000)
    {
      landRefMs = now;
      if (fabsf(alt - landRef) < 1.0f && (maxAlt - alt) > landGuard()) { if (!stillSince) stillSince = now; }
      else stillSince = 0;
      landRef = alt;
    }
    if (stillSince && now - stillSince > LAND_STEADY_MS)
    {
      flightState = ST_LANDED;
      Serial.println("LANDED (altitude steady): buzzer beacon on");
    }
    if (impactAt && now - impactAt >= IMPACT_SETTLE_MS)           // a jolt was seen: landed only if it has stopped moving
    {
      if (speedOk && fabsf(downSpeed) < 1.5f)
      {
        flightState = ST_LANDED; impactAt = 0;
        Serial.println("LANDED (impact, then standing still): buzzer beacon on");
      }
      else if (now - impactAt > IMPACT_GIVEUP_MS) impactAt = 0;   // still moving: it was a shock, not the ground
    }
  }
}

void sampleBaro()
{
  if (!okBmp || millis() - lastBaroMs < BARO_SAMPLE_MS) return;
  lastBaroMs = millis();
  float p = bmp.readPressure();
  if (p < 30000 || p > 110000)                      // garbage reading
  {
    if (++baroFail >= 15)                           // 1.5 s of garbage: the I2C bus may be stuck, restart it
    {
      baroFail = 0;
      Wire.end(); Wire.begin(I2C_SDA, I2C_SCL); Wire.setClock(100000);
      bmp.begin(BMP085_ULTRAHIGHRES);
      Serial.println("BMP180: I2C restarted after repeated bad readings");
    }
    return;
  }
  baroFail = 0;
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
    feedLoopWDT();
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
// Done with the CanSat standing still in its flight position (up = Z after the MPU_MOUNT remap): X and Y must read 0
// and Z must read exactly 1 g. The measured offsets are stored in flash and subtracted from every reading.
float axo = 0, ayo = 0, azo = 0;

bool readAccelRaw(float &x, float &y, float &z)
{
  if (!okMpu) return false;
  int16_t rx, ry, rz;
  mpu->getAcceleration(&rx, &ry, &rz);
  float fx = rx * 9.80665f / 4096.0f, fy = ry * 9.80665f / 4096.0f, fz = rz * 9.80665f / 4096.0f;   // +-8 g range: 4096 LSB per g
#if   MPU_MOUNT == 0
  x = fx;  y = fy;  z = fz;
#elif MPU_MOUNT == 1
  x = fx;  y = fz;  z = -fy;
#elif MPU_MOUNT == 2
  x = fx;  y = -fz; z = fy;
#elif MPU_MOUNT == 3
  x = fy;  y = fz;  z = fx;
#elif MPU_MOUNT == 4
  x = fy;  y = -fz; z = -fx;
#else
  x = fx;  y = -fy; z = -fz;
#endif
  return true;
}

void loadAccelCal()
{
  axo = prefs.getFloat("aox", 0); ayo = prefs.getFloat("aoy", 0); azo = prefs.getFloat("aoz", 0);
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
    feedLoopWDT();
  }
  float mx = sx / N, my = sy / N, mz = sz / N;
  float sd = sqrtf(fmaxf(0, (float)(sxx / N - mx * mx)) + fmaxf(0, (float)(syy / N - my * my)) + fmaxf(0, (float)(szz / N - mz * mz)));
  if (sd > 0.35f)       { Serial.printf("Accel calibration skipped: CanSat is moving (noise %.2f m/s2)\n", sd); return false; }
  if (fabsf(mz) < 8.0f) { Serial.printf("Accel calibration skipped: the CanSat is not standing upright (up axis reads %.2f m/s2, MPU_MOUNT=%d)\n", mz, MPU_MOUNT); return false; }
  axo = mx; ayo = my; azo = mz - copysignf(9.80665f, mz);
  prefs.putFloat("aox", axo); prefs.putFloat("aoy", ayo); prefs.putFloat("aoz", azo);
  Serial.printf("Accel calibrated: offsets x %.3f  y %.3f  z %.3f m/s2\n", axo, ayo, azo);
  return true;
}

// ---------------- Calibrate everything + re-arm for a new flight ----------------
bool inFlight() { return flightState == ST_CARRIED || flightState == ST_FALLING || flightState == ST_PARACHUTE; }

bool calibrateAll()
{
  if (inFlight())
  {
    Serial.println("Calibration refused: CanSat is in flight");
    return false;
  }
  bool ok = calibrateBaro();
  calibrateAccel();
  flightState = ST_PAD; maxAlt = 0; stillSince = 0; landRefMs = 0; freeFallSince = 0; fastSince = 0; upSince = 0;
  histN = 0; speedOk = false; downSpeed = 0; carrySince = 0; impactAt = 0; deployMs = 0;
  deployed = false; bootDeployed = false; prefs.putBool("dep", false);
  beaconMuted = false;
  moveServo(SERVO_LOCK_ANGLE);                      // servo back to the locked position, ready for the next flight
  Serial.println("Re-armed: servo locked, waiting for launch");
  return ok;
}

// Delete the SD log and start a new one with a fresh header (refused while the CanSat is in flight)
bool clearSdLog()
{
  if (inFlight())
  {
    Serial.println("SD clear refused: CanSat is in flight");
    return false;
  }
  if (!okSd) { Serial.println("SD clear: no SD card detected"); return false; }
  SD.remove(sdPath);
  SD.remove(SD_SHORT);                              // older logs; remove() just returns false if a file does not exist
  SD.remove(SD_OLDLOG);
  File f = SD.open(sdPath, FILE_WRITE);
  if (!f) { Serial.println("SD clear: could not create a new log file"); return false; }
  f.println(SD_HEADER);
  f.close();
  sdClears++;
  Serial.printf("SD log deleted and recreated (%d time%s since boot)\n", sdClears, sdClears == 1 ? "" : "s");
  return true;
}

// Uplink commands are JSON lines:
//   {"cal":1} calibrate + re-arm | {"tg":800} parachute release altitude in metres above the pad (0 = open right after the drop)
//   {"dep":1} deploy servo now | {"sv":90} servo angle | {"ad":0|1} auto release off / on | {"bz":1} buzzer beacon | {"sdc":1} delete SD log
void handleCommand(const String &c)
{
  JsonDocument d;
  if (deserializeJson(d, c)) return;

  if (!d["sv"].isNull() && manualMoveAllowed())  moveServo(d["sv"].as<int>());
  if (!d["dep"].isNull() && manualMoveAllowed()) deployServo("command");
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
      prefs.putFloat("rel", releaseAlt);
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

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  prefs.begin("cansat", false);
  releaseAlt = prefs.getFloat("rel", DEFAULT_RELEASE_ALT_M);   // 800 m unless you changed it on the dashboard

  // If the board reset after the servo had already deployed, keep it deployed (never re-lock in flight).
  if (prefs.getBool("dep", false))
  {
    deployed = true; bootDeployed = true; flightState = ST_PARACHUTE; servoAngle = SERVO_DEPLOY_ANGLE;
    Serial.println("Saved state: servo already DEPLOYED.");
  }
  servo.attach(SERVO_PIN);
  servo.write(servoAngle);                                // 0 deg = locked at power-on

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
    File f = SD.open(sdPath, FILE_APPEND);
    if (!f) { sdPath = SD_SHORT; f = SD.open(sdPath, FILE_APPEND); }     // the card refused the long name
    if (f)
    {
      if (f.size() == 0)
        f.println(SD_HEADER);
      f.close();
      Serial.printf("SD log file: %s\n", sdPath.c_str());
    }
    else { okSd = false; Serial.println("SD card found but the log file can not be opened"); }
  }

  delay(500);
  Serial.println();
  Serial.println("==============================");
  Serial.println("  E220 TRANSMITTER (ESP32)");
  Serial.println("  firmware: " FW_NAME);
  Serial.println("==============================");
  Serial.printf("BMP180:%d MPU6050:%d INA219:%d SD:%d\n", okBmp, okMpu, okIna, okSd);
  Serial.printf("Servo %d deg (locked=%d, deploy=%d), auto release %s, parachute release altitude %.0f m\n",
                servoAngle, SERVO_LOCK_ANGLE, SERVO_DEPLOY_ANGLE, autoDeploy ? "ON" : "OFF", releaseAlt);
  if (okBmp && okMpu && okIna) beep(1, 400); else beep(3, 120);   // boot self-test

  enableLoopWDT();                                        // if loop() ever hangs for 5 s the board restarts itself
}

// Flight software state as text for the CSV (competition examples: boot, idle, launch detect, deploy ...)
const char *stateText()
{
  if (millis() < 6000) return "BOOT";
  switch (flightState)
  {
    case ST_PAD:        return "IDLE";
    case ST_CARRIED:    return "LAUNCH_DETECT";      // lifted by the drone
    case ST_FALLING:    return "RELEASED";           // dropped, falling
    case ST_PARACHUTE:  return "DEPLOY";             // servo at 90 deg
    case ST_LANDED:     return "LANDED";
    default:            return "REARM_NEEDED";       // started with the servo still open
  }
}

// last DHT11 reading: the DHT is not read while Falling (a read can block for a while and the altitude samples matter then)
float lastDhtT = 0, lastDhtH = 0;
unsigned long lastDhtMs = 0;
bool dhtHave = false;

void loop()
{
  feedLoopWDT();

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
    else if (mag > IMPACT_G * 9.80665f && (maxAlt - baroAltitude()) > landGuard()
             && (!deployMs || millis() - deployMs > IMPACT_IGNORE_MS))
    {
      if (!impactAt) Serial.printf("Jolt %.1f g: checking whether the CanSat has stopped\n", mag / 9.80665f);
      impactAt = millis();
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

  if (flightState != ST_FALLING)
  {
    float t = dht.readTemperature(), h = dht.readHumidity();
    if (!isnan(t) && !isnan(h))
    {
      lastDhtT = t + CAL_DHT_TEMP_OFFSET_C; lastDhtH = constrain(h + CAL_DHT_HUM_OFFSET, 0.0f, 100.0f);
      lastDhtMs = millis(); dhtHave = true;
    }
  }
  bool dhtOk = dhtHave && millis() - lastDhtMs < 15000;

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

  // On the ground before the flight the altitude is 0 by definition: hide the barometer noise
  bool onGround = (flightState == ST_PAD || flightState == ST_SERVO_OPEN);
  float altRep = alt, vsRep = -downSpeed;
  if (onGround)
  {
    if (fabsf(altRep) < GROUND_DEADBAND_M) altRep = 0;
    if (fabsf(vsRep)  < GROUND_VS_DEADBAND) vsRep = 0;
  }
  float roll = 0, pitch = 0;
  if (okMpu)
  {
    roll  = atan2f(ay, az) * RAD_TO_DEG;
    pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
  }
  unsigned long tsec = millis() / 1000;                      // TIME STAMPING: seconds since power-on
  bool gtOk = gps.time.isValid() && gps.time.age() < 5000;
  long gtSec = gtOk ? gps.time.hour() * 3600L + gps.time.minute() * 60L + gps.time.second() : 0;   // GNSS TIME: UTC seconds since midnight

  // ---- compact JSON (short keys) for LoRa ----
  char json[300];
  size_t jn = 0;
  jn += snprintf(json, sizeof(json), "{\"n\":%lu,\"t\":%lu", seq, tsec);
  auto add = [&](const char *key, bool valid, double v, int dec)
  {
    if (!valid || jn > sizeof(json) - 24) return;            // not available: the key is simply left out
    jn += snprintf(json + jn, sizeof(json) - jn, ",\"%s\":%.*f", key, dec, v);
  };
  add("bt", bmpOk,  bmpT,   1);
  add("p",  bmpOk,  press,  0);
  add("a",  bmpOk,  altRep, 1);
  add("mx", bmpOk,  maxAlt, 1);                             // highest altitude so far = the drop altitude
  add("vs", bmpOk && speedOk, vsRep, 1);                    // vertical speed, m/s, positive = up
  add("dt", dhtOk,  lastDhtT, 0);
  add("h",  dhtOk,  lastDhtH, 0);
  add("mq", true,   mq,     0);
  add("ax", okMpu,  ax,     2);
  add("ay", okMpu,  ay,     2);
  add("az", okMpu,  az,     2);
  add("gt", gtOk,   gtSec,  0);
  add("la", fixOk,  fixOk ? gps.location.lat() : 0, 6);
  add("lo", fixOk,  fixOk ? gps.location.lng() : 0, 6);
  add("ga", altOk,  altOk ? gps.altitude.meters() : 0, 1);
  add("s",  satOk,  satOk ? gps.satellites.value() : 0, 0);
  add("v",  okIna,  busV,   2);
  add("i",  okIna,  mA,     0);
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

  // ---- the SD card row, in the competition format (resolutions as required: altitude 0.1 m, pressure 1 Pa, temperature 0.1 C,
  //      voltage 0.01 V, GNSS latitude / longitude 0.0001 deg, GNSS altitude 0.1 m); an unavailable value is an empty cell ----
  if (okSd)
  {
    char csv[400];
    size_t cn = 0;
    cn += snprintf(csv, sizeof(csv), "%s,%lu,%lu", TEAM_ID, tsec, seq);          // TEAM ID, TIME STAMPING, PACKET COUNT
    auto col = [&](bool valid, double v, int dec)
    {
      if (cn > sizeof(csv) - 24) return;
      if (valid) cn += snprintf(csv + cn, sizeof(csv) - cn, ",%.*f", dec, v);
      else       cn += snprintf(csv + cn, sizeof(csv) - cn, ",");
    };
    col(bmpOk, altRep, 1);                                                       // ALTITUDE (m, relative to the ground)
    col(bmpOk, press, 0);                                                        // PRESSURE (Pa)
    col(bmpOk, bmpT, 1);                                                         // TEMP (C)
    col(okIna, busV, 2);                                                         // VOLTAGE (V)
    col(gtOk, gtSec, 0);                                                         // GNSS TIME (s)
    col(fixOk, fixOk ? gps.location.lat() : 0, 4);                               // GNSS LATITUDE
    col(fixOk, fixOk ? gps.location.lng() : 0, 4);                               // GNSS LONGITUDE
    col(altOk, altOk ? gps.altitude.meters() : 0, 1);                            // GNSS ALTITUDE (m)
    col(satOk, satOk ? gps.satellites.value() : 0, 0);                           // GNSS SATS
    col(okMpu, ax, 2); col(okMpu, ay, 2); col(okMpu, az, 2);                     // ACCEL X, Y, Z (m/s2)
    col(okMpu, roll, 1); col(okMpu, pitch, 1);                                   // ROLL, PITCH (deg)
    cn += snprintf(csv + cn, sizeof(csv) - cn, ",");                             // GYRO SPIN RATE: no mechanical gyro on this CanSat
    cn += snprintf(csv + cn, sizeof(csv) - cn, ",%s", stateText());              // FLIGHT SOFTWARE STATE
    char opt[48]; size_t on = 0;                                                 // OPTIONAL DATA: humidity and air quality
    if (dhtOk) on += snprintf(opt + on, sizeof(opt) - on, "RH=%.0f;", lastDhtH);
    snprintf(opt + on, sizeof(opt) - on, "AQ=%d", mq);
    cn += snprintf(csv + cn, sizeof(csv) - cn, ",%s", opt);
    col(dhtOk, lastDhtT, 1);                                                     // additional fields (after the required ones)
    col(okIna, mA, 0);
    col(bmpOk && speedOk, vsRep, 1);
    col(bmpOk, maxAlt, 1);
    col(true, servoAngle, 0);
    col(true, autoDeploy ? 1 : 0, 0);
    col(true, releaseAlt, 0);
    File f = SD.open(sdPath, FILE_APPEND);
    if (f) { f.println(csv); f.close(); }
  }
  seq++;
}
