// Telemetry check only (ESP32 DevKit): reads every sensor and prints it to the Serial Monitor.
// No LoRa, no SD card, no relay, no servo. Open Serial Monitor at 115200 baud.
//
// Prints (every 2 s) one readable block and the exact JSON line the real transmitter would send.
// A value that is not available is shown as "--" and left out of the JSON.

#include <Arduino.h>
#include <Wire.h>
#include <DHT.h>
#include <Adafruit_BMP085.h>   // works for BMP180
#include <MPU6050.h>           // "MPU6050" by Electronic Cats
#include <Adafruit_INA219.h>
#include <TinyGPSPlus.h>

// ---------------- Pins (same as tx_esp32) ----------------
#define GPS_RX     25   // GPS TX -> D25
#define GPS_TX     26   // GPS RX -> D26
#define I2C_SDA    21
#define I2C_SCL    22
#define MQ_PIN     34   // MQ135 AO through divider
#define DHT_PIN    14

#define PRINT_MS   2000

DHT dht(DHT_PIN, DHT11);
Adafruit_BMP085 bmp;
MPU6050 *mpu = nullptr;
Adafruit_INA219 ina;
TinyGPSPlus gps;

bool okBmp = false, okMpu = false, okIna = false;
float basePa = 0;
unsigned long seq = 0, lastPrint = 0;

bool i2cPresent(uint8_t a)
{
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

void i2cScan()
{
  Serial.print("I2C scan:");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++)
    if (i2cPresent(a)) { Serial.printf(" 0x%02X", a); n++; }
  Serial.println(n ? "   (expect 0x40 INA219, 0x68 MPU6050, 0x77 BMP180)" : " nothing found - check SDA=D21, SCL=D22, 3V3, GND");
}

float averagePressure(int n)
{
  float sum = 0; int c = 0;
  for (int i = 0; i < n; i++)
  {
    float p = bmp.readPressure();
    if (p > 30000 && p < 110000) { sum += p; c++; }
    delay(20);
  }
  return c ? sum / c : 0;
}

void setup()
{
  Serial.begin(115200);
  Serial1.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);   // NEO-6M
  delay(500);
  Serial.println();
  Serial.println("========== TELEMETRY CHECK ==========");

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  i2cScan();
  dht.begin();

  okBmp = bmp.begin(BMP085_ULTRAHIGHRES);
  if (okBmp) basePa = averagePressure(40);          // altitude zero = pressure now

  for (uint8_t a : {0x68, 0x69})
    if (i2cPresent(a)) { mpu = new MPU6050(a); mpu->initialize(); okMpu = true; break; }

  okIna = ina.begin();

  Serial.printf("BMP180: %s | MPU6050: %s | INA219: %s\n", okBmp ? "OK" : "NOT FOUND", okMpu ? "OK" : "NOT FOUND", okIna ? "OK" : "NOT FOUND");
  if (okBmp) Serial.printf("Altitude zero set at %.2f hPa\n", basePa / 100.0f);
  Serial.println("=====================================");
}

void loop()
{
  while (Serial1.available()) gps.encode(Serial1.read());

  if (millis() - lastPrint < PRINT_MS) return;
  lastPrint = millis();

  // ---- BMP180 ----
  bool bmpOk = okBmp && basePa > 0;
  float bmpT = 0, press = 0, alt = 0;
  if (bmpOk)
  {
    bmpT = bmp.readTemperature();
    press = bmp.readPressure();
    alt = 44330.0f * (1.0f - powf(press / basePa, 0.190295f));
  }

  // ---- DHT11 ----
  float dhtT = dht.readTemperature(), dhtH = dht.readHumidity();
  bool dhtOk = !isnan(dhtT) && !isnan(dhtH);

  // ---- MQ135 ----
  int mq = analogRead(MQ_PIN);

  // ---- MPU6050 ----
  float ax = 0, ay = 0, az = 0;
  if (okMpu)
  {
    int16_t rax, ray, raz;
    mpu->getAcceleration(&rax, &ray, &raz);
    ax = rax * 9.80665f / 16384.0f; ay = ray * 9.80665f / 16384.0f; az = raz * 9.80665f / 16384.0f;
  }

  // ---- INA219 ----
  float busV = 0, mA = 0;
  if (okIna) { busV = ina.getBusVoltage_V(); mA = ina.getCurrent_mA(); }

  // ---- GPS ----
  bool fixOk = gps.location.isValid() && gps.location.age() < 5000;
  bool altOk = gps.altitude.isValid() && gps.altitude.age() < 5000;
  bool satOk = gps.satellites.isValid();

  // ---- readable block ----
  auto val = [](bool ok, double v, int dec, const char *unit)
  {
    char b[32];
    if (ok) snprintf(b, sizeof(b), "%.*f %s", dec, v, unit); else snprintf(b, sizeof(b), "--");
    return String(b);
  };
  Serial.printf("\n#%lu  t=%lus\n", seq, millis() / 1000);
  Serial.printf("  BMP180   temp %-10s pressure %-12s altitude %s\n",
                val(bmpOk, bmpT, 1, "C").c_str(), val(bmpOk, press / 100.0, 2, "hPa").c_str(), val(bmpOk, alt, 1, "m").c_str());
  Serial.printf("  DHT11    temp %-10s humidity %s\n", val(dhtOk, dhtT, 0, "C").c_str(), val(dhtOk, dhtH, 0, "%").c_str());
  Serial.printf("  MQ135    raw %d\n", mq);
  Serial.printf("  MPU6050  acc  %-8s %-8s %-8s m/s2\n", val(okMpu, ax, 2, "").c_str(), val(okMpu, ay, 2, "").c_str(), val(okMpu, az, 2, "").c_str());
  Serial.printf("  INA219   %s  %s\n", val(okIna, busV, 2, "V").c_str(), val(okIna, mA, 0, "mA").c_str());
  Serial.printf("  GPS      chars %lu, sats %s, lat %s, lon %s, alt %s\n", gps.charsProcessed(),
                val(satOk, gps.satellites.value(), 0, "").c_str(),
                val(fixOk, fixOk ? gps.location.lat() : 0, 6, "").c_str(),
                val(fixOk, fixOk ? gps.location.lng() : 0, 6, "").c_str(),
                val(altOk, altOk ? gps.altitude.meters() : 0, 0, "m").c_str());
  if (gps.charsProcessed() < 10) Serial.println("           (no data from GPS: check TX->D25, RX->D26, 3V3, GND)");

  // ---- the exact JSON line the transmitter sends over LoRa ----
  char json[260];
  size_t jn = 0;
  jn += snprintf(json, sizeof(json), "{\"n\":%lu", seq);
  auto add = [&](const char *key, bool valid, double v, int dec)
  {
    if (valid && jn < sizeof(json) - 24) jn += snprintf(json + jn, sizeof(json) - jn, ",\"%s\":%.*f", key, dec, v);
  };
  add("bt", bmpOk, bmpT, 1);  add("p", bmpOk, press, 0);  add("a", bmpOk, alt, 1);
  add("dt", dhtOk, dhtT, 0);  add("h", dhtOk, dhtH, 0);   add("mq", true, mq, 0);
  add("ax", okMpu, ax, 2);    add("ay", okMpu, ay, 2);    add("az", okMpu, az, 2);
  add("la", fixOk, fixOk ? gps.location.lat() : 0, 6);
  add("lo", fixOk, fixOk ? gps.location.lng() : 0, 6);
  add("ga", altOk, altOk ? gps.altitude.meters() : 0, 0);
  add("s",  satOk, satOk ? gps.satellites.value() : 0, 0);
  add("v",  okIna, busV, 2);  add("i", okIna, mA, 0);
  snprintf(json + jn, sizeof(json) - jn, "}");
  Serial.printf("  JSON (%d bytes): %s\n", (int)strlen(json), json);

  seq++;
}
