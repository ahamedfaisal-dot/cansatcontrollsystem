#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>

// ---------------- CONFIGURE THESE ----------------
const char *WIFI_SSID = "OPPO F29 5G j6vn";
const char *WIFI_PASS = "12345678";
// IP of the PC running dashboard/app.py (same WiFi). Find it with `ipconfig`.
const char *SERVER = "http://10.174.166.198                                                                                                                                                                                                   :5000";
// -------------------------------------------------

// E220 TXD -> board RX pin (GPIO17), E220 RXD -> board TX pin (GPIO16)
#define E220_RX 17
#define E220_TX 16

#define POLL_MS 1000

HardwareSerial E220(1);   // UART1 remapped to GPIO16/17 (USB-CDC Serial stays on USB-C)

unsigned long lastPoll = 0, lastStatus = 0, lastWifiTry = 0, lastByteMs = 0, httpBackoffUntil = 0;
unsigned long rxBytes = 0, rxCount = 0, badCount = 0, postFail = 0;
String line;

// Never block LoRa reception on WiFi: retry in the background every 10 s.
void wifiMaintain()
{
  if (WiFi.status() == WL_CONNECTED || millis() - lastWifiTry < 10000) return;
  lastWifiTry = millis();
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.println("WiFi: (re)connecting in background...");
}

bool httpReady()
{
  return WiFi.status() == WL_CONNECTED && millis() >= httpBackoffUntil;
}

bool postJson(const String &path, const String &body)
{
  if (!httpReady()) return false;
  HTTPClient http;
  http.setConnectTimeout(1200);
  http.setTimeout(1200);
  http.begin(String(SERVER) + path);
  http.addHeader("Content-Type", "application/json");
  int code = http.POST(body);
  http.end();
  if (code != 200) httpBackoffUntil = millis() + 4000;   // server unreachable: skip HTTP for 4 s so LoRa keeps up
  return code == 200;
}

// Ask the dashboard for queued uplink commands and forward them over LoRa.
void pollCommands()
{
  if (!httpReady()) return;
  HTTPClient http;
  http.setConnectTimeout(1200);
  http.setTimeout(1200);
  http.begin(String(SERVER) + "/api/commands");
  int code = http.GET();
  if (code == 200)
  {
    JsonDocument d;
    if (!deserializeJson(d, http.getString()))
    {
      for (JsonVariant c : d["cmds"].as<JsonArray>())
      {
        const char *s = c.as<const char *>();
        if (!s) continue;
        E220.println(s);
        Serial.printf("Uplink -> %s\n", s);
      }
    }
  }
  else httpBackoffUntil = millis() + 4000;
  http.end();
}

void handleLine(String msg)
{
  msg.trim();
  if (msg.length() == 0) return;

  JsonDocument d;
  DeserializationError err = deserializeJson(d, msg);
  if (err || d["n"].isNull())
  {
    badCount++;
    Serial.printf("Bad packet (%s): %s\n", err.c_str(), msg.c_str());
    return;
  }

  rxCount++;
  bool ok = postJson("/api/telemetry", msg);
  if (!ok) postFail++;
  Serial.printf("LoRa packet #%lu seq=%d (%d bytes) -> dashboard %s\n",
                rxCount, d["n"].as<int>(), (int)msg.length(), ok ? "OK" : "not sent");
}

void setup()
{
  Serial.begin(115200);   // USB-CDC (enable "USB CDC On Boot" in Tools)
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);

  E220.setRxBufferSize(2048);   // keep LoRa data while an HTTP request is in progress
  E220.begin(9600, SERIAL_8N1, E220_RX, E220_TX);

  Serial.println();
  Serial.println("==============================");
  Serial.println("  E220 RECEIVER (Glyph C6)");
  Serial.println("  LoRa -> WiFi -> Flask");
  Serial.println("==============================");
  Serial.println("868.125 MHz* | Ch 18* | 2.4 kbps* | 9600 8N1 | Transparent* (M0=M1=GND)");

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  lastWifiTry = millis();
  Serial.printf("WiFi '%s' connecting", WIFI_SSID);
  t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) { delay(250); Serial.print("."); }
  if (WiFi.status() == WL_CONNECTED) Serial.printf("\nWiFi OK, IP %s\n", WiFi.localIP().toString().c_str());
  else Serial.println("\nWiFi not connected yet (LoRa reception still works, retrying in background)");
  Serial.printf("Dashboard server: %s\n", SERVER);
  Serial.println("Waiting for LoRa messages...");
}

void loop()
{
  wifiMaintain();

  // read LoRa bytes (non-blocking, works even if a packet arrives in pieces)
  while (E220.available() > 0)
  {
    char c = (char)E220.read();
    rxBytes++;
    lastByteMs = millis();
    if (c == '\n') { handleLine(line); line = ""; }
    else if (c != '\r' && line.length() < 400) line += c;
  }
  if (line.length() > 0 && millis() - lastByteMs > 2500)
  {
    Serial.printf("Incomplete data discarded (%d bytes): %s\n", (int)line.length(), line.c_str());
    badCount++;
    line = "";
  }

  if (millis() - lastPoll >= POLL_MS)
  {
    lastPoll = millis();
    pollCommands();
  }

  // status line every 5 s: shows where the chain stops
  if (millis() - lastStatus >= 5000)
  {
    lastStatus = millis();
    Serial.printf("[status] LoRa bytes=%lu  good=%lu  bad=%lu | WiFi=%s | dashboard failures=%lu\n",
                  rxBytes, rxCount, badCount,
                  WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "DISCONNECTED", postFail);
    if (rxBytes == 0 && millis() > 15000)
      Serial.println("         -> no bytes at all from the E220: check wiring (TXD->RX GPIO17), M0/M1 to GND, antenna, power, TX board running");
  }
}
