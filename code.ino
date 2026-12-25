#define BLYNK_TEMPLATE_ID "TMPL3AVy8zVnL"
#define BLYNK_TEMPLATE_NAME "Bridge Health Monitoring"
#define BLYNK_AUTH_TOKEN "PASTE_YOUR_BLYNK_TOKEN"

#define BLYNK_PRINT Serial

#include <ESP8266WiFi.h>
#include <BlynkSimpleEsp8266.h>
#include <Wire.h>
#include "HX711.h"
#include <math.h>

// ========================================
// WIFI SETTINGS
// ========================================

const char ssid[] = "YOUR_WIFI_NAME";
const char pass[] = "YOUR_WIFI_PASSWORD";

// ========================================
// PIN CONFIGURATION
// ========================================

#define PIN_FSR A0
#define PIN_FSR1_PWR D7
#define PIN_FSR2_PWR D0

#define PIN_I2C_SDA D2
#define PIN_I2C_SCL D1

#define PIN_HX711_DOUT D5
#define PIN_HX711_SCK D6

#define GREEN_LED D3
#define YELLOW_LED D4
#define RED_BUZZER D8

// ========================================
// OBJECTS
// ========================================

HX711 scale;
BlynkTimer timer;

// ========================================
// SENSOR VARIABLES
// ========================================

bool mpuAvailable = false;
bool hx711Available = false;
bool mpuZeroDone = false;

uint8_t mpuAddr = 0x68;

int lastFsr1 = 0;
int lastFsr2 = 0;

float currentLoad = 0;

long currentLoadRaw = 0;

float offsetX = 0;
float offsetY = 0;
float offsetZ = 0;

// ========================================
// THRESHOLDS
// ========================================

const int FSR_NORMAL_LIMIT = 100;
const int FSR_WARNING_LIMIT = 300;

const float LOAD_DANGER_LIMIT = 3.0;

// Temporary raw detection threshold.
// This is NOT equivalent to 2 kg.
const long LOAD_RAW_DANGER_LIMIT = 5000;

// HX711 calibration
float calibrationFactor = 1.0;

bool hx711Calibrated = false;

const unsigned long EVENT_COOLDOWN_MS = 30000;

unsigned long lastEventTime = 0;
unsigned long lastHXRetry = 0;

// ========================================
// BRIDGE STATES
// ========================================

enum BridgeState {
  NORMAL = 0,
  WARNING = 1,
  DANGER = 2,
  SENSOR_ERROR = 3
};

BridgeState bridgeState = SENSOR_ERROR;

// ========================================
// BLYNK CONNECTION
// ========================================

BLYNK_CONNECTED() {
  Serial.println("[Blynk] Connected!");
}

// ========================================
// MPU6050 WRITE
// ========================================

bool mpuWrite(uint8_t reg, uint8_t val) {

  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);

  return Wire.endTransmission() == 0;
}

// ========================================
// MPU6050 INITIALIZATION
// ========================================

bool tryInitMPU() {

  const uint8_t addresses[2] = {0x68, 0x69};

  for (int i = 0; i < 2; i++) {

    Wire.beginTransmission(addresses[i]);

    if (Wire.endTransmission() != 0) {
      continue;
    }

    mpuAddr = addresses[i];

    if (!mpuWrite(0x6B, 0x00)) {
      return false;
    }

    delay(100);

    mpuWrite(0x1C, 0x08);
    mpuWrite(0x1A, 0x04);

    Serial.println("[MPU6050] Connected");

    return true;
  }

  return false;
}

// ========================================
// MPU6050 READ
// ========================================

bool readMPU(float &ax, float &ay, float &az) {

  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom((int)mpuAddr, 6) != 6) {
    return false;
  }

  int16_t rx = (Wire.read() << 8) | Wire.read();
  int16_t ry = (Wire.read() << 8) | Wire.read();
  int16_t rz = (Wire.read() << 8) | Wire.read();

  const float scaleF = 9.80665f / 8192.0f;

  ax = rx * scaleF;
  ay = ry * scaleF;
  az = rz * scaleF;

  return true;
}

// ========================================
// MPU6050 AUTO ZERO
// ========================================

void calibrateMPU() {

  Serial.println("[MPU6050] Auto-zero started");

  float x, y, z;

  float sumX = 0;
  float sumY = 0;
  float sumZ = 0;

  int count = 0;

  for (int i = 0; i < 100; i++) {

    if (readMPU(x, y, z)) {

      sumX += x;
      sumY += y;
      sumZ += z;

      count++;
    }

    delay(20);
  }

  if (count > 0) {

    offsetX = sumX / count;
    offsetY = sumY / count;
    offsetZ = sumZ / count;

    mpuZeroDone = true;

    Serial.println("[MPU6050] Auto-zero completed");
  }
}

// ========================================
// FSR READ
// ========================================

int readFsr(uint8_t powerPin) {

  pinMode(PIN_FSR1_PWR, INPUT);
  pinMode(PIN_FSR2_PWR, INPUT);

  pinMode(powerPin, OUTPUT);

  digitalWrite(powerPin, HIGH);

  delay(10);

  analogRead(PIN_FSR);

  int readings[7];

  for (int i = 0; i < 7; i++) {

    readings[i] = analogRead(PIN_FSR);

    delay(1);
  }

  pinMode(powerPin, INPUT);

  // Median filtering

  for (int i = 0; i < 6; i++) {

    for (int j = i + 1; j < 7; j++) {

      if (readings[j] < readings[i]) {

        int temp = readings[i];

        readings[i] = readings[j];

        readings[j] = temp;
      }
    }
  }

  int value = readings[3];

  if (value < 20) {
    value = 0;
  }

  return value;
}

// ========================================
// HX711 INITIALIZATION
// ========================================

bool tryInitHX711(unsigned long timeoutMs) {

  pinMode(PIN_HX711_SCK, OUTPUT);
  digitalWrite(PIN_HX711_SCK, LOW);

  pinMode(PIN_HX711_DOUT, INPUT_PULLUP);

  scale.begin(PIN_HX711_DOUT, PIN_HX711_SCK);

  unsigned long startTime = millis();

  while (!scale.is_ready()) {

    if (millis() - startTime >= timeoutMs) {

      Serial.println("[HX711] Not ready");

      return false;
    }

    delay(10);
    yield();
  }

  Serial.println("[HX711] Connected");

  scale.set_scale(calibrationFactor);

  Serial.println("[HX711] Taring - keep platform empty");

  scale.tare(20);

  Serial.println("[HX711] Tare completed");

  return true;
}

// ========================================
// TRAFFIC LIGHT CONTROL
// ========================================

void updateTrafficLight(BridgeState state) {

  digitalWrite(GREEN_LED, HIGH);
  digitalWrite(YELLOW_LED, HIGH);
  digitalWrite(RED_BUZZER, LOW);

  if (state == NORMAL) {

    digitalWrite(GREEN_LED, LOW);

    Serial.println("[STATUS] GREEN - NORMAL");
  }

  else if (state == WARNING) {

    digitalWrite(YELLOW_LED, LOW);

    Serial.println("[STATUS] YELLOW - WARNING");
  }

  else if (state == DANGER) {

    digitalWrite(RED_BUZZER, HIGH);

    Serial.println("[STATUS] RED - DANGER");
  }

  else {

    Serial.println("[STATUS] SENSOR ERROR");
  }

  bridgeState = state;

  if (Blynk.connected()) {
    Blynk.virtualWrite(V7, (int)state);
  }
}

// ========================================
// BRIDGE HEALTH CHECK
// ========================================

void checkBridgeHealth() {

  bool danger = false;
  bool warning = false;

  // FSR DANGER

  if (
    lastFsr1 > FSR_WARNING_LIMIT ||
    lastFsr2 > FSR_WARNING_LIMIT
  ) {

    danger = true;
  }

  // FSR WARNING

  else if (
    lastFsr1 > FSR_NORMAL_LIMIT ||
    lastFsr2 > FSR_NORMAL_LIMIT
  ) {

    warning = true;
  }

  // HX711 RAW DANGER
  // Temporary press detection before calibration

  if (hx711Available) {

    if (
      !hx711Calibrated &&
      labs(currentLoadRaw) >= LOAD_RAW_DANGER_LIMIT
    ) {

      danger = true;
    }

    // Actual weight detection after calibration

    else if (
      hx711Calibrated &&
      currentLoad >= LOAD_DANGER_LIMIT
    ) {

      danger = true;
    }
  }

  // SENSOR ERROR

  if (!hx711Available || !mpuAvailable) {

    updateTrafficLight(SENSOR_ERROR);

    return;
  }

  // FINAL STATUS

  if (danger) {

    updateTrafficLight(DANGER);

    if (
      Blynk.connected() &&
      (lastEventTime == 0 ||
       millis() - lastEventTime > EVENT_COOLDOWN_MS)
    ) {

      Blynk.logEvent(
        "bridge_danger",
        "Bridge danger condition detected!"
      );

      lastEventTime = millis();
    }
  }

  else if (warning) {

    updateTrafficLight(WARNING);
  }

  else {

    updateTrafficLight(NORMAL);
  }
}

// ========================================
// FSR DATA UPDATE
// ========================================

void sendFsrData() {

  lastFsr1 = readFsr(PIN_FSR1_PWR);
  lastFsr2 = readFsr(PIN_FSR2_PWR);

  Serial.print("[FSR1] ");
  Serial.print(lastFsr1);

  Serial.print(" | [FSR2] ");
  Serial.println(lastFsr2);

  if (Blynk.connected()) {

    Blynk.virtualWrite(V0, lastFsr1);
    Blynk.virtualWrite(V5, lastFsr1);
    Blynk.virtualWrite(V6, lastFsr2);
  }

  checkBridgeHealth();
}

// ========================================
// SENSOR DATA UPDATE
// ========================================

void sendSensorData() {

  // MPU6050

  if (!mpuAvailable) {

    mpuAvailable = tryInitMPU();

    if (mpuAvailable) {
      calibrateMPU();
    }
  }

  if (mpuAvailable) {

    float ax, ay, az;

    if (readMPU(ax, ay, az)) {

      if (mpuZeroDone) {

        ax -= offsetX;
        ay -= offsetY;
        az -= offsetZ;
      }

      Serial.print("[MPU6050] X: ");
      Serial.print(ax, 2);

      Serial.print(" | Y: ");
      Serial.print(ay, 2);

      Serial.print(" | Z: ");
      Serial.println(az, 2);

      if (Blynk.connected()) {

        Blynk.virtualWrite(V1, ax);
        Blynk.virtualWrite(V2, ay);
        Blynk.virtualWrite(V3, az);
      }
    }

    else {

      mpuAvailable = false;
      mpuZeroDone = false;
    }
  }

  // ======================================
  // HX711
  // ======================================

  if (!hx711Available) {

    if (millis() - lastHXRetry >= 5000) {

      lastHXRetry = millis();

      hx711Available = tryInitHX711(1000);
    }
  }

  if (hx711Available) {

    if (scale.is_ready()) {

      if (!hx711Calibrated) {

        long rawValue = scale.get_value(10);

        currentLoadRaw = rawValue;

        currentLoad = 0;

        Serial.print("[HX711] NOT CALIBRATED | RAW: ");
        Serial.println(currentLoadRaw);

        if (Blynk.connected()) {
          Blynk.virtualWrite(V4, rawValue);
        }
      }

      else {

        float measuredWeight = scale.get_units(10);

        currentLoad = fabs(measuredWeight);

        if (currentLoad < 0.02) {
          currentLoad = 0;
        }

        Serial.print("[HX711] Weight: ");
        Serial.print(currentLoad, 3);
        Serial.println(" kg");

        if (Blynk.connected()) {
          Blynk.virtualWrite(V4, currentLoad);
        }
      }
    }

    else {

      Serial.println("[HX711] Waiting...");
    }
  }

  else {

    Serial.println("[HX711] Not connected");
  }

  checkBridgeHealth();

  Serial.println("--------------------------------");
}

// ========================================
// WIFI CONNECTION CHECK
// ========================================

void checkConnections() {

  if (WiFi.status() != WL_CONNECTED) {

    Serial.println("[WiFi] Reconnecting...");

    WiFi.begin(ssid, pass);

    return;
  }

  if (!Blynk.connected()) {

    Blynk.connect(1000);
  }
}

// ========================================
// SETUP
// ========================================

void setup() {

  Serial.begin(115200);

  delay(1000);

  Serial.println();
  Serial.println("================================");
  Serial.println("SMART BRIDGE HEALTH MONITORING");
  Serial.println("================================");

  // LED AND BUZZER

  pinMode(GREEN_LED, OUTPUT);
  pinMode(YELLOW_LED, OUTPUT);
  pinMode(RED_BUZZER, OUTPUT);

  digitalWrite(GREEN_LED, HIGH);
  digitalWrite(YELLOW_LED, HIGH);
  digitalWrite(RED_BUZZER, LOW);

  // FSR PINS

  pinMode(PIN_FSR1_PWR, INPUT);
  pinMode(PIN_FSR2_PWR, INPUT);

  // WIFI

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setAutoReconnect(true);

  WiFi.begin(ssid, pass);

  Serial.print("[WiFi] Connecting");

  unsigned long start = millis();

  while (
    WiFi.status() != WL_CONNECTED &&
    millis() - start < 20000
  ) {

    delay(500);

    Serial.print(".");
  }

  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {

    Serial.println("[WiFi] Connected");

    Serial.println(WiFi.localIP());
  }

  // BLYNK

  Blynk.config(
    BLYNK_AUTH_TOKEN,
    "blr1.blynk.cloud",
    80
  );

  if (WiFi.status() == WL_CONNECTED) {
    Blynk.connect(10000);
  }

  // MPU6050

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);

  Wire.setClock(100000);

  delay(100);

  mpuAvailable = tryInitMPU();

  if (mpuAvailable) {
    calibrateMPU();
  }

  // HX711

  Serial.println("[HX711] Initializing...");

  hx711Available = tryInitHX711(3000);

  if (!hx711Available) {

    Serial.println("[HX711] Not detected");
  }

  // TIMERS

  timer.setInterval(500L, sendFsrData);

  timer.setInterval(2000L, sendSensorData);

  timer.setInterval(8000L, checkConnections);

  // INITIAL STATUS

  if (hx711Available && mpuAvailable) {

    updateTrafficLight(NORMAL);
  }

  else {

    updateTrafficLight(SENSOR_ERROR);
  }

  Serial.println("Initialization complete");
}

// ========================================
// MAIN LOOP
// ========================================

void loop() {

  if (WiFi.status() == WL_CONNECTED) {
    Blynk.run();
  }

  timer.run();
}