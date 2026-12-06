
#include "RPLidarC1.h"
#include <Wire.h>

#define RXpin 33
#define TXpin 26
#define SDA_PIN 21
#define SCL_PIN 22
#define UNO_ADDRESS 8

HardwareSerial C1UART(2);
RPLidarC1 lidar(&C1UART);

const float FRONT_OFFSET = 0.0;
const float MAX_DISTANCE = 12000.0;

uint16_t distances[4];
bool scanStarted = false;

unsigned long lastScan = 0;
unsigned long lastError = 0;

void clearScan() {
  for (int i = 0; i < 4; i++) {
    distances[i] = 0;
  }
}

void sendData() {
  Wire.beginTransmission(UNO_ADDRESS);

  for (int i = 0; i < 4; i++) {
    Wire.write(highByte(distances[i]));
    Wire.write(lowByte(distances[i]));
  }

  byte error = Wire.endTransmission();

  if (error != 0) {
    Serial.println("I2C communication failed");
  }
}

void printScan() {
  const char* names[] = {
    "Front", "Right", "Back", "Left"
  };

  for (int i = 0; i < 4; i++) {
    Serial.print(names[i]);
    Serial.print(": ");

    if (distances[i] == 0) {
      Serial.print("UNKNOWN");
    } else {
      Serial.print(distances[i] / 10.0);
      Serial.print(" cm");
    }

    Serial.print(" | ");
  }

  Serial.println();
}

void setup() {
  Serial.begin(115200);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  clearScan();
  sendData();

  delay(2000);

  if (!lidar.begin(460800, 4000, RXpin, TXpin)) {
    Serial.println("LiDAR initialization failed");

    while (true) {
      clearScan();
      sendData();
      delay(200);
    }
  }

  if (!lidar.start_scan()) {
    Serial.println("LiDAR scan failed");

    while (true) {
      clearScan();
      sendData();
      delay(200);
    }
  }

  lastScan = millis();

  Serial.println("LiDAR system ready");
}

void loop() {
  RPLidarMeasurement measurement;

  if (lidar.get_measurement(&measurement)) {

    if (measurement.start_flag) {

      if (scanStarted &&
          millis() - lastScan <= 1000) {
        sendData();
        printScan();
      }

      clearScan();
      scanStarted = true;
      lastScan = millis();
    }

    if (scanStarted &&
        measurement.distance > 0 &&
        measurement.distance <= MAX_DISTANCE &&
        measurement.quality > 0) {

      float angle = measurement.angle - FRONT_OFFSET;

      while (angle < 0) {
        angle += 360;
      }

      while (angle >= 360) {
        angle -= 360;
      }

      int sector;

      if (angle >= 315 || angle < 45) {
        sector = 0;
      } else if (angle < 135) {
        sector = 1;
      } else if (angle < 225) {
        sector = 2;
      } else {
        sector = 3;
      }

      uint16_t distance = measurement.distance;

      if (distances[sector] == 0 ||
          distance < distances[sector]) {
        distances[sector] = distance;
      }
    }
  }

  if (millis() - lastScan > 1000) {
    clearScan();
    scanStarted = false;

    if (millis() - lastError >= 200) {
      lastError = millis();
      sendData();
      Serial.println("ERROR: LiDAR scan lost");
    }
  }
}
