
#include <Wire.h>
#include "MecanumCar_v2.h"


#define TRIG_PIN 12
#define ECHO_PIN 13
#define I2C_ADDRESS 8

mecanumCar car(3, 2);

const int SAFE_DISTANCE = 350;
const unsigned long TIMEOUT = 500;

volatile uint16_t receivedDistances[4];
volatile bool newData = false;

uint16_t distances[4] = {0, 0, 0, 0};

unsigned long lastData = 0;
bool dataReceived = false;

void receiveData(int count) {
  if (count == 8) {
    for (int i = 0; i < 4; i++) {
      uint16_t high = Wire.read();
      uint16_t low = Wire.read();

      receivedDistances[i] = (high << 8) | low;
    }

    newData = true;
  } else {
    while (Wire.available()) {
      Wire.read();
    }
  }
}

float getDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration =
    pulseIn(ECHO_PIN, HIGH, 30000);

  if (duration == 0) {
    return -1;
  }

  return duration / 58.2;
}

void setup() {
  Serial.begin(9600);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  car.Init();
  car.Stop();

  Wire.begin(I2C_ADDRESS);
  Wire.onReceive(receiveData);

  Serial.println("Robot system ready");
}

void loop() {
  bool updated = false;

  noInterrupts();

  if (newData) {
    for (int i = 0; i < 4; i++) {
      distances[i] = receivedDistances[i];
    }

    newData = false;
    updated = true;
  }

  interrupts();

  if (updated) {
    lastData = millis();
    dataReceived = true;
  }

  if (!dataReceived ||
      millis() - lastData > TIMEOUT) {
    car.Stop();
    return;
  }

  float ultrasonic = getDistance();

  if (ultrasonic <= 0 ||
      distances[0] == 0) {
    car.Stop();
    return;
  }

  uint16_t front = distances[0];
  uint16_t right = distances[1];
  uint16_t back = distances[2];
  uint16_t left = distances[3];

  bool frontClear =
    front > SAFE_DISTANCE &&
    ultrasonic > 35;

  bool rightClear =
    right > SAFE_DISTANCE;

  bool leftClear =
    left > SAFE_DISTANCE;

  if (frontClear) {
    car.Advance();
  } else {
    car.Stop();

    if (rightClear &&
        (!leftClear || right >= left)) {
      car.Turn_Right();
    } else if (leftClear) {
      car.Turn_Left();
    } else {
      car.Stop();
    }
  }

  delay(50);
}
