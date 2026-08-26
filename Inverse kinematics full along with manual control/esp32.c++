#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm(0x40);

#define SERVOMIN 500
#define SERVOMAX 2500

int servoChannels[6] = {0, 1, 2, 3, 4, 5};
float currentPos[6]  = {90, 90, 90, 90, 90, 0};
uint8_t targetPos[6] = {90, 90, 90, 90, 90, 0};
int lastWritten[6]   = {-1, -1, -1, -1, -1, -1};

constexpr uint8_t PACKET_START = 0xAA;
constexpr uint8_t PACKET_SIZE = 9;  // start, sequence, 6 angles, checksum
constexpr uint32_t UPDATE_INTERVAL_US = 10000;  // 100 Hz motion update
constexpr float ARM_SPEED_DPS = 120.0f;
constexpr float GRIPPER_SPEED_DPS = 180.0f;
uint32_t lastUpdateUs = 0;

int angleToPWM(int angle) {
  return map(angle, 0, 180, SERVOMIN, SERVOMAX);
}

void updateServos() {
  const uint32_t now = micros();
  const uint32_t elapsed = now - lastUpdateUs;
  if (elapsed < UPDATE_INTERVAL_US) return;
  lastUpdateUs = now;
  const float dt = min(elapsed, (uint32_t)50000) * 0.000001f;

  for (int i = 0; i < 6; i++) {
    const float target = targetPos[i];
    const float maxStep = ((i == 5) ? GRIPPER_SPEED_DPS : ARM_SPEED_DPS) * dt;
    const float error = target - currentPos[i];
    currentPos[i] += constrain(error, -maxStep, maxStep);

    const int output = constrain((int)lroundf(currentPos[i]), 0, 180);
    if (output != lastWritten[i]) {
      pwm.writeMicroseconds(servoChannels[i], angleToPWM(output));
      lastWritten[i] = output;
    }
  }
}

void readSerial() {
  static uint8_t packet[PACKET_SIZE];
  static uint8_t index = 0;
  while (Serial.available()) {
    const uint8_t value = Serial.read();

    if (index == 0 && value != PACKET_START) continue;
    packet[index++] = value;

    if (index == PACKET_SIZE) {
      uint8_t checksum = 0;
      for (uint8_t i = 0; i < PACKET_SIZE - 1; ++i) checksum ^= packet[i];

      if (checksum == packet[PACKET_SIZE - 1]) {
        for (uint8_t i = 0; i < 6; ++i) {
          const uint8_t maxAngle = (i == 5) ? 70 : 180;
          targetPos[i] = constrain(packet[i + 2], 0, maxAngle);
        }
      }
      index = 0;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setPWMFreq(50);
  delay(100);
  lastUpdateUs = micros();

  for (int i = 0; i < 6; i++) {
    const int output = (int)currentPos[i];
    pwm.writeMicroseconds(servoChannels[i], angleToPWM(output));
    lastWritten[i] = output;
  }

  Serial.println("ESP32 Ready");
}

void loop() {
  readSerial();
  updateServos();
}
