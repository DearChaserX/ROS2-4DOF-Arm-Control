#include <Arduino.h>
#include <Servo.h>

// Pin definitions matching the D1 and D2 labels on your ESP8266MOD board
constexpr int SERVO1_PIN = D1;  // Base rotation (joint1)
constexpr int SERVO2_PIN = D2;  // Arm link (joint2)

// Standard hobby servo pulse limits (in microseconds)
constexpr int MIN_PULSE_US = 500;
constexpr int MAX_PULSE_US = 2400;

Servo servo1;
Servo servo2;

String inputBuffer = "";

void setup() {
  Serial.begin(115200);

  servo1.attach(SERVO1_PIN, MIN_PULSE_US, MAX_PULSE_US);
  servo2.attach(SERVO2_PIN, MIN_PULSE_US, MAX_PULSE_US);

  // Move both servos to neutral center (90 deg) on startup
  servo1.write(90);
  servo2.write(90);

  Serial.println("ESP8266 Servo Bridge Ready. Send: <deg1>,<deg2>");
}

void parseAndMove(const String& line) {
  int commaIndex = line.indexOf(',');
  if (commaIndex == -1) {
    return;  // Ignore malformed packets
  }

  int angle1 = line.substring(0, commaIndex).toInt();
  int angle2 = line.substring(commaIndex + 1).toInt();

  // Clamp angles to safe 0-180 degree mechanical limits
  angle1 = constrain(angle1, 0, 180);
  angle2 = constrain(angle2, 0, 180);

  servo1.write(angle1);
  servo2.write(angle2);
}

void loop() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());

    if (c == '\n') {
      inputBuffer.trim();
      if (inputBuffer.length() > 0) {
        parseAndMove(inputBuffer);
      }
      inputBuffer = "";
    } else {
      inputBuffer += c;
    }
  }
}