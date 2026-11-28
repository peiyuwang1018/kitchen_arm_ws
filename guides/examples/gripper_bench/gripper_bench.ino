// Bench test for a classic Uno and one positional RC servo.
// Confirm the servo supports a 20 ms frame and this pulse range before use.
#include <Servo.h>
#include <string.h>

const byte kSignalPin = 9;
const int kCenterUs = 1500;
const int kMinUs = 1450;
const int kMaxUs = 1550;
const int kStepUs = 10;

Servo gripper;
int pulseUs = kCenterUs;
char command[12];
byte length = 0;
bool invalidLine = false;

void reportState() {
  if (gripper.attached()) {
    Serial.print(F("PULSE_US "));
    Serial.println(pulseUs);
  } else {
    Serial.println(F("OFF"));
  }
}

void runCommand() {
  if (strcmp(command, "STATUS") == 0) {
    reportState();
    return;
  }
  if (strcmp(command, "OFF") == 0) {
    gripper.detach();
    digitalWrite(kSignalPin, LOW);
  } else if (strcmp(command, "CENTER") == 0) {
    pulseUs = kCenterUs;
    gripper.writeMicroseconds(pulseUs);
    if (!gripper.attached()) gripper.attach(kSignalPin);
  } else if (strcmp(command, "+") == 0 || strcmp(command, "-") == 0) {
    if (!gripper.attached()) {
      Serial.println(F("ERR CENTER_FIRST"));
      return;
    }
    int nextUs = pulseUs + (command[0] == '+' ? kStepUs : -kStepUs);
    if (nextUs < kMinUs || nextUs > kMaxUs) {
      Serial.println(F("ERR LIMIT"));
      return;
    }
    pulseUs = nextUs;
    gripper.writeMicroseconds(pulseUs);
  } else {
    Serial.println(F("ERR COMMAND"));
    return;
  }
  reportState();
}

void setup() {
  pinMode(kSignalPin, OUTPUT);
  digitalWrite(kSignalPin, LOW);
  Serial.begin(115200);
  Serial.println(F("READY"));
}

void loop() {
  if (!Serial.available()) return;
  int ch = Serial.read();
  if (ch == '\n' || ch == '\r') {
    if (invalidLine) {
      Serial.println(F("ERR COMMAND"));
    } else if (length > 0) {
      command[length] = '\0';
      runCommand();
    }
    length = 0;
    invalidLine = false;
  } else if (ch >= 32 && ch <= 126 && length < sizeof(command) - 1) {
    command[length++] = char(ch);
  } else {
    invalidLine = true;
  }
}
