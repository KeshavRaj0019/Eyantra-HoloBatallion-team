#include <ESP32Servo.h>

Servo baseServo;
Servo armServo;


const int BASE_SERVO_PIN = 32;
const int ARM_SERVO_PIN = 33;


int baseAngle = 60;
int armAngle = 120;

void armControl(int baseInputAngle, int armInputAngle) {
  baseServo.write(baseInputAngle);
  armServo.write(armInputAngle);
}

void dropCrate() {
  delay(1500);
  armControl(22, 155);
  delay(1500);
  armControl(0, 172);
  delay(1500);
  // setSolenoidState(0);
  // delay(1500);
  armControl(22, 155);
  delay(1500);
  armControl(45, 135);
}
void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  baseServo.attach(BASE_SERVO_PIN);
  armServo.attach(ARM_SERVO_PIN);

}

void loop() {
  // put your main code here, to run repeatedly:
  dropCrate();
  // armControl(45,135);
  delay(100);

}
