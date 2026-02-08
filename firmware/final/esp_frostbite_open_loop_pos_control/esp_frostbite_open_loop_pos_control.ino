#include <WiFi.h>
#include <PubSubClient.h>
#include <ESP32Servo.h>
// const char* ssid = "YOUR_WIFI_SSID";
// const char* password = "YOUR_WIFI_PASSWORD";


const char* ssid = "YOUR_WIFI_SSID";
const char* password = "YOUR_WIFI_PASSWORD";

// const char* mqtt_server = "10.113.234.78";  // Ubuntu IP
const char* mqtt_server = "10.224.25.78";  // Ubuntu IP

const char* bot_id = "frostbite";

WiFiClient espClient;
PubSubClient client(espClient);

#define LED_PIN 2   // ESP32 onboard LED (usually GPIO2)

Servo wheelServo1;
Servo wheelServo2;
Servo wheelServo3;

Servo baseServo;
Servo armServo;

const int SERVO_PIN_1 = 14;
const int SERVO_PIN_2 = 26;
const int SERVO_PIN_3 = 12;

const int BASE_SERVO_PIN = 32;
const int ARM_SERVO_PIN = 33;

const int IR_SENSOR_PIN = 23;

const int SOLENOID_CONTROL_PIN = 19;

int motorSpeed1 = 90; // 0 to 180. 90 is stop 0 180 max
int motorSpeed2 = 90;
int motorSpeed3 = 90;
int cmdParam =0;
int isProxim = false;

int baseAngle = 45;
int armAngle = 135;

int botState = -1;
int botAngle = 90;
// --- NEW: Variable to track last message time ---
unsigned long lastCmdTime = 0;

volatile bool cmdPending = false;
int nextBotState = -1;
int nextCmdParam = 0;

#define CMD_QUEUE_SIZE 150

struct Command {
  int state;
  int param;
};

Command cmdQueue[CMD_QUEUE_SIZE];
volatile int cmdHead = 0;
volatile int cmdTail = 0;


// ------------------------------------------------

void callback(char* topic, byte* payload, unsigned int length) {
  lastCmdTime = millis();

  String msg;
  for (int i = 0; i < length; i++)
    msg += (char)payload[i];

  if (String(topic) == "frostbite/cmd") {
    int comma1 = msg.indexOf(',');
    int comma2 = msg.indexOf(',', comma1 + 1);

    nextBotState = msg.substring(0, comma1).toInt();
    nextCmdParam = msg.substring(comma1 + 1, comma2).toInt();
    cmdPending = true;
    int nextTail = (cmdTail + 1) % CMD_QUEUE_SIZE;
    if (nextTail != cmdHead) {   // queue not full
      cmdQueue[cmdTail].state = nextBotState;
      cmdQueue[cmdTail].param = nextCmdParam;
      cmdTail = nextTail;
    } else {
      // Serial.println("CMD QUEUE FULL — DROPPED");
    }
  }
}

void setup_wifi() {
  delay(10);
  Serial.print("Connecting to WiFi");
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  // Serial.println("\nWiFi connected");
}

// --- NEW: Safety Stop Function ---
void safetyStop() {
  wheelServo1.write(90);
  wheelServo2.write(90);
  wheelServo3.write(90);

  // Optional: Reset arm to safe position
  baseServo.write(45);
  armServo.write(135);

  // Optional: Turn off Solenoid
  digitalWrite(SOLENOID_CONTROL_PIN, LOW);

  // Serial.println("SAFETY STOP ACTIVATED");
}
// ---------------------------------

void reconnect() {
  // --- NEW: Stop motors immediately before trying to reconnect ---
  safetyStop();
  // --------------------------------------------------------------

  while (!client.connected()) {
    Serial.print("Connecting to MQTT...");
    String clientId = "ESP32_" + String(bot_id);
    if (client.connect(clientId.c_str())) {
      // Serial.println("connected");
      String cmd_topic = String(bot_id) + "/cmd";
      client.subscribe(cmd_topic.c_str());
    } else {
      Serial.print("failed, rc=");
      Serial.print(client.state());
      delay(2000);
    }
  }
}

unsigned long lastReconnectAttempt = 0;

void handleMQTT() {
  if (client.connected()) {
    client.loop();
    return;
  }

  unsigned long now = millis();
  if (now - lastReconnectAttempt > 2000) {
    lastReconnectAttempt = now;

    // Serial.println("Attempting MQTT reconnect...");
    String clientId = "ESP32_" + String(bot_id);

    if (client.connect(clientId.c_str())) {
      // Serial.println("MQTT reconnected");
      client.subscribe("frostbite/cmd");
    }
  }
}

void blinkFromPattern(String pattern) {
  int start = 0;
  while (true) {
    int comma = pattern.indexOf(',', start);
    if (comma == -1) break;

    int duration = pattern.substring(start, comma).toInt();
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(duration);
    start = comma + 1;
  }
}

void setup_ServoTimer() {
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  wheelServo1.setPeriodHertz(50);
  wheelServo1.attach(SERVO_PIN_1, 500, 2400);

  wheelServo2.setPeriodHertz(50);
  wheelServo2.attach(SERVO_PIN_2, 500, 2400);

  wheelServo3.setPeriodHertz(50);
  wheelServo3.attach(SERVO_PIN_3, 500, 2400);
}

void runWheels(int wheelSpeed1, int wheelSpeed2, int wheelSpeed3) {
  wheelServo1.write(wheelSpeed1);
  wheelServo2.write(wheelSpeed2);
  wheelServo3.write(wheelSpeed3);
}

// void armControl(int baseInputAngle, int armInputAngle) {
//   // if (baseAngle<=baseInputAngle){
//   //   for (int pos = baseAngle; pos <= baseInputAngle; pos += 1) { // goes from 0 degrees to 180 degrees
//   //     // in steps of 1 degree
//   //     baseServo.write(pos);    // tell servo to go to position in variable 'pos'
//   //     delay(15);             // waits 15ms for the servo to reach the position
//   //   }
//   // }else{
//   //   for (int pos = baseAngle; pos >= baseInputAngle; pos -= 1) { // goes from 0 degrees to 180 degrees
//   //     // in steps of 1 degree
//   //     baseServo.write(pos);    // tell servo to go to position in variable 'pos'
//   //     delay(15);             // waits 15ms for the servo to reach the position
//   //   }
//   // }
//   // if (armAngle<=armInputAngle){
//   //   for (int pos = armAngle; pos <= armInputAngle; pos += 1) { // goes from 0 degrees to 180 degrees
//   //     // in steps of 1 degree
//   //     baseServo.write(pos);    // tell servo to go to position in variable 'pos'
//   //     delay(15);             // waits 15ms for the servo to reach the position
//   //   }
//   // }else{
//   //   for (int pos = armAngle; pos >= armInputAngle; pos -= 1) { // goes from 0 degrees to 180 degrees
//   //     // in steps of 1 degree
//   //     baseServo.write(pos);    // tell servo to go to position in variable 'pos'
//   //     delay(15);             // waits 15ms for the servo to reach the position
//   //   }
//   // }
//   delay(100);
//   baseServo.write(baseInputAngle);
//   delay(500);
//   armServo.write(armInputAngle);
// }


void armControl(int baseInputAngle, int armInputAngle) {

  // Limit angles safely
  baseInputAngle = constrain(baseInputAngle, 0, 180);
  armInputAngle  = constrain(armInputAngle, 0, 180);

  // ---- Smooth Base Movement ----
  if (baseAngle < baseInputAngle) {
    for (int pos = baseAngle; pos <= baseInputAngle; pos++) {
      baseServo.write(pos);
      delay(15);   // speed control
    }
  }
  else {
    for (int pos = baseAngle; pos >= baseInputAngle; pos--) {
      baseServo.write(pos);
      delay(15);
    }
  }

  // Update stored base position
  baseAngle = baseInputAngle;

  delay(200); // small pause between servos

  // ---- Smooth Arm Movement ----
  if (armAngle < armInputAngle) {
    for (int pos = armAngle; pos <= armInputAngle; pos++) {
      armServo.write(pos);
      delay(15);
    }
  }
  else {
    for (int pos = armAngle; pos >= armInputAngle; pos--) {
      armServo.write(pos);
      delay(15);
    }
  }

  // Update stored arm position
  armAngle = armInputAngle;
}

// void armControl(int baseTarget, int armTarget, int stepDelay = 15) {
//   int baseCurrent = baseServo.read();
//   int armCurrent  = armServo.read();

//   while (baseCurrent != baseTarget || armCurrent != armTarget) {

//     if (baseCurrent < baseTarget) baseCurrent++;
//     else if (baseCurrent > baseTarget) baseCurrent--;

//     if (armCurrent < armTarget) armCurrent++;
//     else if (armCurrent > armTarget) armCurrent--;

//     baseServo.write(baseCurrent);
//     armServo.write(armCurrent);

//     delay(stepDelay);
//   }
// }

void setSolenoidState(int solenoid_state) {
  if (solenoid_state == 0) {
    digitalWrite(SOLENOID_CONTROL_PIN, LOW);
  } else {
    digitalWrite(SOLENOID_CONTROL_PIN, HIGH);
  }
}

void detectProxim() {
  String cmd_topic = String(bot_id) + "/status";
  if (digitalRead(IR_SENSOR_PIN) == HIGH) {
    isProxim = true;
    client.publish(cmd_topic.c_str(), "0");
  } else {
    isProxim = false;
    client.publish(cmd_topic.c_str(), "1");
  }
}

void pickCrate() {
  delay(500);
  armControl(22, 155);
  delay(500);
  armControl(0, 172);
  delay(500);
  setSolenoidState(1);
  delay(2000);
  armControl(22, 155);
  delay(500);
  armControl(45, 135);
}

void dropCrate() {
  delay(500);
  armControl(22, 155);
  delay(500);
  armControl(0, 172);
  delay(500);
  setSolenoidState(0);
  delay(2000);
  armControl(22, 155);
  delay(500);
  armControl(45, 135);
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  pinMode(SOLENOID_CONTROL_PIN, OUTPUT);

  Serial.begin(115200);
  setup_wifi();

  client.setServer(mqtt_server, 1883);
  client.setCallback(callback);

  setup_ServoTimer();
  baseServo.attach(BASE_SERVO_PIN);
  armServo.attach(ARM_SERVO_PIN);

  baseServo.write(45);
  armServo.write(135);

  // Initialize timer
  lastCmdTime = millis();
}
void softStop(int left, int mid, int right) {
  for (int s = 0; s < 5; s++) {
    left  += (90 - left)  / 2;
    mid   += (90 - mid)   / 2;
    right += (90 - right) / 2;

    runWheels(left, mid, right);
    delay(20);
  }
  runWheels(90, 90, 90);
}

void loop() {
  if (!client.connected()) {
    handleMQTT(); // Calls safetyStop() internally now
  } else {
    digitalWrite(2, HIGH);
    client.loop();
  }
  // client.loop();
  detectProxim();

  // 🔑 ACCEPT NEW COMMAND ONLY WHEN IDLE
  if (botState == -1 && cmdHead != cmdTail) {
  botState = cmdQueue[cmdHead].state;
  cmdParam = cmdQueue[cmdHead].param;
  cmdHead = (cmdHead + 1) % CMD_QUEUE_SIZE;

  Serial.print("Dequeued: ");
  Serial.print(botState);
  Serial.print(", ");
  Serial.println(cmdParam);
  }
  // 1. Check Connection

  // --- NEW: SAFETY TIMEOUT CHECK ---
  // If more than 2000ms (2s) have passed since the last command
  // if (millis() - lastCmdTime > 2000) {
  //   safetyStop();
  //   // Update botState so it doesn't try to resume immediately
  //   botState = 0;
  //   delay(100);
  //   return; // Skip the rest of the loop
  // }
  // ---------------------------------

  if (!isProxim) {
    motorSpeed1 = 90;
    motorSpeed2 = 90;
    motorSpeed3 = 90;
  }

  if (botState == -1) {                                      //  Docked Position

    runWheels(90, 90, 90);
    delay(100);
    // armControl(45, 135);
    // setSolenoidState(0);

  } else if (botState == 0) {                                      //  Docked Position

    runWheels(90, 90, 90);
    delay(100);
    armControl(45, 135);
    setSolenoidState(0);

  } else if (botState == 1) {   // ORIENTATION (shortest rotation)

  int delta = cmdParam - botAngle;

  while (delta > 180)  delta -= 360;
  while (delta < -180) delta += 360;

  // Serial.println(delta);

  if (delta < 0) {
    runWheels(115, 115, 115);   // clockwise
    unsigned long rotateTime = (abs(delta) * 11900UL) / 360;
    unsigned long startTime = millis();

    // while (millis() - startTime < rotateTime) {
    //   client.loop();
    //   delay(5);
    // }
    delay(rotateTime);
    softStop(120, 120, 120);
  } else if (delta > 0) {
    runWheels(60, 60, 60);      // anticlockwise
    unsigned long rotateTime = (abs(delta) * 7000UL) / 360;
    unsigned long startTime = millis();

    while (millis() - startTime < rotateTime) {
      client.loop();
      delay(5);
    }
    // delay(rotateTime);
    softStop(65, 65, 65);
  } else {
    // Already aligned
    botState = -1;
    return;
  }

  // unsigned long rotateTime = (abs(delta) * 14300UL) / 360;
  // unsigned long startTime = millis();

  // while (millis() - startTime < rotateTime) {
  //   client.loop();
  //   delay(5);
  // }

  // softStop(120, 120, 120);

  // Update angle AFTER motion
  // botAngle = (botAngle + delta + 360) % 360;
  botAngle = cmdParam;

  botState = -1;
} else if (botState == 2) {

    runWheels(90, 124, 65);   // Moving

    unsigned long moveTime = (cmdParam * 61UL) / 4;
    unsigned long startTime = millis();

    while (millis() - startTime < moveTime) {
      client.loop();         // ✅ keep MQTT alive
      delay(5);              // yield to WiFi / RTOS
    }
    // delay(moveTime);
    softStop(90, 124, 65);
    delay(100);
    botState = -1;
    // armControl(45, 135);

  } else if (botState == 3) {                               //  Picking crate

    runWheels(90, 90, 90);
    pickCrate();  
    botState = -1;

  } else if (botState == 4) {                               //  Dropping crate

    runWheels(90, 90, 90);
    dropCrate();
    botState = -1;
  }
  delay(5);
}