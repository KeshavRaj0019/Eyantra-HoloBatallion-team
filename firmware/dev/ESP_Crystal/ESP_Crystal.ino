#include <WiFi.h>            
#include <PubSubClient.h>
#include <ESP32Servo.h>

const char* ssid = "YOUR_WIFI_SSID";
const char* password = "YOUR_WIFI_PASSWORD";

const char* mqtt_server = "10.181.98.78";  // Ubuntu IP

const char* bot_id = "crystal";

WiFiClient espClient;
PubSubClient client(espClient);

#define LED_PIN 2   // ESP32 onboard LED (usually GPIO2)

Servo wheelServo1;
Servo wheelServo2;
Servo wheelServo3;

Servo baseServo;
Servo armServo;

const int SERVO_PIN_1 = 13;
const int SERVO_PIN_2 = 14;
const int SERVO_PIN_3 = 26;

const int BASE_SERVO_PIN = 33;
const int ARM_SERVO_PIN = 32;

const int IR_SENSOR_PIN = 15;

const int SOLENOID_CONTROL_PIN = 4;

int motorSpeed1 = 90; // 0 to 180. 90 is stop 0 180 max
int motorSpeed2 = 90;
int motorSpeed3 = 90;

int isProxim = false;

int baseAngle = 45;
int armAngle = 135;

int botState = 0;

void callback(char* topic, byte* payload, unsigned int length) {
  String msg;
  for (int i = 0; i < length; i++)
    msg += (char)payload[i];

  if (String(topic) == "crystal/cmd") {
    int comma1 = msg.indexOf(',');
    int comma2 = msg.indexOf(',', comma1 + 1);
    int comma3 = msg.indexOf(',', comma2 + 1);
    int comma4 = msg.indexOf(',', comma3 + 1);
    int comma5 = msg.indexOf(',', comma4 + 1);

    motorSpeed1 = msg.substring(0, comma1).toInt();
    motorSpeed2 = msg.substring(comma1 + 1, comma2).toInt();
    motorSpeed3 = msg.substring(comma2 + 1, comma3).toInt();
    botState = msg.substring(comma3 + 1).toInt(); 
    Serial.print("M1: "); Serial.print(motorSpeed1);
    Serial.print(" | M2: "); Serial.print(motorSpeed2);
    Serial.print(" | M3: "); Serial.print(motorSpeed3);
    Serial.print(" | Bot State: "); Serial.println(botState);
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
  Serial.println("\nWiFi connected");
}

void reconnect() {
  while (!client.connected()) {
    Serial.print("Connecting to MQTT...");
    String clientId = "ESP32_" + String(bot_id);
    if (client.connect(clientId.c_str())) {
      Serial.println("connected");
      String cmd_topic = String(bot_id) + "/cmd";
      client.subscribe(cmd_topic.c_str());
    } else {
      Serial.print("failed, rc=");
      Serial.print(client.state());
      delay(2000);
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

void armControl(int baseInputAngle, int armInputAngle) {
  baseServo.write(baseInputAngle);
  armServo.write(armInputAngle);
}

void setSolenoidState(int solenoid_state) {
  if (solenoid_state == 1) {
    digitalWrite(SOLENOID_CONTROL_PIN, HIGH);
  } else {
    digitalWrite(SOLENOID_CONTROL_PIN, LOW);
  }
}

void detectProxim() {
  String cmd_topic = String(bot_id) + "/status";
  if (digitalRead(IR_SENSOR_PIN) == HIGH) {
    isProxim = true;
    client.publish(cmd_topic.c_str(), "1");
  } else {
    isProxim = false;
    client.publish(cmd_topic.c_str(), "0");
  }
}

void pickCrate() {
  delay(1500);
  armControl(22, 155);
  delay(1500);
  armControl(0, 172);
  delay(1500);
  setSolenoidState(1);
  delay(1500);
  armControl(22, 155);
  delay(1500);
  armControl(45, 135);
}

void dropCrate() {
  delay(1500);
  armControl(22, 155);
  delay(1500);
  armControl(0, 172);
  delay(1500);
  setSolenoidState(0);
  delay(1500);
  armControl(22, 155);
  delay(1500);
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
}

void loop() {
  if (!client.connected()) {
    reconnect();
  } else {
    digitalWrite(2, HIGH);
  }
  
  client.loop();
  detectProxim();

  if (!isProxim) {
    motorSpeed1 = 90;
    motorSpeed2 = 90;
    motorSpeed3 = 90;
  }

  if (botState == 0) {                                    //  Docked Position

    runWheels(90, 90, 90);
    delay(100);
    armControl(45, 135);
    setSolenoidState(0);

  } else if (botState == 1) {

    runWheels(motorSpeed1, motorSpeed2, motorSpeed3);      //  Orientation
    delay(100);
    armControl(45, 135);

  } else if (botState == 2) {

    runWheels(motorSpeed1, motorSpeed2, motorSpeed3);      //  Moving
    delay(100);
    armControl(45, 135);

  } else if (botState == 3) {                              //  Picking crate

    runWheels(90, 90, 90);
    pickCrate();
    botState = 1;
  
  } else if (botState == 4) {                              //  Dropping crate

    runWheels(90, 90, 90);
    dropCrate();

  }
  delay(100);
}