#include <WiFi.h>            
#include <PubSubClient.h>
#include <ESP32Servo.h>

const char* ssid = "YOUR_WIFI_SSID";
const char* password = "YOUR_WIFI_PASSWORD";

const char* mqtt_server = "10.227.233.52";  // Ubuntu IP
const char* topic = "frostbite/cmd";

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

int solenoidState = 0;

String receivedLine = "";

void callback(char* topic, byte* payload, unsigned int length) {
  receivedLine = "";
  for (int i = 0; i < length; i++) {
    receivedLine += (char)payload[i];
  }
  Serial.println("Received : " + receivedLine);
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
    if (client.connect("ESP_FROSTBITE")) {
      Serial.println("connected");
      client.subscribe(topic);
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

void unpackInfo() {
  int comma1 = receivedLine.indexOf(',');
  int comma2 = receivedLine.indexOf(',', comma1 + 1);
  int comma3 = receivedLine.indexOf(',', comma2 + 1);
  int comma4 = receivedLine.indexOf(',', comma3 + 1);
  int comma5 = receivedLine.indexOf(',', comma4 + 1);

  motorSpeed1 = receivedLine.substring(0, comma1).toInt();
  motorSpeed2 = receivedLine.substring(comma1 + 1, comma2).toInt();
  motorSpeed3 = receivedLine.substring(comma2 + 1, comma3).toInt();
  baseAngle = receivedLine.substring(comma3 + 1, comma4).toInt();
  armAngle = receivedLine.substring(comma4 + 1, comma5).toInt();
  solenoidState = receivedLine.substring(comma5 + 1).toInt(); 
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
    digitalWrite(SOLENOID_CONTROL_PIN, LOW);
  } else {
    digitalWrite(SOLENOID_CONTROL_PIN, HIGH);
  }
}

void detectProxim() {
  if (digitalRead(IR_SENSOR_PIN) == HIGH) {
    isProxim = true;
  } else {
    isProxim = false;
  }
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

  if (receivedLine.length() > 0) {
    unpackInfo();
  }

  if (receivedLine.length() > 0) {
    blinkFromPattern(receivedLine);
    receivedLine = "";
    digitalWrite(LED_PIN, LOW);
  }
  
  detectProxim();
  armControl(baseAngle, armAngle);
  setSolenoidState(solenoidState);
  runWheels(motorSpeed1, motorSpeed2, motorSpeed3);
  delay(100);
}