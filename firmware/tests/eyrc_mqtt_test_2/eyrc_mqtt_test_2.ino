#include "WiFi.h"
#include "PubSubClient.h"
#include <string.h>  // For strcmp

const char* ssid = "YOUR_WIFI_SSID";       // Replace with your actual WiFi SSID
const char* password = "YOUR_WIFI_PASSWORD";  // Replace with your actual WiFi password
const char* broker_ip = "10.42.0.1"; // Replace with your broker's IP
const int broker_port = 1883;
#define CLIENT_ID "ESPClient1"
#define CMD_TOPIC "esp/cmd/1"
#define SENSOR_TOPIC "esp/sensor/1"

WiFiClient espClient;
PubSubClient mqttClient(espClient);

void setup_wifi() {
    WiFi.begin(ssid, password);
    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 20) {  // ~10s timeout
        Serial.println(F("Waiting for hotspot..."));
        delay(500);
        attempts++;
    }
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println(F("WiFi connection failed! Restarting..."));
        ESP.restart();  // Restart on failure
    }
    Serial.println(F("WiFi connected."));
    Serial.print(F("IP address: "));
    Serial.println(WiFi.localIP());
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
    Serial.print("Message arrived on topic: ");
    Serial.println(topic);
    payload[length] = '\0'; // Null terminate
    String message = String((char*)payload);
    if (strcmp(topic, CMD_TOPIC) == 0) {
        Serial.print("Command received: ");
        Serial.println(message);
        if (message == "LED_ON") {
            digitalWrite(2, HIGH);
            Serial.println("LED turned ON");
        } else if (message == "LED_OFF") {
            digitalWrite(2, LOW);
            Serial.println("LED turned OFF");
        }
    }
}

void reconnect() {
    while (!mqttClient.connected()) {
        Serial.print("Attempting MQTT connection...");
        if (mqttClient.connect(CLIENT_ID)) {
            Serial.println("connected");
            mqttClient.subscribe(CMD_TOPIC);
            Serial.println(F("Subscribed to command topic."));
        } else {
            Serial.print("failed, rc=");
            Serial.print(mqttClient.state());
            Serial.println(" try again in 5 seconds");
            delay(5000);
        }
    }
}

void publishSensorData() {
    float temperature = analogRead(34) * (3.3 / 4095.0) * 100; // Placeholder for LM35-like sensor
    String payload = String(temperature, 2);
    mqttClient.publish(SENSOR_TOPIC, payload.c_str());
    Serial.print("Published temperature: ");
    Serial.println(payload);
}

void setup() {
    Serial.begin(115200);
    pinMode(2, OUTPUT);  // LED pin
    digitalWrite(2, LOW);  // Start off
    setup_wifi();
    mqttClient.setServer(broker_ip, broker_port);
    mqttClient.setCallback(mqttCallback);
}

void loop() {
    if (!mqttClient.connected()) {
        reconnect();
    }
    mqttClient.loop();
    static unsigned long lastMsg = 0;
    if (millis() - lastMsg > 2000) {
        lastMsg = millis();
        publishSensorData();
    }
}
