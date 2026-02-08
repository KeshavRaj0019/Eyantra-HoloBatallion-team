#include <WiFi.h>
#include <PubSubClient.h>

const char* ssid = "YOUR_WIFI_SSID";
const char* password = "YOUR_WIFI_PASSWORD";
const char* mqtt_server = "10.181.98.78";  // laptop IP
const char* bot_id = "bot_00";

WiFiClient espClient;
PubSubClient client(espClient);

void callback(char* topic, byte* payload, unsigned int length) {
  String msg;
  for (int i = 0; i < length; i++)
    msg += (char)payload[i];

  if (String(topic) == "swarm/bot_00/cmd") {
    Serial.println("CMD: " + msg);
  }
}

void setup() {
  Serial.begin(115200);
  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) delay(500);

  client.setServer(mqtt_server, 1883);
  client.setCallback(callback);

  while (!client.connected())
    client.connect(bot_id);

  client.subscribe("swarm/bot_00/cmd");
}

void loop() {
  client.loop();

  static unsigned long last = 0;
  if (millis() - last > 1000) {
    last = millis();
    client.publish("swarm/bot_00/status", "alive");
  }
} 
