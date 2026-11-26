#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>

// Datos de tu WiFi
const char* ssid = "Iphone de Fer";
const char* password = "Ferxx0709";

// Dirección de tu laptop
const char* mqtt_server = "172.20.10.9";

WiFiClient espClient;
PubSubClient client(espClient);

unsigned long tiempoAnterior = 0;

void conectarWiFi() {
    WiFi.begin(ssid, password);

    Serial.print("Conectando al WiFi");

    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
    }

    Serial.println("\nWiFi conectado");
    Serial.print("IP de la ESP32: ");
    Serial.println(WiFi.localIP());
}

void conectarMQTT() {
    while (!client.connected()) {
        Serial.print("Conectando a MQTT...");

        if (client.connect("ESP32_Client")) {
            Serial.println("Conectado");
        }
        else {
            Serial.print("Error: ");
            Serial.println(client.state());
            delay(2000);
        }
    }
}

void setup() {
    Serial.begin(115200);

    conectarWiFi();

    client.setServer(mqtt_server, 1883);
}

void loop() {
    if (!client.connected()) {
        conectarMQTT();
    }

    client.loop();

    if (millis() - tiempoAnterior >= 5000) {
        tiempoAnterior = millis();

        client.publish("monitor/esp32", "Hola desde ESP32");

        Serial.println("Mensaje enviado");
    }
}