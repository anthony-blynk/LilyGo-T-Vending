/*
*******************************************************************************
* T-Vending — Modbus to MQTT to Blynk over WiFi
*******************************************************************************
*/
#define SerialMon Serial

#include <WiFi.h>
#include "T_Vending.h"
#include <PubSubClient.h>
#include <ModbusMaster.h>

ModbusMaster sensorNode;

#define WIFI_SSID "BT-P2CKZW"
#define WIFI_PASS "nFm6T3M9knXaTN"

#define BLYNK_TEMPLATE_ID  "TMPL4GQQAzx08"
#define BLYNK_AUTH_TOKEN   "M7q-VgyYY7Lpze1fNh80IlLJj0OCWkC4"

#define FIRMWARE_VERSION    "1.3.0"
#define FIRMWARE_BUILD_DATE __DATE__ " " __TIME__

#define MQTT_BROKER   "fra1.blynk.cloud"
#define MQTT_PORT     1883

#define UPLOAD_INTERVAL 1800000
#define mqtt_devid    "device1"
#define mqtt_pubid    "device"
#define mqtt_password BLYNK_AUTH_TOKEN

// Blynk MQTT topics — the broker routes by auth token internally;
// device-side topics do NOT include the token prefix.
#define BLYNK_RELAY_TOPIC "downlink/ds/Relay"
#define BLYNK_INFO_TOPIC  "info/mcu"
#define BLYNK_BATCH_TOPIC "batch_ds"

uint32_t lastReconnectAttempt = 0;
unsigned long pollTimer = 0;
static uint8_t connectFailCount = 0;
static uint32_t reconnectCount = 0;
static uint32_t wifiResetCount = 0;
static bool relayState = false;

WiFiClient    wifiClient;
PubSubClient  mqttClient(MQTT_BROKER, MQTT_PORT, wifiClient);

void mqttCallback(char *topic, byte *payload, unsigned int len);
bool mqttConnect(void);
void wifiConnect(void);
void resetWifi(void);
void initModbus(void);
void pollSensorAndPublish(void);
bool setModbusRelayState(bool);

void log(String info) {
    SerialMon.println(info);
}

void setup() {
    SerialMon.begin(MONITOR_BAUDRATE);
    delay(3000);
    Serial.println("\n>>T-Vending  FW:" FIRMWARE_VERSION "  Built:" FIRMWARE_BUILD_DATE);

    pinMode(BOARD_POWER_ON, OUTPUT);
    digitalWrite(BOARD_POWER_ON, HIGH); // power up RS485 transceiver

    pinMode(BOARD_485_EN, OUTPUT);
    digitalWrite(BOARD_485_EN, LOW); // transceiver auto-directions, keep enabled

    wifiConnect();
    mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
    mqttClient.setKeepAlive(60);
    mqttClient.setSocketTimeout(15);
    mqttClient.setCallback(mqttCallback);
    initModbus();
    pollTimer = millis() + 10000UL; // give XY-MD02 10 s to finish startup before first poll
}

void loop() {
    if (WiFi.status() != WL_CONNECTED) {
        log(">>WIFI NOT CONNECTED");
        wifiConnect();
    }

    if (!mqttClient.connected()) {
        log(">>MQTT NOT CONNECTED rc=" + String(mqttClient.state()));
        uint32_t t = millis();
        if (t - lastReconnectAttempt > 3000L) {
            lastReconnectAttempt = t;
            if (mqttConnect()) {
                reconnectCount++;
                connectFailCount = 0;
                lastReconnectAttempt = 0;
            } else if (++connectFailCount >= 3) {
                connectFailCount = 0;
                resetWifi();
            }
        }
        delay(100);
    }
    if (millis() >= pollTimer) {
        if (mqttClient.connected()) {
            pollTimer = millis() + UPLOAD_INTERVAL;
            pollSensorAndPublish();
            delay(500);
        } else {
            pollTimer = millis() + 30000UL; // MQTT down — retry poll in 30 s
        }
    }
    mqttClient.loop();
}

void mqttCallback(char *topic, byte *payload, unsigned int len) {
    char info[len + 1];
    memcpy(info, payload, len);
    info[len] = '\0';
    log("MQTT <<< [" + String(topic) + "] " + String(info));

    if (strcmp(topic, "downlink/ping") == 0) {
        log("PING received — PUBACK sent automatically");
        return;
    }

    if (strcmp(topic, "downlink/reboot") == 0) {
        log("Reboot requested via Blynk — restarting...");
        delay(500);
        ESP.restart();
    }

    if (strcmp(topic, BLYNK_RELAY_TOPIC) == 0) {
        bool on = (strcmp(info, "true") == 0 || strcmp(info, "1") == 0);
        relayState = on;
        setModbusRelayState(on);
        return;
    }
}

bool mqttConnect(void) {
    if (WiFi.status() != WL_CONNECTED) {
        log("WiFi lost — reconnecting...");
        wifiConnect();
        if (WiFi.status() != WL_CONNECTED) {
            return false;
        }
    }
    log("Connecting to " MQTT_BROKER "...");
    bool status = mqttClient.connect(mqtt_devid, mqtt_pubid, mqtt_password);
    if (!status) {
        log("MQTT failed rc=" + String(mqttClient.state()));
        return false;
    }
    log("MQTT CONNECTED  FW:" FIRMWARE_VERSION);

    char info[128];
    snprintf(info, sizeof(info),
        "{\"tmpl\":\"%s\",\"ver\":\"%s\",\"build\":\"%s\"}",
        BLYNK_TEMPLATE_ID,
        FIRMWARE_VERSION,
        FIRMWARE_BUILD_DATE);
    mqttClient.publish(BLYNK_INFO_TOPIC, info);

    mqttClient.subscribe(BLYNK_RELAY_TOPIC);
    mqttClient.subscribe("downlink/reboot");
    mqttClient.subscribe("downlink/ping", 1); // QoS 1 — broker expects PUBACK, sent automatically by PubSubClient
    return mqttClient.connected();
}

void wifiConnect() {
    log("Connecting to WiFi \"" WIFI_SSID "\"...");
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 30000UL) {
        delay(500);
    }
    if (WiFi.status() == WL_CONNECTED) {
        log("WiFi connected, IP: " + WiFi.localIP().toString());
    } else {
        log("WiFi connect failed — will retry in loop()");
    }
}

void resetWifi() {
    wifiResetCount++;
    log("WiFi reset #" + String(wifiResetCount) + "...");
    WiFi.disconnect(true);
    delay(1000);
    wifiConnect();
}

void initModbus() {
    log("Initializing UART for Modbus...");
    Serial2.end();
    delay(100);
    Serial2.begin(9600, SERIAL_8N1, BOARD_485_RX, BOARD_485_TX);
    sensorNode.begin(1, Serial2);
    log("Modbus ready on RS485.");
}

void pollSensorAndPublish() {
    uint8_t result = 0xFF;
    log("Polling XY-MD02...");

    for (int attempt = 0; attempt < 3; attempt++) {
        result = sensorNode.readInputRegisters(0x0001, 2);
        if (result == 0x02) {
            result = sensorNode.readInputRegisters(0x0002, 2);
        }
        if (result == sensorNode.ku8MBSuccess) break;
        if (attempt < 2) {
            log("Modbus retry " + String(attempt + 1) + ": 0x" + String(result, HEX));
            delay(500);
        }
    }

    if (result == sensorNode.ku8MBSuccess) {
        float temperature = (int16_t)sensorNode.getResponseBuffer(0x00) / 10.0;
        float humidity    = (int16_t)sensorNode.getResponseBuffer(0x01) / 10.0;
        log("--> Temp: " + String(temperature, 1) + "C  Hum: " + String(humidity, 1) + "%");

        char payload[200];
        sprintf(payload, "{\"Temperature\":%.1f,\"Humidity\":%.1f,\"Reconnects\":%lu,\"WifiResets\":%lu}",
                temperature, humidity, reconnectCount, wifiResetCount);
        mqttClient.publish(BLYNK_BATCH_TOPIC, payload);
    } else {
        log("Modbus error: 0x" + String(result, HEX));
    }
}

#define SENSOR_SLAVE_ID   1
#define RELAY_SLAVE_ID    2
#define RELAY_CONTROL_REG 1
#define RELAY_VAL_ON      256   // 0x0100
#define RELAY_VAL_OFF     512   // 0x0200

bool setModbusRelayState(bool turnOn) {
    sensorNode.begin(RELAY_SLAVE_ID, Serial2);
    delay(10);
    uint16_t controlValue = turnOn ? RELAY_VAL_ON : RELAY_VAL_OFF;
    log("Relay " + String(turnOn ? "ON" : "OFF") + " -> Slave 2");
    uint8_t result = sensorNode.writeSingleRegister(RELAY_CONTROL_REG, controlValue);
    sensorNode.begin(SENSOR_SLAVE_ID, Serial2);
    if (result == sensorNode.ku8MBSuccess) {
        log("Relay OK");
        return true;
    }
    log("Relay error: 0x" + String(result, HEX));
    return false;
}
