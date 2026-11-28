#include <Arduino.h>
#include <SPI.h>
#include <Ethernet.h>
#include <SSLClient.h>
#include <PubSubClient.h>

#include "certificates.h"
#include "secrets.h"

// ==================================================
// CASTIQ EDGE
// Firmware: 0.6.5-DUAL-SENSOR-MQTT-FIX
// ==================================================

#define CASTIQ_NODE_ID "castiq-edge-001"
#define CASTIQ_FIRMWARE_VERSION "0.6.5-DUAL-SENSOR-MQTT-FIX"

// ==================================================
// W5500
// Waveshare ESP32-S3-POE-ETH-8DI-8RO
// ==================================================

#define ETH_MOSI 13
#define ETH_MISO 14
#define ETH_SCLK 15
#define ETH_CS   16

// ==================================================
// MQTT
// ==================================================

#define MQTT_HOST "s1.castiq.es"
#define MQTT_PORT 8883

#define MQTT_TOPIC_TELEMETRY \
  "castiq/valdemil/gilet/castiq-edge-001/telemetry"

#define MQTT_TOPIC_STATE \
  "castiq/valdemil/gilet/castiq-edge-001/state"

#define MQTT_TOPIC_COMMAND \
  "castiq/valdemil/gilet/castiq-edge-001/command"

#define MQTT_TOPIC_COMMAND_RESULT \
  "castiq/valdemil/gilet/castiq-edge-001/command/result"

// ==================================================
// TIMERS
// ==================================================

const unsigned long TELEMETRY_INTERVAL_MS = 30000;
const unsigned long STATE_INTERVAL_MS = 60000;
const unsigned long MQTT_RECONNECT_MS = 10000;
const unsigned long SENSOR_INTERVAL_MS = 5000;
const unsigned long SENSOR_OFFLINE_MS = 20000;

// ==================================================
// ETHERNET MAC
// ==================================================

byte mac[] = {
  0x02,
  0xCA,
  0x57,
  0x01,
  0x00,
  0x01
};

// ==================================================
// CLIENTS
// ==================================================

EthernetClient ethernetClient;

SSLClient sslClient(
  ethernetClient,
  TAs,
  (size_t)TAs_NUM,
  4
);

PubSubClient mqttClient(sslClient);

// ==================================================
// RUNTIME
// ==================================================

unsigned long lastTelemetryMs = 0;
unsigned long lastStateMs = 0;
unsigned long lastReconnectAttemptMs = 0;

uint32_t telemetrySequence = 0;
unsigned long lastSensorPollMs = 0;
HardwareSerial rs485(1);

struct SensorHealth {
  bool hasValue = false;
  unsigned long lastOKMs = 0;
  uint32_t readOK = 0;
  uint32_t readErrors = 0;
};
SensorHealth climateHealth, soilHealth;
float airTemp = 0, airHumidity = 0;
float soilTemp = 0, soilMoisture = 0;
uint16_t soilEC = 0;

uint16_t modbusCRC(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t j = 0; j < 8; ++j)
      crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
  }
  return crc;
}

bool readModbus(uint8_t id, uint8_t fn, uint16_t startReg,
                uint16_t count, uint16_t* values) {
  if (count == 0 || count > 10) return false;
  uint8_t req[8] = {id, fn, uint8_t(startReg >> 8), uint8_t(startReg),
                    uint8_t(count >> 8), uint8_t(count), 0, 0};
  uint16_t crc = modbusCRC(req, 6);
  req[6] = uint8_t(crc); req[7] = uint8_t(crc >> 8);
  while (rs485.available()) rs485.read();
  rs485.write(req, sizeof(req));
  rs485.flush();

  uint8_t rx[32] = {};
  size_t n = 0;
  const size_t expected = 5 + count * 2;
  unsigned long started = millis();
  while (millis() - started < 600) {
    while (rs485.available()) {
      uint8_t b = uint8_t(rs485.read());
      if (n < sizeof(rx)) rx[n++] = b;
      else return false;
    }
    if (n >= expected) break;
    delay(1);
  }
  if (n != expected || rx[0] != id || rx[1] != fn ||
      rx[2] != count * 2) return false;
  uint16_t rxCRC = uint16_t(rx[n-2]) | (uint16_t(rx[n-1]) << 8);
  if (modbusCRC(rx, n - 2) != rxCRC) return false;
  for (uint16_t i = 0; i < count; ++i)
    values[i] = (uint16_t(rx[3 + i*2]) << 8) | rx[4 + i*2];
  return true;
}

void pollSensors() {
  uint16_t c[2] = {};
  if (readModbus(1, 0x04, 0x0001, 2, c)) {
    airTemp = int16_t(c[0]) / 10.0f;
    airHumidity = c[1] / 10.0f;
    climateHealth.hasValue = true;
    climateHealth.lastOKMs = millis();
    climateHealth.readOK++;
    Serial.printf("[CLIMATE] OK T=%.1f C RH=%.1f %%\n", airTemp, airHumidity);
  } else {
    climateHealth.readErrors++;
    Serial.println("[CLIMATE] NO VALID RESPONSE");
  }
  delay(100);
  uint16_t s[3] = {};
  if (readModbus(2, 0x03, 0x0000, 3, s)) {
    soilMoisture = s[0] / 10.0f;
    soilTemp = int16_t(s[1]) / 10.0f;
    soilEC = s[2];
    soilHealth.hasValue = true;
    soilHealth.lastOKMs = millis();
    soilHealth.readOK++;
    Serial.printf("[SOIL] OK M=%.1f %% T=%.1f C EC=%u uS/cm\n",
                  soilMoisture, soilTemp, unsigned(soilEC));
  } else {
    soilHealth.readErrors++;
    Serial.println("[SOIL] NO VALID RESPONSE");
  }
}

bool sensorOnline(const SensorHealth& h) {
  return h.hasValue && (millis() - h.lastOKMs <= SENSOR_OFFLINE_MS);
}

void appendSensorHealth(String& json, const SensorHealth& h) {
  json += "\"status\":\"";
  json += sensorOnline(h) ? "ok" : "offline";
  json += "\",\"age_sec\":";
  if (h.hasValue) json += String((millis() - h.lastOKMs) / 1000);
  else json += "null";
  json += ",\"read_ok\":" + String(h.readOK);
  json += ",\"read_errors\":" + String(h.readErrors);
}


// ==================================================
// HELPERS
// ==================================================

String ipToString(IPAddress ip) {
  return String(ip[0]) + "." +
         String(ip[1]) + "." +
         String(ip[2]) + "." +
         String(ip[3]);
}

// ==================================================
// MQTT CALLBACK
// ==================================================

void mqttCallback(
  char* topic,
  byte* payload,
  unsigned int length
) {
  Serial.println();
  Serial.println("================================");
  Serial.println("[MQTT] COMMAND RECEIVED");

  Serial.print("[MQTT] Topic: ");
  Serial.println(topic);

  Serial.print("[MQTT] Payload: ");

  String message;

  for (unsigned int i = 0; i < length; i++) {
    char c = (char)payload[i];

    Serial.print(c);
    message += c;
  }

  Serial.println();

  // ----------------------------------------------
  // Diagnostic command result
  // No relays/actions yet.
  // ----------------------------------------------

  String result = "{";

  result += "\"node_id\":\"";
  result += CASTIQ_NODE_ID;
  result += "\",";

  result += "\"status\":\"received\",";

  result += "\"payload\":\"";

  // Minimal JSON escaping for diagnostic payload
  for (unsigned int i = 0; i < message.length(); i++) {
    char c = message[i];

    if (c == '"' || c == '\\') {
      result += '\\';
    }

    if (c >= 32) {
      result += c;
    }
  }

  result += "\"";

  result += "}";

  bool published = mqttClient.publish(
    MQTT_TOPIC_COMMAND_RESULT,
    result.c_str()
  );

  Serial.print("[MQTT] COMMAND RESULT: ");

  if (published) {
    Serial.println("OK");
    Serial.println(result);
  } else {
    Serial.println("FAILED");
  }

  Serial.println("================================");
}

// ==================================================
// ETHERNET
// ==================================================

bool startEthernet() {
  Serial.println();
  Serial.println("[ETH] Initializing...");

  SPI.begin(
    ETH_SCLK,
    ETH_MISO,
    ETH_MOSI,
    ETH_CS
  );

  Ethernet.init(ETH_CS);

  delay(500);

  Serial.println("[ETH] Requesting DHCP...");

  if (Ethernet.begin(mac) == 0) {
    Serial.println("[ETH] DHCP FAILED");

    Serial.print("[ETH] Hardware: ");

    switch (Ethernet.hardwareStatus()) {
      case EthernetW5500:
        Serial.println("W5500");
        break;

      case EthernetNoHardware:
        Serial.println("NOT DETECTED");
        break;

      default:
        Serial.println("OTHER");
        break;
    }

    return false;
  }

  Serial.println("[ETH] DHCP OK");

  Serial.print("[ETH] Hardware: ");

  switch (Ethernet.hardwareStatus()) {
    case EthernetW5500:
      Serial.println("W5500");
      break;

    case EthernetNoHardware:
      Serial.println("NOT DETECTED");
      break;

    default:
      Serial.println("OTHER");
      break;
  }

  Serial.print("[ETH] IP: ");
  Serial.println(Ethernet.localIP());

  Serial.print("[ETH] Gateway: ");
  Serial.println(Ethernet.gatewayIP());

  Serial.print("[ETH] DNS: ");
  Serial.println(Ethernet.dnsServerIP());

  Serial.print("[ETH] Link: ");

  if (Ethernet.linkStatus() == LinkON) {
    Serial.println("UP");
  } else {
    Serial.println("DOWN");
    return false;
  }

  return true;
}

// ==================================================
// MQTT CONNECT
// ==================================================

bool connectMQTT() {
  if (Ethernet.linkStatus() != LinkON) {
    Serial.println(
      "[MQTT] Cannot connect: Ethernet link DOWN"
    );

    return false;
  }

  Serial.println();
  Serial.println("[MQTT] Connecting...");

  Serial.print("[MQTT] Broker: ");
  Serial.print(MQTT_HOST);
  Serial.print(":");
  Serial.println(MQTT_PORT);

  Serial.print("[MQTT] Client ID: ");
  Serial.println(CASTIQ_NODE_ID);

  bool connected = mqttClient.connect(
    CASTIQ_NODE_ID,
    CASTIQ_MQTT_USERNAME,
    CASTIQ_MQTT_PASSWORD
  );

  if (!connected) {
    Serial.print(
      "[MQTT] CONNECT FAILED, state="
    );

    Serial.println(
      mqttClient.state()
    );

    sslClient.stop();

    return false;
  }

  Serial.println("[MQTT] CONNECTED");

  // ----------------------------------------------
  // Subscribe to commands
  // QoS 1
  // ----------------------------------------------

  bool subscribed = mqttClient.subscribe(
    MQTT_TOPIC_COMMAND,
    1
  );

  Serial.print(
    "[MQTT] Subscribe command: "
  );

  if (subscribed) {
    Serial.println("OK");
  } else {
    Serial.println("FAILED");
  }

  return true;
}

// ==================================================
// TELEMETRY
// ==================================================

void publishTelemetry() {
  if (!mqttClient.connected()) {
    return;
  }

  telemetrySequence++;

  String payload = "{";

  payload += "\"node_id\":\"";
  payload += CASTIQ_NODE_ID;
  payload += "\",";

  payload += "\"firmware\":\"";
  payload += CASTIQ_FIRMWARE_VERSION;
  payload += "\",";

  payload += "\"sequence\":";
  payload += String(telemetrySequence);
  payload += ",";

  payload += "\"uptime_sec\":";
  payload += String(millis() / 1000);
  payload += ",";

  payload += "\"network\":\"ethernet\",";

  payload += "\"ip\":\"";
  payload += ipToString(
    Ethernet.localIP()
  );
  payload += "\",";

  payload += "\"free_heap\":";
  payload += String(ESP.getFreeHeap());
  payload += ",\"sensors\":{";
  payload += "\"climate-001\":{\"model\":\"XY-MD03\",\"protocol\":\"modbus_rtu\",\"slave_id\":1,";
  appendSensorHealth(payload, climateHealth);
  if (climateHealth.hasValue) {
    payload += ",\"temperature_c\":" + String(airTemp, 1);
    payload += ",\"humidity_rh\":" + String(airHumidity, 1);
  }
  payload += "},\"soil-001\":{\"model\":\"ZTS-3000-TR-ECWS-N01\",\"protocol\":\"modbus_rtu\",\"slave_id\":2,";
  appendSensorHealth(payload, soilHealth);
  if (soilHealth.hasValue) {
    payload += ",\"temperature_c\":" + String(soilTemp, 1);
    payload += ",\"moisture_pct\":" + String(soilMoisture, 1);
    payload += ",\"ec_us_cm\":" + String(soilEC);
  }
  // Close soil-001, sensors, and root JSON objects.
  payload += "}}}";

  bool result = mqttClient.publish(
    MQTT_TOPIC_TELEMETRY,
    payload.c_str()
  );

  Serial.print(
    "[MQTT] TELEMETRY #"
  );

  Serial.print(
    telemetrySequence
  );

  Serial.print(": ");

  if (result) {
    Serial.println("OK");
    Serial.println(payload);
  } else {
    Serial.println("FAILED");
  }
}

// ==================================================
// STATE
// ==================================================

void publishState() {
  if (!mqttClient.connected()) {
    return;
  }

  String payload = "{";

  payload += "\"node_id\":\"";
  payload += CASTIQ_NODE_ID;
  payload += "\",";

  payload += "\"online\":true,";

  payload += "\"firmware\":\"";
  payload += CASTIQ_FIRMWARE_VERSION;
  payload += "\",";

  payload += "\"uptime_sec\":";
  payload += String(millis() / 1000);
  payload += ",";

  payload += "\"network\":\"ethernet\"";

  payload += "}";

  bool result = mqttClient.publish(
    MQTT_TOPIC_STATE,
    payload.c_str(),
    true
  );

  Serial.print("[MQTT] STATE: ");

  if (result) {
    Serial.println("OK");
    Serial.println(payload);
  } else {
    Serial.println("FAILED");
  }
}

// ==================================================
// CONNECTION DIAGNOSTICS
// ==================================================

void printConnectionDiagnostics() {
  Serial.println();
  Serial.println("================================");
  Serial.println(
    "[DIAG] MQTT CONNECTION LOST"
  );

  Serial.print("[DIAG] uptime: ");
  Serial.print(millis() / 1000);
  Serial.println(" sec");

  Serial.print(
    "[DIAG] mqtt state: "
  );

  Serial.println(
    mqttClient.state()
  );

  Serial.print(
    "[DIAG] SSL connected: "
  );

  if (sslClient.connected()) {
    Serial.println("YES");
  } else {
    Serial.println("NO");
  }

  Serial.print(
    "[DIAG] EthernetClient connected: "
  );

  if (ethernetClient.connected()) {
    Serial.println("YES");
  } else {
    Serial.println("NO");
  }

  Serial.print(
    "[DIAG] Ethernet link: "
  );

  if (
    Ethernet.linkStatus() ==
    LinkON
  ) {
    Serial.println("UP");
  } else {
    Serial.println("DOWN");
  }

  Serial.print("[DIAG] IP: ");
  Serial.println(
    Ethernet.localIP()
  );

  Serial.print(
    "[DIAG] Free heap: "
  );

  Serial.println(
    ESP.getFreeHeap()
  );

  Serial.println("================================");
}

// ==================================================
// SETUP
// ==================================================

void setup() {
  Serial.begin(115200);

  delay(2000);

  Serial.println();
  Serial.println("================================");
  Serial.println("          CASTIQ EDGE");
  Serial.println("================================");

  Serial.print("Node:     ");
  Serial.println(CASTIQ_NODE_ID);

  Serial.print("Firmware: ");
  Serial.println(
    CASTIQ_FIRMWARE_VERSION
  );

  Serial.println("--------------------------------");

  // Sensor polling runs independently of MQTT availability.
  rs485.begin(9600, SERIAL_8N1, 18, 17);
  delay(200);
  pollSensors();
  lastSensorPollMs = millis();

  // ----------------------------------------------
  // Ethernet
  // ----------------------------------------------

  if (!startEthernet()) {
    Serial.println();

    Serial.println(
      "[BOOT] Ethernet initialization FAILED"
    );

    return;
  }

  // ----------------------------------------------
  // MQTT configuration
  // ----------------------------------------------

  mqttClient.setServer(
    MQTT_HOST,
    MQTT_PORT
  );

  mqttClient.setCallback(
    mqttCallback
  );

  mqttClient.setBufferSize(2048);
  mqttClient.setKeepAlive(30);

  mqttClient.setSocketTimeout(15);

  // ----------------------------------------------
  // MQTT initial connection
  // ----------------------------------------------

  if (connectMQTT()) {
    Serial.println();

    Serial.println(
      "[BOOT] COMMUNICATION ONLINE"
    );

    publishState();
    publishTelemetry();

    lastTelemetryMs = millis();
    lastStateMs = millis();
  } else {
    Serial.println();

    Serial.println(
      "[BOOT] MQTT initial connection FAILED"
    );

    lastReconnectAttemptMs = millis();
  }
}

// ==================================================
// LOOP
// ==================================================

void loop() {
  if (millis() - lastSensorPollMs >= SENSOR_INTERVAL_MS) {
    lastSensorPollMs = millis();
    pollSensors();
  }
  // DHCP maintenance
  Ethernet.maintain();

  // ----------------------------------------------
  // MQTT reconnect
  // ----------------------------------------------

  if (!mqttClient.connected()) {
    unsigned long now = millis();

    if (
      now - lastReconnectAttemptMs >=
      MQTT_RECONNECT_MS
    ) {
      lastReconnectAttemptMs = now;

      printConnectionDiagnostics();

      Serial.println(
        "[MQTT] Reconnect attempt..."
      );

      sslClient.stop();

      delay(250);

      if (connectMQTT()) {
        Serial.println(
          "[MQTT] Reconnected."
        );

        publishState();
      } else {
        Serial.println(
          "[MQTT] Reconnect FAILED."
        );
      }
    }

    delay(10);

    return;
  }

  // ----------------------------------------------
  // Process incoming MQTT / keepalive
  // ----------------------------------------------

  mqttClient.loop();

  unsigned long now = millis();

  // ----------------------------------------------
  // Telemetry every 30 sec
  // ----------------------------------------------

  if (
    now - lastTelemetryMs >=
    TELEMETRY_INTERVAL_MS
  ) {
    lastTelemetryMs = now;

    publishTelemetry();
  }

  // ----------------------------------------------
  // State every 60 sec
  // ----------------------------------------------

  if (
    now - lastStateMs >=
    STATE_INTERVAL_MS
  ) {
    lastStateMs = now;

    publishState();
  }

  delay(5);
}