#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <EEPROM.h>

#include "DW1000Ranging.h"

// === CONFIG ===
const char* AP_SSID = "UWB_GW";
const char* AP_PASS = "uwb_gateway";
const int HTTP_PORT = 80;

IPAddress local_IP(192, 168, 4, 1);
IPAddress gateway(192, 168, 4, 1);
IPAddress subnet(255, 255, 255, 0);

#define MAX_NODES 6
#define DEFAULT_SLOT_MS 300
#define ACTIVE_WINDOW_MS 225

// for gateway EEPROM antenna delay stored at address 28 (uint16_t)
#define ADELAY_ADDR 28
const uint16_t antennaDelay = 16500;

// DW1000 / pins
#define SPI_SCK 18
#define SPI_MISO 19
#define SPI_MOSI 23
#define PIN_RST 4
#define PIN_IRQ 2
#define PIN_SS 5

// Web server (gateway)
WebServer server(HTTP_PORT);

// Gateway state
struct NodeInfo {
  int id;
  IPAddress ip;
  unsigned long lastSeen;
  String lastDataJson;
};
NodeInfo knownNodes[MAX_NODES];
int knownNodeCount = 0;

bool registered[MAX_NODES] = { false };

char* MAC = "00:10:22:EA:82:60:3B:9C";
int nodeID = 0; //gateway uses ID 0

int maxNodes = MAX_NODES;
int slotLengthMs = DEFAULT_SLOT_MS;
int activeWindowMs = ACTIVE_WINDOW_MS;

// UWB structures
#define NUM_ANCHORS 6
float remoteDistances[NUM_ANCHORS]; // distances this node knows TO others (last measurement)
float remoteRxPowers[NUM_ANCHORS];

// Device list for DW1000Ranging callbacks
struct DeviceInfo {
  uint16_t shortAddress;
  float range;
  float rxPower;
};
DeviceInfo devices[10];
int deviceCount = 0;

// flags
bool currentlyTag = false;
unsigned long tagStartTime = 0;

// Function signatures (defined below)
void startAsAnchorMode();
void startAsTagMode();
void stopUWBandBecomeAnchor();
void newRange();
void newDevice(DW1000Device* device);
void inactiveDevice(DW1000Device* device);
void saveRangesLocally();
void handleRootGateway();
void handleRegister();
void handleEpoch();
void handlePostRange();
void beginWiFiGateway();
uint16_t loadAntennaDelay();

// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);

  EEPROM.begin(512);
  antennaDelay = loadAntennaDelay();
  Serial.printf("Antenna delay from EEPROM: %u\n", antennaDelay);

  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI);
  DW1000Ranging.initCommunication(PIN_RST, PIN_SS, PIN_IRQ);
  DW1000.setAntennaDelay(antennaDelay);

  DW1000.enableDebounceClock();
  DW1000.enableLedBlinking();
  DW1000.setGPIOMode(MSGP0, LED_MODE);

  DW1000Ranging.attachNewRange(newRange);
  DW1000Ranging.attachNewDevice(newDevice);
  DW1000Ranging.attachInactiveDevice(inactiveDevice);

  // Start in Anchor mode by default
  startAsAnchorMode();

  beginWiFiGateway();

  server.on("/", handleRootGateway);
  server.on("/register", HTTP_POST, handleRegister);
  server.on("/epoch", handleEpoch);
  server.on("/postRange", HTTP_POST, handlePostRange);
  server.begin();

  knownNodes[0].id = nodeID;
  knownNodes[0].ip = WiFi.softAPIP();
  knownNodes[0].lastSeen = millis();
  knownNodes[0].lastDataJson = "{}";
  Serial.println("Gateway set to also participate as nodeID 0");
}

// ==================== LOOP ====================
void loop() {
  DW1000Ranging.loop();
  server.handleClient();

  unsigned long now = millis();

  if (nodeID >= 0) {
    // compute active slot index based on global epoch
    unsigned long gms = millis();
    unsigned long cycleMs = (unsigned long)slotLengthMs * (unsigned long)maxNodes;
    unsigned long inCycle = (gms % cycleMs);
    int currentSlot = inCycle / slotLengthMs;

    if (currentSlot == nodeID) {
      // it's our slot => we should be tag for ACTIVE_WINDOW_MS
      unsigned long slotStartGlobal = gms - (inCycle % slotLengthMs);
      unsigned long activeWindowEnd = slotStartGlobal + activeWindowMs;
      if (!currentlyTag) {
        // enter tag mode (but only if within active window)
        if (gms < activeWindowEnd) {
          Serial.printf("Node %d entering TAG mode for slot %d\n", nodeID, currentSlot);
          startAsTagMode();
          currentlyTag = true;
          tagStartTime = gms;
        }
      } else {
        // still tag; stop if active window passed
        if (gms >= activeWindowEnd) {
          Serial.printf("Node %d leaving TAG mode (slot end)\n", nodeID);
          startAsAnchorMode();
          saveRangesLocally();
        }
      }
    } else {
      // not our slot; ensure we are anchor
      if (currentlyTag) {
        // in case we missed the end, force revert
        startAsAnchorMode();
        currentlyTag = false;
      }
    }
  }
}

// ==================== UWB mode switches & callbacks ====================
void startAsAnchorMode() {
  if (!currentlyTag) {
    return;
  }

  Serial.println("Starting UWB as ANCHOR (will respond to polls)");
  DW1000Ranging.startAsAnchor(MAC, DW1000.MODE_LONGDATA_RANGE_ACCURACY, false);
  delay(20);
}

void startAsTagMode() {
  if (currentlyTag) {
    return;
  }

  Serial.println("Starting UWB as TAG (will initiate ranging)");
  DW1000Ranging.startAsTag(MAC, DW1000.MODE_LONGDATA_RANGE_ACCURACY, false);
  delay(80);
}

// New range callback: called when a new range measured (either as tag or anchor)
void newRange() {
  uint16_t shortAddress = DW1000Ranging.getDistantDevice()->getShortAddress();
  float range = DW1000Ranging.getDistantDevice()->getRange();
  float rxPower = DW1000Ranging.getDistantDevice()->getRXPower();

  Serial.printf("New range from 0x%X = %.3fm, rxPower %.2f\n", shortAddress, range, rxPower);

  bool found = false;
  for (int i = 0; i < deviceCount; ++i) {
    if (devices[i].shortAddress == shortAddress) {
      devices[i].range = range;
      devices[i].rxPower = rxPower;
      found = true;
      break;
    }
  }
  if (!found && deviceCount < MAX_NODES) {
    devices[deviceCount].shortAddress = shortAddress;
    devices[deviceCount].range = range;
    devices[deviceCount].rxPower = rxPower;
    ++deviceCount;
  }

  int possibleId = -1;
  if (shortAddress >= 0x1000 && shortAddress < 0x1000 + NUM_ANCHORS) {
    possibleId = shortAddress - 0x1000;
  }
  if (possibleId >= 0 && possibleId < NUM_ANCHORS) {
    remoteDistances[possibleId] = range;
    remoteRxPowers[possibleId] = rxPower;
  }
}

// New device callback
void newDevice(DW1000Device* device) {
  uint16_t shortAddress = device->getShortAddress();
  Serial.print("New device discovered: 0x");
  Serial.println(shortAddress, HEX);
}

// Inactive device (lost)
void inactiveDevice(DW1000Device* device) {
  uint16_t address = device->getShortAddress();
  Serial.print("Device lost: 0x");
  Serial.println(address, HEX);

  for (int i = 0; i < deviceCount; ++i) {
    if (devices[i].shortAddress == address) {
      for (int j = i; j < deviceCount - 1; ++j) {
        devices[j] = devices[j + 1];
      }
      --deviceCount;
      break;
    }
  }
}

// ==================== WiFi / Gateway endpoints ====================
void beginWiFiGateway() {
  Serial.println("Starting gateway AP...");
  WiFi.softAPConfig(local_IP, gateway, subnet);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 10);
  Serial.print("AP IP: "); 
  Serial.println(local_IP);

  knownNodeCount = 1;
  for (int i=0; i < MAX_NODES; ++i) {
    knownNodes[i].id = -1;
  }
}

void handleRootGateway() {
  String html = "<html><head><meta http-equiv='refresh' content='5'/><title>UWB Gateway</title></head><body>";
  html += "<h1>UWB Gateway - Node matrix</h1>";
  html += "<p>Assigned nodes: " + String(knownNodeCount) + "</p>";
  html += "<table border='1'><tr><th>ID</th><th>IP</th><th>Last seen</th><th>Last data</th></tr>";
  for (int i = 0; i < knownNodeCount; ++i) {
    html += "<tr>";
    html += "<td>" + String(knownNodes[i].id) + "</td>";
    html += "<td>" + knownNodes[i].ip.toString() + "</td>";
    html += "<td>" + String((millis() - knownNodes[i].lastSeen)/1000) + " s ago</td>";
    html += "<td><pre style='max-width:600px;white-space:pre-wrap;'>" + knownNodes[i].lastDataJson + "</pre></td>";
    html += "</tr>";
  }
  html += "</table>";
  html += "<p>NOTE: Nodes POST their range vectors to /postRange as JSON.</p>";
  html += "</body></html>";
  server.send(200, "text/html", html);
}

void handleRegister() {
  if (knownNodeCount >= MAX_NODES) {
    server.send(500, "text/plain", "MAX_NODES reached");
    return;
  }

  String body = server.arg("plain");

  int idIndex = body.indexOf("\"id\":");
  int comma = body.indexOf("}", idIndex);

  String idStr = body.substring(idIndex + 5, comma);
  Serial.printf("Handling register request with id %s\n", idStr.c_str());
  int id = idStr.toInt();

  if (registered[id]) {
    server.send(208, "text/plain", "Already registered");
    return;
  }
  
  IPAddress clientIp = server.client().remoteIP();

  knownNodes[knownNodeCount].id = id;
  knownNodes[knownNodeCount].ip = clientIp;
  knownNodes[knownNodeCount].lastSeen = millis();
  knownNodes[knownNodeCount].lastDataJson = "{}";
  ++knownNodeCount;
  
  registered[id] = true;

  String payload = String("{\"id\":") + String(id) + String("}");
  server.send(200, "application/json", payload);
  Serial.printf("Registered node %d at IP %s\n", id, clientIp.toString().c_str());
}

void handleEpoch() {
  unsigned long serverNow = millis();
  String payload = "{";
  payload += "\"serverMillis\":" + String(serverNow) + ",";
  payload += "\"slotLengthMs\":" + String(slotLengthMs) + ",";
  payload += "\"activeWindowMs\":" + String(activeWindowMs) + ",";
  payload += "\"maxNodes\":" + String(MAX_NODES);
  payload += "}";
  server.send(200, "application/json", payload);
}

void handlePostRange() {
  String body = server.arg("plain");
  Serial.print("POST /postRange body: ");
  Serial.println(body);

  int idIndex = body.indexOf("\"id\":");
  if (idIndex >= 0) {
    int comma = body.indexOf(",", idIndex);
    if (comma < 0) {
      comma = body.indexOf("}", idIndex);
    }
    if (comma > idIndex) {
      String idStr = body.substring(idIndex + 5, comma);
      int id = idStr.toInt();

      for (int i = 0; i < knownNodeCount; ++i) {
        if (knownNodes[i].id == id) {
          knownNodes[i].lastSeen = millis();
          knownNodes[i].lastDataJson = body;
          knownNodes[i].ip = server.client().remoteIP();
          break;
        }
      }
    }
  }
  server.send(200, "text/plain", "OK");
}

void saveRangesLocally() {
  String body = "{";
  body += "\"id\":" + String(nodeID) + ",";
  body += "\"ranges\":[";
  for (int i = 0; i < maxNodes; ++i) {
    if (i) {
      body += ",";
    }
    if (remoteDistances[i] == 0.0f) {
      body += "-1";
    }
    else {
      body += String(remoteDistances[i], 2);
    }
  }

  body += "],";
  body += "\"rx\":[";
  for (int i = 0; i < maxNodes; ++i) {
    if (i) {
      body += ",";
    }
    if (remoteRxPowers[i] == 0.0f) {
      body += "0";
    }
    else {
      body += String(remoteRxPowers[i], 2);
    }
  }

  body += "]";
  body += "}";

  // gateway stores its own data locally into knownNodes[0]
  if (knownNodeCount > 0 && knownNodes[0].id == nodeID) {
    knownNodes[0].lastDataJson = body;
    knownNodes[0].lastSeen = millis();
    Serial.println("Gateway updated own ranges in UI.");
  }
}

uint16_t loadAntennaDelay() {
  uint16_t value;
  EEPROM.get(ADELAY_ADDR, value);
  if (isnan(value)) {
    value = antennaDelay;
    EEPROM.put(ADELAY_ADDR, value);
    EEPROM.commit();
  }
  return value;
}
