#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include "DW1000Ranging.h"
#include <EEPROM.h>

// === CONFIG ===
const char* AP_SSID = "UWB_GW";
const char* AP_PASS = "uwb_gateway";

const uint16_t SHORT_ADDRESS = 0x1001; // change before uploading if necessary

char* MAC  = "01:10:5B:D5:A9:9A:E2:9C"; // change before uploading if necessary

#define MAX_NODES 6
#define DEFAULT_SLOT_MS 300
#define ACTIVE_WINDOW_MS 225
#define SYNC_INTERVAL_MS 5000

// for client EEPROM antenna delay stored at address 0 (uint16_t)
#define ADELAY_ADDR 0
uint16_t antennaDelay = 16500;

// DW1000 / pins
#define SPI_SCK 18
#define SPI_MISO 19
#define SPI_MOSI 23
#define PIN_RST 4
#define PIN_IRQ 2
#define PIN_SS 5

// Client state
int nodeID = 1; // change before uploading if necessary
bool registered = false;
IPAddress gatewayIP(192, 168, 4, 1);
unsigned long epochServerMillis = 0; // server epoch base (ms)
unsigned long epochLocalAtSync = 0;  // local millis when synced
int maxNodes = MAX_NODES;
int slotLengthMs = DEFAULT_SLOT_MS;
int activeWindowMs = ACTIVE_WINDOW_MS;
unsigned long lastSyncTime = 0;
bool wifiConnectedToGW = false;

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

// Function signatures
void startAsAnchorMode();
void startAsTagMode();
void stopUWBandBecomeAnchor();
void newRange();
void newDevice(DW1000Device* device);
void inactiveDevice(DW1000Device* device);
void sendRangesToGateway();
void beginWiFiClient();
void syncWithGateway();
unsigned long getGlobalMillis(); // returns epoch-based millis (if synced), otherwise local millis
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

  // Start in Anchor by default
  startAsAnchorMode();

  beginWiFiClient();
  syncWithGateway();
}

// ==================== LOOP ====================
void loop() {
  DW1000Ranging.loop();

  unsigned long now = millis();
  if (wifiConnectedToGW && (now - lastSyncTime > SYNC_INTERVAL_MS)) {
    syncWithGateway();
    lastSyncTime = now;
  }
  if (nodeID >= 0) {
    unsigned long gms = getGlobalMillis();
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
          currentlyTag = false;
          // send ranges to gateway (best-effort)
          sendRangesToGateway();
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
  currentUwMode = UW_TAG;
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
  Serial.print("New device discovered: 0x");
  Serial.println(device->getShortAddress(), HEX);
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

// ==================== Client WiFi & sync ====================
void beginWiFiClient() {
  Serial.println("Connecting to gateway AP...");
  WiFi.mode(WIFI_STA);
  WiFi.begin(AP_SSID, AP_PASS);
  unsigned long started = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - started < 10000) {
    delay(200);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nConnected to gateway");
    wifiConnectedToGW = true;
  } else {
    Serial.println("\nFailed to connect to gateway. Will retry periodically.");
    wifiConnectedToGW = false;
  }
}

void syncWithGateway() {
  if (!wifiConnectedToGW) {
    beginWiFiClient();
    if (!wifiConnectedToGW) {
      return;
    }
  }

  HTTPClient http;
  String url = String("http://") + gatewayIP.toString() + "/register";
  String body = String("{\"id\":") + String(nodeID) + String("}");

  if (!registered) {
    Serial.println("Requesting registration /register");
    http.begin(url);
    http.addHeader("Content-Type", "application/json");
    int httpCode = http.POST(body);
    // code 208 means the device is already registered on the gateway
    if (httpCode == 208) {
      registered = true;
    } else if (httpCode == 200) {
      registered = true;
      String payload = http.getString();

      int p = payload.indexOf("\"id\":");
      if (p >= 0) {
        int comma = payload.indexOf("}", p);
        String s = payload.substring(p + 5, comma);
        nodeID = s.toInt();
        Serial.printf("Assigned nodeID = %d\n", nodeID);
      }
    } else {
      Serial.printf("Register failed code %d\n", httpCode);
    }
    http.end();
  }

  // get epoch/timing
  String epochUrl = String("http://") + gatewayIP.toString() + "/epoch";
  http.begin(epochUrl);
  int code = http.GET();
  if (code == 200) {
    String payload = http.getString();

    int p1 = payload.indexOf("\"serverMillis\":");
    if (p1 >= 0) {
      int comma = payload.indexOf(",", p1);
      String s = payload.substring(p1 + 15, comma);
      unsigned long serverMillis = (unsigned long) s.toInt();
      int p2 = payload.indexOf("\"slotLengthMs\":");
      if (p2 >= 0) {
        int c2 = payload.indexOf(",", p2);
        String s2 = payload.substring(p2 + 15, c2);
        slotLengthMs = s2.toInt();
      }

      int p3 = payload.indexOf("\"activeWindowMs\":");
      if (p3 >= 0) {
        int c3 = payload.indexOf(",", p3);
        if (c3 < 0) c3 = payload.indexOf("}", p3);
        String s3 = payload.substring(p3 + 17, c3);
        activeWindowMs = s3.toInt();
      }

      int p4 = payload.indexOf("\"maxNodes\":");
      if (p4 >= 0) {
        int c4 = payload.indexOf("}", p4);
        String s4 = payload.substring(p4 + 11, c4);
        maxNodes = s4.toInt();
      }

      epochServerMillis = serverMillis;
      epochLocalAtSync = millis();
      Serial.printf("Synced epoch: serverMillis=%lu slot=%d active=%d maxNodes=%d\n",
        epochServerMillis, slotLengthMs, activeWindowMs, maxNodes);
    }
  } else {
    Serial.printf("Epoch GET failed %d\n", code);
  }
  http.end();
  lastSyncTime = millis();
}

unsigned long getGlobalMillis() {
  if (epochServerMillis == 0) {
    return millis();
  }
  unsigned long localNow = millis();
  long drift = (long)(localNow - epochLocalAtSync);
  return epochServerMillis + drift;
}

// Send local ranges (vector) to gateway POST /postRange
void sendRangesToGateway() {
  if (!wifiConnectedToGW || nodeID < 0) {
    return;
  }
  HTTPClient http;
  String url = String("http://") + gatewayIP.toString() + "/postRange";
  http.begin(url);
  http.addHeader("Content-Type", "application/json");

  String body = "{";
  body += "\"id\": " + String(nodeID) + ",";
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

  int code = http.POST(body);
  if (code > 0) {
    String resp = http.getString();
    Serial.printf("POST /postRange -> %d, resp: %s\n", code, resp.c_str());
  } else {
    Serial.printf("POST failed, code %d\n", code);
  }
  http.end();
}

// ==================== EEPROM utils ====================
uint16_t loadAntennaDelay() {
  uint16_t val = 0;
  EEPROM.get(ADELAY_ADDR, val);
  if (val == 0xFFFF || val == 0x0000) {
    val = 16436;
    EEPROM.put(ADELAY_ADDR, val);
    EEPROM.commit();
  }
  return val;
}
