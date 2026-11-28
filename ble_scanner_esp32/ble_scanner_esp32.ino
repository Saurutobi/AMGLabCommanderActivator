/*
 * ble_scanner_esp32 (diagnostic)
 *
 * Lists every BLE device the ESP32 can hear: name, address, address type,
 * signal strength, advertised service UUIDs and manufacturer data. Each device
 * is printed once, and again if it later reports a name it did not have before.
 *
 * Any device whose name contains INSPECT_MATCH (case-insensitive), or that
 * advertises the Nordic UART Service, is connected to once and its full GATT
 * table (services, characteristics, properties) is printed. This shows whether
 * the timer uses the same UART service as the AMG Commander.
 *
 * For those same devices, the raw advertisement and scan response packets are
 * also printed separately, byte for byte and decoded field by field ([Raw]
 * lines), each time their content changes. Use this to compare a real timer
 * with a spoof exactly: which fields are sent, and in which packet.
 *
 * Board : classic ESP32 (Tools > Board > esp32 > ESP32 Dev Module).
 * Core  : ESP32 Arduino core 4.x BLE library (#include <BLE.h>).
 * Usage : flash, open the Serial Monitor at 115200, turn the timer on with
 *         Bluetooth enabled and no phone/tablet connected to it.
 */

#include <Arduino.h>
#include <BLE.h>
#include <esp_gap_ble_api.h>
#include <functional>
#include <map>
#include <set>
#include <string>

// -----------------------------------------------------------------------------
// Configuration
// -----------------------------------------------------------------------------
static const char *INSPECT_MATCH = "83A0";
static const uint32_t SCAN_DURATION_MS   = 5000;
static const uint32_t CONNECT_TIMEOUT_MS = 5000;

static const BLEUUID nusServiceUUID("6e400001-b5a3-f393-e0a9-e50e24dcca9e");

// -----------------------------------------------------------------------------
// Scan state
// -----------------------------------------------------------------------------
// address -> name last printed for it ("" if it had no name yet)
static std::map<std::string, std::string> seenDevices;
static std::set<std::string> inspectedDevices;

// Written by the scan callback (BLE task) only while havePendingInspect is
// false, and read by loop() only once it is true; connecting from inside the
// callback is not allowed.
static BLEAdvertisedDevice pendingInspect;
static volatile bool havePendingInspect = false;

static bool containsIgnoreCase(const String &haystack, const char *needle) {
  String h = haystack;
  String n = needle;
  h.toUpperCase();
  n.toUpperCase();
  return h.indexOf(n) >= 0;
}

static const char *addressTypeName(BTAddress::Type type) {
  switch (type) {
    case BTAddress::Public:   return "public";
    case BTAddress::Random:   return "random";
    case BTAddress::PublicID: return "public-id";
    case BTAddress::RandomID: return "random-id";
    default:                  return "unknown";
  }
}

static void printDevice(const BLEAdvertisedDevice &device) {
  Serial.printf("[Device] %s  type=%s  rssi=%d dBm  name=\"%s\"\n",
                device.getAddress().toString().c_str(),
                addressTypeName(device.getAddressType()),
                device.getRSSI(),
                device.haveName() ? device.getName().c_str() : "");

  if (device.haveServiceUUID()) {
    for (size_t i = 0; i < device.getServiceUUIDCount(); ++i) {
      Serial.printf("         service: %s\n",
                    device.getServiceUUID(i).toString().c_str());
    }
  }

  if (device.haveManufacturerData()) {
    size_t length = 0;
    const uint8_t *data = device.getManufacturerData(&length);
    Serial.print("         manufacturer data:");
    for (size_t i = 0; data != nullptr && i < length; ++i) {
      Serial.printf(" %02X", data[i]);
    }
    Serial.println();
  }
}

// Runs on the BLE stack task.
static void onScanResult(const BLEAdvertisedDevice &device) {
  const std::string address = device.getAddress().toString().c_str();
  const std::string name = device.haveName() ? device.getName().c_str() : "";

  auto it = seenDevices.find(address);
  if (it == seenDevices.end() || (it->second.empty() && !name.empty())) {
    seenDevices[address] = name;
    printDevice(device);
  }

  const bool interesting =
      (device.haveName() && containsIgnoreCase(device.getName(), INSPECT_MATCH)) ||
      (device.haveServiceUUID() && device.isAdvertisingService(nusServiceUUID));

  if (interesting && !havePendingInspect &&
      inspectedDevices.find(address) == inspectedDevices.end()) {
    Serial.printf("[Match] %s looks like the timer; will inspect after this scan.\n",
                  address.c_str());
    pendingInspect = device;
    havePendingInspect = true;
  }
}

// -----------------------------------------------------------------------------
// Raw advertising packets
// -----------------------------------------------------------------------------
// The library merges the advertisement and scan response into one payload, so
// the raw Bluedroid GAP scan events are used to see each packet on its own.
// Runs on the BLE stack task.

// Addresses already identified as timer-like (by either of their packets).
static std::set<std::string> rawInterestingDevices;
// address + packet kind -> hex of the last packet printed for it
static std::map<std::string, std::string> rawLastPackets;

static const char *advEventName(esp_ble_evt_type_t type) {
  switch (type) {
    case ESP_BLE_EVT_CONN_ADV:     return "ADV_IND (connectable advertisement)";
    case ESP_BLE_EVT_CONN_DIR_ADV: return "ADV_DIRECT_IND (directed advertisement)";
    case ESP_BLE_EVT_DISC_ADV:     return "ADV_SCAN_IND (scannable advertisement)";
    case ESP_BLE_EVT_NON_CONN_ADV: return "ADV_NONCONN_IND (non-connectable advertisement)";
    case ESP_BLE_EVT_SCAN_RSP:     return "SCAN_RSP (scan response)";
    default:                       return "unknown packet type";
  }
}

static const char *adTypeName(uint8_t type) {
  switch (type) {
    case 0x01: return "Flags";
    case 0x02: return "16-bit UUIDs (incomplete)";
    case 0x03: return "16-bit UUIDs (complete)";
    case 0x06: return "128-bit UUIDs (incomplete)";
    case 0x07: return "128-bit UUIDs (complete)";
    case 0x08: return "Shortened name";
    case 0x09: return "Complete name";
    case 0x0A: return "TX power";
    case 0x12: return "Peripheral connection interval range";
    case 0x16: return "Service data (16-bit UUID)";
    case 0x19: return "Appearance";
    case 0xFF: return "Manufacturer data";
    default:   return "Other";
  }
}

// 128-bit UUIDs are sent least-significant byte first.
static String uuid128ToString(const uint8_t *le) {
  char text[37];
  int pos = 0;
  for (int i = 15; i >= 0; --i) {
    pos += snprintf(text + pos, sizeof(text) - pos, "%02x", le[i]);
    if (i == 12 || i == 10 || i == 8 || i == 6) text[pos++] = '-';
  }
  text[pos] = '\0';
  return String(text);
}

// Walks the AD structures ([length][type][data...]) in one packet.
static void forEachAdField(const uint8_t *data, size_t len, const std::function<void(uint8_t, const uint8_t *, size_t)> &visit) {
  size_t i = 0;
  while (i < len) {
    const uint8_t fieldLen = data[i];
    if (fieldLen == 0 || i + 1 + fieldLen > len) break;
    visit(data[i + 1], data + i + 2, static_cast<size_t>(fieldLen - 1));
    i += 1 + fieldLen;
  }
}

static bool packetLooksLikeTimer(const uint8_t *data, size_t len) {
  bool match = false;
  forEachAdField(data, len, [&](uint8_t type, const uint8_t *value, size_t valueLen) {
    if (type == 0x08 || type == 0x09) {
      String name;  // AD names are not NUL-terminated
      name.concat(reinterpret_cast<const char *>(value), valueLen);
      if (containsIgnoreCase(name, INSPECT_MATCH)) match = true;
    } else if (type == 0x06 || type == 0x07) {
      for (size_t u = 0; u + 16 <= valueLen; u += 16) {
        if (uuid128ToString(value + u).equalsIgnoreCase(nusServiceUUID.toString())) match = true;
      }
    }
  });
  return match;
}

static void printAdFields(const uint8_t *data, size_t len) {
  forEachAdField(data, len, [](uint8_t type, const uint8_t *value, size_t valueLen) {
    Serial.printf("           0x%02X %-38s", type, adTypeName(type));
    if (type == 0x08 || type == 0x09) {
      Serial.print("\"");
      for (size_t b = 0; b < valueLen; ++b) Serial.print(static_cast<char>(value[b]));
      Serial.println("\"");
    } else if ((type == 0x06 || type == 0x07) && valueLen % 16 == 0) {
      for (size_t u = 0; u < valueLen; u += 16) Serial.printf("%s ", uuid128ToString(value + u).c_str());
      Serial.println();
    } else {
      for (size_t b = 0; b < valueLen; ++b) Serial.printf("%02X ", value[b]);
      Serial.println();
    }
  });
}

static int onRawGapEvent(void *event, void *arg) {
  const esp_gap_ble_cb_event_t gapEvent = *static_cast<esp_gap_ble_cb_event_t *>(event);
  if (gapEvent != ESP_GAP_BLE_SCAN_RESULT_EVT || arg == nullptr) return 0;

  const esp_ble_gap_cb_param_t *param = static_cast<esp_ble_gap_cb_param_t *>(arg);
  if (param->scan_rst.search_evt != ESP_GAP_SEARCH_INQ_RES_EVT) return 0;

  // Bluedroid puts the advertisement first in ble_adv and any scan response
  // after it; a scan-response event carries only the response.
  const bool isScanResponse = param->scan_rst.ble_evt_type == ESP_BLE_EVT_SCAN_RSP;
  const uint8_t *data = param->scan_rst.ble_adv;
  size_t len = param->scan_rst.adv_data_len;
  if (isScanResponse) {
    data += param->scan_rst.adv_data_len;
    len = param->scan_rst.scan_rsp_len;
  }

  char address[18];
  const uint8_t *bda = param->scan_rst.bda;
  snprintf(address, sizeof(address), "%02x:%02x:%02x:%02x:%02x:%02x",
           bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);

  if (packetLooksLikeTimer(data, len)) rawInterestingDevices.insert(address);
  if (rawInterestingDevices.find(address) == rawInterestingDevices.end()) return 0;

  std::string hex;
  char byteText[4];
  for (size_t b = 0; b < len; ++b) {
    snprintf(byteText, sizeof(byteText), "%02X ", data[b]);
    hex += byteText;
  }

  const std::string key = std::string(address) + (isScanResponse ? "/rsp" : "/adv");
  auto it = rawLastPackets.find(key);
  if (it != rawLastPackets.end() && it->second == hex) return 0;  // unchanged
  rawLastPackets[key] = hex;

  Serial.printf("[Raw] %s  %s  len=%u\n", address,
                advEventName(param->scan_rst.ble_evt_type), static_cast<unsigned>(len));
  Serial.printf("           bytes: %s\n", hex.c_str());
  printAdFields(data, len);
  return 0;
}

// -----------------------------------------------------------------------------
// GATT inspection
// -----------------------------------------------------------------------------
static void inspectDevice(const BLEAdvertisedDevice &device) {
  const std::string address = device.getAddress().toString().c_str();
  inspectedDevices.insert(address);

  Serial.println();
  Serial.printf("[Inspect] Connecting to %s (%s, type=%s)...\n",
                address.c_str(),
                device.haveName() ? device.getName().c_str() : "no name",
                addressTypeName(device.getAddressType()));

  BLEClient client = BLE.createClient();
  // Passing the advertised device uses its real address type (public/random).
  BTStatus status = client.connect(device, CONNECT_TIMEOUT_MS);
  if (!status) {
    Serial.printf("[Inspect] Connect failed: %s\n", status.toString());
    return;
  }

  status = client.discoverServices();
  if (!status) {
    Serial.printf("[Inspect] Service discovery failed: %s\n", status.toString());
  }

  const std::vector<BLERemoteService> services = client.getServices();
  if (services.empty()) {
    Serial.println("[Inspect] No services found.");
  }

  for (const BLERemoteService &service : services) {
    const bool isNus = service.getUUID() == nusServiceUUID;
    Serial.printf("[Inspect] Service %s%s\n",
                  service.getUUID().toString().c_str(),
                  isNus ? "   <-- Nordic UART (same as AMG Commander)" : "");

    for (const BLERemoteCharacteristic &c : service.getCharacteristics()) {
      Serial.printf("[Inspect]   Characteristic %s  handle=0x%04X  props:%s%s%s%s%s\n",
                    c.getUUID().toString().c_str(),
                    c.getHandle(),
                    c.canRead() ? " READ" : "",
                    c.canWrite() ? " WRITE" : "",
                    c.canWriteNoResponse() ? " WRITE_NR" : "",
                    c.canNotify() ? " NOTIFY" : "",
                    c.canIndicate() ? " INDICATE" : "");
    }
  }

  client.disconnect();
  Serial.println("[Inspect] Done; disconnected. Resuming scan.");
  Serial.println();
}

// -----------------------------------------------------------------------------
// Arduino setup/loop
// -----------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(400);

  Serial.println();
  Serial.println("=== BOOT: ble_scanner_esp32 ===");
  Serial.printf("Inspecting devices whose name contains \"%s\" or that advertise Nordic UART.\n",
                INSPECT_MATCH);

  BTStatus status = BLE.begin("ble_scanner");
  if (!status) {
    Serial.printf("[Boot] FATAL: BLE init failed: %s\n", status.toString());
    while (true) delay(1000);
  }

  status = BLE.setCustomGapHandler(onRawGapEvent);
  if (!status) {
    Serial.printf("[Boot] Raw packet dump unavailable: %s\n", status.toString());
  }

  BLEScan scan = BLE.getScan();
  scan.setActiveScan(true);  // also request scan responses, which often carry the name
  scan.setInterval(100);
  scan.setWindow(99);
  scan.onResult(onScanResult);
}

void loop() {
  BLEScan scan = BLE.getScan();
  scan.startBlocking(SCAN_DURATION_MS);
  scan.clearResults();

  if (havePendingInspect) {
    inspectDevice(pendingInspect);
    havePendingInspect = false;
  }
}
