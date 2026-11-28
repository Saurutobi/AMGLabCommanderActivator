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
 * Board : classic ESP32 (Tools > Board > esp32 > ESP32 Dev Module).
 * Core  : ESP32 Arduino core 4.x BLE library (#include <BLE.h>).
 * Usage : flash, open the Serial Monitor at 115200, turn the timer on with
 *         Bluetooth enabled and no phone/tablet connected to it.
 */

#include <Arduino.h>
#include <BLE.h>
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
