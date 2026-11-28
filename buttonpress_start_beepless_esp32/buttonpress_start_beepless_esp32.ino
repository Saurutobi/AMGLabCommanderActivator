/*
 * Connects to the AMG Lab Commander timer over BLE (Nordic UART Service). On
 * each connection it mutes the beeper ("SET BEEP VOLUME 0"); each button press
 * then sends "COM START" so the timer starts silently.
 *
 * Requires the ESP32 Arduino core 4.x BLE library (#include <BLE.h>). The 3.x
 * BLEDevice API (BLEDevice.h / BLEUtils.h) no longer exists in 4.x.
 */

#include <Arduino.h>
#include <BLE.h>

// -----------------------------------------------------------------------------
// Configuration
// -----------------------------------------------------------------------------
static const char *TARGET_TIMER_NAME = "AMG Lab COMM 1D8D";

static const uint8_t START_BUTTON_PIN = 12;
static const unsigned long BUTTON_DEBOUNCE_MS = 50;

static const uint8_t CONNECTED_LED_PIN = 13;

static const uint32_t SCAN_DURATION_MS    = 5000;
static const uint32_t CONNECT_TIMEOUT_MS  = 5000;

static const BLEUUID serviceUUID   ("6e400001-b5a3-f393-e0a9-e50e24dcca9e");
static const BLEUUID writeCharUUID ("6e400002-b5a3-f393-e0a9-e50e24dcca9e");
static const BLEUUID notifyCharUUID("6e400003-b5a3-f393-e0a9-e50e24dcca9e");

static const char CMD_MUTE_BEEP[] = "SET BEEP VOLUME 0";
static const char CMD_START[]     = "COM START";

// Spec: SET commands need time to be processed before the next command; 100 ms
// is sufficient.
static const unsigned long COMMAND_SETTLE_MS = 100;

// -----------------------------------------------------------------------------
// Timer BLE client state
// -----------------------------------------------------------------------------
static BLEClient client;
static BLERemoteCharacteristic writeChar;
static BLERemoteCharacteristic notifyChar;
static volatile bool connectedToTimer = false;

// Written by the scan callback (BLE task) only while haveDevice is false, and
// read by loop() only once it is true.
static BLEAdvertisedDevice foundDevice;
static volatile bool haveDevice = false;

// -----------------------------------------------------------------------------
// BLE callbacks — run on the BLE stack task; flags only, no blocking calls
// -----------------------------------------------------------------------------
static void onScanResult(const BLEAdvertisedDevice &device) {
  if (haveDevice) return;
  if (!device.haveName()) return;
  if (device.getName() != TARGET_TIMER_NAME) return;

  Serial.printf("[Scan] Found target timer: %s (%s)\n",
                device.getName().c_str(),
                device.getAddress().toString().c_str());

  foundDevice = device;
  haveDevice = true;
}

static void onClientDisconnect(BLEClient &, const BLEConnInfo &, uint8_t reason) {
  connectedToTimer = false;
  Serial.printf("[Client] Link to timer lost (reason 0x%02X).\n", reason);
}

// Log everything the timer sends so its responses can be inspected.
static void onTimerNotify(BLERemoteCharacteristic &, const uint8_t *data,
                          size_t length, BLESubscription) {
  if (data == nullptr || length == 0) return;

  Serial.printf("[Timer @ %lums] len=%u HEX:", millis(), static_cast<unsigned>(length));
  for (size_t i = 0; i < length; ++i) Serial.printf(" %02X", data[i]);
  Serial.print(" | ASCII: ");
  for (size_t i = 0; i < length; ++i) {
    const uint8_t c = data[i];
    Serial.print((c >= 32 && c <= 126) ? static_cast<char>(c) : '.');
  }
  Serial.println();
}

// -----------------------------------------------------------------------------
// Connection helpers
// -----------------------------------------------------------------------------
static void setConnectedLed(bool on) {
  digitalWrite(CONNECTED_LED_PIN, on ? HIGH : LOW);
}

static void scanForTimer() {
  BLEScan scan = BLE.getScan();
  if (scan.isScanning()) return;

  Serial.printf("[Scan] Searching for \"%s\"...\n", TARGET_TIMER_NAME);
  BTStatus status = scan.start(SCAN_DURATION_MS);
  if (!status) {
    Serial.printf("[Scan] Start failed: %s\n", status.toString());
  }
}

static bool connectToTimer() {
  BLEScan scan = BLE.getScan();
  if (scan.isScanning()) scan.stop();

  Serial.printf("[Client] Connecting to %s...\n",
                foundDevice.getAddress().toString().c_str());

  // Passing the advertised device uses its real address type.
  BTStatus status = client.connect(foundDevice, CONNECT_TIMEOUT_MS);
  if (!status) {
    Serial.printf("[Client] Connect failed: %s\n", status.toString());
    return false;
  }

  BLERemoteService service = client.getService(serviceUUID);
  if (!service) {
    Serial.println("[Client] UART service not found; disconnecting.");
    client.disconnect();
    return false;
  }

  notifyChar = service.getCharacteristic(notifyCharUUID);
  if (notifyChar && notifyChar.canNotify()) {
    status = notifyChar.subscribe(BLESubscription::Notify, onTimerNotify);
    if (!status) {
      Serial.printf("[Client] Notify subscribe failed: %s\n", status.toString());
    }
  }

  writeChar = service.getCharacteristic(writeCharUUID);
  if (!writeChar) {
    Serial.println("[Client] Write characteristic not found; disconnecting.");
    client.disconnect();
    return false;
  }

  connectedToTimer = true;

  // Mute once per connection so a button press starts the timer immediately.
  // SET commands are only accepted while the timer is stopped; give it time to
  // process this before a start can be sent.
  sendCommand(CMD_MUTE_BEEP);
  delay(COMMAND_SETTLE_MS);
  setConnectedLed(true);
  Serial.println("[Client] Timer link active. Press the button to start.");
  return true;
}

static void sendCommand(const char *command) {
  if (!connectedToTimer || !writeChar) {
    Serial.printf("[Cmd] Not connected; \"%s\" not sent.\n", command);
    return;
  }

  Serial.printf("[Cmd] -> timer: %s\n", command);
  BTStatus status = writeChar.writeValue(reinterpret_cast<const uint8_t *>(command),
                                         strlen(command), false);
  if (!status) {
    Serial.printf("[Cmd] Write failed: %s\n", status.toString());
  }
}

// -----------------------------------------------------------------------------
// Start button (debounced, fires once per press). Starts out assuming the
// button is held, so a press only counts after a release has been seen; a
// stuck-low or miswired pin can never start the timer on its own.
// -----------------------------------------------------------------------------
static bool startButtonPressed() {
  static int stableState = LOW;
  static int lastReading = LOW;
  static unsigned long lastChangeAt = 0;

  const int reading = digitalRead(START_BUTTON_PIN);
  const unsigned long now = millis();

  if (reading != lastReading) {
    lastReading = reading;
    lastChangeAt = now;
  }

  if (now - lastChangeAt >= BUTTON_DEBOUNCE_MS && reading != stableState) {
    stableState = reading;
    return stableState == LOW;
  }
  return false;
}

// -----------------------------------------------------------------------------
// Arduino setup/loop
// -----------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(400);

  Serial.println();
  Serial.println("=== BOOT: buttonpress_start_beepless_esp32 ===");
  Serial.printf("Build: %s %s\n", __DATE__, __TIME__);

  pinMode(START_BUTTON_PIN, INPUT_PULLUP);
  pinMode(CONNECTED_LED_PIN, OUTPUT);
  setConnectedLed(false);

  BTStatus status = BLE.begin("current_starter");
  if (!status) {
    Serial.printf("[Boot] FATAL: BLE init failed: %s\n", status.toString());
    while (true) delay(1000);
  }

  BLEScan scan = BLE.getScan();
  scan.setActiveScan(true);
  scan.onResult(onScanResult);

  client = BLE.createClient();
  client.onDisconnect(onClientDisconnect);
}

void loop() {
  if (!connectedToTimer) {
    // The disconnect callback runs on the BLE task; update the LED here.
    setConnectedLed(false);

    if (!haveDevice) {
      scanForTimer();
      delay(50);
      return;
    }

    if (!connectToTimer()) {
      Serial.println("[Client] Connect failed; rescanning.");
      haveDevice = false;
      delay(1000);
    }
    return;
  }

  if (startButtonPressed()) {
    sendCommand(CMD_START);
  }

  delay(5);
}
