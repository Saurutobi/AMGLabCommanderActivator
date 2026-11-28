/*
 * timer_chain_esp32_timerspoof
 *
 * timer_chain_esp32 plus a spoofed timer: the ESP32 also advertises as an AMG
 * timer (Nordic UART Service, SPOOF_TIMER_NAME) so a 3rd party (e.g. a phone
 * app) can talk to the whole chain as if it were one timer.
 *
 * Chain (unchanged from timer_chain_esp32):
 *   - One "master" timer beeps; the other two are muted on connect.
 *   - The LED on CONNECTED_LED_PIN is on only while all timers are connected,
 *     and the button only works while it is on.
 *   - 1st press: "COM START" to all timers, back to back.
 *   - 2nd press: "COM STOP" to all timers, then "REQ STRING HEX" to each one.
 *     Shots are aligned to the master's start, merged, and printed.
 *
 * Spoofed timer (what the 3rd party can send):
 *   - "COM START" / "COM STOP": same as pressing the button.
 *   - "REQ STRING HEX": replies with the last merged string as AMG STRING HEX
 *     packets ([code][count][up to 9 x uint16 big-endian hundredths]).
 *   - "REQ SCREEN HEX": replies with one SCREEN packet describing the last
 *     merged string (shot count, last shot time, split, first shot).
 *   Anything else is logged and ignored.
 *
 * Board : classic ESP32 (Tools > Board > esp32 > ESP32 Dev Module).
 * BLE   : NimBLE-Arduino 2.x, not the core's <BLE.h>. Three timers plus the
 *         3rd party need 4 BLE connections; the core's BLE library is fixed
 *         at 3. build_opt.h in this folder raises NimBLE's limit (and the
 *         controller's, which NimBLE configures from the same value) to 4.
 * Button: GPIO12 to GND (internal pull-up).
 * LED   : GPIO13 -> 1 kOhm -> LED long leg; short leg -> GND.
 *
 * For the timers to start together, give all of them the same start-delay
 * setting (ideally instant) on the timers themselves.
 */

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <algorithm>
#include <vector>

#if CONFIG_BT_NIMBLE_MAX_CONNECTIONS < 4
#error "Needs 4 BLE connections: keep build_opt.h (-DCONFIG_BT_NIMBLE_MAX_CONNECTIONS=4) next to this sketch."
#endif

// -----------------------------------------------------------------------------
// Configuration
// -----------------------------------------------------------------------------
struct TimerConfig {
  const char *name;  // exact BLE advertised name (use ble_scanner_esp32 to find it)
  bool isMaster;     // exactly one timer should be the master
};

static const TimerConfig TIMER_CONFIG[] = {
  {"SK Pro 83A0", true},
  {"SK Pro 838D", false},
  {"SK Pro D6BF", false},
};
static const size_t TIMER_COUNT = sizeof(TIMER_CONFIG) / sizeof(TIMER_CONFIG[0]);

// Name the ESP32 advertises as, for the 3rd party. Apps recognise AMG Lab
// Commanders by the "AMG Lab COMM " prefix; the last 4 characters are free.
static const char *SPOOF_TIMER_NAME = "AMG Lab COMM AABB";

// Volume sent to the master on connect (0-3). Slaves always get 0. Set to -1
// to leave the master's own volume setting untouched.
static const int MASTER_BEEP_VOLUME = 3;

static const uint8_t START_BUTTON_PIN = 12;
static const unsigned long BUTTON_DEBOUNCE_MS = 50;

static const uint8_t CONNECTED_LED_PIN = 13;

// Spec: leave ~100 ms between commands so the timer can process each one.
static const unsigned long COMMAND_SETTLE_MS = 100;
// A freshly connected timer may ignore commands that arrive immediately after
// the notification subscription; wait this long before configuring it.
static const unsigned long CONNECT_SETTLE_MS = 500;
// A timer's STRING reply is complete once it has been quiet this long.
static const unsigned long STRING_QUIET_MS = 400;
// Give up on a timer that sends no STRING reply at all (e.g. zero shots).
static const unsigned long STRING_NO_REPLY_MS = 2000;

static const uint32_t SCAN_DURATION_MS = 3000;

#define LOG_RAW_PACKETS 1
// Each timer takes a different time (~0.5-0.7 s, varying per timer) to act on
// COM START. Every timer sends a "started" packet (01 05 ...) the moment it
// starts; its arrival time on the ESP32 clock is used to shift that timer's
// shots onto the master's start, so the same sound lines up on all timers.
#define ALIGN_TO_TIMER_START 1

// After alignment, shots within this many hundredths of the earliest shot in a
// group are the same sound heard by several timers; they are merged into one
// shot that keeps the earliest (lowest) time. 0 merges only identical times.
static const int32_t MERGE_WINDOW_HUNDREDTHS = 2;

static const NimBLEUUID serviceUUID   ("6e400001-b5a3-f393-e0a9-e50e24dcca9e");
static const NimBLEUUID writeCharUUID ("6e400002-b5a3-f393-e0a9-e50e24dcca9e");
static const NimBLEUUID notifyCharUUID("6e400003-b5a3-f393-e0a9-e50e24dcca9e");

static const char CMD_START[]       = "COM START";
static const char CMD_STOP[]        = "COM STOP";
static const char CMD_REQ_STRING[]  = "REQ STRING HEX";
static const char CMD_REQ_SCREEN[]  = "REQ SCREEN HEX";

// -----------------------------------------------------------------------------
// Per-timer state
// -----------------------------------------------------------------------------
struct TimerSlot {
  // Written by the scan callback (BLE task) only while haveFound is false, and
  // read by loop() only once it is true. The address carries its public/random
  // type, so connecting by it uses the right address type.
  NimBLEAddress foundAddress;
  volatile bool haveFound = false;

  NimBLEClient *client = nullptr;
  NimBLERemoteCharacteristic *writeChar = nullptr;
  NimBLERemoteCharacteristic *notifyChar = nullptr;
  volatile bool connected = false;

  // Start detection (ESP32 millis() when the timer reported it had started)
  bool startSeen = false;
  uint32_t startedAt = 0;

  // STRING collection
  std::vector<uint16_t> shots;  // cumulative hundredths of a second
  bool replyStarted = false;
  unsigned long lastFrameAt = 0;
};
static TimerSlot slots[TIMER_COUNT];

// Notifications arrive on the BLE task; they are queued and handled in loop().
typedef struct {
  uint32_t receivedAt;  // millis() on arrival, so logs show true ordering
  uint8_t slot;
  uint8_t len;
  uint8_t data[32];
} packet_t;
static QueueHandle_t packetQueue = nullptr;

enum ChainState : uint8_t {
  CHAIN_READY,       // next press starts all timers
  CHAIN_RUNNING,     // next press stops all timers
  CHAIN_COLLECTING   // waiting for STRING replies; button ignored
};
static ChainState chainState = CHAIN_READY;
static unsigned long collectStartedAt = 0;
static unsigned long startCommandSentAt = 0;

// -----------------------------------------------------------------------------
// Spoofed-timer state
// -----------------------------------------------------------------------------
static NimBLECharacteristic *spoofNotifyChar = nullptr;
static volatile uint16_t spoofConnHandle = BLE_HS_CONN_HANDLE_NONE;

// Commands written by the 3rd party arrive on the BLE task; they are queued and
// handled in loop().
typedef struct {
  char text[32];
} spoof_command_t;
static QueueHandle_t spoofCommandQueue = nullptr;

// Last merged string (aligned, de-duplicated), served to REQ STRING HEX.
static std::vector<int32_t> lastMergedTimes;
// Requests that arrived while results were being collected; answered once the
// new string is ready.
static bool spoofStringRequestPending = false;
static bool spoofScreenRequestPending = false;
// String counter reported in SCREEN byte 13. Real timers increment it on each
// new string (seen as 0x1B -> 0x1C in the Sidekick logs).
static uint8_t spoofStringSequence = 0;

static const char *timerRole(size_t i) {
  return TIMER_CONFIG[i].isMaster ? "MASTER" : "slave";
}

// -----------------------------------------------------------------------------
// BLE callbacks — run on the BLE host task; flags/queues only, no blocking calls
// -----------------------------------------------------------------------------
class ScanCallbacks : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice *device) override {
    if (!device->haveName()) return;

    for (size_t i = 0; i < TIMER_COUNT; ++i) {
      TimerSlot &slot = slots[i];
      if (slot.connected || slot.haveFound) continue;
      if (device->getName() != TIMER_CONFIG[i].name) continue;

      Serial.printf("[T%u] Found %s (%s)\n", static_cast<unsigned>(i + 1),
                    TIMER_CONFIG[i].name, device->getAddress().toString().c_str());
      slot.foundAddress = device->getAddress();
      slot.haveFound = true;
      return;
    }
  }
};
static ScanCallbacks scanCallbacks;

class SlotClientCallbacks : public NimBLEClientCallbacks {
 public:
  explicit SlotClientCallbacks(size_t index) : index_(index) {}

  void onDisconnect(NimBLEClient *, int reason) override {
    slots[index_].connected = false;
    Serial.printf("[T%u] Link lost (%s, reason %d).\n", static_cast<unsigned>(index_ + 1),
                  TIMER_CONFIG[index_].name, reason);
  }

 private:
  size_t index_;
};

static void onSlotNotify(size_t i, const uint8_t *data, size_t length) {
  if (data == nullptr || length == 0) return;

  packet_t packet = {};
  packet.receivedAt = millis();
  packet.slot = static_cast<uint8_t>(i);
  packet.len = length > sizeof(packet.data) ? sizeof(packet.data)
                                            : static_cast<uint8_t>(length);
  memcpy(packet.data, data, packet.len);
  xQueueSend(packetQueue, &packet, 0);
}

class SpoofServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *, NimBLEConnInfo &connInfo) override {
    spoofConnHandle = connInfo.getConnHandle();
    Serial.printf("[Spoof] 3rd party connected (%s).\n",
                  connInfo.getAddress().toString().c_str());
  }

  void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int reason) override {
    spoofConnHandle = BLE_HS_CONN_HANDLE_NONE;
    // NimBLE restarts advertising automatically (advertiseOnDisconnect).
    Serial.printf("[Spoof] 3rd party disconnected (reason %d).\n", reason);
  }
};

class SpoofWriteCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *characteristic, NimBLEConnInfo &) override {
    const NimBLEAttValue value = characteristic->getValue();

    spoof_command_t command = {};
    const size_t length = std::min<size_t>(value.length(), sizeof(command.text) - 1);
    memcpy(command.text, value.data(), length);
    xQueueSend(spoofCommandQueue, &command, 0);
  }
};

// -----------------------------------------------------------------------------
// Connection helpers
// -----------------------------------------------------------------------------
static bool allConnected() {
  for (size_t i = 0; i < TIMER_COUNT; ++i) {
    if (!slots[i].connected) return false;
  }
  return true;
}

static void setConnectedLed(bool on) {
  digitalWrite(CONNECTED_LED_PIN, on ? HIGH : LOW);
}

// withResponse asks the timer's BLE stack to acknowledge the write. That is
// slower, so it is used for configuration, not for COM START/STOP.
static void sendCommand(size_t i, const char *command, bool withResponse = false) {
  TimerSlot &slot = slots[i];
  if (!slot.connected || slot.writeChar == nullptr) {
    Serial.printf("[T%u] Not connected; \"%s\" not sent.\n",
                  static_cast<unsigned>(i + 1), command);
    return;
  }

  const bool ok = slot.writeChar->writeValue(
      reinterpret_cast<const uint8_t *>(command), strlen(command), withResponse);
  Serial.printf("[T%u @ %lums] -> %s%s\n", static_cast<unsigned>(i + 1), millis(), command,
                !ok ? "  (WRITE FAILED)" : (withResponse ? "  (acknowledged)" : ""));
}

// SET commands are only accepted while a timer is stopped.
// Works on the AMG Commander; the Sidekick Pro accepts the write but ignores it,
// so on Sidekicks set the volume on the timers themselves.
static void configureBeepVolume(size_t i) {
  int volume = 0;
  if (TIMER_CONFIG[i].isMaster) {
    if (MASTER_BEEP_VOLUME < 0) return;
    volume = MASTER_BEEP_VOLUME;
  }

  char command[24];
  snprintf(command, sizeof(command), "SET BEEP VOLUME %d", volume);

  sendCommand(i, command, true);
  delay(COMMAND_SETTLE_MS);
}

static void sendToAll(const char *command) {
  for (size_t i = 0; i < TIMER_COUNT; ++i) sendCommand(i, command);
}

static void scanForTimers() {
  NimBLEScan *scan = NimBLEDevice::getScan();
  if (scan->isScanning()) return;

  Serial.print("[Scan] Searching for:");
  for (size_t i = 0; i < TIMER_COUNT; ++i) {
    if (!slots[i].connected) Serial.printf(" \"%s\"", TIMER_CONFIG[i].name);
  }
  Serial.println();

  if (!scan->start(SCAN_DURATION_MS, false, true)) {
    Serial.println("[Scan] Start failed.");
  }
}

static bool connectSlot(size_t i) {
  TimerSlot &slot = slots[i];
  const unsigned n = static_cast<unsigned>(i + 1);

  Serial.printf("[T%u] Connecting to %s...\n", n, TIMER_CONFIG[i].name);
  if (!slot.client->connect(slot.foundAddress)) {
    Serial.printf("[T%u] Connect failed.\n", n);
    return false;
  }

  NimBLERemoteService *service = slot.client->getService(serviceUUID);
  NimBLERemoteCharacteristic *writeChar =
      service != nullptr ? service->getCharacteristic(writeCharUUID) : nullptr;
  NimBLERemoteCharacteristic *notifyChar =
      service != nullptr ? service->getCharacteristic(notifyCharUUID) : nullptr;

  if (writeChar == nullptr || notifyChar == nullptr || !notifyChar->canNotify()) {
    Serial.printf("[T%u] UART service/characteristics missing; disconnecting.\n", n);
    slot.client->disconnect();
    return false;
  }

  const bool subscribed = notifyChar->subscribe(
      true, [i](NimBLERemoteCharacteristic *, uint8_t *data, size_t length, bool) {
        onSlotNotify(i, data, length);
      });
  if (!subscribed) {
    Serial.printf("[T%u] Notify subscribe failed; disconnecting.\n", n);
    slot.client->disconnect();
    return false;
  }

  slot.writeChar = writeChar;
  slot.notifyChar = notifyChar;
  slot.connected = true;

  delay(CONNECT_SETTLE_MS);
  configureBeepVolume(i);

  Serial.printf("[T%u] Connected as %s.\n", n, timerRole(i));
  return true;
}

// -----------------------------------------------------------------------------
// STRING collection and combined output
// -----------------------------------------------------------------------------
// STRING HEX frames: [code][shot count][count x uint16 big-endian hundredths].
// The spec is inconsistent about the codes (0x0A, 0x0B, ... vs 10, 20, ...),
// so accept any non-SCREEN code from 0x0A up with a plausible shot count.
static bool parseStringFrame(const uint8_t *data, size_t len, std::vector<uint16_t> &out) {
  if (len < 2 || data[0] < 0x0A) return false;

  const size_t count = data[1];
  if (count > 9 || len < 2 + count * 2) return false;

  for (size_t s = 0; s < count; ++s) {
    const size_t offset = 2 + s * 2;
    out.push_back(static_cast<uint16_t>((data[offset] << 8) | data[offset + 1]));
  }
  return true;
}

static void handlePacket(const packet_t &packet) {
  TimerSlot &slot = slots[packet.slot];

#if LOG_RAW_PACKETS
  Serial.printf("[T%u @ %lums] <- len=%u:", static_cast<unsigned>(packet.slot + 1),
                static_cast<unsigned long>(packet.receivedAt), packet.len);
  for (uint8_t b = 0; b < packet.len; ++b) Serial.printf(" %02X", packet.data[b]);
  Serial.println();
#endif

  // SCREEN packet with state 5: this timer has just started.
  if (chainState == CHAIN_RUNNING && !slot.startSeen &&
      packet.len >= 2 && packet.data[0] == 0x01 && packet.data[1] == 0x05) {
    slot.startSeen = true;
    slot.startedAt = packet.receivedAt;
    Serial.printf("[T%u] Started %lu ms after COM START.\n",
                  static_cast<unsigned>(packet.slot + 1),
                  static_cast<unsigned long>(packet.receivedAt - startCommandSentAt));
  }

  if (chainState == CHAIN_COLLECTING &&
      parseStringFrame(packet.data, packet.len, slot.shots)) {
    slot.replyStarted = true;
    slot.lastFrameAt = millis();
  }
}

// Signed ms -> hundredths, rounded to nearest.
static int32_t msToHundredths(int32_t ms) {
  return ms >= 0 ? (ms + 5) / 10 : -((-ms + 5) / 10);
}

static void formatTime(char *buffer, size_t size, int32_t hundredths) {
  const char *sign = hundredths < 0 ? "-" : "";
  const uint32_t magnitude = static_cast<uint32_t>(hundredths < 0 ? -hundredths : hundredths);
  snprintf(buffer, size, "%s%lu.%02lu", sign, static_cast<unsigned long>(magnitude / 100),
           static_cast<unsigned long>(magnitude % 100));
}

static void printSignedTime(int32_t hundredths) {
  char buffer[12];
  formatTime(buffer, sizeof(buffer), hundredths);
  Serial.print(buffer);
}

// Per-timer correction (hundredths) that moves its shots onto the reference
// timer's start: a timer that started earlier reads every sound later, so its
// times are reduced by how much earlier it started.
static void computeStartCorrections(int32_t corrections[], bool aligned[]) {
  int referenceSlot = -1;
  for (size_t i = 0; i < TIMER_COUNT; ++i) {
    if (TIMER_CONFIG[i].isMaster && slots[i].startSeen) referenceSlot = static_cast<int>(i);
  }
  if (referenceSlot < 0) {  // master's start not seen: use the latest start seen
    for (size_t i = 0; i < TIMER_COUNT; ++i) {
      if (!slots[i].startSeen) continue;
      if (referenceSlot < 0 ||
          static_cast<int32_t>(slots[i].startedAt - slots[referenceSlot].startedAt) > 0) {
        referenceSlot = static_cast<int>(i);
      }
    }
  }

  for (size_t i = 0; i < TIMER_COUNT; ++i) {
    aligned[i] = ALIGN_TO_TIMER_START && referenceSlot >= 0 && slots[i].startSeen;
    corrections[i] = aligned[i]
        ? msToHundredths(static_cast<int32_t>(slots[i].startedAt - slots[referenceSlot].startedAt))
        : 0;
  }
}

// Builds the aligned, merged string, keeps it for the spoofed timer, and
// prints it.
static void printCombinedString() {
  int32_t corrections[TIMER_COUNT];
  bool aligned[TIMER_COUNT];
  computeStartCorrections(corrections, aligned);

  struct Shot {
    int32_t time;  // corrected, hundredths
    uint16_t raw;  // as reported by the timer
    uint8_t slot;
  };
  std::vector<Shot> combined;
  for (size_t i = 0; i < TIMER_COUNT; ++i) {
    for (uint16_t t : slots[i].shots) {
      combined.push_back({static_cast<int32_t>(t) + corrections[i], t, static_cast<uint8_t>(i)});
    }
  }
  std::stable_sort(combined.begin(), combined.end(),
                   [](const Shot &a, const Shot &b) { return a.time < b.time; });

  // Merge the same sound heard by several timers. Shots are sorted, so the
  // first shot of each group is its earliest and supplies the group's time.
  struct MergedShot {
    int32_t time;
    std::vector<Shot> heardBy;
  };
  std::vector<MergedShot> merged;
  for (const Shot &shot : combined) {
    if (!merged.empty() && shot.time - merged.back().time <= MERGE_WINDOW_HUNDREDTHS) {
      merged.back().heardBy.push_back(shot);
    } else {
      merged.push_back({shot.time, {shot}});
    }
  }

  lastMergedTimes.clear();
  for (const MergedShot &shot : merged) lastMergedTimes.push_back(shot.time);

  Serial.println();
  Serial.printf("=== Combined string: %u shots (from %u timer readings) ===\n",
                static_cast<unsigned>(merged.size()), static_cast<unsigned>(combined.size()));
  Serial.println("  #     Time    Split   Heard by (raw timer reading)");

  int32_t previous = 0;
  for (size_t s = 0; s < merged.size(); ++s) {
    const MergedShot &shot = merged[s];
    char time[12], split[12];
    formatTime(time, sizeof(time), shot.time);
    formatTime(split, sizeof(split), shot.time - previous);
    Serial.printf("%3u  %7s  %7s  ", static_cast<unsigned>(s + 1), time, split);

    for (const Shot &reading : shot.heardBy) {
      char raw[12];
      formatTime(raw, sizeof(raw), reading.raw);
      Serial.printf(" T%u %s", static_cast<unsigned>(reading.slot + 1), raw);
    }
    Serial.println();
    previous = shot.time;
  }

  Serial.println("--- Per timer ---");
  for (size_t i = 0; i < TIMER_COUNT; ++i) {
    const std::vector<uint16_t> &shots = slots[i].shots;
    Serial.printf("T%u %-6s %-20s %2u shots", static_cast<unsigned>(i + 1), timerRole(i),
                  TIMER_CONFIG[i].name, static_cast<unsigned>(shots.size()));
    if (slots[i].startSeen) {
      Serial.printf("  started +%lu ms",
                    static_cast<unsigned long>(slots[i].startedAt - startCommandSentAt));
    }
    if (aligned[i]) {
      Serial.print("  correction ");
      printSignedTime(corrections[i]);
    } else {
      Serial.print("  (start not seen; times uncorrected)");
    }
    if (!slots[i].replyStarted) Serial.print("  (no STRING reply)");
    Serial.println();
  }

  if (!merged.empty()) {
    Serial.print("Final time: ");
    printSignedTime(merged.back().time);
    Serial.println();
  }
  Serial.println("===============================");
  Serial.println();
}

// -----------------------------------------------------------------------------
// Spoofed timer: replies and command handling
// -----------------------------------------------------------------------------
static uint16_t clampToUint16(int32_t hundredths) {
  return static_cast<uint16_t>(std::max<int32_t>(0, std::min<int32_t>(0xFFFF, hundredths)));
}

static void putUint16(uint8_t *out, uint16_t value) {
  out[0] = static_cast<uint8_t>(value >> 8);
  out[1] = static_cast<uint8_t>(value & 0xFF);
}

// Sends lastMergedTimes to the 3rd party in the AMG STRING HEX format: packets
// of up to 9 shots, codes 0x0A, 0x0B, ... (the sequence the Sidekick Pro sends).
static void sendSpoofString() {
  const uint16_t connHandle = spoofConnHandle;
  if (connHandle == BLE_HS_CONN_HANDLE_NONE || spoofNotifyChar == nullptr) return;

  const size_t total = lastMergedTimes.size();
  Serial.printf("[Spoof] -> STRING HEX, %u shots\n", static_cast<unsigned>(total));

  size_t sent = 0;
  uint8_t code = 0x0A;
  do {
    const size_t count = std::min<size_t>(9, total - sent);
    uint8_t frame[20];
    frame[0] = code++;
    frame[1] = static_cast<uint8_t>(count);
    for (size_t s = 0; s < count; ++s) {
      putUint16(&frame[2 + s * 2], clampToUint16(lastMergedTimes[sent + s]));
    }
    spoofNotifyChar->notify(frame, 2 + count * 2, connHandle);
    sent += count;
    delay(10);
  } while (sent < total);  // an empty string still sends one "0 shots" packet
}

// Sends one SCREEN packet in the 14-byte layout the real timers send:
//   [0] 0x01 code   [1] 0x01 (REQ SCREEN HEX reply, as the AMG Commander sends)
//   [2] shot shown  [3] total shots
//   [4-5] shot time [6-7] split [8-9] first shot [10-11] last shot (hundredths)
//   [12] 0x00       [13] string counter
// It describes the last merged string. While the timers are running the merged
// string does not exist yet, so it reports the new, still-empty string.
static void sendSpoofScreen() {
  const uint16_t connHandle = spoofConnHandle;
  if (connHandle == BLE_HS_CONN_HANDLE_NONE || spoofNotifyChar == nullptr) return;

  uint8_t frame[14] = {};
  frame[0] = 0x01;
  frame[1] = 0x01;
  frame[13] = spoofStringSequence;

  const size_t total = chainState == CHAIN_RUNNING ? 0 : lastMergedTimes.size();
  if (total > 0) {
    const int32_t last = lastMergedTimes[total - 1];
    const int32_t previous = total > 1 ? lastMergedTimes[total - 2] : 0;
    frame[2] = static_cast<uint8_t>(std::min<size_t>(total, 0xFF));
    frame[3] = frame[2];
    putUint16(&frame[4], clampToUint16(last));
    putUint16(&frame[6], clampToUint16(last - previous));
    putUint16(&frame[8], clampToUint16(lastMergedTimes[0]));
    putUint16(&frame[10], clampToUint16(last));
  }

  Serial.printf("[Spoof] -> SCREEN HEX, %u shots\n", static_cast<unsigned>(total));
  spoofNotifyChar->notify(frame, sizeof(frame), connHandle);
}

static void startAllTimers(const char *source) {
  Serial.printf("[Chain] Starting all timers (%s).\n", source);
  ++spoofStringSequence;
  for (size_t i = 0; i < TIMER_COUNT; ++i) slots[i].startSeen = false;
  startCommandSentAt = millis();
  sendToAll(CMD_START);
  chainState = CHAIN_RUNNING;
}

static void stopAllTimers(const char *source) {
  Serial.printf("[Chain] Stopping all timers (%s).\n", source);
  sendToAll(CMD_STOP);
  delay(COMMAND_SETTLE_MS);

  for (size_t i = 0; i < TIMER_COUNT; ++i) {
    slots[i].shots.clear();
    slots[i].replyStarted = false;
    slots[i].lastFrameAt = 0;
  }
  chainState = CHAIN_COLLECTING;
  collectStartedAt = millis();
  sendToAll(CMD_REQ_STRING);
}

// Trims trailing CR/LF/spaces/NULs the 3rd party may append.
static void trimCommand(char *text) {
  size_t length = strlen(text);
  while (length > 0 && (text[length - 1] == '\r' || text[length - 1] == '\n' ||
                        text[length - 1] == ' ')) {
    text[--length] = '\0';
  }
}

static void handleSpoofCommand(spoof_command_t &command) {
  trimCommand(command.text);
  Serial.printf("[Spoof] <- \"%s\"\n", command.text);

  if (strcmp(command.text, CMD_START) == 0) {
    if (!allConnected()) {
      Serial.println("[Spoof] COM START ignored: not all timers connected.");
    } else if (chainState == CHAIN_READY) {
      startAllTimers("3rd party");
    }
  } else if (strcmp(command.text, CMD_STOP) == 0) {
    if (chainState == CHAIN_RUNNING) stopAllTimers("3rd party");
  } else if (strcmp(command.text, CMD_REQ_STRING) == 0) {
    if (chainState == CHAIN_COLLECTING) {
      spoofStringRequestPending = true;  // answer with the string being collected
    } else {
      sendSpoofString();
    }
  } else if (strcmp(command.text, CMD_REQ_SCREEN) == 0) {
    if (chainState == CHAIN_COLLECTING) {
      spoofScreenRequestPending = true;  // answer with the string being collected
    } else {
      sendSpoofScreen();
    }
  } else {
    Serial.println("[Spoof] Command not supported; ignored.");
  }
}

// -----------------------------------------------------------------------------
// Collection completion
// -----------------------------------------------------------------------------
static void serviceCollection(unsigned long now) {
  if (chainState != CHAIN_COLLECTING) return;

  for (size_t i = 0; i < TIMER_COUNT; ++i) {
    const TimerSlot &slot = slots[i];
    const bool done = slot.replyStarted
                          ? now - slot.lastFrameAt >= STRING_QUIET_MS
                          : now - collectStartedAt >= STRING_NO_REPLY_MS;
    if (!done) return;
  }

  printCombinedString();
  chainState = CHAIN_READY;
  Serial.println("[Chain] Ready. Press the button to start all timers.");

  if (spoofScreenRequestPending) {
    spoofScreenRequestPending = false;
    sendSpoofScreen();
  }
  if (spoofStringRequestPending) {
    spoofStringRequestPending = false;
    sendSpoofString();
  }
}

// -----------------------------------------------------------------------------
// Start button (debounced, fires once per press). Starts out assuming the
// button is held, so a press only counts after a release has been seen; a
// stuck-low or miswired pin can never start the timers on its own.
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

static void handleButtonPress() {
  switch (chainState) {
    case CHAIN_READY:
      startAllTimers("button");
      break;

    case CHAIN_RUNNING:
      stopAllTimers("button");
      break;

    case CHAIN_COLLECTING:
      break;  // ignore presses until the combined string has been printed
  }
}

// -----------------------------------------------------------------------------
// Arduino setup/loop
// -----------------------------------------------------------------------------
static void setupSpoofServer() {
  NimBLEServer *server = NimBLEDevice::createServer();
  server->setCallbacks(new SpoofServerCallbacks());
  server->advertiseOnDisconnect(true);

  NimBLEService *service = server->createService(serviceUUID);
  NimBLECharacteristic *writeChar = service->createCharacteristic(
      writeCharUUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  writeChar->setCallbacks(new SpoofWriteCallbacks());
  spoofNotifyChar = service->createCharacteristic(notifyCharUUID, NIMBLE_PROPERTY::NOTIFY);
  server->start();

  // The name and the 128-bit service UUID do not both fit in one 31-byte
  // advertisement. The UUID goes in the advertisement itself, because apps
  // that scan filtered by service UUID may only check that packet; the name
  // goes in the scan response. This is the layout the original AMG proxy
  // (Board 1) used, which PractiScore discovered and connected to.
  NimBLEAdvertisementData advertisement;
  advertisement.setFlags(BLE_HS_ADV_F_DISC_GEN);
  advertisement.addServiceUUID(serviceUUID);
  NimBLEAdvertisementData scanResponse;
  scanResponse.setName(SPOOF_TIMER_NAME);

  NimBLEAdvertising *advertising = NimBLEDevice::getAdvertising();
  advertising->setAdvertisementData(advertisement);
  advertising->setScanResponseData(scanResponse);
  if (advertising->start()) {
    Serial.printf("[Spoof] Advertising as \"%s\".\n", SPOOF_TIMER_NAME);
  } else {
    Serial.println("[Spoof] Advertising failed to start.");
  }
}

void setup() {
  Serial.begin(115200);
  delay(400);

  Serial.println();
  Serial.println("=== BOOT: timer_chain_esp32_timerspoof ===");
  Serial.printf("Build: %s %s  (BLE connections: %d)\n", __DATE__, __TIME__,
                CONFIG_BT_NIMBLE_MAX_CONNECTIONS);

  pinMode(START_BUTTON_PIN, INPUT_PULLUP);
  pinMode(CONNECTED_LED_PIN, OUTPUT);
  setConnectedLed(false);

  packetQueue = xQueueCreate(64, sizeof(packet_t));
  spoofCommandQueue = xQueueCreate(8, sizeof(spoof_command_t));
  if (packetQueue == nullptr || spoofCommandQueue == nullptr) {
    Serial.println("[Boot] FATAL: queue allocation failed.");
    while (true) delay(1000);
  }

  // The device name is also what the 3rd party reads from the GAP service.
  if (!NimBLEDevice::init(SPOOF_TIMER_NAME)) {
    Serial.println("[Boot] FATAL: BLE init failed.");
    while (true) delay(1000);
  }

  NimBLEScan *scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&scanCallbacks, false);
  scan->setActiveScan(true);

  for (size_t i = 0; i < TIMER_COUNT; ++i) {
    slots[i].client = NimBLEDevice::createClient();
    slots[i].client->setClientCallbacks(new SlotClientCallbacks(i), true);
  }

  setupSpoofServer();
}

void loop() {
  packet_t packet;
  while (xQueueReceive(packetQueue, &packet, 0) == pdTRUE) handlePacket(packet);

  spoof_command_t command;
  while (xQueueReceive(spoofCommandQueue, &command, 0) == pdTRUE) handleSpoofCommand(command);

  serviceCollection(millis());

  if (!allConnected()) {
    setConnectedLed(false);

    // Connect everything the scan has found so far, then scan for what is left.
    bool anyFound = false;
    for (size_t i = 0; i < TIMER_COUNT; ++i) {
      if (!slots[i].connected && slots[i].haveFound) anyFound = true;
    }

    if (anyFound) {
      NimBLEScan *scan = NimBLEDevice::getScan();
      if (scan->isScanning()) scan->stop();

      for (size_t i = 0; i < TIMER_COUNT; ++i) {
        TimerSlot &slot = slots[i];
        if (slot.connected || !slot.haveFound) continue;

        if (!connectSlot(i)) delay(1000);
        slot.haveFound = false;
      }

      if (allConnected()) {
        Serial.println("[Chain] All timers connected. Press the button to start all timers.");
      }
    } else {
      scanForTimers();
      delay(50);
    }
    return;
  }

  setConnectedLed(true);

  if (startButtonPressed()) handleButtonPress();

  delay(5);
}
