// BLE bridge for Zwift on Apple TV.
//
// Shows the Apple TV ONE trainer ("BLE Bridge", FTMS + Heart Rate) built from
// up to four sensors, one per attribute (see config.h):
//   resistance  Zwift's control-point writes go to this trainer unchanged
//   power       from a power meter (Cycling Power) or a trainer (FTMS)
//   cadence     from crank data (Cycling Power) or a trainer (FTMS)
//   hr          from a heart rate strap
// Zwift reads power and cadence from FTMS "Indoor Bike Data", so the bridge
// sends its own Indoor Bike Data twice a second, filled from those sources.
//
// Zwift's own trainer service (virtual shifting, 00000001-19CA-...) is relayed
// byte for byte between Zwift and the resistance trainer.
//
// Reliability: sensors are rescanned and reconnected whenever they drop out,
// the Apple TV can always reconnect, a watchdog reboots a stuck bridge, and
// the trainer gets "request control" + Zwift's last command after every
// reconnect.
//
// Design notes (relevant when changing this code):
// - Zwift on Apple TV ignored a Cycling Power service on a device that also
//   offers FTMS; it took power/cadence only from FTMS Indoor Bike Data. That
//   is why the bridge builds its own Indoor Bike Data instead of relaying CPS.
// - Zwift only offers virtual shifting if the trainer advertises Zwift's
//   128-bit service UUID and exposes that service. Without it, Zwift only
//   sends plain FTMS gradients and the Click does nothing.
// - Zwift doesn't resend "request control" or its shifting handshake when the
//   trainer behind the bridge reconnects, so the bridge replays them.
// - NimBLE doesn't restart advertising after a disconnect unless told to.
// - The Zwift Click itself is not relayed: it pairs with the Apple TV directly
//   (its own handshake is meant for Zwift, and the Apple TV has a slot for it).
// - Opening the serial port resets the common ESP32 dev boards (auto-reset
//   circuit), so a serial monitor restarts the bridge.

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <esp_task_wdt.h>
#include "config.h"

static const int WATCHDOG_SECONDS = 30;   // main loop stuck this long -> reboot
static const uint32_t STALE_MS = 3000;    // a value older than this counts as 0 / absent
static const uint32_t BIKE_DATA_MS = 500; // how often the bridge sends Indoor Bike Data
static const int LED_PIN = 2;             // on-board LED of most ESP32 dev boards

// ----------------------------------------------------------------- UUIDs
static const uint16_t FTMS = 0x1826, CPS = 0x1818, HRS = 0x180D;
static const uint16_t FTMS_FEATURE = 0x2ACC, FTMS_BIKE_DATA = 0x2AD2, FTMS_TRAINING_STATUS = 0x2AD3,
                      FTMS_RESISTANCE_RANGE = 0x2AD6, FTMS_POWER_RANGE = 0x2AD8,
                      FTMS_CONTROL_POINT = 0x2AD9, FTMS_STATUS = 0x2ADA;
static const uint16_t CPS_MEASUREMENT = 0x2A63;
static const uint16_t HR_MEASUREMENT = 0x2A37, HR_LOCATION = 0x2A38;
// Zwift's own trainer service (virtual shifting), relayed byte for byte
static const char* ZWIFT_SVC     = "00000001-19CA-4651-86E5-FA29DCDD09D1";
static const char* ZWIFT_ASYNC   = "00000002-19CA-4651-86E5-FA29DCDD09D1";  // notify
static const char* ZWIFT_SYNC_RX = "00000003-19CA-4651-86E5-FA29DCDD09D1";  // write without response
static const char* ZWIFT_SYNC_TX = "00000004-19CA-4651-86E5-FA29DCDD09D1";  // indicate

// ----------------------------------------------------------------- attributes and links
enum Attr { RESISTANCE, POWER, CADENCE, HR, ATTR_COUNT };
static const char* ATTR_LABEL[ATTR_COUNT] = {"resistance", "power", "cadence", "hr"};
static const char* ATTR_NAME[ATTR_COUNT]  = {RESISTANCE_NAME, POWER_NAME, CADENCE_NAME, HR_NAME};

// One link = one sensor connection. Attributes with the same name share a link.
struct Link {
  const char* name;
  bool serves[ATTR_COUNT];
  NimBLEClient* client;
  NimBLEAddress addr;
  volatile bool pending, up;
  volatile uint32_t packets;
  bool hasCps, cpsCrank;  // power/cadence come from CPS when the sensor has it
  // latest values and when they arrived (millis)
  volatile int16_t power;     volatile uint32_t powerAt;
  volatile uint16_t cadence2; volatile uint32_t cadenceAt;  // 0.5 rpm units, as in FTMS
  volatile uint16_t speed;    volatile uint32_t speedAt;    // 0.01 km/h, as in FTMS
  volatile uint8_t hr;        volatile uint32_t hrAt;
  // crank counter state (CPS)
  bool haveCrank; uint16_t lastRevs, lastEvent;
};
static Link links[ATTR_COUNT];
static int nLinks = 0;
static Link* linkOf[ATTR_COUNT];

static bool fresh(uint32_t at) { return at && millis() - at < STALE_MS; }

// ----------------------------------------------------------------- bridge characteristics
static NimBLECharacteristic *outFeature, *outBikeData, *outTrainingStatus, *outResistanceRange,
                            *outPowerRange, *outControlPoint, *outStatus, *outHr, *outHrLocation,
                            *outZwiftAsync, *outZwiftSyncRx, *outZwiftSyncTx;
static bool advertising = false;

// ----------------------------------------------------------------- control point state
// A trainer on a fresh connection only accepts commands after "request control"
// (opcode 0x00), and Zwift doesn't send it again after a drop-out. So the bridge
// sends 0x00 + Zwift's last command whenever the trainer (re)connects, and
// repeats a command once if the trainer answers "control not permitted" (80 xx 05).
// Zwift's last command sits in RTC memory, which survives a watchdog reboot.
enum Target : uint8_t { TO_FTMS_CP, TO_ZWIFT_SYNC_RX };
struct CpWrite { uint8_t target; uint8_t len; uint8_t data[64]; };
static QueueHandle_t cpQueue;
static const uint8_t REQUEST_CONTROL = 0x00;
static const uint32_t RTC_MAGIC = 0x5A574654;
RTC_NOINIT_ATTR static CpWrite lastCommand;
RTC_NOINIT_ATTR static uint32_t lastCommandMagic;
static NimBLERemoteCharacteristic* volatile trainerCp = nullptr;
static NimBLERemoteCharacteristic* volatile trainerSyncRx = nullptr;
// Zwift's "RideOn" handshake on its own service: replayed when the trainer reconnects
static CpWrite rideOn = {0};
// Zwift's last message of each kind (as seen on the wire: "3F 08 01 ..." carries the
// gear, "3F 08 00 ..." the road), replayed after RideOn so the trainer is back in your gear.
static CpWrite lastShift[2] = {{0}, {0}};
static volatile uint32_t swallowSyncTxUntil = 0;  // trainer replies to the replay don't go to Zwift
static CpWrite lastSent = {0};
static volatile int swallowReplies = 0;
static volatile bool retryPending = false;
static bool retried = false;

// Devices whose name matched but that lack the needed service are skipped from then on.
static NimBLEAddress ignored[8];
static int nIgnored = 0;
static bool isIgnored(const NimBLEAddress& a) {
  for (int i = 0; i < nIgnored; i++) if (ignored[i] == a) return true;
  return false;
}

// ----------------------------------------------------------------- helpers
static bool nameMatches(const std::string& name, const char* want) {
  if (!want || !*want || name.empty()) return false;
  String n(name.c_str()), w(want);
  n.toLowerCase(); w.toLowerCase();
  return n.indexOf(w) >= 0;
}
static void hexdump(const char* tag, const uint8_t* d, size_t n) {
  Serial.printf("%s", tag);
  for (size_t i = 0; i < n; i++) Serial.printf(" %02X", d[i]);
  Serial.println();
}
static uint16_t u16(const uint8_t* d) { return d[0] | (d[1] << 8); }

// ----------------------------------------------------------------- parsing sensor data
// FTMS Indoor Bike Data: flags, then fields in bit order (FTMS spec 4.9.1)
static void parseBikeData(Link* L, const uint8_t* d, size_t n) {
  if (n < 2) return;
  uint16_t f = u16(d); size_t i = 2; uint32_t now = millis();
  if (!(f & 0x0001)) { if (i + 2 > n) return; L->speed = u16(d + i); L->speedAt = now; i += 2; }
  if (f & 0x0002) i += 2;                              // average speed
  if (f & 0x0004) { if (i + 2 > n) return;
    if (!L->cpsCrank) { L->cadence2 = u16(d + i); L->cadenceAt = now; } i += 2; }
  if (f & 0x0008) i += 2;                              // average cadence
  if (f & 0x0010) i += 3;                              // total distance
  if (f & 0x0020) i += 2;                              // resistance level
  if (f & 0x0040) { if (i + 2 > n) return;
    if (!L->hasCps) { L->power = (int16_t)u16(d + i); L->powerAt = now; } i += 2; }
}

// Cycling Power Measurement: flags, power, then optional fields; crank data at flag bit 5
static void parseCps(Link* L, const uint8_t* d, size_t n) {
  if (n < 4) return;
  uint16_t f = u16(d); uint32_t now = millis();
  L->power = (int16_t)u16(d + 2); L->powerAt = now;
  size_t i = 4;
  if (f & 0x0001) i += 1;  // pedal power balance
  if (f & 0x0004) i += 2;  // accumulated torque
  if (f & 0x0010) i += 6;  // wheel revolutions
  if (!(f & 0x0020) || i + 4 > n) return;
  L->cpsCrank = true;
  uint16_t revs = u16(d + i), event = u16(d + i + 2);  // event time in 1/1024 s
  if (L->haveCrank) {
    uint16_t dRevs = revs - L->lastRevs, dTime = event - L->lastEvent;  // wrap-safe
    if (dRevs > 0 && dRevs < 20 && dTime > 0) {
      // rpm = revs / minutes; FTMS wants 0.5 rpm units -> *2
      L->cadence2 = (uint32_t)dRevs * 60 * 1024 * 2 / dTime;
      L->cadenceAt = now;
    }
    // no new crank event: cadenceAt isn't refreshed, so cadence falls to 0 after STALE_MS
  }
  L->haveCrank = true; L->lastRevs = revs; L->lastEvent = event;
}

static void parseHr(Link* L, const uint8_t* d, size_t n) {
  if (n < 2) return;
  uint16_t bpm = (d[0] & 0x01) ? (n >= 3 ? u16(d + 1) : 0) : d[1];
  L->hr = bpm > 255 ? 255 : bpm; L->hrAt = millis();
}

// ----------------------------------------------------------------- building Indoor Bike Data
static void sendBikeData() {
  Link *R = linkOf[RESISTANCE], *P = linkOf[POWER], *C = linkOf[CADENCE], *H = linkOf[HR];
  uint16_t speed = fresh(R->speedAt) ? R->speed : 0;
  uint16_t cad = fresh(C->cadenceAt) ? C->cadence2 : 0;
  int16_t pwr = fresh(P->powerAt) ? P->power : 0;
  bool haveHr = fresh(H->hrAt);
  uint16_t flags = 0x0004 | 0x0040 | (haveHr ? 0x0200 : 0);  // speed (bit0=0), cadence, power, [hr]
  uint8_t b[10]; size_t i = 0;
  b[i++] = flags & 0xFF; b[i++] = flags >> 8;
  b[i++] = speed & 0xFF; b[i++] = speed >> 8;
  b[i++] = cad & 0xFF;   b[i++] = cad >> 8;
  b[i++] = pwr & 0xFF;   b[i++] = (uint16_t)pwr >> 8;
  if (haveHr) b[i++] = H->hr;
  outBikeData->setValue(b, i);
  outBikeData->notify();
}

// ----------------------------------------------------------------- scanning
class ScanCb : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    std::string name = dev->getName();
    if (name.empty() || isIgnored(dev->getAddress())) return;
    for (int k = 0; k < nLinks; k++) {
      Link& L = links[k];
      if (!L.up && !L.pending && nameMatches(name, L.name)) {
        Serial.printf("[scan] \"%s\" = \"%s\" %s\n", L.name, name.c_str(), dev->getAddress().toString().c_str());
        L.addr = dev->getAddress();
        L.pending = true;
        return;
      }
    }
    static std::string seen[24]; static int nSeen = 0;  // list each new name once
    for (int i = 0; i < nSeen; i++) if (seen[i] == name) return;
    if (nSeen < 24) seen[nSeen++] = name;
    Serial.printf("[scan] seen \"%s\" (rssi %d)\n", name.c_str(), dev->getRSSI());
  }
};
static ScanCb scanCb;

// ----------------------------------------------------------------- sensor connections
class LinkCb : public NimBLEClientCallbacks {
 public:
  explicit LinkCb(Link* l) : L(l) {}
  void onDisconnect(NimBLEClient*, int reason) override {
    L->up = false;
    if (L->serves[RESISTANCE]) { trainerCp = nullptr; trainerSyncRx = nullptr; }
    Serial.printf("[%s] disconnected (reason %d)\n", L->name, reason);
  }
 private:
  Link* L;
};

static NimBLERemoteCharacteristic* remoteChar(NimBLEClient* c, uint16_t svc, uint16_t chr) {
  NimBLERemoteService* s = c->getService(NimBLEUUID(svc));
  return s ? s->getCharacteristic(NimBLEUUID(chr)) : nullptr;
}
static void copyRead(NimBLERemoteCharacteristic* rc, NimBLECharacteristic* local) {
  if (!rc || !rc->canRead()) return;
  NimBLEAttValue v = rc->readValue();
  local->setValue(v.data(), v.length());
}
static void forward(NimBLERemoteCharacteristic* rc, NimBLECharacteristic* local) {  // notifications, unchanged
  if (!rc) return;
  rc->subscribe(rc->canNotify(), [local](NimBLERemoteCharacteristic*, uint8_t* d, size_t n, bool) {
    local->setValue(d, n); local->notify();
  });
}

static bool reject(Link* L, const char* why) {
  Serial.printf("[%s] %s: wrong device, ignoring %s from now on\n", L->name, why, L->addr.toString().c_str());
  if (nIgnored < 8) ignored[nIgnored++] = L->addr;
  L->client->disconnect();
  return false;
}

static bool setupLink(Link* L) {
  NimBLEClient* c = L->client;
  bool needFtmsData = L->serves[RESISTANCE];
  L->hasCps = L->cpsCrank = L->haveCrank = false;

  // power / cadence: Cycling Power if the sensor has it, otherwise FTMS bike data
  if (L->serves[POWER] || L->serves[CADENCE]) {
    NimBLERemoteCharacteristic* cps = remoteChar(c, CPS, CPS_MEASUREMENT);
    if (cps) {
      L->hasCps = true;
      cps->subscribe(true, [L](NimBLERemoteCharacteristic*, uint8_t* d, size_t n, bool) { L->packets++; parseCps(L, d, n); });
    } else if (remoteChar(c, FTMS, FTMS_BIKE_DATA)) {
      needFtmsData = true;
    } else return reject(L, "no power service");
  }

  if (needFtmsData) {  // FTMS bike data: speed, and power/cadence if no CPS
    NimBLERemoteCharacteristic* bd = remoteChar(c, FTMS, FTMS_BIKE_DATA);
    if (!bd) return reject(L, "no FTMS");
    bd->subscribe(true, [L](NimBLERemoteCharacteristic*, uint8_t* d, size_t n, bool) { L->packets++; parseBikeData(L, d, n); });
  }

  if (L->serves[RESISTANCE]) {  // FTMS control: mirrored unchanged
    NimBLERemoteCharacteristic* cp = remoteChar(c, FTMS, FTMS_CONTROL_POINT);
    if (!cp) return reject(L, "no FTMS control point");
    NimBLERemoteCharacteristic* feat = remoteChar(c, FTMS, FTMS_FEATURE);
    if (feat) {
      NimBLEAttValue v = feat->readValue();
      uint8_t f[8] = {0};
      memcpy(f, v.data(), min<size_t>(v.length(), 8));
      // the bridge's bike data always has cadence (bit 1), power (bit 14) and heart rate (bit 10)
      uint32_t machine = f[0] | f[1] << 8 | f[2] << 16 | (uint32_t)f[3] << 24;
      machine |= (1u << 1) | (1u << 10) | (1u << 14);
      f[0] = machine; f[1] = machine >> 8; f[2] = machine >> 16; f[3] = machine >> 24;
      outFeature->setValue(f, 8);
    }
    copyRead(remoteChar(c, FTMS, FTMS_RESISTANCE_RANGE), outResistanceRange);
    copyRead(remoteChar(c, FTMS, FTMS_POWER_RANGE), outPowerRange);
    NimBLERemoteCharacteristic* ts = remoteChar(c, FTMS, FTMS_TRAINING_STATUS);
    copyRead(ts, outTrainingStatus);
    if (ts && ts->canNotify()) forward(ts, outTrainingStatus);
    forward(remoteChar(c, FTMS, FTMS_STATUS), outStatus);

    cp->subscribe(false, [](NimBLERemoteCharacteristic*, uint8_t* d, size_t n, bool) {
      if (swallowReplies > 0) { swallowReplies--; hexdump("[resistance] cp reply (bridge's own write):", d, n); return; }
      if (n >= 3 && d[0] == 0x80 && d[2] == 0x05 && !retried) {
        hexdump("[resistance] cp reply: not in control, retrying:", d, n);
        retryPending = true;
        return;
      }
      hexdump("[resistance] cp reply:", d, n);
      outControlPoint->setValue(d, n); outControlPoint->notify();
    });

    Serial.printf("[%s] request control\n", L->name);
    swallowReplies++;
    cp->writeValue(&REQUEST_CONTROL, 1, true);
    if (lastCommandMagic == RTC_MAGIC && lastCommand.len > 0 && lastCommand.len <= sizeof(lastCommand.data)) {
      hexdump("[resistance] resend Zwift's last command:", lastCommand.data, lastCommand.len);
      swallowReplies++;
      cp->writeValue(lastCommand.data, lastCommand.len, true);
    }
    trainerCp = cp;

    // Zwift's own service (virtual shifting): relayed unchanged in both directions
    NimBLERemoteService* zs = c->getService(NimBLEUUID(ZWIFT_SVC));
    if (zs) {
      NimBLERemoteCharacteristic* async = zs->getCharacteristic(NimBLEUUID(ZWIFT_ASYNC));
      NimBLERemoteCharacteristic* tx = zs->getCharacteristic(NimBLEUUID(ZWIFT_SYNC_TX));
      NimBLERemoteCharacteristic* rx = zs->getCharacteristic(NimBLEUUID(ZWIFT_SYNC_RX));
      forward(async, outZwiftAsync);
      if (tx) tx->subscribe(false, [](NimBLERemoteCharacteristic*, uint8_t* d, size_t n, bool) {
        if (millis() < swallowSyncTxUntil) { hexdump("[shift] trainer reply (bridge's replay):", d, n); return; }
        hexdump("[shift] trainer:", d, n);
        outZwiftSyncTx->setValue(d, n); outZwiftSyncTx->notify();
      });
      if (rx && rideOn.len) {
        swallowSyncTxUntil = millis() + 1000;
        hexdump("[shift] replay handshake:", rideOn.data, rideOn.len);
        rx->writeValue(rideOn.data, rideOn.len, false);
        for (CpWrite& m : lastShift) if (m.len) {
          hexdump("[shift] replay:", m.data, m.len);
          rx->writeValue(m.data, m.len, false);
        }
      }
      trainerSyncRx = rx;
      Serial.printf("[%s] Zwift shifting service relayed\n", L->name);
    }
  }

  if (L->serves[HR]) {  // heart rate: forwarded unchanged, and read for the bike data
    NimBLERemoteCharacteristic* hrm = remoteChar(c, HRS, HR_MEASUREMENT);
    if (!hrm) return reject(L, "no heart rate service");
    copyRead(remoteChar(c, HRS, HR_LOCATION), outHrLocation);
    hrm->subscribe(true, [L](NimBLERemoteCharacteristic*, uint8_t* d, size_t n, bool) {
      L->packets++; parseHr(L, d, n);
      outHr->setValue(d, n); outHr->notify();
    });
  }
  return true;
}

static void connectLink(Link* L) {
  Serial.printf("[%s] connecting...\n", L->name);
  esp_task_wdt_reset();
  if (!L->client->connect(L->addr)) { Serial.printf("[%s] connect failed\n", L->name); return; }
  esp_task_wdt_reset();
  if (!setupLink(L)) return;
  L->up = L->client->isConnected();  // it may have dropped out again during setup
  if (L->up) {
    Serial.printf("[%s] ready, provides:", L->name);
    for (int a = 0; a < ATTR_COUNT; a++) if (L->serves[a]) Serial.printf(" %s", ATTR_LABEL[a]);
    Serial.printf("%s\n", L->hasCps ? " (power/cadence via Cycling Power)" : "");
  }
}

// ----------------------------------------------------------------- bridge side
class CpCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* chr, NimBLEConnInfo&) override {
    NimBLEAttValue v = chr->getValue();
    CpWrite w; w.target = target; w.len = min<size_t>(v.length(), sizeof(w.data));
    memcpy(w.data, v.data(), w.len);
    xQueueSend(cpQueue, &w, 0);  // written to the trainer in loop()
  }
 public:
  explicit CpCb(Target t) : target(t) {}
 private:
  Target target;
};
static CpCb cpCb(TO_FTMS_CP), syncRxCb(TO_ZWIFT_SYNC_RX);

class ServerCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer*, NimBLEConnInfo& ci) override {
    Serial.printf("[zwift] connected %s\n", ci.getAddress().toString().c_str());
  }
  void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int reason) override {
    Serial.printf("[zwift] disconnected (reason %d), advertising again\n", reason);
  }
};
static ServerCb serverCb;

static void buildServer() {
  using P = NIMBLE_PROPERTY;
  NimBLEServer* server = NimBLEDevice::createServer();
  server->setCallbacks(&serverCb);
  server->advertiseOnDisconnect(true);  // Apple TV / Zwift can always reconnect

  NimBLEService* ftms = server->createService(NimBLEUUID(FTMS));
  outFeature         = ftms->createCharacteristic(NimBLEUUID(FTMS_FEATURE), P::READ);
  outBikeData        = ftms->createCharacteristic(NimBLEUUID(FTMS_BIKE_DATA), P::NOTIFY);
  outTrainingStatus  = ftms->createCharacteristic(NimBLEUUID(FTMS_TRAINING_STATUS), P::READ | P::NOTIFY);
  outResistanceRange = ftms->createCharacteristic(NimBLEUUID(FTMS_RESISTANCE_RANGE), P::READ);
  outPowerRange      = ftms->createCharacteristic(NimBLEUUID(FTMS_POWER_RANGE), P::READ);
  outStatus          = ftms->createCharacteristic(NimBLEUUID(FTMS_STATUS), P::NOTIFY);
  outControlPoint    = ftms->createCharacteristic(NimBLEUUID(FTMS_CONTROL_POINT), P::WRITE | P::INDICATE);
  outControlPoint->setCallbacks(&cpCb);
  ftms->start();

  NimBLEService* hrs = server->createService(NimBLEUUID(HRS));
  outHr         = hrs->createCharacteristic(NimBLEUUID(HR_MEASUREMENT), P::NOTIFY);
  outHrLocation = hrs->createCharacteristic(NimBLEUUID(HR_LOCATION), P::READ);
  hrs->start();

  NimBLEService* zs = server->createService(NimBLEUUID(ZWIFT_SVC));
  outZwiftAsync  = zs->createCharacteristic(NimBLEUUID(ZWIFT_ASYNC), P::NOTIFY);
  outZwiftSyncRx = zs->createCharacteristic(NimBLEUUID(ZWIFT_SYNC_RX), P::WRITE_NR);
  outZwiftSyncTx = zs->createCharacteristic(NimBLEUUID(ZWIFT_SYNC_TX), P::INDICATE);
  outZwiftSyncRx->setCallbacks(&syncRxCb);
  zs->start();
  server->start();
}

static void startAdvertising() {
  NimBLEAdvertisementData adv, rsp;
  adv.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  adv.addServiceUUID(NimBLEUUID(FTMS));
  adv.addServiceUUID(NimBLEUUID(HRS));
  adv.addServiceUUID(NimBLEUUID(ZWIFT_SVC));  // like the KICKR: tells Zwift it can do virtual shifting
  const uint8_t ftmsData[] = {0x01, 0x20, 0x00};  // FTMS: machine available, indoor bike
  rsp.setName(BRIDGE_NAME);
  rsp.setServiceData(NimBLEUUID(FTMS), ftmsData, sizeof(ftmsData));
  NimBLEAdvertising* a = NimBLEDevice::getAdvertising();
  a->setAdvertisementData(adv);
  a->setScanResponseData(rsp);
  a->enableScanResponse(true);
  a->start();
  advertising = true;
  Serial.printf("[zwift] advertising as \"%s\"\n", BRIDGE_NAME);
}

// ----------------------------------------------------------------- main
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== BLE bridge ===");

  for (int a = 0; a < ATTR_COUNT; a++) {  // one link per distinct name
    Link* L = nullptr;
    for (int k = 0; k < nLinks; k++) if (String(links[k].name).equalsIgnoreCase(ATTR_NAME[a])) L = &links[k];
    if (!L) { L = &links[nLinks++]; L->name = ATTR_NAME[a]; }
    L->serves[a] = true;
    linkOf[a] = L;
    Serial.printf("  %-10s <- name contains \"%s\"\n", ATTR_LABEL[a], ATTR_NAME[a]);
  }

  pinMode(LED_PIN, OUTPUT);
  esp_task_wdt_init(WATCHDOG_SECONDS, true);  // true = reboot when it fires
  esp_task_wdt_add(NULL);
  cpQueue = xQueueCreate(8, sizeof(CpWrite));
  NimBLEDevice::init(BRIDGE_NAME);
  NimBLEDevice::setPower(9);  // dBm, max for ESP32
  NimBLEDevice::setMTU(247);  // Zwift's shifting messages can be longer than 20 bytes
  buildServer();

  for (int k = 0; k < nLinks; k++) {
    Link* L = &links[k];
    L->client = NimBLEDevice::createClient();
    L->client->setClientCallbacks(new LinkCb(L), false);
    L->client->setConnectTimeout(5000);
    L->client->setConnectionParams(24, 40, 0, 600);  // 30-50 ms interval, lost after 6 s silence
  }

  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&scanCb, false);
  scan->setActiveScan(true);  // many sensors send their name in the scan response
  scan->setInterval(100);
  scan->setWindow(60);
  scan->start(0, false, true);
}

void loop() {
  esp_task_wdt_reset();
  NimBLEScan* scan = NimBLEDevice::getScan();

  // 0. a link that died without a disconnect event counts as missing too
  for (int k = 0; k < nLinks; k++)
    if (links[k].up && !links[k].client->isConnected()) {
      Serial.printf("[%s] link lost\n", links[k].name);
      links[k].up = false;
      if (links[k].serves[RESISTANCE]) { trainerCp = nullptr; trainerSyncRx = nullptr; }
    }

  // 1. connect to any sensor the scanner has found
  for (int k = 0; k < nLinks; k++) {
    if (!links[k].pending) continue;
    scan->stop();
    connectLink(&links[k]);
    links[k].pending = false;
  }

  // 2. advertise to Zwift once the trainer is up (Zwift reads its FTMS features on connect)
  if (!advertising && linkOf[RESISTANCE]->up) startAdvertising();

  // 3. keep scanning while any sensor is missing
  bool missing = false;
  for (int k = 0; k < nLinks; k++) missing |= !links[k].up;
  if (missing && !scan->isScanning()) scan->start(0, false, true);
  if (!missing && scan->isScanning()) scan->stop();

  // 4. pass Zwift's control-point writes on to the trainer, unchanged
  CpWrite w;
  while (xQueueReceive(cpQueue, &w, 0) == pdTRUE) {
    if (w.target == TO_ZWIFT_SYNC_RX) {
      hexdump("[shift] zwift:", w.data, w.len);
      if (w.len >= 6 && memcmp(w.data, "RideOn", 6) == 0) rideOn = w;
      if (w.len >= 3 && w.data[0] == 0x3F && w.data[1] == 0x08 && w.data[2] <= 1) lastShift[w.data[2]] = w;
      NimBLERemoteCharacteristic* rx = trainerSyncRx;
      if (rx) rx->writeValue(w.data, w.len, false);
      else Serial.println("[shift] trainer not connected, write dropped");
      continue;
    }
    hexdump("[zwift] cp write:", w.data, w.len);
    if (w.len && w.data[0] != REQUEST_CONTROL) { lastCommand = w; lastCommandMagic = RTC_MAGIC; }
    NimBLERemoteCharacteristic* cp = trainerCp;
    if (cp) { lastSent = w; retried = false; cp->writeValue(w.data, w.len, true); }
    else Serial.println("[resistance] not connected, write dropped (resent on reconnect)");
  }

  // 4b. trainer said "not in control": take control and send the same bytes again, once
  if (retryPending) {
    retryPending = false;
    retried = true;
    NimBLERemoteCharacteristic* cp = trainerCp;
    if (cp && lastSent.len) {
      swallowReplies++;
      cp->writeValue(&REQUEST_CONTROL, 1, true);
      hexdump("[resistance] retry:", lastSent.data, lastSent.len);
      cp->writeValue(lastSent.data, lastSent.len, true);
    }
  }

  // 5. the bridge's own Indoor Bike Data
  static uint32_t lastBikeData = 0;
  if (advertising && millis() - lastBikeData >= BIKE_DATA_MS) {
    lastBikeData = millis();
    sendBikeData();
  }

  // 6. status LED: solid = all sensors + Zwift connected; otherwise one blink per
  //    connected sensor every 2 s; off = nothing connected
  {
    int up = 0;
    for (int k = 0; k < nLinks; k++) up += links[k].up;
    bool zwift = NimBLEDevice::getServer()->getConnectedCount() > 0;
    uint32_t t = millis() % 2000;
    bool on = (up == nLinks && zwift) || (t < (uint32_t)up * 300 && t % 300 < 150);
    digitalWrite(LED_PIN, on);
  }

  // 7. status line every 10 s
  static uint32_t lastStatus = 0;
  if (millis() - lastStatus > 10000) {
    lastStatus = millis();
    Link *P = linkOf[POWER], *C = linkOf[CADENCE], *H = linkOf[HR];
    Serial.printf("[status] zwift %s | %d W  %.1f rpm  %d bpm",
                  NimBLEDevice::getServer()->getConnectedCount() ? "on" : "off",
                  fresh(P->powerAt) ? P->power : 0, fresh(C->cadenceAt) ? C->cadence2 / 2.0 : 0.0,
                  fresh(H->hrAt) ? H->hr : 0);
    for (int k = 0; k < nLinks; k++) {
      Serial.printf(" | %s %s %u", links[k].name, links[k].up ? "on" : "off", links[k].packets);
      links[k].packets = 0;
    }
    Serial.println();
  }

  delay(10);
}
