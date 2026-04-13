/*
 * Heltec WiFi LoRa 32 V4 — Persistent GPS + Button-triggered LoRaWAN uplink
 *
 * MODIFIED: Uses external GY-NEO6MV2 GPS module instead of built-in L76K GNSS.
 *   - GPS RX (ESP32 <- NEO6M TX): Pin 47
 *   - GPS TX (ESP32 -> NEO6M RX): Pin 48
 *   - Button moved to Pin 0 (PRG/BOOT button on Heltec V4)
 *   - Removed L76K power (VGNSS_CTRL) and reset (GNSS_RST_PIN) control
 *   - Removed GNSS_PPS_PIN (NEO-6M PPS not wired)
 *
 * ADDED: NeoPixel brightness reduced to 15% between sunset and sunrise.
 *   - Uses the "Sunset" library (buelowp/sunset) for solar calculations
 *   - Hardcoded to NYC coordinates (40.7128°N, 74.0060°W)
 *   - UTC offset of -5 (EST) / -4 (EDT) is determined automatically
 *     using a simple DST rule (second Sunday of March to first Sunday of Nov)
 *   - Sunrise/sunset recalculated once per minute from GPS UTC time
 *
 * ADDED: Differential-drive piezo buzzer on GPIO 48 + GPIO 33.
 *   - Sweet spot ~4 kHz. Uses ESP32 LEDC PWM channels 0 & 1 with
 *     inverted phase for differential drive (doubles effective voltage).
 *   - Success tone: ascending two-note chirp on confirmed uplink (green LED).
 *   - Error tone:   descending two-note tone when GPS fix is lost (dark LED).
 *   - Fix-regained tone: gentle ascending arpeggio when GPS fix returns
 *     (blue LED). Suppressed on first boot (no false alarm).
 *   - Long press (~800 ms) on the button toggles mute/unmute.
 *     Mute state is persisted in NVS and survives power loss.
 *   - Short press behavior is unchanged (snapshot + uplink).
 *
 * MODIFIED: Multi-fix queue replaces single pending fix.
 *   - Up to MAX_PENDING_FIXES (32) GPS snapshots can be queued.
 *   - Each button press enqueues a new fix; nothing is overwritten.
 *   - Fixes are uplinked FIFO (oldest first) once LoRaWAN is available.
 *   - A short delay (UPLINK_DRAIN_DELAY_MS) between consecutive uplinks
 *     respects duty cycle / fair access policy.
 *   - The entire queue is persisted to NVS as a single blob and survives
 *     power loss.
 *   - OLED shows queue depth (e.g. "Queue: 3 pending").
 *
 * MODIFIED: Simplified LoRaWAN uplink strategy.
 *   - No continuous join maintenance or LinkCheck probes.
 *   - When fixes are queued, the device attempts a join + uplink every
 *     UPLINK_RETRY_MS (15 s). Each attempt does a fresh join if needed.
 *   - Once the queue is drained, the device goes idle (no background traffic).
 *
 * MODIFIED: ISR-based button capture for responsiveness.
 *   - GPIO interrupt records press/release edges with timestamps into a
 *     small ring buffer, so presses during blocking LoRa TX/RX, join
 *     attempts, or piezo tones are never lost.
 *   - The main loop drains the buffer each iteration, applying the same
 *     debounce and short/long-press classification as before.
 *   - Multiple presses queued during a single blocking call are all
 *     processed on the next loop iteration.
 *
 * ADDED: NYC geofence.
 *   - A ~40-vertex polygon approximating the boundary of all five NYC
 *     boroughs (Manhattan, Brooklyn, Queens, Bronx, Staten Island).
 *   - Ray-casting point-in-polygon test determines if the current GPS
 *     position is inside NYC.
 *   - When outside NYC (but GPS fix is valid), behavior matches "no fix":
 *     button press flashes red and does nothing, NeoPixel stays dark.
 *   - OLED shows "GPS: outside NYC" when fix is valid but out of bounds.
 *
 * Behavior:
 * - GNSS stays on and is parsed continuously, always seeking/maintaining a fix.
 * - Idle LED:
 *     - Blue when GPS fix is fresh AND inside NYC
 *     - Dark when no fresh GPS fix OR outside NYC
 * - Button press:
 *     - No GPS fix or outside NYC: flash red 3 times, do nothing else
 *     - GPS fix present and inside NYC:
 *         - enqueue current GPS fix to queue + NVS
 *         - start orange pulse, attempt join+uplink every 15 s
 * - Long button press (~800 ms): toggle piezo mute/unmute (persisted to NVS)
 * - If uplink fails, keep retrying every 15 s until success.
 * - On success, show green for 3 seconds if queue is now empty, or brief
 *   green flash then back to orange pulse if more fixes remain.
 * - Pending unsent GPS fixes survive power loss and are retried after reboot.
 *
 * Wiring (GY-NEO6MV2 -> Heltec V4):
 *   NEO6M VCC -> 3.3V
 *   NEO6M GND -> GND
 *   NEO6M TX  -> GPIO 47 (ESP32 RX)
 *   NEO6M RX  -> GPIO 48 (ESP32 TX, optional)
 *
 * Wiring (Piezo buzzer):
 *   Piezo +  -> GPIO 48
 *   Piezo -  -> GPIO 33
 *   (Differential drive: two LEDC channels, 180° out of phase)
 *
 * Notes:
 * - BUTTON_PIN = 0 (PRG/BOOT button, since GPIO 47 is now GPS RX)
 * - NEOPIXEL_PIN = 45
 * - VextON() used so OLED powers up
 * - RX timeout is treated as FAILURE, not success
 *
 * Library dependency (add to platformio.ini or Arduino Library Manager):
 *   buelowp/Sunset @ ^1.1.7
 */

#include <RadioLib.h>
#include <Preferences.h>
#include <Wire.h>
#include "HT_SSD1306Wire.h"
#include "HT_TinyGPS++.h"
#include <Adafruit_NeoPixel.h>
#include <sunset.h>           // buelowp/Sunset library

// ═══════════════════════════════════════════════
// Pin definitions — Heltec WiFi LoRa 32 V4
// ═══════════════════════════════════════════════

// ── LoRa (SX1262) ───────────────────────────
#define LORA_NSS    8
#define LORA_SCK    9
#define LORA_MOSI   10
#define LORA_MISO   11
#define LORA_RST    12
#define LORA_BUSY   13
#define LORA_DIO1   14

// ── GC1109 RF front-end (V4 only) ──────────
#define FE_VFEM     7
#define FE_CSD      2
#define FE_CPS      46

// ── External GY-NEO6MV2 GPS ────────────────
#define GPS_RX_PIN   46  // ESP32 RX <- NEO6M TX
#define GPS_TX_PIN   4   // ESP32 TX -> NEO6M RX (optional)
#define GPS_BAUD     9600

// ── Piezo buzzer (differential drive) ───────
#define PIEZO_PIN_A    48
#define PIEZO_PIN_B    33

// ── Misc ────────────────────────────────────
#define STATUS_LED_PIN   35
#define BUTTON_PIN       47    // PRG/BOOT button (GPIO 47 now used for GPS)
#define NEOPIXEL_PIN     45
#define NUM_PIXELS       1

// ═══════════════════════════════════════════════
// NYC location for sunrise/sunset calculation
// ═══════════════════════════════════════════════
#define NYC_LAT        40.7128
#define NYC_LON       -74.0060

// Brightness multiplier applied between sunset and sunrise
#define NIGHT_BRIGHTNESS  0.15f
#define DAY_BRIGHTNESS    1.00f

// ═══════════════════════════════════════════════
// NYC geofence — simplified polygon (~40 vertices)
//
// Approximates the outline of all five boroughs:
//   Manhattan, Brooklyn, Queens, the Bronx, Staten Island.
// Vertices are listed counter-clockwise. Accuracy is within
// a few hundred meters — enough to reject NJ, Westchester,
// Nassau, and open water while accepting all of NYC.
// ═══════════════════════════════════════════════

// Forward declaration — needed because Arduino IDE auto-generates function
// prototypes and may reference GpsFix before its full definition below.
struct GpsFix;

struct GeoPoint {
  float lat;
  float lon;
};

// The polygon traces NYC's perimeter roughly:
static const GeoPoint nycPoly[] PROGMEM = {
  { 40.4932, -74.2587 },
  { 40.5600, -73.7700 },
  { 40.5842, -73.7577 },
  { 40.5930, -73.7470 },
  { 40.5938, -73.7377 },
  { 40.6037, -73.7379 },
  { 40.6128, -73.7458 },
  { 40.6127, -73.7639 },
  { 40.6272, -73.7601 },
  { 40.6354, -73.7392 },
  { 40.6465, -73.7409 },
  { 40.6517, -73.7246 },
  { 40.6653, -73.7274 },
  { 40.6800, -73.7250 },
  { 40.7119, -73.7266 },
  { 40.7225, -73.7302 },
  { 40.7276, -73.7070 },
  { 40.7396, -73.6991 },
  { 40.7525, -73.7011 },
  { 40.8039, -73.7838 },
  { 40.8716, -73.7476 },
  { 40.8953, -73.8395 },
  { 40.9038, -73.8412 },
  { 40.9092, -73.8530 },
  { 40.9011, -73.8604 },
  { 40.9161, -73.9133 },
  { 40.8063, -73.9778 },
  { 40.7496, -74.0173 },
  { 40.6931, -74.0317 },
  { 40.6510, -74.0825 },
  { 40.6421, -74.1447 },
  { 40.6457, -74.1855 },
  { 40.6296, -74.2044 },
  { 40.5926, -74.2048 },
  { 40.5576, -74.2168 },
  { 40.5542, -74.2480 },
  { 40.4932, -74.2587 },
};

static const int NYC_POLY_VERTICES = sizeof(nycPoly) / sizeof(nycPoly[0]) - 1;
// Last vertex duplicates first to close the polygon; vertex count for
// the ray-cast algorithm is the number of unique vertices.

// ── Ray-casting point-in-polygon test ───────
// Returns true if (lat, lon) is inside the NYC polygon.
// Uses the standard odd-crossing-number algorithm.
bool pointInNYC(float lat, float lon) {
  bool inside = false;

  for (int i = 0, j = NYC_POLY_VERTICES - 1; i < NYC_POLY_VERTICES; j = i++) {
    float yi = nycPoly[i].lat;
    float xi = nycPoly[i].lon;
    float yj = nycPoly[j].lat;
    float xj = nycPoly[j].lon;

    // Does a horizontal ray from (lon, lat) heading east cross this edge?
    if (((yi > lat) != (yj > lat)) &&
        (lon < (xj - xi) * (lat - yi) / (yj - yi) + xi)) {
      inside = !inside;
    }
  }

  return inside;
}

// ═══════════════════════════════════════════════
// TTN credentials (OTAA) — replace with yours
// ═══════════════════════════════════════════════
static const uint64_t appEui = 0x0000000000000000;
static const uint64_t devEui = 0x70B3D57ED0076883;

static const uint8_t appKey[] PROGMEM = {
  0x7A, 0x8A, 0x0B, 0x3D, 0xAA, 0xEF, 0x0A, 0x2F,
  0xF5, 0x58, 0x18, 0x3A, 0x6F, 0xD9, 0x56, 0x69
};

static const uint8_t nwkKey[] PROGMEM = {
  0x7A, 0x8A, 0x0B, 0x3D, 0xAA, 0xEF, 0x0A, 0x2F,
  0xF5, 0x58, 0x18, 0x3A, 0x6F, 0xD9, 0x56, 0x69
};

// ═══════════════════════════════════════════════
// Objects
// ═══════════════════════════════════════════════
SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);
LoRaWANNode node(&radio, &US915, 2);

Preferences store;
static SSD1306Wire display(0x3c, 500000, SDA_OLED, SCL_OLED, GEOMETRY_128_64, RST_OLED);
TinyGPSPlus gps;
HardwareSerial gpsSerial(1);
Adafruit_NeoPixel pixel(NUM_PIXELS, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);

SunSet sun;  // sunrise/sunset calculator

// RadioLib session persistence in RTC RAM
RTC_DATA_ATTR uint8_t LWsession[RADIOLIB_LORAWAN_SESSION_BUF_SIZE];

// ═══════════════════════════════════════════════
// Timing / config
// ═══════════════════════════════════════════════
#define OLED_REFRESH_MS            1000UL
#define HEARTBEAT_MS               5000UL
#define BUTTON_DEBOUNCE_MS         40UL
#define LONG_PRESS_MS              800UL    // hold duration for mute toggle

#define UPLINK_RETRY_MS            15000UL  // retry join+uplink every 15 s when queue has fixes
#define UPLINK_DRAIN_DELAY_MS      5000UL   // delay between consecutive queue drain uplinks

#define ORANGE_MIN_MS              2000UL
#define ORANGE_PULSE_PERIOD_MS     1200UL
#define GREEN_HOLD_MS              3000UL
#define GREEN_BRIEF_MS             800UL    // shorter green flash when more fixes remain
#define FADE_OUT_MS                1500UL
#define FLASH_INTERVAL_MS          180UL

#define SAVE_NONCES_EVERY_N        10
#define GPS_FIX_MAX_AGE_MS         5000UL

#define SUN_RECALC_INTERVAL_MS     60000UL   // recalculate sunrise/sunset once per minute

// ═══════════════════════════════════════════════
// Multi-fix queue
// ═══════════════════════════════════════════════
#define MAX_PENDING_FIXES  32

struct GpsFix {
  int32_t  latE6;
  int32_t  lonE6;
  uint8_t  hdp10;
  uint32_t epoch2000;
};

// Circular buffer for pending fixes
GpsFix   fixQueue[MAX_PENDING_FIXES];
uint8_t  fixQueueHead  = 0;   // index of oldest entry (next to send)
uint8_t  fixQueueCount = 0;   // number of valid entries in queue

bool queueHasFixes() {
  return fixQueueCount > 0;
}

bool queueIsFull() {
  return fixQueueCount >= MAX_PENDING_FIXES;
}

// Enqueue a new fix. If queue is full, the oldest fix is silently dropped.
void enqueueFix(const GpsFix& fix) {
  uint8_t tail = (fixQueueHead + fixQueueCount) % MAX_PENDING_FIXES;

  if (fixQueueCount >= MAX_PENDING_FIXES) {
    // Queue full — overwrite oldest, advance head
    Serial.println("[Queue] Full — dropping oldest fix");
    fixQueue[tail] = fix;  // tail == head when full
    fixQueueHead = (fixQueueHead + 1) % MAX_PENDING_FIXES;
    // count stays at MAX_PENDING_FIXES
  } else {
    fixQueue[tail] = fix;
    fixQueueCount++;
  }

  Serial.printf("[Queue] Enqueued fix. Queue depth: %u/%u\n",
                fixQueueCount, MAX_PENDING_FIXES);
}

// Peek at the oldest fix (the next one to uplink). Returns nullptr if empty.
const GpsFix* peekFix() {
  if (fixQueueCount == 0) return nullptr;
  return &fixQueue[fixQueueHead];
}

// Remove the oldest fix from the queue after successful uplink.
void dequeueFix() {
  if (fixQueueCount == 0) return;
  fixQueueHead = (fixQueueHead + 1) % MAX_PENDING_FIXES;
  fixQueueCount--;
  Serial.printf("[Queue] Dequeued fix. Queue depth: %u/%u\n",
                fixQueueCount, MAX_PENDING_FIXES);
}

// ═══════════════════════════════════════════════
// Queue NVS persistence
// ═══════════════════════════════════════════════
// Layout in NVS blob "fixq":
//   byte 0:    head index
//   byte 1:    count
//   bytes 2+:  count * sizeof(GpsFix) entries, stored starting from head
//              in logical order (oldest first)
// Max blob size: 2 + 32 * 13 = 418 bytes (well within NVS limits)

#define FIX_SERIALIZED_SIZE  13  // 4 + 4 + 1 + 4 bytes per fix

void saveFixQueue() {
  if (fixQueueCount == 0) {
    // Just store an empty marker
    store.begin("tracker", false);
    uint8_t header[2] = { 0, 0 };
    store.putBytes("fixq", header, 2);
    store.end();
    return;
  }

  uint16_t blobSize = 2 + (uint16_t)fixQueueCount * FIX_SERIALIZED_SIZE;
  uint8_t blob[2 + MAX_PENDING_FIXES * FIX_SERIALIZED_SIZE];

  blob[0] = 0;  // head is always 0 in serialized form (we repack)
  blob[1] = fixQueueCount;

  uint8_t* ptr = &blob[2];
  for (uint8_t i = 0; i < fixQueueCount; i++) {
    uint8_t idx = (fixQueueHead + i) % MAX_PENDING_FIXES;
    const GpsFix& f = fixQueue[idx];

    ptr[0]  = (f.latE6 >> 24) & 0xFF;
    ptr[1]  = (f.latE6 >> 16) & 0xFF;
    ptr[2]  = (f.latE6 >>  8) & 0xFF;
    ptr[3]  =  f.latE6        & 0xFF;
    ptr[4]  = (f.lonE6 >> 24) & 0xFF;
    ptr[5]  = (f.lonE6 >> 16) & 0xFF;
    ptr[6]  = (f.lonE6 >>  8) & 0xFF;
    ptr[7]  =  f.lonE6        & 0xFF;
    ptr[8]  =  f.hdp10;
    ptr[9]  = (f.epoch2000 >> 24) & 0xFF;
    ptr[10] = (f.epoch2000 >> 16) & 0xFF;
    ptr[11] = (f.epoch2000 >>  8) & 0xFF;
    ptr[12] =  f.epoch2000        & 0xFF;

    ptr += FIX_SERIALIZED_SIZE;
  }

  store.begin("tracker", false);
  store.putBytes("fixq", blob, blobSize);
  store.end();

  Serial.printf("[NVS] Saved fix queue (%u fixes, %u bytes)\n",
                fixQueueCount, blobSize);
}

void loadFixQueue() {
  store.begin("tracker", true);

  size_t blobLen = store.getBytesLength("fixq");
  if (blobLen < 2) {
    // No queue stored, or corrupt — check for legacy single fix
    bool legacyValid = store.getBool("p_valid", false);
    if (legacyValid) {
      // Migrate legacy single pending fix into the queue
      GpsFix f;
      f.latE6     = store.getInt("p_lat", 0);
      f.lonE6     = store.getInt("p_lon", 0);
      f.hdp10     = store.getUChar("p_hdp", 0);
      f.epoch2000 = store.getUInt("p_epo", 0);
      store.end();

      fixQueueHead  = 0;
      fixQueueCount = 1;
      fixQueue[0]   = f;

      Serial.println("[NVS] Migrated legacy single pending fix into queue");

      // Save in new format and clear legacy keys
      saveFixQueue();
      store.begin("tracker", false);
      store.remove("p_valid");
      store.remove("p_lat");
      store.remove("p_lon");
      store.remove("p_hdp");
      store.remove("p_epo");
      store.end();
      return;
    }

    store.end();
    fixQueueHead  = 0;
    fixQueueCount = 0;
    return;
  }

  uint8_t blob[2 + MAX_PENDING_FIXES * FIX_SERIALIZED_SIZE];
  store.getBytes("fixq", blob, blobLen);
  store.end();

  uint8_t count = blob[1];
  if (count > MAX_PENDING_FIXES) count = MAX_PENDING_FIXES;

  uint16_t expectedLen = 2 + (uint16_t)count * FIX_SERIALIZED_SIZE;
  if (blobLen < expectedLen) {
    Serial.printf("[NVS] Fix queue blob too short (%u < %u), ignoring\n",
                  (unsigned)blobLen, (unsigned)expectedLen);
    fixQueueHead  = 0;
    fixQueueCount = 0;
    return;
  }

  fixQueueHead  = 0;  // always repacked starting at index 0
  fixQueueCount = count;

  const uint8_t* ptr = &blob[2];
  for (uint8_t i = 0; i < count; i++) {
    GpsFix& f = fixQueue[i];
    f.latE6     = ((int32_t)ptr[0] << 24) | ((int32_t)ptr[1] << 16)
                | ((int32_t)ptr[2] <<  8) |  (int32_t)ptr[3];
    f.lonE6     = ((int32_t)ptr[4] << 24) | ((int32_t)ptr[5] << 16)
                | ((int32_t)ptr[6] <<  8) |  (int32_t)ptr[7];
    f.hdp10     = ptr[8];
    f.epoch2000 = ((uint32_t)ptr[9]  << 24) | ((uint32_t)ptr[10] << 16)
                | ((uint32_t)ptr[11] <<  8) |  (uint32_t)ptr[12];
    ptr += FIX_SERIALIZED_SIZE;
  }

  Serial.printf("[NVS] Loaded fix queue: %u fixes\n", fixQueueCount);
}

// ═══════════════════════════════════════════════
// Piezo — blocking differential-drive bit-bang
// ═══════════════════════════════════════════════
bool piezoMuted = false;  // persisted in NVS

void diffTone(uint16_t freq, uint16_t durationMs) {
  if (freq == 0 || durationMs == 0) return;
  unsigned long halfPeriodUs = 1000000UL / freq / 2;
  unsigned long cycles = (unsigned long)freq * durationMs / 1000;
  for (unsigned long i = 0; i < cycles; i++) {
    digitalWrite(PIEZO_PIN_A, HIGH);
    digitalWrite(PIEZO_PIN_B, LOW);
    delayMicroseconds(halfPeriodUs);
    digitalWrite(PIEZO_PIN_A, LOW);
    digitalWrite(PIEZO_PIN_B, HIGH);
    delayMicroseconds(halfPeriodUs);
  }
  digitalWrite(PIEZO_PIN_A, LOW);
  digitalWrite(PIEZO_PIN_B, LOW);
}

void gap(uint16_t durationMs) {
  digitalWrite(PIEZO_PIN_A, LOW);
  digitalWrite(PIEZO_PIN_B, LOW);
  delay(durationMs);
}

// ── Tone sequences ──────────────────────────
void playSuccess() {
  diffTone(3600, 140);
  gap(45);
  diffTone(4000, 170);
  gap(45);
  diffTone(4500, 280);
}

void playError() {
  diffTone(4300, 170);
  gap(45);
  diffTone(3700, 170);
  gap(45);
  diffTone(3000, 320);
}

void playFixAcquired() {
  diffTone(3200, 140);
  gap(40);
  diffTone(3800, 140);
  gap(40);
  diffTone(4400, 250);
}

void playMuteOn() {
  diffTone(3500, 100);
}

void playUnmute() {
  diffTone(3500, 100);
  gap(70);
  diffTone(4200, 100);
}

void playButtonClick() {
  diffTone(4200, 30);
}

void playTone(void (*toneFunc)(), bool force = false) {
  if (piezoMuted && !force) return;
  toneFunc();
}

// ═══════════════════════════════════════════════
// Piezo mute persistence
// ═══════════════════════════════════════════════
void loadMuteState() {
  store.begin("tracker", true);
  piezoMuted = store.getBool("muted", false);
  store.end();
  Serial.printf("[Piezo] Mute state loaded: %s\n", piezoMuted ? "MUTED" : "unmuted");
}

void saveMuteState() {
  store.begin("tracker", false);
  store.putBool("muted", piezoMuted);
  store.end();
}

void toggleMute() {
  piezoMuted = !piezoMuted;
  saveMuteState();
  Serial.printf("[Piezo] Mute toggled: %s\n", piezoMuted ? "MUTED" : "unmuted");

  if (piezoMuted) {
    playTone(playMuteOn, true);
  } else {
    playTone(playUnmute, true);
  }
}

// ═══════════════════════════════════════════════
// Runtime state
// ═══════════════════════════════════════════════
uint32_t bootCount = 0;
uint32_t uplinkCounter = 0;

bool waitingToAttemptUplink = false;
bool sendRequested = false;

bool lastUplinkOk = false;
int16_t lastUplinkCode = 0;

unsigned long lastOled = 0;
unsigned long lastHeartbeatMs = 0;
unsigned long nextUplinkAttemptMs = 0;

// Button state — ISR-based edge capture for responsiveness during blocking calls
//
// A GPIO interrupt records press/release edges with timestamps into a small
// ring buffer.  The main-loop buttonEvent() function drains that buffer,
// applies debouncing and short/long-press classification just as before,
// but now no edges are lost while LoRa or piezo calls block the loop.

// ── ISR edge ring buffer ────────────────────
#define BTN_EDGE_BUF_SIZE  8   // power-of-2; only need a few

struct BtnEdge {
  unsigned long timestampMs;
  bool          pinState;       // HIGH = released, LOW = pressed
};

volatile BtnEdge   btnEdgeBuf[BTN_EDGE_BUF_SIZE];
volatile uint8_t   btnEdgeHead = 0;   // written by ISR
volatile uint8_t   btnEdgeTail = 0;   // read by main loop

void IRAM_ATTR buttonISR() {
  bool state = digitalRead(BUTTON_PIN);
  uint8_t nextHead = (btnEdgeHead + 1) % BTN_EDGE_BUF_SIZE;
  if (nextHead == btnEdgeTail) return;  // buffer full — drop edge (rare)
  btnEdgeBuf[btnEdgeHead].timestampMs = millis();
  btnEdgeBuf[btnEdgeHead].pinState    = state;
  btnEdgeHead = nextHead;
}

// ── Debounce / classification state (main loop only) ──
bool stableButtonState   = HIGH;
unsigned long lastEdgeMs       = 0;
unsigned long buttonDownMs     = 0;
bool buttonIsDown              = false;
bool longPressHandled          = false;

// ═══════════════════════════════════════════════
// GPS fix tracking for piezo events
// ═══════════════════════════════════════════════
bool previousGpsFixUsable = false;

// ═══════════════════════════════════════════════
// Sunrise / sunset state
// ═══════════════════════════════════════════════
bool     nightMode         = false;
float    pixelBrightness   = DAY_BRIGHTNESS;
unsigned long lastSunCalcMs = 0;
bool     sunTimesValid     = false;
double   sunriseUTC_min    = 0.0;
double   sunsetUTC_min     = 0.0;

// ═══════════════════════════════════════════════
// LED state machine
// ═══════════════════════════════════════════════
enum LedMode {
  LED_IDLE,
  LED_FLASH_RED,
  LED_PULSE_ORANGE,
  LED_GREEN_HOLD,
  LED_GREEN_BRIEF,    // short green flash when more fixes remain in queue
  LED_FADE_OUT
};

LedMode ledMode = LED_IDLE;
unsigned long ledPhaseStartMs = 0;
unsigned long requestStartMs = 0;
int flashTogglesRemaining = 0;
bool flashOn = false;

// ═══════════════════════════════════════════════
// Power helpers
// ═══════════════════════════════════════════════
void VextON(void) {
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, LOW);
}

void VextOFF(void) {
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, HIGH);
}

void enableFrontEnd() {
  pinMode(FE_VFEM, OUTPUT);  digitalWrite(FE_VFEM, HIGH);
  pinMode(FE_CSD,  OUTPUT);  digitalWrite(FE_CSD,  HIGH);
  pinMode(FE_CPS,  OUTPUT);  digitalWrite(FE_CPS,  HIGH);
}

// ═══════════════════════════════════════════════
// US Eastern DST helper (UTC offset)
// ═══════════════════════════════════════════════
int easternUtcOffset(uint16_t year, uint8_t month, uint8_t day, uint8_t hourUTC) {
  auto dow = [](uint16_t y, uint8_t m, uint8_t d) -> uint8_t {
    static const int t[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
    if (m < 3) y--;
    return (y + y/4 - y/100 + y/400 + t[m-1] + d) % 7;
  };

  uint8_t marchSecondSun = 8;
  while (dow(year, 3, marchSecondSun) != 0) marchSecondSun++;

  uint8_t novFirstSun = 1;
  while (dow(year, 11, novFirstSun) != 0) novFirstSun++;

  uint32_t current = ((uint32_t)month << 16) | ((uint32_t)day << 8) | hourUTC;
  uint32_t dstStart = ((uint32_t)3  << 16) | ((uint32_t)marchSecondSun << 8) | 7;
  uint32_t dstEnd   = ((uint32_t)11 << 16) | ((uint32_t)novFirstSun    << 8) | 6;

  if (current >= dstStart && current < dstEnd) {
    return -4;  // EDT
  }
  return -5;    // EST
}

// ═══════════════════════════════════════════════
// Sunrise / sunset recalculation
// ═══════════════════════════════════════════════
void recalcSunTimes() {
  if (!gps.date.isValid() || !gps.time.isValid()) {
    sunTimesValid = false;
    return;
  }

  uint16_t year  = gps.date.year();
  uint8_t  month = gps.date.month();
  uint8_t  day   = gps.date.day();
  uint8_t  hour  = gps.time.hour();

  int tzOffset = easternUtcOffset(year, month, day, hour);

  sun.setPosition(NYC_LAT, NYC_LON, tzOffset);
  sun.setCurrentDate(year, month, day);

  sunriseUTC_min = sun.calcSunrise();
  sunsetUTC_min  = sun.calcSunset();

  double nowUTC_min = (double)hour * 60.0
                    + (double)gps.time.minute()
                    + (double)gps.time.second() / 60.0;

  if (sunriseUTC_min < sunsetUTC_min) {
    nightMode = (nowUTC_min < sunriseUTC_min || nowUTC_min >= sunsetUTC_min);
  } else {
    nightMode = (nowUTC_min >= sunsetUTC_min && nowUTC_min < sunriseUTC_min);
  }

  pixelBrightness = nightMode ? NIGHT_BRIGHTNESS : DAY_BRIGHTNESS;
  sunTimesValid = true;

  Serial.printf("[Sun] rise=%.1f set=%.1f nowUTC=%.1f tz=%d night=%d\n",
                sunriseUTC_min, sunsetUTC_min, nowUTC_min, tzOffset, nightMode ? 1 : 0);
}

// ═══════════════════════════════════════════════
// Pixel helpers (brightness-aware)
// ═══════════════════════════════════════════════
void showPixel(uint8_t r, uint8_t g, uint8_t b) {
  uint8_t ra = (uint8_t)(r * pixelBrightness);
  uint8_t ga = (uint8_t)(g * pixelBrightness);
  uint8_t ba = (uint8_t)(b * pixelBrightness);
  pixel.setPixelColor(0, pixel.Color(ra, ga, ba));
  pixel.show();
}

void setPixelOff() {
  pixel.setPixelColor(0, pixel.Color(0, 0, 0));
  pixel.show();
}

void pulseColor(uint8_t r, uint8_t g, uint8_t b,
                unsigned long startTime,
                unsigned long currentTime,
                unsigned long periodMs) {
  unsigned long t = (currentTime - startTime) % periodMs;
  float phase = (float)t / (float)periodMs;
  float brightness = (phase < 0.5f) ? (phase * 2.0f) : (2.0f - phase * 2.0f);
  brightness = 0.25f + (brightness * 0.75f);

  showPixel((uint8_t)(r * brightness),
            (uint8_t)(g * brightness),
            (uint8_t)(b * brightness));
}

void fadeGreenToDark(unsigned long startTime,
                     unsigned long currentTime,
                     unsigned long durationMs) {
  float progress = (float)(currentTime - startTime) / (float)durationMs;
  if (progress > 1.0f) progress = 1.0f;
  uint8_t g = (uint8_t)(255.0f * (1.0f - progress));
  showPixel(0, g, 0);
}

void startFlashRed3() {
  ledMode = LED_FLASH_RED;
  ledPhaseStartMs = millis();
  flashTogglesRemaining = 6;
  flashOn = true;
  showPixel(255, 0, 0);
}

void startOrangePulse() {
  ledMode = LED_PULSE_ORANGE;
  requestStartMs = millis();
  ledPhaseStartMs = requestStartMs;
}

void startGreenSuccess() {
  ledMode = LED_GREEN_HOLD;
  ledPhaseStartMs = millis();
  showPixel(0, 255, 0);
}

// Brief green flash used when queue still has more fixes to drain
void startGreenBrief() {
  ledMode = LED_GREEN_BRIEF;
  ledPhaseStartMs = millis();
  showPixel(0, 255, 0);
}

void updateIdlePixel() {
  if (queueHasFixes() || waitingToAttemptUplink) {
    return;
  }

  if (gpsFixUsable()) {
    showPixel(0, 0, 40);    // blue: GPS fix inside NYC
  } else {
    setPixelOff();             // dark: no GPS fix or outside NYC
  }
}

void updateLedState() {
  unsigned long now = millis();

  switch (ledMode) {
    case LED_IDLE:
      updateIdlePixel();
      break;

    case LED_FLASH_RED:
      if (now - ledPhaseStartMs >= FLASH_INTERVAL_MS) {
        ledPhaseStartMs = now;
        flashOn = !flashOn;
        flashTogglesRemaining--;

        if (flashTogglesRemaining <= 0) {
          ledMode = LED_IDLE;
          updateIdlePixel();
        } else {
          showPixel(flashOn ? 255 : 0, 0, 0);
        }
      }
      break;

    case LED_PULSE_ORANGE:
      pulseColor(255, 100, 0, requestStartMs, now, ORANGE_PULSE_PERIOD_MS);
      break;

    case LED_GREEN_HOLD:
      showPixel(0, 255, 0);
      if (now - ledPhaseStartMs >= GREEN_HOLD_MS) {
        ledMode = LED_FADE_OUT;
        ledPhaseStartMs = now;
      }
      break;

    case LED_GREEN_BRIEF:
      // Short green flash, then back to orange pulse for remaining queue items
      showPixel(0, 255, 0);
      if (now - ledPhaseStartMs >= GREEN_BRIEF_MS) {
        if (queueHasFixes()) {
          startOrangePulse();
        } else {
          // Queue drained while we were showing green — do full fade
          ledMode = LED_FADE_OUT;
          ledPhaseStartMs = now;
        }
      }
      break;

    case LED_FADE_OUT:
      fadeGreenToDark(ledPhaseStartMs, now, FADE_OUT_MS);
      if (now - ledPhaseStartMs >= FADE_OUT_MS) {
        ledMode = LED_IDLE;
        updateIdlePixel();
      }
      break;
  }
}

// ═══════════════════════════════════════════════
// Preferences helpers
// ═══════════════════════════════════════════════
void loadAndIncrementBootCount() {
  store.begin("tracker", false);
  bootCount = store.getUInt("bootCount", 0);
  bootCount++;
  store.putUInt("bootCount", bootCount);
  store.end();
}

// ═══════════════════════════════════════════════
// GPS helpers
// ═══════════════════════════════════════════════
void feedGps() {
  while (gpsSerial.available()) {
    gps.encode(gpsSerial.read());
  }
}

// Returns true only if we have a fresh GPS fix AND the position is inside NYC.
// All downstream behavior (button gating, idle LED, fix transitions) uses
// this function, so being outside NYC is treated identically to having no fix.
bool gpsFixUsable() {
  if (!gps.location.isValid() || gps.location.age() >= GPS_FIX_MAX_AGE_MS) {
    return false;
  }

  // Check NYC geofence
  float lat = (float)gps.location.lat();
  float lon = (float)gps.location.lng();
  return pointInNYC(lat, lon);
}

// Separate helper: do we have a raw GPS fix (ignoring geofence)?
// Used only for OLED display to distinguish "no fix" from "outside NYC".
bool gpsHasRawFix() {
  return gps.location.isValid() && gps.location.age() < GPS_FIX_MAX_AGE_MS;
}

uint32_t gpsEpoch2000() {
  if (!gps.date.isValid() || !gps.time.isValid()) return 0;

  uint16_t y = gps.date.year();
  uint8_t m = gps.date.month();
  uint8_t d = gps.date.day();

  uint32_t days = 0;
  for (uint16_t yr = 2000; yr < y; yr++) {
    bool leap = (yr % 4 == 0 && yr % 100 != 0) || (yr % 400 == 0);
    days += leap ? 366 : 365;
  }

  static const uint8_t mdays[] = {31,28,31,30,31,30,31,31,30,31,30,31};
  bool leapY = (y % 4 == 0 && y % 100 != 0) || (y % 400 == 0);

  for (uint8_t i = 1; i < m; i++) {
    days += mdays[i - 1];
    if (i == 2 && leapY) days++;
  }

  days += d - 1;

  return days * 86400UL
       + (uint32_t)gps.time.hour() * 3600UL
       + (uint32_t)gps.time.minute() * 60UL
       + (uint32_t)gps.time.second();
}

void snapshotCurrentGpsToQueue() {
  GpsFix fix;
  fix.latE6     = (int32_t)(gps.location.lat() * 1e6);
  fix.lonE6     = (int32_t)(gps.location.lng() * 1e6);
  fix.hdp10     = (uint8_t)min((int)(gps.hdop.hdop() * 10.0), 255);
  fix.epoch2000 = gpsEpoch2000();

  enqueueFix(fix);
  saveFixQueue();
}

// ═══════════════════════════════════════════════
// Button helpers — ISR-buffered, short vs long press
// ═══════════════════════════════════════════════
// Drains the ISR edge buffer and returns:
//   0 = no event
//   1 = short press (released before LONG_PRESS_MS)
//   2 = long press  (held >= LONG_PRESS_MS)
//
// Because edges are captured by interrupt, presses that occur during
// blocking LoRa TX/RX or piezo tones are not lost — they sit in the
// ring buffer until the next call to buttonEvent().
uint8_t buttonEvent() {
  // ── 1. Drain ISR edge buffer into debounce logic ──────────
  while (btnEdgeTail != btnEdgeHead) {
    // Read one edge (safe — ISR only advances head)
    unsigned long edgeTs    = btnEdgeBuf[btnEdgeTail].timestampMs;
    bool          edgeState = btnEdgeBuf[btnEdgeTail].pinState;
    btnEdgeTail = (btnEdgeTail + 1) % BTN_EDGE_BUF_SIZE;

    // Debounce: ignore edges too close to the last accepted edge
    if ((edgeTs - lastEdgeMs) <= BUTTON_DEBOUNCE_MS) {
      continue;
    }

    // Only process actual state changes
    if (edgeState == stableButtonState) {
      continue;
    }

    lastEdgeMs = edgeTs;
    stableButtonState = edgeState;

    if (stableButtonState == LOW) {
      // Button pressed down
      playTone(playButtonClick);
      buttonIsDown     = true;
      buttonDownMs     = edgeTs;
      longPressHandled = false;
    } else {
      // Button released
      buttonIsDown = false;
      if (!longPressHandled) {
        // Short press — return immediately so caller can act on it
        return 1;
      }
    }
  }

  // ── 2. Check for long-press while button is still held ────
  if (buttonIsDown && !longPressHandled) {
    if ((millis() - buttonDownMs) >= LONG_PRESS_MS) {
      longPressHandled = true;
      return 2;
    }
  }

  return 0;
}

// ═══════════════════════════════════════════════
// GPS fix transition tracking
// ═══════════════════════════════════════════════
void checkGpsFixTransitions() {
  bool currentFix = gpsFixUsable();

  if (currentFix != previousGpsFixUsable) {
    if (!currentFix) {
      Serial.println("[Piezo] GPS fix lost (or left NYC) — error tone");
      // playTone(playError);
    } else {
      Serial.println("[Piezo] GPS fix acquired (inside NYC) — arpeggio tone");
      // playTone(playFixAcquired);
    }

    previousGpsFixUsable = currentFix;
  }
}

// ═══════════════════════════════════════════════
// RadioLib persistence
// ═══════════════════════════════════════════════
void saveNonces() {
  uint8_t buffer[RADIOLIB_LORAWAN_NONCES_BUF_SIZE];
  memcpy(buffer, node.getBufferNonces(), RADIOLIB_LORAWAN_NONCES_BUF_SIZE);
  store.putBytes("nonces", buffer, RADIOLIB_LORAWAN_NONCES_BUF_SIZE);
}

void saveSession() {
  memcpy(LWsession, node.getBufferSession(), RADIOLIB_LORAWAN_SESSION_BUF_SIZE);
}

// ═══════════════════════════════════════════════
// LoRaWAN join (fresh attempt each time)
// ═══════════════════════════════════════════════
bool attemptJoinNow() {
  Serial.println("[LoRaWAN] Join attempt...");

  store.begin("radiolib", false);

  node.beginOTAA(appEui, devEui, nwkKey, appKey);

  if (store.isKey("nonces")) {
    uint8_t buffer[RADIOLIB_LORAWAN_NONCES_BUF_SIZE];
    store.getBytes("nonces", buffer, RADIOLIB_LORAWAN_NONCES_BUF_SIZE);
    node.setBufferNonces(buffer);

    int16_t s = node.setBufferSession(LWsession);
    if (s == RADIOLIB_ERR_NONE) {
      s = node.activateOTAA();
      if (s == RADIOLIB_LORAWAN_SESSION_RESTORED) {
        Serial.println("[LoRaWAN] Session restored");
        store.end();
        return true;
      }
    }
  }

  int16_t state = node.activateOTAA();

  uint8_t buffer[RADIOLIB_LORAWAN_NONCES_BUF_SIZE];
  memcpy(buffer, node.getBufferNonces(),
         RADIOLIB_LORAWAN_NONCES_BUF_SIZE);
  store.putBytes("nonces", buffer,
                 RADIOLIB_LORAWAN_NONCES_BUF_SIZE);

  if (state == RADIOLIB_LORAWAN_NEW_SESSION) {
    Serial.println("[LoRaWAN] Joined OK (new session)");
    saveSession();
    store.end();
    return true;
  }

  Serial.printf("[LoRaWAN] Join failed (%d)\n", state);
  store.end();
  return false;
}

// ═══════════════════════════════════════════════
// Uplink — joins if needed, then sends the oldest fix in the queue
// ═══════════════════════════════════════════════
bool sendNextQueuedUplink() {
  const GpsFix* fix = peekFix();
  if (!fix) return false;

  // Attempt join if we don't have a session
  if (!attemptJoinNow()) {
    Serial.println("[Uplink] Join failed, will retry next cycle");
    return false;
  }

  uint8_t payload[13];
  memset(payload, 0, sizeof(payload));

  payload[0]  = (fix->latE6 >> 24) & 0xFF;
  payload[1]  = (fix->latE6 >> 16) & 0xFF;
  payload[2]  = (fix->latE6 >>  8) & 0xFF;
  payload[3]  =  fix->latE6        & 0xFF;
  payload[4]  = (fix->lonE6 >> 24) & 0xFF;
  payload[5]  = (fix->lonE6 >> 16) & 0xFF;
  payload[6]  = (fix->lonE6 >>  8) & 0xFF;
  payload[7]  =  fix->lonE6        & 0xFF;
  payload[8]  =  fix->hdp10;
  payload[9]  = (fix->epoch2000 >> 24) & 0xFF;
  payload[10] = (fix->epoch2000 >> 16) & 0xFF;
  payload[11] = (fix->epoch2000 >>  8) & 0xFF;
  payload[12] =  fix->epoch2000        & 0xFF;

  Serial.printf("[Uplink #%lu] lat=%.6f lon=%.6f hdop=%.1f epoch2000=%lu (queue depth %u)\n",
                (unsigned long)(uplinkCounter + 1),
                fix->latE6 / 1e6,
                fix->lonE6 / 1e6,
                fix->hdp10 / 10.0,
                (unsigned long)fix->epoch2000,
                fixQueueCount);

  const bool confirmed = true;

  digitalWrite(STATUS_LED_PIN, HIGH);
  int16_t state = node.sendReceive(payload, sizeof(payload), 1, confirmed);
  digitalWrite(STATUS_LED_PIN, LOW);

  lastUplinkCode = state;

  if (state > 0) {
    uplinkCounter++;
    lastUplinkOk = true;
    Serial.printf("  -> Confirmed uplink acknowledged in Rx window %d\n", state);

    store.begin("radiolib", false);
    uint8_t nBuf[RADIOLIB_LORAWAN_NONCES_BUF_SIZE];
    memcpy(nBuf, node.getBufferNonces(),
          RADIOLIB_LORAWAN_NONCES_BUF_SIZE);
    store.putBytes("nonces", nBuf,
                  RADIOLIB_LORAWAN_NONCES_BUF_SIZE);
    store.end();
    saveSession();

    // Remove the successfully sent fix from the queue and persist
    dequeueFix();
    saveFixQueue();
    return true;
  }

  lastUplinkOk = false;

  if (state == 0) {
    Serial.println("  x  No downlink/ACK received; keeping fix in queue for retry");
  } else {
    Serial.printf("  x  Uplink failed (%d); keeping fix in queue for retry\n", state);
  }

  return false;
}

// ═══════════════════════════════════════════════
// Display / logging
// ═══════════════════════════════════════════════
void updateDisplay() {
  display.clear();
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.setFont(ArialMT_Plain_10);

  // Line 0: status
  if (queueHasFixes()) {
    display.drawString(0, 0, "Uplink pending...");
  } else {
    display.drawString(0, 0, "Idle");
  }

  // Line 1: GPS status + mute indicator
  // Distinguish between no fix, fix but outside NYC, and fix inside NYC
  String gpsLine;
  if (!gps.location.isValid() || gps.location.age() >= GPS_FIX_MAX_AGE_MS) {
    gpsLine = "GPS: no fix";
  } else if (!gpsFixUsable()) {
    gpsLine = "GPS: outside NYC";
  } else {
    gpsLine = "GPS: fix (NYC)";
  }
  if (piezoMuted) gpsLine += " [MUTE]";
  display.drawString(0, 12, gpsLine);

  if (gps.location.isValid()) {
    char latBuf[18], lonBuf[18];
    dtostrf(gps.location.lat(), 10, 6, latBuf);
    dtostrf(gps.location.lng(), 11, 6, lonBuf);
    display.drawString(0, 24, String("Lat ") + latBuf);
    display.drawString(0, 35, String("Lon ") + lonBuf);
  }

  // Bottom line: queue depth or status
  String line;
  if (fixQueueCount > 0) {
    line = String("Queue: ") + fixQueueCount + " pending";
  } else if (nightMode) {
    line = "Night mode (15%)";
  } else {
    line = String("Uplinks sent: ") + uplinkCounter;
  }
  display.drawString(0, 52, line);

  display.display();
}

void printHeartbeat() {
  bool rawFix = gpsHasRawFix();
  bool inNYC  = rawFix ? pointInNYC((float)gps.location.lat(), (float)gps.location.lng()) : false;

  Serial.printf("[HB] queueDepth=%u gpsFix=%d inNYC=%d sats=%d ledMode=%d age=%lu last=%d night=%d muted=%d\n",
                fixQueueCount,
                rawFix ? 1 : 0,
                inNYC ? 1 : 0,
                (int)gps.satellites.value(),
                (int)ledMode,
                gps.location.isValid() ? (unsigned long)gps.location.age() : 999999UL,
                (int)lastUplinkCode,
                nightMode ? 1 : 0,
                piezoMuted ? 1 : 0);
}

// ═══════════════════════════════════════════════
// Button behavior
// ═══════════════════════════════════════════════
void handleButtonShortPress() {
  Serial.println("[Button] Short press");

  if (!gpsFixUsable()) {
    if (gpsHasRawFix()) {
      Serial.println("  -> GPS fix present but outside NYC; red x3");
    } else {
      Serial.println("  -> no fresh GPS fix; red x3");
    }
    startFlashRed3();
    return;
  }

  snapshotCurrentGpsToQueue();
  sendRequested = true;
  waitingToAttemptUplink = true;
  nextUplinkAttemptMs = millis();  // try immediately

  Serial.printf("  -> GPS snapshot enqueued (queue depth: %u)\n", fixQueueCount);

  // Start or continue orange pulse
  if (ledMode != LED_PULSE_ORANGE) {
    startOrangePulse();
  }
}

void handleButtonLongPress() {
  Serial.println("[Button] Long press — toggling mute");
  toggleMute();
}

// ═══════════════════════════════════════════════
// Setup
// ═══════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(2000);

  loadAndIncrementBootCount();
  loadMuteState();

  Serial.println();
  Serial.println("========================================");
  Serial.println("  Heltec V4 — External NEO-6M LoRaWAN");
  Serial.printf("  Boot #%lu\n", (unsigned long)bootCount);
  Serial.println("  Night dimming: 15% between sunset/sunrise");
  Serial.println("  Geofence: NYC five boroughs (polygon)");
  Serial.printf("  Piezo: %s\n", piezoMuted ? "MUTED" : "unmuted");
  Serial.printf("  Max queued fixes: %d\n", MAX_PENDING_FIXES);
  Serial.printf("  Uplink retry interval: %lu ms\n", (unsigned long)UPLINK_RETRY_MS);
  Serial.println("========================================");

  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, LOW);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), buttonISR, CHANGE);

  // Initialize piezo pins low (silent)
  pinMode(PIEZO_PIN_A, OUTPUT);
  pinMode(PIEZO_PIN_B, OUTPUT);
  digitalWrite(PIEZO_PIN_A, LOW);
  digitalWrite(PIEZO_PIN_B, LOW);

  VextON();
  delay(100);

  pixel.begin();
  pixel.clear();
  pixel.show();

  //enableFrontEnd(); #this is for Heltec v4 only

  // Start external GPS UART (no power/reset pins needed — NEO-6M is always on)
  gpsSerial.setRxBufferSize(1024);
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.printf("[GPS] External NEO-6M UART started (RX=%d TX=%d)\n", GPS_RX_PIN, GPS_TX_PIN);

  display.init();
  display.clear();
  display.setContrast(255);
  display.setTextAlignment(TEXT_ALIGN_CENTER);
  display.setFont(ArialMT_Plain_16);
  display.drawString(64, 5, "GPS Tracker");
  display.setFont(ArialMT_Plain_10);
  display.drawString(64, 30, "NEO-6M + LoRaWAN");
  display.display();

  // Load queued fixes from NVS (with legacy migration support)
  loadFixQueue();
  if (queueHasFixes()) {
    Serial.printf("[Boot] Restored %u pending GPS fix(es) from NVS\n", fixQueueCount);
    waitingToAttemptUplink = true;
    sendRequested = true;
  } else {
    Serial.println("[Boot] No pending GPS fixes");
  }

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
  int state = radio.begin();
  if (state != RADIOLIB_ERR_NONE) {
    Serial.printf("[SX1262] Init FAILED (%d)\n", state);
    display.clear();
    display.drawString(64, 25, "Radio FAIL");
    display.display();
    while (true) {
      digitalWrite(STATUS_LED_PIN, !digitalRead(STATUS_LED_PIN));
      delay(250);
    }
  }

  Serial.println("[SX1262] Init OK");

  radio.setDio2AsRfSwitch(true);
  //radio.setTCXO(1.7, 5000);
  node.setDatarate(2);

  if (queueHasFixes()) {
    Serial.println("[Boot] Queued fixes present; start orange pulse, will attempt uplink immediately");
    startOrangePulse();
    nextUplinkAttemptMs = millis();
  } else {
    ledMode = LED_IDLE;
    updateIdlePixel();
  }

  previousGpsFixUsable = false;

  lastOled = millis();
  lastHeartbeatMs = millis();
  lastSunCalcMs = 0;

  Serial.println("[Setup] init complete");
  Serial.printf("[Setup] queueDepth=%u gpsChars=%lu\n",
                fixQueueCount,
                (unsigned long)gps.charsProcessed());
  Serial.println("[Setup] entering main loop");
}

// ═══════════════════════════════════════════════
// Main loop
// ═══════════════════════════════════════════════
void loop() {
  unsigned long now = millis();

  // Always seek/maintain GPS fix
  feedGps();

  // Check for GPS fix gained/lost transitions → piezo tones
  checkGpsFixTransitions();

  // Recalculate sunrise/sunset periodically once we have valid GPS time
  if (gps.date.isValid() && gps.time.isValid()) {
    if (now - lastSunCalcMs >= SUN_RECALC_INTERVAL_MS || lastSunCalcMs == 0) {
      recalcSunTimes();
      lastSunCalcMs = now;
    }
  }

  // Button: drain all queued events (presses captured by ISR during blocking calls)
  uint8_t btnEvt;
  while ((btnEvt = buttonEvent()) != 0) {
    if (btnEvt == 1) {
      handleButtonShortPress();
    } else if (btnEvt == 2) {
      handleButtonLongPress();
    }
  }

  // Drain the fix queue: attempt join+uplink every UPLINK_RETRY_MS
  if (queueHasFixes() && now >= nextUplinkAttemptMs) {
    waitingToAttemptUplink = true;

    if (ledMode != LED_PULSE_ORANGE &&
        ledMode != LED_GREEN_HOLD &&
        ledMode != LED_GREEN_BRIEF &&
        ledMode != LED_FADE_OUT) {
      startOrangePulse();
    }

    // Guarantee at least 2 seconds of visible orange before each blocking send
    if (now - requestStartMs >= ORANGE_MIN_MS) {
      if (sendNextQueuedUplink()) {
        // Success — one fix sent
        playTone(playSuccess);

        if (queueHasFixes()) {
          // More fixes remain — brief green flash, then back to orange
          startGreenBrief();
          // Schedule next uplink after a short delay for duty cycle fairness
          nextUplinkAttemptMs = now + UPLINK_DRAIN_DELAY_MS;
        } else {
          // Queue fully drained — full green hold + fade
          waitingToAttemptUplink = false;
          sendRequested = false;
          startGreenSuccess();
        }
      } else {
        // Join or uplink failed — retry after interval
        nextUplinkAttemptMs = now + UPLINK_RETRY_MS;
        startOrangePulse();
      }
    }
  } else {
    if (!queueHasFixes()) {
      waitingToAttemptUplink = false;
      sendRequested = false;
    }
  }

  if (now - lastOled >= OLED_REFRESH_MS) {
    lastOled = now;
    updateDisplay();
  }

  if (now - lastHeartbeatMs >= HEARTBEAT_MS) {
    lastHeartbeatMs = now;
    printHeartbeat();
  }

  updateLedState();
}