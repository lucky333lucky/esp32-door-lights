// Synced red/green cycling on TWO ESP32s (one strip each), linked by ESP-NOW,
// with WIRELESS UPDATES (OTA) over your home Wi-Fi.
// Strips: BTF-LIGHTING WS2811 Dual IC RGBCCT 24V COB
// Board: Elegoo ESP32 (Arduino IDE -> "ESP32 Dev Module"), library: FastLED
//
// SELF-UPDATING: each board checks GitHub every 5 minutes and installs newer firmware by itself.
// One-time setup: fill in the SETUP_ values below and upload once from Arduino to each board
// (SETUP_ROLE 1 for the leader, 0 for the follower). The settings are saved on the board,
// so the published firmware contains no Wi-Fi password.
//   Leader   -> network name "lights-leader"
//   Follower -> network name "lights-follower"
// After that, new sketches can be sent over Wi-Fi: in Arduino, Tools -> Port shows
// "lights-leader" and "lights-follower" as network ports.
//
// Both boards join the same Wi-Fi, so ESP-NOW automatically uses the router's channel.
// The lights run even if Wi-Fi is down; the boards keep retrying in the background.
//
// WLED FOLLOW MODE: if a WLED board sends pixels to this board over Wi-Fi (DDP, port 4048),
// this board shows WLED's colors instead of its own modes. When WLED stops sending
// (for example, you unplug the WLED board), it goes back to its own modes after 3 seconds.
// In WLED: LED Preferences -> output 1 "DDP RGB (network)", Length 48, IP of the START board;
// output 2 "DDP RGB (network)", Length 48 - OVERLAP_SEGMENTS (42), IP of the END board.

#include <FastLED.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <ArduinoOTA.h>
#include <WiFiUdp.h>
#include <Preferences.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <WiFiClientSecure.h>

// ---- One-time setup values (leave empty in the published firmware) ----
#define SETUP_WIFI_SSID  ""
#define SETUP_WIFI_PASS  ""
#define SETUP_ROLE       -1      // 1 = leader, 0 = follower, -1 = keep what the board has saved

// ---- Self-updates ----
#ifndef FW_VERSION
#define FW_VERSION 0         // set by the online build; 0 = hand-uploaded copy
#endif
#define UPDATE_URL_BASE "https://github.com/lucky333lucky/esp32-door-lights/releases/latest/download/"
#define UPDATE_CHECK_MS (5UL * 60UL * 1000UL)   // check for new firmware every 5 minutes

bool isLeader = true;          // loaded from the board's saved settings at startup
String wifiSsid, wifiPass;
#define IS_LEADER isLeader

// ---- Type your Wi-Fi details here (2.4 GHz network) ----
#define OTA_NAME      (IS_LEADER ? "lights-leader" : "lights-follower")
#define DDP_PORT      4048    // standard DDP port that WLED sends to
#define DDP_TIMEOUT   3000    // ms without WLED data before going back to our own modes

#define DATA_PIN      16      // RX2 -> this board's strip DI (keep this wire short)
#define DATA_PIN2     17      // TX2 -> the other strip, when one board runs both (one-box setup)
#define BUTTON_PIN    0       // built-in BOOT button
#define NUM_SEGMENTS  48      // one 3 m strip: 32 ICs/m / 2 = 16 segments/m x 3 m
#define NUM_ICS       (NUM_SEGMENTS * 2)  // dual IC: 2 WS2811 chips per segment (RGB + white)
#define RGB_FIRST     true    // set false if the white LEDs light up instead of the colors
#define BAND          3       // segments per color band in chase mode
#define BRIGHTNESS    255     // 0-255
#define CHASE_SPEED   150     // ms per chase step (lower = faster)
#define SLOW_CHASE_SPEED (CHASE_SPEED * 2)  // mode 3: half as fast
#define BREATHE_TIME  4000    // mode 2: ms for one color to fade up and back down (lower = faster)
// ---- One continuous path around the door ----
// The two strips start at the bottom of each side and overlap at the top.
// The path runs up the START strip, across the top, and down the END strip.
#define OVERLAP_SEGMENTS   6      // segments where the two strip ends overlap at the top (16 per meter: 6 = about 15 in)
#define LEADER_STARTS_PATH true   // true = leader's strip is where the path begins; flip if it runs backwards
#define PATH_LEN  (2 * NUM_SEGMENTS - OVERLAP_SEGMENTS)
#define BOUNCE_SPEED  CHASE_SPEED  // mode 4: ms per step, same as the chase (lower = faster)
#define NUM_MODES     7       // 0 = fade, 1 = chase, 2 = breathe, 3 = slow chase, 4 = bounce, 5 = red/white/pink, 6 = red/white/red/pink
#define ENABLE_MODE_BUTTON false  // false: BOOT cycles chase -> bounce -> red/white/pink -> red/white/red/pink; true: all modes
#define PINK          CRGB(255, 0, 12)    // mode 5 pink: red with a touch of blue...
#define PINK_WHITE    70      // ...softened with the real white LEDs (more = paler pink)
#define SYNC_PORT     4211    // leader also sends its state over the Wi-Fi network, in case ESP-NOW can't get through
#define WHITE_LEVEL   160     // mode 5: brightness of the real white LEDs, 0-255 (kept below max to go easy on the 96 W supply)

struct SyncMsg {
  uint8_t magic;    // 0xA5, so stray packets are ignored
  uint8_t mode;
  uint8_t offset;
  uint8_t fade;
  uint8_t breathe;  // mode 2 brightness 0-255
  uint8_t isRed;    // mode 2 color: 0 = green, 1 = red
  uint8_t slowOffset;
  uint8_t bouncePos;   // mode 4: how far the chase pattern has moved along the path
};

CRGB leds[NUM_ICS];
CRGB leds2[NUM_ICS];            // the other strip, driven only in a one-box setup
CRGB ddpColors[2 * NUM_SEGMENTS];   // latest colors from WLED, one per segment along the path
bool ddpFullPath = false;      // true when WLED sends this board the whole path
unsigned long lastDdp = 0;
bool ddpEverSeen = false;
WiFiUDP ddpUdp;
uint8_t mode = 1;             // starting mode
uint8_t offset = 0;
uint8_t fadeVal = 0;
uint8_t breatheVal = 0;
uint8_t breatheRed = 0;
uint8_t slowOffset = 0;
unsigned long lastSlowStep = 0;
uint8_t bouncePos = 0;
int8_t bounceDir = 1;
unsigned long lastBounceStep = 0;
unsigned long lastStep = 0;
unsigned long lastSend = 0;

volatile bool gotMsg = false;
SyncMsg rxMsg;
unsigned long lastRx = 0;
WiFiUDP syncUdp;

bool lastButton = HIGH;
unsigned long lastPress = 0;

uint8_t broadcastAddr[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// ---- ESP-NOW receive (works on ESP32 Arduino core 2.x and 3.x) ----
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
#else
void onReceive(const uint8_t *mac, const uint8_t *data, int len) {
#endif
  if (len == sizeof(SyncMsg) && data[0] == 0xA5) {
    memcpy(&rxMsg, data, sizeof(SyncMsg));
    gotMsg = true;
  }
}

void setupRadio() {
  WiFi.setHostname(OTA_NAME);    // must come before WiFi.mode() on newer ESP32 cores
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);          // keeps ESP-NOW timing steady
  WiFi.setAutoReconnect(true);
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());   // connects in the background
  if (esp_now_init() != ESP_OK) return;

  if (IS_LEADER) {
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, broadcastAddr, 6);
    peer.channel = 0;            // 0 = whatever channel Wi-Fi is on
    peer.encrypt = false;
    esp_now_add_peer(&peer);
  } else {
    esp_now_register_recv_cb(onReceive);
  }
}

// ---- WLED follow mode (DDP receiver) ----
// DDP packet: 10-byte header (14 if the timecode flag is set), then RGB bytes.
// Header bytes 4-7 = byte offset into the pixel data, bytes 8-9 = data length.
void readDdp() {
  int len = ddpUdp.parsePacket();
  while (len > 0) {
    static uint8_t buf[1500];
    int n = ddpUdp.read(buf, sizeof(buf));
    if (n >= 10 && (buf[0] & 0xC0) == 0x40) {          // DDP version 1
      int header = (buf[0] & 0x10) ? 14 : 10;            // timecode present?
      uint32_t offset = ((uint32_t)buf[4] << 24) | ((uint32_t)buf[5] << 16) |
                        ((uint32_t)buf[6] << 8) | buf[7];
      int dataLen = (buf[8] << 8) | buf[9];
      if (header + dataLen > n) dataLen = n - header;
      for (int i = 0; i + 2 < dataLen; i += 3) {
        uint32_t px = (offset + i) / 3;
        if (px >= NUM_SEGMENTS) ddpFullPath = true;
        if (px < PATH_LEN) {
          ddpColors[px] = CRGB(buf[header + i], buf[header + i + 1], buf[header + i + 2]);
        }
      }
      lastDdp = millis();
      ddpEverSeen = true;
    }
    len = ddpUdp.parsePacket();
  }
}

bool wledActive() {
  return ddpEverSeen && (millis() - lastDdp < DDP_TIMEOUT);
}

// ---- Wireless updates ----
bool otaReady = false;

void handleOTA() {
  if (!otaReady && WiFi.status() == WL_CONNECTED) {
    ArduinoOTA.setHostname(OTA_NAME);
    ArduinoOTA.onStart([]() {
      FastLED.clear(true);       // lights off while the new sketch is loading
    });
    ArduinoOTA.begin();
    ddpUdp.begin(DDP_PORT);     // start listening for WLED
    syncUdp.begin(SYNC_PORT);   // leader/follower sync over the network
    otaReady = true;
  }
  if (otaReady) ArduinoOTA.handle();
}

void checkButton() {
  bool now = digitalRead(BUTTON_PIN);
  if (lastButton == HIGH && now == LOW && millis() - lastPress > 250) {  // debounced press
    if (ENABLE_MODE_BUTTON) mode = (mode + 1) % NUM_MODES;
    else mode = (mode == 1) ? 4 : (mode == 4) ? 5 : (mode == 5) ? 6 : 1;   // chase -> bounce -> red/white/pink -> red/white/red/pink
    lastPress = millis();
  }
  lastButton = now;
}

void runLocalAnimation() {
  checkButton();
  if (millis() - lastStep >= CHASE_SPEED) {
    offset = (offset + 1) % (12 * BAND);  // 12 bands covers the 2-, 3- and 4-band chases
    lastStep = millis();
  }
  if (millis() - lastSlowStep >= SLOW_CHASE_SPEED) {
    slowOffset = (slowOffset + 1) % (2 * BAND);
    lastSlowStep = millis();
  }
  // Mode 4: the chase runs one way until a band has crossed the whole door, then reverses
  if (millis() - lastBounceStep >= BOUNCE_SPEED) {
    int next = bouncePos + bounceDir;
    if (next < 0 || next > PATH_LEN) { bounceDir = -bounceDir; next = bouncePos + bounceDir; }
    bouncePos = next;
    lastBounceStep = millis();
  }
  fadeVal = beatsin8(10);     // ~6 s per full fade cycle

  // Mode 2: off -> full green -> off -> full red -> off ...
  unsigned long t = millis() % (2UL * BREATHE_TIME);
  breatheRed = (t >= BREATHE_TIME);
  uint8_t phase = ((t % BREATHE_TIME) * 256UL) / BREATHE_TIME;  // 0-255 across one color
  float wave = (1.0f - cosf(phase * 2.0f * PI / 256.0f)) / 2.0f;  // 0 -> 1 -> 0, smooth
  breatheVal = (uint8_t)(wave * wave * 255.0f);  // squared so the fade looks even to the eye
}

// Where segment s of this strip sits along the whole door path (0 = start)
bool startsPath() { return IS_LEADER == LEADER_STARTS_PATH; }
int pathPos(int s) { return startsPath() ? s : PATH_LEN - 1 - s; }

// Fill one strip's LEDs. isStart = this is the strip where the door path begins.
void renderStrip(CRGB *out, bool isStart, bool fromWled) {
  for (int s = 0; s < NUM_SEGMENTS; s++) {
    CRGB c;
    uint8_t w = 0;               // brightness for this segment's white LEDs
    int p = isStart ? s : PATH_LEN - 1 - s;   // position along the whole door path
    if (fromWled) {
      if (ddpFullPath) {
        // WLED sends this board the whole path (one-box setup)
        c = (isStart || p >= NUM_SEGMENTS) ? ddpColors[p] : CRGB::Black;
      } else if (isStart) {
        c = ddpColors[s];
      } else {
        // WLED sends the end strip only the rest of the path
        c = (p >= NUM_SEGMENTS) ? ddpColors[p - NUM_SEGMENTS] : CRGB::Black;
      }
      if (!isStart && p < NUM_SEGMENTS) c = CRGB::Black;  // overlap: the start strip lights this spot
    } else if (mode == 0) {
      c = blend(CRGB::Red, CRGB::Green, fadeVal);
    } else if (mode == 2) {
      c = breatheRed ? CRGB(breatheVal, 0, 0) : CRGB(0, breatheVal, 0);
    } else if (mode == 5) {
      // Red, white, pink bands chasing around the door; white uses the strip's real white LEDs
      int band = ((p + 2 * 3 * BAND * 10 - offset) / BAND) % 3;
      if (band == 0) c = CRGB::Red;
      else if (band == 1) { c = CRGB::Black; w = WHITE_LEVEL; }
      else { c = PINK; w = PINK_WHITE; }
    } else if (mode == 6) {
      // Red on both sides of each white and each pink: red, white, red, pink, repeating
      int band = ((p + 24 * BAND - offset) / BAND) % 4;
      if (band == 1) { c = CRGB::Black; w = WHITE_LEVEL; }
      else if (band == 3) { c = PINK; w = PINK_WHITE; }
      else c = CRGB::Red;
    } else if (mode == 4) {
      c = (((p - bouncePos + 40 * BAND) / BAND) % 2) ? CRGB::Green : CRGB::Red;  // same bands as the chase
    } else if (mode == 3) {
      c = (((p + 6 * BAND - slowOffset) / BAND) % 2) ? CRGB::Green : CRGB::Red;
    } else {
      c = (((p + 12 * BAND - offset) / BAND) % 2) ? CRGB::Green : CRGB::Red;
    }
    int rgbChip = RGB_FIRST ? s * 2     : s * 2 + 1;
    int cctChip = RGB_FIRST ? s * 2 + 1 : s * 2;
    out[rgbChip] = c;
    out[cctChip] = CRGB(w, w, 0); // warm + cool white (off unless a mode asks for white)
  }
}

void render() {
  bool fromWled = wledActive();
  renderStrip(leds, startsPath(), fromWled);
  // The leader also drives the OTHER strip on DATA_PIN2, for a one-box setup.
  // With two boards, nothing is wired to that pin, so this does no harm.
  if (IS_LEADER) renderStrip(leds2, !startsPath(), fromWled);

  // Only resend when the colors change (plus once a second to clear any glitch).
  // Fewer frames on the data wire means fewer chances for a stray white flash.
  static CRGB lastFrame[2 * NUM_ICS];
  static unsigned long lastShow = 0;
  if (memcmp(lastFrame, leds, sizeof(leds)) != 0 ||
      memcmp(lastFrame + NUM_ICS, leds2, sizeof(leds2)) != 0 || millis() - lastShow > 1000) {
    FastLED.show();
    memcpy(lastFrame, leds, sizeof(leds));
    memcpy(lastFrame + NUM_ICS, leds2, sizeof(leds2));
    lastShow = millis();
  }
}

// Save the one-time setup values (if any), then load the board's settings
void loadSettings() {
  Preferences prefs;
  prefs.begin("lights", false);
  if (strlen(SETUP_WIFI_SSID) > 0) {
    prefs.putString("ssid", SETUP_WIFI_SSID);
    prefs.putString("pass", SETUP_WIFI_PASS);
  }
  if (SETUP_ROLE >= 0) prefs.putBool("leader", SETUP_ROLE == 1);
  wifiSsid = prefs.getString("ssid", "");
  wifiPass = prefs.getString("pass", "");
  isLeader = prefs.getBool("leader", true);
  prefs.end();
}

// Check GitHub for newer firmware and install it (the board restarts afterward)
unsigned long lastUpdateCheck = 0;
bool firstCheckDone = false;
void checkForUpdate() {
  if (WiFi.status() != WL_CONNECTED) return;
  unsigned long wait = firstCheckDone ? UPDATE_CHECK_MS : 30000UL;   // first check 30 s after start
  if (millis() - lastUpdateCheck < wait) return;
  lastUpdateCheck = millis();
  firstCheckDone = true;

  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  http.setTimeout(8000);
  if (!http.begin(client, UPDATE_URL_BASE "version.txt")) return;
  int code = http.GET();
  long latest = (code == 200) ? http.getString().toInt() : 0;
  http.end();
  if (latest <= FW_VERSION) return;

  FastLED.clear(true);                    // lights off while the new firmware downloads
  httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  httpUpdate.rebootOnUpdate(true);
  httpUpdate.update(client, UPDATE_URL_BASE "firmware.bin");
}

void setup() {
  loadSettings();
  // If red and green come out swapped or blue, change RGB to GRB or BRG
  FastLED.addLeds<WS2811, DATA_PIN, RGB>(leds, NUM_ICS);
  FastLED.addLeds<WS2811, DATA_PIN2, RGB>(leds2, NUM_ICS);
  FastLED.setBrightness(BRIGHTNESS);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  setupRadio();
}

void loop() {
  handleOTA();
  checkForUpdate();
  if (otaReady) readDdp();

  if (IS_LEADER) {
    runLocalAnimation();
    if (millis() - lastSend >= 20) {           // send state 50x per second
      SyncMsg msg = {0xA5, mode, offset, fadeVal, breatheVal, breatheRed, slowOffset, bouncePos};
      esp_now_send(broadcastAddr, (uint8_t *)&msg, sizeof(msg));
      if (otaReady) {                          // same message over Wi-Fi, reaches the follower via the router
        syncUdp.beginPacket(WiFi.broadcastIP(), SYNC_PORT);
        syncUdp.write((uint8_t *)&msg, sizeof(msg));
        syncUdp.endPacket();
      }
      lastSend = millis();
    }
  } else {
    if (otaReady) {                            // sync message over Wi-Fi
      int n = syncUdp.parsePacket();
      while (n > 0) {
        uint8_t buf[32];
        int len = syncUdp.read(buf, sizeof(buf));
        if (len == sizeof(SyncMsg) && buf[0] == 0xA5) { memcpy(&rxMsg, buf, sizeof(SyncMsg)); gotMsg = true; }
        n = syncUdp.parsePacket();
      }
    }
    if (gotMsg) {
      gotMsg = false;
      mode = rxMsg.mode;
      offset = rxMsg.offset;
      fadeVal = rxMsg.fade;
      breatheVal = rxMsg.breathe;
      breatheRed = rxMsg.isRed;
      slowOffset = rxMsg.slowOffset;
      bouncePos = rxMsg.bouncePos;
      lastRx = millis();
    } else if (millis() - lastRx > 2000) {
      runLocalAnimation();                     // leader not heard: keep going on our own
    }
  }

  render();
  delay(10);
}
