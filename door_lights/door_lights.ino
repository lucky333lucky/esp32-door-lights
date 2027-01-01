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
//
// HOME ASSISTANT: the leader connects to an MQTT broker and shows up in Home Assistant by itself
// as "Door Lights" (on/off, brightness, and every mode as an effect). Open http://<leader's IP>/
// in a browser once to type in the broker address, user name and password; they are saved on
// the board, not in this repository. The BOOT button and the self-updates work as before.

// Give each LED output a bigger buffer while Wi-Fi is on, so Wi-Fi activity
// can't interrupt the data mid-frame (that shows up as random white spots).
#define FASTLED_RMT_MEM_BLOCKS_NETWORK_MODE 4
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
#include <WebServer.h>
#include <PubSubClient.h>

// ---- One-time setup values (leave empty in the published firmware) ----
#define SETUP_WIFI_SSID  ""
#define SETUP_WIFI_PASS  ""
#define SETUP_ROLE       -1      // 1 = leader, 0 = follower, -1 = keep what the board has saved

// ---- Self-updates ----
#ifndef FW_VERSION
#define FW_VERSION 0         // set by the online build; 0 = hand-uploaded copy
#endif
#define UPDATE_URL_BASE "https://github.com/lucky333lucky/esp32-door-lights/releases/latest/download/"
#define UPDATE_CHECK_MS (5UL * 60UL * 1000UL)   // no longer used: updates come from the Push update button

bool isLeader = true;          // loaded from the board's saved settings at startup
String wifiSsid, wifiPass;
#define IS_LEADER isLeader

// ---- Type your Wi-Fi details here (2.4 GHz network) ----
#define OTA_NAME      (IS_LEADER ? "lights-leader" : "lights-follower")
#define ONE_BOX       1       // 1 = one board drives both strips (no follower). 0 = two-board setup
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
#define NUM_MODES     14      // 5 = red/white/pink, 6 = red/white/red/pink, 7 = red/white/pink wipe, 9 = rainbow,
                              // 10 = rainbow sparkle, 11 = rainbow comets, 12 = rainbow breathe, 13 = confetti
                              // (0-4 and 8 were the red/green modes, now removed; their numbers stay unused)
#define RAINBOW_SPEED 80      // mode 9: ms per small color step (lower = faster; about 20 s per full trip around the color wheel)
#define WIPE_SPEED    40      // modes 7-8: ms per segment as a color fills the door (lower = faster; about 3.6 s per pass)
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
  uint8_t on;          // 1 = lights on, 0 = off (set from Home Assistant)
  uint8_t bri;         // brightness 1-255 (set from Home Assistant)
  uint8_t wipePos;     // modes 7-8: how far the new color has filled the path
  uint8_t wipeStage;   // modes 7-8: which pass we're on (color and direction)
  uint8_t updateSeq;   // goes up by one each time "Update now" is pressed in Home Assistant
  uint8_t hue;         // mode 9: where the rainbow is on the color wheel
};

// ---- Home Assistant (MQTT) ----
#define MQTT_BASE        "door_lights"
#define MQTT_RETRY_MS    15000UL     // wait between connection attempts
const char *EFFECTS[NUM_MODES] = {
  "Red/green fade", "Red/green chase", "Red/green breathe", "Red/green slow chase",
  "Red/green bounce", "Red, white and pink", "Red, white, red and pink",
  "Red, white and pink wipe", "Red/green wipe", "Rainbow",
  "Rainbow sparkle", "Rainbow comets", "Rainbow breathe", "Confetti"
};
// Modes that are offered (by the BOOT button and in Home Assistant)
bool modeEnabled(uint8_t m) { return m == 5 || m == 6 || m == 7 || m >= 9; }

// Random effects keep a little state per segment along the door path
uint8_t sparkle[2 * NUM_SEGMENTS];   // mode 10: white twinkle brightness per segment
CRGB confetti[2 * NUM_SEGMENTS];     // mode 13: colored dots that fade out
unsigned long lastFxStep = 0;


bool lightOn = true;
uint8_t userBri = BRIGHTNESS;
String mqttHost, mqttUser, mqttPass;
uint16_t mqttPort = 1883;
WiFiClient mqttNet;
PubSubClient mqtt(mqttNet);
WebServer web(80);
unsigned long lastMqttTry = 0;
unsigned long mqttRetryMs = MQTT_RETRY_MS;
bool stateDirty = true;      // state needs publishing to Home Assistant
bool saveDirty = false;      // on/off, brightness and mode need saving on the board
unsigned long lastChange = 0;
void markChanged() { stateDirty = true; saveDirty = true; lastChange = millis(); }

// ---- Update health (shown on the board's web page and in Home Assistant) ----
#define UPDATE_FAILS_BEFORE_RESTART 3        // failed checks in a row before the board restarts itself
#define MIN_UPTIME_BEFORE_RESTART (15UL * 60UL * 1000UL)   // never restart more than about every 15 minutes
uint8_t updateSeq = 0;
bool seenUpdateSeq = false;
bool forceUpdateCheck = false;
unsigned long lastCheckAt = 0;       // millis() of the last finished check, 0 = none yet
String lastCheckResult = "not checked yet";
uint8_t failsInARow = 0;
unsigned long lastHealthPublish = 0;

CRGB leds[NUM_ICS];
CRGB leds2[NUM_ICS];            // the other strip, driven only in a one-box setup
CRGB ddpColors[2 * NUM_SEGMENTS];   // latest colors from WLED, one per segment along the path
bool ddpFullPath = false;      // true when WLED sends this board the whole path
unsigned long lastDdp = 0;
bool ddpEverSeen = false;
WiFiUDP ddpUdp;
uint8_t mode = 9;             // starting mode: rainbow
uint8_t hue = 0;
unsigned long lastHueStep = 0;
uint8_t offset = 0;
uint8_t fadeVal = 0;
uint8_t breatheVal = 0;
uint8_t breatheRed = 0;
uint8_t slowOffset = 0;
unsigned long lastSlowStep = 0;
uint8_t bouncePos = 0;
int8_t bounceDir = 1;
unsigned long lastBounceStep = 0;
uint8_t wipePos = 0;
uint8_t wipeStage = 0;
unsigned long lastWipeStep = 0;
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
    startWebSetup();            // health page (and, on the leader, the Home Assistant setup)
    otaReady = true;
  }
  if (otaReady) ArduinoOTA.handle();
}

void checkButton() {
  bool now = digitalRead(BUTTON_PIN);
  if (lastButton == HIGH && now == LOW && millis() - lastPress > 250) {  // debounced press
    // rainbow -> sparkle -> comets -> breathe -> confetti -> red/white/pink -> red/white/red/pink -> wipe -> rainbow
    mode = (mode == 9) ? 10 : (mode == 10) ? 11 : (mode == 11) ? 12 : (mode == 12) ? 13 :
           (mode == 13) ? 5 : (mode == 5) ? 6 : (mode == 6) ? 7 : 9;
    lastPress = millis();
    markChanged();              // let Home Assistant know about the new mode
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
  // Modes 7-8: a new color fills the door from one end, then the next color fills back from the other end
  if (millis() - lastWipeStep >= WIPE_SPEED) {
    wipePos++;
    if (wipePos > PATH_LEN) { wipePos = 0; wipeStage = (wipeStage + 1) % 6; }
    lastWipeStep = millis();
  }
  // Mode 9: slowly turn the rainbow around the color wheel
  if (millis() - lastHueStep >= RAINBOW_SPEED) { hue++; lastHueStep = millis(); }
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
    } else if (mode == 7) {
      // Wipes: each pass fills the door with the next color, alternating direction
      int n = 3;                                        // red, white, pink
      bool forward = (wipeStage % 2) == 0;
      bool covered = forward ? (p < wipePos) : (p >= PATH_LEN - wipePos);
      int idx = covered ? (wipeStage % n) : ((wipeStage + n - 1) % n);
      if (idx == 0) c = CRGB::Red;
      else if (idx == 1) { c = CRGB::Black; w = WHITE_LEVEL; }
      else { c = PINK; w = PINK_WHITE; }
    } else if (mode == 10) {
      // Rainbow sparkle: the flowing rainbow with random white twinkles from the real white LEDs
      c = CHSV(hue + (p * 256) / PATH_LEN, 255, 255);
      w = sparkle[p];
      if (w > 40) c.nscale8(255 - w);      // let the white show through
    } else if (mode == 11) {
      // Rainbow comets: two color-changing comets race around the door with fading tails
      c = CRGB::Black;
      for (int k = 0; k < 2; k++) {
        int head = (wipePos + k * (PATH_LEN / 2)) % PATH_LEN;
        int behind = (head - p + PATH_LEN) % PATH_LEN;
        if (behind < 14) {
          CRGB t = CHSV(hue + k * 128 + behind * 6, 255, 255);
          t.nscale8(255 - behind * 18);
          c += t;
        }
      }
    } else if (mode == 12) {
      // Rainbow breathe: the whole door slowly fades in and out, a new color each breath
      c = CHSV(hue * 3, 255, 255);
      c.nscale8(breatheVal);
    } else if (mode == 13) {
      // Confetti: random bursts of color that pop up and fade away
      c = confetti[p];
    } else {
      // Rainbow: the whole color wheel spread once around the door, slowly flowing
      c = CHSV(hue + (p * 256) / PATH_LEN, 255, 255);
    }
    int rgbChip = RGB_FIRST ? s * 2     : s * 2 + 1;
    int cctChip = RGB_FIRST ? s * 2 + 1 : s * 2;
    out[rgbChip] = c;
    out[cctChip] = CRGB(w, w, 0); // warm + cool white (off unless a mode asks for white)
  }
}

// Advance the random effects (each board makes its own random, which looks the same from the street)
void updateRandomFx() {
  if (millis() - lastFxStep < 20) return;
  lastFxStep = millis();
  for (int i = 0; i < PATH_LEN; i++) {
    sparkle[i] = (sparkle[i] > 12) ? sparkle[i] - 12 : 0;     // twinkles fade
    confetti[i].nscale8(240);                                // dots fade
  }
  if (esp_random() % 3 == 0) sparkle[esp_random() % PATH_LEN] = 220;   // new twinkle
  if (esp_random() % 2 == 0) {                                          // new confetti dot
    int i = esp_random() % PATH_LEN;
    confetti[i] += CRGB(CHSV(hue + (esp_random() % 64), 200, 255));
  }
}

void render() {
  bool fromWled = wledActive();
  renderStrip(leds, startsPath(), fromWled);
  // The leader also drives the OTHER strip on DATA_PIN2, for a one-box setup.
  // With two boards, nothing is wired to that pin, so this does no harm.
  if (IS_LEADER) renderStrip(leds2, !startsPath(), fromWled);

  // Only resend when the colors change (plus every quarter second to clear any glitch).
  // Fewer frames on the data wire means fewer chances for a stray white flash.
  static CRGB lastFrame[2 * NUM_ICS];
  static unsigned long lastShow = 0;
  static uint8_t lastBri = 255;
  uint8_t bri = lightOn ? userBri : 0;     // off = everything dark, including the white LEDs
  if (memcmp(lastFrame, leds, sizeof(leds)) != 0 ||
      memcmp(lastFrame + NUM_ICS, leds2, sizeof(leds2)) != 0 || bri != lastBri ||
      millis() - lastShow > 250) {
    FastLED.setBrightness(bri);
    lastBri = bri;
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
  mqttHost = prefs.getString("mqttHost", "");
  mqttPort = prefs.getUShort("mqttPort", 1883);
  mqttUser = prefs.getString("mqttUser", "");
  mqttPass = prefs.getString("mqttPass", "");
  lightOn  = prefs.getBool("on", true);
  userBri  = prefs.getUChar("bri", BRIGHTNESS);
  if (userBri == 0) userBri = BRIGHTNESS;
  uint8_t savedMode = prefs.getUChar("mode", 1);
  mode = (savedMode < NUM_MODES && modeEnabled(savedMode)) ? savedMode : 9;
  prefs.end();
}

// Remember on/off, brightness and mode across power cuts (written a few seconds after a change)
void saveLightState() {
  if (!saveDirty || millis() - lastChange < 5000) return;
  Preferences prefs;
  prefs.begin("lights", false);
  prefs.putBool("on", lightOn);
  prefs.putUChar("bri", userBri);
  prefs.putUChar("mode", mode);
  prefs.end();
  saveDirty = false;
}

// ---- Home Assistant over MQTT (leader only) ----
// Small helpers to read the JSON that Home Assistant sends, e.g.
// {"state":"ON","brightness":180,"effect":"Red/green chase"}
String jsonString(const String &msg, const char *key) {
  String k = String("\"") + key + "\"";
  int i = msg.indexOf(k);
  if (i < 0) return "";
  i = msg.indexOf(':', i + k.length());
  if (i < 0) return "";
  i = msg.indexOf('"', i);
  if (i < 0) return "";
  int j = msg.indexOf('"', i + 1);
  return (j < 0) ? "" : msg.substring(i + 1, j);
}

long jsonNumber(const String &msg, const char *key) {
  String k = String("\"") + key + "\"";
  int i = msg.indexOf(k);
  if (i < 0) return -1;
  i = msg.indexOf(':', i + k.length());
  if (i < 0) return -1;
  return msg.substring(i + 1).toInt();
}

void onMqttMessage(char *topic, byte *payload, unsigned int len) {
  String msg;
  msg.reserve(len);
  for (unsigned int i = 0; i < len; i++) msg += (char)payload[i];

  if (String(topic) == MQTT_BASE "/cmd") {
    if (msg == "update") {               // "Update now" button in Home Assistant
      forceUpdateCheck = true;
      updateSeq++;                       // tells the other board to check too
      lastCheckResult = "checking now...";
      stateDirty = true;
    }
    return;
  }

  String state = jsonString(msg, "state");
  if (state == "ON") lightOn = true;
  else if (state == "OFF") lightOn = false;

  long b = jsonNumber(msg, "brightness");
  if (b > 0) userBri = (b > 255) ? 255 : (uint8_t)b;

  String fx = jsonString(msg, "effect");
  for (uint8_t m = 0; m < NUM_MODES; m++) {
    if (modeEnabled(m) && fx == EFFECTS[m]) { mode = m; break; }
  }
  markChanged();
}

void publishDiscovery() {
  String d = "{\"name\":null,\"unique_id\":\"door_lights\",\"icon\":\"mdi:door\","
             "\"schema\":\"json\",\"command_topic\":\"" MQTT_BASE "/set\","
             "\"state_topic\":\"" MQTT_BASE "/state\",\"availability_topic\":\"" MQTT_BASE "/status\","
             "\"brightness\":true,\"supported_color_modes\":[\"brightness\"],\"effect\":true,\"effect_list\":[";
  bool firstFx = true;
  for (uint8_t m = 0; m < NUM_MODES; m++) {
    if (!modeEnabled(m)) continue;
    if (!firstFx) d += ",";
    firstFx = false;
    d += "\""; d += EFFECTS[m]; d += "\"";
  }
  d += "],\"device\":{\"identifiers\":[\"door_lights\"],\"name\":\"Door Lights\","
       "\"manufacturer\":\"DIY\",\"model\":\"ESP32 + WS2811 strips\",\"sw_version\":\"v";
  d += String(FW_VERSION);
  d += "\"}}";
  mqtt.publish("homeassistant/light/" MQTT_BASE "/config", d.c_str(), true);

  const char *dev = ",\"availability_topic\":\"" MQTT_BASE "/status\",\"device\":{\"identifiers\":[\"door_lights\"]}}";
  // "Push update": Home Assistant downloads the newest firmware to the Pi, then tells the boards to update
  String b = "{\"name\":\"Push update\",\"unique_id\":\"door_lights_update\",\"icon\":\"mdi:upload\","
             "\"command_topic\":\"" MQTT_BASE "/cmd\",\"payload_press\":\"push\"";
  b += dev;
  mqtt.publish("homeassistant/button/" MQTT_BASE "_update/config", b.c_str(), true);

  String u = "{\"name\":\"Update status\",\"unique_id\":\"door_lights_update_status\",\"icon\":\"mdi:cloud-download\","
             "\"entity_category\":\"diagnostic\",\"state_topic\":\"" MQTT_BASE "/health\","
             "\"value_template\":\"{{ value_json.update }}\"";
  u += dev;
  mqtt.publish("homeassistant/sensor/" MQTT_BASE "_update_status/config", u.c_str(), true);

  String r = "{\"name\":\"Wi-Fi signal\",\"unique_id\":\"door_lights_rssi\",\"device_class\":\"signal_strength\","
             "\"unit_of_measurement\":\"dBm\",\"state_class\":\"measurement\",\"entity_category\":\"diagnostic\","
             "\"state_topic\":\"" MQTT_BASE "/health\",\"value_template\":\"{{ value_json.rssi }}\"";
  r += dev;
  mqtt.publish("homeassistant/sensor/" MQTT_BASE "_rssi/config", r.c_str(), true);
}

void publishState() {
  String s = "{\"state\":\"";
  s += lightOn ? "ON" : "OFF";
  s += "\",\"color_mode\":\"brightness\",\"brightness\":";
  s += String(userBri);
  s += ",\"effect\":\"";
  s += EFFECTS[(mode < NUM_MODES && modeEnabled(mode)) ? mode : 9];
  s += "\"}";
  if (mqtt.publish(MQTT_BASE "/state", s.c_str(), true)) stateDirty = false;
}

void handleMqtt() {
  if (!IS_LEADER || mqttHost.length() == 0 || WiFi.status() != WL_CONNECTED) return;
  if (!mqtt.connected()) {
    if (lastMqttTry != 0 && millis() - lastMqttTry < mqttRetryMs) return;
    lastMqttTry = millis();
    mqtt.setServer(mqttHost.c_str(), mqttPort);
    mqtt.setBufferSize(1024);
    mqtt.setCallback(onMqttMessage);
    mqtt.setSocketTimeout(5);    // seconds to wait for the broker to answer
    bool ok = mqtt.connect("door-lights", mqttUser.c_str(), mqttPass.c_str(),
                           MQTT_BASE "/status", 0, true, "offline");
    if (!ok) {
      // Each failed try can pause the lights for a moment, so wait longer between tries
      mqttRetryMs = (mqttRetryMs >= 300000UL) ? 300000UL : mqttRetryMs * 2;
      return;
    }
    mqttRetryMs = MQTT_RETRY_MS;
    mqtt.publish(MQTT_BASE "/status", "online", true);
    publishDiscovery();
    mqtt.subscribe(MQTT_BASE "/set");
    mqtt.subscribe(MQTT_BASE "/cmd");
    lastHealthPublish = 0;
    stateDirty = true;
  }
  mqtt.loop();
  if (stateDirty) { publishState(); publishHealth(); }
  if (millis() - lastHealthPublish > 60000UL || lastHealthPublish == 0) publishHealth();
}

String jsonSafe(String t) { t.replace("\\", "/"); t.replace("\"", "'"); return t; }

void publishHealth() {
  String h = "{\"update\":\"";
  h += jsonSafe(lastCheckResult);
  h += "\",\"rssi\":";
  h += String(WiFi.RSSI());
  h += ",\"fw\":";
  h += String(FW_VERSION);
  h += "}";
  if (mqtt.publish(MQTT_BASE "/health", h.c_str(), true)) lastHealthPublish = millis();
}

// ---- Setup page for Home Assistant (http://<leader's IP>/) ----
String htmlEscape(const String &s) {
  String o;
  for (unsigned int i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '&') o += "&amp;";
    else if (c == '<') o += "&lt;";
    else if (c == '>') o += "&gt;";
    else if (c == '"') o += "&quot;";
    else o += c;
  }
  return o;
}

void sendSetupPage(const char *note) {
  String p = "<!DOCTYPE html><html><head><meta name=viewport content='width=device-width,initial-scale=1'>"
             "<title>Door Lights</title><style>body{font-family:sans-serif;max-width:420px;margin:24px auto;padding:0 16px}"
             "label{display:block;margin-top:12px}input{width:100%;padding:8px;font-size:16px;box-sizing:border-box}"
             "button{margin-top:16px;padding:10px 16px;font-size:16px}.s{color:#555}</style></head><body>"
             "<h2>Door Lights</h2>";
  if (note && note[0]) { p += "<p><b>"; p += note; p += "</b></p>"; }
  p += "<p class=s>Firmware v" + String(FW_VERSION) + " &middot; ";
  p += IS_LEADER ? "lead board" : "second board";
  if (IS_LEADER) {
    p += " &middot; Home Assistant: ";
    p += mqtt.connected() ? "connected" : (mqttHost.length() ? "not connected" : "not set up");
  }
  p += "</p><h3>Health</h3><p class=s>";
  p += "Last update check: " + htmlEscape(lastCheckResult);
  if (lastCheckAt) p += " (" + String((millis() - lastCheckAt) / 60000UL) + " min ago)";
  p += "<br>Failed checks in a row: " + String(failsInARow);
  p += "<br>Wi-Fi signal: " + String(WiFi.RSSI()) + " dBm (above -67 is good, below -75 is weak)";
  p += "<br>Free memory: " + String(ESP.getFreeHeap() / 1024) + " KB, largest block " + String(ESP.getMaxAllocHeap() / 1024) + " KB";
  p += "<br>Running for: " + String(millis() / 3600000UL) + " h " + String((millis() / 60000UL) % 60) + " min</p>";
  if (!IS_LEADER) { p += "</body></html>"; web.send(200, "text/html", p); return; }
  p += "<h3>Home Assistant</h3><form method=POST action=/save>"
       "<label>MQTT broker address<input name=host value=\"" + htmlEscape(mqttHost) + "\" placeholder=192.168.1.50></label>"
       "<label>Port<input name=port value=\"" + String(mqttPort) + "\"></label>"
       "<label>User name<input name=user value=\"" + htmlEscape(mqttUser) + "\" autocomplete=off></label>"
       "<label>Password<input name=pass type=password autocomplete=new-password placeholder=\"";
  p += mqttPass.length() ? "(saved - leave empty to keep)" : "";
  p += "\"></label><button>Save</button></form></body></html>";
  web.send(200, "text/html", p);
}

void startWebSetup() {
  web.on("/", HTTP_GET, []() { sendSetupPage(""); });
  web.on("/save", HTTP_POST, []() {
    if (!IS_LEADER) { web.send(404, "text/plain", "Not found"); return; }
    Preferences prefs;
    prefs.begin("lights", false);
    mqttHost = web.arg("host"); mqttHost.trim();
    long port = web.arg("port").toInt();
    mqttPort = (port > 0 && port < 65536) ? (uint16_t)port : 1883;
    mqttUser = web.arg("user"); mqttUser.trim();
    if (web.arg("pass").length() > 0) mqttPass = web.arg("pass");
    prefs.putString("mqttHost", mqttHost);
    prefs.putUShort("mqttPort", mqttPort);
    prefs.putString("mqttUser", mqttUser);
    prefs.putString("mqttPass", mqttPass);
    prefs.end();
    mqtt.disconnect();
    lastMqttTry = 0;               // try the new settings right away
    mqttRetryMs = MQTT_RETRY_MS;
    sendSetupPage("Saved. Reload this page in a few seconds to see if it connected.");
  });
  web.begin();
}

// Check GitHub for newer firmware and install it (the board restarts afterward)
unsigned long lastUpdateCheck = 0;
bool firstCheckDone = false;
void noteCheck(bool ok, const String &result) {
  lastCheckAt = millis();
  lastCheckResult = result;
  failsInARow = ok ? 0 : failsInARow + 1;
  stateDirty = true;                    // send the new status to Home Assistant
  // Repeated failures usually mean the board is short on memory for the secure connection.
  // A restart clears that; the next check runs 30 s after starting.
  if (failsInARow >= UPDATE_FAILS_BEFORE_RESTART && millis() > MIN_UPTIME_BEFORE_RESTART) {
    delay(200);
    ESP.restart();
  }
}

// Two places to fetch updates from: GitHub releases, and a copy on the repo's "firmware" branch
// (served by different servers), so one being unreachable doesn't block updates.
// First choice: a copy that Home Assistant keeps on your own network (plain HTTP, no internet needed).
#define LOCAL_UPDATE_BASE "http://192.168.1.50:8123/local/door_lights/"
const char *UPDATE_SOURCES[] = {
  LOCAL_UPDATE_BASE,
  "https://github.com/lucky333lucky/esp32-door-lights/releases/latest/download/",
  "https://raw.githubusercontent.com/lucky333lucky/esp32-door-lights/firmware/"
};

// Read the latest version number from one source. Returns 0 and sets why on failure.
long fetchLatest(const char *base, String &why) {
  WiFiClientSecure client;
  client.setInsecure();
  WiFiClient plain;
  bool local = strncmp(base, "http://", 7) == 0;
  HTTPClient http;
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  http.setTimeout(8000);
  String url = String(base) + "version.txt";
  bool started = local ? http.begin(plain, url) : http.begin(client, url);
  if (!started) { why = "could not start"; return 0; }
  int code = http.GET();
  String body = (code == 200) ? http.getString() : "";
  char tlsErr[100] = "";
  if (!local) client.lastError(tlsErr, sizeof(tlsErr));
  http.end();
  if (code == 200) return body.toInt();
  if (code < 0) {
    why = HTTPClient::errorToString(code);
    if (tlsErr[0]) { why += ", "; why += tlsErr; }
  } else {
    why = "answered " + String(code);
  }
  return 0;
}

void checkForUpdate() {
  if (WiFi.status() != WL_CONNECTED) return;
  // Updates happen only when you press "Push update" in Home Assistant (no checking on a timer),
  // plus one check 30 s after the board starts, as a way back if Home Assistant is ever down.
  bool bootCheck = !firstCheckDone && millis() - lastUpdateCheck >= 30000UL;
  if (!forceUpdateCheck && !bootCheck) return;
  forceUpdateCheck = false;
  lastUpdateCheck = millis();
  firstCheckDone = true;

  String report;
  for (const char *base : UPDATE_SOURCES) {
    String why;
    long latest = fetchLatest(base, why);
    bool isRaw = strstr(base, "raw.") != nullptr;
    bool isLocal = strncmp(base, "http://", 7) == 0;
    const char *name = isLocal ? "Home Assistant" : isRaw ? "copy" : "GitHub";
    if (latest <= 0) {                          // this source failed: try the next one
      if (report.length()) report += "; ";
      report += String(name) + ": " + why;
      continue;
    }
    if (latest <= FW_VERSION) { noteCheck(true, "up to date (latest is v" + String(latest) + ")"); return; }

    FastLED.clear(true);                    // lights off while the new firmware downloads
    WiFiClientSecure client;
    client.setInsecure();
    WiFiClient plain;
    httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
    httpUpdate.rebootOnUpdate(true);
    t_httpUpdate_return r = isLocal ? httpUpdate.update(plain, String(base) + "firmware.bin")
                                    : httpUpdate.update(client, String(base) + "firmware.bin");
    // Only reached if the update did not install (a good update restarts the board)
    if (report.length()) report += "; ";
    report += String(name) + ": v" + String(latest) + " download failed (" + httpUpdate.getLastErrorString() + ")";
  }
  IPAddress ip;
  report += WiFi.hostByName("github.com", ip) ? " [DNS ok]" : " [DNS failed]";
  noteCheck(false, "could not update - " + report);
}

void setup() {
  loadSettings();
  // If red and green come out swapped or blue, change RGB to GRB or BRG
  FastLED.addLeds<WS2811, DATA_PIN, RGB>(leds, NUM_ICS);
  FastLED.addLeds<WS2811, DATA_PIN2, RGB>(leds2, NUM_ICS);
  FastLED.setBrightness(lightOn ? userBri : 0);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  setupRadio();
}

void loop() {
  handleOTA();
  checkForUpdate();
  if (otaReady) readDdp();
  if (otaReady) web.handleClient();
  if (IS_LEADER && otaReady) {
    handleMqtt();
    saveLightState();
  }

  if (IS_LEADER) {
    runLocalAnimation();
    // ONE_BOX: this board drives both strips itself, so there's no follower to talk to.
    // Not sending 100 sync packets a second keeps Wi-Fi quiet, which means fewer glitches.
    if (!ONE_BOX && millis() - lastSend >= 20) {  // send state 50x per second
      SyncMsg msg = {0xA5, mode, offset, fadeVal, breatheVal, breatheRed, slowOffset, bouncePos,
                     (uint8_t)(lightOn ? 1 : 0), userBri, wipePos, wipeStage, updateSeq, hue};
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
      lightOn = rxMsg.on;
      if (rxMsg.bri > 0) userBri = rxMsg.bri;
      wipePos = rxMsg.wipePos;
      wipeStage = rxMsg.wipeStage;
      hue = rxMsg.hue;
      // "Update now" pressed on the leader: check GitHub right away (ignore the first message after start)
      if (seenUpdateSeq && rxMsg.updateSeq != updateSeq) forceUpdateCheck = true;
      updateSeq = rxMsg.updateSeq;
      seenUpdateSeq = true;
      lastRx = millis();
    } else if (millis() - lastRx > 2000) {
      runLocalAnimation();                     // leader not heard: keep going on our own
    }
  }

  updateRandomFx();
  render();
  delay(10);
}
