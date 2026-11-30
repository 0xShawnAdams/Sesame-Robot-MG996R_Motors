// Sesame robot - Raspberry Pi Pico (RP2040) + NRF24L01 version
//
// Core:       arduino-pico (Earle Philhower)  https://github.com/earlephilhower/arduino-pico
// Libraries:  RF24 (TMRh20), ArduinoJson v7, Adafruit GFX, Adafruit SSD1306
//             (Servo and Wire are built into the arduino-pico core)
//
// Keeps your existing face-bitmaps.h and movement-sequences.h. Everything WiFi
// related (AP, captive portal, DNS, web server, mDNS, provisioning) is gone.
//
// ---------------------------------------------------------------------------
// RADIO PROTOCOL  (JSON, max 32 bytes per packet - an NRF24 hardware limit)
// ---------------------------------------------------------------------------
// Controller -> Robot (any combination of keys in one packet, if it fits):
//   {"c":"forward"}              run a command ("stop" clears it)
//   {"f":"happy"}                set face only
//   {"c":"wave","f":"happy"}     command + face
//   {"m":3,"v":90}               servo 1-8 to angle (or "m":"<servo name>")
//   {"fd":100,"wc":10}           settings: fd=frameDelay wc=walkCycles
//                                          md=motorCurrentDelay ff=faceFps
// Robot -> Controller (auto-ACK payload, shows state as of the last packet):
//   {"c":"forward","f":"walk"}   (command cut to 8 chars, face to 10 chars)
// ---------------------------------------------------------------------------

#include <SPI.h>
#include <Wire.h>
#include <Servo.h>
#include <RF24.h>
#include <ArduinoJson.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "face-bitmaps.h"
#include "movement-sequences.h"

// --- Radio pins (Pico SPI0) ---
#define NRF_SCK   18
#define NRF_MOSI  19
#define NRF_MISO  16
#define NRF_CSN   17
#define NRF_CE    20
// IRQ not used (polling). Power the module from 3V3 and put a 10uF cap across VCC/GND.

const uint8_t RADIO_ADDRESS[6] = "SESAM";   // must match the controller
#define RADIO_CHANNEL 76                      // 0-125

// If > 0, the current command is cancelled when no packet has arrived for this
// many ms (the controller must then re-send periodically). 0 = disabled.
#define FAILSAFE_MS 0

// After this many ms with no radio/serial activity, the robot performs one
// random action, then another after the same interval, and so on. 0 = disabled.
#define IDLE_ACTION_MS 30000

// --- OLED (I2C0) ---
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
#define OLED_I2C_ADDR 0x3C
#define I2C_SDA 4
#define I2C_SCL 5

// --- Servo pins (GP numbers) ---
const int servoPins[8] = {6, 7, 8, 9, 10, 11, 12, 13};
Servo servos[8];

// Subtrim values for each servo (offset in degrees)
int8_t servoSubtrim[8] = {0, 0, 0, 0, 0, 0, 0, 0};

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
RF24 radio(NRF_CE, NRF_CSN);

// ---------------------------------------------------------------------------
// Global state
// ---------------------------------------------------------------------------
String currentCommand = "";
String currentFaceName = "default";
const unsigned char* const* currentFaceFrames = nullptr;
uint8_t currentFaceFrameCount = 0;
uint8_t currentFaceFrameIndex = 0;
unsigned long lastFaceFrameMs = 0;
int faceFps = 8;
FaceAnimMode currentFaceMode = FACE_ANIM_LOOP;
int8_t faceFrameDirection = 1;
bool faceAnimFinished = false;
int currentFaceFps = 0;
bool idleActive = false;
bool idleBlinkActive = false;
unsigned long nextIdleBlinkMs = 0;
uint8_t idleBlinkRepeatsLeft = 0;

unsigned long lastPacketMs = 0;
unsigned long lastActivityMs = 0;   // last radio packet, serial command, or finished idle action
bool idleActionPending = false;     // true while a self-started action is being run
bool radioReentry = false;

// Animation constants (used by movement-sequences.h)
int frameDelay = 100;
int walkCycles = 10;
int motorCurrentDelay = 20;

struct FaceEntry {
  const char* name;
  const unsigned char* const* frames;
  uint8_t maxFrames;
};

static const uint8_t MAX_FACE_FRAMES = 6;

#define MAKE_FACE_FRAMES(name) \
  const unsigned char* const face_##name##_frames[] = { \
    epd_bitmap_##name, epd_bitmap_##name##_1, epd_bitmap_##name##_2, \
    epd_bitmap_##name##_3, epd_bitmap_##name##_4, epd_bitmap_##name##_5 \
  };

#define X(name) MAKE_FACE_FRAMES(name)
FACE_LIST
#undef X
#undef MAKE_FACE_FRAMES

const FaceEntry faceEntries[] = {
#define X(name) { #name, face_##name##_frames, MAX_FACE_FRAMES },
  FACE_LIST
#undef X
  { "default", face_defualt_frames, MAX_FACE_FRAMES }
};

struct FaceFpsEntry {
  const char* name;
  uint8_t fps;
};

const FaceFpsEntry faceFpsEntries[] = {
  { "walk", 1 }, { "rest", 1 }, { "swim", 1 }, { "dance", 1 }, { "wave", 1 },
  { "point", 5 }, { "stand", 1 }, { "cute", 1 }, { "pushup", 1 }, { "freaky", 1 },
  { "bow", 1 }, { "worm", 1 }, { "shake", 1 }, { "shrug", 1 }, { "dead", 2 },
  { "crab", 1 }, { "idle", 1 }, { "idle_blink", 7 }, { "default", 1 },
  { "happy", 1 }, { "talk_happy", 1 }, { "sad", 1 }, { "talk_sad", 1 },
  { "angry", 1 }, { "talk_angry", 1 }, { "surprised", 1 }, { "talk_surprised", 1 },
  { "sleepy", 1 }, { "talk_sleepy", 1 }, { "love", 1 }, { "talk_love", 1 },
  { "excited", 1 }, { "talk_excited", 1 }, { "confused", 1 }, { "talk_confused", 1 },
  { "thinking", 1 }, { "talk_thinking", 1 },
};

// ---------------------------------------------------------------------------
// Prototypes
// ---------------------------------------------------------------------------
void setServoAngle(uint8_t channel, int angle);
void updateFaceBitmap(const unsigned char* bitmap);
void setFace(const String& faceName);
void setFaceMode(FaceAnimMode mode);
void setFaceWithMode(const String& faceName, FaceAnimMode mode);
void updateAnimatedFace();
void delayWithFace(unsigned long ms);
void enterIdle();
void exitIdle();
void updateIdleBlink();
int getFaceFpsForName(const String& faceName);
bool pressingCheck(String cmd, int ms);
void pollRadio();
void handlePacket(const char* buf, uint8_t len);
void refreshAckPayload();
void handleSerialCli();

// ---------------------------------------------------------------------------
// Radio
// ---------------------------------------------------------------------------
bool initRadio() {
  SPI.setRX(NRF_MISO);
  SPI.setTX(NRF_MOSI);
  SPI.setSCK(NRF_SCK);
  SPI.begin();

  if (!radio.begin(&SPI)) return false;

  radio.setChannel(RADIO_CHANNEL);
  radio.setDataRate(RF24_250KBPS);   // best range/reliability
  radio.setPALevel(RF24_PA_HIGH);
  radio.setCRCLength(RF24_CRC_16);
  radio.setAutoAck(true);
  radio.enableDynamicPayloads();     // JSON packets vary in length
  radio.enableAckPayload();          // robot replies with status inside the ACK
  radio.setRetries(5, 15);
  radio.openReadingPipe(1, RADIO_ADDRESS);
  radio.startListening();
  return true;
}

// Preload the status that rides back on the next ACK. Max 32 bytes:
// {"c":"<=8","f":"<=10"} = 6+8+6+10+2 = 32.
void refreshAckPayload() {
  char out[33];
  int n = snprintf(out, sizeof(out), "{\"c\":\"%.8s\",\"f\":\"%.10s\"}",
                   currentCommand.c_str(), currentFaceName.c_str());
  if (n > 32) n = 32;
  radio.flush_tx();                  // keep only the newest status
  radio.writeAckPayload(1, out, n);
}

void handlePacket(const char* buf, uint8_t len) {
  JsonDocument doc;
  if (deserializeJson(doc, buf, len)) {
    Serial.println("Bad JSON packet");
    return;
  }
  lastPacketMs = millis();
  lastActivityMs = lastPacketMs;

  // Face
  if (doc["f"].is<const char*>()) {
    exitIdle();   // otherwise the idle blink swaps this face out within seconds
    setFace(String(doc["f"].as<const char*>()));
  }

  // Command
  if (doc["c"].is<const char*>()) {
    String cmd = doc["c"].as<const char*>();
    if (cmd == "stop") {
      currentCommand = "";
    } else {
      currentCommand = cmd;
      exitIdle();
    }
  }

  // Direct servo control: {"m":3,"v":90} or {"m":"<name>","v":90}
  if (!doc["m"].isNull() && doc["v"].is<int>()) {
    int angle = doc["v"].as<int>();
    int idx = -1;
    if (doc["m"].is<int>()) {
      int n = doc["m"].as<int>();
      if (n >= 1 && n <= 8) idx = n - 1;         // 1-based on the wire
    } else if (doc["m"].is<const char*>()) {
      idx = servoNameToIndex(String(doc["m"].as<const char*>()));  // from movement-sequences.h
    }
    if (idx >= 0 && idx < 8 && angle >= 0 && angle <= 180) {
      setServoAngle(idx, angle);
    }
  }

  // Settings
  if (doc["fd"].is<int>()) frameDelay = constrain(doc["fd"].as<int>(), 1, 5000);
  if (doc["wc"].is<int>()) walkCycles = constrain(doc["wc"].as<int>(), 1, 100);
  if (doc["md"].is<int>()) motorCurrentDelay = constrain(doc["md"].as<int>(), 0, 500);
  if (doc["ff"].is<int>()) faceFps = constrain(doc["ff"].as<int>(), 1, 30);
}

// Called from the main loop AND from every blocking wait (delayWithFace,
// pressingCheck) so commands are still received mid-animation.
void pollRadio() {
  if (radioReentry) return;   // setServoAngle() -> delayWithFace() -> pollRadio()
  radioReentry = true;

  uint8_t pipe;
  while (radio.available(&pipe)) {
    uint8_t len = radio.getDynamicPayloadSize();
    if (len == 0 || len > 32) {
      radio.flush_rx();       // corrupt payload, drop it
      break;
    }
    char buf[33];
    radio.read(buf, len);
    buf[len] = '\0';
    handlePacket(buf, len);
    refreshAckPayload();
  }

#if FAILSAFE_MS > 0
  // Walk/turn loops in movement-sequences.h never return to loop(), but they
  // do call pressingCheck() -> pollRadio(). Clearing the command here makes
  // them see the change, stand, and exit.
  if (currentCommand != "" && (millis() - lastPacketMs) > FAILSAFE_MS) {
    currentCommand = "";
  }
#endif

  static unsigned long lastAckRefresh = 0;
  if (millis() - lastAckRefresh >= 500) {
    lastAckRefresh = millis();
    refreshAckPayload();
  }

  radioReentry = false;
}

// ---------------------------------------------------------------------------
// Setup / loop
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  randomSeed(micros());

  Wire.setSDA(I2C_SDA);
  Wire.setSCL(I2C_SCL);
  Wire.begin();

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR)) {
    Serial.println(F("SSD1306 allocation failed."));
    while (1) delay(100);
  }
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(F("Starting radio..."));
  display.display();

  if (!initRadio()) {
    Serial.println(F("NRF24L01 not responding - check wiring/power."));
    display.println(F("NRF24 NOT FOUND"));
    display.display();
    while (1) delay(100);
  }
  Serial.println(F("NRF24 ready."));

  for (int i = 0; i < 8; i++) {
    servos[i].attach(servoPins[i], 732, 2929);   // approx 0-180 degrees
  }
  delay(10);

  setFace("rest");
  refreshAckPayload();
  lastPacketMs = millis();
  lastActivityMs = lastPacketMs;
  Serial.println(F("Robot ready."));
}

// One-shot poses that return to stand on their own. Excluded: "dead" (stays
// down), "rest"/"stand" (not visible actions), and walk/turn (loop forever).
static const char* const IDLE_ACTIONS[] = {
  "wave", "dance", "swim", "point", "pushup", "bow",
  "cute", "freaky", "worm", "shake", "shrug", "crab"
};

// If nothing has happened for IDLE_ACTION_MS, queue one random action. The
// normal dispatcher below then runs it like any other command.
void maybeStartIdleAction() {
#if IDLE_ACTION_MS > 0
  if (currentCommand != "") return;
  if (millis() - lastActivityMs < IDLE_ACTION_MS) return;

  const uint8_t n = sizeof(IDLE_ACTIONS) / sizeof(IDLE_ACTIONS[0]);
  static int8_t lastPick = -1;
  int8_t pick;
  do { pick = (int8_t)random(n); } while (pick == lastPick);   // never repeat back-to-back
  lastPick = pick;

  Serial.print(F("Idle action: "));
  Serial.println(IDLE_ACTIONS[pick]);
  exitIdle();                        // stop the idle blink swapping the face mid-action
  currentCommand = IDLE_ACTIONS[pick];
  idleActionPending = true;
#endif
}

void loop() {
  pollRadio();
  updateAnimatedFace();
  updateIdleBlink();
  maybeStartIdleAction();

  if (currentCommand != "") {
    String cmd = currentCommand;
    if (cmd == "forward") runWalkPose();
    else if (cmd == "backward") runWalkBackward();
    else if (cmd == "left") runTurnLeft();
    else if (cmd == "right") runTurnRight();
    else if (cmd == "rest") { runRestPose(); if (currentCommand == "rest") currentCommand = ""; }
    else if (cmd == "stand") { runStandPose(1); if (currentCommand == "stand") currentCommand = ""; }
    else if (cmd == "wave") runWavePose();
    else if (cmd == "dance") runDancePose();
    else if (cmd == "swim") runSwimPose();
    else if (cmd == "point") runPointPose();
    else if (cmd == "pushup") runPushupPose();
    else if (cmd == "bow") runBowPose();
    else if (cmd == "cute") runCutePose();
    else if (cmd == "freaky") runFreakyPose();
    else if (cmd == "worm") runWormPose();
    else if (cmd == "shake") runShakePose();
    else if (cmd == "shrug") runShrugPose();
    else if (cmd == "dead") runDeadPose();
    else if (cmd == "crab") runCrabPose();
  }

  // The action blocks until finished, so the next 30 s starts from its end.
  if (idleActionPending) {
    idleActionPending = false;
    lastActivityMs = millis();
  }

  handleSerialCli();
}

// ---------------------------------------------------------------------------
// USB serial CLI (debugging / servo calibration)
// ---------------------------------------------------------------------------
void handleSerialCli() {
  static char command_buffer[32];
  static byte buffer_pos = 0;

  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (buffer_pos < sizeof(command_buffer) - 1) command_buffer[buffer_pos++] = c;
      continue;
    }
    if (buffer_pos == 0) continue;

    command_buffer[buffer_pos] = '\0';
    buffer_pos = 0;
    lastActivityMs = millis();
    int motorNum, angle;

    if (!strcmp(command_buffer, "run walk") || !strcmp(command_buffer, "rn wf")) { currentCommand = "forward"; runWalkPose(); currentCommand = ""; }
    else if (!strcmp(command_buffer, "rn wb")) { currentCommand = "backward"; runWalkBackward(); currentCommand = ""; }
    else if (!strcmp(command_buffer, "rn tl")) { currentCommand = "left"; runTurnLeft(); currentCommand = ""; }
    else if (!strcmp(command_buffer, "rn tr")) { currentCommand = "right"; runTurnRight(); currentCommand = ""; }
    else if (!strcmp(command_buffer, "run rest") || !strcmp(command_buffer, "rn rs")) runRestPose();
    else if (!strcmp(command_buffer, "run stand") || !strcmp(command_buffer, "rn st")) runStandPose(1);
    else if (!strcmp(command_buffer, "rn wv")) { currentCommand = "wave"; runWavePose(); }
    else if (!strcmp(command_buffer, "rn dn")) { currentCommand = "dance"; runDancePose(); }
    else if (!strcmp(command_buffer, "rn sw")) { currentCommand = "swim"; runSwimPose(); }
    else if (!strcmp(command_buffer, "rn pt")) { currentCommand = "point"; runPointPose(); }
    else if (!strcmp(command_buffer, "rn pu")) { currentCommand = "pushup"; runPushupPose(); }
    else if (!strcmp(command_buffer, "rn bw")) { currentCommand = "bow"; runBowPose(); }
    else if (!strcmp(command_buffer, "rn ct")) { currentCommand = "cute"; runCutePose(); }
    else if (!strcmp(command_buffer, "rn fk")) { currentCommand = "freaky"; runFreakyPose(); }
    else if (!strcmp(command_buffer, "rn wm")) { currentCommand = "worm"; runWormPose(); }
    else if (!strcmp(command_buffer, "rn sk")) { currentCommand = "shake"; runShakePose(); }
    else if (!strcmp(command_buffer, "rn sg")) { currentCommand = "shrug"; runShrugPose(); }
    else if (!strcmp(command_buffer, "rn dd")) { currentCommand = "dead"; runDeadPose(); }
    else if (!strcmp(command_buffer, "rn cb")) { currentCommand = "crab"; runCrabPose(); }
    else if (!strncmp(command_buffer, "face ", 5) || !strncmp(command_buffer, "fc ", 3)) {
      const char* faceName = (command_buffer[1] == 'c') ? command_buffer + 3 : command_buffer + 5;
      if (strlen(faceName) > 0) {
        currentCommand = "";
        setFace(String(faceName));
        Serial.print("Face set to "); Serial.println(faceName);
      } else {
        Serial.println("Usage: face <name>");
      }
    }
    else if (!strcmp(command_buffer, "subtrim") || !strcmp(command_buffer, "st")) {
      Serial.println("Subtrim values:");
      for (int i = 0; i < 8; i++) {
        Serial.print("Motor "); Serial.print(i); Serial.print(": ");
        if (servoSubtrim[i] >= 0) Serial.print("+");
        Serial.println(servoSubtrim[i]);
      }
    }
    else if (!strcmp(command_buffer, "subtrim save") || !strcmp(command_buffer, "st save")) {
      Serial.println("Copy and paste this into your code:");
      Serial.print("int8_t servoSubtrim[8] = {");
      for (int i = 0; i < 8; i++) {
        Serial.print(servoSubtrim[i]);
        if (i < 7) Serial.print(", ");
      }
      Serial.println("};");
    }
    else if (!strncmp(command_buffer, "subtrim reset", 13) || !strncmp(command_buffer, "st reset", 8)) {
      for (int i = 0; i < 8; i++) servoSubtrim[i] = 0;
      Serial.println("All subtrim values reset to 0");
    }
    else if (!strncmp(command_buffer, "subtrim ", 8) || !strncmp(command_buffer, "st ", 3)) {
      const char* params = (command_buffer[1] == 't') ? command_buffer + 3 : command_buffer + 8;
      int trimMotor, trimValue;
      if (sscanf(params, "%d %d", &trimMotor, &trimValue) == 2) {
        if (trimMotor < 0 || trimMotor >= 8) Serial.println("Invalid motor number (0-7)");
        else if (trimValue < -90 || trimValue > 90) Serial.println("Subtrim value must be between -90 and +90");
        else {
          servoSubtrim[trimMotor] = trimValue;
          Serial.print("Motor "); Serial.print(trimMotor); Serial.print(" subtrim set to ");
          if (trimValue >= 0) Serial.print("+");
          Serial.println(trimValue);
        }
      }
    }
    else if (!strncmp(command_buffer, "all ", 4)) {
      if (sscanf(command_buffer + 4, "%d", &angle) == 1) {
        for (int i = 0; i < 8; i++) setServoAngle(i, angle);
        Serial.print("All servos set to "); Serial.println(angle);
      }
    }
    else if (sscanf(command_buffer, "%d %d", &motorNum, &angle) == 2) {
      if (motorNum >= 0 && motorNum < 8) {
        setServoAngle(motorNum, angle);
        Serial.print("Servo "); Serial.print(motorNum); Serial.print(" set to "); Serial.println(angle);
      } else {
        Serial.println("Invalid motor number (0-7)");
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Face handling
// ---------------------------------------------------------------------------
void updateFaceBitmap(const unsigned char* bitmap) {
  display.clearDisplay();
  display.drawBitmap(0, 0, bitmap, 128, 64, SSD1306_WHITE);
  display.display();
}

uint8_t countFrames(const unsigned char* const* frames, uint8_t maxFrames) {
  if (frames == nullptr || frames[0] == nullptr) return 0;
  uint8_t count = 0;
  for (uint8_t i = 0; i < maxFrames; i++) {
    if (frames[i] == nullptr) break;
    count++;
  }
  return count;
}

void setFace(const String& faceName) {
  if (faceName == currentFaceName && currentFaceFrames != nullptr) return;

  currentFaceName = faceName;
  currentFaceFrameIndex = 0;
  lastFaceFrameMs = 0;
  faceFrameDirection = 1;
  faceAnimFinished = false;
  currentFaceFps = getFaceFpsForName(faceName);

  currentFaceFrames = face_defualt_frames;
  currentFaceFrameCount = countFrames(face_defualt_frames, MAX_FACE_FRAMES);

  for (size_t i = 0; i < (sizeof(faceEntries) / sizeof(faceEntries[0])); i++) {
    if (faceName.equalsIgnoreCase(faceEntries[i].name)) {
      currentFaceFrames = faceEntries[i].frames;
      currentFaceFrameCount = countFrames(faceEntries[i].frames, faceEntries[i].maxFrames);
      break;
    }
  }

  if (currentFaceFrameCount == 0) {
    currentFaceFrames = face_defualt_frames;
    currentFaceFrameCount = countFrames(face_defualt_frames, MAX_FACE_FRAMES);
    currentFaceName = "default";
    currentFaceFps = getFaceFpsForName(currentFaceName);
  }

  if (currentFaceFrameCount > 0 && currentFaceFrames[0] != nullptr) {
    updateFaceBitmap(currentFaceFrames[0]);
  }
}

void setFaceMode(FaceAnimMode mode) {
  currentFaceMode = mode;
  faceFrameDirection = 1;
  faceAnimFinished = false;
}

void setFaceWithMode(const String& faceName, FaceAnimMode mode) {
  setFaceMode(mode);
  setFace(faceName);
}

int getFaceFpsForName(const String& faceName) {
  for (size_t i = 0; i < (sizeof(faceFpsEntries) / sizeof(faceFpsEntries[0])); i++) {
    if (faceName.equalsIgnoreCase(faceFpsEntries[i].name)) return faceFpsEntries[i].fps;
  }
  return faceFps;
}

void updateAnimatedFace() {
  if (currentFaceFrames == nullptr || currentFaceFrameCount <= 1) return;
  if (currentFaceMode == FACE_ANIM_ONCE && faceAnimFinished) return;

  unsigned long now = millis();
  int fps = max(1, (currentFaceFps > 0 ? currentFaceFps : faceFps));
  unsigned long interval = 1000UL / fps;
  if (now - lastFaceFrameMs < interval) return;
  lastFaceFrameMs = now;

  if (currentFaceMode == FACE_ANIM_LOOP) {
    currentFaceFrameIndex = (currentFaceFrameIndex + 1) % currentFaceFrameCount;
  } else if (currentFaceMode == FACE_ANIM_ONCE) {
    if (currentFaceFrameIndex + 1 >= currentFaceFrameCount) {
      currentFaceFrameIndex = currentFaceFrameCount - 1;
      faceAnimFinished = true;
    } else {
      currentFaceFrameIndex++;
    }
  } else {  // boomerang
    if (faceFrameDirection > 0) {
      if (currentFaceFrameIndex + 1 >= currentFaceFrameCount) {
        faceFrameDirection = -1;
        if (currentFaceFrameIndex > 0) currentFaceFrameIndex--;
      } else {
        currentFaceFrameIndex++;
      }
    } else {
      if (currentFaceFrameIndex == 0) {
        faceFrameDirection = 1;
        if (currentFaceFrameCount > 1) currentFaceFrameIndex++;
      } else {
        currentFaceFrameIndex--;
      }
    }
  }
  updateFaceBitmap(currentFaceFrames[currentFaceFrameIndex]);
}

// Non-blocking-style delay: keeps the face animating and the radio serviced.
void delayWithFace(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    updateAnimatedFace();
    pollRadio();
    delay(5);
  }
}

// ---------------------------------------------------------------------------
// Idle animation
// ---------------------------------------------------------------------------
void scheduleNextIdleBlink(unsigned long minMs, unsigned long maxMs) {
  nextIdleBlinkMs = millis() + (unsigned long)random(minMs, maxMs);
}

void enterIdle() {
  idleActive = true;
  idleBlinkActive = false;
  idleBlinkRepeatsLeft = 0;
  setFaceWithMode("idle", FACE_ANIM_BOOMERANG);
  scheduleNextIdleBlink(3000, 7000);
}

void exitIdle() {
  idleActive = false;
  idleBlinkActive = false;
}

void updateIdleBlink() {
  if (!idleActive) return;

  if (!idleBlinkActive) {
    if (millis() >= nextIdleBlinkMs) {
      idleBlinkActive = true;
      if (idleBlinkRepeatsLeft == 0 && random(0, 100) < 30) idleBlinkRepeatsLeft = 1;  // double blink
      setFaceWithMode("idle_blink", FACE_ANIM_ONCE);
    }
    return;
  }

  if (currentFaceMode == FACE_ANIM_ONCE && faceAnimFinished) {
    idleBlinkActive = false;
    setFaceWithMode("idle", FACE_ANIM_BOOMERANG);
    if (idleBlinkRepeatsLeft > 0) {
      idleBlinkRepeatsLeft--;
      scheduleNextIdleBlink(120, 220);
    } else {
      scheduleNextIdleBlink(3000, 7000);
    }
  }
}

// ---------------------------------------------------------------------------
// Servo helpers
// ---------------------------------------------------------------------------
void setServoAngle(uint8_t channel, int angle) {
  if (channel < 8) {
    int adjustedAngle = constrain(angle + servoSubtrim[channel], 0, 180);
    servos[channel].write(adjustedAngle);
    delayWithFace(motorCurrentDelay);   // stagger motors to limit inrush current
  }
}

// Used by movement-sequences.h for held commands: returns false (and stands)
// as soon as the command changes.
bool pressingCheck(String cmd, int ms) {
  unsigned long start = millis();
  while (millis() - start < (unsigned long)ms) {
    pollRadio();
    updateAnimatedFace();
    if (currentCommand != cmd) {
      runStandPose(1);
      return false;
    }
    yield();
  }
  return true;
}
