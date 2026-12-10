// Sesame robot - Arduino Nano nRF24L01 receiver (no display)
//
// Hardware:
//   PCA9685: I2C, servo outputs on channels mapped below
//   nRF24L01: SPI, CE D9, CSN D10
//
// Keep movement-sequences.h alongside this sketch.
// It may use: setServoAngle(), delayWithFace(), pressingCheck(),
// setFace()/setFaceWithMode(), frameDelay, walkCycles,
// motorCurrentDelay, and currentCommand.

#include <SPI.h>
#include <Wire.h>
#include <RF24.h>
#include <Adafruit_PWMServoDriver.h>
#include <string.h>
#include <stdio.h>

// The original face-bitmap header supplied this animation-mode type.
// Keep the type so movement-sequences.h can compile, even though there
// is no display and face changes are now no-ops.
//enum FaceAnimMode : uint8_t {
//  FACE_ANIM_LOOP,
//  FACE_ANIM_ONCE,
//  FACE_ANIM_BOOMERANG
//};

#include "movement-sequences.h"

// ---------------- Radio ----------------
#define RADIO_CE_PIN       9
#define RADIO_CSN_PIN      10
#define RADIO_CHANNEL      76
const byte RADIO_ADDRESS[6] = "SESAM";

//#define LINK_TIMEOUT_MS    1500
#define LINK_TIMEOUT_MS    0
// ---------------- Servos (PCA9685) ----------------
#define PCA9685_ADDR       0x40
#define SERVO_MIN_US       732
#define SERVO_MAX_US       2929

// Logical servo 0-7 -> PCA9685 channel
//                                 R1  R2  L1  L2  R4  R3  L3  L4
const uint8_t servoChannel[8] = { 11, 10, 14, 13,  8,  9, 12, 15 };

Adafruit_PWMServoDriver pwm(PCA9685_ADDR);
RF24 radio(RADIO_CE_PIN, RADIO_CSN_PIN);

// Subtrim values for each servo (offset in degrees)
int8_t servoSubtrim[8] = {0, 0, 0, 0, 0, -90, 80, 40};

// true = mirror this servo (angle becomes 180 - angle)
const bool servoInvert[8] = {
  false, false, false, false, false, false, false, true
};

// ---------------- Radio packet ----------------
// Keep this structure identical to the transmitter.
enum PacketType : uint8_t {
  PKT_HEARTBEAT = 0,
  PKT_COMMAND   = 1,
  PKT_FACE      = 2,  // accepted but ignored: no display is connected
  PKT_SERVO     = 3,
  PKT_SETTING   = 4
};

struct __attribute__((packed)) Packet {
  uint8_t type;
  uint8_t a;
  int16_t value;
  char name[12];
}; // 16 bytes

// ---------------- Global state ----------------
String currentCommand = "";

unsigned long lastPacketMs = 0;
bool linkEverUp = false;

// Movement settings. These are also used by movement-sequences.h.
int frameDelay = 100;
int walkCycles = 10;
int motorCurrentDelay = 20;
int faceFps = 8; // retained for compatibility; unused without a display

// ---------------- Function prototypes ----------------
void setServoAngle(uint8_t channel, int angle);
void setFace(const String& faceName);
void setFaceMode(FaceAnimMode mode);
void setFaceWithMode(const String& faceName, FaceAnimMode mode);
void delayWithFace(unsigned long ms);
void enterIdle();
void exitIdle();
bool pressingCheck(String cmd, int ms);
void pollRadio();
void handlePacket(const Packet& p);
void recordInput();
bool runCommand(const String& cmd);
void handleSerialLine(char* line);

// ======================================================================
// Display compatibility functions
// ======================================================================
// These intentionally do nothing. They preserve the interface expected
// by movement-sequences.h without including bitmap or OLED libraries.

void setFace(const String& faceName) {
  (void)faceName;
}

void setFaceMode(FaceAnimMode mode) {
  (void)mode;
}

void setFaceWithMode(const String& faceName, FaceAnimMode mode) {
  (void)faceName;
  (void)mode;
}

void enterIdle() {
  // No idle facial animation without a display.
}

void exitIdle() {
  // No idle facial animation without a display.
}

// ======================================================================
// Radio
// ======================================================================

void handlePacket(const Packet& pkt) {
  Packet p = pkt;
  p.name[sizeof(p.name) - 1] = '\0';
  recordInput();

  switch (p.type) {
    case PKT_HEARTBEAT:
      break;

    case PKT_COMMAND: {
      String cmd = String(p.name);

      if (cmd == "stop" || cmd.length() == 0) {
        currentCommand = "";
      } else {
        currentCommand = cmd;
        exitIdle();
      }
      break;
    }

    case PKT_FACE:
      // No screen attached; intentionally ignore face packets.
      break;

    case PKT_SERVO:
      if (p.a < 8 && p.value >= 0 && p.value <= 180) {
        setServoAngle(p.a, p.value);
      }
      break;

    case PKT_SETTING:
      if (p.a == 0) {
        frameDelay = constrain(p.value, 0, 2000);
      } else if (p.a == 1) {
        walkCycles = constrain(p.value, 1, 100);
      } else if (p.a == 2) {
        motorCurrentDelay = constrain(p.value, 0, 500);
      } else if (p.a == 3) {
        faceFps = constrain(p.value, 1, 30); // retained, unused
      }
      break;
  }
}

void pollRadio() {
  // Prevent recursion:
  // handlePacket -> setServoAngle -> delayWithFace -> pollRadio.
  static bool inPoll = false;
  if (inPoll) return;

  inPoll = true;

  while (radio.available()) {
    Packet p;
    radio.read(&p, sizeof(p));
    handlePacket(p);
  }

  inPoll = false;
}

void recordInput() {
  lastPacketMs = millis();
  linkEverUp = true;
}

// ======================================================================
// Command dispatch
// ======================================================================

bool runCommand(const String& cmd) {
  if      (cmd == "forward")  runWalkPose();
  else if (cmd == "backward") runWalkBackward();
  else if (cmd == "left")     runTurnLeft();
  else if (cmd == "right")    runTurnRight();
  else if (cmd == "rest") {
    runRestPose();
    if (currentCommand == "rest") currentCommand = "";
  }
  else if (cmd == "stand") {
    runStandPose(1);
    if (currentCommand == "stand") currentCommand = "";
  }
  else if (cmd == "wave")     runWavePose();
  else if (cmd == "dance")    runDancePose();
  else if (cmd == "swim")     runSwimPose();
  else if (cmd == "point")    runPointPose();
  else if (cmd == "pushup")   runPushupPose();
  else if (cmd == "bow")      runBowPose();
  else if (cmd == "cute")     runCutePose();
  else if (cmd == "freaky")   runFreakyPose();
  else if (cmd == "worm")     runWormPose();
  else if (cmd == "shake")    runShakePose();
  else if (cmd == "shrug")    runShrugPose();
  else if (cmd == "dead")     runDeadPose();
  else if (cmd == "crab")     runCrabPose();
  else return false;

  return true;
}

// ======================================================================
// Setup / loop
// ======================================================================

void setup() {
  Serial.begin(115200);
  randomSeed(micros());

  Wire.begin();
  Wire.setClock(400000);

  // PCA9685
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);

  // nRF24L01
  bool radioOk = radio.begin();

  if (!radioOk) {
    Serial.println(F("nRF24L01 not responding - check wiring and 3.3V power."));
  } else {
    radio.setChannel(RADIO_CHANNEL);
    radio.setDataRate(RF24_250KBPS);
    radio.setPALevel(RF24_PA_LOW);
    radio.setPayloadSize(sizeof(Packet));
    radio.openReadingPipe(1, RADIO_ADDRESS);
    radio.startListening();
    Serial.println(F("Radio listening."));
  }

  lastPacketMs = millis();

  Serial.println(F("Sesame receiver ready (display disabled)."));
}

void loop() {
  pollRadio();

  // Failsafe: cancel the active command if the controller goes silent.
#if LINK_TIMEOUT_MS > 0
  if (currentCommand != "" &&
      (millis() - lastPacketMs) > LINK_TIMEOUT_MS) {
    Serial.println(F("Link lost - stopping."));
    currentCommand = "";
    lastPacketMs = millis();
    runStandPose(1);
  }
#endif

  if (currentCommand != "") {
    String cmd = currentCommand;
    if (!runCommand(cmd)) {
      currentCommand = "";
    }
  }

  // Serial CLI
  if (Serial.available()) {
    static char buf[32];
    static byte pos = 0;

    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (pos > 0) {
        buf[pos] = '\0';
        handleSerialLine(buf);
        pos = 0;
      }
    } else if (pos < sizeof(buf) - 1) {
      buf[pos++] = c;
    }
  }
}

// ======================================================================
// Serial CLI
// ======================================================================

struct CliAlias {
  const char* shortName;
  const char* fullName;
};

const CliAlias cliAliases[] = {
  {"wf", "forward"}, {"walk", "forward"}, {"wb", "backward"},
  {"tl", "left"}, {"tr", "right"}, {"rs", "rest"}, {"st", "stand"},
  {"wv", "wave"}, {"dn", "dance"}, {"sw", "swim"}, {"pt", "point"},
  {"pu", "pushup"}, {"bw", "bow"}, {"ct", "cute"}, {"fk", "freaky"},
  {"wm", "worm"}, {"sk", "shake"}, {"sg", "shrug"}, {"dd", "dead"},
  {"cb", "crab"}
};

void handleSerialLine(char* line) {
  int a, b;

  // run <name> / rn <name>
  if (strncmp(line, "rn ", 3) == 0 || strncmp(line, "run ", 4) == 0) {
    const char* name = (line[1] == 'n') ? line + 3 : line + 4;
    String full = name;

    for (size_t i = 0; i < sizeof(cliAliases) / sizeof(cliAliases[0]); i++) {
      if (full == cliAliases[i].shortName) {
        full = cliAliases[i].fullName;
        break;
      }
    }

    currentCommand = full;
    exitIdle();
    Serial.print(F("Running: "));
    Serial.println(full);
    return;
  }

  if (strcmp(line, "stop") == 0) {
    currentCommand = "";
    Serial.println(F("Stopped"));
    return;
  }

  // Face commands are intentionally unsupported without an OLED.
  if (strncmp(line, "face ", 5) == 0 || strncmp(line, "fc ", 3) == 0) {
    Serial.println(F("No display connected; face command ignored."));
    return;
  }

  // subtrim / st
  const char* p = nullptr;

  if (strncmp(line, "subtrim", 7) == 0) {
    p = line + 7;
  } else if (line[0] == 's' && line[1] == 't' &&
             (line[2] == '\0' || line[2] == ' ')) {
    p = line + 2;
  }

  if (p) {
    while (*p == ' ') p++;

    if (*p == '\0') {
      Serial.println(F("Subtrim values:"));
      for (int i = 0; i < 8; i++) {
        Serial.print(F("Servo "));
        Serial.print(i);
        Serial.print(F(": "));
        if (servoSubtrim[i] >= 0) Serial.print('+');
        Serial.println(servoSubtrim[i]);
      }
    } else if (strcmp(p, "save") == 0) {
      Serial.println(F("Copy this into your code:"));
      Serial.print(F("int8_t servoSubtrim[8] = {"));

      for (int i = 0; i < 8; i++) {
        Serial.print(servoSubtrim[i]);
        if (i < 7) Serial.print(F(", "));
      }

      Serial.println(F("};"));
    } else if (strncmp(p, "reset", 5) == 0) {
      for (int i = 0; i < 8; i++) servoSubtrim[i] = 0;
      Serial.println(F("All subtrims reset to 0"));
    } else if (sscanf(p, "%d %d", &a, &b) == 2) {
      if (a < 0 || a > 7) {
        Serial.println(F("Invalid servo number (0-7)"));
      } else if (b < -90 || b > 90) {
        Serial.println(F("Subtrim must be between -90 and +90"));
      } else {
        servoSubtrim[a] = b;
        Serial.print(F("Servo "));
        Serial.print(a);
        Serial.print(F(" subtrim set to "));
        if (b >= 0) Serial.print('+');
        Serial.println(b);
      }
    }

    return;
  }

  if (strncmp(line, "all ", 4) == 0) {
    if (sscanf(line + 4, "%d", &a) == 1) {
      for (int i = 0; i < 8; i++) setServoAngle(i, a);
      Serial.print(F("All servos set to "));
      Serial.println(a);
    }
    return;
  }

  if (sscanf(line, "%d %d", &a, &b) == 2) {
    if (a >= 0 && a < 8) {
      setServoAngle(a, b);
      Serial.print(F("Servo "));
      Serial.print(a);
      Serial.print(F(" set to "));
      Serial.println(b);
    } else {
      Serial.println(F("Invalid servo number (0-7)"));
    }
  }
}

// ======================================================================
// Timing / servo helpers
// ======================================================================

// Kept under its original name for movement-sequences.h compatibility.
// It now only services the radio while waiting.
void delayWithFace(unsigned long ms) {
  unsigned long start = millis();

  while (millis() - start < ms) {
    pollRadio();
    delay(2);
  }
}

void setServoAngle(uint8_t channel, int angle) {
  if (channel >= 8) return;

  int adjusted = (servoInvert[channel] ? 180 - angle : angle)
                 + servoSubtrim[channel];

  adjusted = constrain(adjusted, 0, 180);

  uint16_t us = map(adjusted, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  pwm.writeMicroseconds(servoChannel[channel], us);

  delayWithFace(motorCurrentDelay);
}

// Hold for ms, returning false (and standing up) if command changed.
bool pressingCheck(String cmd, int ms) {
  unsigned long start = millis();

  while (millis() - start < (unsigned long)ms) {
    pollRadio();

    if (currentCommand != cmd) {
      runStandPose(1);
      return false;
    }

    delay(2);
  }

  return true;
}
