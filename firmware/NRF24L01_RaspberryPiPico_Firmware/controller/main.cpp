// Sesame controller - NRF24L01 serial bridge (Pico, arduino-pico core)
// Type a JSON packet over USB serial, it is sent to the robot, and the robot's
// ACK status is printed back. Example input:  {"c":"forward"}
//
// Libraries: RF24, ArduinoJson (only used to validate before sending)

#include <SPI.h>
#include <RF24.h>
#include <ArduinoJson.h>

#define NRF_SCK   18
#define NRF_MOSI  19
#define NRF_MISO  16
#define NRF_CSN   17
#define NRF_CE    20
#define RADIO_CHANNEL 76

const uint8_t RADIO_ADDRESS[6] = "SESAM";   // must match the robot
RF24 radio(NRF_CE, NRF_CSN);

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}

  SPI.setRX(NRF_MISO);
  SPI.setTX(NRF_MOSI);
  SPI.setSCK(NRF_SCK);
  SPI.begin();

  if (!radio.begin(&SPI)) {
    Serial.println("NRF24 not responding - check wiring/power.");
    while (1) delay(100);
  }
  radio.setChannel(RADIO_CHANNEL);
  radio.setDataRate(RF24_250KBPS);
  radio.setPALevel(RF24_PA_HIGH);
  radio.setCRCLength(RF24_CRC_16);
  radio.setAutoAck(true);
  radio.enableDynamicPayloads();
  radio.enableAckPayload();
  radio.setRetries(5, 15);
  radio.openWritingPipe(RADIO_ADDRESS);
  radio.stopListening();
  Serial.println("Controller ready. Send JSON, max 32 bytes.");
}

void loop() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') { line += c; continue; }
    if (line.length() == 0) continue;

    if (line.length() > 32) {
      Serial.println("ERR: packet > 32 bytes, split it up");
    } else {
      JsonDocument doc;
      if (deserializeJson(doc, line)) {
        Serial.println("ERR: invalid JSON");
      } else if (radio.write(line.c_str(), line.length())) {
        if (radio.isAckPayloadAvailable()) {
          char buf[33];
          uint8_t n = radio.getDynamicPayloadSize();
          if (n > 32) n = 32;
          radio.read(buf, n);
          buf[n] = '\0';
          Serial.print("OK, robot status: ");
          Serial.println(buf);
        } else {
          Serial.println("OK");
        }
      } else {
        Serial.println("ERR: no ACK (robot off / out of range)");
      }
    }
    line = "";
  }
}
