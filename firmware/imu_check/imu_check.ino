#include <Wire.h>

// Standalone isolation test. Mirror bench/pins.h without loading any bench code.
constexpr int imuData = 25, imuClock = 26;
bool released = true;

void checkLines() {
  // Both lines remain inputs throughout. No clock or data output.
  for (int mode : {INPUT, INPUT_PULLUP}) {
    pinMode(imuData, mode);
    pinMode(imuClock, mode);
    delay(20);
    int dataHigh=0, clockHigh=0;
    for (int i=0; i<100; ++i) {
      dataHigh += digitalRead(imuData);
      clockHigh += digitalRead(imuClock);
      delay(2);
    }
    Serial.println(mode==INPUT ? "Inputs only" : "Weak internal pull-ups enabled");
    Serial.printf("  SDA GPIO%d high %d/100   SCL GPIO%d high %d/100\n",
                  imuData, dataHigh, imuClock, clockHigh);
  }
  pinMode(imuData, INPUT);
  pinMode(imuClock, INPUT);
  Serial.println("Done. Internal pull-ups off. Both pins are inputs.");
}

bool checkController(TwoWire &bus, int number) {
  Serial.printf("\nI2C controller %d, SDA %d, SCL %d, 50 kHz\n", number, imuData, imuClock);
  if (!bus.begin(imuData, imuClock, 50000)) {
    Serial.println("Could not start controller.");
    return false;
  }
  bus.setTimeOut(50);
  delay(100);
  for (uint8_t address : {0x68, 0x69}) {
    int replies = 0, matches = 0, ack = 0, nack = 0, timeout = 0, other = 0;
    uint8_t id = 0;
    for (int attempt = 0; attempt < 3; ++attempt) {
      // A STOP makes this a separate address probe on Arduino-ESP32.
      bus.beginTransmission(address);
      switch (bus.endTransmission(true)) {
        case 0: ++ack; break;
        case 2: ++nack; break;
        case 5: ++timeout; break;
        default: ++other; break;
      }
      bus.beginTransmission(address);
      bus.write(0x75); // WHO_AM_I register pointer only
      if (bus.endTransmission(false) == 0 && bus.requestFrom(address, size_t(1), true) == 1) {
        id = bus.read();
        ++replies;
        if (id == 0x68) ++matches;
      }
      delay(50);
    }
    Serial.printf("0x%02X: %d/3 address replies", address, ack);
    if (nack) Serial.printf(", %d unanswered", nack);
    if (timeout) Serial.printf(", %d timeouts", timeout);
    if (other) Serial.printf(", %d bus errors", other);
    Serial.print(" | ");
    if (!replies) Serial.println("no identity read");
    else Serial.printf("last ID 0x%02X, %d/3 reads, %d/3 MPU6050 matches\n", id, replies, matches);
  }
  if (bus.end()) return true;
  released=false;
  Serial.println("Could not release controller. Reset before retrying.");
  return false;
}

void setup() {
  Serial.begin(115200);
  delay(1200);
  Serial.println("3 = full IMU check | 2 = idle pins | 1 = controllers");
}

void loop() {
  int cmd=Serial.read();
  if (!released) {
    if (cmd>='1' && cmd<='3') Serial.println("Reset the ESP32 first.");
  } else if (cmd=='2') {
    checkLines();
  } else if (cmd=='1' || cmd=='3') {
    if (cmd=='3') checkLines();
    if (checkController(Wire1, 1)) {
      delay(200);
      checkController(Wire, 0);
    }
    Serial.println("Done. Send 3 for a full check.");
  }
  delay(10);
}
