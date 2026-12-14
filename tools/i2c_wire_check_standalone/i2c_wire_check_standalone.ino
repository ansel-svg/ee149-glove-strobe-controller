/*
  I2C WIRE CHECK - STANDALONE SINGLE-FILE SKETCH (no multimeter needed)
  =====================================================================
  Uses the ESP32 itself to check the MPU wiring when the I2C scan finds nothing.
  No libraries. Paste into a new sketch and upload to the GLOVE board with the MPU wired:
    MPU VCC -> 3V3   MPU GND -> GND   MPU SDA -> A0 (GPIO 26)   MPU SCL -> A1 (GPIO 25)
  Note: the Thing Plus probably has its own pull-ups on its SDA/SCL pins (21/22), so the line
  test can read OK there even with no MPU. On A0/A1 the line test is meaningful.

  How it works: the GY-521 MPU board has its own pull-up resistors on SDA and SCL, powered
  by the MPU's VCC. The ESP32 reads each line twice, once with its weak internal pull-down
  and once with its weak internal pull-up:
    pull-down HIGH, pull-up HIGH -> OK: a powered MPU is on this wire
    pull-down LOW,  pull-up HIGH -> OPEN: nothing on this wire (wrong row/pin, loose, unsoldered)
                                    or the MPU has no power
    pull-down LOW,  pull-up LOW  -> HELD LOW: shorted to GND, or MPU connected but unpowered
  Then it checks SDA and SCL aren't shorted together, and scans the bus normally and with
  SDA/SCL swapped.

  Type r + Enter in the Serial Monitor to run again (e.g. after moving a wire, with USB unplugged).
  Board: "SparkFun ESP32 Thing Plus C" (or "ESP32 Dev Module"). Serial Monitor: 115200 baud.
*/

#include <Wire.h>

#define SDA_PIN 26  // A0
#define SCL_PIN 25  // A1

enum LineState { LINE_OK, LINE_OPEN, LINE_HELD_LOW, LINE_ODD };

static int read_with(int pin, int mode) {
  pinMode(pin, mode);
  delay(5);
  int v = digitalRead(pin);
  pinMode(pin, INPUT);
  return v;
}

static LineState check_line(const char *name, int pin) {
  int with_pulldown = read_with(pin, INPUT_PULLDOWN);
  int with_pullup = read_with(pin, INPUT_PULLUP);
  LineState st;
  const char *text;
  if (with_pulldown == HIGH && with_pullup == HIGH) {
    st = LINE_OK;
    text = "OK        a powered MPU is on this wire";
  } else if (with_pulldown == LOW && with_pullup == HIGH) {
    st = LINE_OPEN;
    text = "OPEN      no powered MPU on this wire";
  } else if (with_pulldown == LOW && with_pullup == LOW) {
    st = LINE_HELD_LOW;
    text = "HELD LOW  shorted to GND, or MPU connected but unpowered";
  } else {
    st = LINE_ODD;
    text = "ODD       unstable reading: loose contact?";
  }
  Serial.printf("  %s (GPIO %d): pull-down->%s pull-up->%s  =>  %s\n", name, pin,
                with_pulldown ? "HIGH" : "LOW ", with_pullup ? "HIGH" : "LOW ", text);
  return st;
}

// Drive one line low for a few microseconds and see if the other follows.
static bool shorted_together(int drive, int sense) {
  pinMode(sense, INPUT_PULLUP);
  digitalWrite(drive, LOW);  // set the level before switching to output
  pinMode(drive, OUTPUT);
  delayMicroseconds(20);
  int v = digitalRead(sense);
  pinMode(drive, INPUT);
  pinMode(sense, INPUT);
  return v == LOW;
}

static int scan(int sda, int scl, uint8_t *mpu_addr) {
  Wire.begin(sda, scl);
  Wire.setClock(100000);
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      found++;
      Serial.printf("        device at 0x%02X%s\n", a, (a == 0x68 || a == 0x69) ? "  <- MPU" : "");
      if (a == 0x68 || a == 0x69) *mpu_addr = a;
    }
  }
  if (found == 0) Serial.println("        no devices");
  Wire.end();
  pinMode(sda, INPUT);
  pinMode(scl, INPUT);
  return found;
}

static void run_tests() {
  Serial.println();
  Serial.println("=== I2C WIRE CHECK ===");
  Serial.println("First, look at the MPU board: is its small power LED lit? (if it has one)");
  Serial.println();
  Serial.println("1. Line test");
  LineState sda = check_line("SDA", SDA_PIN);
  LineState scl = check_line("SCL", SCL_PIN);

  bool can_short_test = (sda == LINE_OK || sda == LINE_OPEN) && (scl == LINE_OK || scl == LINE_OPEN);
  bool shorted = false;
  Serial.println("2. SDA-SCL short test");
  if (can_short_test) {
    shorted = shorted_together(SDA_PIN, SCL_PIN) || shorted_together(SCL_PIN, SDA_PIN);
    Serial.println(shorted ? "  FAIL  SDA and SCL are shorted together" : "  PASS  SDA and SCL are not shorted together");
  } else {
    Serial.println("  skipped (a line is held low)");
  }

  uint8_t addr = 0;
  bool swapped = false;
  Serial.println("3. Bus scan");
  if (sda == LINE_HELD_LOW || scl == LINE_HELD_LOW || shorted) {
    Serial.println("  skipped (fix the line problem first)");
  } else {
    Serial.printf("  normal (SDA=%d, SCL=%d):\n", SDA_PIN, SCL_PIN);
    scan(SDA_PIN, SCL_PIN, &addr);
    if (addr == 0) {
      Serial.printf("  swapped (SDA=%d, SCL=%d):\n", SCL_PIN, SDA_PIN);
      scan(SCL_PIN, SDA_PIN, &addr);
      swapped = addr != 0;
    }
  }

  Serial.println();
  Serial.println("DIAGNOSIS:");
  if (addr != 0 && !swapped) {
    Serial.printf("  GOOD: MPU found at 0x%02X. Wiring is fine: run mpu_check_standalone next.\n", addr);
  } else if (swapped) {
    Serial.println("  SDA and SCL wires are SWAPPED. Unplug USB, swap the two wires, run again.");
  } else if (shorted) {
    Serial.println("  SDA and SCL touch each other: check breadboard rows (each MPU pin in its own");
    Serial.println("  row) and look for a solder blob between the MPU's SDA and SCL pins.");
  } else if (sda == LINE_HELD_LOW && scl == LINE_HELD_LOW) {
    Serial.println("  Both lines pulled to ground. Most likely the MPU has NO POWER (VCC/GND wire,");
    Serial.println("  split breadboard power rail) or its header pins share a row with GND.");
  } else if (sda == LINE_HELD_LOW || scl == LINE_HELD_LOW) {
    Serial.printf("  %s is pulled to ground: that wire touches GND, or sits in a GND row.\n",
                  sda == LINE_HELD_LOW ? "SDA" : "SCL");
  } else if (sda == LINE_OPEN && scl == LINE_OPEN) {
    Serial.println("  Neither line sees the MPU. Most likely: MPU has NO POWER (LED off? VCC/GND");
    Serial.println("  wires, split power rail), or SDA/SCL wires are in the wrong ESP32 pins or");
    Serial.println("  breadboard rows, or the MPU header is not soldered.");
  } else if (sda == LINE_OPEN || scl == LINE_OPEN) {
    Serial.printf("  The %s wire does not reach the MPU: wrong row/pin, bad jumper, or that\n",
                  sda == LINE_OPEN ? "SDA" : "SCL");
    Serial.println("  header pin is not soldered. SCL/SDA mixed up with XCL/XDA on the MPU?");
  } else if (sda == LINE_ODD || scl == LINE_ODD) {
    Serial.println("  Unstable readings: loose contact. Reseat the wires and the MPU, run again.");
  } else {
    Serial.println("  Both wires reach a powered MPU, but it does not answer. Check SDA/SCL go to");
    Serial.println("  the MPU's SDA/SCL (not XDA/XCL). If they do, the module is likely bad: try another.");
  }
  Serial.println();
  Serial.println("Type r + Enter to run again.");
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("I2C WIRE CHECK starting");
  run_tests();
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == 'r' || c == 'R') run_tests();
  }
}
