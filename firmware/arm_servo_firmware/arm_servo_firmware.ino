/*
  arm_servo_firmware  -  Arduino Uno, four positional servos (one per arm joint)
  ---------------------------------------------------------------------------
  Protocol (from the ROS 2 serial bridge, or typed in the Arduino IDE Serial Monitor):
      a1,a2,a3,a4<newline>          e.g.   90,90,30,30
  Baud rate : 115200 8N1   (Serial Monitor: line ending "Newline" or "Both NL & CR")
  Servo 1   : D9   joint1  base yaw         joint 0 deg = servo 90
  Servo 2   : D10  joint2  shoulder pitch   joint 0 deg = servo 90
  Servo 3   : D11  joint3  elbow pitch      joint 0 deg = servo 30  (offset horn)
  Servo 4   : D12  joint4  wrist pitch      joint 0 deg = servo 30  (offset horn)
  The ROS 2 node arm_hardware/serial_bridge converts radians -> servo degrees with the
  calibration in bridge.yaml and streams one line every 20 ms while the arm moves.

  - Every command is validated; bad lines are rejected and no servo moves.
  - Angles are clamped to the SAFE LIMITS below (edit them after calibration).
  - Replies (if ECHO_REPLY is true):  "OK a1,a2,a3,a4" (clamped values) or "ERR <reason>".
  - Power the servos from an EXTERNAL 5-6 V supply (>= 4 A for four servos), never from
    the Arduino 5V pin. Connect the supply GND to the Arduino GND (common ground).
*/
#include <Servo.h>
#include <errno.h>

// ---------- configuration (edit after calibration) ----------
const long BAUD_RATE = 115200;
const uint8_t N_SERVOS = 4;
const uint8_t PINS[N_SERVOS] = {9, 10, 11, 12};

const int HOME_DEG[N_SERVOS] = {90, 90, 30, 30};     // = joint angle 0 (bridge center + offset)
const int MIN_DEG[N_SERVOS]  = {10, 10, 10, 10};     // safe calibrated limits (degrees)
const int MAX_DEG[N_SERVOS]  = {170, 170, 170, 170};

const bool ECHO_REPLY = true;    // set false for silent operation
const unsigned long LINE_TIMEOUT_MS = 500;  // discard half-received lines after this
// -------------------------------------------------------------

const uint8_t BUF_LEN = 40;      // "170,170,170,170" + spaces/CR fits easily
char buf[BUF_LEN];
uint8_t len = 0;
bool overflow = false;
unsigned long lastByteMs = 0;

Servo servos[N_SERVOS];

int clampInt(long v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return (int)v;
}

// Parse exactly N_SERVOS comma-separated integers. Returns true if the whole line is valid.
bool parseLine(const char *s, long out[]) {
  const char *p = s;
  for (uint8_t i = 0; i < N_SERVOS; i++) {
    char *end;
    errno = 0;
    out[i] = strtol(p, &end, 10);
    if (errno == ERANGE) return false;
    if (end == p) return false;                     // missing number
    if (i < N_SERVOS - 1) {
      if (*end != ',') return false;                // too few values
      p = end + 1;
    } else {
      while (*end == ' ' || *end == '\r') end++;    // tolerate trailing blanks
      return *end == '\0';                          // too many values / junk -> invalid
    }
  }
  return false;
}

void handleLine() {
  if (overflow) {
    if (ECHO_REPLY) Serial.println(F("ERR too long"));
    return;
  }
  buf[len] = '\0';
  if (len == 0) return;                             // empty line: ignore silently
  long v[N_SERVOS];
  if (!parseLine(buf, v)) {
    if (ECHO_REPLY) Serial.println(F("ERR format (use a1,a2,a3,a4)"));
    return;
  }
  int c[N_SERVOS];
  for (uint8_t i = 0; i < N_SERVOS; i++) c[i] = clampInt(v[i], MIN_DEG[i], MAX_DEG[i]);
  for (uint8_t i = 0; i < N_SERVOS; i++) servos[i].write(c[i]);
  if (ECHO_REPLY) {
    Serial.print(F("OK "));
    for (uint8_t i = 0; i < N_SERVOS; i++) {
      if (i) Serial.print(',');
      Serial.print(c[i]);
    }
    Serial.println("");
  }
}

void setup() {
  Serial.begin(BAUD_RATE);
  for (uint8_t i = 0; i < N_SERVOS; i++) {
    servos[i].attach(PINS[i]);
    servos[i].write(clampInt(HOME_DEG[i], MIN_DEG[i], MAX_DEG[i]));
  }
  if (ECHO_REPLY) Serial.println(F("READY arm_servo_firmware 115200 D9,D10,D11,D12"));
}

void loop() {
  // drop a half-received line if the sender went quiet
  if (len > 0 && millis() - lastByteMs > LINE_TIMEOUT_MS) {
    len = 0;
    overflow = false;
  }
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    lastByteMs = millis();
    if (ch == '\n') {
      handleLine();
      len = 0;
      overflow = false;
    } else if (ch == '\0') {
      overflow = true;
    } else if (len < BUF_LEN - 1) {
      buf[len++] = ch;
    } else {
      overflow = true;                              // keep reading until newline, then reject
    }
  }
}
