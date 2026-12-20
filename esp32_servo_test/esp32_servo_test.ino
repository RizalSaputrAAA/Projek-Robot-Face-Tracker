/*
  esp32_servo_test.ino
  ====================
  Tes sederhana: apakah servo masih bekerja?

  Urutan saat menyala:
    1. Servo ke 90° (tengah), tunggu 1 detik.
    2. Ke 0°, tunggu 1 detik.
    3. Ke 180°, tunggu 1 detik.
    4. Kembali ke 90°, lalu mode SWEEP: bergerak pelan bolak-balik 0° <-> 180° terus-menerus.

  Perintah lewat Serial Monitor (115200, line ending "Newline"):
    angka 0-180  -> servo diam di sudut itu (sweep berhenti), contoh: 45
    s            -> mulai sweep lagi
    c            -> ke tengah (90°)

  Wiring:
    Oranye/kuning (sinyal) -> GPIO13 (D13)
    Merah (+)              -> VIN ESP32 (5V dari USB; cukup untuk 1 SG90, jangan untuk MG996R)
    Coklat/hitam (-)       -> GND ESP32
    Disarankan: kapasitor 470-1000 uF antara VIN dan GND agar ESP32 tidak restart saat servo bergerak.

  Library: ESP32Servo (Kevin Harrington) versi 3.x.
*/

#include <ESP32Servo.h>

#define SERVO_PIN      13
#define SERVO_MIN_US   500     // pulsa untuk 0°
#define SERVO_MAX_US   2400    // pulsa untuk 180°
#define SWEEP_STEP_MS  15      // jeda per 1° saat sweep (makin besar makin pelan)

Servo servo;

enum Mode { MODE_INTRO, MODE_SWEEP, MODE_HOLD };
Mode mode = MODE_INTRO;

int introStep = 0;
unsigned long lastMs = 0;
int sweepAngle = 90;
int sweepDir = 1;
String inputLine = "";

void goTo(int deg) {
  deg = constrain(deg, 0, 180);
  int us = map(deg, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  servo.writeMicroseconds(us);
  Serial.printf("Servo -> %d derajat (%d us)\n", deg, us);
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "s" || cmd == "S") {
    mode = MODE_SWEEP;
    Serial.println("Mode SWEEP");
    return;
  }
  if (cmd == "c" || cmd == "C") {
    mode = MODE_HOLD;
    goTo(90);
    return;
  }
  // Cek apakah semua karakter angka
  for (unsigned int i = 0; i < cmd.length(); i++) {
    if (!isDigit(cmd[i])) {
      Serial.println("Perintah tidak dikenal. Ketik angka 0-180, 's' (sweep), atau 'c' (tengah).");
      return;
    }
  }
  int deg = cmd.toInt();
  if (deg < 0 || deg > 180) {
    Serial.println("Sudut harus 0-180.");
    return;
  }
  mode = MODE_HOLD;
  goTo(deg);
}

void setup() {
  Serial.begin(115200);
  delay(300);

  ESP32PWM::allocateTimer(0);
  servo.setPeriodHertz(50);
  servo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);

  Serial.println();
  Serial.println("=== TES SERVO (GPIO13) ===");
  Serial.println("Ketik angka 0-180 lalu Enter untuk memilih sudut, 's' = sweep, 'c' = tengah.");

  goTo(90);
  lastMs = millis();
}

void loop() {
  // ---- Baca perintah dari Serial Monitor ----
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      handleCommand(inputLine);
      inputLine = "";
    } else if (inputLine.length() < 10) {
      inputLine += ch;
    }
  }

  unsigned long now = millis();

  // ---- Urutan awal: 90 -> 0 -> 180 -> 90, tiap posisi 1 detik ----
  if (mode == MODE_INTRO && now - lastMs >= 1000) {
    lastMs = now;
    introStep++;
    if (introStep == 1) goTo(0);
    else if (introStep == 2) goTo(180);
    else if (introStep == 3) goTo(90);
    else {
      sweepAngle = 90;
      sweepDir = 1;
      mode = MODE_SWEEP;
      Serial.println("Mode SWEEP (bolak-balik 0-180)");
    }
  }

  // ---- Sweep pelan bolak-balik ----
  if (mode == MODE_SWEEP && now - lastMs >= SWEEP_STEP_MS) {
    lastMs = now;
    sweepAngle += sweepDir;
    if (sweepAngle >= 180) { sweepAngle = 180; sweepDir = -1; }
    if (sweepAngle <= 0)   { sweepAngle = 0;   sweepDir = 1; }
    servo.writeMicroseconds(map(sweepAngle, 0, 180, SERVO_MIN_US, SERVO_MAX_US));
    if (sweepAngle == 0 || sweepAngle == 180) {
      Serial.printf("Sweep di %d derajat\n", sweepAngle);
    }
  }
}
