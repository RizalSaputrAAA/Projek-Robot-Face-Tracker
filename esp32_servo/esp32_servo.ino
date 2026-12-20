/*
  esp32_servo.ino
  ===============
  Menerima sudut servo dari laptop (head_tracker.py) lewat Serial USB 115200 dan menggerakkan servo
  dengan halus memakai writeMicroseconds().

  Protokol (satu pesan per baris, diakhiri '\n'):
    "Y:92.5"          -> servo yaw ke 92.5°
    "Y:92.5,P:88.0"   -> yaw 92.5°, pitch 88.0° (P diabaikan kalau ENABLE_PITCH = 0)
    "H"               -> heartbeat (tidak mengubah sudut, hanya menandakan laptop masih hidup)
  Baris yang rusak / tidak sesuai format diabaikan seluruhnya.

  Library: ESP32Servo (Kevin Harrington / madhephaestus) versi 3.x.
  Board  : ESP32 Dev Module (ESP32 DevKit V1).
*/

#include <ESP32Servo.h>
#include <math.h>

// =====================================================================================
// KONFIGURASI (ubah di sini)
// =====================================================================================
#define SERIAL_BAUD          115200

// ---- Servo 1: YAW (kiri-kanan) ----
#define YAW_PIN              13
#define YAW_MIN_US           500     // lebar pulsa di 0°   (kalibrasi sesuai servo, lihat README)
#define YAW_MAX_US           2400    // lebar pulsa di 180°
#define YAW_MIN_DEG          0.0f    // batas aman mekanik (clamp)
#define YAW_MAX_DEG          180.0f

// ---- Servo 2: PITCH (atas-bawah) - ubah ENABLE_PITCH ke 1 untuk mengaktifkan ----
#define ENABLE_PITCH         0
#define PITCH_PIN            12      // PERHATIAN: GPIO12 = strapping pin, lihat README (alternatif: 14)
#define PITCH_MIN_US         500
#define PITCH_MAX_US         2400
#define PITCH_MIN_DEG        0.0f
#define PITCH_MAX_DEG        180.0f

// ---- Gerakan halus ----
#define CENTER_DEG           90.0f
#define UPDATE_INTERVAL_MS   10      // servo diperbarui tiap 10 ms (100 Hz)
#define MAX_SPEED_DEG_S      720.0f  // kecepatan maksimum normal (°/detik); SG90 sendiri maks ±600°/s
#define EASING               0.6f    // 0..1, porsi jarak ke target yang ditempuh per update (makin kecil makin halus)
                                     // Python sudah memfilter, jadi easing di sini cukup kecil pengaruhnya.
                                     // Kalau ESP32 restart (brownout) saat servo bergerak cepat, turunkan
                                     // MAX_SPEED_DEG_S ke 400 agar lonjakan arus lebih kecil.

// ---- Failsafe ----
#define FAILSAFE_TIMEOUT_MS  1000    // tidak ada data selama 1 detik -> kembali ke tengah
#define FAILSAFE_SPEED_DEG_S 30.0f   // kecepatan pelan saat kembali ke tengah

// ---- Debug (1 = kirim status sudut tiap 500 ms ke Serial Monitor) ----
#define DEBUG_STATUS         0

#define LINE_BUF_SIZE        64

// =====================================================================================
// STRUKTUR SATU SUMBU SERVO (siap untuk lebih dari satu servo)
// =====================================================================================
struct ServoAxis {
  const char key;        // huruf di protokol: 'Y' atau 'P'
  const int  pin;
  const int  minUs;
  const int  maxUs;
  const float minDeg;
  const float maxDeg;
  bool  enabled;
  Servo servo;
  float currentDeg;      // posisi yang sedang dikirim ke servo (bergerak bertahap)
  float targetDeg;       // posisi tujuan dari laptop
  int   lastUs;          // pulsa terakhir yang ditulis (hindari tulis berulang)
};

ServoAxis axes[] = {
  { 'Y', YAW_PIN,   YAW_MIN_US,   YAW_MAX_US,   YAW_MIN_DEG,   YAW_MAX_DEG,   true,
    Servo(), CENTER_DEG, CENTER_DEG, -1 },
  { 'P', PITCH_PIN, PITCH_MIN_US, PITCH_MAX_US, PITCH_MIN_DEG, PITCH_MAX_DEG, (ENABLE_PITCH != 0),
    Servo(), CENTER_DEG, CENTER_DEG, -1 },
};
const int NUM_AXES = sizeof(axes) / sizeof(axes[0]);

// =====================================================================================
// STATE GLOBAL
// =====================================================================================
char lineBuf[LINE_BUF_SIZE];
size_t lineLen = 0;
bool lineOverflow = false;

unsigned long lastRxMs = 0;          // waktu terakhir menerima baris yang valid
unsigned long lastUpdateMs = 0;
unsigned long lastDebugMs = 0;
bool failsafeActive = false;
bool everReceived = false;

// =====================================================================================
// FUNGSI BANTU
// =====================================================================================
float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

// Ubah derajat (float) -> mikrodetik. Resolusi ~1 µs ≈ 0.1° (jauh lebih halus dari write() 1°).
int degToUs(const ServoAxis &a, float deg) {
  deg = clampf(deg, 0.0f, 180.0f);
  return (int)lroundf(a.minUs + (deg / 180.0f) * (float)(a.maxUs - a.minUs));
}

void writeAxis(ServoAxis &a) {
  int us = degToUs(a, a.currentDeg);
  if (us != a.lastUs) {
    a.servo.writeMicroseconds(us);
    a.lastUs = us;
  }
}

ServoAxis *findAxis(char key) {
  for (int i = 0; i < NUM_AXES; i++) {
    if (axes[i].key == key) return &axes[i];
  }
  return nullptr;
}

// =====================================================================================
// PARSER: validasi seluruh baris dulu, baru terapkan (baris rusak tidak mengubah apa pun)
// =====================================================================================
bool parseNumber(const char *s, size_t len, float &out) {
  if (len == 0 || len > 10) return false;
  char tmp[12];
  memcpy(tmp, s, len);
  tmp[len] = '\0';
  // Hanya izinkan karakter angka, satu titik desimal, dan tanda minus di depan.
  int dots = 0;
  for (size_t i = 0; i < len; i++) {
    char c = tmp[i];
    if (c == '.') { if (++dots > 1) return false; }
    else if (c == '-' && i == 0) { }
    else if (c < '0' || c > '9') return false;
  }
  char *end = nullptr;
  float v = strtof(tmp, &end);
  if (end != tmp + len || !isfinite(v)) return false;
  out = v;
  return true;
}

bool processLine(const char *line, size_t len) {
  // Heartbeat
  if (len == 1 && line[0] == 'H') return true;

  // Maksimal 4 pasangan "K:nilai" dipisah koma
  char  keys[4];
  float vals[4];
  int count = 0;

  size_t i = 0;
  while (i < len) {
    if (count >= 4) return false;
    // Huruf kunci + ':'
    if (i + 2 > len) return false;
    char key = line[i];
    if (line[i + 1] != ':') return false;
    if (key != 'Y' && key != 'P') return false;
    i += 2;
    // Ambil nilai sampai koma / akhir baris
    size_t start = i;
    while (i < len && line[i] != ',') i++;
    float v;
    if (!parseNumber(line + start, i - start, v)) return false;
    if (v < -20.0f || v > 200.0f) return false;   // jauh di luar rentang = data rusak
    keys[count] = key;
    vals[count] = v;
    count++;
    if (i < len) {            // lewati koma
      i++;
      if (i == len) return false;   // koma di akhir = tidak valid
    }
  }
  if (count == 0) return false;

  // Semua valid -> terapkan (clamp ke batas sumbu)
  for (int k = 0; k < count; k++) {
    ServoAxis *a = findAxis(keys[k]);
    if (a && a->enabled) {
      a->targetDeg = clampf(vals[k], a->minDeg, a->maxDeg);
    }
  }
  return true;
}

void readSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (!lineOverflow && lineLen > 0) {
        lineBuf[lineLen] = '\0';
        if (processLine(lineBuf, lineLen)) {
          lastRxMs = millis();
          everReceived = true;
          if (failsafeActive) {
            failsafeActive = false;
            Serial.println("LINK OK");
          }
        }
      }
      lineLen = 0;
      lineOverflow = false;     // baris terlalu panjang dibuang, mulai baris baru
      continue;
    }
    if (lineLen < LINE_BUF_SIZE - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineOverflow = true;
    }
  }
}

// =====================================================================================
// GERAKAN HALUS + FAILSAFE (dipanggil tiap UPDATE_INTERVAL_MS, tanpa delay())
// =====================================================================================
void updateServos(float dtS) {
  unsigned long now = millis();

  // Failsafe: tidak ada data valid selama FAILSAFE_TIMEOUT_MS -> target = tengah, gerak pelan.
  if (everReceived && !failsafeActive && (now - lastRxMs > FAILSAFE_TIMEOUT_MS)) {
    failsafeActive = true;
    Serial.println("FAILSAFE: tidak ada data, kembali ke tengah");
  }
  if (failsafeActive) {
    for (int i = 0; i < NUM_AXES; i++) axes[i].targetDeg = CENTER_DEG;
  }

  float maxSpeed = failsafeActive ? FAILSAFE_SPEED_DEG_S : MAX_SPEED_DEG_S;
  float maxStep = maxSpeed * dtS;

  for (int i = 0; i < NUM_AXES; i++) {
    ServoAxis &a = axes[i];
    if (!a.enabled) continue;
    float diff = a.targetDeg - a.currentDeg;
    if (fabsf(diff) < 0.05f) {
      a.currentDeg = a.targetDeg;
    } else {
      // Easing (makin dekat target makin pelan) + batas kecepatan maksimum.
      float step = clampf(diff * EASING, -maxStep, maxStep);
      // Pastikan tetap bergerak minimal sedikit agar tidak "merayap" tanpa akhir.
      if (fabsf(step) < 0.05f) step = (diff > 0) ? 0.05f : -0.05f;
      a.currentDeg += step;
    }
    writeAxis(a);
  }
}

// =====================================================================================
// SETUP & LOOP
// =====================================================================================
void setup() {
  Serial.begin(SERIAL_BAUD);

  // Alokasi timer PWM untuk ESP32Servo.
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);

  for (int i = 0; i < NUM_AXES; i++) {
    ServoAxis &a = axes[i];
    if (!a.enabled) continue;
    a.servo.setPeriodHertz(50);                  // servo analog standar: 50 Hz
    a.servo.attach(a.pin, a.minUs, a.maxUs);
    a.currentDeg = CENTER_DEG;
    a.targetDeg = CENTER_DEG;
    writeAxis(a);                                // langsung ke 90° saat menyala
  }

  lastRxMs = millis();
  lastUpdateMs = millis();
  Serial.println("READY");
}

void loop() {
  readSerial();

  unsigned long now = millis();
  if (now - lastUpdateMs >= UPDATE_INTERVAL_MS) {
    float dtS = (now - lastUpdateMs) / 1000.0f;
    lastUpdateMs = now;
    updateServos(dtS);
  }

#if DEBUG_STATUS
  if (now - lastDebugMs >= 500) {
    lastDebugMs = now;
    Serial.printf("Y cur=%.1f tgt=%.1f us=%d fs=%d\n",
                  axes[0].currentDeg, axes[0].targetDeg, axes[0].lastUs, failsafeActive ? 1 : 0);
  }
#endif
}
