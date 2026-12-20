# Head Tracker: servo ESP32 mengikuti tolehan kepala

Program Python di laptop (webcam + MediaPipe + OpenCV) mengukur **sudut yaw kepala** (arah tolehan)
lalu mengirim sudut servo lewat Serial USB ke ESP32. ESP32 menggerakkan servo dengan halus.

```
D:\robot\
├── head_tracker.py           <- program laptop (1 file)
├── requirements.txt
├── face_landmarker.task      <- model MediaPipe, diunduh otomatis saat pertama jalan
├── esp32_servo\
│   └── esp32_servo.ino       <- sketch Arduino IDE untuk ESP32
└── esp32_servo_test\
    └── esp32_servo_test.ino  <- sketch tes: cek servo masih bekerja atau tidak
```

---

## 0. Asumsi yang dipakai

| Hal | Asumsi | Kalau beda |
|---|---|---|
| Board | ESP32 DevKit V1 (ESP32-WROOM-32, chip USB CP2102 atau CH340) | Pilih board yang sesuai di Arduino IDE |
| Servo | **SG90**, pulsa 500–2400 µs | MG996R juga bisa: kode sama, tapi power supply harus lebih besar (lihat bagian 2) |
| Python | **Python 3.12 64-bit** (MediaPipe 0.10.21 mendukung 3.9–3.12, **belum** 3.13/3.14) | Pakai 3.10/3.11/3.12 |
| API MediaPipe | **Face Landmarker (Tasks API)**, bukan `mp.solutions.face_mesh` lama | API lama sudah ditinggalkan di versi MediaPipe terbaru |
| Rate limit | Dihitung dalam **°/detik** lalu dikali durasi frame | Hasilnya tetap batas per frame (240°/s pada 30 fps = 8°/frame), tapi tidak berubah kalau FPS turun |
| Wajah hilang | Python mengirim heartbeat `H\n` (bukan sudut), jadi servo **menahan posisi terakhir** tanpa batas waktu | Failsafe 1 detik di ESP32 hanya aktif kalau program/laptop mati atau kabel dicabut |
| Arah | Yaw **positif = Anda menoleh ke kanan Anda**, maka sudut servo naik (>90°) | Arah fisik servo tergantung cara pasang: pakai `YAW_INVERT` |

---

## 1. Instalasi (Windows)

### 1a. Python

1. Install **Python 3.12 64-bit** dari https://www.python.org/downloads/windows/ (centang *Add python.exe to PATH*).
   Jangan pakai 3.13/3.14 karena MediaPipe belum menyediakan paket untuk versi itu.
2. Buka **PowerShell** di folder proyek:

```powershell
cd D:\robot
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -r requirements.txt
```

Kalau `Activate.ps1` ditolak (execution policy), jalankan sekali:
`Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`, lalu ulangi.

Cek instalasi:

```powershell
python -c "import mediapipe, cv2, serial; print(mediapipe.__version__, cv2.__version__)"
```

### 1b. Arduino IDE + ESP32

1. Install **Arduino IDE 2.x**.
2. *File → Preferences → Additional boards manager URLs*, isi:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
3. *Tools → Board → Boards Manager* → cari **esp32** (by Espressif Systems) → Install (versi 3.x).
4. *Tools → Manage Libraries* → cari **ESP32Servo** (by Kevin Harrington) → Install versi **3.x**
   (versi 3 diperlukan untuk core ESP32 3.x).
5. Driver USB: kalau ESP32 tidak muncul sebagai port COM, install driver
   **CP210x** (Silicon Labs) atau **CH340/CH9102** (WCH), tergantung chip di board.

---

## 2. Wiring

```
                 +---------------------+
   Adaptor 5V    |                     |
   (>= 2A)  +5V -+------------------+  |
            GND -+--------+         |  |
                 |        |         |  |
                 |   [C 470–1000µF] |  |    (kapasitor elektrolit, kaki + ke 5V)
                 |        |         |  |
                 |        |     SERVO (SG90/MG996R)
                 |        +---- coklat/hitam  = GND
                 |              merah         = +5V  <---+
                 |              oranye/kuning = SIGNAL --+--[220Ω opsional]-- GPIO13 ESP32
                 |
                 +------------- GND ESP32   (GND HARUS DISATUKAN)

   ESP32 DevKit V1 <---- kabel USB (data) ----> Laptop  (ESP32 diberi daya dari USB)
```

Aturan penting:

1. **Servo +5V dari adaptor terpisah**, *jangan* dari pin 3V3 dan sebaiknya jangan dari pin VIN/5V ESP32.
   Arus servo saat start/menahan beban bisa membuat tegangan USB turun lalu ESP32 restart (brownout).
2. **GND adaptor, GND servo, dan GND ESP32 disatukan.** Tanpa ground bersama, sinyal PWM tidak punya
   acuan dan servo bergerak acak atau diam saja.
3. Sinyal servo ke **GPIO13**. Level 3.3V dari ESP32 cukup untuk SG90 dan MG996R.
   Resistor 220–330 Ω seri itu opsional, tapi melindungi pin kalau ada lonjakan.
4. Kapasitor **470–1000 µF / 10–16V** dipasang sedekat mungkin dengan konektor servo, antara +5V dan GND.
   Kapasitor ini meredam lonjakan arus yang membuat servo gemetar dan ESP32 restart.
5. Kapasitas adaptor:
   - SG90: 5V **≥ 1A** (1 servo), 2A untuk 2 servo.
   - MG996R: 5V **≥ 3A** per servo (arus stall bisa ~2.5A). Bisa 6V kalau adaptornya stabil.
6. **Jangan** sambungkan +5V adaptor ke pin 5V/VIN ESP32 selama USB juga tersambung, karena dua sumber
   akan saling adu.

Servo ke-2 (pitch, nanti): sinyal ke GPIO12, +5V dan GND ke adaptor yang sama.
⚠ **GPIO12 adalah strapping pin** (menentukan tegangan flash saat boot). Kalau pin ini tertarik HIGH
saat ESP32 menyala, ESP32 bisa gagal boot. Servo biasanya tidak menarik HIGH, tapi kalau ESP32 gagal
boot / gagal upload saat servo ke-2 terpasang, pindahkan ke **GPIO14** (ubah `PITCH_PIN 14`).

---

## 3. Langkah menjalankan, dari awal sampai servo bergerak

1. **Upload sketch dulu, servo belum dipasang.** Buka `esp32_servo\esp32_servo.ino` di Arduino IDE.
2. *Tools → Board* = **ESP32 Dev Module**, *Tools → Port* = COM milik ESP32 (lihat Device Manager →
   *Ports (COM & LPT)*, misalnya "Silicon Labs CP210x ... (COM3)").
3. Klik **Upload**. Kalau macet di `Connecting.....`, tahan tombol **BOOT** di board sampai upload mulai.
4. Buka *Serial Monitor* (115200, line ending **Newline**). Harus muncul `READY`.
   Uji manual: ketik `Y:45` → Enter, lalu `Y:135` → Enter. Setelah 1 detik tanpa data, akan muncul
   `FAILSAFE: tidak ada data, kembali ke tengah`. Itu normal.
5. **Tutup Serial Monitor.** Port COM hanya bisa dipakai satu program sekaligus.
6. Cabut USB, pasang wiring servo sesuai bagian 2, colok adaptor 5V, colok lagi USB.
   Servo langsung ke posisi 90°. **Pasang tanduk servo (horn) sekarang**, dalam posisi lurus ke depan.
7. Di `head_tracker.py`, ubah `SERIAL_PORT = "COM3"` sesuai port Anda (atau jalankan dengan `--port auto`). Webcam dipilih berdasarkan nama lewat `CAMERA_NAME`.
8. Jalankan:
   ```powershell
   cd D:\robot
   .\.venv\Scripts\Activate.ps1
   python head_tracker.py --port COM3
   ```
   Saat pertama dijalankan, model `face_landmarker.task` (±3.6 MB) diunduh otomatis.
9. Jendela kamera muncul dengan tulisan **KALIBRASI**. Hadap lurus ke kamera selama 2 detik.
10. Toleh ke kiri/kanan dan servo ikut bergerak. Geser badan tanpa menoleh, dan servo tetap diam.
11. Tekan **q** untuk keluar. Servo dikirim kembali ke 90° sebelum program menutup.

Tombol: `q` keluar · `c` kalibrasi ulang · `i` balik arah servo (tersimpan) · `m` mirror tampilan on/off ·
`l` gambar wajah (mati / kontur / mesh / titik).

---

## 4. Kalibrasi dan penyetelan

### 4a. Kalibrasi titik nol (yaw)
- Otomatis 2 detik saat program mulai. Program memakai median sampel untuk membuang outlier,
  lalu rata-rata sampel di sekitarnya menjadi offset.
- Tekan **c** kapan saja (misalnya setelah pindah posisi duduk atau kamera bergeser).
- Kalau wajah kurang terlihat selama kalibrasi (< 15 sampel), kalibrasi diulang otomatis.

### 4b. Kalibrasi pulsa servo (sekali saja, di ESP32)
Tujuannya: 0° dan 180° di kode sama dengan batas fisik servo, tanpa servo "mengerang" di ujung.
1. Set `DEBUG_STATUS 1`, upload, buka Serial Monitor.
2. Kirim `Y:0`. Kalau servo berdengung/mendorong di ujung, **naikkan** `YAW_MIN_US` (500 → 550 → 600...).
   Kalau belum sampai ujung, turunkan sedikit.
3. Kirim `Y:180`. Kalau berdengung, **turunkan** `YAW_MAX_US` (2400 → 2350...).
4. Kirim `Y:90` dan pastikan horn lurus. Kalau miring, lepas horn dan pasang ulang di gigi terdekat.
   Sisa selisih kecil boleh dikoreksi dengan menggeser `YAW_MIN_US`/`YAW_MAX_US` bersamaan.
5. Nilai tipikal: SG90 ≈ 500–2400 µs, MG996R ≈ 500–2500 µs (sebagian unit 1000–2000 µs).

Untuk membatasi sudut mekanik (misalnya ada benda yang menghalangi), pakai `YAW_MIN_DEG`/`YAW_MAX_DEG`
di ESP32 atau `YAW_SERVO_MIN_DEG`/`YAW_SERVO_MAX_DEG` di Python.

### 4c. Tabel penyetelan (semua di bagian atas `head_tracker.py`)

| Gejala | Parameter | Ubah ke arah |
|---|---|---|
| Servo **terbalik** arah | `YAW_INVERT` | `True` |
| Terlalu **sensitif** (toleh sedikit, servo jauh) | `YAW_INPUT_MIN_DEG` / `YAW_INPUT_MAX_DEG` | perbesar, misalnya ±60 |
| Kurang sensitif (harus toleh jauh) | `YAW_INPUT_MIN_DEG` / `YAW_INPUT_MAX_DEG` | perkecil, misalnya ±30 |
| **Gemetar** saat kepala diam | `YAW_FILTER_MIN_CUTOFF` | turunkan: 1.0 → 0.5 → 0.3 |
| Gemetar di sekitar tengah | `YAW_DEADZONE_DEG` | naikkan: 3 → 5 |
| **Lambat/telat** saat menoleh cepat | `YAW_FILTER_BETA` | naikkan: 0.02 → 0.05 → 0.1 |
| Lambat walau filter sudah responsif | `YAW_RATE_LIMIT_DEG_PER_S` (Python), `MAX_SPEED_DEG_S` & `EASING` (ESP32) | naikkan |
| Gerakan terlalu menyentak | `YAW_RATE_LIMIT_DEG_PER_S` turunkan; `EASING` turunkan (0.35 → 0.2) | |
| Servo jarang update / patah-patah | `SEND_MIN_DELTA_DEG` | turunkan ke 0.3 |
| Kembali ke tengah terlalu cepat saat failsafe | `FAILSAFE_SPEED_DEG_S` (ESP32) | turunkan |

Cara menyetel One Euro yang benar: **pertama**, diamkan kepala dan turunkan `MIN_CUTOFF` sampai
gemetar hilang. **Kedua**, menoleh cepat dan naikkan `BETA` sampai keterlambatannya hilang.
Ulangi sekali lagi kalau perlu.

### 4d. Mengaktifkan servo ke-2 (pitch) nanti
1. ESP32: ubah `#define ENABLE_PITCH 1` (dan `PITCH_PIN` kalau perlu), upload.
2. Python: ubah `ENABLE_PITCH = True`. Pesan otomatis berubah menjadi `Y:92.5,P:88.0\n`.
   Pitch sudah dihitung, difilter, dikalibrasi, dan dipetakan dengan konstanta `PITCH_*`.
   Konvensinya: pitch positif = menunduk. Kalau servo terbalik, pakai `PITCH_INVERT = True`.

---

## 5. Masalah yang sering terjadi

| Masalah | Penyebab | Solusi |
|---|---|---|
| `Gagal membuka COM3` / `PermissionError` | Port salah, atau dipakai Serial Monitor/program lain | Cek Device Manager; tutup Serial Monitor Arduino; coba `--port auto` |
| Port COM tidak muncul | Driver belum terpasang / kabel USB hanya untuk charge | Install driver CP210x/CH340; ganti kabel USB yang mendukung data |
| Status serial "TERSAMBUNG" tapi servo diam | GND tidak disatukan, adaptor 5V mati, pin sinyal salah | Cek wiring bagian 2; uji manual lewat Serial Monitor (`Y:45`) |
| Servo **gemetar** terus | Daya kurang / tanpa kapasitor; filter terlalu responsif; pulsa di luar batas fisik | Adaptor lebih besar + kapasitor 1000µF; turunkan `MIN_CUTOFF`; kalibrasi `MIN_US/MAX_US` |
| **ESP32 restart** saat servo bergerak (Serial: `Brownout detector was triggered`) | Servo diberi daya dari ESP32/USB | Servo wajib pakai adaptor terpisah + GND bersama + kapasitor |
| ESP32 gagal boot setelah servo ke-2 dipasang | GPIO12 strapping pin | Pindah pitch ke GPIO14 |
| Upload macet `Connecting...` | Mode bootloader tidak otomatis | Tahan tombol BOOT saat upload; tutup head_tracker.py (port dipakai) |
| **FPS rendah** (< 15) | Laptop lemah, mode hemat daya, resolusi tinggi | Colok charger + mode *Best performance*; `CAMERA_WIDTH/HEIGHT` 640x480 (atau 480x360); tutup aplikasi berat |
| Kamera tidak terbuka / layar hitam | Dipakai Zoom/Teams/Camera, atau privasi Windows | Tutup aplikasi lain; *Settings → Privacy → Camera* izinkan desktop apps |
| Layar hitam "Please start Iriun Webcam" / yang terbuka OBS Virtual Camera | Program membuka kamera virtual | Program memilih kamera lewat `CAMERA_NAME` (default `"HD User Facing"`). Daftar nama kamera dicetak saat program mulai; salin nama webcam laptop ke `CAMERA_NAME` |
| Servo ikut bergerak saat badan bergeser | Kalibrasi dilakukan sambil menoleh / wajah terlalu dekat ke pinggir frame | Tekan `c` sambil menghadap lurus; duduk di tengah, jarak 40–80 cm |
| Yaw "loncat" sesekali | Cahaya kurang / backlight / wajah sebagian tertutup | Cahaya dari depan; hindari jendela terang di belakang |
| Servo kembali ke tengah sendiri | Program berhenti/hang, kabel longgar (failsafe 1 detik) | Normal sebagai pengaman; cek konsol Python |
| `pip install mediapipe` gagal / `No matching distribution` | Python 3.13/3.14 atau Python 32-bit | Install Python 3.12 **64-bit**, buat venv dengan `py -3.12` |
| `ImportError: DLL load failed` saat import mediapipe/cv2 | Microsoft Visual C++ Redistributable belum ada | Install "VC++ Redistributable 2015–2022 x64" dari Microsoft |
| Gagal unduh model | Tidak ada internet / diblokir proxy | Unduh manual dari URL `MODEL_URL` di skrip, simpan sebagai `face_landmarker.task` di folder skrip |
| ESP32 reset tiap Python tersambung | Sebagian driver tetap men-toggle DTR | Tidak berbahaya (servo kembali ke 90 lalu lanjut); program sudah mematikan DTR/RTS sebelum membuka port |

---

## 6. Cara kerja singkat

1. **Landmark**: MediaPipe Face Landmarker memberi 478 titik wajah. Yang dipakai 6 titik:
   ujung hidung (1), dagu (152), sudut luar mata (33, 263), sudut mulut (61, 291).
2. **solvePnP**: posisi 2D keenam titik itu dicocokkan dengan model wajah 3D generik, sehingga didapat
   rotasi kepala terhadap kamera. Rotasi diurai menjadi yaw/pitch/roll. Karena yang dipakai rotasi (bukan
   posisi), menggeser badan tidak mengubah yaw.
3. **Kalibrasi**: yaw rata-rata saat menghadap lurus menjadi titik nol, sehingga kamera yang tidak tepat
   di depan wajah tetap terkoreksi.
4. **One Euro filter**: halus saat diam, responsif saat bergerak.
5. **Deadzone ±3° kontinu**: di dalam ±3° hasilnya 0. Di luar itu nilai diskalakan ulang supaya tidak ada
   loncatan di tepi deadzone dan ±45° tetap menghasilkan 0°/180°.
6. **Mapping + clamp + rate limit** menghasilkan sudut servo 0–180°.
7. **Kirim** hanya kalau berubah ≥ 0.5°, maksimal 50×/detik. Heartbeat `H` tiap 0.3 detik kalau diam.
8. **ESP32** memvalidasi baris, clamp, lalu menggerakkan servo bertahap (easing + batas kecepatan,
   update 100 Hz, `writeMicroseconds`), dengan failsafe kembali ke 90° pelan-pelan.
