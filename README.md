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
| Rate limit | Dihitung dalam **°/detik** lalu dikali durasi frame | Hasilnya tetap batas per frame (720°/s pada 30 fps = 24°/frame), tapi tidak berubah kalau FPS turun |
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

Servo diberi daya dari **pin VIN ESP32**. VIN tersambung ke 5V dari kabel USB laptop, jadi tidak perlu
adaptor terpisah.

```
   Laptop ===== kabel USB (data + daya 5V) ===== ESP32 DevKit V1

                         ESP32 DevKit V1                     SERVO SG90
                       +-----------------+
                       |             VIN |-----+------------ merah         (+5V)
                       |                 |     |
                       |                 |  [C 470–1000µF]   (kapasitor elektrolit, kaki + ke VIN)
                       |                 |     |
                       |             GND |-----+------------ coklat/hitam  (GND)
                       |                 |
                       |       D13 (G13) |--[220Ω opsional]- oranye/kuning (SIGNAL)
                       +-----------------+
```

| Kabel servo | Pin ESP32 |
|---|---|
| Merah (+) | **VIN** |
| Coklat / hitam (−) | **GND** (pin GND di sebelah VIN) |
| Oranye / kuning (sinyal) | **D13** (GPIO13) |

Aturan penting:

1. **Jangan** sambungkan kabel merah servo ke pin **3V3**. Tegangannya terlalu rendah untuk servo, dan
   arus servo bisa merusak regulator 3.3V ESP32.
2. VIN hanya mengeluarkan 5V kalau ESP32 dicolok ke USB. Daya servo ikut dari port USB laptop, yang
   biasanya hanya kuat **±500 mA**.
3. Cara ini **cukup untuk 1 servo SG90 tanpa beban berat**. SG90 menarik ±100–250 mA saat bergerak,
   tapi lonjakan saat mulai bergerak bisa mencapai ±650 mA.
4. **Pasang kapasitor 470–1000 µF / 10–16V** antara VIN dan GND, sedekat mungkin dengan konektor servo.
   Dengan daya dari USB, kapasitor ini paling penting: kapasitor menyuplai lonjakan arus sesaat, jadi
   tegangan ESP32 tidak drop. Kaki panjang (+) ke VIN, kaki berstrip (−) ke GND.
5. Sinyal servo ke **D13**. Level 3.3V dari ESP32 cukup untuk SG90. Resistor 220–330 Ω seri itu
   opsional, tapi melindungi pin kalau ada lonjakan.
6. Pakai kabel USB yang pendek dan bagus, dan colok langsung ke port laptop (bukan lewat hub).
   Kabel tipis/panjang membuat tegangan VIN turun.

⚠ **Batas cara VIN:**
- **MG996R jangan diberi daya dari VIN.** Arus stall-nya bisa ±2.5A, jauh di atas kemampuan port USB.
  ESP32 akan restart terus atau port USB laptop dimatikan sementara oleh sistem.
- **Servo ke-2 (pitch) juga jangan dari VIN.** Dua servo terlalu berat untuk port USB.
  Saat menambah servo ke-2, pakai adaptor 5V ≥ 2A terpisah (lihat "Kalau nanti pakai adaptor" di bawah).
- Kalau ESP32 restart saat servo bergerak (Serial Monitor: `Brownout detector was triggered`),
  artinya daya dari USB tidak cukup. Tambah kapasitor atau pindah ke adaptor.

### Kalau nanti pakai adaptor 5V terpisah

Wajib kalau memakai MG996R atau 2 servo:
- Merah servo ke **+5V adaptor**, coklat servo ke **GND adaptor**.
- **GND adaptor wajib disambung ke GND ESP32.** Tanpa ground bersama, sinyal PWM tidak punya acuan.
- Lepas kabel servo dari VIN. **Jangan** sambungkan +5V adaptor ke VIN selama USB juga tersambung,
  karena dua sumber akan saling adu.
- Kapasitas adaptor: SG90 ≥ 1A (2A untuk 2 servo), MG996R ≥ 3A per servo.

Servo ke-2 (pitch, nanti): sinyal ke GPIO12, +5V dan GND ke adaptor.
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
6. Cabut USB, pasang wiring servo sesuai bagian 2 (merah ke VIN, coklat ke GND, oranye ke D13), lalu colok lagi USB.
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
| **Gemetar** saat kepala diam | `YAW_FILTER_MIN_CUTOFF` | turunkan: 1.5 → 1.0 → 0.5 |
| Gemetar di sekitar tengah | `YAW_DEADZONE_DEG` | naikkan: 3 → 5 |
| **Lambat/telat** saat menoleh cepat | `YAW_FILTER_BETA` | naikkan: 0.12 → 0.2 → 0.3 |
| Lambat walau filter sudah responsif | `YAW_RATE_LIMIT_DEG_PER_S` (Python), `MAX_SPEED_DEG_S` & `EASING` (ESP32) | naikkan |
| Gerakan terlalu menyentak | `YAW_RATE_LIMIT_DEG_PER_S` turunkan (720 → 400); `EASING` di ESP32 turunkan (0.6 → 0.35) | |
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
| Status serial "TERSAMBUNG" tapi servo diam | Kabel merah tidak di VIN, kabel coklat tidak di GND, atau sinyal tidak di D13 | Cek wiring bagian 2; uji manual lewat Serial Monitor (`Y:45`); tes servo dengan `esp32_servo_test.ino` |
| Servo **gemetar** terus | Daya USB kurang / tanpa kapasitor; filter terlalu responsif; pulsa di luar batas fisik | Pasang kapasitor 1000µF di VIN–GND; kabel USB pendek langsung ke laptop; turunkan `MIN_CUTOFF`; kalibrasi `MIN_US/MAX_US` |
| **ESP32 restart** saat servo bergerak (Serial: `Brownout detector was triggered`) | Lonjakan arus servo membuat tegangan VIN/USB drop | Pasang kapasitor 470–1000µF di VIN–GND; kabel USB pendek; turunkan `MAX_SPEED_DEG_S` di ESP32 (gerak lebih pelan = lonjakan lebih kecil); kalau masih, pakai adaptor 5V terpisah |
| Port USB laptop mati sendiri / Windows bunyi "USB disconnect" | Arus servo melebihi batas port USB | Sama seperti di atas; jangan pakai MG996R atau 2 servo dari VIN |
| ESP32 gagal boot setelah servo ke-2 dipasang | GPIO12 strapping pin | Pindah pitch ke GPIO14 |
| Upload macet `Connecting...` | Mode bootloader tidak otomatis | Tahan tombol BOOT saat upload; tutup head_tracker.py (port dipakai) |
| **FPS rendah** (< 15) | Laptop lemah, mode hemat daya, ruangan gelap (webcam memperlambat shutter), backend kamera | Colok charger + mode *Best performance*; tambah cahaya dari depan; cek konsol harus tertulis `MSMF` (di laptop ini MSMF 30 FPS, DirectShow hanya 15–20 FPS); tutup aplikasi berat |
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
