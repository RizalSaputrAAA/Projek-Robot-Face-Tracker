"""
head_tracker.py
===============
Menggerakkan servo (lewat ESP32) mengikuti ARAH TOLEHAN KEPALA (yaw), bukan posisi wajah di layar.

Alur per frame:
  webcam -> MediaPipe Face Landmarker (478 titik) -> 6 titik kunci -> cv2.solvePnP
  -> matriks rotasi -> sudut yaw/pitch (derajat) -> kurangi offset kalibrasi
  -> filter One Euro -> deadzone -> mapping ke sudut servo -> rate limit
  -> kirim "Y:<sudut>\n" ke ESP32 lewat Serial USB.

Tombol:  q = keluar (servo dikembalikan ke 90°)   c = kalibrasi ulang   m = mirror tampilan on/off
         l = ganti gambar wajah (mati / kontur / mesh / titik)
         i = balik arah putaran servo (tersimpan di head_tracker_settings.json)

Jalankan:  python head_tracker.py            (port dari konstanta SERIAL_PORT)
           python head_tracker.py --port COM5
           python head_tracker.py --port auto  (cari ESP32 otomatis)
           python head_tracker.py --camera-name "HD User Facing"   (pilih webcam berdasarkan nama)
           python head_tracker.py --camera 1   (paksa index tertentu)
"""

import argparse
import math
import json
import os
import sys
import time
import urllib.request

# Harus di-set SEBELUM import cv2: tanpa ini backend MSMF di Windows bisa butuh 10-30 detik
# untuk membuka webcam.
os.environ.setdefault("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0")

import cv2
import numpy as np
import serial
import serial.tools.list_ports

import mediapipe as mp
from mediapipe.tasks import python as mp_tasks
from mediapipe.tasks.python import vision as mp_vision


# =====================================================================================
# KONSTANTA YANG BISA DIUBAH  (semua angka penting ada di sini)
# =====================================================================================

# ---- Serial ----
SERIAL_PORT = "COM3"            # Ganti sesuai Device Manager. "auto" = cari otomatis.
SERIAL_BAUD = 115200
SERIAL_RECONNECT_INTERVAL_S = 2.0   # Jeda antar percobaan sambung ulang kalau ESP32 dicabut
SEND_MIN_DELTA_DEG = 0.5        # Hanya kirim kalau sudut servo berubah >= 0.5°
SEND_MAX_RATE_HZ = 50.0         # Maksimal 50 pesan per detik
HEARTBEAT_INTERVAL_S = 0.3      # Kalau tidak ada pesan sudut, kirim "H\n" agar failsafe ESP32 tidak aktif

# ---- Kamera ----
# Kamera dipilih berdasarkan NAMA (index bisa berubah kalau ada webcam virtual seperti Iriun/OBS).
CAMERA_NAME = "HD User Facing"  # nama webcam bawaan laptop (lihat daftar yang dicetak saat program mulai)
                                # "" = otomatis: pilih kamera pertama yang BUKAN kamera virtual
VIRTUAL_CAMERA_KEYWORDS = ("iriun", "obs", "virtual", "droidcam", "epoccam", "manycam",
                           "snap camera", "xsplit", "nvidia broadcast", "camo")
CAMERA_INDEX = None             # isi angka (mis. 1) hanya untuk memaksa index tertentu; None = pakai nama
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FPS = 30                 # FPS lebih tinggi = jeda lebih kecil dan gerakan lebih halus
MIRROR_DISPLAY = True           # Tampilan seperti cermin (hanya tampilan, perhitungan tidak terpengaruh)

# ---- MediaPipe ----
MODEL_FILENAME = "face_landmarker.task"
MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/face_landmarker/"
             "face_landmarker/float16/1/face_landmarker.task")
MIN_DETECTION_CONFIDENCE = 0.5
MIN_PRESENCE_CONFIDENCE = 0.5
MIN_TRACKING_CONFIDENCE = 0.5

# ---- Kalibrasi ----
CALIBRATION_DURATION_S = 2.0    # Lama menghadap lurus saat kalibrasi
CALIBRATION_MIN_SAMPLES = 15    # Minimal jumlah sampel wajah agar kalibrasi sah

# ---- Sumbu YAW (kiri-kanan) -> servo 1 ----
YAW_INVERT = False              # True kalau servo bergerak berlawanan arah tolehan.
                                # Bisa juga dibalik saat program jalan dengan tombol 'i'; pilihan itu
                                # disimpan di SETTINGS_FILE dan dipakai lagi (mengalahkan nilai ini).
SETTINGS_FILE = "head_tracker_settings.json"   # disimpan di folder yang sama dengan skrip ini
YAW_DEADZONE_DEG = 3.0          # Tolehan < ±3° dianggap lurus (servo diam di tengah)
YAW_INPUT_MIN_DEG = -45.0       # Yaw -45° -> SERVO_MIN
YAW_INPUT_MAX_DEG = 45.0        # Yaw +45° -> SERVO_MAX
YAW_SERVO_MIN_DEG = 0.0
YAW_SERVO_CENTER_DEG = 90.0
YAW_SERVO_MAX_DEG = 180.0
# Setelan responsif: servo mencapai 90% posisi ±20 ms setelah kepala berhenti (sebelumnya ±150 ms),
# gemetar saat diam praktis sama. Kalau servo mulai gemetar, turunkan MIN_CUTOFF ke 1.0 dulu.
YAW_RATE_LIMIT_DEG_PER_S = 720.0   # Batas kecepatan perubahan sudut servo (SG90 maks ±600°/s)
YAW_FILTER_MIN_CUTOFF = 1.5     # One Euro: makin kecil = makin halus saat diam (tapi lebih lambat)
YAW_FILTER_BETA = 0.12          # One Euro: makin besar = makin responsif saat bergerak cepat
YAW_FILTER_D_CUTOFF = 1.0

# ---- Sumbu PITCH (atas-bawah) -> servo 2 (BELUM AKTIF) ----
ENABLE_PITCH = False            # Ubah ke True kalau servo ke-2 sudah dipasang (dan aktifkan juga di ESP32)
PITCH_INVERT = False
PITCH_DEADZONE_DEG = 3.0
PITCH_INPUT_MIN_DEG = -30.0
PITCH_INPUT_MAX_DEG = 30.0
PITCH_SERVO_MIN_DEG = 30.0
PITCH_SERVO_CENTER_DEG = 90.0
PITCH_SERVO_MAX_DEG = 150.0
PITCH_RATE_LIMIT_DEG_PER_S = 720.0
PITCH_FILTER_MIN_CUTOFF = 1.5
PITCH_FILTER_BETA = 0.12
PITCH_FILTER_D_CUTOFF = 1.0


# =====================================================================================
# MODEL WAJAH 3D UNTUK solvePnP
# =====================================================================================
# Indeks landmark MediaPipe Face Mesh (478 titik).
# Catatan: "kanan subjek" tampil di sisi KIRI gambar kamera (gambar belum di-mirror).
LANDMARK_IDS = {
    "nose_tip": 1,
    "chin": 152,
    "eye_outer_img_left": 33,     # sudut luar mata kanan subjek
    "eye_outer_img_right": 263,   # sudut luar mata kiri subjek
    "mouth_img_left": 61,         # sudut mulut kanan subjek
    "mouth_img_right": 291,       # sudut mulut kiri subjek
}

# Koordinat 3D wajah generik (satuan bebas, ~0.1 mm) dalam konvensi kamera OpenCV:
# x ke kanan gambar, y ke BAWAH, z menjauhi kamera. Ujung hidung = titik asal.
# Karena konvensinya sama dengan kamera, wajah yang menghadap lurus menghasilkan rotasi ~identitas,
# sehingga yaw/pitch tidak "terbalik 180°" seperti pada model y-ke-atas.
MODEL_POINTS_3D = np.array([
    (0.0, 0.0, 0.0),          # ujung hidung
    (0.0, 330.0, 65.0),       # dagu
    (-225.0, -170.0, 135.0),  # sudut luar mata (kiri gambar)
    (225.0, -170.0, 135.0),   # sudut luar mata (kanan gambar)
    (-150.0, 150.0, 125.0),   # sudut mulut (kiri gambar)
    (150.0, 150.0, 125.0),    # sudut mulut (kanan gambar)
], dtype=np.float64)

LANDMARK_ORDER = ["nose_tip", "chin", "eye_outer_img_left", "eye_outer_img_right",
                  "mouth_img_left", "mouth_img_right"]


# =====================================================================================
# FILTER ONE EURO
# =====================================================================================
# Kenapa One Euro, bukan EMA?
#   EMA punya satu konstanta: kalau dibuat halus (anti-gemetar) maka jadi lambat/telat saat menoleh
#   cepat; kalau dibuat cepat maka gemetar saat diam. One Euro mengubah tingkat penghalusan otomatis
#   berdasarkan kecepatan sinyal: saat kepala diam -> sangat halus, saat menoleh cepat -> hampir tanpa
#   delay. Kodenya tetap pendek (±20 baris), jadi tidak ada alasan memakai EMA.
class LowPass:
    def __init__(self):
        self.y = None

    def apply(self, x, alpha):
        self.y = x if self.y is None else alpha * x + (1.0 - alpha) * self.y
        return self.y


class OneEuroFilter:
    def __init__(self, min_cutoff, beta, d_cutoff):
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.d_cutoff = d_cutoff
        self.reset()

    def reset(self):
        self.x_filt = LowPass()
        self.dx_filt = LowPass()
        self.last_x = None
        self.last_t = None

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2.0 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, x, t):
        if self.last_t is None:
            self.last_x, self.last_t = x, t
            self.dx_filt.apply(0.0, 1.0)
            return self.x_filt.apply(x, 1.0)
        dt = max(t - self.last_t, 1e-3)
        dx = (x - self.last_x) / dt
        edx = self.dx_filt.apply(dx, self._alpha(self.d_cutoff, dt))
        cutoff = self.min_cutoff + self.beta * abs(edx)
        self.last_x, self.last_t = x, t
        return self.x_filt.apply(x, self._alpha(cutoff, dt))


# =====================================================================================
# KONFIGURASI + PEMROSESAN PER SUMBU (yaw / pitch)
# =====================================================================================
# Satu objek Axis = satu servo. Menambah servo ke-2 cukup membuat Axis baru dengan key "P".
class Axis:
    def __init__(self, key, invert, deadzone, in_min, in_max, out_min, out_center, out_max,
                 rate_limit, f_min_cutoff, f_beta, f_d_cutoff):
        self.key = key                      # huruf di protokol serial: "Y" atau "P"
        self.invert = invert
        self.deadzone = deadzone
        self.in_min, self.in_max = in_min, in_max
        self.out_min, self.out_center, self.out_max = out_min, out_center, out_max
        self.rate_limit = rate_limit
        self.filter = OneEuroFilter(f_min_cutoff, f_beta, f_d_cutoff)
        self.offset = 0.0                   # titik nol dari kalibrasi
        self.raw = 0.0                      # sudut kepala mentah (sebelum kalibrasi)
        self.relative = 0.0                 # sudut kepala setelah dikurangi offset
        self.filtered = 0.0                 # setelah filter One Euro
        self.servo = out_center             # sudut servo setelah mapping + rate limit
        self.last_sent = None               # sudut terakhir yang benar-benar terkirim

    def reset_motion(self):
        """Dipanggil setelah kalibrasi / wajah hilang lama: filter mulai dari awal."""
        self.filter.reset()

    def apply_deadzone(self, v):
        # Deadzone "kontinu": di dalam ±deadzone hasilnya 0, di luar itu dikurangi deadzone lalu
        # diskalakan ulang, sehingga tidak ada loncatan saat keluar deadzone dan ±45° tetap
        # menghasilkan sudut servo penuh.
        dz = self.deadzone
        if abs(v) <= dz:
            return 0.0
        limit = self.in_max if v > 0 else -self.in_min
        if limit <= dz:
            return 0.0
        return math.copysign((abs(v) - dz) * limit / (limit - dz), v)

    def map_to_servo(self, v):
        # Mapping linier dua sisi: [in_min..0] -> [out_min..center], [0..in_max] -> [center..out_max].
        # Dua sisi terpisah agar rentang tidak simetris pun tetap memetakan 0° ke tengah.
        if self.invert:
            v = -v
        v = max(self.in_min, min(self.in_max, v))      # clamp input
        if v >= 0:
            out = self.out_center + (v / self.in_max) * (self.out_max - self.out_center)
        else:
            out = self.out_center + (v / self.in_min) * (self.out_min - self.out_center)
        return max(self.out_min, min(self.out_max, out))  # clamp output

    def update(self, raw_angle, t, dt):
        """Proses satu sampel sudut kepala, hasilnya disimpan di self.servo."""
        self.raw = raw_angle
        self.relative = raw_angle - self.offset
        self.filtered = self.filter(self.relative, t)
        target = self.map_to_servo(self.apply_deadzone(self.filtered))
        # Rate limit: perubahan maksimum per frame = rate_limit (°/detik) x dt (detik/frame).
        # Dibuat berbasis waktu agar perilakunya sama walau FPS naik-turun (30 fps -> 8°/frame).
        max_step = self.rate_limit * dt
        self.servo += max(-max_step, min(max_step, target - self.servo))
        return self.servo


# =====================================================================================
# POSE KEPALA DENGAN solvePnP
# =====================================================================================
class HeadPoseEstimator:
    def __init__(self, width, height):
        focal = float(width)  # perkiraan focal length webcam (cukup akurat untuk sudut relatif)
        self.camera_matrix = np.array([[focal, 0, width / 2.0],
                                       [0, focal, height / 2.0],
                                       [0, 0, 1]], dtype=np.float64)
        self.dist_coeffs = np.zeros((4, 1))
        self.rvec = None
        self.tvec = None

    def reset(self):
        self.rvec = None
        self.tvec = None

    def estimate(self, image_points):
        """Return (yaw_deg, pitch_deg, roll_deg) atau None kalau gagal."""
        if self.rvec is None:
            ok, rvec, tvec = cv2.solvePnP(MODEL_POINTS_3D, image_points, self.camera_matrix,
                                          self.dist_coeffs, flags=cv2.SOLVEPNP_SQPNP)
        else:
            # Pakai hasil frame sebelumnya sebagai tebakan awal -> lebih stabil & cepat.
            ok, rvec, tvec = cv2.solvePnP(MODEL_POINTS_3D, image_points, self.camera_matrix,
                                          self.dist_coeffs, self.rvec.copy(), self.tvec.copy(),
                                          useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok or tvec[2, 0] <= 0:
            self.reset()
            return None
        self.rvec, self.tvec = rvec, tvec

        R, _ = cv2.Rodrigues(rvec)
        # Dekomposisi R = Rz(roll) * Ry(yaw) * Rx(pitch).
        sy = math.sqrt(R[2, 1] ** 2 + R[2, 2] ** 2)
        pitch = math.degrees(math.atan2(R[2, 1], R[2, 2]))
        yaw = math.degrees(math.atan2(-R[2, 0], sy))
        roll = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        # Konvensi hasil: yaw POSITIF = subjek menoleh ke KANAN-nya, pitch POSITIF = menunduk.
        return yaw, pitch, roll

    def project_nose_direction(self, length=400.0):
        """Titik 2D ujung garis arah hidung (untuk visualisasi)."""
        pts = np.array([(0.0, 0.0, 0.0), (0.0, 0.0, -length)])
        img, _ = cv2.projectPoints(pts, self.rvec, self.tvec, self.camera_matrix, self.dist_coeffs)
        return tuple(map(int, img[0, 0])), tuple(map(int, img[1, 0]))


# =====================================================================================
# KONEKSI SERIAL YANG TAHAN CABUT-PASANG
# =====================================================================================
class SerialLink:
    def __init__(self, port, baud):
        self.port_setting = port
        self.baud = baud
        self.ser = None
        self.port = None
        self.last_attempt = -1e9
        self.status = "belum tersambung"
        self.last_esp_line = ""
        self._rx_buf = b""

    @property
    def connected(self):
        return self.ser is not None and self.ser.is_open

    @staticmethod
    def find_esp32_port():
        # Cari chip USB-serial yang umum di board ESP32 (CP210x, CH340, CH9102, FTDI).
        keywords = ("CP210", "CH340", "CH910", "USB-SERIAL", "USB SERIAL", "UART", "FTDI", "SILICON LABS")
        for p in serial.tools.list_ports.comports():
            text = f"{p.description} {p.manufacturer or ''}".upper()
            if any(k in text for k in keywords):
                return p.device
        return None

    def try_connect(self, now):
        if self.connected or now - self.last_attempt < SERIAL_RECONNECT_INTERVAL_S:
            return
        self.last_attempt = now
        port = self.port_setting
        if port is None or str(port).lower() == "auto":
            port = self.find_esp32_port()
            if port is None:
                self.status = "ESP32 tidak ditemukan (cek kabel USB/driver)"
                return
        try:
            s = serial.Serial()
            s.port = port
            s.baudrate = self.baud
            s.timeout = 0
            s.write_timeout = 0.05
            # DTR/RTS dimatikan SEBELUM open agar ESP32 tidak ter-reset setiap kali port dibuka.
            s.dtr = False
            s.rts = False
            s.open()
            self.ser, self.port = s, port
            self.status = f"TERSAMBUNG {port}"
            print(f"[SERIAL] Tersambung ke {port} @ {self.baud}")
        except (serial.SerialException, OSError, ValueError) as e:
            self.ser = None
            self.status = f"gagal buka {port}, coba lagi..."
            print(f"[SERIAL] Gagal membuka {port}: {e}")

    def _drop(self, err):
        print(f"[SERIAL] Koneksi putus: {err}. Mencoba sambung ulang tiap {SERIAL_RECONNECT_INTERVAL_S:.0f} detik...")
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.ser = None
        self.status = "TERPUTUS - menyambung ulang..."

    def send(self, line):
        if not self.connected:
            return False
        try:
            self.ser.write(line.encode("ascii"))
            return True
        except serial.SerialTimeoutException:
            return False   # buffer penuh sesaat; lewati pesan ini, jangan putuskan koneksi
        except (serial.SerialException, OSError) as e:
            self._drop(e)
            return False

    def poll_rx(self):
        """Baca pesan dari ESP32 (mis. 'READY') tanpa blocking, simpan baris terakhir."""
        if not self.connected:
            return
        try:
            n = self.ser.in_waiting
            if n:
                self._rx_buf += self.ser.read(n)
                *lines, self._rx_buf = self._rx_buf.split(b"\n")
                for ln in lines:
                    txt = ln.decode("ascii", "ignore").strip()
                    if txt:
                        self.last_esp_line = txt
                        print(f"[ESP32] {txt}")
                self._rx_buf = self._rx_buf[-256:]
        except (serial.SerialException, OSError) as e:
            self._drop(e)

    def close(self):
        try:
            if self.ser:
                self.ser.flush()
                self.ser.close()
        except Exception:
            pass
        self.ser = None


# =====================================================================================
# UTILITAS
# =====================================================================================
def settings_path():
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), SETTINGS_FILE)


def load_settings():
    """Baca pengaturan tersimpan (mis. arah servo). File rusak/tidak ada -> {}."""
    try:
        with open(settings_path(), "r", encoding="utf-8") as f:
            data = json.load(f)
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def save_settings(data):
    try:
        with open(settings_path(), "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2)
    except OSError as e:
        print(f"[SETTING] Gagal menyimpan {SETTINGS_FILE}: {e}")


def load_model_bytes():
    """Baca model MediaPipe; unduh otomatis (±3.6 MB) kalau belum ada di folder skrip."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), MODEL_FILENAME)
    if not os.path.exists(path):
        print(f"[MODEL] {MODEL_FILENAME} belum ada, mengunduh dari {MODEL_URL} ...")
        tmp = path + ".part"
        urllib.request.urlretrieve(MODEL_URL, tmp)
        os.replace(tmp, path)
        print("[MODEL] Selesai diunduh.")
    # Dibaca sebagai bytes (bukan path) agar aman dari masalah path Windows yang berisi spasi/non-ASCII.
    with open(path, "rb") as f:
        return f.read()


def camera_backends():
    # Windows: MSMF dulu karena di banyak webcam laptop MSMF memberi 30 FPS, sedangkan DirectShow
    # hanya ±15-20 FPS (diukur di laptop ini: MSMF 30 FPS, DSHOW 15-20 FPS). DSHOW jadi cadangan.
    if sys.platform.startswith("win"):
        return [(cv2.CAP_MSMF, "MSMF"), (cv2.CAP_DSHOW, "DirectShow")]
    return [(cv2.CAP_ANY, "default")]


def pick_camera(cams, name):
    """Dari daftar kamera satu backend, pilih berdasarkan nama, lalu kamera non-virtual pertama."""
    if name:
        for c in cams:
            if name.lower() in c.name.lower():
                return c
    for c in cams:
        if not any(k in c.name.lower() for k in VIRTUAL_CAMERA_KEYWORDS):
            return c
    return None


def open_camera(index, backend):
    cap = cv2.VideoCapture(index, backend)
    if cap.isOpened():
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT)
        cap.set(cv2.CAP_PROP_FPS, CAMERA_FPS)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # ambil frame terbaru, bukan frame lama di antrean
        for _ in range(10):             # beberapa webcam butuh beberapa frame untuk "bangun"
            ok, frame = cap.read()
            if ok and frame is not None:
                return cap
            time.sleep(0.05)
    cap.release()
    return None


def open_best_camera(name, forced_index):
    """Buka webcam: coba tiap backend, pilih kamera berdasarkan nama (lewati kamera virtual).
    Return (cap, label) atau (None, pesan)."""
    try:
        from cv2_enumerate_cameras import enumerate_cameras
    except Exception as e:
        enumerate_cameras = None
        print(f"[KAMERA] Tidak bisa membaca nama kamera ({e}); memakai index.")
    listed = False
    for backend, bname in camera_backends():
        if forced_index is not None or enumerate_cameras is None:
            idx = 0 if forced_index is None else forced_index
            label = f"index {idx}"
        else:
            try:
                cams = list(enumerate_cameras(backend))
            except Exception:
                cams = []
            if cams and not listed:
                print("[KAMERA] Kamera terdeteksi:")
                for c in cams:
                    print(f"         index {c.index}: {c.name}")
                listed = True
            chosen = pick_camera(cams, name)
            if chosen is None:
                continue
            idx, label = chosen.index, chosen.name
        cap = open_camera(idx, backend)
        if cap is not None:
            return cap, f"{label} (index {idx}, {bname})"
        print(f"[KAMERA] Gagal membuka {label} lewat {bname}, mencoba backend lain...")
    return None, "tidak ada webcam yang bisa dibuka"


def build_message(axes):
    # Format: "Y:92.5\n"  atau (pitch aktif) "Y:92.5,P:88.0\n"
    return ",".join(f"{a.key}:{a.servo:.1f}" for a in axes) + "\n"


# =====================================================================================
# TAMPILAN (HUD)
# =====================================================================================
# Warna dalam format BGR (urutan OpenCV).
COL_BG = (24, 22, 20)          # latar panel
COL_CARD = (38, 35, 32)        # latar kartu di panel
COL_LINE = (70, 66, 62)        # garis halus / grid
COL_TEXT = (235, 235, 235)
COL_MUTED = (150, 148, 145)
COL_ACCENT = (255, 190, 60)    # biru langit: nilai utama
COL_OK = (110, 215, 90)        # hijau
COL_WARN = (60, 170, 255)      # oranye
COL_BAD = (80, 80, 235)        # merah
FONT = cv2.FONT_HERSHEY_SIMPLEX
PANEL_WIDTH = 300              # lebar panel info di kanan kamera
HISTORY_SECONDS = 6.0          # panjang grafik riwayat yaw
# Mode gambar wajah, yang pertama = default. "mati" = hanya kotak hijau.
# Tombol 'l' mengganti mode saat program berjalan.
MESH_MODES = ("mati", "kontur", "mesh", "titik")

FACE_CONTOURS = [(c.start, c.end) for c in mp_vision.FaceLandmarksConnections.FACE_LANDMARKS_CONTOURS]
FACE_TESSELATION = [(c.start, c.end) for c in mp_vision.FaceLandmarksConnections.FACE_LANDMARKS_TESSELATION]


def put_text(img, text, org, color=COL_TEXT, scale=0.5, thickness=1):
    cv2.putText(img, text, org, FONT, scale, color, thickness, cv2.LINE_AA)


def put_text_right(img, text, right_x, y, color=COL_TEXT, scale=0.5, thickness=1):
    (tw, _), _ = cv2.getTextSize(text, FONT, scale, thickness)
    put_text(img, text, (right_x - tw, y), color, scale, thickness)


def put_text_center(img, text, cx, y, color=COL_TEXT, scale=0.5, thickness=1):
    (tw, _), _ = cv2.getTextSize(text, FONT, scale, thickness)
    put_text(img, text, (cx - tw // 2, y), color, scale, thickness)


def blend_rect(img, p1, p2, color, alpha):
    """Kotak semi-transparan (hanya area kotak yang di-blend, jadi tetap ringan)."""
    x1, y1 = max(0, p1[0]), max(0, p1[1])
    x2, y2 = min(img.shape[1], p2[0]), min(img.shape[0], p2[1])
    if x2 <= x1 or y2 <= y1:
        return
    roi = img[y1:y2, x1:x2]
    overlay = np.empty_like(roi)
    overlay[:] = color
    cv2.addWeighted(overlay, alpha, roi, 1 - alpha, 0, roi)


def draw_corner_box(img, x1, y1, x2, y2, color, length_ratio=0.22, thickness=2):
    """Kotak wajah gaya 'bracket' (hanya sudut-sudutnya)."""
    lx = int((x2 - x1) * length_ratio)
    ly = int((y2 - y1) * length_ratio)
    for (cx, cy, dx, dy) in ((x1, y1, 1, 1), (x2, y1, -1, 1), (x1, y2, 1, -1), (x2, y2, -1, -1)):
        cv2.line(img, (cx, cy), (cx + dx * lx, cy), color, thickness, cv2.LINE_AA)
        cv2.line(img, (cx, cy), (cx, cy + dy * ly), color, thickness, cv2.LINE_AA)


def draw_face_overlay(frame, lms, pts2d, pose, mesh_mode, box_color):
    """Gambar wajah di frame ASLI (sebelum mirror) agar posisi garis tepat."""
    h, w = frame.shape[:2]
    pts = np.array([(p.x * w, p.y * h) for p in lms], dtype=np.float32)
    if mesh_mode == "kontur":
        segs = [pts[[a, b]].astype(np.int32) for a, b in FACE_CONTOURS]
        cv2.polylines(frame, segs, False, (230, 230, 230), 1, cv2.LINE_AA)
    elif mesh_mode == "mesh":
        overlay = frame.copy()
        segs = [pts[[a, b]].astype(np.int32) for a, b in FACE_TESSELATION]
        cv2.polylines(overlay, segs, False, (200, 200, 200), 1, cv2.LINE_AA)
        cv2.addWeighted(overlay, 0.45, frame, 0.55, 0, frame)
    elif mesh_mode == "titik":
        for x, y in pts[::2]:
            cv2.circle(frame, (int(x), int(y)), 1, (220, 220, 220), -1, cv2.LINE_AA)

    x1, y1 = pts.min(axis=0).astype(int)
    x2, y2 = pts.max(axis=0).astype(int)
    pad = int(0.08 * (x2 - x1))
    draw_corner_box(frame, x1 - pad, y1 - pad, x2 + pad, y2 + pad, box_color)

    if mesh_mode != "mati":
        for (x, y) in pts2d:   # 6 titik kunci solvePnP
            cv2.circle(frame, (int(x), int(y)), 4, COL_ACCENT, -1, cv2.LINE_AA)
            cv2.circle(frame, (int(x), int(y)), 4, (20, 20, 20), 1, cv2.LINE_AA)
        p1, p2 = pose.project_nose_direction()
        cv2.arrowedLine(frame, p1, p2, COL_ACCENT, 2, cv2.LINE_AA, tipLength=0.15)


class Hud:
    """Menyusun tampilan: kamera di kiri, panel info di kanan."""

    def __init__(self, cam_w, cam_h):
        self.cam_w, self.cam_h = cam_w, cam_h
        self.history = []           # [(waktu, yaw_filter)] untuk grafik

    def push_history(self, t, value):
        self.history.append((t, value))
        while self.history and t - self.history[0][0] > HISTORY_SECONDS:
            self.history.pop(0)

    # ---------- komponen panel ----------
    @staticmethod
    def _card(img, x, y, w, h, title=None):
        cv2.rectangle(img, (x, y), (x + w, y + h), COL_CARD, -1)
        if title:
            put_text(img, title, (x + 10, y + 18), COL_MUTED, 0.42)

    @staticmethod
    def _status_row(img, x, y, label, value, color):
        cv2.circle(img, (x + 6, y - 4), 5, color, -1, cv2.LINE_AA)
        put_text(img, label, (x + 18, y), COL_MUTED, 0.45)
        put_text(img, value, (x + 100, y), COL_TEXT, 0.45)

    @staticmethod
    def _dial(img, cx, cy, r, angle_sent, angle_target, axis):
        """Dial setengah lingkaran: posisi servo 0..180 derajat."""
        def pt(deg, rad):
            a = math.radians(180 - deg)        # 0° di kiri, 180° di kanan
            return int(cx + rad * math.cos(a)), int(cy - rad * math.sin(a))

        # busur dasar + rentang yang diizinkan
        cv2.ellipse(img, (cx, cy), (r, r), 0, 180, 360, COL_LINE, 6, cv2.LINE_AA)
        a0, a1 = 180 + axis.out_min, 180 + axis.out_max
        cv2.ellipse(img, (cx, cy), (r, r), 0, a0, a1, (90, 84, 78), 6, cv2.LINE_AA)
        # garis skala tiap 30°
        for d in range(0, 181, 30):
            cv2.line(img, pt(d, r + 6), pt(d, r + 12 if d % 90 == 0 else r + 9), COL_MUTED, 1, cv2.LINE_AA)
        put_text_center(img, "0", pt(0, r)[0], cy + 18, COL_MUTED, 0.38)
        put_text_center(img, "90", cx, cy - r - 18, COL_MUTED, 0.38)
        put_text_center(img, "180", pt(180, r)[0], cy + 18, COL_MUTED, 0.38)
        # jarum target (tipis) dan jarum terkirim (tebal)
        if angle_target is not None:
            cv2.line(img, (cx, cy), pt(angle_target, r - 14), COL_MUTED, 1, cv2.LINE_AA)
        if angle_sent is not None:
            cv2.line(img, (cx, cy), pt(angle_sent, r - 8), COL_ACCENT, 3, cv2.LINE_AA)
            cv2.circle(img, pt(angle_sent, r), 6, COL_ACCENT, -1, cv2.LINE_AA)
        cv2.circle(img, (cx, cy), 6, COL_TEXT, -1, cv2.LINE_AA)

    @staticmethod
    def _yaw_bar(img, x, y, w, raw, filt, axis):
        """Bar horizontal yaw: rentang input, deadzone, penanda mentah & filter."""
        lo, hi = axis.in_min, axis.in_max

        def px(v):
            v = max(lo, min(hi, v))
            return int(x + (v - lo) / (hi - lo) * w)

        cv2.rectangle(img, (x, y - 4), (x + w, y + 4), COL_LINE, -1)
        cv2.rectangle(img, (px(-axis.deadzone), y - 4), (px(axis.deadzone), y + 4), COL_WARN, -1)
        cv2.line(img, (px(0), y - 9), (px(0), y + 9), COL_MUTED, 1)
        if raw is not None:
            cv2.line(img, (px(raw), y - 10), (px(raw), y + 10), COL_MUTED, 2, cv2.LINE_AA)
        if filt is not None:
            cv2.circle(img, (px(filt), y), 7, COL_ACCENT, -1, cv2.LINE_AA)
        put_text(img, f"{lo:+.0f}", (x - 4, y + 24), COL_MUTED, 0.38)
        put_text_center(img, "0", px(0), y + 24, COL_MUTED, 0.38)
        put_text_right(img, f"{hi:+.0f}", x + w + 4, y + 24, COL_MUTED, 0.38)

    def _graph(self, img, x, y, w, h, axis, now):
        cv2.rectangle(img, (x, y), (x + w, y + h), (30, 28, 26), -1)
        lo, hi = axis.in_min, axis.in_max

        def py(v):
            v = max(lo, min(hi, v))
            return int(y + h - (v - lo) / (hi - lo) * h)

        # pita deadzone + garis nol
        cv2.rectangle(img, (x, py(axis.deadzone)), (x + w, py(-axis.deadzone)), (40, 55, 70), -1)
        cv2.line(img, (x, py(0)), (x + w, py(0)), COL_LINE, 1)
        if len(self.history) >= 2:
            pts = np.array([(int(x + w - (now - t) / HISTORY_SECONDS * w), py(v))
                            for t, v in self.history], dtype=np.int32)
            cv2.polylines(img, [pts], False, COL_ACCENT, 2, cv2.LINE_AA)

    # ---------- susun semua ----------
    def render(self, view, s):
        """view = frame kamera (sudah di-mirror bila perlu). s = dict status dari main loop."""
        h = self.cam_h
        canvas = np.empty((h, self.cam_w + PANEL_WIDTH, 3), dtype=np.uint8)
        canvas[:, :self.cam_w] = view
        canvas[:, self.cam_w:] = COL_BG
        cam = canvas[:, :self.cam_w]
        yaw = s["yaw_axis"]

        # ---- overlay di atas kamera ----
        if s["calibrating"]:
            # Di bagian bawah agar tidak menutupi wajah.
            top = h - 100
            blend_rect(cam, (0, top), (self.cam_w, h), (0, 0, 0), 0.6)
            put_text_center(cam, "KALIBRASI", self.cam_w // 2, top + 30, COL_ACCENT, 0.8, 2)
            put_text_center(cam, "Hadap lurus ke kamera dan diam", self.cam_w // 2, top + 56, COL_TEXT, 0.5)
            bx1, bx2, by = self.cam_w // 2 - 140, self.cam_w // 2 + 140, top + 74
            cv2.rectangle(cam, (bx1, by), (bx2, by + 8), COL_LINE, -1)
            cv2.rectangle(cam, (bx1, by), (bx1 + int((bx2 - bx1) * s["calib_progress"]), by + 8), COL_ACCENT, -1)
        elif not s["face_found"]:
            blend_rect(cam, (0, 0), (self.cam_w, 34), (0, 0, 60), 0.6)
            put_text_center(cam, "Wajah tidak terdeteksi - servo menahan posisi", self.cam_w // 2, 23,
                            COL_TEXT, 0.55)

        # ---- panel kanan ----
        x0 = self.cam_w + 14
        pw = PANEL_WIDTH - 28
        put_text(canvas, "HEAD TRACKER", (x0, 30), COL_TEXT, 0.62, 2)
        fps_col = COL_OK if s["fps"] >= 20 else (COL_WARN if s["fps"] >= 12 else COL_BAD)
        put_text_right(canvas, f"{s['fps']:.0f} FPS", x0 + pw, 30, fps_col, 0.5)

        # status
        y = 46
        self._card(canvas, x0, y, pw, 78)
        self._status_row(canvas, x0 + 10, y + 22, "Serial", s["serial_text"],
                         COL_OK if s["serial_ok"] else COL_BAD)
        self._status_row(canvas, x0 + 10, y + 44, "Wajah", "terdeteksi" if s["face_found"] else "tidak ada",
                         COL_OK if s["face_found"] else COL_WARN)
        if s["calibrating"]:
            cal_txt, cal_col = "sedang...", COL_WARN
        else:
            cal_txt, cal_col = f"OK (offset {yaw.offset:+.1f})", COL_OK
        self._status_row(canvas, x0 + 10, y + 66, "Kalibrasi", cal_txt, cal_col)

        # dial servo
        y = 134
        self._card(canvas, x0, y, pw, 150, "SUDUT SERVO")
        if yaw.invert:
            put_text_right(canvas, "arah: TERBALIK", x0 + pw - 10, y + 18, COL_WARN, 0.42)
        else:
            put_text_right(canvas, "arah: normal", x0 + pw - 10, y + 18, COL_MUTED, 0.42)
        sent = yaw.last_sent
        self._dial(canvas, x0 + pw // 2, y + 118, 74, sent, yaw.servo if s["calibrated"] else None, yaw)
        put_text_center(canvas, f"{sent:.1f}" if sent is not None else "--", x0 + pw // 2, y + 145,
                        COL_ACCENT, 0.7, 2)

        # yaw
        y = 294
        self._card(canvas, x0, y, pw, 74, "YAW")
        # Baris judul: nilai mentah (abu-abu) di tengah, nilai setelah filter (biru) di kanan.
        put_text(canvas, f"mentah {s['yaw_raw']:+.1f}" if s["yaw_raw"] is not None else "mentah --",
                 (x0 + 56, y + 18), COL_MUTED, 0.38)
        if s["face_found"] and not s["calibrating"]:
            put_text_right(canvas, f"{yaw.filtered:+.1f} deg", x0 + pw - 10, y + 18, COL_ACCENT, 0.45)
            self._yaw_bar(canvas, x0 + 20, y + 38, pw - 40, yaw.relative, yaw.filtered, yaw)
        else:
            self._yaw_bar(canvas, x0 + 20, y + 38, pw - 40, None, None, yaw)
        if s["pitch_axis"] is not None and s["face_found"]:
            put_text_right(canvas, f"pitch {s['pitch_axis'].filtered:+.1f}", x0 + pw - 10, y + 70,
                           COL_MUTED, 0.38)

        # grafik
        y = 378
        self._card(canvas, x0, y, pw, 62, f"RIWAYAT {HISTORY_SECONDS:.0f} DETIK")
        self._graph(canvas, x0 + 10, y + 26, pw - 20, 30, yaw, s["now"])

        # bantuan tombol (2 baris)
        put_text(canvas, "q keluar   c kalibrasi   i balik arah servo", (x0, h - 26), COL_MUTED, 0.36)
        put_text(canvas, f"m mirror   l wajah: {s['mesh_mode']}", (x0, h - 10), COL_MUTED, 0.36)
        return canvas


# =====================================================================================
# PROGRAM UTAMA
# =====================================================================================
def main():
    parser = argparse.ArgumentParser(description="Head yaw tracker -> ESP32 servo")
    parser.add_argument("--port", default=SERIAL_PORT, help='Port serial, mis. COM3, atau "auto"')
    parser.add_argument("--camera", type=int, default=CAMERA_INDEX,
                        help="Paksa index webcam (default: pilih berdasarkan CAMERA_NAME)")
    parser.add_argument("--camera-name", default=CAMERA_NAME,
                        help='Nama (sebagian) webcam, mis. "HD User Facing"')
    args = parser.parse_args()

    # ---- Sumbu-sumbu yang aktif ----
    settings = load_settings()
    yaw_invert = bool(settings.get("yaw_invert", YAW_INVERT))
    print(f"[SETTING] Arah servo: {'TERBALIK' if yaw_invert else 'normal'} (tekan 'i' untuk membalik)")
    yaw_axis = Axis("Y", yaw_invert, YAW_DEADZONE_DEG, YAW_INPUT_MIN_DEG, YAW_INPUT_MAX_DEG,
                    YAW_SERVO_MIN_DEG, YAW_SERVO_CENTER_DEG, YAW_SERVO_MAX_DEG,
                    YAW_RATE_LIMIT_DEG_PER_S, YAW_FILTER_MIN_CUTOFF, YAW_FILTER_BETA, YAW_FILTER_D_CUTOFF)
    pitch_axis = Axis("P", PITCH_INVERT, PITCH_DEADZONE_DEG, PITCH_INPUT_MIN_DEG, PITCH_INPUT_MAX_DEG,
                      PITCH_SERVO_MIN_DEG, PITCH_SERVO_CENTER_DEG, PITCH_SERVO_MAX_DEG,
                      PITCH_RATE_LIMIT_DEG_PER_S, PITCH_FILTER_MIN_CUTOFF, PITCH_FILTER_BETA,
                      PITCH_FILTER_D_CUTOFF)
    axes = [yaw_axis] + ([pitch_axis] if ENABLE_PITCH else [])

    # ---- Kamera ----
    cap, cam_label = open_best_camera(args.camera_name, args.camera)
    if cap is None:
        print(f"[KAMERA] {cam_label}. Tutup aplikasi lain yang memakai kamera "
              f"(Zoom/Teams/Camera), dan cek Settings > Privacy > Camera.")
        return 1
    print(f"[KAMERA] Memakai: {cam_label}")
    ok, frame = cap.read()
    h, w = frame.shape[:2]
    print(f"[KAMERA] Resolusi {w}x{h}")

    # ---- MediaPipe Face Landmarker (mode VIDEO = memanfaatkan tracking antar frame) ----
    options = mp_vision.FaceLandmarkerOptions(
        base_options=mp_tasks.BaseOptions(model_asset_buffer=load_model_bytes()),
        running_mode=mp_vision.RunningMode.VIDEO,
        num_faces=1,
        min_face_detection_confidence=MIN_DETECTION_CONFIDENCE,
        min_face_presence_confidence=MIN_PRESENCE_CONFIDENCE,
        min_tracking_confidence=MIN_TRACKING_CONFIDENCE,
    )
    landmarker = mp_vision.FaceLandmarker.create_from_options(options)

    pose = HeadPoseEstimator(w, h)
    link = SerialLink(args.port, SERIAL_BAUD)
    mirror = MIRROR_DISPLAY
    hud = Hud(w, h)
    mesh_mode = MESH_MODES[0]

    # ---- State kalibrasi ----
    calibrating = True
    calib_start = time.monotonic()
    calib_samples = {a.key: [] for a in axes}
    calibrated = False
    print("[KALIBRASI] Hadap LURUS ke kamera selama 2 detik...")

    t0 = time.monotonic()
    last_ts_ms = -1
    prev_t = time.monotonic()
    fps = 0.0
    last_send_t = 0.0
    last_any_tx_t = 0.0

    cv2.namedWindow("Head Tracker", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Head Tracker", w + PANEL_WIDTH, h)

    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                print("[KAMERA] Gagal membaca frame, mencoba lagi...")
                time.sleep(0.05)
                continue

            now = time.monotonic()
            dt = max(now - prev_t, 1e-3)
            prev_t = now
            fps = 0.9 * fps + 0.1 * (1.0 / dt) if fps else 1.0 / dt

            # ---- Serial: sambung (ulang) bila perlu, baca balasan ESP32 ----
            link.try_connect(now)
            link.poll_rx()

            # ---- Deteksi landmark wajah ----
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            ts_ms = int((now - t0) * 1000)
            if ts_ms <= last_ts_ms:          # timestamp mode VIDEO wajib naik terus
                ts_ms = last_ts_ms + 1
            last_ts_ms = ts_ms
            result = landmarker.detect_for_video(mp_image, ts_ms)

            face_found = False
            angles = None
            if result.face_landmarks:
                lms = result.face_landmarks[0]
                pts2d = np.array([(lms[LANDMARK_IDS[k]].x * w, lms[LANDMARK_IDS[k]].y * h)
                                  for k in LANDMARK_ORDER], dtype=np.float64)
                angles = pose.estimate(pts2d)
                if angles is not None:
                    face_found = True
                    # Mesh wajah + kotak sudut + 6 titik kunci + panah arah hidung
                    draw_face_overlay(frame, lms, pts2d, pose, mesh_mode,
                                      COL_WARN if calibrating else COL_OK)
            else:
                pose.reset()

            yaw_raw = pitch_raw = None
            raw_by_key = {}
            if angles is not None:
                yaw_raw, pitch_raw, _roll = angles
                raw_by_key = {"Y": yaw_raw, "P": pitch_raw}

            # ---- Kalibrasi titik nol ----
            if calibrating:
                if face_found:
                    for a in axes:
                        calib_samples[a.key].append(raw_by_key[a.key])
                if now - calib_start >= CALIBRATION_DURATION_S:
                    n = len(calib_samples[axes[0].key])
                    if n >= CALIBRATION_MIN_SAMPLES:
                        for a in axes:
                            # Median dulu untuk buang outlier, lalu rata-rata sampel di sekitarnya.
                            s = np.array(calib_samples[a.key])
                            med = np.median(s)
                            keep = s[np.abs(s - med) < 5.0]
                            a.offset = float(keep.mean() if keep.size else med)
                            a.reset_motion()
                            a.servo = a.out_center
                            a.last_sent = None
                        calibrating = False
                        calibrated = True
                        print("[KALIBRASI] Selesai. Offset: " +
                              ", ".join(f"{a.key}={a.offset:+.1f}°" for a in axes))
                    else:
                        print(f"[KALIBRASI] Wajah kurang terlihat ({n} sampel). Mengulang...")
                        calib_start = now
                        calib_samples = {a.key: [] for a in axes}

            # ---- Proses sudut + kirim ke ESP32 ----
            if calibrated and not calibrating and face_found:
                for a in axes:
                    a.update(raw_by_key[a.key], now, dt)

                changed = any(a.last_sent is None or abs(a.servo - a.last_sent) >= SEND_MIN_DELTA_DEG
                              for a in axes)
                if changed and now - last_send_t >= 1.0 / SEND_MAX_RATE_HZ:
                    msg = build_message(axes)
                    if link.send(msg):
                        for a in axes:
                            a.last_sent = a.servo
                        last_send_t = now
                        last_any_tx_t = now
            # Wajah tidak terdeteksi -> TIDAK mengirim sudut baru (servo menahan posisi terakhir).

            # ---- Heartbeat: jaga agar failsafe ESP32 hanya aktif kalau laptop/program mati ----
            if link.connected and now - last_any_tx_t >= HEARTBEAT_INTERVAL_S:
                if link.send("H\n"):
                    last_any_tx_t = now

            # ---- Tampilan ----
            if calibrated and not calibrating and face_found:
                hud.push_history(now, yaw_axis.filtered)
            view = cv2.flip(frame, 1) if mirror else frame
            if link.connected:
                serial_text = f"{link.port} OK"
            elif "tidak ditemukan" in link.status:
                serial_text = "ESP32 tidak ada"
            else:
                serial_text = "menyambung..."
            canvas = hud.render(view, {
                "now": now,
                "fps": fps,
                "serial_ok": link.connected,
                "serial_text": serial_text,
                "face_found": face_found,
                "calibrating": calibrating,
                "calibrated": calibrated,
                "calib_progress": min(1.0, (now - calib_start) / CALIBRATION_DURATION_S),
                "yaw_raw": yaw_raw,
                "yaw_axis": yaw_axis,
                "pitch_axis": pitch_axis if ENABLE_PITCH else None,
                "mesh_mode": mesh_mode,
            })

            cv2.imshow("Head Tracker", canvas)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord("c"):
                calibrating = True
                calib_start = now
                calib_samples = {a.key: [] for a in axes}
                print("[KALIBRASI] Ulang: hadap LURUS ke kamera selama 2 detik...")
            if key == ord("m"):
                mirror = not mirror
            if key == ord("l"):
                mesh_mode = MESH_MODES[(MESH_MODES.index(mesh_mode) + 1) % len(MESH_MODES)]
            if key == ord("i"):
                # Balik arah servo. Rate limit membuat servo pindah ke posisi cerminnya dengan halus.
                yaw_axis.invert = not yaw_axis.invert
                settings["yaw_invert"] = yaw_axis.invert
                save_settings(settings)
                print(f"[SETTING] Arah servo: {'TERBALIK' if yaw_axis.invert else 'normal'} (tersimpan)")
            if cv2.getWindowProperty("Head Tracker", cv2.WND_PROP_VISIBLE) < 1:
                break   # jendela ditutup dengan tombol X
    except KeyboardInterrupt:
        pass
    finally:
        # ---- Keluar dengan rapi: servo kembali ke tengah ----
        print("[KELUAR] Mengembalikan servo ke tengah...")
        for a in axes:
            a.servo = a.out_center
        center_msg = build_message(axes)
        for _ in range(3):
            link.send(center_msg)
            time.sleep(0.03)
        link.close()
        landmarker.close()
        cap.release()
        cv2.destroyAllWindows()
        print("[KELUAR] Selesai.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
