#!/usr/bin/env python3
"""
DriveGuard: Integrated Smart Vehicle Safety and Drowsiness Detection System
for Raspberry Pi 4B.

Features:
- MCP3008 ADC for MQ gas/alcohol sensors (with fallback to digital GPIO)
- SW-420 vibration sensor (GPIO)
- MPU6050 6-axis accelerometer and gyroscope (I2C) for impact/crash detection
- Active buzzer (GPIO) and optional text-to-speech voice warnings (pyttsx3)
- 8-bit JHD162A 16x2 parallel LCD status and alert display
- NEO-6M GPS serial NMEA parsing (pynmea2)
- SIM900A GSM SMS emergency alerts via UART AT commands
- USB webcam + OpenCV Haar-cascade drowsiness detection (on-device)
- Timestamped evidence snapshot capture and CSV event logging
- Thread-safe alert queueing, per-event cooldowns, logging, and graceful shutdown
"""

import csv
import logging
import os
import queue
import signal
import sys
import threading
import time
from datetime import datetime as dt
from typing import Dict, List, Optional

import cv2
import numpy as np
import pynmea2
import serial

# Hardware libraries
try:
    import RPi.GPIO as GPIO
except Exception as e:
    print("RPi.GPIO not available. Are you on Raspberry Pi? Exiting.")
    raise SystemExit(e)

# SPI / ADC (MCP3008)
try:
    import spidev
except Exception:
    spidev = None

# MPU6050 library (optional dependency). If unavailable, IMU thread is disabled.
MPU_AVAILABLE = False
try:
    from mpu6050 import mpu6050

    MPU_AVAILABLE = True
except Exception:
    MPU_AVAILABLE = False

# Text-to-speech (optional dependency)
try:
    import pyttsx3

    TTS_AVAILABLE = True
except Exception:
    TTS_AVAILABLE = False


# ---------------- CONFIG ----------------
BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_DATA_DIR = os.path.join(BASE_DIR, "data")


def _parse_contacts(raw: str) -> List[str]:
    return [num.strip() for num in raw.split(",") if num.strip()]


CONFIG = {
    # ADC / MQ sensors
    "use_mcp3008": False,
    "mcp3008": {
        "spi_bus": 0,
        "spi_device": 0,
        "channels": {"mq2": 0, "mq3": 1, "mq135": 2},
    },
    "digital_sensors": {"mq2_pin": 22, "mq3_pin": 27, "mq135_pin": 17},
    # Vibration sensor and buzzer (BCM pin numbering)
    "vib_pin": 26,
    "buzz_pin": 25,
    # 16x2 JHD162A LCD (8-bit parallel mode)
    "lcd": {
        "rs": 4,
        "e": 18,
        "data_pins": [5, 6, 7, 8, 13, 19, 23, 24],
    },
    # Serial ports (UART)
    "gsm_port": os.environ.get("DRIVEGUARD_GSM_PORT", "/dev/ttyAMA0"),
    "gsm_baud": 115200,
    "gps_port": os.environ.get("DRIVEGUARD_GPS_PORT", "/dev/serial1"),
    "gps_baud": 9600,
    # Camera and drowsiness detection (OpenCV Haar cascades)
    "camera_index": int(os.environ.get("DRIVEGUARD_CAMERA_INDEX", "0")),
    "ear_threshold": 0.22,
    "ear_consec_frames": 8,
    # MPU6050 IMU (I2C)
    "use_mpu6050": True,
    "mpu6050_address": 0x68,
    "imu_threshold_m_s2": 15.0,
    "imu_gyro_threshold_dps": 300.0,
    # Emergency alerting and local storage
    "phone_numbers": _parse_contacts(os.environ.get("DRIVEGUARD_CONTACTS", "")),
    "photo_dir": os.environ.get(
        "DRIVEGUARD_PHOTO_DIR", os.path.join(DEFAULT_DATA_DIR, "photos")
    ),
    "record_dir": os.environ.get(
        "DRIVEGUARD_RECORD_DIR", os.path.join(DEFAULT_DATA_DIR, "records")
    ),
    "alert_cooldowns": {
        "smoke": 60,
        "alcohol": 60,
        "gas": 60,
        "vibration": 30,
        "drowsy": 30,
        "accident": 120,
    },
    "buzzer_duration": 3,
    "buzzer_repeats": 2,
}

# Create storage directories
os.makedirs(CONFIG["photo_dir"], exist_ok=True)
os.makedirs(CONFIG["record_dir"], exist_ok=True)

# Logging
LOG_FILE = os.environ.get(
    "DRIVEGUARD_LOG_FILE", os.path.join(DEFAULT_DATA_DIR, "driveguard.log")
)
os.makedirs(os.path.dirname(os.path.abspath(LOG_FILE)), exist_ok=True)
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(message)s",
    handlers=[logging.FileHandler(LOG_FILE), logging.StreamHandler(sys.stdout)],
)

# CSV event log
EVENT_LOG_FILE = os.path.join(CONFIG["record_dir"], "event_log.csv")
if not os.path.exists(EVENT_LOG_FILE):
    try:
        with open(EVENT_LOG_FILE, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["Timestamp", "Event", "GPS_Lat", "GPS_Lon", "Details"])
    except Exception:
        logging.exception("Failed to initialize CSV log file")


def log_event(event_type, gps_lat="N/A", gps_lon="N/A", extra_info=""):
    """Append an event row to the CSV log and write to the system logger."""
    timestamp = dt.now().strftime("%Y-%m-%d %H:%M:%S")
    try:
        with open(EVENT_LOG_FILE, "a", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([timestamp, event_type, gps_lat, gps_lon, extra_info])
    except Exception:
        logging.exception("Failed to write event to CSV")
    logging.info(
        "[LOG_EVENT] %s | %s | %s,%s | %s",
        timestamp,
        event_type,
        gps_lat,
        gps_lon,
        extra_info,
    )


# ---------------- GPIO SETUP ----------------
GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)

GPIO.setup(CONFIG["vib_pin"], GPIO.IN, pull_up_down=GPIO.PUD_DOWN)
GPIO.setup(CONFIG["buzz_pin"], GPIO.OUT)
GPIO.output(CONFIG["buzz_pin"], GPIO.LOW)

# LCD pins
LCD_RS = CONFIG["lcd"]["rs"]
LCD_E = CONFIG["lcd"]["e"]
LCD_DATA_PINS = CONFIG["lcd"]["data_pins"]
GPIO.setup(LCD_RS, GPIO.OUT)
GPIO.setup(LCD_E, GPIO.OUT)
for pin in LCD_DATA_PINS:
    GPIO.setup(pin, GPIO.OUT)

if not CONFIG["use_mcp3008"]:
    for _, pin in CONFIG["digital_sensors"].items():
        GPIO.setup(pin, GPIO.IN, pull_up_down=GPIO.PUD_DOWN)

# SPI init for MCP3008
spi = None
if CONFIG["use_mcp3008"]:
    if spidev is None:
        logging.error("spidev not installed. Install spidev or set use_mcp3008=False")
        raise SystemExit("spidev missing")
    spi = spidev.SpiDev()
    spi.open(CONFIG["mcp3008"]["spi_bus"], CONFIG["mcp3008"]["spi_device"])
    spi.max_speed_hz = 1350000


# ---------------- LCD HELPERS ----------------
def lcd_pulse_enable():
    GPIO.output(LCD_E, False)
    time.sleep(0.0001)
    GPIO.output(LCD_E, True)
    time.sleep(0.0005)
    GPIO.output(LCD_E, False)
    time.sleep(0.0001)


def lcd_write_byte(byte_val: int, is_data: bool):
    GPIO.output(LCD_RS, is_data)
    for bit_index, pin in enumerate(LCD_DATA_PINS):
        bit = (byte_val >> bit_index) & 0x01
        GPIO.output(pin, bool(bit))
    lcd_pulse_enable()
    time.sleep(0.0001)


def lcd_clear():
    try:
        lcd_write_byte(0x01, False)
        time.sleep(0.002)
    except Exception:
        pass


def lcd_init():
    time.sleep(0.05)
    lcd_write_byte(0x38, False)
    lcd_write_byte(0x0C, False)
    lcd_write_byte(0x06, False)
    lcd_clear()


def lcd_set_cursor(line=1, pos=0):
    addr = 0x80 + (0x40 * (line - 1)) + pos
    lcd_write_byte(addr, False)


def lcd_message(text: str, line=1):
    text = str(text)
    try:
        lcd_set_cursor(line, 0)
        for ch in text.ljust(16)[:16]:
            lcd_write_byte(ord(ch), True)
    except Exception:
        logging.debug("lcd_message fail: %s", text)


try:
    lcd_init()
    lcd_message("System Booting", 1)
    lcd_message("Initializing...", 2)
except Exception:
    logging.exception("LCD init failed")


# ---------------- MCP3008 READ ----------------
def read_mcp3008_channel(ch: int) -> float:
    if spi is None:
        return 0.0
    cmd = [1, (8 + ch) << 4, 0]
    r = spi.xfer2(cmd)
    val = ((r[1] & 3) << 8) | r[2]
    return val / 1023.0


# ---------------- SERIAL HELPERS ----------------
def open_serial(port, baud, timeout=1.0):
    try:
        ser = serial.Serial(port, baud, timeout=timeout)
        ser.reset_input_buffer()
        logging.info("Opened serial %s at %d", port, baud)
        return ser
    except Exception:
        logging.exception("Cannot open serial %s", port)
        return None


gsm_ser = open_serial(CONFIG["gsm_port"], CONFIG["gsm_baud"], timeout=1.0)
gps_ser = open_serial(CONFIG["gps_port"], CONFIG["gps_baud"], timeout=1.0)
gsm_lock = threading.Lock()


# ---------------- GPS THREAD ----------------
gps_lock = threading.Lock()
gps_data = {"lat": None, "lon": None, "raw": None}


def gps_reader_thread():
    if not gps_ser:
        logging.warning("No GPS serial available")
        return
    logging.info("GPS thread started")
    while running_event.is_set():
        try:
            raw = gps_ser.readline()
            if not raw:
                time.sleep(0.1)
                continue
            try:
                line = raw.decode("ascii", errors="ignore").strip()
            except Exception:
                line = raw.decode("utf-8", errors="ignore").strip()
            if not line:
                continue
            with gps_lock:
                gps_data["raw"] = line
            if line.startswith(("$GPGGA", "$GPRMC", "$GNGGA", "$GNGLL")):
                try:
                    msg = pynmea2.parse(line)
                    if hasattr(msg, "latitude") and hasattr(msg, "longitude"):
                        with gps_lock:
                            gps_data["lat"] = msg.latitude
                            gps_data["lon"] = msg.longitude
                except pynmea2.ParseError:
                    logging.debug("NMEA parse error")
                except Exception:
                    logging.exception("NMEA parse unexpected error")
        except Exception:
            logging.exception("GPS read error")
            time.sleep(0.5)
    logging.info("GPS thread exiting")


def get_current_gps():
    with gps_lock:
        return gps_data.get("lat"), gps_data.get("lon")


def get_location_link():
    lat, lon = get_current_gps()
    if lat and lon:
        return f"https://maps.google.com/?q={lat},{lon}"
    return "Location not available"


# ---------------- GSM WORKER ----------------
sms_queue: "queue.Queue" = queue.Queue()


def gsm_send_at(cmd: bytes, wait_for: Optional[bytes] = None, timeout=5.0):
    if not gsm_ser:
        return b""
    with gsm_lock:
        try:
            gsm_ser.reset_input_buffer()
        except Exception:
            pass
        try:
            gsm_ser.write(cmd + b"\r")
        except Exception:
            logging.exception("Error writing AT")
            return b""
        deadline = time.time() + timeout
        buff = b""
        while time.time() < deadline and running_event.is_set():
            try:
                chunk = gsm_ser.read_all()
                if chunk:
                    buff += chunk
                    if wait_for and wait_for in buff:
                        break
            except Exception:
                logging.exception("Error reading GSM")
                break
            time.sleep(0.1)
        return buff


def gsm_worker_thread():
    if not gsm_ser:
        logging.warning("GSM serial not available, SMS disabled")
        return
    logging.info("GSM worker started")
    while running_event.is_set():
        try:
            contacts, message = sms_queue.get(timeout=1.0)
        except queue.Empty:
            continue

        if isinstance(contacts, str):
            contacts = [contacts]

        for number in contacts:
            logging.info("Sending SMS to %s", number)
            try:
                gsm_send_at(b"AT", wait_for=b"OK", timeout=2.0)
                time.sleep(0.2)
                gsm_send_at(b"AT+CMGF=1", wait_for=b"OK", timeout=3.0)
                time.sleep(0.2)

                with gsm_lock:
                    cmd = f'AT+CMGS="{number}"'.encode()
                    gsm_ser.write(cmd + b"\r")
                    deadline = time.time() + 5.0
                    buff = b""
                    while time.time() < deadline and running_event.is_set():
                        buff = gsm_ser.read_all()
                        if b">" in buff or b"ERROR" in buff:
                            break
                        time.sleep(0.1)

                    if b">" not in buff:
                        logging.warning("No '>' prompt for %s: %s", number, buff)
                        continue

                    gsm_ser.write(message.encode() + b"\r")
                    time.sleep(0.2)
                    gsm_ser.write(bytes([26]))  # Ctrl+Z to transmit SMS
                    time.sleep(2.5)
                    resp = gsm_ser.read_all()
                    logging.info("GSM send resp for %s: %s", number, resp)
            except Exception:
                logging.exception("GSM send failed for %s", number)
    logging.info("GSM worker exiting")


# ---------------- CAMERA & DROWSINESS (OPENCV HAAR) ----------------
camera_lock = threading.Lock()
camera_cap = None

drowsy_event_lock = threading.Lock()
drowsy_flag = False
last_drowsy_alert = time.time()

EAR_THRESHOLD = CONFIG["ear_threshold"]
EAR_CONSEC_FRAMES = CONFIG["ear_consec_frames"]
EAR_HISTORY_LEN = 5

# Initialize TTS
if TTS_AVAILABLE:
    try:
        tts_engine = pyttsx3.init()
    except Exception:
        tts_engine = None
else:
    tts_engine = None


def tts_speak(text):
    if not tts_engine:
        logging.info("TTS (not available): %s", text)
        return

    def _run():
        try:
            tts_engine.say(text)
            tts_engine.runAndWait()
        except Exception:
            logging.exception("TTS failed")

    threading.Thread(target=_run, daemon=True).start()


def _resolve_cascade(filename: str) -> str:
    sys_path = os.path.join("/usr/share/opencv4/haarcascades", filename)
    if os.path.exists(sys_path):
        return sys_path
    return os.path.join(cv2.data.haarcascades, filename)


haar_face_cascade = None
haar_eye_cascade = None
try:
    haar_face_cascade = cv2.CascadeClassifier(
        _resolve_cascade("haarcascade_frontalface_default.xml")
    )
    haar_eye_cascade = cv2.CascadeClassifier(_resolve_cascade("haarcascade_eye.xml"))
    if haar_face_cascade.empty() or haar_eye_cascade.empty():
        haar_face_cascade = None
        haar_eye_cascade = None
        logging.warning("Haar cascades not loaded")
    else:
        logging.info("Haar cascades loaded")
except Exception:
    logging.exception("Haar init failed")


def open_camera():
    global camera_cap
    with camera_lock:
        if camera_cap and camera_cap.isOpened():
            return camera_cap
        cap = cv2.VideoCapture(CONFIG["camera_index"], cv2.CAP_V4L2)
        try:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        except Exception:
            pass
        if not cap.isOpened():
            logging.error("Camera open failed")
            camera_cap = None
            return None
        camera_cap = cap
        logging.info("Camera opened")
        return camera_cap


def close_camera():
    global camera_cap
    with camera_lock:
        try:
            if camera_cap:
                camera_cap.release()
                logging.info("Camera released")
        except Exception:
            logging.exception("Camera release error")
        camera_cap = None
    try:
        cv2.destroyAllWindows()
    except Exception:
        pass


def eye_aspect_ratio_from_bbox(bbox):
    _, _, w, h = bbox
    if w == 0:
        return 0.0
    return float(h) / float(w)


def save_snapshot(frame, prefix="event"):
    ts = dt.now().strftime("%Y%m%d_%H%M%S")
    fname = os.path.join(CONFIG["photo_dir"], f"{prefix}_{ts}.jpg")
    try:
        cv2.imwrite(fname, frame)
        logging.info("Saved snapshot %s", fname)
        return fname
    except Exception:
        logging.exception("Save snapshot failed")
        return None


def camera_worker_thread():
    logging.info("Camera thread starting")
    cap = open_camera()
    if not cap:
        logging.error("Camera thread: no camera")
        return

    ear_history = []
    frame_counter = 0
    global drowsy_flag, last_drowsy_alert

    try:
        while running_event.is_set():
            try:
                ret, frame = cap.read()
                if not ret or frame is None:
                    time.sleep(0.1)
                    continue
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                ear = 1.0

                if haar_face_cascade is not None:
                    faces = haar_face_cascade.detectMultiScale(
                        gray, scaleFactor=1.1, minNeighbors=5, minSize=(80, 80)
                    )
                    if len(faces) > 0:
                        faces = sorted(faces, key=lambda r: r[2] * r[3], reverse=True)
                        x, y, w, h = faces[0]
                        roi_gray = gray[y : y + h, x : x + w]
                        if haar_eye_cascade is not None:
                            eyes = haar_eye_cascade.detectMultiScale(
                                roi_gray,
                                scaleFactor=1.1,
                                minNeighbors=5,
                                minSize=(20, 10),
                            )
                            ear_vals = [
                                eye_aspect_ratio_from_bbox((ex, ey, ew, eh))
                                for (ex, ey, ew, eh) in eyes[:2]
                            ]
                            if ear_vals:
                                ear = float(np.mean(ear_vals))

                ear_history.append(ear)
                if len(ear_history) > EAR_HISTORY_LEN:
                    ear_history = ear_history[-EAR_HISTORY_LEN:]
                smooth_ear = float(np.mean(ear_history)) if ear_history else 1.0

                if smooth_ear < EAR_THRESHOLD:
                    frame_counter += 1
                else:
                    frame_counter = 0

                if frame_counter >= EAR_CONSEC_FRAMES:
                    with drowsy_event_lock:
                        drowsy_flag = True
                    now = time.time()
                    if now - last_drowsy_alert >= CONFIG["alert_cooldowns"].get(
                        "drowsy", 30
                    ):
                        last_drowsy_alert = now
                        logging.info("Drowsiness detected")
                        tts_speak("Wake up! Drowsiness detected!")
                        img_path = save_snapshot(frame, prefix="drowsy")
                        lat, lon = get_current_gps()
                        log_event(
                            "Drowsiness Detected",
                            lat if lat else "N/A",
                            lon if lon else "N/A",
                            f"Image={img_path}",
                        )
                        body = (
                            f"Drowsiness detected!\n"
                            f"Location: {get_location_link()}\n"
                            f"Photo: {img_path}"
                        )
                        for num in CONFIG["phone_numbers"]:
                            sms_queue.put((num, body))
                time.sleep(0.02)
            except Exception:
                logging.exception("Camera frame error")
                time.sleep(0.2)
    finally:
        close_camera()
        logging.info("Camera thread stopped")


# ---------------- BUZZER ----------------
def buzz_once(duration=None):
    d = duration or CONFIG["buzzer_duration"]
    try:
        GPIO.output(CONFIG["buzz_pin"], True)
        time.sleep(d)
    finally:
        GPIO.output(CONFIG["buzz_pin"], False)


def buzz_pattern(repeats=None):
    r = repeats or CONFIG["buzzer_repeats"]
    for _ in range(r):
        if not running_event.is_set():
            break
        buzz_once()
        time.sleep(2)


# ---------------- MQ SENSOR READING ----------------
def read_mq_values():
    vals = {}
    if CONFIG["use_mcp3008"]:
        chmap = CONFIG["mcp3008"]["channels"]
        for name, ch in chmap.items():
            try:
                vals[name] = read_mcp3008_channel(ch)
            except Exception:
                logging.exception("MCP3008 read error for %s", name)
                vals[name] = 0.0
    else:
        ds = CONFIG["digital_sensors"]
        vals["mq2"] = GPIO.input(ds["mq2_pin"])
        vals["mq3"] = GPIO.input(ds["mq3_pin"])
        vals["mq135"] = GPIO.input(ds["mq135_pin"])
    return vals


# ---------------- SNAPSHOT API ----------------
snapshot_lock = threading.Lock()


def take_photo_snapshot():
    cap = open_camera()
    if not cap:
        logging.error("Snapshot: no camera")
        return None
    with snapshot_lock:
        ret, frame = cap.read()
        if not ret:
            logging.error("Snapshot capture failed")
            return None
        return save_snapshot(frame, prefix="event")


# ---------------- ALERT LOGIC ----------------
last_alert_time: Dict[str, float] = {}
last_alert_time_lock = threading.Lock()


def can_alert(key: str, cooldown=None) -> bool:
    now = time.time()
    cd = cooldown if cooldown is not None else CONFIG["alert_cooldowns"].get(key, 60)
    with last_alert_time_lock:
        last = last_alert_time.get(key, 0.0)
        if now - last > cd:
            last_alert_time[key] = now
            return True
    return False


def trigger_alert(key: str, label: str, frame=None):
    logging.info("Trigger alert: %s", label)
    try:
        lcd_message(label[:16], 1)
        lcd_message("Alerting...", 2)
    except Exception:
        pass
    if frame is not None:
        fname = save_snapshot(frame, prefix=key)
    else:
        fname = take_photo_snapshot()
    lat, lon = get_current_gps()
    log_event(label, lat if lat else "N/A", lon if lon else "N/A", f"Photo={fname}")
    body = f"{label}\n{get_location_link()}\nPhoto: {fname}"
    for num in CONFIG["phone_numbers"]:
        sms_queue.put((num, body))
    threading.Thread(target=buzz_pattern, daemon=True).start()


# ---------------- MPU6050 IMU THREAD ----------------
imu_sensor = None
if CONFIG["use_mpu6050"] and MPU_AVAILABLE:
    try:
        imu_sensor = mpu6050(CONFIG["mpu6050_address"])
        logging.info("MPU6050 initialized")
    except Exception:
        logging.exception("Failed to init MPU6050")
        imu_sensor = None
else:
    if CONFIG["use_mpu6050"]:
        logging.warning("MPU6050 requested but library not available. IMU disabled.")


def imu_worker_thread():
    """Read MPU6050 and detect high-acceleration or angular-rate spikes."""
    if imu_sensor is None:
        logging.info("IMU sensor not available, imu thread exiting")
        return
    logging.info("IMU thread started")
    try:
        while running_event.is_set():
            try:
                data = imu_sensor.get_accel_data()
                ax = float(data.get("x", 0.0))
                ay = float(data.get("y", 0.0))
                az = float(data.get("z", 0.0))

                # Convert g to m/s^2 if readings appear to be in g (<= 16g)
                max_abs = max(abs(ax), abs(ay), abs(az))
                if max_abs <= 16:
                    ax_m = ax * 9.80665
                    ay_m = ay * 9.80665
                    az_m = az * 9.80665
                else:
                    ax_m, ay_m, az_m = ax, ay, az
                mag = (ax_m**2 + ay_m**2 + az_m**2) ** 0.5

                gyro = imu_sensor.get_gyro_data()
                gx = float(gyro.get("x", 0.0))
                gy = float(gyro.get("y", 0.0))
                gz = float(gyro.get("z", 0.0))

                gyro_thresh = CONFIG["imu_gyro_threshold_dps"]
                if (
                    mag >= CONFIG["imu_threshold_m_s2"]
                    or abs(gx) >= gyro_thresh
                    or abs(gy) >= gyro_thresh
                    or abs(gz) >= gyro_thresh
                ):
                    if can_alert("accident"):
                        logging.info(
                            "IMU detected possible accident: mag=%.2f m/s2 gyro=(%.2f,%.2f,%.2f)",
                            mag,
                            gx,
                            gy,
                            gz,
                        )
                        frame = None
                        cap = open_camera()
                        if cap:
                            with snapshot_lock:
                                ret, fr = cap.read()
                                if ret:
                                    frame = fr
                        img = (
                            save_snapshot(frame, prefix="accident")
                            if frame is not None
                            else None
                        )
                        lat, lon = get_current_gps()
                        details = (
                            f"Accel_mag={mag:.2f}m/s2 "
                            f"Gyro=({gx:.1f},{gy:.1f},{gz:.1f}) Img={img}"
                        )
                        log_event(
                            "Accident Detected",
                            lat if lat else "N/A",
                            lon if lon else "N/A",
                            details,
                        )
                        body = (
                            f"Accident detected!\n"
                            f"Location: {get_location_link()}\n"
                            f"Details: {details}\n"
                            f"Image: {img}"
                        )
                        for num in CONFIG["phone_numbers"]:
                            sms_queue.put((num, body))
                        threading.Thread(target=buzz_pattern, daemon=True).start()
                time.sleep(0.02)
            except Exception:
                logging.exception("IMU reading error")
                time.sleep(0.1)
    finally:
        logging.info("IMU thread exiting")


# ---------------- MAIN MONITOR LOOP ----------------
def monitor_loop():
    logging.info("Main monitor loop started")
    try:
        lcd_message("Monitoring...", 1)
        lcd_message("Ready", 2)
    except Exception:
        pass

    vib_pin = CONFIG["vib_pin"]
    prev_vib = False
    global drowsy_flag

    while running_event.is_set():
        try:
            mq = read_mq_values()

            if mq.get("mq2", 0.0) > 0.6 and can_alert("smoke"):
                logging.info("MQ2 threshold crossed (smoke): %s", mq.get("mq2"))
                lat, lon = get_current_gps()
                log_event(
                    "Smoke Detected",
                    lat if lat else "N/A",
                    lon if lon else "N/A",
                    f"MQ2={mq.get('mq2')}",
                )
                trigger_alert("smoke", "SMOKE DETECTED")

            if mq.get("mq3", 0.0) > 0.6 and can_alert("alcohol"):
                logging.info("MQ3 threshold crossed (alcohol): %s", mq.get("mq3"))
                lat, lon = get_current_gps()
                log_event(
                    "Alcohol Detected",
                    lat if lat else "N/A",
                    lon if lon else "N/A",
                    f"MQ3={mq.get('mq3')}",
                )
                trigger_alert("alcohol", "ALCOHOL ALERT")

            if mq.get("mq135", 0.0) > 0.65 and can_alert("gas"):
                logging.info("MQ135 threshold crossed (gas): %s", mq.get("mq135"))
                lat, lon = get_current_gps()
                log_event(
                    "Gas Detected",
                    lat if lat else "N/A",
                    lon if lon else "N/A",
                    f"MQ135={mq.get('mq135')}",
                )
                trigger_alert("gas", "HARMFUL GAS")

            # Vibration sensor (digital)
            vib = GPIO.input(vib_pin)
            if vib and (not prev_vib) and can_alert("vibration"):
                logging.info("Vibration Detected (possible crash)")
                lat, lon = get_current_gps()
                log_event(
                    "Vibration detected",
                    lat if lat else "N/A",
                    lon if lon else "N/A",
                    "Vehicle safety compromised",
                )
                trigger_alert("vibration", "Accident Alert")
            prev_vib = vib

            # Drowsiness event from camera worker
            with drowsy_event_lock:
                if drowsy_flag and can_alert("drowsy"):
                    logging.info("Processing drowsiness event in main loop")
                    drowsy_snapshot = take_photo_snapshot()
                    lat, lon = get_current_gps()
                    log_event(
                        "Drowsiness Detected",
                        lat if lat else "N/A",
                        lon if lon else "N/A",
                        f"Image={drowsy_snapshot}",
                    )
                    body = (
                        f"Drowsiness detected!\n"
                        f"Location: {get_location_link()}\n"
                        f"Photo: {drowsy_snapshot}"
                    )
                    for num in CONFIG["phone_numbers"]:
                        sms_queue.put((num, body))
                    tts_speak("Driver drowsy. Wake up!")
                    drowsy_flag = False

            time.sleep(0.5)
        except Exception:
            logging.exception("Main loop error")
            time.sleep(1)

    logging.info("Main monitor loop exiting")


# ---------------- SHUTDOWN & THREAD MANAGEMENT ----------------
running_event = threading.Event()
running_event.set()
threads: List[threading.Thread] = []
threads_lock = threading.Lock()


def shutdown_signal(signum, frame):
    logging.info("Received shutdown signal")
    running_event.clear()
    time.sleep(0.2)
    with threads_lock:
        for t in threads:
            try:
                if t.is_alive():
                    logging.info("Joining thread %s", t.name)
                    t.join(timeout=2.0)
            except Exception:
                logging.exception("Error joining %s", t.name)
    try:
        close_camera()
    except Exception:
        logging.exception("Close camera during shutdown failed")
    try:
        if gsm_ser:
            with gsm_lock:
                try:
                    gsm_ser.close()
                except Exception:
                    pass
    except Exception:
        logging.exception("Close gsm error")
    try:
        if gps_ser:
            gps_ser.close()
    except Exception:
        logging.exception("Close gps error")
    try:
        lcd_clear()
    except Exception:
        pass
    try:
        GPIO.output(CONFIG["buzz_pin"], False)
    except Exception:
        pass
    try:
        GPIO.cleanup()
    except Exception:
        logging.exception("GPIO cleanup error")
    logging.info("Shutdown complete")
    try:
        sys.exit(0)
    except SystemExit:
        os._exit(0)


def main():
    signal.signal(signal.SIGINT, shutdown_signal)
    signal.signal(signal.SIGTERM, shutdown_signal)

    if gps_ser:
        t = threading.Thread(target=gps_reader_thread, name="gps_thread", daemon=True)
        t.start()
        with threads_lock:
            threads.append(t)

    if gsm_ser:
        t = threading.Thread(target=gsm_worker_thread, name="gsm_thread", daemon=True)
        t.start()
        with threads_lock:
            threads.append(t)

    t = threading.Thread(target=camera_worker_thread, name="camera_thread", daemon=True)
    t.start()
    with threads_lock:
        threads.append(t)

    if CONFIG["use_mpu6050"] and imu_sensor is not None:
        t = threading.Thread(target=imu_worker_thread, name="imu_thread", daemon=True)
        t.start()
        with threads_lock:
            threads.append(t)
    else:
        logging.info("IMU thread not started (MPU unavailable or disabled)")

    try:
        monitor_loop()
    except KeyboardInterrupt:
        logging.info("Keyboard interrupt in main")
    finally:
        shutdown_signal(None, None)


if __name__ == "__main__":
    main()
