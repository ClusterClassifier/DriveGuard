# System Methodology

DriveGuard consolidates real-time driver monitoring, cabin hazard sensing, crash detection, and autonomous emergency dispatch onto a single **Raspberry Pi 4 Model B** controller.

## Architecture Selection

Two candidate architectures were evaluated before prototyping:

| Architecture | Description | Advantages | Trade-offs |
| :--- | :--- | :--- | :--- |
| **Centralized Processing (Selected)** | A single Raspberry Pi 4B runs one multithreaded Python 3 application managing computer vision, all sensors, LCD/buzzer outputs, GPS, and GSM. | Sufficient compute for real-time OpenCV processing, simpler wiring, lower bill of materials, and unified software maintenance. | Higher power draw and a single point of failure if the host board loses power. |
| **Distributed / Hybrid** | A microcontroller (such as Arduino) handles MPU6050, GPS, and GSM while a Raspberry Pi Zero runs drowsiness detection. | Lower power draw on the safety controller and hardware isolation between subsystems. | Higher integration complexity, inter-board communication overhead, and higher cost. |

The centralized architecture was selected because computer-vision drowsiness detection is the most compute-intensive workload and benefits directly from the Raspberry Pi 4B's processing power and Linux ecosystem.

## Design Constraints & Engineering Trade-offs

1. **Cost**: Off-the-shelf modules (Raspberry Pi 4B, standard USB webcam, MQ-series sensors, NEO-6M GPS, SIM900A GSM) eliminate proprietary hardware and recurring cloud subscription fees.
2. **Reliability & False-Positive Control**: Per-event cooldown timers and rolling Eye Aspect Ratio (EAR) smoothing prevent repeated false alarms that could distract the driver.
3. **Prototyping Feasibility**: Circuit layouts were designed in Fritzing, verified on a solderless breadboard, and transitioned to a perforated circuit board (perfboard) for mechanical durability.
4. **Ignition Control Scope**: Active ignition cutoff was deferred from the prototype to avoid interfacing directly with critical vehicle starter circuits; the prototype operates strictly as an alert and logging system.
5. **On-Device Privacy**: All facial and eye-state inference runs locally on the Raspberry Pi using OpenCV Haar cascades. Video streams are never uploaded to external servers; still snapshots are saved locally only when an alert event triggers.

## Hardware & Interface Specification

| Subsystem | Module / Component | Interface / Protocol | Default BCM Pin / Address |
| :--- | :--- | :--- | :--- |
| Central Controller | Raspberry Pi 4 Model B (Raspberry Pi OS) | IEEE 802.11, GPIO, I²C, SPI, UART | — |
| Drowsiness Vision | Standard USB Webcam (640×480) | USB (V4L2) | `/dev/video0` (`camera_index: 0`) |
| Smoke / Fire Sensing | MQ-2 / Flame Sensor | Digital GPIO (or MCP3008 SPI Ch 0) | GPIO `22` |
| Alcohol Sensing | MQ-3 Gas Sensor | Digital GPIO (or MCP3008 SPI Ch 1) | GPIO `27` |
| Hazardous Gas Sensing | MQ-135 Air Quality Sensor | Digital GPIO (or MCP3008 SPI Ch 2) | GPIO `17` |
| Analog Conversion (Optional) | MCP3008 10-bit ADC | SPI (`bus 0, dev 0`, 1.35 MHz) | Channels `0, 1, 2` |
| Crash & Orientation | MPU6050 6-Axis IMU | I²C (`smbus`) | `0x68` |
| Shock / Impact | SW-420 Vibration Sensor | Digital GPIO (pull-down) | GPIO `26` |
| Geolocation | NEO-6M GPS Module | UART / RS-232 (NMEA-0183, 9600 baud) | `/dev/serial1` |
| Emergency SMS | SIM900A GSM Module | UART / RS-232 (AT commands, 115200 baud) | `/dev/ttyAMA0` |
| Status Display | JHD162A 16×2 LCD | 8-bit Parallel GPIO | RS `4`, E `18`, D0–D7 `[5, 6, 7, 8, 13, 19, 23, 24]` |
| Audible Alert | Active Buzzer | Digital GPIO | GPIO `25` |

### Applicable Engineering Standards

- **IEEE 802.11**: Wi-Fi LAN communication on Raspberry Pi.
- **RS-232 / UART**: Asynchronous serial communication for SIM900A GSM and NEO-6M GPS.
- **I²C**: Two-wire serial bus for MPU6050 accelerometer/gyroscope telemetry.
- **SPI**: Synchronous serial interface for optional MCP3008 analog sensor acquisition.
- **NMEA-0183**: Standard GPS sentence format (`$GPGGA`, `$GPRMC`, `$GNGGA`, `$GNGLL`) parsed via `pynmea2`.
- **ISO 26262**: Automotive functional safety principles guiding crash-detection design.

## Software Architecture

The application (`scripts/driveguard.py`) is implemented in Python 3 using concurrent daemon threads synchronized with `threading.Lock`, `threading.Event`, and a thread-safe `queue.Queue`:

- **Drowsiness Detection**: Uses OpenCV Haar cascades (`haarcascade_frontalface_default.xml` and `haarcascade_eye.xml`) to locate the largest face and eye bounding boxes, computing a smoothed Eye Aspect Ratio proxy (`h / w`) over a 5-frame window (`EAR_HISTORY_LEN = 5`). Trigger threshold defaults to `0.22` over `8` consecutive frames.
- **Impact Detection**: Reads 3-axis acceleration (normalized to $\text{m/s}^2$) and 3-axis angular velocity from the MPU6050, triggering an accident alert when acceleration magnitude reaches $\ge 15.0\text{ m/s}^2$ or angular rate exceeds $\ge 300.0^\circ/\text{s}$, complemented by edge-triggered SW-420 vibration sensing.
- **Gas & Smoke Thresholding**: Polls MQ-2, MQ-3, and MQ-135 inputs (digital GPIO high or normalized MCP3008 values above `0.60` for MQ-2/MQ-3 and `0.65` for MQ-135).
- **Evidence & Alert Dispatch**: Captures a 640×480 JPEG snapshot, appends a timestamped row with GPS coordinates to `event_log.csv`, displays a two-line status alert on the 16×2 LCD, sounds the buzzer (and optional `pyttsx3` voice prompt), and queues an SMS with a Google Maps coordinate link via SIM900A.

## Validation & Experimental Results

Four controlled test scenarios validated the integrated prototype:

1. **Drowsiness Detection**: Simulated prolonged eye closures (> 2 seconds) triggered the buzzer, voice warning, LCD `Sleeping ALERT`, snapshot capture, and CSV log entry while ignoring normal blinks.
2. **Alcohol & Gas Detection**: Exposing MQ-3, MQ-2, and MQ-135 sensors to controlled alcohol vapor, smoke, and gas triggered immediate buzzer warnings and corresponding LCD messages (`ALCOHOL ALERT`, `SMOKE DETECTED`, `HARMFUL GAS`).
3. **Crash / Impact Detection**: Applying sharp mechanical impulse to the MPU6050 and SW-420 vibration sensor accurately triggered `Accident Alert` without false triggers during normal handling.
4. **Emergency SMS & GPS Dispatch**: Confirmed that SIM900A transmitted SMS alerts containing live NEO-6M GPS coordinates upon critical triggers.

![Complete Hardware Setup](../assets/setup.jpg)

| Vibration / Accident Alert | Alcohol Alert |
| :---: | :---: |
| ![Vibration Detection](../assets/vibration_alert.jpg) | ![Alcohol Detection](../assets/alcohol_alert.jpg) |

| Sleeping Alert | Harmful Gas Alert |
| :---: | :---: |
| ![Sleeping Alert](../assets/sleep_alert.jpg) | ![Harmful Gases Detection](../assets/gas_alert.jpg) |

| Smoke / Fire Alert | OpenCV Drowsiness Detector |
| :---: | :---: |
| ![Smoke and Fire Detection](../assets/smoke_alert.jpg) | ![Drowsiness Detection](../assets/cv_drowsiness.png) |
