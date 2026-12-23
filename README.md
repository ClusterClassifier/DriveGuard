# DriveGuard

**Smart Vehicle Safety and Drowsiness Detection System on Raspberry Pi 4B**

[![IEEE Xplore](https://img.shields.io/badge/IEEE%20Xplore-Published%20Paper-00629B?style=for-the-badge&logo=ieee&logoColor=white)](https://ieeexplore.ieee.org/document/11660635)
![Python](https://img.shields.io/badge/Python-3.x-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Raspberry Pi](https://img.shields.io/badge/Raspberry%20Pi-4B-A22846?style=for-the-badge&logo=raspberrypi&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-Computer%20Vision-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white)

## Main Goal

Design and deploy an affordable, autonomous, on-device vehicle safety system on a single Raspberry Pi 4B that detects driver drowsiness, alcohol vapor, hazardous gases, smoke/fire, and collision impacts in real time—and automatically dispatches emergency SMS alerts with live GPS coordinates without recurring cloud subscription fees.

## Topics

`raspberry-pi` `computer-vision` `opencv` `drowsiness-detection` `iot` `vehicle-safety` `embedded-systems` `mpu6050` `gps-gsm` `smart-vehicle`

> **Published Research Paper (IEEE Xplore):** This project has been peer-reviewed and published on IEEE Xplore. Read the full paper at **[IEEE Xplore Document 11660635](https://ieeexplore.ieee.org/document/11660635)**.

## System Overview

DriveGuard unifies five active safety pipelines into one multithreaded Python application running locally on the vehicle's dashboard controller:

- **Driver Drowsiness Detection**: On-device OpenCV Haar-cascade eye-state monitoring via USB webcam with rolling Eye Aspect Ratio (EAR) smoothing, audible buzzer, and voice prompts.
- **Alcohol & Cabin Hazard Sensing**: Real-time monitoring for alcohol vapor (MQ-3), smoke/fire (MQ-2 / flame sensor), and harmful cabin gases (MQ-135) via digital GPIO or MCP3008 SPI ADC.
- **Crash & Impact Detection**: Dual-layer impact sensing combining an MPU6050 6-axis accelerometer/gyroscope (I²C) with an SW-420 vibration sensor.
- **Autonomous Emergency Dispatch**: Live NEO-6M GPS geolocation (NMEA-0183) paired with a SIM900A GSM module to send SMS alerts with Google Maps links.
- **Local Feedback & Forensics**: Immediate warnings on a 16×2 parallel LCD (JHD162A) and buzzer, plus timestamped JPEG evidence snapshots and structured CSV event logs.

![Complete Hardware Setup](assets/setup.jpg)

![System Flowchart](assets/system_flow.png)

## Documentation

- [System Methodology](docs/methodology.md) — Architecture selection, design constraints, pinout/standards table, and validation tests.
- [System Workflow](docs/workflow.md) — Threading lifecycle, subsystem flowcharts (drowsiness, alcohol, gas, flame, impact, GPS, alerts), and CSV logging format.
- [Future Work](docs/future_work.md) — Roadmap for cloud IoT telemetry, AI facial recognition, active ignition interlock, and companion mobile app.

## Repository Structure

```text
driveguard/
├── README.md
├── requirements.txt
├── .gitignore
├── assets/        # System flowcharts, prototype photos, and validation screenshots
├── docs/          # Methodology, workflow, and future work documentation
└── scripts/
    └── driveguard.py
```

## Quick Start

### Hardware Requirements

- Raspberry Pi 4 Model B running Raspberry Pi OS (with I²C, UART, and optional SPI enabled)
- Standard USB Webcam (640×480)
- MQ-2 (smoke/fire), MQ-3 (alcohol), MQ-135 (harmful gases), and optional MCP3008 ADC
- MPU6050 IMU (I²C `0x68`) and SW-420 vibration sensor
- NEO-6M GPS module and SIM900A GSM module (with active SIM card)
- JHD162A 16×2 LCD and active buzzer

### Installation & Execution

```bash
pip install -r requirements.txt
```

Configure emergency contact numbers and optional hardware paths via environment variables before launching:

```bash
export DRIVEGUARD_CONTACTS="+910000000000"
export DRIVEGUARD_GSM_PORT="/dev/ttyAMA0"
export DRIVEGUARD_GPS_PORT="/dev/serial1"
python3 scripts/driveguard.py
```

Captured snapshots are saved to `data/photos/`, event logs to `data/records/event_log.csv`, and runtime logs to `data/driveguard.log` (all configurable via `DRIVEGUARD_PHOTO_DIR`, `DRIVEGUARD_RECORD_DIR`, and `DRIVEGUARD_LOG_FILE`).

## Validation Snapshots

| OpenCV Drowsiness Alert                           | Vibration / Accident Alert                         |
|:-------------------------------------------------:|:--------------------------------------------------:|
| ![Drowsiness Detection](assets/cv_drowsiness.png) | ![Vibration Detection](assets/vibration_alert.jpg) |

| Alcohol Alert                                  | CSV Event Log                           |
|:----------------------------------------------:|:---------------------------------------:|
| ![Alcohol Detection](assets/alcohol_alert.jpg) | ![CSV File Records](assets/csv_log.png) |

## Publication

Published on **[IEEE Xplore](https://ieeexplore.ieee.org/document/11660635)**.

- **Authors**: Manu Sharma, Prakhar Saxena, Dhruv Agarwal, Satyam Sharma, Gagan Kumar Rai
