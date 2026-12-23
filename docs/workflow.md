# System Workflow

DriveGuard operates as a continuous, multithreaded monitoring pipeline. On boot, the Raspberry Pi initializes GPIO pins, the 16×2 LCD, optional SPI ADC, I²C IMU, UART serial links (GPS and GSM), and the USB camera before spawning concurrent background worker threads alongside the main sensor-monitoring loop.

## End-to-End Combined Flow

All five hazard-monitoring pipelines run in parallel and converge on a unified evidence-logging and emergency-alert pipeline:

![Combined System Flowchart](../assets/system_flow.png)

### Runtime Execution Lifecycle

1. **Boot & Hardware Init**: Configures BCM GPIO pins, initializes the 8-bit JHD162A LCD (`System Booting` / `Initializing...`), opens serial ports for NEO-6M GPS and SIM900A GSM, initializes the MPU6050 over I²C, and loads OpenCV Haar cascades.
2. **Concurrent Worker Threads**:
   - `gps_thread` (`gps_reader_thread`): Continuously reads and parses NMEA-0183 sentences to keep the latest latitude and longitude cached under a thread lock.
   - `gsm_thread` (`gsm_worker_thread`): Consumes queued `(contacts, message)` jobs from `sms_queue` and dispatches SMS alerts using SIM900A AT commands (`AT`, `AT+CMGF=1`, `AT+CMGS`).
   - `camera_thread` (`camera_worker_thread`): Captures 640×480 frames, detects face and eye regions, smooths the Eye Aspect Ratio (EAR) proxy, and raises the drowsiness flag when sustained eye closure is detected.
   - `imu_thread` (`imu_worker_thread`): Polls MPU6050 acceleration and gyroscope readings at ~50 Hz to detect sudden impact or rollover spikes.
3. **Main Monitor Loop (`monitor_loop`)**: Polls MQ-2, MQ-3, MQ-135, the SW-420 vibration sensor, and the shared `drowsy_flag` every 0.5 seconds, enforcing per-event cooldown windows (`30s`–`120s`) via `can_alert()`.
4. **Graceful Shutdown**: Handles `SIGINT` and `SIGTERM` by clearing `running_event`, joining active worker threads, releasing the camera and serial ports, clearing the LCD, silencing the buzzer, and running `GPIO.cleanup()`.

## Subsystem Flowcharts

### 1. Driver Drowsiness Detection

Captures live video frames from the USB webcam, detects the driver's face and eyes via OpenCV Haar cascades, and triggers an audible/voice alert, snapshot, and SMS when eye closure exceeds the configured frame threshold.

![Drowsiness Detection Flowchart](../assets/drowsiness_flow.png)

### 2. Alcohol Detection

Reads the MQ-3 sensor continuously; when alcohol vapor exceeds the configured threshold, the system logs the event, sounds the buzzer, displays `ALCOHOL ALERT` on the LCD, and dispatches an alert SMS.

![Alcohol Detection Flowchart](../assets/alcohol_flow.png)

### 3. Hazardous Gas Detection

Monitors cabin air quality via the MQ-135 sensor and raises a `HARMFUL GAS` alert with buzzer and GSM notification when the threshold is crossed.

![Gas Detection Flowchart](../assets/gas_flow.png)

### 4. Fire & Smoke Detection

Monitors the MQ-2 / flame sensor channel for smoke or open-flame signatures and immediately triggers `SMOKE DETECTED` local and remote alerts with GPS coordinates.

![Flame Detection Flowchart](../assets/flame_flow.png)

### 5. Shock & Crash Impact Detection

Combines the MPU6050 accelerometer/gyroscope with the SW-420 vibration sensor to identify sudden impacts or violent orientation changes, capturing an evidence snapshot and dispatching emergency coordinates.

![Shock and Impact Detection Flowchart](../assets/impact_flow.png)

### 6. GPS Geolocation Acquisition

Initializes the NEO-6M GPS module over UART, retries until a valid satellite fix is acquired, and supplies live latitude/longitude coordinates formatted as a Google Maps link for emergency alerts.

![GPS Location Detection Flowchart](../assets/gps_flow.png)

### 7. Unified Alert Trigger & Dispatch

Checks whether any hazard condition is active, fetches the latest GPS coordinates, logs the incident, and dispatches SMS alerts to configured emergency contacts.

![Alert Trigger Flowchart](../assets/alert_flow.png)

## Event Logging & Evidence Capture

Every triggered incident generates two persistent local artifacts:

- **Timestamped Snapshots**: Saved as `<prefix>_YYYYMMDD_HHMMSS.jpg` (640×480 JPEG) in the configured photo directory.
- **CSV Event Log (`event_log.csv`)**: Appends a structured row with columns `Timestamp, Event, GPS_Lat, GPS_Lon, Details`.

| Saved Event Snapshots | CSV Event Log Records |
| :---: | :---: |
| ![Saved Snapshots](../assets/snapshots.png) | ![CSV File Records](../assets/csv_log.png) |
