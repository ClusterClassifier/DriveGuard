# Future Work

DriveGuard establishes a working, low-cost Raspberry Pi safety prototype. Planned enhancements extend it from a standalone in-cabin safety monitor into a connected vehicle management platform:

## 1. Cloud IoT Telemetry & Fleet Analytics

- Integrate the Raspberry Pi controller with cloud IoT platforms such as **ThingSpeak** or **ThingsBoard** for automated trip and telemetry logging.
- Enable fleet operators to monitor driver safety trends across multiple vehicles, schedule preventative maintenance, and maintain tamper-evident incident histories for insurance claims or post-crash reconstruction.

## 2. On-Device AI Facial Recognition & Driver Authentication

- Extend the camera pipeline beyond eye-state tracking to support AI-based facial recognition before vehicle startup.
- Automatically load driver-specific comfort profiles (seat position, mirror angles, climate, and infotainment presets) for authorized drivers.
- Trigger security alerts or restrict vehicle operation if an unrecognized driver attempts to start the vehicle, adding an integrated anti-theft layer.

## 3. Active Vehicle Ignition Interlock

- Connect the **MQ-3** alcohol sensor pipeline to a Raspberry Pi-controlled automotive relay wired into the starter/ignition circuit.
- Prevent the vehicle from starting when cabin alcohol readings exceed safe limits, while notifying fleet managers or designated emergency contacts.

## 4. Dedicated iOS & Android Companion App

- Build a cross-platform mobile application displaying real-time sensor telemetry, trip logs, and system health from anywhere.
- Allow owners to manage emergency contact lists, receive push alerts for safety or unauthorized-access events, and remotely control supported vehicle lock/security functions.

## 5. Hardware & Low-Light Vision Upgrades

- Upgrade the standard USB webcam to an **infrared (IR) camera** for reliable night-time and low-light drowsiness detection.
- Migrate the perfboard assembly to a custom **PCB** inside an automotive-grade enclosure with regulated 12V-to-5V power conditioning and backup battery support for post-crash SMS transmission.
