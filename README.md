# Spaceship Smart Home Security System

An ESP32-based Smart Home Security System featuring independent non-blocking modules for access control (RFID), environment monitoring (DHT11 & MQ135), visitor detection (IR sensor & Servo), intrusion alarms (Ultrasonic sensor & LED), and a real-time web telemetry dashboard.

## System Architecture

The firmware utilizes a non-blocking state-machine design structured around `millis()` timers rather than blocking `delay()` calls. This ensures that sensor readings, WebSocket telemetry streaming, and Access Control operations never block each other.

---

## Hardware Configuration (Pin Map)

| Module | Pin Name | ESP32 Pin | Details |
| :--- | :--- | :--- | :--- |
| **RFID (RC522)** | SDA / SS | GPIO 5 | SPI Chip Select |
| | RST | GPIO 22 | Reset Pin |
| | SCK / MOSI / MISO| SPI Default | Shares SPI bus with TFT |
| **TFT Display (ILI9341)** | CS | GPIO 15 | Display Chip Select |
| | D/C | GPIO 2 | Data / Command |
| | RST | GPIO 4 | Display Reset |
| **Main Door Lock** | SERVO 1 | GPIO 13 | Main Access Servo (RFID) |
| **Visitor Door** | SERVO 2 | GPIO 12 | Visitor Entry Servo (IR) |
| **Ultrasonic Sensor** | TRIG | GPIO 26 | Ultrasonic Trigger Output |
| | ECHO | GPIO 27 | Ultrasonic Echo Input |
| **IR Sensor** | OUT | GPIO 33 | Visitor Proximity Sensor |
| **DHT11 Sensor** | DATA | GPIO 25 | Temp & Humidity Data Pin |
| **MQ-135 Sensor** | A0 | GPIO 34 | Analog CO2 / Air Quality Sensor |
| **Buzzer** | Active-Low | GPIO 14 | Ring Alarm / Alerts (Active-Low) |
| **LED** | Indicator | GPIO 32 | Status / Alarm blink LED |
| **Joystick** | VRx | GPIO 35 | Menu Scrolling Navigation |
| | SW | GPIO 16 | Menu Selection / Button Click |

---

## System Features

### 1. Access Control (RFID Main Door)
- **Authorized Cards**: Scanning the correct RFID card opens the main door (Servo 1 rotates to `90°`) for exactly 3 seconds and then locks (`0°`).
- **Web Dashboard Feedback**: Dashboard displays door state, showing `CLOSED` (gray) or `OPEN` (green). During the unlocking phase, the RFID badge turns yellow/orange (`active-warn`).

### 2. Visitor Management
- **Automatic Entry**: When the IR sensor detects a visitor, the visitor door (Servo 2) opens to `90°`, holds for 3 seconds, and then closes.
- **Web Controls**: The visitor door and main door can also be opened directly by clicking their respective badges on the web deck plan map, or by clicking the dashboard control buttons.

### 3. Alarm System (Buzzer & LED)
- **Active-Low Configuration**: Pin logic is corrected so that the buzzer is completely silent under normal conditions.
- **Restricted Buzzer Triggers**: The buzzer will trigger *only* for safety and manual user actions:
  - **CO2 Emergency**: When levels exceed 1350 ppm.
  - **Temperature Emergency**: When temperature exceeds 35°C.
  - **Dashboard Button**: Direct activation from the dashboard "Sound Alarm" button or manual buzzer toggle.
- **Intruder Alert LED**: Lights up when the ultrasonic sensor detects an object at range `<= 5cm`. The real-time LED status is reported dynamically on the dashboard.

### 4. Telemetry Stream
- Uses WebSockets on `/ws` to send real-time JSON packets containing all sensor readings.
- Renders system state interactively on a responsive space deck plan.

---

## Installation & Deployment

This project uses **PlatformIO** for dependency management, compilation, and flashing.

### 1. Build Firmware
Compile the C++ code:
```bash
pio run
```

### 2. Upload Web Dashboard (LittleFS Filesystem)
Upload the dashboard HTML and assets:
```bash
pio run --target uploadfs
```

### 3. Upload Firmware
Flash the compiled binary to your ESP32:
```bash
pio run --target upload
```
