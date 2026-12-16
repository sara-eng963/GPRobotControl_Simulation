# GP Robot Studio — Product Specification

## 1. Objective

GP Robot Studio is a modular engineering workstation for developing, testing and validating the individual modules of the graduation project sequentially. Development will begin with motor testing, followed by other modules such as trajectory generation, trajectory tracking and external memory testing.

## 2. Software Stack

| Component | Technology | Purpose |
| --- | --- | --- |
| Programming language | Python 3.13 | Desktop application development |
| GUI framework | PySide6 | Desktop graphical user interface |
| Serial communication | pySerial | USB serial communication with ESP32 |
| Project and package management | uv | Python environments and dependencies |
| Live plotting | PyQtGraph | Motor telemetry and test visualization |
| Numerical processing | NumPy | Engineering and numerical calculations |
| Automated testing | pytest | Software testing |

PySide6 and pySerial are application dependencies; pytest is a development dependency. PyQtGraph and NumPy are planned additions when needed.

## 3. Architectural requirements

- Studio is a self-contained subproject in the main repository, with independent desktop and firmware builds.
- MCU independence is required from day one: changing ESP32 to STM32 must not require rewriting the desktop protocol or motor-service logic.
- Keep components modular, testable and simple; reuse shared libraries through explicit dependencies.
- AVATAR M-series is the supported motor family. Supporting other motor manufacturers is not a requirement.

## 4. Motor Testing

One simple Motor Testing page with Motor Detection and Node Configuration sections.

| Feature | Status |
| --- | --- |
| Select COM port and connect | Implemented in source |
| Detect CAN node and display NMT state | Implemented in source |
| Read configured node ID, controlword, statusword and requested operating mode | Implemented in source |
| Display manual-backed meaning beside raw detection values | Implemented in source; retest pending |
| Change and save node ID | Implemented in source; separate Apply, Save and repower verification; hardware observed 1→7→1 |

Physical detection on nodes 1 and 3, missing-heartbeat detection and CAN requalification have been observed. Node configuration was observed working in both directions, 1→7→1. See [Architecture](ARCHITECTURE.md) and [Communication Protocol](COMMUNICATION_PROTOCOL.md).

## 5. Mode Testing

Separate tab sharing the existing connection and motor detection. Phase 1 implements isolated boot audit, verified disable and editable common configuration with exact readback. Profiles from DMODE1, DMODE3 and DMODE7 are shown as previews. Common parameters are independent of the selected mode. Controller heartbeat ownership, mode-specific preparation, Prepare/Start/Stop, motion execution and configurable movement remain subsequent phases. No regression app_main is copied.

Mode Testing: Mode 1 and 3 integrated bench candidates with MCU heartbeat, Prepare, Start, Stop and feedback status. Mode 7 scheduler remains pending. No adjustable movement profile yet.
