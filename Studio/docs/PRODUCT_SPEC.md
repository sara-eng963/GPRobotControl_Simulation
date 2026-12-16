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

PyQtGraph, NumPy and pytest are planned additions when their corresponding functionality is needed.
