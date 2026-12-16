# GP Robot Studio

Engineering workstation for testing AVATAR M-series robot joints. Python/PySide6 desktop + ESP32 companion firmware; one serial connection and one CAN owner.

## Documentation

| Document | Use |
| --- | --- |
| [Product specification](docs/PRODUCT_SPEC.md) | Features and operator workflow |
| [Architecture](docs/ARCHITECTURE.md) | Modules, lifecycle, timing and portability |
| [Communication protocol](docs/COMMUNICATION_PROTOCOL.md) | Exact serial commands, responses and CANopen mappings |
| [Validation](docs/VALIDATION.md) | Bench evidence and remaining qualification |
| [TWAI backend design](docs/TWAI_BACKEND_DESIGN.md) | Cross-joint CAN fault investigation and qualification plan |

## Run

From `Studio/`, with Python 3.13 and uv:

```powershell
uv sync
uv run pytest
uv run robot-studio
```

For firmware changes, close Studio and other serial clients. From an ESP-IDF 6.1 terminal in `Studio/`:

```powershell
idf.py -C firmware build
idf.py -C firmware -p COM3 flash
```

Replace COM3 with the actual port. Update desktop and firmware together when the wire contract changes. Desktop-only log/UI changes need no flash.

## Bench workflow

Connect → Detect → Initialize → select Mode 1, 3 or 7 → Prepare → Start → observe terminal result. Common settings changes require Initialize; settling changes require Prepare. Mode 7 includes timing preflight inside Prepare. Stop is a software request, not an independent safety function.

Use one secured unloaded actuator, sole controller, rated supply, independently verified travel/stopping clearance and physical torque isolation during configuration, with independent cutoff available. Do not infer safe torque state or hidden-target clearance from registers alone. No automatic rearm after faults.

Address commissioning is separate: Apply → Save → safely repower the same motor and Detect to verify persistence.

The Activity log shows readable milestones by default. Switch to Raw traffic for individual commands/replies, filter either view, copy selected rows (or the displayed view), or Save raw to a local file. Captures are bounded in memory; export before closing if evidence is required.
