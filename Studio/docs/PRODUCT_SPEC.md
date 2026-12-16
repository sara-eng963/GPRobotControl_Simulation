# GP Robot Studio — Product Specification

**Status:** Living draft  
**Product owner and lead software designer:** Sara  
**Development branch:** `software/robot-studio`

## 1. Product vision

GP Robot Studio is a desktop engineering workstation for the graduation project's robotic system. It should make engineering tasks easier to execute, understand and reproduce, reducing dependence on manual serial-monitor interaction and AI-assisted log interpretation.

## 2. Product goals

- Provide modular, easy-to-use engineering tools.
- Make motor configuration, testing and feedback understandable from one application.
- Reuse the existing ESP32 firmware and regression infrastructure where appropriate.

## 3. Modules

| Module | Purpose | Status |
| --- | --- | --- |
| Motor Testing | Motor discovery, configuration, register inspection and velocity testing | Requirements in progress |

Additional modules will be defined by the product owner.

## 4. Motor Testing

### 4.1 Initial requirements

| ID | Requirement | Status |
| --- | --- | --- |
| MT-001 | Identify and display the motor node ID. | Requested |
| MT-002 | Read and display motor configuration parameters. | Requested |
| MT-003 | Inspect motor registers through a dedicated interface. | Requested |
| MT-004 | Provide controls for supported configuration changes. | Requested |
| MT-005 | Provide a dedicated Mode 3 velocity testing interface using existing motor-regression work. | Requested |
| MT-006 | Present test feedback in an easy-to-interpret format. | Requested |

### 4.2 Detailed feature specifications

Add individual feature specifications here as the product design evolves.

Suggested fields: purpose, user workflow, inputs, outputs, constraints, and acceptance criteria.

## 5. Product-wide constraints

- Studio development lives in `Studio/` within the primary project repository.
- Existing firmware remains responsible for real-time motor control and motion authorization.
- The desktop interface must not bypass firmware motion guards. Live motion functionality depends on qualification of the underlying firmware.

## 6. UI and interaction design

To be defined by the lead software designer.

## 7. Open design decisions

- Application layout and navigation.
- Detailed motor testing workflows.
- Scope of configuration editing and register presentation.
- Communication interface between Studio and ESP32.
- Additional modules and their priorities.

## 8. Change log

| Date | Change |
| --- | --- |
| 2026-12-16 | Initial product vision and motor testing requirements recorded. |

## Document maintenance

This document records product intent, not implementation status. New ideas may be added as proposals; approved requirements and acceptance criteria should be distinguished from proposals. Mark features as implemented or verified only when supported by evidence. Technical architecture and implementation documentation may be separated later as needed.
