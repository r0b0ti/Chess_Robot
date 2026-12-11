# Chess Robot

An end-to-end mechatronic robotic manipulator engineered to perceive a physical chessboard, compute optimal moves via an embedded chess engine, and execute smooth, collision-free pick-and-place trajectories. Designed following a **V-model systems engineering workflow** with custom 4-layer PCB hardware, deterministic dual-MCU control, and a ROS 2 Jazzy / Gazebo digital twin.

> **Current Phase:** Pre-CAD Design Freeze (System Requirements, BOM, and Compute/Control Architecture finalized; 3D CAD assembly and kinematic verification in progress).

---

## Key System Specifications

| Parameter | Specification |
| :--- | :--- |
| **Kinematic Configuration** | 6-DOF articulated serial arm (`250 mm` upper arm + `250 mm` forearm, `500 mm` max radial reach) |
| **Inertia Optimization** | Base-mounted $J_1\text{–}J_3$ actuators (`JGB37-555` 24V) via `3:1` and `1:1` GT2 timing belt transmissions |
| **Wrist & End-Effector** | `PGM22-180` 24V ($J_4$, `5:2` herringbone), `JGA25-310` 12V ($J_5$, `3:2` herringbone), dual `MG90S` servos ($J_6$ roll + parallel rack-and-pinion gripper) |
| **Joint Position Sensing** | 6× `MT6701` 14-bit (`16,384 CPR`) magnetic encoders over shared 3-wire SPI/SSI (`CLK`, `DO`, `6× CSN`) |
| **Motor Power & Current Sensing** | 5× TI `DRV8874PWPR` H-bridge drivers (`PH/EN` mode, cycle-by-cycle current limiting, `IPROPI` analog torque feedback) |
| **Compute & Control Split** | **Main Unit:** `ESP32-S3-WROOM-1-N16R8` (`240 MHz` dual-core, `16 MB` Flash, `8 MB` PSRAM)<br>**Real-Time Controller:** `Raspberry Pi Pico 2` (`RP2350`, `150 MHz` dual Cortex-M33, `1 kHz` PID loop) |
| **Computer Vision** | Overhead `Pixy2` camera (`3×3` perspective homography grid sampling, 3-state square occupancy classification) |
| **Custom Electronics** | 4-layer Altium Designer PCB (`100 × 100 mm`, `Signal / GND / PWR / Signal`), latching E-Stop, `SMBJ24CA` TVS protection |
| **Simulation & Digital Twin** | ROS 2 Jazzy + Gazebo Harmonic + MoveIt 2 (`ros2_control` hardware abstraction) |

---

## System Architecture

The embedded electronics separate **non-deterministic high-level perception/planning** from **hard real-time closed-loop motor control** over a `921.6 kbps` `3.3V` UART link:

```mermaid
flowchart LR
    subgraph Vision_Brain["Main Compute: ESP32-S3-WROOM-1-N16R8"]
        CAM["Pixy2 Camera\n(SPI / UART)"] --> HOM["Homography &\nBoard State"]
        HOM --> ENG["C++ Chess Engine\n& Move Validator"]
        ENG --> IK["Analytical 6-DOF IK\n& Trajectory Gen"]
    end

    subgraph Realtime_Ctrl["Real-Time Control: Raspberry Pi Pico 2 (RP2350)"]
        UART["UART Bridge\n(921.6 kbps)"] --> PID["1 kHz Joint PID &\nBelt Decoupling"]
        ENC["6x MT6701 Encoders\n(14-bit SPI Bus)"] --> PID
        ADC["IPROPI Current Sense\n(J1-J3 ADC0-2)"] --> WDG["Safety Watchdog &\nnFAULT Monitor"]
        PID --> PWM["5x DRV8874 PWM/DIR\n+ 2x MG90S Servo PWM"]
    end

    subgraph Hardware_Safety["Power & Safety Tree (24V 5A PSU)"]
        PSU["24V DC Input"] --> ESTOP["Latching Mushroom\nE-Stop (NC)"]
        ESTOP --> TVS["SMBJ24CA TVS &\n470 uF Bulk Cap"]
        TVS --> RAILS["+24V Motor | +12V Wrist\n+5V Servo/MCU | +3.3V Logic"]
    end

    IK <-->|CRC Packets| UART
    PWM --> ACT["6-DOF Arm + Gripper"]
    ACT -.->|Magnetic Feedback| ENC
```

---

## V-Model Development Roadmap

| Phase | Deliverable | Status | Artifact Location |
| :--- | :--- | :---: | :--- |
| **1. Concept & Sourcing** | Complete hardware BOM, torque budgets, and cost optimization | **Done** | [`docs/00_Bill_of_Materials.md`](docs/00_Bill_of_Materials.md) |
| **2. Requirements** | Functional, performance, and hardware safety specifications | **Done** | [`docs/01_System_Requirements.md`](docs/01_System_Requirements.md) |
| **3. Pre-CAD Freeze** | Master coordinate frames, DH parameters, analytical IK, and DFM tolerances | **In Progress** | [`docs/02_Kinematics_and_Mechanics.md`](docs/02_Kinematics_and_Mechanics.md) |
| **4. Mechanical CAD** | Full 3D parametric assembly, belt tensioners, and 3D-printable STL/STEP files | Planned | `cad/` |
| **5. Digital Twin** | URDF/Xacro model, Gazebo Harmonic physics sim, and MoveIt 2 motion planning | Planned | `simulation/` |
| **6. Custom PCB** | Multi-sheet Altium schematics, 4-layer PCB layout, and Gerber manufacturing files | Planned | `hardware/` |
| **7. Embedded Firmware** | C/C++ firmware for `Pico 2` (`1 kHz` control) and `ESP32-S3` (vision + chess engine) | Planned | `firmware/` |
| **8. Verification (V&V)** | Physical repeatability tests, measured `IPROPI` torque plots, and full game validation | Planned | `docs/04_Software_and_Verification.md` |

---

## Repository Structure

| Directory | Contents |
| :--- | :--- |
| `docs/` | Systems engineering documentation (`00_Bill_of_Materials.md`, `01_System_Requirements.md`, `02_Kinematics_and_Mechanics.md`, `03_Electrical_Architecture.md`, `04_Software_and_Verification.md`) |
| `cad/` | `BOM.csv`, neutral `.step` assemblies, 3D-printable `.stl` parts, and assembly renders |
| `hardware/` | Altium Designer project files (`.PrjPcb`, `.SchDoc`, `.PcbDoc`), fabrication Gerbers, and pick-and-place files |
| `firmware/` | Embedded C/C++ source code for `Raspberry Pi Pico 2` (Pico SDK) and `ESP32-S3` (ESP-IDF / PlatformIO) |
| `simulation/` | ROS 2 Jazzy workspace (`chess_arm_description`, `chess_arm_moveit`, `chess_arm_hardware`) |

---

## Core Engineering Highlights

* **Low-Inertia Base-Mounted Drivetrain:** Placing the three heavy `JGB37-555` motors ($J_1\text{–}J_3$) inside the stationary base turret and driving the shoulder (`3:1` GT2 belt) and elbow (`1:1` remote GT2 belt) remotely keeps moving arm mass low, maintaining greater than **2× continuous torque safety margin** at full `500 mm` extension.
* **Non-Contact Closed-Loop Sensing on Every Axis:** All 6 rotational joints use `MT6701` 14-bit magnetic encoders (`0.022°` resolution) mounted with non-magnetic Nylon fasteners, eliminating gear backlash error and potentiometer wear.
* **Hardware-Enforced Safety & Torque Diagnostics:** A physical latching mushroom E-Stop cuts `+24V_MOTOR` directly, while `DRV8874` drivers enforce cycle-by-cycle current limits (`3.63 A` on $J_1\text{–}J_3$, `1.07 A` on $J_4\text{–}J_5$) and stream real-time `IPROPI` current feedback to the `Pico 2` ADCs for collision detection.
