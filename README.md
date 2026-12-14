# FARZIT — Autonomous Obstacle-Avoidance Robot

FARZIT is an embedded robotics project focused on autonomous movement and real-time obstacle avoidance. The robot combines a custom-designed electronic control board, an embedded control system, and distance sensing to detect nearby obstacles and adjust its motion without continuous human control.

The project brings together **embedded C**, **microcontroller-based control**, **electronics/PCB design**, and **mobile robotics**.

<p align="center">
  <img src="assets/farzit-robot-cad.webp" alt="FARZIT autonomous robot CAD model" width="720" />
</p>

## Project highlights

- **Autonomous movement:** the robot can move without continuous manual commands.
- **Obstacle detection:** distance sensing is used to identify obstacles in the robot's path.
- **Reactive obstacle avoidance:** the control logic adjusts the robot's movement when an obstacle is detected.
- **Embedded control:** real-time behavior is implemented in C on a microcontroller-based platform.
- **Custom electronics:** a dedicated PCB brings together the robot's control electronics and module connections.
- **Modular design:** sensing, decision-making, and motor-control responsibilities are organized into distinct software functions.

## System overview

At a high level, FARZIT follows this control cycle:

1. **Sense** — acquire distance measurements from the onboard sensors.
2. **Evaluate** — compare the measurements with the configured obstacle thresholds.
3. **Decide** — select the appropriate movement or avoidance response.
4. **Actuate** — update the motor commands to change the robot's direction or motion.
5. **Repeat** — continue sensing and control while the robot is operating.

This cycle allows the robot to respond to obstacles as it moves through its environment.

## Hardware and electronics

The project includes a custom robot enclosure and a dedicated controller PCB. The following images show the mechanical concept and the electronics design.

### Robot assembly / CAD

<p align="center">
  <img src="assets/farzit-robot-cad.webp" alt="CAD model of the FARZIT robot enclosure and wheels" width="720" />
</p>

### Controller PCB — 3D view

<p align="center">
  <img src="assets/farzit-controller-pcb-3d.webp" alt="3D view of the FARZIT controller PCB and mounted modules" width="560" />
</p>

### PCB layout

<p align="center">
  <img src="assets/farzit-pcb-layout.webp" alt="PCB layout for the FARZIT robot controller" width="500" />
</p>

> **Hardware note:** The images document the mechanical and PCB design. Add the exact bill of materials, sensor models, motor specifications, battery voltage, and pin mapping here if you want this README to serve as a complete hardware build guide.

## Software

The embedded software is written in **C** and is intended for a microcontroller-based target. Its main responsibilities are:

- initializing the robot's peripherals;
- acquiring and processing sensor readings;
- determining whether an obstacle requires an avoidance maneuver;
- controlling the motors;
- repeating the navigation loop while the robot is active.

### Main control flow

```text
        +----------------------+
        |      Initialize      |
        +----------+-----------+
                   |
                   v
        +----------------------+
        |   Read distance      |
        |      sensors         |
        +----------+-----------+
                   |
                   v
        +----------------------+
        | Obstacle detected?   |
        +------+---------+-----+
               |         |
             Yes         No
               |         |
               v         v
     +----------------+  +----------------+
     | Choose an      |  | Continue       |
     | avoidance      |  | forward motion |
     | response       |  |                |
     +-------+--------+  +--------+-------+
             |                    |
             +---------+----------+
                       |
                       v
             +-------------------+
             | Update motor      |
             | commands          |
             +---------+---------+
                       |
                       +----> Repeat
```

## Repository structure

```text
FARZIT-Autonomus-robot-with-obstacle-avoidance/
├── assets/
│   ├── farzit-robot-cad.webp
│   ├── farzit-controller-pcb-3d.webp
│   └── farzit-pcb-layout.webp
├── src/          # Embedded source files
├── include/      # Header files
├── docs/         # Additional documentation (if available)
├── Makefile      # Build configuration (if applicable)
└── README.md
```

The tree above describes the intended documentation layout. Keep only folders and files that actually exist in the repository.

## Getting started

### Requirements

The exact toolchain and deployment procedure depend on the microcontroller and project configuration. At minimum, you will need:

- Git to clone the repository;
- the compiler/toolchain configured for the target microcontroller;
- the relevant flashing/debugging tool for your board.

### Clone the repository

```bash
git clone https://github.com/Bourmeche-Ahmed/FARZIT-Autonomus-robot-with-obstacle-avoidance.git
cd FARZIT-Autonomus-robot-with-obstacle-avoidance
```

### Build and flash

Follow the build and flashing instructions for the target board and the files in the repository. A generic `make` command is only applicable if the checked-in Makefile contains a working build target; do not assume that `make install` or running `./farzit` is supported on the embedded target.

## Configuration and tuning

Depending on the hardware and firmware version, the parameters to document here include:

- obstacle-detection threshold(s);
- sensor sampling/update rate;
- motor speed and turning parameters;
- avoidance behavior and recovery conditions;
- battery and low-voltage limits.

Record the actual values used in your build rather than relying on example defaults.

## Current limitations and future work

Possible extensions for future versions include:

- more advanced mapping and localization;
- improved sensor fusion;
- more robust navigation in dynamic environments;
- systematic testing and reporting of detection range and response time;
- a documented calibration and tuning procedure.

## Contributing

Suggestions, bug reports, and contributions are welcome. Please open an issue to discuss a significant change before submitting a pull request.

## Author

**Ahmed Bourmeche**  
[GitHub: @Bourmeche-Ahmed](https://github.com/Bourmeche-Ahmed)

## License

This repository indicates an MIT License. See the [`LICENSE`](LICENSE) file for the complete license text.

---

*FARZIT — an embedded robotics project exploring autonomous navigation and obstacle avoidance.*
