# RFID-Based Automated Guided Vehicle (AGV) with Obstacle Avoidance

Final-year B.E. project (Electronics & Communication Engineering) — KGiSL Institute of Technology, Coimbatore. Design and implementation of a low-cost, autonomous AGV that combines RFID-tag navigation with real-time ultrasonic obstacle avoidance.

## Overview

Traditional AGVs rely on fixed tracks, magnetic tape, or expensive LiDAR/vision systems. This project bridges that gap with a hybrid approach:

- **RFID navigation** — tags placed along a predefined path issue commands (forward, left, right, stop, wait) as the vehicle passes over them.
- **Obstacle avoidance** — an HC-SR04 ultrasonic sensor continuously checks for obstacles ahead; the vehicle stops automatically if something is detected within the safety threshold.
- **Status display** — a 16x2 LCD shows the vehicle's current state (READY, RUNNING, LEFT, RIGHT, STOP, WAIT, OBSTACLE).

The result is more flexible and scalable than RFID-only or fixed-track designs, and far more affordable than LiDAR- or vision-based AGVs, making it suitable for small-scale indoor/industrial automation and educational prototyping.

## Hardware

| Component | Role |
|---|---|
| ATmega32 / Arduino Uno | Central microcontroller |
| L293D / L298N | Motor driver |
| HC-SR04 | Ultrasonic obstacle detection |
| RFID reader + tags | Path/command navigation |
| 16x2 LCD (parallel) | Status display |
| 12V regulated supply | Power |

## Repository Contents

- [`AGV_Firmware.ino`](./AGV_Firmware.ino) — Arduino/Embedded C firmware: reads RFID commands over serial, drives the motors, and polls the ultrasonic sensor for obstacle detection.
- [`Project_Report.pdf`](./Project_Report.pdf) — Full project report, including literature review, system design, hardware/software specification, methodology, results, and references.

## How It Works

1. On power-up, the LCD shows `AGV READY`.
2. When the start signal is triggered, the vehicle moves forward and the LCD shows `RUNNING`.
3. The ultrasonic sensor checks distance on every loop; if an obstacle is within ~30 cm, the motors stop and the LCD shows `OBSTACLE`.
4. When the RFID reader detects a tag, the corresponding command (`LEFT`, `RIGHT`, `STOP`, `WAIT`) is decoded from the tag ID and executed.
5. After a turn command, the vehicle holds that direction for a short timer window before resuming forward motion.

> Note: the RFID tag IDs in the firmware are specific to the tags used in the prototype — replace them with your own tag IDs before deploying on different hardware.

## Team

- Monish Mithun M
- Pornesh C S
- Parvathynathan K
- Mahanth T

Department of Electronics & Communication Engineering, KGiSL Institute of Technology, Coimbatore — under the supervision of Ms. P. Nandhini, Assistant Professor.

## License

Academic project — shared for educational and portfolio purposes.
