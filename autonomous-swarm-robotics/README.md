# Autonomous Swarm Robotics

An autonomous multi-robot system combining centralized visual localization, task coordination, path planning, and cooperative object transportation.

## Project Overview

This project explores how multiple mobile robots can work together to complete shared transportation tasks in a common environment.

The system uses an overhead camera for centralized robot localization. Task allocation and reallocation are designed to support centralized and decentralized coordination strategies.

The project consists of three main components:

1. **Swarm Simulation** – A Python-based environment for testing robot coordination, path planning, object transportation, and failure recovery.
2. **Robot Firmware** – ESP32-S3 firmware for motor control, encoder feedback, IMU sensing, and wireless communication.
3. **Central Control System** – A Python application running on a laptop that processes camera input, tracks robots and objects, and coordinates tasks.

## System Architecture

```text
             Overhead Camera
              (DroidCam USB)
                    |
                    v
             Laptop / Python
                    |
          Visual Localization
                    |
          Swarm Coordination
                    |
             Wi-Fi / UDP
               /       \
              v         v
          Robot 1    Robot 2
          ESP32-S3   ESP32-S3
              |         |
          TB6612FNG  TB6612FNG
              |         |
           Motors     Motors
```

## Simulation

The simulation provides an environment for studying and testing multi-robot coordination before deployment on physical robots.

### Simulation Features

- Two-robot cooperative transportation.
- Centralized and decentralized coordination modes.
- Task allocation based on robot proximity.
- Task reallocation when a robot becomes unavailable.
- A* path planning.
- Obstacle-aware navigation.
- Object pushing and transportation planning.
- Contact alignment and approach planning.
- Robot failure and recovery scenarios.
- Configurable object delivery positions.

## Hardware

Each physical robot is designed around the following components:

| Component | Purpose |
|---|---|
| ESP32-S3 | Robot controller |
| TB6612FNG | Dual motor driver |
| BO DC motors | Differential-drive movement |
| Wheel encoders | Motion feedback |
| MPU6050 | Orientation sensing |
| RGB LED | Robot status indication |

## Software and Technologies

- Python
- OpenCV
- AprilTag 36h11
- NumPy
- ESP32-S3
- Arduino framework
- C++
- Wi-Fi UDP communication

## Visual Localization

A phone connected to the laptop through DroidCam USB provides the overhead camera feed.

The Python application processes the camera feed to detect AprilTags and estimate the positions of robots and objects within the arena.

The planned marker arrangement is:

| AprilTag ID | Assignment |
|---|---|
| 1–4 | Arena corners |
| 5 | Robot 1 |
| 6 | Robot 2 |
| 7 | Box A |
| 8 | Box B |

Genuine AprilTag 36h11 markers are required for physical camera-based detection.

## Task Coordination

The system supports centralized and decentralized coordination approaches.

**Centralized coordination:** A central controller assigns tasks and manages reassignment using available robot and object information.

**Decentralized coordination:** Robots participate in task allocation and can take over unfinished tasks when another robot becomes unavailable.

Centralized visual localization provides a shared view of the environment.

## Project Structure

```text
autonomous-swarm-robotics/
│
├── firmware/
│   └── swarm_robot.ino
│
├── python/
│   ├── config.py
│   ├── vision.py
│   ├── controller.py
│   └── main.py
│
├── simulation/
│   └── swarm_robotics_simulation.py
│
├── hardware/
│   ├── circuit_diagrams/
│   └── hardware_design/
│
├── documentation/
│   └── images/
│
├── requirements.txt
└── README.md
```

## Running the Simulation (Windows)

The simulation uses Python and Tkinter. You can locate and run it directly from Command Prompt without manually changing into the simulation folder.

### 1. Open Command Prompt

Press `Win + R`, type `cmd`, and press Enter.

### 2. Navigate to the Repository Folder

Use `cd` to enter the folder where you cloned the repository. For example:

```cmd
cd C:\Users\YourName\autonomous-swarm-robotics
```

### 3. Find the Simulation File

Run:

```cmd
dir /s /b swarm_robotics_simulation.py
```

Command Prompt searches the repository and prints the full path of the simulation file.

### 4. Run the Simulation

Copy the path returned by the previous command and run:

```cmd
python "FULL_PATH_TO_SWARM_ROBOTICS_SIMULATION.PY"
```

For example:

```cmd
python "C:\Users\YourName\autonomous-swarm-robotics\simulation\swarm_robotics_simulation.py"
```

The simulation window should open.

### Requirements

- Python 3.10 or later.
- Tkinter, normally included with standard Python installations on Windows.

No additional Python packages are required to run the simulation if it uses only the Python standard library and Tkinter.

## Current Development Status

- [x] Swarm simulation.
- [x] Centralized and decentralized coordination simulation.
- [x] Path planning and object transportation simulation.
- [ ] Complete physical robot firmware.
- [ ] Camera-based localization integration.
- [ ] Physical robot navigation and object transportation.
- [ ] Hardware-level task allocation and recovery validation.

## Project Objective

The objective is to develop a cooperative multi-robot system capable of performing transportation tasks through intelligent coordination, shared environmental awareness, and adaptive task reassignment.
