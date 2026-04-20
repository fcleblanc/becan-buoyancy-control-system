# BECAN: Buoyancy Engine Controller Area Network

## Overview
BECAN is a distributed embedded control system designed to regulate the depth of an underwater platform using sensor feedback and coordinated actuator control, with inter-device communication implemented over a CAN 2.0 network.

This system was developed as a senior capstone project at the University of California, Irvine, sponsored by Ocean Motion Technologies, Inc.

---

## Key Features

- Distributed embedded architecture using CAN 2.0
- Closed-loop actuator control using real-time sensor feedback
- Python GUI for real-time system monitoring and command input
- On-board data logging for post-operation analysis and debugging
- Fault detection using sensor feedback for critical error conditions

---

## System Architecture

The system is organized as a distributed control system with three primary nodes:

1. **PC Interface (Python)** – User input, system monitoring, and command transmission  
2. **Control Node (ESP32)** – Implements the main control algorithm, coordinates system behavior, processes sensor data, and manages actuator control, logging, and fault detection
3. **Sensor Node (ESP32)** – Collects sensor data (pressure, temperature, humidity, water leaks, etc.) and reports telemetry to the control node

---

## My Contributions

I was primarily responsible for the design, implementation, and testing of the system across mechanical and software domains, including:
- Mechanical design and construction of the physical system, including mounting structures, actuator integration (pump, motor, solenoid valve), and plumbing layout.
- Development of firmware for both ESP32 microcontrollers, including control logic, CAN communication, sensor handling, and actuator control
- Development of the user interface for system monitoring and command input 
- Integration and debugging of system components, including coordination between embedded nodes, actuators, and sensors
- Component-level and system-level testing, including actuator validation, bench testing, and in-water testing

---

## Team Contributions

This was a three-person senior design project. Other contributions included:

- Design and implementation of power and actuator drive systems 
- Design and assembly of embedded hardware systems 
- Hardware validation and component-level testing
- Project documentation

---

## Results

- Demonstrated closed-loop control of system weight with an average error of -0.2 lbs and final values within 1.7% of target across multiple test runs
- Achieved consistent and stable control response, with repeatable transient behavior and minimal oscillation across varying setpoints
- Validated proportional control behavior, with actuator response scaling appropriately to system error and converging smoothly to target values
- Successfully implemented reliable CAN-based communication between distributed nodes, enabling real-time command and telemetry exchange
- Verified safe electrical operation under load, with motor current remaining within defined protection limits during control operation
- Integrated mechanical, electrical, and software subsystems into a functional prototype capable of real-time monitoring and closed-loop actuation

---

## Limitations

- Full in-water validation was not completed, and the system did not achieve stable long-term depth control under real operating conditions
- Electromagnetic interference (EMI) from high-current components impacted system reliability during in-water testing
- Control system performance was validated in bench conditions but requires further tuning and testing for robust operation in dynamic underwater environments
- Project timeline constraints limited further debugging, system refinement, and extended field testing

---
## Lessons Learned

- Electromagnetic interference (EMI) can significantly impact communication reliability, even when using robust protocols like CAN, and must be considered early in system design and layout
- Small mechanical and sealing issues (i.e., water and air leaks) can have large impacts on system behavior, particularly in systems that rely on pressure-based measurements and closed-loop control
- Reliable sensor integration requires both proper physical mounting and signal validation; issues such as sensor placement, noise, and calibration can significantly affect system performance
- Hardware implementation details, including wiring reliability and connector integrity, can become major sources of system failure if not carefully designed and secured
- Control algorithms that perform well under controlled conditions may require significant refinement when deployed in real-world environments with additional disturbances and uncertainties
