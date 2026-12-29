# RobotBasic-MANTIS-virtual-Robot
(This readme prepared by Copilot)

## Introduction

This project explores mobile-robot obstacle avoidance with a learning finite-state-machine controller. It combines a **RobotBASIC virtual robot** running on a PC with an **Arduino-based robot controller** that uses sensors, motor programs, and a neural network to learn from experience.

The virtual environment and the physical/Arduino implementation share the same communication protocol and behavior model, allowing users to develop and test control logic in simulation before transferring it to a robot.

## What the Project Contains

- A RobotBASIC virtual robot, simulation loop, sensor model, and finite-state-machine diagram.
- An Arduino sketch for a two-motor robot with infrared bumper sensors and a servo-mounted ultrasonic sonar.
- Neural-network code with context neurons and EEPROM save/load support.
- Serial communication libraries for exchanging robot commands and sensor data between RobotBASIC and Arduino.
- Logging and general-purpose coordinate/vector helper modules.
- State-machine diagrams (`.dia` and `.png`) documenting the PC and Arduino implementations.

The controller repeatedly moves the robot forward, detects obstacles, proposes a motor maneuver, evaluates the result, and learns which maneuvers help the robot escape obstacles.

## Repository Structure

| Path | Purpose |
| --- | --- |
| [`RobotBasic PC virtual robot/`](RobotBasic%20PC%20virtual%20robot/) | RobotBASIC simulation, serial communication, logging, helper functions, and FSM diagram |
| [`RobotBasic PC virtual robot/Virtual_Robot_20.BAS`](RobotBasic%20PC%20virtual%20robot/Virtual_Robot_20.BAS) | Main virtual robot program |
| [`Arduino virtual robot control/`](Arduino%20virtual%20robot%20control/) | Arduino firmware, neural-network implementation, communication classes, and FSM diagram |
| [`Arduino virtual robot control/RobotCar_01_20_RobotBasic/`](Arduino%20virtual%20robot%20control/RobotCar_01_20_RobotBasic/) | Arduino sketch and supporting C++ classes |
| [`FSM20.png`](FSM20.png) | Controller state-machine overview |
| [`LICENSE`](LICENSE) | GNU General Public License v3 |

## Getting Started

### Virtual Robot in RobotBASIC

1. Install and open [RobotBASIC](http://www.robotbasic.org/) on a PC.
2. Open `RobotBasic PC virtual robot/Virtual_Robot_20.BAS`.
3. Run the program from the RobotBASIC environment.
4. Use the included `RBSERIAL_02.BAS` module if you want to connect the simulator to compatible Arduino firmware over serial.

The RobotBASIC side includes the virtual body, obstacle/sensor simulation, motor-program selection, and communication support. Runtime log files may be generated in the working directory when logging is enabled.

### Arduino Controller

1. Open `RobotCar_01_20_RobotBasic.ino` and its supporting files in the Arduino IDE.
2. Install or configure the board and libraries required by your selected Arduino hardware.
3. Verify the pin assignments and sensor/motor connections for the target robot.
4. Connect the Arduino with a compatible serial link.
5. Upload the sketch and run it alongside the RobotBASIC virtual-robot or serial controller program.

Pin assignments and hardware-specific constants may need to be adjusted for your chassis and electronics.

## How It Works

The control system uses a finite-state machine to coordinate movement and learning:

1. Move the robot forward while monitoring forward, left, right, and bumper sensors.
2. Detect when an obstacle prevents forward motion.
3. Generate a random or learned motor program.
4. Execute the maneuver and collect the resulting sensor readings.
5. Train the neural network from the initial conditions, maneuver, and outcome.
6. Return to forward motion or repeat an evasion maneuver until the path is clear.

The Arduino implementation also uses context neurons and can save learned data to EEPROM so it can be reused after restart.

## References

The source files include references to research on neural-network learning for mobile robots, Elman context networks, and Arduino memory utilities. The FSM `.dia` files can be opened with Dia or another compatible diagram editor.

## License

This project is licensed under the [GNU General Public License v3](LICENSE).
