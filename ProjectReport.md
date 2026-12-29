# Project: Maze-Solving Arduino MANTIS Robot with a Tiny Neural Network

Hello everyone,

This post documents my longest-running and perhaps nerdiest hobby project so far. I started the project in September 2025, and the first iteration is finished after roughly a year and a half of work. I will update this post if the project progresses further.

It is long-read...

## Project Description

The goal is to build, as resource-efficiently as possible, a two-wheeled Arduino robot that can learn autonomously to navigate a maze using a small neural network running on its onboard microcontroller.

This is a handmade DIY project that I undertook to explore basic robotic intelligence from scratch. I am enjoying the process regardless of the final outcome.

## What I Want to Achieve

Initially, the real robot will move randomly through a maze, issue motor commands, and repeatedly collide with walls. It is designed to learn from sensor data and collisions using a tiny onboard neural network. Over time, the network should predict motor commands that avoid obstacles and, eventually, help the robot solve a maze.

The current implementation is focused on **obstacle avoidance**, not yet on reliably finding the exit of a complete maze.

## Current Status — To Be Updated

### December 2026

The performance is still limited, but after months of debugging, **the system works**.

- A real robot has been assembled and tested with early firmware versions.
- Current firmware has been tested with the virtual robot: an Arduino running the controller firmware is connected to a PC through a custom serial protocol. The PC runs the RobotBASIC simulation and represents the robot and its environment.

At present, the robot can learn to avoid walls and obstacles.

Experimental results with the Arduino-controlled virtual robot:

- With random motor commands, the robot makes approximately 40% successful moves.
- After 1,000 training iterations, motor selection by the neural network stabilizes at roughly 60–67% successful moves.

The final software versions have been reviewed and criticized with help from GitHub Copilot.

### Next Steps and TODOs

- Improve and fix the software based on the review.
- Add a reward or target related to finding and reaching the maze exit, rather than only avoiding walls and obstacles.
- Record longer experiments and compare repeated runs using the same initial conditions.
- Publish clear hardware diagrams, wiring information, and test results.
- Add photographs or videos of the physical robot and the virtual-robot experiments.

## Project Parts

### 1. Real Robot

[Add a photograph of the real robot here.] 

**Sensors:**

- 4 IR bumper sensors: left, right, forward, and top
- 1 ultrasonic sensor mounted on a servo that rotates through 180 degrees

**Actuators:**

- 2 DC motors controlled by PWM

**Auxiliary hardware:**

- Motor driver
- Custom power-supply splitter to isolate the motors from the Arduino
- Custom configurable motor current limiter

**Microcontroller:**

- Arduino Nano

Repository: <https://github.com/NightMoth2/MANTIS-Maze-solving-Arduino-robot-with-tiny-neural-net-Hardware>

### 2. MANTIS Neural Network for Arduino

The MANTIS neural-network implementation has been tested independently with XOR, Iris, and Wine datasets for both classification and regression tasks.

It provides:

- Configurable network-layer layouts
- Forward propagation
- Backpropagation training
- Configurable activation and loss functions
- Gradient clipping
- Context-neuron support and EEPROM save/load support in the virtual-robot implementation

A network with nine inputs, one hidden layer containing 11 neurons, or two hidden layers containing seven and six neurons, and one to four outputs uses approximately 800–900 bytes of Arduino RAM.

The following learning-curve comparison will be added here:

[Add a plot comparing MANTIS and KNIME neural-network performance on the Iris dataset.] 

Repository: <https://github.com/NightMoth2/MANTIS-Neural-Network-for-Arduino>

A spin-off project for testing the neural network is also available:

<https://github.com/NightMoth2/MANTIS-Master-and-Node-Tiny-Intelligent-System>

### 3. Virtual Robot and Simulated Environment

The virtual robot and environment are used for testing and simulation. The PC-side implementation is written in RobotBASIC.

[Add a screenshot of the RobotBASIC virtual robot and environment here.] 

The simulated “body” runs on the PC, while the “brain” runs on the Arduino. The PC sends simulated sensor data to the Arduino and receives motor commands from it over the serial connection.

The virtual robot uses the same communication protocol and control model as the physical robot, where practical. It is intended primarily for developing and testing this system rather than as a general-purpose robot simulator.

Repository: <https://github.com/NightMoth2/RobotBasic-MANTIS-virtual-Robot>

### 4. Arduino Robot Controller

The controller repeatedly moves the robot forward, monitors for obstacles, proposes a motor maneuver, evaluates the result, and trains the neural network to associate sensor and motor conditions with a successful escape.

The main Arduino control code is called the **Brain**. It acts as an interface between the robot's sensors, motor programs, and neural network. The implementation uses a learning finite-state-machine controller and can potentially be adapted for a larger microcontroller or a different robot.

[Add the Arduino controller finite-state-machine diagram and program flowchart here.] 

Arduino firmware for the virtual-robot configuration:

<https://github.com/NightMoth2/RobotBasic-MANTIS-virtual-Robot>

The firmware for the real robot is less current than the virtual-robot firmware. It is intended to use the same controller concepts, but it communicates directly with the physical sensors and actuators instead of using a serial link to a simulator:

<https://github.com/NightMoth2/MANTIS-Maze-solving-Arduino-robot-with-tiny-neural-net-Firmware-13>

### 5. Serial Communication Protocol with ARQ

The protocol exchanges data and commands between the virtual robot and the Arduino.

[Add the ARQ protocol finite-state-machine and program-flow diagrams here.] 

The protocol uses a text-oriented frame format and a stop-and-wait Automatic Repeat reQuest (ARQ) mechanism. The sender waits for an acknowledgment before sending the next frame and retransmits if no acknowledgment is received. Sequence numbers alternate between 0 and 1, allowing the receiver to identify and discard duplicate frames.

A frame has the following form:

```text
[sequence label type argument]
```

An example exchange looks like this:

- Master: `[0T?]` — request the value identified by `T`
- Node: `[1#@+]` — acknowledgment; expect the next frame to have sequence number 1
- Node: `[0T@21.3]` — report `21.3` for `T`
- Master: `[1#@+]` — acknowledgment; expect the next frame to have sequence number 1
- Master: `[1P=75]` — set `P` to 75
- Node: `[0#@+]` — acknowledgment; expect the next frame to have sequence number 0

The protocol is currently slow when transferring tabular data. For example, sending the Iris or Wine dataset to the Arduino neural network for 20 epochs and receiving the predictions can take approximately one to two hours. This is partly because the current implementation sends each table cell using three frames: one for the row index, one for the column index, and one for the data value. There are also several acknowledgment frames in between.

A future improvement is to parse comma-separated strings so that each row or block of data can be transmitted in fewer frames.

The protocol may be useful for other Arduino projects that require serial communication:

<https://github.com/NightMoth2/Serial-ARQ-protocol-for-Arduino>

### 6. Dynamic 2D Array for Arduino

This utility is useful for working with tabular data in C++ projects:

<https://github.com/NightMoth2/Dynamic-2D-Array-for-Arduino>

### 7. Iterative Virtual Odometer for Arduino

This utility is useful whenever code must iterate through all combinations of a set of values:

<https://github.com/NightMoth2/Iterative-odometer>

## License

The virtual-robot repository is licensed under the GNU General Public License v3. See <https://github.com/NightMoth2/RobotBasic-MANTIS-virtual-Robot/blob/main/LICENSE>.

## Discussion Questions

- Did any contributors find the 60–67% neural-network result difficult to reproduce? If so, what random seed or sensor/motor setup should be used?
- Would a direct maze-exit reward or a separate navigation state machine be more effective for the next iteration?
- Which lightweight Arduino-board/memory benchmark would be most useful for comparing this implementation with alternatives?

## Publishing Recommendations

The following additions would help readers understand and reproduce the project:

1. **Replace the placeholders:** Add the robot photo, learning-curve plot, virtual-environment screenshot, controller diagram, and ARQ protocol diagrams.
2. **Show the exact experiment method:** State how the 40% and 60–67% success rates were measured, including the number of trials, the randomization/seed strategy, episode length, success criterion, and repeated-run results.
3. **Clarify the learning setup:** Document the network inputs and outputs, motor-program choices, training label, reward/outcome definition, training frequency, and whether the network is retrained or only evaluated after 1,000 iterations.
4. **Distinguish obstacle avoidance from maze solving:** Keep the present 60–67% result separate from any future maze-exit goal so that readers do not interpret it as maze-completion performance.
5. **Include a short reproduction guide:** List RobotBASIC/Arduino IDE versions, board settings, serial baud rate, required libraries, file upload order, and first successful test procedure.
6. **Link the repository structure:** Explain that the PC simulation is in `RobotBasic PC virtual robot/`, the Arduino implementation is in `Arduino virtual robot control/RobotCar_01_20_RobotBasic/`, and the FSM diagrams are `FSM20.png` and `Virtual_Robot_20_FSM.png`.
7. **Add source and baseline references:** Explain briefly how results compare with a random baseline or a hand-coded controller, and identify the main research or implementation references used for Elman/context networks and motor control.
8. **Separate implementation progress from personal context:** Keep the final post concise for a forum audience by moving any very detailed debugging history into a separate technical article or repository critique.
