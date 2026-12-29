# Project Maze solving Arduino MANTIS robot with tiny Neural net

Hello All

This post is to share and document my most nerdy and long-term hobby project so far. 
I started this project in September 2025, and after almost one and half year its first iteration is finished now. 
I'll post here updates if any.

## Project description:
This project is to build as minimalist (in terms of resources) as possible two-wheeled Arduino robot that can 
autonomously learn how to escape a maze using its own on-board Arduino neural net.
It is handmade DIY project for fun, I felt etching to do some basic robot intelligence project like this 
by myself from scratch. I'm enjoying process no matter of outcome. 
 
## What I want to achieve:
Real robot moves in a maze, giving random commands to its motors and randomly bumps at walls at the beginning. 
But it has tiny neural net that runs on its MCU and it learns from sensors data after each collision. 
And, after some time, this robot learns to predict which commands to motor will let it to avoid obstacles and, 
finally, this robot become able to solve a maze.

## Current status (to be updated):

### December 2026:
Poor performance, but (after months of debugging) ### it works ### !!! 
- Real robot is assembled and tested with early versions of firmware.
- Current versions of firmware tested on virtual robot (Arduino with uploaded firmware connected to PC 
via custom made serial ARQ protocol and controls virtual robot in virtual environment that runs on PC).

For this moment robot can learn how to avoid walls or obstacles.
Result of experiments with virtual robot on PC controlled by Arduino:
-	When robot randomly generates commands to motors, it makes ~40% good moves.
-	When robot using its neural net to select commands to motors, after 1000 trainings 
it stabilizes at making about 60-67% good moves.

Final versions of software documented and criticized by GitHub's Copilot.

Next steps/TODOs: 
-	Fix/improve software according to Copilot's recommendations;
-	Change setup to make the robot focused on how to find exit from a maze, not just on learning how to avoid walls or obstacles;

## PROJECT PARTS:

### 1) Real robot:

[Here will picture of real robot] 

Sensors: 4x IR bumper sensors (Left, Right, Forward, Top), 1x ultrasonic sensor mounted on servo that can rotate 180 degrees.
Actuators: 2x DC motors (PWM controlled).
Aux: Motor driver, Custom made power supply splitter to isolate motors and Arduino, 
Custom made configurable current limiter for motors.
MCU: Arduino Nano
https://github.com/NightMoth2/MANTIS-Maze-solving-Arduino-robot-with-tiny-neural-net-Hardware

### 2) MANTIS Neural Network for Arduino
Stand-alone tested on XOR, Iris and Wine data ?both classification and regression.
It provides layer setup, forward propagation, back-propagation training, configurable activation 
and loss functions and gradient clipping.
Size of neural net with 9 inputs, 1 hidden layer (11 neurons) or 2 hidden layers (7 and 6 neurons) 
and 1-4 output neurons is about 800-900 Bytes of Arduino's RAM.
Below is example of performance comparison with KNIME neural network on Iris data:

[Here will be plot with learning curves for MANTIS and KNIME neural networks] 

Can be used independently in any other project.
https://github.com/NightMoth2/MANTIS-Neural-Network-for-Arduino

Spin-off project and system to test this neural network:
https://github.com/NightMoth2/MANTIS-Master-and-Node-Tiny-Intelligent-System

### 3) Virtual robot and simulated environment:
Used for testing and simulations. I used RobotBasic to program this virtual robot and virtual environment.

[Here will be screenshot of PC side RobotBasic virtual robot in virtual environment] 

Virtual robot's "Body" on PC side and "Brain" on Arduino side connected via custom made serial communication protocol. 
Virtual robot sends virtual sensors data from PC to Arduino, and receives commands for virtual robot's motors from Arduino.

This virtual robot has the same features and limitations as real Arduino robot. 
So it not so useful for other purposes/other projects.
https://github.com/NightMoth2/RobotBasic-MANTIS-virtual-Robot

### 4) Arduino robot program 
The controller repeatedly moves the robot forward, detects obstacles, proposes a motor maneuver, evaluates the result, 
and learns which maneuvers help the robot escape obstacles. 
Main part of the Arduino code called "Brain" - it is something like interface between Robot's sensors, motors and neural net.
This program can be used and scaled for bigger MCU or robot.

[Here will be Arduino robot FSM diagramm and program flowcharts] 

Arduino program for virtual robot:
https://github.com/NightMoth2/RobotBasic-MANTIS-virtual-Robot

Arduino program for real robot (outdated for this moment. It is assumed to be the same as for virtual 
robot but use real sensors and actuators directly, not virtual via serial comm.):
https://github.com/NightMoth2/MANTIS-Maze-solving-Arduino-robot-with-tiny-neural-net-Firmware-13

### 5) Serial communication protocol for Arduino with ARQ feature. 
I'm using it to send data and commands between virtual robot and Arduino. 

[Here will be ARQ protocol FSM diagramms and program flowcharts] 

It utilizes text-oriented frame format and Stop-and-Wait Automatic Repeat reQuest (ARQ): a sender waits 
for an acknowledgment before advancing to the next frame, and retransmits when an acknowledgment is not received. 
The sequence number alternates between 0 and 1 so a receiver can recognize and discard duplicate frames.
A frame has the form [ sequence label type argument ]. 
Communication between Master and Node looks something like this:
- Master: [0T?] request the value identified by T;
- Node: [1#@+] AKN, expect next frame sequence number = 1
- Node: [0T@21.3] report 21.3 for T;
- Master: [1#@+] AKN, expect next frame sequence number = 1
- Master: [1P=75] set P to 75;
- Node: [0#@+] AKN, expect next frame sequence number = 0
- ... etc.
  
But this protocol is very slow if need to send tabular data. 
For example, it needs 1-2 hours to send Iris or Wine Dataset from PC to Arduino's neural net
for 20 epochs (and receive back predictions). 
It is because in current implementation it sends tabular data cell by cell using three frames:
row index, col index, data. Also there are at least three AKN handshake frames in between.
(Need to add parser for strings and send data in comma separated strings in future).

Can be used in any other Arduino project were serial communication need.
https://github.com/NightMoth2/Serial-ARQ-protocol-for-Arduino

### 6) Dynamic 2D Array for Arduino
Very useful to work with tabular data in any C++ project.
https://github.com/NightMoth2/Dynamic-2D-Array-for-Arduino

### 7) Iterative virtual odometer for Arduino
Very useful in a case when need to go through all combinations of some values.
https://github.com/NightMoth2/Iterative-odometer
