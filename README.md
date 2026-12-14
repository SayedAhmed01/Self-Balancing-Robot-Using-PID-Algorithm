# Self-Balancing-Robot-Using-PID-Algorithm
🤖 Self-Balancing Robot Using PID Algorithm
About the Project

A self-balancing robot is a two-wheeled robot that balances itself in an upright position. It uses an MPU6050 sensor to detect its tilt angle and a PID algorithm to maintain balance by controlling the motors.

Components Used
Arduino Uno/Nano
MPU6050 Sensor
L298N Motor Driver
DC Gear Motors
Wheels
Battery
Robot Chassis
Algorithm Used

PID (Proportional-Integral-Derivative) Algorithm

The PID algorithm calculates the difference between the desired angle and the actual angle of the robot. Based on this error, it adjusts the motor speed and direction to maintain balance.

Working Principle
The MPU6050 measures the robot's tilt angle.
Arduino processes the sensor data.
The PID algorithm calculates the correction value.
The motor driver controls the motors.
The robot moves forward or backward to maintain balance.
Software Requirements
Arduino IDE
Embedded C/C++
MPU6050 Library
How to Run
Download or clone this repository.
Open the Arduino code in Arduino IDE.
Install the required libraries.
Connect the hardware components.
Upload the code to Arduino.
Power on the robot and test its balancing.
Applications
Robotics learning
Control system projects
Autonomous robots
Educational purposes
Future Improvements
Bluetooth control
Mobile app integration
Obstacle detection
Improved balancing accuracy
License

This project is open-source and intended for educational purposes.

Developed as a Self-Balancing Robot Project. 🤖
