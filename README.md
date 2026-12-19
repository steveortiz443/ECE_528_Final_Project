# ECE_528_Final_Project
# ECE 528/L - Robotics and Embedded Systems with Lab
**CSU Northridge**

**Department of Electrical and Computer Engineering**

## Final Project: Bluetooth Tilt Controls
**Author:** Steve Ortiz

The Bluetooth Tilt Controls project interfaces with the following:

* User RGB LED of the TI MSP432 LaunchPad
* TI-RSLK MAX Chassis - [Product Link](https://www.pololu.com/product/3670)
* Adafruit Bluefruit LE UART Friend - [Product Link](https://www.adafruit.com/product/2479)
* iPad running the Adafruit Bluefruit Connect App

## 1. Project Overview

This project uses the onboard accelerometer of a mobile device as a controller for the robot, reminiscent of the Wii/Switch motion controls. Rather than steering with the control pad found in the Adafruit Bluefruit Connect App, the user tilts an iPad like a steering wheel. Please note however, that the same app is still used to transmit this data.

## 2. System Architecture

The robot is operated in the following order:

1. **Connect** - Enable the Accelerometer in Bluefruit Connect, then open the Control Pad.
2. **Orient** - Hold the iPad upright in landscape.
3. **Center** - Press Button 1 to store the current angle as neutral. The green LED then lights to confirm the connection, as the button is ignored until valid accelerometer data has been received.
4. **Drive** - Hold Up to move, and tilt to turn.

The robot stops when Up is released, Down is pressed, or valid motion data is lost for 400 ms. The green LED stays lit after a lost connection, as it only confirms the connection at the time Button 1 is pressed.

**Figure 1: High-Level Block Diagram**

![Figure 1](Images/block_diagram.png)

### Packet Decoding

The BLE module forwards the app's packets to the MSP432 over UART. The code looks for a '!', then reads the type: 'A' for accelerometer data, or 'B' for buttons. Any packet whose 8-bit sum does not equal 0xFF is rejected, and stops the robot if it is driving.

**Figure 2: Accelerometer Packet Format (Source: Adafruit Learning System)**

![Figure 2](Images/accelerometer_packet_format.png)

### Tilt to PWM

The X and Y values are used to find the tilt angle, which is then compared to the neutral angle:

```
θ  = atan2(y, x) × 180 / π
Δθ = wrap(θ − θ₀) to ±180°
```

Each sample moves the filtered angle 40% of the way toward the new value, in order to smooth the steering. A dead zone of 5° was chosen so that small hand movements do not affect the robot. From 5° to 35°, the inside wheel slows in proportion to the tilt, while the outside wheel stays at 4500 counts. For example, a steady +20° results in a left PWM of 4500 and a right PWM of 3262.

## 3. Interfaces and Peripherals Used

### Components Used

- 1 MSP432 LaunchPad
- 1 TI-RSLK MAX Chassis
- 1 Adafruit Bluefruit LE UART Friend
- 1 iPad (any device capable of running Bluefruit Connect is also acceptable)

### MCU Peripherals

- **eUSCI_A3** - UART communication with the BLE module at 9600 baud
- **Timer_A0** - PWM signals for both motors
- **SysTick** - 1 ms tick used for the receive timeouts
- **GPIO** - Motor direction, motor enable, BLE mode, and the RGB LED

### Pin Connections

| Component / Peripheral | MSP432 Pin(s) | Purpose |
| --- | --- | --- |
| Bluefruit / eUSCI_A3 | P9.6, P9.7 | RX from TXO, TX to RXI |
| Bluefruit / GPIO | P1.6 | MOD pin, selects Command or Data mode |
| Bluefruit / Power | 3.3 V, GND | VIN to 3.3 V, GND and CTS to ground |
| Timer_A0 PWM | P2.6, P2.7 | Right / left PWM (CCR3 / CCR4) |
| Chassis Direction / GPIO | P5.5, P5.4 | Right / left motor direction (PH) |
| Chassis Enable / GPIO | P3.6, P3.7 | Right / left driver wake (nSLEEP) |
| LaunchPad RGB LED | P2.1 | Green LED, confirms the connection once the neutral angle is set |

No PMODs were used for the tilt controls.

## 4. Verification and Testing

The design had been updated iteratively, as needs became apparent.

The steering code was compiled with CCS and run through test cases. These verified the centering, both steering directions, the stop on Up release, the rejection of a bad checksum, and the 400 ms timeout.

The following checks were laid out for the robot itself:

- Button 1 sets the neutral angle and lights the green LED, and Up starts the motors.
- Tilting slows the inside wheel, and returning to center restores equal PWM.
- Disabling the accelerometer stream while driving stops the robot, and a fresh Up press is needed to move again.

## 5. Project Demonstration (Video Links)

- [Bluetooth Tilt Controls Demo](ADD_YOUTUBE_LINK_HERE) - Shows the neutral angle being set, followed by the robot driving straight, turning left and right, and stopping.


## 7. References

1. ece528_u08a_final_announcements_1.pdf
2. MSP432P4xx SimpleLink Microcontrollers Technical Reference Manual
3. Adafruit Bluefruit LE Connect, Controller - https://learn.adafruit.com/bluefruit-le-connect/controller
4. TI-RSLK MAX Timer Lab - https://www.ti.com/lit/ml/sekp126/sekp126.pdf
