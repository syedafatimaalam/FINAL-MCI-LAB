## Final Prototype

<p align="center">
  <img src="/docs/Image.jpeg" width="450">
</p>

<p align="center">
  Two-wheeled self-balancing robot with an IR-based line-following extension.
</p>

# Self-Balancing Robot

### Microcontrollers and Interfacing — Final Project
## Syeda Fatima Alam, Syeda Sidrah Bilal Hashmy
Fall 2026 | Habib University

## Project Overview

This project implements a two-wheeled self-balancing
robot using the STM32F3DISCOVERY development board.

The robot continuously measures its inclination using
an accelerometer and gyroscope, estimates its tilt
through a complementary filter, and corrects its
position using a PID controller.

The project also incorporates controlled forward motion
through a gradually changing reference angle and explores
IR-based line following as an additional extension.

## Project Objectives

- Maintain the robot in an upright position.
- Implement real-time feedback control.
- Estimate inclination using IMU sensor fusion.
- Control motor speed and direction through PWM.
- Implement timer-driven periodic control.
- Introduce controlled forward motion while balancing.
- Interface and test IR sensors for line following.

## Hardware Components

| Component | Purpose |
|---|---|
| STM32F3DISCOVERY | Main microcontroller |
| LSM303DLHC | Accelerometer |
| L3GD20 | Gyroscope |
| Two DC motors | Robot movement |
| Motor driver | Motor speed and direction control |
| QTR IR sensor array | Line detection |
| 11 V external supply | Motor power supply |
| ST-LINK | Programming and debugging |

## System Architecture

```mermaid
flowchart TD
    A[Accelerometer] --> C[Complementary Filter]
    B[Gyroscope] --> C
    C --> D[Estimated Pitch Angle]
    R[Reference Angle] --> E[Angle Error]
    D --> E
    E --> F[PID Controller]
    F --> G[Safety and Output Limiting]
    G --> H[PWM and Direction Control]
    H --> I[Motor Driver]
    I --> J[DC Motors]
    J --> K[Robot Motion]
    K --> A
    K --> B
    T[TIM2 - 100 Hz] -. Control Timing .-> C
    H --> P[TIM4 - 1 kHz PWM]

    subgraph LFR[Line Following Extension]
        L[IR Sensor Array] --> M[Digital GPIO Inputs]
        M --> N[Weighted Line Error]
    end
```

## Working Principle

### 1. Sensor Acquisition

The accelerometer measures acceleration along the
three spatial axes, while the gyroscope measures
angular velocity.

The accelerometer is interfaced through I2C, and
the gyroscope communicates through SPI.

### 2. Angle Estimation

The accelerometer provides an absolute inclination
estimate but is sensitive to vibrations and motion.

The gyroscope provides smooth angular velocity
measurements but accumulates drift over time.

A complementary filter combines both measurements:

    angle = alpha * (previous_angle + gyro_rate * dt)
            + (1 - alpha) * accelerometer_angle

The filter combines the short-term response of the
gyroscope with the long-term reference provided by
the accelerometer.

### 3. PID Controller

The estimated angle is compared with the desired
reference angle to calculate the error.

    error = target_angle - estimated_angle

The PID controller determines the corrective motor
response:

    u = Kp * error
        + Ki * integral(error)
        + Kd * derivative(error)

- Proportional control provides immediate correction.
- Integral control compensates for persistent error.
- Derivative control reduces oscillations and improves
  damping.

The controller output determines the motor speed
and direction.

### 4. Motor Control

PWM signals regulate the motor drive, while GPIO
signals determine the direction of rotation.

When the robot tilts, the motors move its wheels
in the corrective direction to bring the base
underneath its centre of mass.

### 5. Controlled Forward Motion

Forward movement is introduced by gradually
changing the reference angle rather than suddenly
applying a large motor command.

This allows the robot to lean forward while
maintaining feedback-based balance.

### 6. Safety Mechanism

A safety angle prevents uncontrolled motor operation
when the robot falls beyond its permitted inclination.

## Timer and Peripheral Configuration

| Peripheral | Function |
|---|---|
| TIM2 | Periodic control loop |
| TIM4 | Motor PWM generation |
| I2C1 | Accelerometer communication |
| SPI1 | Gyroscope communication |
| GPIO | Motor direction and IR sensor inputs |

The control loop operates periodically at 100 Hz,
corresponding to a sampling interval of 10 ms.

Motor PWM generation is handled independently
by the hardware timer.

## Calibration

Initial calibration is performed before normal
robot operation.

- Gyroscope bias is estimated while the robot
  remains stationary.
- The initial accelerometer angle is measured
  to establish the upright reference.
- The calibrated measurements are used for
  subsequent angle estimation and feedback control.

## Line Following Extension

Four digital IR sensor channels are used to
detect differences between black and white surfaces.

Different sensor combinations provide information
about the position of the line relative to the robot.

The IR sensor interface was developed and tested
separately as an extension to the balancing system.

## Project Structure

    Lab11/
    |
    |-- Core/
    |   |-- Inc/          Header files
    |   |-- Src/          Source files
    |
    |-- Drivers/          STM32 HAL and CMSIS drivers
    |-- Middlewares/      USB device libraries
    |-- USB_DEVICE/       USB communication files
    |-- cmake/            Build configuration
    |-- CMakeLists.txt
    |-- CMakePresets.json
    |-- Lab11.ioc
    |-- plot_angles.py
    |-- README.md

## Code Organization

The project follows a modular structure to separate
sensor acquisition, control algorithms and hardware
interfacing.

| Module | Description |
|---|---|
| main.c / main.h | Peripheral initialization and program execution |
| accelerometer.c / .h | Accelerometer interfacing and measurements |
| gyroscope.c / .h | Gyroscope interfacing and calibration |
| angle_estimation.c / .h | Complementary filter and tilt estimation |
| pid.c / .h | PID control algorithm |
| motor.c / .h | PWM and motor direction control |
| robot.c / .h | Overall robot operation and safety logic |
| qtr.c / .h | IR sensor interfacing |
| stm32f3xx_it.c | Interrupt handling |
| plot_angles.py | Sensor and angle data visualization |

## Testing and Debugging

The system was developed and tested incrementally
before integrating the complete feedback loop.

### Sensor Testing

- Verified accelerometer and gyroscope readings.
- Checked stationary sensor offsets.
- Observed sensor response during manual tilting.
- Examined estimated angle and reference angle.

### Motor Testing

- Tested motor rotation independently.
- Verified motor direction and corrective response.
- Checked PWM response at different control outputs.
- Investigated motor jerking and oscillations.

### Timer Testing

- Verified periodic control-loop execution.
- Examined timer configuration and interrupt behaviour.
- Used debugger variables to monitor control updates.

### PID Tuning

Controller gains were adjusted experimentally
to improve stability, reduce oscillations and
obtain a smoother corrective response.

### IR Sensor Testing

- Checked sensor supply voltage and connections.
- Tested individual sensor outputs.
- Observed digital output combinations for different
  black and white surface positions.

## Challenges Encountered

| Challenge | Approach |
|---|---|
| Sensor noise and drift | Complementary filtering and calibration |
| Motor jerking | Controller tuning and motor response testing |
| Incorrect corrective direction | Feedback sign and motor direction verification |
| Oscillations around upright position | Experimental PID tuning |
| Incorrect IR readings | Supply voltage and connection testing |
| Code maintainability | Modular source and header files |

## Development Environment

- STM32CubeMX
- Visual Studio Code
- STM32 HAL and CMSIS
- C programming language
- CMake
- ARM embedded toolchain
- Python for data visualization
- Git and GitHub for version control

## Building and Running

1. Clone the repository and select the final-demo branch.
2. Open the Lab11 directory in Visual Studio Code.
3. Configure the project using the provided CMake files
   and STM32 development toolchain.
4. Build the firmware.
5. Connect the STM32F3DISCOVERY board using ST-LINK.
6. Flash the firmware onto the microcontroller.
7. Keep the robot stationary during initial calibration.
8. Enable operation and observe the balancing response.

## Repository Maintenance

Automatically generated files, Python virtual
environments, compiled outputs and IDE database files
are excluded from version control using .gitignore.

The repository retains the source code, required
libraries and build configurations necessary for
project development.

## Learning Outcomes

- Embedded C programming
- Real-time timer-based control
- Interrupt handling
- I2C and SPI communication
- IMU sensor fusion
- PID feedback control
- PWM generation
- Motor interfacing
- Hardware and software debugging
- Modular firmware development
- Git version control

## Conclusion

This project integrates embedded systems, sensor
interfacing and feedback control to address the
dynamic problem of balancing a two-wheeled robot.

Through incremental hardware testing, sensor
calibration, controller tuning and debugging,
the project demonstrates the practical application
of microcontroller-based real-time control.