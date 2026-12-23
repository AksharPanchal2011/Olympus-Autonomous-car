# Hardware

## Parts

| Part | Job |
|---|---|
| Raspberry Pi | Runs the vision and the autopilot |
| ESP32 development board | Controls the motors and servo, and reads the IMU |
| Raspberry Pi Camera Module 3 Wide | The car's eyes: a view about 102° wide |
| Servo | Turns the camera left and right |
| BNO055 IMU | Measures how far the car has turned |
| 2 × HC-SR04 ultrasonic sensors | Measure the distance to obstacles in front |
| MDD3A dual motor driver | Powers the left and right motors |

The car is about 19.7 cm long and 18 cm wide. The two ultrasonic sensors sit in the front face, about 8.5 cm apart. The battery powers the servo directly.

## ESP32 pins

| Pin | Connects to |
|---|---|
| 25 | Motor driver, left side, input A |
| 26 | Motor driver, left side, input B |
| 14 | Motor driver, right side, input A |
| 27 | Motor driver, right side, input B |
| 18 | Servo signal |
| 21 | BNO055 SDA |
| 22 | BNO055 SCL |

The BNO055 also needs 3.3 V and GND. The program finds it at I²C address `0x28` or `0x29`.

## Raspberry Pi pins (BCM numbering)

| Sensor | Trigger | Echo |
|---|---|---|
| Left ultrasonic | 16 | 20 |
| Right ultrasonic | 24 | 26 |

The camera uses the Pi's camera connector, and the ESP32 uses a USB port.

## If you are building one

- **Protect the Pi's pins.** A standard HC-SR04 powered from 5 V sends a 5 V echo signal, but the Pi's pins only accept 3.3 V. Use a voltage divider or level shifter on each echo wire.
- **Join all the grounds.** The Pi, ESP32, motor driver and servo supply need a common GND.
- **Give the Pi a strong 5 V supply.** Running the camera and vision together takes a lot of power, and a weak supply can make the Pi switch off.
- **Motor power is limited in software.** The firmware caps it at 55% (`MAXD`).
