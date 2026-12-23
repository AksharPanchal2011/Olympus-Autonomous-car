# Hardware

## Parts

| Part | Job |
|---|---|
| Raspberry Pi 5 (4 GB) | Runs the vision and the autopilot |
| ESP32 development board | Controls the motors and servo, and reads the IMU |
| Raspberry Pi Camera Module 3 Wide | The car's eyes: a view about 102° wide |
| Servo | Turns the camera left and right |
| BNO055 IMU | Measures how far the car has turned |
| 2 × HC-SR04 ultrasonic sensors | Measure the distance to obstacles in front |
| MDD3A dual motor driver | Powers the left and right motors |
| BO motors | Drive the wheels |
| 3 × 18650 cells | Main battery: 11.1 V nominal and 12.6 V fully charged when connected in series |
| LiPo pack | Separate battery for the Raspberry Pi |
| 3D-printed PLA base plate and body shell | Chassis |

The car is about 19.7 cm long and 18 cm wide. The two ultrasonic sensors sit in the front face, about 8.5 cm apart. The servo runs from the battery supply, not from the Pi.

We started with an 8 GB Raspberry Pi 5, but it broke, so the car uses a 4 GB one, powered by its own LiPo pack.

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

## 3D-printed parts

| Base plate | Body shell |
|---|---|
| ![Base plate](images/base-plate.png) | ![Body shell](images/body-shell.png) |
| [`base_plate.stl`](../cad/base_plate.stl) | [`body_shell.stl`](../cad/body_shell.stl) |
| 195 × 172 × 10 mm | 197 × 175 × 100 mm |

Both are printed in PLA. The shell has a sloped opening at the front, two pairs of round holes for the front ultrasonic sensors, and four wheel arches. There is also a pair of sensor holes at the back, which the current code doesn't use.

**Scale the files to 1000% before printing.** They are drawn in centimetres, but most slicers assume millimetres, so they will open ten times too small.

## If you are building one

- **Protect the Pi's pins.** A standard HC-SR04 powered from 5 V sends a 5 V echo signal, but the Pi's pins only accept 3.3 V. Use a voltage divider or level shifter on each echo wire.
- **Join all the grounds.** The Pi, ESP32, motor driver and servo supply need a common GND.
- **Never connect the battery straight to the Pi or a small servo.** Three cells in series are far above 5 V, so use a voltage converter.
- **Give the Pi a strong 5 V supply.** Running the camera and vision together takes a lot of power, and a weak supply can make the Pi switch off.
- **Motor power is limited in software.** The firmware caps it at 55% (`MAXD`).
