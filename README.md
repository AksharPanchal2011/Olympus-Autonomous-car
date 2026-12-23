# Olympus: Autonomous Car

A small self-driving car built by **Team Olympus** for the Proof of Concept (PoC) round of **Robofest 6.0**.

It drives a model road using one wide-angle camera, an IMU and two ultrasonic sensors. All the decisions are made on board by a Raspberry Pi, using classic computer vision with no neural network and no cloud.

![CAD model of the Olympus car: body shell above the base plate](docs/images/car-cad.png)

*The CAD model of our 3D-printed car: body shell and base plate.*

<!-- Add a photo of the real car and the demo video here -->

| | |
|---|---|
| **Event** | Robofest 6.0, PoC round |
| **Result** | Awaited |
| **Size** | About 20 × 18 cm |
| **Brain** | Raspberry Pi 5, 4 GB (vision and decisions) + ESP32 (motors, servo, IMU) |
| **Body** | 3D printed in PLA |
| **Power** | 3 × 18650 cells |
| **Code** | Python and Arduino C++ |

## What it is built to do

| Feature | How |
|---|---|
| Lane following | Finds the two black tapes on a white floor and steers along the centre between them |
| Curves | Looks ahead along the lane and slows down as the steering increases |
| 90° turns | Stops, turns the camera left and right to find the road, then pivots with the IMU measuring the angle |
| Moving obstacles | Stops and waits for them to clear the road |
| Static obstacles | Overtakes, then returns to its lane |
| Traffic lights | Stops on red, slows on yellow, goes on green |
| Signs | Waits at STOP signs and slows down in school zones |
| Emergency vehicle | Gives way to a flashing red and blue light |
| Zebra crossing | Recognises the stripes so it doesn't mistake them for lane lines |
| Roundabout and junction | Follows a planned route, using the IMU when the lines are out of view |
| Finish line | Recognises the end of the lap and stops |

## How it fits together

```mermaid
flowchart LR
    CAM[Camera Module 3 Wide] --> PI
    US[2x ultrasonic sensors] --> PI
    PI[Raspberry Pi 5<br/>vision and decisions] <-->|USB serial| ESP[ESP32<br/>real-time control]
    IMU[BNO055 IMU] --> ESP
    ESP --> DRV[MDD3A motor driver] --> MOT[Left and right BO motors]
    ESP --> SERVO[Camera servo]
```

The Pi does the thinking. The ESP32 handles the jobs that need steady timing. If the ESP32 hears no motor command for half a second, it stops the car by itself.

## Results

We tested the full program in a simulator that runs the real robot code against a virtual track, camera and sensors. These figures are from the **simulator**, comparing our first overtaking code with the final version:

| 8 runs each | First version | Final version |
|---|---|---|
| Track with an obstacle | 2 finished, 54 collisions | **8 finished, 0 collisions** |
| Track without an obstacle | 1 finished, 23 collisions | **8 finished, 0 collisions** |

In 2 of the 8 runs in each set, the car still missed the red light at the junction. [Our journey](docs/journey.md) explains why, and what we plan to do about it.

## Quick start

```bash
git clone https://github.com/AksharPanchal2011/Olympus-Autonomous-car.git
cd Olympus-Autonomous-car

# 1. Flash the ESP32
arduino-cli compile --upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32 firmware/olympus_esp32

# 2. Check every part, with the wheels off the ground
python3 pi/olympus_test_panel.py

# 3. Drive
python3 pi/olympus_full.py
```

Press **SPACE** to switch autopilot on or off, **W A S D** to drive by hand, and **ESC** to quit. The libraries you need and all the controls are in the [setup guide](docs/setup.md).

## What's in this repo

```
pi/
  olympus_full.py         Full autopilot
  olympus_lane.py         Lane following and 90° turns only, good for first tests
  olympus_test_panel.py   Tests motors, servo, IMU and ultrasonics one at a time
firmware/
  olympus_esp32/          ESP32 program
cad/
  base_plate.stl          Base the parts are mounted on
  body_shell.stl          Outer body
docs/
  hardware.md             Parts, wiring, pin numbers and 3D printing
  setup.md                Installing, running and controls
  how-it-works.md         How the autopilot sees and decides
  tuning.md               What to measure and adjust
  journey.md              Problems we hit, and what's next
```

## Team Olympus

- Akshar Panchal
- Dhrishat Shah
- Aaron Gondaliya
- Vedan Maheshwari

## Licence

[MIT](LICENSE). You are free to use and change this project as long as you keep the credit.
