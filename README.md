<div align="center">

# OLYMPUS

**A self-driving car, designed and built by Team Olympus for Robofest Gujarat 6.0**

Akshar Panchal · Dhrishat Shah · Aaron Gondaliya · Vedan Maheshwari

<img src="media/driving.gif" alt="The Olympus car driving itself on a taped practice track" width="640">

*The real car, driving itself on our practice track. The hand is only carrying the battery for the Raspberry Pi.*

**[▶ Watch the 46-second showcase](media/olympus-showcase.mp4)**

</div>

---

Olympus is a 20 cm car that reads the road through a single camera. It finds its lane, looks out for traffic lights, signs and obstacles, and decides what to do next. Everything runs on the car itself, with no cloud and no pre-trained AI model.

We designed the body, 3D printed it, wired the electronics and built the software around it for the **Proof of Concept round**. The result is still to be announced.

## See it in action

<table>
<tr>
<td width="34%" align="center"><img src="media/traffic-light.gif" alt="The car waits at a red signal and drives off when it turns green" width="260"></td>
<td width="66%" align="center"><img src="media/simulation.gif" alt="Simulation of the Olympus car completing the competition mission" width="520"></td>
</tr>
<tr>
<td align="center"><b>Real car</b><br>Red means wait, green means go. We used a phone as the traffic light.</td>
<td align="center"><b>Simulation</b><br>The full mission we planned: signals, school zone, roundabout, obstacles and parking.</td>
</tr>
</table>

## The car

<table>
<tr>
<td width="50%"><img src="media/car.jpg" alt="The real Olympus car seen from behind"></td>
<td width="50%"><img src="docs/images/car-cad.png" alt="CAD model of the body shell above the base plate"></td>
</tr>
<tr>
<td align="center">What we built</td>
<td align="center">What we designed</td>
</tr>
</table>

| | |
|---|---|
| **Brain** | Raspberry Pi 5 (4 GB) |
| **Reflexes** | ESP32, which controls the motors and servo |
| **Eyes** | Camera Module 3 Wide on a servo, so it can look left and right |
| **Distance** | Two ultrasonic sensors in the front |
| **Balance and direction** | BNO055 IMU |
| **Movement** | BO motors, four wheels, MDD3A motor driver |
| **Power** | 3 × 18650 cells, plus a separate LiPo pack for the Raspberry Pi |
| **Body** | Our own design, 3D printed in PLA |

## What we designed it to do

- **Follow a lane** through straights, curves and 90° turns
- **Look before turning**, by pointing its camera left and right to find the road
- **Obey traffic lights and signs**, including STOP signs and school zones
- **Wait for moving obstacles** and **overtake ones that stay still**
- **Give way** to an emergency vehicle's flashing lights
- **Handle a roundabout, junction and zebra crossing**

## How it thinks

```mermaid
flowchart LR
    SEE[<b>See</b><br/>camera, ultrasonics, IMU] --> THINK[<b>Think</b><br/>Raspberry Pi 5 finds the lane,<br/>signals and obstacles]
    THINK --> ACT[<b>Act</b><br/>ESP32 drives the motors<br/>and turns the camera]
    ACT --> SEE
```

Many times a second, the car takes a picture, picks out the black lane tape, works out where it is on the road, and corrects its steering. The full explanation is in [How it works](docs/how-it-works.md).

## The hard part

**Overtaking.** Our first version followed a set of timed moves, and small errors kept adding up. In the simulator, it finished 2 of 8 runs and had 54 collisions. We changed it so the car constantly measures its own position on the road and corrects itself. The final version finished **all 8 runs with no collisions**.

**Losing a Raspberry Pi.** Our 8 GB Pi 5 broke during the project, so we moved everything to a 4 GB one, gave it its own LiPo battery and carried on.

Read [our journey](docs/journey.md) for what else went wrong, how we fixed it, and what's next.

## Look inside

| | |
|---|---|
| [`pi/`](pi) | The car's main program |
| [`firmware/`](firmware/olympus_esp32) | The ESP32 program |
| [`cad/`](cad) | 3D models of the body (GitHub lets you rotate them in your browser) |
| [`docs/`](docs) | How it works, our journey, wiring, setup and tuning |

---

<div align="center">

**Made by Team Olympus**

Akshar Panchal · Dhrishat Shah · Aaron Gondaliya · Vedan Maheshwari

We all worked on both the hardware and the software.

You're welcome to use our models and code. Please [keep our names on them](LICENSE).

</div>
