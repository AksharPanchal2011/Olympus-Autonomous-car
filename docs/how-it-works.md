# How it works

For every camera frame, the Pi finds the lane, checks for obstacles and signals, picks an action, and sends motor speeds to the ESP32. The camera runs at 20 frames per second and the picture is 640 × 360.

```mermaid
flowchart LR
    A[Camera frame] --> B[Find lane]
    A --> C[Find obstacles]
    A --> D[Find lights and signs]
    E[Ultrasonics] --> C
    B --> F[Autopilot]
    C --> F
    D --> F
    G[IMU heading] --> F
    F --> H[Motor and servo commands]
```

## Finding the lane

1. **Keep only the black tape.** A pixel must be darker than its surroundings and much darker than the white floor nearby. This rejects most shadows. Dark patches too wide to be tape are removed.
2. **Scan upwards from the bottom of the picture.** In each row, the program looks outwards from the lane centre for the nearest line on each side.
3. **Check the width.** The program learns how wide the lane should look. Pairs of lines with the wrong width are ignored, which stops the car following lines outside its lane.
4. **Fit a smooth curve** through the lane centre.

If only one line is visible, the learned width is used to estimate where the centre is.

## Steering

The steering adds four things together: where the lane is a little further ahead, how the lane bends beyond that, how far off-centre the car is now, and a damping term that reduces wobble. The result is smoothed, and the car slows by up to 50% in curves.

## 90° turns

A line running flat across the picture means the lane ends in a 90° turn. A diagonal line means it is just a curve.

1. Drive up to the end of the lane and stop.
2. Turn the camera left and right, and score how much lane is visible on each side.
3. Pivot towards the better side. The IMU measures the angle, and the camera swings back at the same rate so it keeps facing the new road.
4. Continue once the lane is straight ahead.

If the IMU stops responding, the car uses a timed turn instead.

## Obstacles

The ultrasonics measure distance straight ahead. The camera looks for objects on the lane or in the car's path, including ones near the edge that the ultrasonics miss.

```mermaid
flowchart TD
    A[Obstacle within 22 cm] --> B[Stop and watch for 1.5 s]
    B --> C{Is it moving?}
    C -->|Yes| D[Wait up to 8 s]
    D --> B
    C -->|No| E[Reverse to make room]
    E --> F[Move over by one lane width]
    F --> G[Drive past]
    G --> H[Move back into the lane]
```

During an overtake, the car keeps tracking its position relative to its own lane. The camera measures it from the lane tape, and the IMU and estimated distance fill the gaps. The car never aims more than 35° away from the road direction, so it can't spin round. It normally passes on the right, and on the left only when the obstacle is well over to the right.

## Lights and signs

The program looks for strong colours in the upper part of the picture.

| What it sees | Meaning | Action |
|---|---|---|
| Red spot | Red light | Stop until it is green or gone, for at most 25 s |
| Yellow spot | Yellow light | Slow down |
| Green spot | Green light | Go |
| Red with white inside | STOP sign | Stop for 3 s |
| Yellow with dark marks inside | School zone | Slow down for 8 s |
| Flashing red and blue | Emergency vehicle | Stop until it has gone |
| Magenta | Mission marker | Stop for 2 s and flash the screen |

## Following the route

At a roundabout or a side road the lane splits, so "stay between the lines" isn't enough. The program adds up how far the road has turned since the start, and uses that to know which part of the track it is on. A short route plan (`ROUTE_STEPS`) then says whether to follow the left or right line in each part. If that line is out of view on the roundabout, the car curves at a fixed rate using the IMU.

At the signal junction the car holds a straight heading with the IMU. Zebra stripes are recognised separately, and the car drives straight over them.

The route plan is written for the PoC track. A different track needs a new plan, or `USE_ROUTE = False`.

## Messages between the Pi and ESP32

Plain text over USB serial at 115200 baud, one message per line.

| Direction | Message | Meaning |
|---|---|---|
| Pi → ESP32 | `M left right` | Motor speeds, -100 to 100 |
| Pi → ESP32 | `S angle` | Servo angle, 0 to 180 |
| Pi → ESP32 | `P` | Connection check |
| ESP32 → Pi | `IMU,heading,...` | Heading, two tilt angles and four calibration values, sent every 25 ms |
| ESP32 → Pi | `IMU,NONE` | IMU not found |
| ESP32 → Pi | `SERVO,angle` | Servo command received |
| ESP32 → Pi | `PONG` | Reply to `P` |
| ESP32 → Pi | `READY,...` | Sent once at start-up, with the IMU status |
