# Our journey

## The hardest problem: overtaking an obstacle

**First attempt.** The car followed a fixed set of timed moves: turn out, drive past, turn back. Small errors added up. In the simulator it finished only 2 of 8 runs and had 54 collisions.

**Second attempt.** We tried following the lane with the target shifted to one side of the picture. Once the lane centre left the picture, the car mixed up the lines and swung from side to side.

**What worked.** The car now works out its position on the road in centimetres. It uses the camera's height and angle to convert lane tape in the picture into points on the floor, and combines that with the IMU. It then follows a smooth path out, past the obstacle and back, correcting itself on every frame.

With this and the fixes below, the final version did much better. These numbers are from our simulator, which runs the real robot code on a virtual track:

| 8 runs each | First version | Final version |
|---|---|---|
| Track with an obstacle | 2 finished, 54 collisions | **8 finished, 0 collisions** |
| Track without an obstacle | 1 finished, 23 collisions | **8 finished, 0 collisions** |

## Other problems we solved

| Problem | Fix |
|---|---|
| A pedestrian walking across the road looked "still" to the ultrasonics | Watch for sideways movement with the camera too |
| Obstacles near the edge of the lane were missed | Check the car's whole path with the camera |
| Zebra stripes looked like lane lines | Recognise the stripe pattern and drive straight over it |
| The road splits at the roundabout and emergency bay | Use a route plan based on how far the road has turned |
| Timed turns depend on the motors' exact speed | Measure the angle with the IMU |

## The Pi that didn't make it

Not every problem was in the code. Our 8 GB Raspberry Pi 5 broke, and we moved the project to a 4 GB one, powered by its own LiPo pack. The program works on a small 640 × 360 picture and doesn't use a neural network, so it doesn't need a lot of memory.

## What we learned

- **Check, don't assume.** Movements that correct themselves using sensors work far better than timed ones.
- **Combine sensors.** The camera, IMU and ultrasonics each miss things that another one catches.
- **Test in a simulator.** It let us repeat the same runs many times and compare versions fairly.
- **Split the work.** The Pi does the thinking and the ESP32 does the timing.

## What's next

- **Traffic lights at the junction.** The lamps sit at the very top edge of the camera's view, so the car can miss a red light. It did so in 2 of 8 simulator runs in each set. We plan to change the camera angle and improve the detection.
- **Better sign recognition.** Signs are recognised by colour, so other brightly coloured objects can confuse the car. A small trained model could help.
- **Wheel encoders.** Distance is currently estimated from time and motor power. Encoders would measure it directly.
- **Easier route planning.** The route is written for one track, and we'd like to make it simple to change.
