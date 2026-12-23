# Tuning

All the settings are at the top of each Python file, with a comment beside each one.

## Measure these on your own car

These are for `olympus_full.py`.

| Setting | What to measure |
|---|---|
| `CAM_HEIGHT_M` | Height of the camera lens above the floor |
| `CAM_TILT_DEG` | How far the camera tilts down |
| `CAM_FWD_M` | How far the camera sits in front of the car's centre |
| `LANE_WIDTH_M` | Lane width, from tape centre to tape centre |
| `CAR_LENGTH`, `CAR_WIDTH` | Size of the car |
| `AVOID_MPS` | Real speed at `AVOID_SPEED`: drive for 2 seconds, then divide the distance in cm by 200 |

## Fixing common problems

| Problem | Try |
|---|---|
| Drives backwards | `MOTORS_REVERSED = True` |
| Steers away from the lane | `MIRROR = True` |
| IMU number goes down when turning right | `IMU_SIGN = -1` |
| Camera looks the wrong way (`olympus_full.py`) | `SERVO_SIGN = -1` |
| Wobbles from side to side | Lower `KP` or raise `KD` |
| Motors hum but the car doesn't move | Raise `MIN_DRIVE` |
| Doesn't pivot on the spot | Raise `TURN_SPEED` |
| Treats a curve as a 90° turn | Lower `CORNER_FLAT` |
| Misses a 90° turn | Raise `CORNER_FLAT` |
| Specks or shadows in the lane view | Raise `C` or lower `DARK_FRAC` |
| Reacts to coloured things around the room (`olympus_full.py`) | Raise `SIG_SAT` or `SIG_MIN_AREA` |
| Stops too close to obstacles (`olympus_full.py`) | Raise `STOP_CM` |

Change one setting at a time, and test at low speed first.
