# Setup

## 1. Raspberry Pi

Use Raspberry Pi OS with a desktop, because the program opens a window.

```bash
sudo apt update
sudo apt install python3-picamera2 python3-opencv python3-numpy python3-pygame python3-serial python3-gpiozero
```

Check that the camera works:

```bash
rpicam-hello -t 5000
```

## 2. ESP32

Install [arduino-cli](https://arduino.github.io/arduino-cli/), then the ESP32 boards and libraries:

```bash
arduino-cli config init
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index
arduino-cli core install esp32:esp32
arduino-cli lib install "ESP32Servo" "Adafruit BNO055" "Adafruit Unified Sensor"
```

Then flash the board from the repo folder:

```bash
arduino-cli compile --upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32 firmware/olympus_esp32
```

If the port isn't found, run `ls /dev/ttyUSB* /dev/ttyACM*` and use the name it shows.

## 3. Test each part

**Lift the wheels off the ground first.**

```bash
python3 pi/olympus_test_panel.py
```

| Key | Test |
|---|---|
| 1 | Motors: hold W, A, S or D to drive, Q for left side only, E for right side only, + and - for speed |
| 2 | Servo: left and right arrows to move, C to centre |
| 3 | IMU: turn the car right by hand, and the heading should go up |
| 4 | Ultrasonics: put a hand in front of one sensor at a time |

## 4. Drive

Only one program can use the ESP32 at a time, so close the test panel first.

```bash
python3 pi/olympus_lane.py    # lane following and 90° turns only
python3 pi/olympus_full.py    # everything
```

Start with the wheels lifted. Press SPACE and check that they turn forwards. If they turn backwards, set `MOTORS_REVERSED = True` at the top of the file.

### Controls

| Key | Action |
|---|---|
| SPACE | Autopilot on or off |
| W A S D | Drive by hand (also overrides the autopilot) |
| Q / E | Slower / faster |
| M | Change the view |
| ESC | Quit |

These work only in `olympus_full.py`:

| Key | Action |
|---|---|
| Left / right / down arrow | Point the camera left / right / centre |
| [ / ] | Lane detection less / more strict |
| - / = | Smaller / bigger threshold block |
| L | Switch between black lines and white lines |

### What the screen shows

- **Green line:** the lane centre the car is following
- **Blue dots:** the two lane tapes
- **Red circle:** the end of the lane ahead
- **Red box:** an obstacle on the lane
- **Yellow boxes:** traffic lights and signs
