#!/usr/bin/env python3
# OLYMPUS test panel: check motors, servo, IMU and ultrasonics one at a time.
import glob, threading, time, warnings
import pygame, serial
from gpiozero import DistanceSensor

warnings.filterwarnings("ignore")
US_PINS = {"US1": (20, 16), "US2": (26, 24)}   # name: (echo, trigger)
SEND_EVERY = 0.05

def find_port():
    ports = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    return ports[0] if ports else None

class ESP32Link:
    def __init__(self):
        self.ser = None; self.buf = ""; self.imu = None; self.servo_reply = None
        self.status = "ESP32 not found (check USB cable)"
        port = find_port()
        if port:
            try:
                self.ser = serial.Serial(port, 115200, timeout=0)
                time.sleep(2)
                self.status = f"ESP32 connected on {port}"
            except Exception as e:
                self.status = f"ESP32 error: {e}"
    def send(self, text):
        if self.ser:
            try: self.ser.write((text + "\n").encode())
            except Exception as e: self.status = f"ESP32 write error: {e}"
    def poll(self):
        if not self.ser: return
        try: data = self.ser.read(self.ser.in_waiting or 1).decode(errors="ignore")
        except Exception as e:
            self.status = f"ESP32 read error: {e}"; return
        self.buf += data
        while "\n" in self.buf:
            line, self.buf = self.buf.split("\n", 1)
            self.handle(line.strip())
    def handle(self, line):
        if line.startswith("IMU,"):
            p = line.split(",")
            if p[1] == "NONE": self.imu = "NONE"
            elif len(p) == 8:
                try: self.imu = [float(x) for x in p[1:4]] + [int(x) for x in p[4:]]
                except ValueError: pass
        elif line.startswith("SERVO,"):
            self.servo_reply = line.split(",")[1]
        elif line.startswith("READY"):
            self.status += "  |  " + line

class Ultrasonics:
    def __init__(self):
        self.value = {n: None for n in US_PINS}; self.when = {n: 0.0 for n in US_PINS}; self.error = {}
        for name, (echo, trig) in US_PINS.items():
            try:
                s = DistanceSensor(echo=echo, trigger=trig, max_distance=4)
                threading.Thread(target=self._loop, args=(name, s), daemon=True).start()
            except Exception as e:
                self.error[name] = str(e)
    def _loop(self, name, s):
        while True:
            self.value[name] = s.distance * 100; self.when[name] = time.time(); time.sleep(0.1)
    def text(self, name):
        if name in self.error: return f"ERROR: {self.error[name]}"
        if self.when[name] == 0: return "no reading yet - check wiring"
        if time.time() - self.when[name] > 1.5: return f"stopped responding (last {self.value[name]:.1f} cm)"
        return f"{self.value[name]:.1f} cm"

def main():
    pygame.init()
    screen = pygame.display.set_mode((720, 460))
    pygame.display.set_caption("OLYMPUS test panel")
    big = pygame.font.SysFont(None, 40); font = pygame.font.SysFont(None, 30)
    clock = pygame.time.Clock()
    esp = ESP32Link(); us = None
    mode = 1; speed = 60; servo_angle = 90; last_send = 0.0
    esp.send("S 90")
    names = {1: "MOTORS", 2: "SERVO", 3: "IMU (BNO055)", 4: "ULTRASONICS"}
    running = True
    while running:
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT: running = False
            elif ev.type == pygame.KEYDOWN:
                k = ev.key
                if k == pygame.K_ESCAPE: running = False
                elif k in (pygame.K_1, pygame.K_2, pygame.K_3, pygame.K_4):
                    esp.send("M 0 0"); mode = int(pygame.key.name(k))
                    if mode == 4 and us is None: us = Ultrasonics()
                elif mode == 1 and k in (pygame.K_EQUALS, pygame.K_PLUS, pygame.K_KP_PLUS): speed = min(100, speed + 10)
                elif mode == 1 and k in (pygame.K_MINUS, pygame.K_KP_MINUS): speed = max(20, speed - 10)
                elif mode == 2 and k == pygame.K_LEFT:
                    servo_angle = max(0, servo_angle - 10); esp.send(f"S {servo_angle}")
                elif mode == 2 and k == pygame.K_RIGHT:
                    servo_angle = min(180, servo_angle + 10); esp.send(f"S {servo_angle}")
                elif mode == 2 and k == pygame.K_c:
                    servo_angle = 90; esp.send("S 90")
        left = right = 0
        if mode == 1:
            keys = pygame.key.get_pressed()
            if keys[pygame.K_w]: left, right = speed, speed
            elif keys[pygame.K_s]: left, right = -speed, -speed
            elif keys[pygame.K_a]: left, right = -speed, speed
            elif keys[pygame.K_d]: left, right = speed, -speed
            elif keys[pygame.K_q]: left, right = speed, 0
            elif keys[pygame.K_e]: left, right = 0, speed
            if time.time() - last_send > SEND_EVERY:
                esp.send(f"M {left} {right}"); last_send = time.time()
        esp.poll()

        screen.fill((15, 15, 20)); y = 15
        def line(text, f=font, color=(230, 230, 230)):
            nonlocal y
            screen.blit(f.render(text, True, color), (20, y)); y += f.get_height() + 8
        line("1 Motors   2 Servo   3 IMU   4 Ultrasonics   ESC Quit", color=(200, 170, 60))
        line(esp.status, color=(120, 200, 120) if esp.ser else (230, 90, 90))
        y += 10
        line(f"TEST: {names[mode]}", big, (255, 210, 80))
        if mode == 1:
            line("Hold W fwd, S back, A turn left, D turn right")
            line("Hold Q = left side only, E = right side only")
            line("+ / - = speed"); line(f"Speed: {speed}%")
            line(f"Sending: left {left}, right {right}")
            line("Lift the wheels off the ground first!", color=(230, 90, 90))
        elif mode == 2:
            line("LEFT / RIGHT arrow = move 10 deg,  C = centre (90)")
            line(f"Angle sent: {servo_angle}"); line(f"ESP32 confirmed: {esp.servo_reply or '-'}")
        elif mode == 3:
            if esp.imu is None: line("Waiting for IMU data...")
            elif esp.imu == "NONE": line("BNO055 NOT FOUND - check SDA 21, SCL 22, 3V3, GND", color=(230, 90, 90))
            else:
                h, r, p, cs, cg, ca, cm = esp.imu
                line(f"Heading: {h:.1f}   Roll: {r:.1f}   Pitch: {p:.1f}")
                line(f"Calibration (0-3)  sys {cs}  gyro {cg}  accel {ca}")
                line("Turn the bot RIGHT by hand: heading should go UP.")
        elif mode == 4:
            for n in US_PINS: line(f"{n}: {us.text(n)}")
            line("Put your hand in front of one sensor at a time.")
        pygame.display.flip(); clock.tick(30)
    esp.send("M 0 0"); time.sleep(0.1); pygame.quit()

if __name__ == "__main__":
    main()
