#!/usr/bin/env python3
# OLYMPUS LANE: lane following (curves + 90 deg turns with the IMU). Nothing else.
#
# SPACE = AUTO on / off      W A S D = manual drive (also overrides AUTO)
# Q / E = speed down / up    M = view: camera / lane mask      ESC = quit
#
# 90 deg turn: end of the lane seen ahead -> drive up to it -> STOP -> pivot 90 deg toward the
#              side where the lane goes on (IMU measures the turn) -> follow the new lane.
import time
import threading
import glob
import cv2
import numpy as np
import pygame
import serial
from picamera2 import Picamera2

# ======================= SETTINGS =======================
# --- camera ---
W, H        = 640, 360
SENSOR_MODE = (2304, 1296)    # full wide view of Camera Module 3 Wide (binned, low power)
CAM_FPS     = 20              # camera frames per second (lower = less power and heat)
MIRROR      = False           # set True if it steers AWAY from the lane
START_VIEW  = 1               # 0 = camera, 1 = lane mask (M switches)

# --- lane detection ---
ROI_TOP     = 0.2             # look at the bottom 80% of the frame
BLOCK       = 51              # adaptive threshold block size (odd, > 2x line width)
C           = 25              # higher = stricter, less noise
DARK_FRAC   = 0.65            # a line pixel must be darker than 65% of the white floor around it
TAPE_MAX    = 25              # px; dark patches wider than this are not tape (shadows, objects)
STEP        = 6
BAND        = 4
MIN_COVER   = 0.5
ON_FRAMES   = 2
OFF_FRAMES  = 5
LOOK        = 0.35            # steer toward this point along the path (0 near .. 1 far)
KN          = 0.4             # also steer to keep the car centred right now
MAX_JUMP    = 40              # px; the lane centre can't jump further than this between frames
WIDTH_TOL   = (0.6, 1.5)      # a line pair only counts as OUR lane if its width is in this range

# --- driving (curves) ---
SPEED       = 0.4             # base speed (Q/E live) - slow
KP          = 0.9             # steer toward the look-ahead point
KH          = 0.5             # steer from how the path bends further ahead
KD          = 0.25            # damping: stops left-right wobble
STEER_MAX   = 1.0             # 1.0 = inner wheel stops at most
STEER_SMOOTH = 0.5            # 0 = raw .. 0.8 = very smooth
CURVE_SLOW  = 0.5             # slow down up to 50% in curves
MIN_DRIVE   = 0.35            # outer wheel never gets less than this (below it the motors stall)
RAMP        = 0.08            # max wheel power change per frame (soft start / stop)
MOTORS_REVERSED = False       # set True if pressing W makes it drive BACKWARD

# --- 90 deg turns (IMU) ---
CORNER_VIS    = 0.7           # path blocked within the nearest 70% of the view = turn ahead
CORNER_STRAIGHT = 0.35        # only a 90 deg turn if the car is driving fairly straight
CORNER_FRAMES = 4             # must be seen this many frames in a row
CORNER_FLAT   = 0.35          # end line runs ACROSS the picture (flat) = 90 deg turn; steeper = curve
APPROACH_SPEED = 0.85         # x speed while driving up to the turn
STOP_ROW      = 0.8           # stop when the end line reaches this height of the frame (1 = bottom)
APPROACH_MAX  = 6.0           # s, max time driving up to the turn
TURN_SPEED    = 0.4           # pivot power (raise if it doesn't turn on the spot)
TURN_ANGLE    = 90            # deg to pivot at a 90 deg turn
IMU_SIGN      = 1             # set -1 if the IMU heading goes DOWN when the car turns RIGHT
IMU_TOL       = 3             # deg; turn done this close to the target
IMU_SLOW_DEG  = 25            # deg before the target: pivot slower so it doesn't overshoot
IMU_SLOW      = 0.75          # x TURN_SPEED for the last IMU_SLOW_DEG degrees
TURN90_TIME   = 1.0           # s to pivot 90 deg (only used if the IMU stops sending)
TURN_MAX      = 4.0           # s, give up the turn after this long
SEARCH_TIME   = 2.0           # s, lane lost: keep turning the last way, then stop
COAST_TIME    = 2.0           # s, lines gone while driving straight: keep going straight this long
COAST_STEER   = 0.3           # only coast if the car was driving fairly straight

# --- servo (camera mount) ---
SERVO_CENTRE = 90             # ESP32 servo angle that points the camera straight ahead

# ========================================================


class LaneScanner:
    """Scans rows from the bottom up, from the lane centre outward to the nearest
    line on each side. Only line pairs with the right lane width count, so lines
    OUTSIDE the black tapes (other lanes, the edge of the board) are ignored."""

    def __init__(self):
        self.block, self.C = BLOCK, C
        self.lane_w, self.h = {}, None
        self.c0 = W // 2
        self.ok, self.hits, self.miss = False, 0, 0
        self.learned = 0                            # good frames used to learn the lane width
        self.learn = True                           # off while the camera looks sideways
        self.keep = 0                               # route plan: -1 keep left line, +1 right, 0 nearest

    def reset(self):
        self.c0 = W // 2
        self.ok, self.hits, self.miss = False, 0, 0

    def threshold(self, gray):
        # 1) darker than its surroundings (adaptive)
        mask = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_MEAN_C,
                                     cv2.THRESH_BINARY_INV, self.block, self.C)
        # 2) AND really dark compared with the white floor nearby (black tape, not a shadow)
        floor = cv2.dilate(gray, np.ones((1, 61), np.uint8))           # brightest nearby = floor
        floor = cv2.blur(floor, (31, 31)).astype(np.float32)
        mask[gray.astype(np.float32) > DARK_FRAC * floor] = 0
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        # 3) remove big dark patches (not thin tape): floor outside the board, shadows, objects
        big = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((TAPE_MAX, TAPE_MAX), np.uint8))
        if big.any():
            mask[cv2.dilate(big, np.ones((5, 5), np.uint8)) > 0] = 0
        return mask

    def erase_crossings(self, mask):
        """Lines that run ACROSS the lane (start / stop / finish lines) while the two lane
        lines carry on beyond them are removed from the mask, so they can't pull the steering
        or look like the end of the lane. A real lane end (90 deg turn) is kept.
        Returns the row of the nearest such line (or None)."""
        if self.h is None:
            return None
        segs = cv2.HoughLinesP(mask, 1, np.pi / 180, 60, minLineLength=int(0.25 * W), maxLineGap=15)
        if segs is None:
            return None
        nearest = None
        h = mask.shape[0]
        for x1, y1, x2, y2 in segs.reshape(-1, 4):
            dx, dy = x2 - x1, y2 - y1
            if abs(dy) > 0.45 * abs(dx):                # not across the picture
                continue
            ytop, ybot = min(y1, y2) - 6, max(y1, y2) + 6
            c = int(np.clip((x1 + x2) / 2, 1, W - 2))

            def pair(yy):                               # lane lines left / right of c at row yy
                if yy - BAND < 0 or yy > h:
                    return None
                band = np.count_nonzero(mask[yy - BAND:yy], axis=0) >= BAND // 2
                if band[c]:
                    return None
                li, ri = np.flatnonzero(band[:c]), np.flatnonzero(band[c:])
                if li.size and ri.size and 0.5 < (c + ri[0] - li[-1]) / self.width_at(yy) < 1.7:
                    return li[-1], c + ri[0]
                return None
            above = [p for p in (pair(yy) for yy in range(ytop - 8, max(BAND + 1, ytop - 70), -8)) if p]
            below = [p for p in (pair(yy) for yy in range(ybot + 8, min(h, ybot + 60), 8)) if p]
            if len(above) < 3:
                continue
            # the line must cover the lane from one lane line to the other
            ref = below[0] if below else above[0]
            xs = np.arange(int(ref[0]) + 4, int(ref[1]) - 4)
            if xs.size < 10:
                continue
            ys = np.clip(np.round(y1 + (xs - x1) * (dy / dx if dx else 0)).astype(int), 0, h - 1)
            ys2 = np.clip(ys - 3, 0, h - 1)
            cover = np.mean((mask[ys, xs] > 0) | (mask[ys2, np.clip(xs, 0, W - 1)] > 0))
            # and the lane lines beyond it are where the lane lines before it are
            same = not below or (abs(above[0][0] - below[0][0]) < 0.35 * self.width_at(ytop) and
                                 abs(above[0][1] - below[0][1]) < 0.35 * self.width_at(ytop))
            if cover > 0.7 and same:
                cv2.line(mask, (int(x1), int(y1)), (int(x2), int(y2)), 0, 34)
                yb = max(y1, y2)
                nearest = yb if nearest is None else max(nearest, yb)
        if nearest is not None:                         # clean leftovers of the erased line
            mask[:] = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        return nearest

    def width_at(self, y):
        return self.lane_w.get(y, W * (0.35 + 0.45 * y / self.h))

    def scan(self, gray):
        y0 = int(H * ROI_TOP)
        mask = self.threshold(cv2.GaussianBlur(gray[y0:], (5, 5), 0))
        h = mask.shape[0]
        crossing_y = self.erase_crossings(mask)
        if h != self.h:
            self.lane_w, self.h, self.learned = {}, h, 0
        lo, hi = WIDTH_TOL if self.learned >= 10 else (0.35, 2.2)   # loose until width is learned

        rows = list(range(h, BAND, -STEP))
        band0 = np.count_nonzero(mask[h - BAND:h], axis=0) >= BAND // 2
        c = int(self.c0)
        if band0[c]:                                # start column is on a tape: step off it,
            step = 1 if c < W // 2 else -1          # toward the middle of the picture
            while 0 < c < W - 1 and band0[c]:
                c += step
        pts, edges, seenL, seenR, found, blocked, good = [], [], [], [], 0, False, 0

        # zebra crossing: several stripes INSIDE the lane (stripes along the road -> 3+ pieces
        # in one row; bars across the road -> rows that are dark right across, again and again)
        zebra_rows, cover = 0, []
        for y in rows[2:]:
            band = np.count_nonzero(mask[y - BAND:y], axis=0) >= BAND // 2
            half = 0.4 * self.width_at(y)
            a_, b_ = int(max(0, c - half)), int(min(W, c + half))
            seg = band[a_:b_].astype(np.int8)
            if seg.size < 4:
                continue
            pieces = int(np.count_nonzero(np.diff(seg) == 1) + seg[0])
            if pieces >= 3:
                zebra_rows += 1
            cover.append(seg.mean() > 0.6)
        flips = sum(1 for i_ in range(1, len(cover)) if cover[i_] != cover[i_ - 1])
        zebra = zebra_rows >= 4 or (sum(cover) >= 2 and flips >= 4)

        for i, y in enumerate(rows):
            band = np.count_nonzero(mask[y - BAND:y], axis=0) >= BAND // 2
            if band[c] and i >= 3 and not zebra:    # ignore noise right in front of the bot
                blocked = True
                break
            li = np.flatnonzero(band[:c])
            ri = np.flatnonzero(band[c:])
            l = li[-1] if li.size else None
            r = c + ri[0] if ri.size else None
            if self.keep < 0:                         # route plan: follow ONLY the left line
                r = None
            elif self.keep > 0:                       # route plan: follow ONLY the right line
                l = None
            if l is not None and r is not None:
                ratio = (r - l) / self.width_at(y)
                if not lo < ratio < hi:             # not our lane: keep only one line
                    if ratio >= hi and self.keep:       # road splits: route plan says which side
                        if self.keep < 0:
                            r = None
                        else:
                            l = None
                    elif c - l < r - c:
                        r = None
                    else:
                        l = None
            if l is not None and r is not None:
                w = r - l
                if self.learn and (0.6 < w / self.width_at(y) < 1.5 or self.learned < 10):
                    self.lane_w[y] = 0.9 * self.width_at(y) + 0.1 * w
                good += 1
                c_new = (l + r) / 2
            elif l is not None:
                c_new = l + self.width_at(y) / 2
            elif r is not None:
                c_new = r - self.width_at(y) / 2
            else:
                c_new = c
            if l is not None or r is not None:
                found += 1
            c = int(np.clip(c_new if i == 0 else 0.5 * c + 0.5 * c_new, 1, W - 2))
            pts.append((y, c))
            if l is not None and r is not None:
                edges.append((y, l, r))
            seenL.append(l is not None)
            seenR.append(r is not None)
        if good >= 3 and self.learn:
            self.learned += 1

        # how steep is the line that blocks the path? (flat = 90 deg turn end, diagonal = curve)
        block_slope = 9.9
        if blocked and pts:
            yb, cb = y, c
            ys, xs = [], []
            for dx in range(-120, 121, 20):
                x_ = cb + dx
                if 0 <= x_ < W:
                    col = np.flatnonzero(mask[max(0, yb - 60):min(h, yb + 20), x_])
                    if col.size:
                        ys.append(max(0, yb - 60) + col.mean()); xs.append(x_)
            if len(xs) >= 4:
                block_slope = abs(np.polyfit(xs, ys, 1)[0])
        # smooth, precise lane centre: fit a gentle curve through the rows where both lines are seen
        if len(edges) >= 6:
            ey = np.array([e[0] for e in edges], np.float32)
            ec = np.array([(e[1] + e[2]) / 2 for e in edges], np.float32)
            fit = np.polyfit(ey, ec, 2 if len(edges) >= 10 else 1)
            ymin = ey.min()
            pts = [(y_, int(np.clip(np.polyval(fit, y_), 1, W - 2))) if y_ >= ymin else (y_, c_)
                   for y_, c_ in pts]
        vis = len(pts) / len(rows)
        cover_ok = found >= 3 and found / max(1, len(pts)) >= MIN_COVER
        # to FIND the lane we need real line pairs; to KEEP it, seeing the lines is enough
        raw_ok = cover_ok and (good >= 3 or self.ok or self.keep != 0)   # route plan: one line is enough
        if raw_ok:
            self.hits, self.miss = self.hits + 1, 0
            if self.hits >= ON_FRAMES:
                self.ok = True
        else:
            self.hits, self.miss = 0, self.miss + 1
            if self.miss >= OFF_FRAMES:
                self.ok = False

        open_side = 0
        if blocked and pts:
            nL, nR = sum(seenL[-6:]), sum(seenR[-6:])
            if nL < nR:
                open_side = -1
            elif nR < nL:
                open_side = 1
            else:
                open_side = int(np.sign(pts[-1][1] - W // 2))

        err = heading = 0.0
        if pts:
            self.c0 = int(np.clip(pts[0][1], self.c0 - MAX_JUMP, self.c0 + MAX_JUMP))  # no sudden jumps
            near = (pts[0][1] - W / 2) / (W / 2)
            look = (pts[int((len(pts) - 1) * LOOK)][1] - W / 2) / (W / 2)
            far = (pts[-1][1] - W / 2) / (W / 2)
            err, heading = look, far - near
        both = len(edges) / len(rows)
        half = rows[len(rows) // 2]
        both_near = sum(1 for y, _, _ in edges if y >= half) / max(1, len(rows) // 2)
        return dict(ok=self.ok, raw_ok=raw_ok, crossing_y=crossing_y, both=both, block_slope=block_slope, zebra=zebra, both_near=both_near, found_any=found >= 3,
                    pts=pts, edges=edges, vis=vis, near=near if pts else 0.0,
                    blocked=blocked, open=open_side, err=err, heading=heading, mask=mask, y0=y0)


class Autopilot:
    def __init__(self):
        self.state, self.t0 = "FOLLOW", time.time()
        self.steer, self.prev_err, self.cblk = 0.0, 0.0, 0
        self.last_turn, self.turn = 1, 1

    def go(self, state):
        if state != self.state:
            print(f"[{time.strftime('%H:%M:%S')}] {self.state} -> {state}")
        self.state, self.t0 = state, time.time()
        self.yaw0 = esp.imu_yaw()                     # heading when this state began

    # ---------- lane following (straights + curves) ----------
    def follow_cmd(self, lane, speed):
        err = lane["err"]
        raw = KP * err + KH * lane["heading"] + KD * (err - self.prev_err) + KN * lane["near"]
        self.prev_err = err
        raw = max(-STEER_MAX, min(STEER_MAX, raw))
        self.steer = STEER_SMOOTH * self.steer + (1 - STEER_SMOOTH) * raw
        if abs(self.steer) > 0.1:
            self.last_turn = 1 if self.steer > 0 else -1
        spd = speed * (1 - CURVE_SLOW * min(1.0, abs(self.steer)))
        l, r = spd * (1 + self.steer), spd * (1 - self.steer)
        top = max(l, r)
        if 0 < top < MIN_DRIVE:                       # too weak to move: scale both up, keep the ratio
            l, r = l * MIN_DRIVE / top, r * MIN_DRIVE / top
        return l, r

    # ---------- main decision, every frame ----------
    def update(self, lane, speed):
        dt = time.time() - self.t0
        st = self.state

        # ---- 90 deg turn: drive up to the end of the lane ----
        if st == "APPROACH":
            line_row = lane["y0"] + lane["pts"][-1][0] if lane["pts"] else H
            if not lane["ok"] or (lane["blocked"] and line_row >= STOP_ROW * H) or dt > APPROACH_MAX:
                print(f"    at the turn - pivot {'RIGHT' if self.turn > 0 else 'LEFT'} {TURN_ANGLE} deg")
                self.go("TURN")
                return 0, 0, "STOP AT TURN"
            v = max(MIN_DRIVE, speed * APPROACH_SPEED)
            return v, v, "TURN AHEAD - APPROACH"

        # ---- 90 deg turn: pivot on the spot, the IMU measures the angle ----
        if st == "TURN":
            y = esp.imu_yaw()
            if y is not None and self.yaw0 is not None:
                left_deg = TURN_ANGLE - (y - self.yaw0) * self.turn          # degrees still to turn
                if left_deg > IMU_TOL and dt < TURN_MAX:
                    T = TURN_SPEED * (IMU_SLOW if left_deg < IMU_SLOW_DEG else 1.0) * self.turn
                    return T, -T, f"IMU TURN {'RIGHT' if self.turn > 0 else 'LEFT'} {TURN_ANGLE - left_deg:.0f}/{TURN_ANGLE}"
            elif dt < TURN90_TIME * TURN_ANGLE / 90:                         # no IMU: timed turn
                T = TURN_SPEED * self.turn
                return T, -T, "TIMED TURN (NO IMU)"
            self.steer, self.prev_err = 0.0, 0.0
            scanner.reset()
            if lane["ok"]:
                self.go("FOLLOW")
                return 0, 0, "TURN DONE"
            self.last_turn = self.turn
            self.go("SEARCH")
            return 0, 0, "SEARCH"

        # ---- lane lost: keep turning the last way, then stop ----
        if st in ("SEARCH", "STOPPED"):
            if lane["ok"]:
                self.steer = 0.0
                self.go("FOLLOW")
            elif st == "SEARCH" and dt < SEARCH_TIME:
                T = TURN_SPEED * 0.9 * self.last_turn
                return T, -T, "SEARCH"
            else:
                self.state = "STOPPED"
                return 0, 0, "LANE LOST - STOPPED"

        # ---- lines gone for a moment while driving straight: carry on straight ----
        if st == "COAST":
            if lane["ok"]:
                self.go("FOLLOW")
            elif dt > COAST_TIME:
                self.go("SEARCH")
                return 0, 0, "SEARCH"
            else:
                v = max(MIN_DRIVE, speed * APPROACH_SPEED)
                return v, v, "LINES GONE - GOING STRAIGHT"

        # ---- follow the lane (straights and curves) ----
        if not lane["ok"]:
            if abs(self.steer) < COAST_STEER:
                self.go("COAST")
                v = max(MIN_DRIVE, speed * APPROACH_SPEED)
                return v, v, "LINES GONE - GOING STRAIGHT"
            self.go("SEARCH")
            return 0, 0, "SEARCH"
        corner = lane["blocked"] and lane["vis"] < CORNER_VIS and abs(self.steer) < CORNER_STRAIGHT \
            and lane["block_slope"] < CORNER_FLAT
        self.cblk = self.cblk + 1 if corner else 0
        if self.cblk >= CORNER_FRAMES:                # end of the lane ahead = 90 deg turn
            self.cblk = 0
            self.turn = lane["open"] if lane["open"] != 0 else self.last_turn   # side where the lane goes on
            print(f"[{time.strftime('%H:%M:%S')}] 90 deg turn ahead ({'RIGHT' if self.turn > 0 else 'LEFT'})")
            self.go("APPROACH")
            return 0, 0, "TURN AHEAD"
        l, r = self.follow_cmd(lane, speed)
        return l, r, "FOLLOW"


def ramp(cur, target):
    return cur + max(-RAMP, min(RAMP, target - cur))


# ---------------- hardware ----------------
# Motors, servo and BNO055 are on the ESP32 (USB serial).
class ESP32:
    def __init__(self):
        ports = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
        if not ports:
            raise SystemExit("ESP32 not found - check the USB cable")
        self.ser = serial.Serial(ports[0], 115200, timeout=0.1)
        time.sleep(2)                                 # ESP32 restarts when the port opens
        self.lock = threading.Lock()
        self.heading, self.yaw, self.imu_t = None, 0.0, 0.0
        threading.Thread(target=self._read, daemon=True).start()

    def send(self, text):
        with self.lock:
            try:
                self.ser.write((text + "\n").encode())
            except Exception as e:
                print("ESP32 write error:", e)

    def motors(self, l, r):                           # -1..1 each
        if MOTORS_REVERSED:
            l, r = -l, -r
        self.send(f"M {int(round(max(-1.0, min(1.0, l)) * 100))} {int(round(max(-1.0, min(1.0, r)) * 100))}")

    def _read(self):
        while True:
            try:
                line = self.ser.readline().decode(errors="ignore").strip()
            except Exception:
                time.sleep(0.1)
                continue
            if line.startswith("IMU,") and line != "IMU,NONE":
                try:
                    h = float(line.split(",")[1])
                except ValueError:
                    continue
                if self.heading is not None:          # add up the change (handles 359 -> 0)
                    self.yaw += (h - self.heading + 540) % 360 - 180
                self.heading, self.imu_t = h, time.time()

    def imu_yaw(self):
        """Degrees turned since start (right = +), or None if the IMU isn't sending."""
        if time.time() - self.imu_t > 0.3:
            return None
        return self.yaw * IMU_SIGN


esp = ESP32()
esp.send(f"S {SERVO_CENTRE}")                         # camera straight ahead
cam = Picamera2()
cam.configure(cam.create_preview_configuration(main={"size": (W, H), "format": "RGB888"},
                                               raw={"size": SENSOR_MODE}))
cam.start()
cam.set_controls({"ScalerCrop": cam.camera_properties["ScalerCropMaximum"],
                  "FrameDurationLimits": (int(1e6 / CAM_FPS), int(1e6 / CAM_FPS))})

scanner = LaneScanner()
pilot = Autopilot()

pygame.init()
screen = pygame.display.set_mode((W, H + 60))
pygame.display.set_caption("OLYMPUS LANE")
font = pygame.font.SysFont(None, 26)
clock = pygame.time.Clock()

speed, auto, view_mode = SPEED, False, START_VIEW
l_out = r_out = 0.0
running = True
try:
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                k = event.key
                if k == pygame.K_ESCAPE:
                    running = False
                elif k == pygame.K_SPACE:
                    auto = not auto
                    pilot.go("FOLLOW")
                elif k == pygame.K_e:
                    speed = min(1.0, speed + 0.05)
                elif k == pygame.K_q:
                    speed = max(0.15, speed - 0.05)
                elif k == pygame.K_m:
                    view_mode = (view_mode + 1) % 2

        frame = cam.capture_array()
        if MIRROR:
            frame = cv2.flip(frame, 1)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        lane = scanner.scan(gray)
        keys = pygame.key.get_pressed()
        throttle = keys[pygame.K_w] - keys[pygame.K_s]
        turn = keys[pygame.K_d] - keys[pygame.K_a]
        if throttle or turn or not auto:
            l_out = throttle * speed + turn * speed * 0.7
            r_out = throttle * speed - turn * speed * 0.7
            mode = "MANUAL" if not auto else "AUTO (override)"
        else:
            l, r, mode = pilot.update(lane, speed)
            if pilot.state in ("FOLLOW", "APPROACH", "COAST"):
                if (l_out < 0) != (r_out < 0):        # was spinning on the spot: don't carry it on
                    l_out = r_out = 0.0
                l_out, r_out = ramp(l_out, l), ramp(r_out, r)
            else:
                l_out, r_out = l, r
        esp.motors(l_out, r_out)

        # ---------------- display ----------------
        y0 = lane["y0"]
        if view_mode == 1:
            view = np.zeros((H, W, 3), np.uint8)
            view[y0:] = cv2.cvtColor(lane["mask"], cv2.COLOR_GRAY2BGR)
        else:
            view = frame.copy()
        for y, l_, r_ in lane["edges"]:                                  # the two tapes (blue dots)
            cv2.circle(view, (int(l_), y0 + y), 3, (255, 140, 0), -1)
            cv2.circle(view, (int(r_), y0 + y), 3, (255, 140, 0), -1)
        if len(lane["pts"]) > 1:                                          # lane centre (green line)
            cv2.polylines(view, [np.array([(int(c), y0 + y) for y, c in lane["pts"]], np.int32)],
                          False, (0, 255, 0), 3)
        if lane["blocked"] and lane["pts"]:                               # end of the lane ahead (red)
            y, c = lane["pts"][-1]
            cv2.circle(view, (c, y0 + y), 10, (0, 0, 255), 3)
        cv2.putText(view, mode, (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 3)

        rgb = cv2.cvtColor(view, cv2.COLOR_BGR2RGB)
        screen.fill((20, 20, 20))
        screen.blit(pygame.surfarray.make_surface(rgb.swapaxes(0, 1)), (0, 0))
        yaw_ = esp.imu_yaw()
        info = [f"lane: {'OK' if lane['ok'] else 'LOST'}  state: {pilot.state}  steer: {pilot.steer:+.2f}  "
                f"speed: {speed:.2f} (Q/E)  L {l_out:+.2f}  R {r_out:+.2f}",
                f"IMU {'OFF' if yaw_ is None else f'{yaw_:+.0f} deg'}   M view  SPACE auto  ESC quit"]
        for i, txt in enumerate(info):
            screen.blit(font.render(txt, True, (255, 255, 255)), (10, H + 8 + i * 26))
        pygame.display.flip()
        clock.tick(30)
finally:
    esp.motors(0, 0)
    cam.stop()
    pygame.quit()
