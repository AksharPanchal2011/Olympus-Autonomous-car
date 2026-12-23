#!/usr/bin/env python3
# OLYMPUS: WASD manual + AUTO lane following + servo camera at 90 deg turns (turn measured by the IMU)
#          + obstacles (camera + ultrasonics): wait for moving ones, overtake static ones
#          + traffic lights, signs, zebra crossing, roundabout, junction and finish line
#
# SPACE  = AUTO on / off              W A S D = manual drive (also overrides AUTO)
# Q / E  = speed down / up            [ / ]   = threshold C down / up
# - / =  = block size down / up       M       = view: camera / lane mask / obstacle mask
# L      = follow BLACK lines (white floor) / WHITE lines (dark floor)
# LEFT / RIGHT / DOWN arrow = point servo camera left / right / centre (test)
# ESC    = quit  (ALWAYS quit with ESC so the GPIO pins are released)
#
# 90 deg turn: corner seen ahead -> drive slowly to the end of the lane -> STOP ->
#              camera looks LEFT 90 deg and RIGHT 90 deg -> camera STAYS on the side with the lane
#              -> car turns toward the camera (servo swings back to centre as the car turns)
#              -> drive on when the lane is in front again.
import time
import math
import threading
import cv2
import numpy as np
import pygame
from gpiozero import DistanceSensor
import glob
import serial
import collections
from picamera2 import Picamera2

# ======================= SETTINGS =======================
# --- camera / threshold ---
W, H        = 640, 360
SENSOR_MODE = (2304, 1296)    # full 120 deg view of Camera Module 3 Wide
CAM_FPS     = 20              # camera frames per second (lower = less power and heat)
ROI_TOP     = 0.2             # look at the bottom 80% of the frame (sees turns earlier)
BLOCK       = 51              # adaptive threshold block size (odd, > 2x line width)
C           = 25              # higher = stricter, less noise (raise if dots in the mask)
DARK_FRAC   = 0.65            # a line pixel must be darker than 65% of the white floor around it
                              # (black tape ~20-30%, shadows/marks ~70-90%). Lower = stricter.
TAPE_MAX    = 25              # px; dark patches WIDER than this in both directions are not tape
                              # (shadows, floor outside the board, objects) and are removed
MIRROR      = False           # set True if it steers AWAY from the lane
WHITE_LINES = False           # False = black tape on white floor, True = white lines on a dark floor (L key)
START_VIEW  = 1               # screen at start: 0 = camera (+ small mask), 1 = lane mask, 2 = obstacle mask
                              # (M switches). Green line = lane centre it follows, blue = the tapes.

# --- lane scan ---
STEP        = 6
BAND        = 4
MIN_COVER   = 0.5
ON_FRAMES   = 2
OFF_FRAMES  = 5
LOOK        = 0.35            # steer toward this point along the path (0 near .. 1 far)
KN          = 0.4             # also steer to keep the car centred right now (stops corner cutting)
MAX_JUMP    = 40              # px; the lane centre can't jump further than this between frames
WIDTH_TOL   = (0.6, 1.5)      # a line pair only counts as OUR lane if its width is in this
                              # range of the learned lane width (stops it using lines outside)

# --- driving ---
SPEED       = 0.6             # base speed (Q/E live); ESP32 caps power at 55%, so 0.6 = ~33% power
KP          = 0.9             # steer toward the look-ahead point
KH          = 0.5             # steer from how the path bends further ahead
KD          = 0.25            # damping: stops left-right wobble
STEER_MAX   = 1.0             # 1.0 = inner wheel stops at most (smooth). 1.5 = sharper
STEER_SMOOTH = 0.5            # 0 = raw (twitchy) .. 0.8 = very smooth
CURVE_SLOW  = 0.5             # slow down up to 50% in curves
MIN_DRIVE   = 0.45            # outer wheel never gets less than this (below it the motors stall)
RAMP        = 0.08            # max wheel power change per frame (soft start / stop)
MOTORS_REVERSED = False       # set True if pressing W makes it drive BACKWARD

# --- 90 deg turns ---
CORNER_VIS    = 0.7           # path blocked within the nearest 70% of the view = turn ahead
CORNER_STRAIGHT = 0.35        # only call it a 90 deg turn if the car is driving fairly straight
                              # (in a normal curve the steering is bigger, so curves are not 90 turns)
CORNER_FRAMES = 4             # must be seen this many frames in a row
CORNER_FLAT   = 0.35          # a 90 deg turn's end line runs straight ACROSS the picture (flat).
                              # A normal curve's line runs diagonally. Line steeper than this = curve.
APPROACH_SPEED = 0.85         # x speed while driving up to the turn
STOP_ROW      = 0.8           # stop when the crossing line reaches this height of the frame
                              # (0 = top, 1 = bottom; bigger = drive closer before stopping)
APPROACH_MAX  = 6.0           # s, max time driving up to the turn
TURN_SPEED    = 0.5           # pivot power (raise if it doesn't turn on the spot)
TURN90_TIME   = 1.0           # s the car needs to pivot 90 deg at TURN_SPEED (MEASURE THIS)
TURN_MAX      = 2.5           # s extra after the camera is back at centre, then give up
# --- IMU (BNO055 on the ESP32) ---
USE_IMU       = True          # False = old timed turns (TURN90_TIME)
IMU_SIGN      = 1             # set -1 if the IMU heading goes DOWN when the car turns RIGHT
IMU_TOL       = 3             # deg; turn counts as done this close to the target
IMU_SLOW_DEG  = 25            # deg before the target: pivot slower so it doesn't overshoot
IMU_SLOW      = 0.75          # x TURN_SPEED for the last IMU_SLOW_DEG degrees
EXIT_VIS      = 0.6           # pivot done when the path ahead is clear this far
SEARCH_TIME   = 2.0           # s, lane lost: keep turning the last way, then stop
COAST_TIME    = 5.0           # s, lane lines vanish while driving straight (junction / crossing
                              # gap): keep going STRAIGHT this long before searching
COAST_STEER   = 0.3           # only coast if the car was driving fairly straight
ZEBRA_MAX     = 5.0           # s, longest it drives straight over a zebra crossing
ZEBRA_FRAMES  = 4             # stripes must be seen this many frames in a row to count as a zebra
ONE_LINE_MAX  = 2.0           # s; only ONE tape seen this long while following = stop and look for the
                              # real lane (stops it following a line from the outside, off the track)

# --- traffic lights, signs, emergency, finish (colour detection in the upper part of the picture) ---
USE_SIGNALS   = True
SIG_TOP       = 0.0             # look for lights / signs between these heights of the frame
SIG_BOTTOM    = 0.6             # (0 = top, 1 = bottom)
SIG_MIN_AREA  = 30              # px; smaller coloured spots are ignored
SIG_SAT       = 120             # colour saturation needed (lit LEDs / printed signs are strongly coloured)
SIG_VAL       = 110             # brightness needed
RED_MAX_WAIT  = 25.0            # s; red light: wait at most this long, then go (in case it's a stuck card)
STOP_SIGN_WAIT = 3.0            # s to stand at a STOP sign
SCHOOL_TIME   = 8.0             # s to drive slowly after a school-zone sign
SCHOOL_SPEED  = 0.6             # x speed in the school zone and at a yellow light
EMERGENCY_HOLD = 2.0            # s to stay stopped after the emergency light has gone
MISSION_WAIT  = 2.0             # s to stop (and flash the screen) at a mission marker
SIGN_COOLDOWN = 8.0             # s before the same sign can trigger again
RED_MIN_AREA  = 90              # px; a red light must look at least this big (= close enough) to stop for it
JUNCTION_TIME = 3.6             # s to drive STRAIGHT (IMU) across the signal junction after its stop line
FINISH_YAW    = 310             # deg turned since the start = the lap is nearly done: stop at the finish line
FINISH_EXTRA  = 1.8             # s to drive on after the finish line is seen, then stop

# --- route plan (from the PoC layout) ---
# Where the road SPLITS (roundabout, emergency bay), which line to stay with, by how far the car
# has turned since the start (IMU, right = +). Start faces WEST in the green box:
#   S-curve -> north (+90) -> roundabout (+180, over the TOP) -> south (+270) -> junction -> finish (+360)
# Steps run in order. Each: (keep, ends when, end value, max seconds)
#   keep: -1 = follow ONLY the LEFT line, +1 = ONLY the RIGHT line
#   ends when: "below" = turned-angle drops to the value, "above" = rises to it
ROUTE_START = 155                     # step 1 starts when the car has turned this far (into the roundabout)
#   arc: deg/s to keep turning (right = +) when that line can't be seen (0 = none)
ROUTE_STEPS = [(-1, "below", 147, 6.0, 0),      # roundabout entry: keep LEFT (go round clockwise, over the top)
               (+1, "above", 212, 12.0, 34),    # round the top: hug the ISLAND; if it's out of view, keep
                                                # curving right at the roundabout's rate (skips the parking road)
               (-1, "below", 205, 3.5, 0),      # exit: follow the left line out of the roundabout
                                                # (ends once the car has turned LEFT onto the exit road, or
                                                #  after 3.5 s - longer and it follows the left line into the bay)
               (+1, "above", 262, 10.0, 30),    # the curve down to the right-hand road: hug the inner (right) line
                                                # (the left one opens into the emergency bay); out of view: IMU curve
                                                # (until nearly facing down the road, 270)
               (+1, "above", 325, 40.0, 0)]     # right-hand road: hug the inner line (past the emergency bay)
ROUTE_MIN_T = [0.0, 0.0, 1.8, 0.0, 0.0]   # s each step lasts at least (the exit: don't end on a wobble)
RIGHT_ROAD_YAW = 270                  # deg turned since the start when driving straight down the right-hand road
USE_ROUTE   = True

# --- servo camera ---
SERVO_PIN    = 18             # signal wire GPIO (18 = hardware PWM pin)
LOOK_ANGLE   = 90             # degrees to look left / right at a turn
SERVO_SIGN   = 1              # set -1 if LEFT arrow makes the camera look RIGHT
SERVO_TRIM   = 0              # degrees, fix if "centre" isn't straight ahead
SERVO_SPEED  = 20             # deg/s when the camera LOOKS left/right. 20 = extremely slow (90 deg in 4.5 s).
                              # It only judges a side once the camera has stopped and is still.
TURN_SERVO_SPEED = 150        # deg/s allowed while the car turns: the camera swings back exactly as
                              # fast as the car turns, so it keeps pointing at the same lane (the
                              # picture stays steady). Too slow here and the car loses the lane.
USE_SERVO_THREAD = True       # smooth servo steps 50x a second, independent of the camera loop
SERVO_STILL  = 0.6            # s, wait after the servo arrives (picture sharp and still) before judging
SERVO_SETTLE = 0.6            # s, after this long at centre the servo signal is switched off (no jitter)
TRACK_GAIN   = 0.04           # how strongly the camera stays locked on the lane while the car turns
CAM_DONE     = 0.06           # turn finished when the camera is this close to centre (x 90 deg)
LOOK_SAMPLE  = 1.0            # s, how long to look at each side (average of many still frames)
LANE_SCORE   = 0.10           # side must show at least this much lane to count
SIDE_MARGIN  = 0.10           # winning side must beat the other by this much, else use corner shape

# --- obstacles (camera, only ON the lane) + ultrasonic ---
OBJ_SAT         = 70          # colour saturation above this = not floor
OBJ_DARK        = 60          # this much darker than the white floor = not floor
OBJ_KERNEL      = 35          # px; must be WIDER than your lane lines so lines are ignored
OBJ_MIN_AREA    = 1500        # px; smaller blobs are ignored
OBJ_NEAR        = 0.35  # only objects whose bottom is below this height of the frame
OBJ_STOP_ROW    = 0.45          # camera: an object ON the lane whose bottom is below this = close: stop
                                # (catches obstacles at the edge of the lane that the ultrasonics miss)
                              # (0 = top, 1 = bottom; bigger = only closer objects)

# --- ultrasonic sensors (from the CAD: two HC-SR04 in the front face, ~8.5 cm apart) ---
USE_ULTRASONIC  = True
SENSOR_L_PINS   = (16, 20)    # (trigger, echo) of the LEFT front sensor
SENSOR_R_PINS   = (24, 26)    # (trigger, echo) of the RIGHT front sensor  (swap if left/right are wrong)

# --- obstacle avoidance ---
AVOID           = True
STOP_CM         = 22          # something this close in front (ultrasonic) = obstacle: stop
CLEAR_CM        = 45          # further than this = the way is clear again
WATCH_TIME      = 1.5         # s, stand still and watch: does it move away (pedestrian, rolling ball)?
MOVE_CM         = 8           # it moved more than this while watching = a MOVING obstacle: wait for it
WAIT_MAX        = 8.0         # s, wait at most this long for a moving obstacle, then go round it
BACK_CM         = 30          # reverse until the obstacle is this far away (room to move over)
AVOID_SPEED     = 0.55  # wheel power while going round
AVOID_MPS       = 0.22  # m/s the car really drives at AVOID_SPEED (MEASURE: drive 2 s, cm / 200)
OUT_ANGLE       = 45          # (old timed bypass, not used any more)
SIDE_SHIFT      = 0.30        # m to move sideways: a full lane width, so the car LEAVES the lane
                              # completely, drives past the block, then comes back into the lane
CLEAR_SIDE      = 0.21        # m: obstacle half-width (5 cm) + car half-width (9 cm) + 7 cm margin.
                              # With the camera, it moves over only as far as needed (less swerving,
                              # so it doesn't hit signs beside the road)
OBJ_DEPTH       = 0.15        # m, assumed length of an obstacle along the road
CAR_LENGTH      = 0.20        # m (CAD: 19.7 cm)
CAR_WIDTH       = 0.18        # m
PATH_MARGIN     = 0.03        # m: a coloured object this close to the car's own path (each side) counts as
                              # in the way, even if the camera can't tell it is inside the lane (on a lane line)
AVOID_DEFAULT   = 1           # +1 = pass on the RIGHT, -1 = LEFT, when it can't tell where the obstacle is
PASS_LEFT_OFF   = 0.35          # camera: pass on the LEFT only if the obstacle is this far right of the lane
                                # centre (-1 left line .. +1 right line); otherwise overtake on the right
# --- going round a STATIC block: keep following the lane, but aim to the side of it (closed loop) ---
LANE_WIDTH_M    = 0.30        # m, real lane width (tape centre to tape centre) - the camera measures with it
OT_OFFSET       = 1.0         # lane widths to move over to the RIGHT while passing (1.0 = one full lane)
OT_RAMP_M       = 0.30        # m driven while moving over (and again while moving back): smooth S-shape
OT_SPEED        = 0.55        # wheel power while overtaking (distance = time x AVOID_MPS at AVOID_SPEED)
OT_MAX_HEADING  = 35          # deg: car never aims further than this from the road direction (camera + IMU),
                              # so it can't turn into the signs / posts, and it never spins
OT_KH           = 0.03        # steering per degree of heading error (bigger = turns harder to the wanted heading)
OT_LOOKAHEAD_M  = 0.25        # m: aims at where it should be this far ahead (bigger = smoother, slower to move over)
OT_GATE_M       = 0.07        # m: tape bits further than this from where a lane line should be are ignored
CAM_HEIGHT_M    = 0.15        # m, camera lens above the floor          } used to turn picture points into
CAM_TILT_DEG    = 40          # deg the camera looks down (MEASURE)      } floor positions while overtaking
CAM_HFOV_DEG    = 102         # deg, side-to-side view of the picture (Camera Module 3 Wide, full sensor)
CAM_FWD_M       = 0.08        # m, camera in front of the car's centre (between the wheels)
OT_PASS_EXTRA   = CAR_LENGTH + OBJ_DEPTH   # m to drive on after the block is out of sight, before moving back
OT_MAX_M        = 1.5         # m: safety - start moving back at the latest after driving this far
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


def lane_polygon(lane, extend=15):
    """Area between the two lane lines (full-frame pixels), a bit past the last row."""
    e = lane["edges"]
    if len(e) < 3:
        return None
    y0 = lane["y0"]
    left = [(int(l + 0.1 * (r - l)), y0 + y) for y, l, r in e]     # keep 10% away from each line
    right = [(int(r - 0.1 * (r - l)), y0 + y) for y, l, r in e]
    ytop = max(0, y0 + e[-1][0] - extend)
    left.append((left[-1][0], ytop))
    right.append((right[-1][0], ytop))
    return np.array(left + right[::-1], np.int32)


def floor_xy(u, v):
    """Picture point (u, v) -> floor position (X m ahead of the car centre, Y m to the right), or None.
    Uses the camera height / tilt / view angle settings (flat floor, camera looking straight ahead)."""
    fx = (W / 2) / math.tan(math.radians(CAM_HFOV_DEG / 2))
    t = math.radians(CAM_TILT_DEG)
    du, dv = (u - W / 2) / fx, (v - H / 2) / fx
    down = dv * math.cos(t) + math.sin(t)
    if down < 0.05:                                         # at / above the horizon
        return None
    k = CAM_HEIGHT_M / down
    return k * (math.cos(t) - dv * math.sin(t)) + CAM_FWD_M, k * du


def tape_points(lane):
    """Floor positions (X, Y) of all lane-tape pieces in the lane mask (not on objects: their upright
    edges would look like slanted lines)."""
    mask, y0 = lane["mask"], lane["y0"]
    objs = cv2.dilate(obj.mask, np.ones((25, 25), np.uint8)) if obj.mask is not None else None
    out = []
    for y in range(mask.shape[0], BAND, -STEP):
        band = (np.count_nonzero(mask[y - BAND:y], axis=0) >= BAND // 2).astype(np.int8)
        d = np.diff(np.concatenate(([0], band, [0])))
        for a, b in zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1)):
            if b - a > 45:                                  # too wide for tape
                continue
            u, v = (a + b) / 2, y0 + y - BAND / 2
            if objs is not None and objs[int(v), int(u)]:
                continue
            p = floor_xy(u, v)
            if p is not None and p[0] < 0.9:
                out.append(p)
    return out


def block_xy():
    """Floor position (X, Y m) where the object the camera sees on the lane stands, or None."""
    if obj.box is None:
        return None
    x, y, w, h = obj.box
    return floor_xy(x + w / 2, y + h)


def block_cm():
    """Distance (cm) from the car's front to the object the camera sees on the lane, or None."""
    p = block_xy()
    return None if p is None else max(0.0, (p[0] - CAR_LENGTH / 2) * 100)


def lane_pose(pts, d, psi, gate):
    """Where the car is in the lane, from tape points (X, Y): d = m right of the lane centre,
    psi = deg the car points right of the lane. (d, psi) = the guess: each point is given to the lane line
    it is close to (within `gate` m), the rest is ignored. Returns (d, psi, points used, both lines?)."""
    if len(pts) < 4:
        return None
    P = np.array(pts, np.float32)
    for _ in range(2):
        sn, cs = math.sin(math.radians(psi)), math.cos(math.radians(psi))
        lat = d + P[:, 0] * sn + P[:, 1] * cs                # sideways position in the lane of each point
        side = np.where(lat > 0, 1, -1)
        res = lat - side * LANE_WIDTH_M / 2
        use = np.abs(res) < gate
        if use.sum() < 4:
            return None
        angs, wts = [], []
        for sd in (-1, 1):                                   # direction of each lane line seen
            Q = P[use & (side == sd)]
            if len(Q) >= 4 and np.ptp(Q[:, 0]) > 0.08:
                m = Q.mean(0)
                _, _, vt = np.linalg.svd(Q - m)
                vx, vy = vt[0] if vt[0][0] > 0 else -vt[0]
                angs.append(-math.degrees(math.atan2(vy, vx)))
                wts.append(len(Q))
        if angs:
            psi = float(np.average(angs, weights=wts))
        sn, cs = math.sin(math.radians(psi)), math.cos(math.radians(psi))
        off = side[use] * LANE_WIDTH_M / 2 - (P[use, 0] * sn + P[use, 1] * cs)
        d = float(np.median(off))
        gate = min(gate, 0.05)
    return d, psi, int(use.sum()), len(angs) == 2


class ObstacleCam:
    """Finds non-floor blobs (coloured or dark), but ONLY inside the lane and close
    enough. Lane lines vanish because they are thinner than OBJ_KERNEL."""

    def __init__(self):
        self.box, self.mask, self.on_lane, self.ignored, self.offset, self.coloured = None, None, False, [], 0.0, False

    def detect(self, frame, lane, white_lines=False):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        sat, val = hsv[..., 1], hsv[..., 2]
        floor_v = np.percentile(val[int(H * 0.4):], 90)      # most of the view is white floor
        colour = (sat > OBJ_SAT) & (val > 60)
        if white_lines:                                       # dark floor: only coloured things are objects
            mask = colour.astype(np.uint8) * 255
        else:
            mask = (colour | (val < floor_v - OBJ_DARK)).astype(np.uint8) * 255
        k = cv2.getStructuringElement(cv2.MORPH_RECT, (OBJ_KERNEL, OBJ_KERNEL))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)     # thin lane lines vanish
        self.mask = mask
        self.box, self.on_lane, self.ignored, self.coloured, self.offset = None, False, [], False, 0.0
        self.path_cm, path_box = None, None                   # coloured object in the car's own path
        colour = colour.astype(np.uint8)

        poly = lane_polygon(lane) if lane["ok"] else None
        n, _, stats, _ = cv2.connectedComponentsWithStats(mask)
        best = None
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if area < OBJ_MIN_AREA:
                continue
            if y <= 2 and w > 0.5 * W:
                self.ignored.append((int(x), int(y), int(w), int(h)))
                continue                                      # dark area beyond the board, not an object
            base = (int(x + w / 2), int(y + h - 1))           # where it touches the floor
            # coloured object: any part of its bottom edge on the lane counts (it can still be hit);
            # dark blobs (walls, shadows): only if their middle is on the lane
            col_ = colour[y:y + h, x:x + w].mean() > 0.3
            if col_:                                          # where its bottom touches the floor (camera geometry)
                yb = y + h - 1
                xs_ = np.flatnonzero(mask[max(y, yb - 4):yb + 1, x:x + w].any(0))
                fa, fb = floor_xy(x + xs_[0], yb), floor_xy(x + xs_[-1], yb)
                half = CAR_WIDTH / 2 + PATH_MARGIN
                if fa and fb and fa[1] < half and fb[1] > -half:
                    d_ = (min(fa[0], fb[0]) - CAR_LENGTH / 2) * 100
                    if self.path_cm is None or d_ < self.path_cm:
                        self.path_cm, path_box = d_, (int(x + xs_[0]), int(y), int(xs_[-1] - xs_[0] + 1), int(h))
            pts_ = (0.1, 0.5, 0.9) if col_ else (0.5,)
            inside = poly is not None and any(
                cv2.pointPolygonTest(poly, (int(x + f_ * w), base[1]), False) >= 0 for f_ in pts_)
            near = base[1] >= H * OBJ_NEAR
            if inside and near:
                if best is None or base[1] > best[1] + best[3]:
                    best = (int(x), int(y), int(w), int(h))
                    self.coloured = colour[y:y + h, x:x + w].mean() > 0.3   # mostly coloured = real object
            else:
                self.ignored.append((int(x), int(y), int(w), int(h)))
        if path_box is not None and self.path_cm < 40 and (best is None or not self.coloured):
            best, self.coloured = path_box, True              # coloured object in the car's path (even on a lane
                                                              # line) beats a dark patch (zebra stripes, shadow)
        if best and self.coloured:                            # coloured object: box around its COLOURED part only
            x, y, w, h = best                                 # (a zebra stripe merged with a pedestrian would
            ys_, xs_ = np.nonzero(colour[y:y + h, x:x + w])   #  otherwise hide that the pedestrian moves)
            if xs_.size:
                best = (int(x + xs_.min()), int(y + ys_.min()), int(np.ptp(xs_) + 1), int(np.ptp(ys_) + 1))
        if best:
            self.box, self.on_lane = best, True
            bx, by = best[0] + best[2] / 2, best[1] + best[3]
            rows = [e for e in lane["edges"]]
            if rows:
                y_, l_, r_ = min(rows, key=lambda e: abs(lane["y0"] + e[0] - by))
                self.offset = (bx - (l_ + r_) / 2) / max(1.0, (r_ - l_) / 2)   # <0 obstacle on the LEFT
            else:
                self.offset = (bx - W / 2) / (W / 2)


class SignalDetector:
    """Finds traffic lights, signs, the emergency light and mission markers by colour.
    red light  = red spot with nothing white inside      STOP / NO ENTRY = red with white inside
    yellow     = yellow spot (light)                      SCHOOL = yellow with dark marks inside
    green      = green spot                               EMERGENCY = red and blue flashing in turn
    mission    = magenta / purple marker"""

    RANGES = {"red": [((0, SIG_SAT, SIG_VAL), (8, 255, 255)), ((170, SIG_SAT, SIG_VAL), (180, 255, 255))],
              "yellow": [((18, SIG_SAT, SIG_VAL), (35, 255, 255))],
              "green": [((45, SIG_SAT, 90), (90, 255, 255))],
              "blue": [((100, SIG_SAT, 90), (130, 255, 255))],
              "magenta": [((140, 90, 90), (168, 255, 255))]}

    def __init__(self):
        self.seen, self.boxes = set(), []
        self.flash = collections.deque(maxlen=30)          # (time, red?, blue?)

    def detect(self, frame):
        y0, y1 = int(H * SIG_TOP), int(H * SIG_BOTTOM)
        hsv = cv2.cvtColor(frame[y0:y1], cv2.COLOR_BGR2HSV)
        white = (hsv[..., 1] < 50) & (hsv[..., 2] > 190)
        dark = hsv[..., 2] < 70
        found, self.boxes = set(), []
        for name, rng in self.RANGES.items():
            m = np.zeros(hsv.shape[:2], np.uint8)
            for lo, hi in rng:
                m |= cv2.inRange(hsv, lo, hi)
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            n, _, st, _ = cv2.connectedComponentsWithStats(m)
            if n <= 1:
                continue
            # biggest blob that is roughly round / square and not cut off by the picture edge
            # (a lamp or a sign, not a long strip or something only partly in view)
            best_ = None
            for j in range(1, n):
                x, y, w, h, a = st[j]
                if a < SIG_MIN_AREA or y <= 1 or not (0.4 < w / max(1, h) < 2.5):
                    continue
                if best_ is None or a > st[best_][4]:
                    best_ = j
            if best_ is None:
                continue
            x, y, w, h, a = st[best_]
            # look inside the blob's box (a bit bigger) for white text / dark pictures
            pad = max(2, w // 6)
            bx0, by0 = max(0, x - pad), max(0, y - pad)
            bx1, by1 = min(W, x + w + pad), min(y1 - y0, y + h + pad)
            wf = white[by0:by1, bx0:bx1].mean() if by1 > by0 and bx1 > bx0 else 0
            df = dark[by0:by1, bx0:bx1].mean() if by1 > by0 and bx1 > bx0 else 0
            if name == "red":
                label = "STOP" if wf > 0.06 else ("RED" if a >= RED_MIN_AREA else "RED_FAR")
            elif name == "yellow":
                label = "SCHOOL" if df > 0.08 else "YELLOW"
            elif name == "green":
                label = "GREEN"
            elif name == "blue":
                label = "BLUE"
            else:
                label = "MISSION"
            found.add(label)
            self.boxes.append((label, int(x), int(y + y0), int(w), int(h)))
        now = time.time()
        self.flash.append((now, "RED" in found, "BLUE" in found))
        recent = [f for f in self.flash if now - f[0] < 1.5]
        reds, blues = sum(f[1] for f in recent), sum(f[2] for f in recent)
        # emergency: red and blue both seen, switching on and off (flashing)
        switches = sum(1 for a, b in zip(recent, recent[1:]) if (a[1], a[2]) != (b[1], b[2]))
        if reds >= 2 and blues >= 2 and switches >= 3:
            found.add("EMERGENCY")
            found.discard("RED")                            # a flashing red is not a traffic light
        self.seen = found
        return found


class ServoMover:
    """Moves the servo smoothly toward its target at SERVO_SPEED, in small steps 50 times
    a second (own thread), so the speed is the same however fast the camera loop runs."""

    def __init__(self, servo):
        self.servo, self.cur, self.target = servo, 0.0, 0.0
        self.speed = SERVO_SPEED
        self.arrived_t, self.off = time.time(), False
        self.lock = threading.Lock()
        self.running = True
        if USE_SERVO_THREAD:
            threading.Thread(target=self._run, daemon=True).start()

    def set(self, target):
        with self.lock:
            if target != self.target:
                self.target, self.arrived_t = target, None

    def step(self, dt):
        with self.lock:
            now = time.time()
            if self.cur != self.target:
                d = self.target - self.cur
                st = self.speed * dt
                self.cur = self.target if abs(d) <= st else self.cur + st * (1 if d > 0 else -1)
                self.servo.angle = self.cur
                self.off = False
                if self.cur == self.target:
                    self.arrived_t = now
            elif self.arrived_t is None:
                self.arrived_t = now
            elif self.target == 0 and not self.off and now - self.arrived_t > SERVO_SETTLE:
                self.servo.angle = None              # at centre for a while: signal off, no jitter
                self.off = True

    def _run(self):
        last = time.time()
        while self.running:
            time.sleep(0.02)
            now = time.time()
            self.step(min(0.1, now - last))
            last = now

    def ready(self):                             # arrived and stopped shaking
        return self.arrived_t is not None and time.time() - self.arrived_t > SERVO_STILL

    def lag(self):                               # degrees the servo is behind its target
        return abs(self.target - self.cur)


class Autopilot:
    def __init__(self, servo):
        self.servo = servo
        self.state, self.t0 = "FOLLOW", time.time()
        self.last_turn, self.turn, self.hint = 1, 1, 1
        self.steer, self.prev_err, self.cblk = 0.0, 0.0, 0
        self.look_side, self.scores, self.samples = 0, {}, []
        self.mover = ServoMover(servo)
        self.dl_h, self.dr_h = collections.deque(maxlen=3), collections.deque(maxlen=3)
        self.dl = self.dr = 999.0
        self.side, self.watch, self.waited, self.obs_m = 1, [], 0.0, 0.3
        self.one_line_t = None
        self.zebra_seen, self.zcount = 0.0, 0
        self.look_t, self.turn_started, self.pivoting = None, False, False
        self.sig_last = {}                                   # sign -> time it last triggered
        self.school_until, self.finish_t, self.flash_until = 0.0, None, 0.0
        self.cam_to(0)

    def go(self, state):
        if state != self.state:
            print(f"[{time.strftime('%H:%M:%S')}] {self.state} -> {state}")
        self.state, self.t0 = state, time.time()
        self.yaw0 = esp.imu_yaw() if "esp" in globals() else None    # heading when this state began
        if state == "TURN":
            self.turn_started = False
        if state == "A_WATCH":
            self.watch_cam = []                                        # camera positions while watching
        if hasattr(self, "mover"):            # slow camera for looking, car-speed camera while turning
            self.mover.speed = TURN_SERVO_SPEED if state == "TURN" else SERVO_SPEED

    # ---------- servo ----------
    def cam_to(self, side):                       # -1 left, 0 centre, +1 right (fractions ok)
        angle = SERVO_TRIM + side * LOOK_ANGLE * SERVO_SIGN
        self.mover.set(max(-90.0, min(90.0, -angle)))
        self.cam_side = side

    def servo_ready(self):
        return self.mover.ready()

    def servo_rest(self):
        """Call every frame (only needed when the servo thread is off)."""
        now = time.time()
        fdt = min(0.2, now - getattr(self, "servo_last", now))
        self.servo_last = now
        if not USE_SERVO_THREAD:
            self.mover.step(fdt)
        # only learn the lane width from straight-ahead pictures (side views would spoil it)
        scanner.learn = self.mover.cur == 0 and self.mover.target == 0 and self.state != "A_OVERTAKE"

    # ---------- IMU helpers ----------
    def turned(self):
        """Degrees turned since this state began (right = +), or None without IMU."""
        y = esp.imu_yaw()
        if y is None or self.yaw0 is None:
            return None
        return y - self.yaw0

    def pivot_done(self, deg, t_fallback):
        """Pivot finished? IMU: turned far enough. No IMU: the old timing."""
        t = self.turned()
        if t is None:
            return time.time() - self.t0 >= t_fallback
        return abs(t) >= deg - IMU_TOL or time.time() - self.t0 > 3 * t_fallback + 1

    def pivot_power(self, deg):
        """Slower for the last few degrees so the car doesn't overshoot."""
        t = self.turned()
        if t is not None and deg - abs(t) < IMU_SLOW_DEG:
            return TURN_SPEED * IMU_SLOW
        return TURN_SPEED

    # ---------- driving helpers ----------
    def follow_cmd(self, lane, speed):
        err = lane["err"]
        raw = KP * err + KH * lane["heading"] + KD * (err - self.prev_err) + KN * lane["near"]
        self.prev_err = err
        raw = max(-STEER_MAX, min(STEER_MAX, raw))
        self.steer = STEER_SMOOTH * self.steer + (1 - STEER_SMOOTH) * raw
        if abs(self.steer) > 0.1:
            self.last_turn = 1 if self.steer > 0 else -1
        spd = speed * (1 - CURVE_SLOW * min(1.0, abs(self.steer)))
        spd *= 0.8 + 0.2 * min(1.0, lane["vis"] / EXIT_VIS)
        l, r = spd * (1 + self.steer), spd * (1 - self.steer)
        top = max(l, r)
        if 0 < top < MIN_DRIVE:                 # too weak to move: scale both up, keep the ratio
            l, r = l * MIN_DRIVE / top, r * MIN_DRIVE / top
        return l, r

    def arc_cmd(self, rate, speed):
        """Drive a curve at `rate` deg/s (right = +) using the IMU: steer is corrected every frame."""
        now, yaw = time.time(), esp.imu_yaw()
        if yaw is not None and getattr(self, "arc_last", None) and now - self.arc_last[0] < 0.5:
            dt = max(1e-3, now - self.arc_last[0])
            meas = (yaw - self.arc_last[1]) / dt
            self.arc_steer = max(-1.0, min(1.0, self.arc_steer + 0.004 * (rate - meas)))
        else:
            self.arc_steer = getattr(self, "arc_steer", 0.4 * (1 if rate > 0 else -1))
        self.arc_last = (now, yaw) if yaw is not None else None
        self.steer = self.arc_steer
        v = max(MIN_DRIVE, speed * APPROACH_SPEED)
        l, r = v * (1 + self.arc_steer), v * (1 - self.arc_steer)
        top = max(l, r)
        if 0 < top < MIN_DRIVE:
            l, r = l * MIN_DRIVE / top, r * MIN_DRIVE / top
        return l, r

    def side_score(self, lane):
        """How much REAL lane (two lines side by side) the camera sees while looking sideways.
        A single edge (end of the board, a wall) scores low."""
        # ONLY rows where two lane lines are seen side by side count. Open floor, a single
        # line or the board edge score ~0, so they can't trick the car into the wrong side.
        # A real lane to turn into also keeps going: if a line crosses it close by,
        # it's just the edge of something else, so it counts much less.
        if lane["blocked"] and lane["vis"] < 0.6:
            return 0.3 * lane["both"]
        return lane["both"]

    # ---------- main ----------
    # ---------- obstacles ----------
    def sense(self, obs):
        """obs = dict(dl=cm, dr=cm, cam_on_lane=bool, cam_offset=-1..1). Median of 3 readings
        per sensor, so one bad echo can't trigger anything."""
        self.dl_h.append(obs["dl"]); self.dr_h.append(obs["dr"])
        self.dl, self.dr = float(np.median(self.dl_h)), float(np.median(self.dr_h))
        # only ONE sensor sees something close and the camera sees nothing on the lane:
        # it's beside the road (traffic-light pole, sign post) - not an obstacle in the lane
        if max(self.dl, self.dr) > 60 and not obs.get("cam_on_lane") and min(self.dl, self.dr) > 8:
            return 999
        return min(self.dl, self.dr)

    def pick_side(self, obs):
        """Which way to go round: camera first, then the two ultrasonic sensors."""
        self.shift = SIDE_SHIFT
        if obs.get("cam_on_lane"):
            off = obs.get("cam_offset", 0.0)

            # overtake on the RIGHT (Indian rule, and signs usually stand on the outside edge);
            # pass on the left only if the obstacle is clearly on the right side of the lane
            # always overtake on the RIGHT (inside of the loop, no signs there); if the block is on
            # the right side of the lane, move over further so the car still clears it
            self.shift = min(0.38, SIDE_SHIFT + max(0.0, off) * 0.15)
            return 1, f"camera: obstacle at {off:+.2f} -> pass RIGHT, move over {self.shift * 100:.0f} cm"
        if self.dl < self.dr - 4:
            return 1, f"ultrasonic: left {self.dl:.0f} < right {self.dr:.0f} cm -> pass RIGHT"
        if self.dr < self.dl - 15:
            self.shift = SIDE_SHIFT + 0.12
            return 1, f"ultrasonic: block more on the right -> pass RIGHT, move over {self.shift * 100:.0f} cm"
        return AVOID_DEFAULT, "obstacle in the middle -> default side"

    def pivot_to(self, offset, t_fallback, s):
        """Turn on the spot until facing road-direction + offset deg (IMU). Returns (done, l, r).
        Without the IMU: the old timed turn (s = which way)."""
        y = esp.imu_yaw()
        a0 = getattr(self, "avoid_yaw", None)
        if y is None or a0 is None:
            if time.time() - self.t0 >= t_fallback:
                return True, 0, 0
            return False, TURN_SPEED * s, -TURN_SPEED * s
        err = a0 + offset - y
        if abs(err) <= IMU_TOL or time.time() - self.t0 > 3 * t_fallback + 1:
            return True, 0, 0
        T = TURN_SPEED * (IMU_SLOW if abs(err) < IMU_SLOW_DEG else 1.0)
        d = 1 if err > 0 else -1
        return False, T * d, -T * d

    def avoid(self, lane, obs, near, speed):
        dt = time.time() - self.t0
        st = self.state
        s, v = self.side, AVOID_SPEED
        if st == "A_WATCH":
            self.watch.append(near)
            p_ = block_xy()                                 # camera: where it stands on the floor
            if p_ is not None:
                self.watch_cam.append(p_)
            if near > CLEAR_CM and dt > 0.4 and not getattr(self, "cam_trig", False):
                print("    obstacle gone - carry on")
                self.go("FOLLOW")
                return 0, 0, "OBSTACLE GONE"
            if dt < WATCH_TIME:
                return 0, 0, f"OBSTACLE {near:.0f} cm - WATCHING"
            wc = np.array(self.watch_cam) if len(self.watch_cam) >= 3 else np.zeros((1, 2))
            moved = max(self.watch) - min(self.watch) > MOVE_CM or np.ptp(wc, axis=0).max() * 100 > MOVE_CM
            if moved and self.waited < WAIT_MAX:            # (camera: also walking ACROSS the road)
                self.waited += dt
                self.watch, self.watch_cam = [near], []
                self.t0 = time.time()
                return 0, 0, "MOVING OBSTACLE - WAITING"
            self.side, why = self.pick_side(obs)
            cm = block_cm()                                 # camera: how far is it really?
            self.det_cm = min(STOP_CM, min(self.watch)) if cm is None else min(cm, min(self.watch) + 10)
            self.back_t = time.time()
            print(f"    static obstacle at {near:.0f} cm: {why}")
            self.go("A_BACK")
            return 0, 0, "GO ROUND: BACK UP"
        if st == "A_BACK":
            seen = [c_ for c_ in (block_cm(), min(self.dl, self.dr)) if c_ is not None and c_ < 60]
            if seen:                                        # camera / ultrasonic see it: use the nearest
                self.det_cm, self.back_t = min(seen), time.time()
            far = self.det_cm + (time.time() - self.back_t) * AVOID_MPS * 100   # + how far it has reversed
            if far >= BACK_CM or dt > 3.0:
                self.obs_m = far / 100.0                    # how far the obstacle is now
                self.ot = dict(s=0.0, d=0.0, psi=0.0, yaw=esp.imu_yaw(), phase="OUT", s_clear=None, s_in=0.0,
                               t=time.time(), v=0.0, n_cam=0)
                print(f"    overtake on the {'RIGHT' if s > 0 else 'LEFT'}: block {self.obs_m * 100:.0f} cm ahead")
                self.go("A_OVERTAKE")
                return 0, 0, "OVERTAKE"
            return -v, -v, "GO ROUND: BACK UP"
        if st == "A_OVERTAKE":
            return self.overtake(lane, obs, near)
        self.go("FOLLOW")
        return 0, 0, "FOLLOW"

    def overtake(self, lane, obs, near):
        """Closed-loop overtake (lane-offset, like Duckietown): the wanted side-offset follows a smooth
        S-shape over the distance driven: move over (OUT), hold it while passing (HOLD), move back (IN).
        Every frame the camera measures where the car is in the lane (side position + angle, from the
        lane tape projected onto the floor); between good pictures the IMU + distance keep the estimate.
        Steering turns the car to the angle that brings it to the wanted offset (never more than
        OT_MAX_HEADING from the road), so it can't spin or drive into the signs."""
        o, now = self.ot, time.time()
        fdt, o["t"] = min(0.3, now - o["t"]), now
        ds = o["v"] * fdt                                   # distance driven since the last frame
        o["s"] += ds
        y = esp.imu_yaw()
        if y is not None and o["yaw"] is not None:
            o["psi"] += y - o["yaw"]                        # IMU: how much the car turned since last frame
        o["yaw"] = y
        o["d"] += math.sin(math.radians(o["psi"])) * ds     # side position follows the heading
        full = self.side * OT_OFFSET * LANE_WIDTH_M

        def smooth(x):                                      # 0..1 smooth S-shape (smoothstep)
            x = max(0.0, min(1.0, x))
            return x * x * (3 - 2 * x)

        def offset_at(s_):                                  # wanted side-offset (m) after driving s_
            if o["phase"] == "OUT":
                return full * smooth(s_ / OT_RAMP_M)
            if o["phase"] == "HOLD":
                return full
            return full * (1 - smooth((s_ - o["s_in"]) / OT_RAMP_M))

        # ---- camera: where is the car in the lane? ----
        how = "IMU"
        m = lane_pose(tape_points(lane), o["d"], o["psi"], 0.12 if o["n_cam"] == 0 else OT_GATE_M)
        if m is not None and (m[3] or o["n_cam"] > 0) and abs(m[1] - o["psi"]) < (20 if o["n_cam"] == 0 else 10):
            k = 1.0 if o["n_cam"] == 0 else 0.5             # first reading: take it, then blend
            o["d"] += k * (m[0] - o["d"])
            o["psi"] += k * (m[1] - o["psi"])
            o["n_cam"] += 1
            how = "CAMERA"

        # ---- phases ----
        if o["phase"] == "OUT" and o["s"] >= OT_RAMP_M:
            o["phase"] = "HOLD"
        if o["phase"] in ("OUT", "HOLD"):
            cam_gone = not obs.get("cam_on_lane")
            gone = cam_gone and min(self.dl, self.dr) > CLEAR_CM          # camera + ultrasonics clear
            if not gone:
                o["s_clear"] = None
            elif o["s_clear"] is None:
                o["s_clear"] = o["s"]
            behind = o["s"] >= self.obs_m + OT_PASS_EXTRA                 # the block's place is behind the car
            past = behind and ((o["s_clear"] is not None and o["s"] - o["s_clear"] >= OT_PASS_EXTRA) or
                               (cam_gone and o["s"] >= self.obs_m + OT_PASS_EXTRA + 0.25))   # (ultrasonics
                                                                          # may see a pedestrian further on)
            if o["phase"] == "HOLD" and (past or o["s"] > OT_MAX_M):
                print(f"    block passed after {o['s']:.2f} m - moving back into the lane")
                o["phase"], o["s_in"] = "IN", o["s"]
        if o["phase"] == "IN" and o["s"] - o["s_in"] >= OT_RAMP_M and \
                ((abs(o["d"]) < 0.05 and abs(o["psi"]) < 12) or o["s"] - o["s_in"] > 3 * OT_RAMP_M):
            print(f"    overtake done after {o['s']:.2f} m")
            self.steer, self.prev_err = 0.0, lane["err"]
            self.go("FOLLOW")
            return self.follow_cmd(lane, OT_SPEED) + ("OVERTAKE DONE",)
        walker = o["phase"] != "OUT" and obj.path_cm is not None and obj.path_cm < 15   # camera: something (a
        if near < 12 or walker:                             # pedestrian) close in the car's path: wait for it
            o["v"] = 0.0
            o["blocked"] = o.get("blocked") or now
            if now - o["blocked"] > (WATCH_TIME if o["phase"] == "OUT" else WAIT_MAX):   # then start again
                self.watch, self.waited = [near], 0.0
                self.go("A_WATCH")
            return 0, 0, "BLOCKED WHILE PASSING"
        o["blocked"] = None

        # ---- steering: turn to the angle that brings the car to the wanted offset ----
        e = offset_at(o["s"] + OT_LOOKAHEAD_M) - o["d"]
        want = max(-OT_MAX_HEADING, min(OT_MAX_HEADING, math.degrees(math.atan2(e, OT_LOOKAHEAD_M))))
        self.steer = max(-0.6, min(0.6, OT_KH * (want - o["psi"])))
        l, r = OT_SPEED * (1 + self.steer), OT_SPEED * (1 - self.steer)
        o["v"] = AVOID_MPS * (l + r) / 2 / AVOID_SPEED      # speed estimate for the distance
        return l, r, f"OVERTAKE {o['phase']} {o['d'] * 100:+.0f}/{offset_at(o['s']) * 100:+.0f} cm {o['psi']:+.0f} deg {how}"

    def update(self, lane, obs, speed):
        dt = time.time() - self.t0
        st = self.state

        # ---- obstacles: watch -> moving? wait : go round ----
        near = self.sense(obs) if obs else 999
        if obs and obs.get("cam_near") and st in ("FOLLOW", "APPROACH", "COAST", "ZEBRA", "A_WATCH", "A_BACK"):
            near = min(near, STOP_CM)                 # camera sees an obstacle close ahead on the lane
        if AVOID and st in ("FOLLOW", "APPROACH", "COAST", "ZEBRA") and near <= STOP_CM:
            print(f"[{time.strftime('%H:%M:%S')}] obstacle {near:.0f} cm ahead (L {self.dl:.0f} / R {self.dr:.0f})")
            self.watch, self.waited = [near], 0.0
            # seen only by the camera (block at the edge of the lane, the ultrasonics miss it):
            # don't decide "it's gone" from the ultrasonics alone
            self.cam_trig = bool(obs.get("cam_near")) and min(self.dl, self.dr) > STOP_CM
            self.avoid_yaw = esp.imu_yaw()            # road direction: all the going-round turns are
                                                      # measured from this (errors don't add up)
            self.go("A_WATCH")
            return 0, 0, f"OBSTACLE {near:.0f} cm"
        if st.startswith("A_"):
            return self.avoid(lane, obs, near, speed)

        # ---- signal junction: lines go everywhere, so drive straight across it on the IMU ----
        if st == "JUNCTION":
            # done when past both stop lines and the lane ahead is clean again (or after JUNCTION_TIME)
            if not hasattr(self, "j_seen2"):
                self.j_seen2 = None
            if time.time() - self.t0 > 1.2 and lane["crossing_y"] is not None:
                self.j_seen2 = time.time()                    # second stop line (after the crossing)
            clean = lane["ok"] and lane["both"] >= 0.3 and lane["crossing_y"] is None
            t_ = time.time() - self.t0              # time up - but not while stop lines are still in view
            if (t_ > JUNCTION_TIME and not (self.j_seen2 and time.time() - self.j_seen2 < 0.8)) or \
                    t_ > 2 * JUNCTION_TIME or (self.j_seen2 and time.time() - self.j_seen2 > 0.8 and clean):
                self.steer, self.prev_err = 0.0, 0.0
                self.go("FOLLOW")
            else:
                y_ = esp.imu_yaw()
                st_ = 0.0 if y_ is None else max(-0.4, min(0.4, 0.03 * (self.j_yaw - y_)))
                v = max(MIN_DRIVE, speed * APPROACH_SPEED)
                return v * (1 + st_), v * (1 - st_), "JUNCTION - STRAIGHT ACROSS"
        if st in ("FOLLOW", "COAST") and route.i >= 4 and not getattr(self, "junction_done", False) \
                and lane["crossing_y"] is not None and lane["crossing_y"] > 0.55 * (H - lane["y0"]):
            y_ = esp.imu_yaw()
            if y_ is not None:
                print(f"[{time.strftime('%H:%M:%S')}] stop line of the junction - straight across")
                self.j_yaw = round(y_ / 90.0) * 90.0          # the road runs exactly N/S/E/W here
                self.junction_done = True
                self.go("JUNCTION")
                return 0, 0, "JUNCTION"

        # ---- traffic lights / signs / emergency / finish ----
        r_ = self.signals(lane, speed, st)
        if r_ is not None:
            return r_
        if time.time() < self.school_until or "YELLOW" in signals.seen:
            speed *= SCHOOL_SPEED                    # school zone / yellow light: slow down

        # ---- planned curve (roundabout) and the line is out of view: IMU curve ----
        if route.arc and st in ("FOLLOW", "COAST", "SEARCH", "STOPPED"):
            if not lane["ok"]:
                if st != "FOLLOW":
                    self.go("FOLLOW")
                return self.arc_cmd(route.arc, speed) + ("ROUNDABOUT - IMU CURVE",)

        # ---- drive up to the end of the lane ----
        if st == "APPROACH":
            line_row = lane["y0"] + lane["pts"][-1][0] if lane["pts"] else H
            if not lane["ok"] or (lane["blocked"] and line_row >= STOP_ROW * H) or dt > APPROACH_MAX:
                self.go("STOP_AT_TURN")
                return 0, 0, "STOP AT TURN"
            st_ = 0.0          # drive straight: near a turn the lane picture is confusing
            v = max(MIN_DRIVE, speed * APPROACH_SPEED)
            return v * (1 + st_), v * (1 - st_), "TURN AHEAD - APPROACH"

        if st == "STOP_AT_TURN":
            if dt > 0.3:
                self.look_order = [self.hint, -self.hint]          # likely side first
                self.scores, self.both_scores = {}, {}
                self.start_look(self.look_order[0])
            return 0, 0, "STOP AT TURN"

        # ---- servo looks left / right ----
        if st == "LOOK":
            if not self.servo_ready():
                self.look_t = None
                return 0, 0, f"LOOK {'LEFT' if self.look_side < 0 else 'RIGHT'} {abs(self.look_side) * LOOK_ANGLE:.0f}"
            self.look_t = self.look_t or time.time()
            if time.time() - self.look_t < LOOK_SAMPLE:
                self.samples.append(self.side_score(lane))
                self.both_samples.append(lane["both"])
                return 0, 0, f"LOOK {'LEFT' if self.look_side < 0 else 'RIGHT'} {abs(self.look_side) * LOOK_ANGLE:.0f}"
            # average of all frames while the camera is still
            self.scores[self.look_side] = float(np.mean(self.samples)) if self.samples else 0.0
            self.both_scores = getattr(self, "both_scores", {})
            self.both_scores[self.look_side] = float(np.mean(self.both_samples)) if self.both_samples else 0.0
            print(f"    look {'LEFT' if self.look_side < 0 else 'RIGHT'} {abs(self.look_side) * LOOK_ANGLE:.0f} deg: "
                  f"lane score {self.scores[self.look_side]:.2f} (two-line rows {self.both_scores[self.look_side]:.2f})")
            if len(self.scores) < len(self.look_order):
                self.start_look(self.look_order[len(self.scores)])
                return 0, 0, "LOOK"
            best = max(self.scores, key=self.scores.get)
            if self.scores[best] < LANE_SCORE and len(self.look_order) == 2:
                # car may be standing at an angle: also look half way (45 deg) both sides
                self.look_order += [0.5 * self.hint, -0.5 * self.hint]
                self.start_look(self.look_order[2])
                return 0, 0, "LOOK"
            # decide: add up everything each SIDE showed (90 + 45 deg looks)
            tot = {1: sum(v for k, v in self.scores.items() if k > 0),
                   -1: sum(v for k, v in self.scores.items() if k < 0)}
            side = 1 if tot[1] > tot[-1] else -1
            if max(tot.values()) < LANE_SCORE:
                side = self.hint                                    # nothing clear: trust the corner shape
                print("    no side clearly seen - using corner shape:", "RIGHT" if side > 0 else "LEFT")
            elif abs(tot[1] - tot[-1]) < SIDE_MARGIN:
                r90, l90 = self.scores.get(1, 0), self.scores.get(-1, 0)
                if abs(r90 - l90) >= 0.05:                          # close: the straight 90 deg looks decide
                    side = 1 if r90 > l90 else -1
                    print("    close call - the 90 deg looks decide:", "RIGHT" if side > 0 else "LEFT")
                else:
                    side = self.hint                                # really equal (T junction): corner shape
                    print("    both sides look the same - using corner shape:", "RIGHT" if side > 0 else "LEFT")
            # point the camera where that side showed the lane best
            side_looks = {k: v for k, v in self.scores.items() if (k > 0) == (side > 0)}
            best = max(side_looks, key=side_looks.get) if max(side_looks.values()) > 0 else side
            self.turn = self.last_turn = 1 if best > 0 else -1
            self.turn_amount = abs(best)                            # 1 = 90 deg, 0.5 = 45 deg
            if self.cam_side != best:
                self.cam_to(best)                                   # camera points at the lane side
            print("    camera stays", "RIGHT" if best > 0 else "LEFT", "- car turns to it")
            self.go("TURN")
            return 0, 0, "TURN"

        # ---- pivot with the camera locked on the lane ----
        # The camera keeps looking at the lane while the car turns under it: the servo
        # swings back to centre at the same rate the car turns, so when the car has
        # turned 90 deg the camera is straight ahead again, looking down the new lane.
        if st == "TURN":
            if not self.turn_started:                               # let the camera reach the side
                if not self.servo_ready():
                    return 0, 0, "TURN: CAMERA " + ("RIGHT" if self.turn > 0 else "LEFT")
                self.turn_started, self.turn_t0, self.pivoting = True, time.time(), False
                self.cam_pos, self.t_last = self.cam_side, time.time()
                self.yaw0 = esp.imu_yaw()                           # start measuring the turn here
            # ---- IMU turn: the IMU says exactly how far the car has turned ----
            t_imu = self.turned()
            if t_imu is not None:
                goal = self.turn_amount * 90.0
                left_deg = goal - t_imu * self.turn                 # degrees still to turn
                if left_deg > IMU_TOL:
                    # camera keeps pointing at the new lane: swing back as much as the car turned
                    self.cam_pos = self.turn * min(1.0, max(0.0, left_deg / LOOK_ANGLE))
                    self.cam_to(self.cam_pos)
                    T = TURN_SPEED * (IMU_SLOW if left_deg < IMU_SLOW_DEG else 1.0) * self.turn
                    return T, -T, f"IMU TURN {'RIGHT' if self.turn > 0 else 'LEFT'} - {t_imu * self.turn:.0f}/{goal:.0f} deg"
                self.cam_pos = 0.0
                self.cam_to(0)
                if lane["ok"] and lane["both"] >= 0.15:
                    self.steer, self.prev_err = 0.0, 0.0
                    self.go("FOLLOW")
                    return 0, 0, "TURN DONE"
                if left_deg < -25 or time.time() - self.turn_t0 > TURN90_TIME + TURN_MAX + 3:
                    self.go("SEARCH")                               # turned too far, still no lane
                    return 0, 0, "SEARCH"
                T = 0.8 * TURN_SPEED * self.turn                    # nudge a little further
                return T, -T, "IMU TURN - FINDING LANE AHEAD"
            # ---- no IMU: old timed turn ----
            now = time.time()
            fdt, self.t_last = min(0.2, now - self.t_last), now
            # 1) the car turns under the camera: swing the servo back at the car's turn rate
            #    (only while the car really turned last frame)
            if abs(self.cam_pos) > CAM_DONE and self.pivoting:
                self.cam_pos -= (1 if self.cam_pos > 0 else -1) * fdt / TURN90_TIME
            # 2) keep the camera LOCKED on the lane it found (fixes turn-time / angle errors)
            if lane["found_any"] and lane["both"] > 0.15:
                self.cam_pos += TRACK_GAIN * lane["err"]
            self.cam_pos = max(-1.0, min(1.0, self.cam_pos))
            self.cam_to(self.cam_pos)
            deg = abs(self.cam_pos) * LOOK_ANGLE
            if abs(self.cam_pos) > CAM_DONE:                       # car still not facing the lane
                if self.mover.lag() > 10:                          # slow camera fell behind: wait for it
                    self.pivoting = False
                    return 0, 0, "TURNING - waiting for camera"
                self.pivoting = True
                T = TURN_SPEED * (1 if self.cam_pos > 0 else -1)
                return T, -T, f"TURNING {'RIGHT' if self.cam_pos > 0 else 'LEFT'} - camera {deg:.0f} deg"
            self.pivoting = False
            # camera is back to centre = car faces the lane
            if lane["ok"] and lane["both"] >= 0.15:
                self.cam_to(0)
                self.steer, self.prev_err = 0.0, 0.0
                self.go("FOLLOW")
            elif time.time() - self.turn_t0 > TURN90_TIME + TURN_MAX:
                self.cam_to(0)
                self.go("SEARCH")
            else:                                                   # nudge on a little
                T = 0.8 * TURN_SPEED * self.turn
                return T, -T, "TURNING - FINDING LANE AHEAD"

        # ---- lane lost: keep turning the last way, then stop ----
        if self.state in ("SEARCH", "STOPPED"):
            if lane["ok"]:
                self.steer = 0.0
                self.go("FOLLOW")
            elif self.state == "SEARCH" and time.time() - self.t0 < SEARCH_TIME:
                T = TURN_SPEED * 0.9 * self.last_turn
                return T, -T, "SEARCH"
            else:
                self.state = "STOPPED"
                return 0, 0, "LANE LOST - STOPPED"

        # ---- zebra crossing: stripes are NOT lane lines - drive straight over it ----
        if self.state == "ZEBRA":
            if lane["zebra"]:
                self.zebra_seen = time.time()
            if (time.time() - self.zebra_seen > 0.6 and lane["ok"] and lane["both"] >= 0.15) \
                    or time.time() - self.t0 > ZEBRA_MAX:
                self.go("FOLLOW")
            else:
                v = max(MIN_DRIVE, speed * APPROACH_SPEED)
                return v, v, "ZEBRA CROSSING - STRAIGHT ON"
        self.zcount = self.zcount + 1 if lane["zebra"] else 0
        if self.state in ("FOLLOW", "COAST") and self.zcount >= ZEBRA_FRAMES and abs(self.steer) < 0.5:
            print("    zebra crossing ahead - driving straight over it")
            self.zebra_seen = time.time()
            self.steer = 0.0
            self.go("ZEBRA")
            v = max(MIN_DRIVE, speed * APPROACH_SPEED)
            return v, v, "ZEBRA CROSSING - STRAIGHT ON"

        # ---- lines gone while driving straight (junction / gap): carry on straight ----
        if self.state == "COAST":
            if lane["ok"] and (lane["both"] >= 0.1 or scanner.keep):
                self.go("FOLLOW")
            elif time.time() - self.t0 > COAST_TIME:
                self.go("SEARCH")
                return 0, 0, "SEARCH"
            else:
                st_ = 0.0
                if len(lane["edges"]) >= 3:                     # lines seen again further on: aim between them
                    c = np.mean([(l_ + r_) / 2 for _, l_, r_ in lane["edges"]])
                    st_ = max(-0.3, min(0.3, 0.5 * (c - W / 2) / (W / 2)))
                elif route.i == 4 and not getattr(self, "junction_done", False) and esp.imu_yaw() is not None:
                    # right-hand road (runs at RIGHT_ROAD_YAW): coast ALONG it, not off at an angle into the bay
                    st_ = max(-0.3, min(0.3, 0.03 * (RIGHT_ROAD_YAW - road_yaw)))
                v = max(MIN_DRIVE, speed * APPROACH_SPEED)
                return v * (1 + st_), v * (1 - st_), "LINES GONE - GOING STRAIGHT"

        # ---- follow ----
        # only ONE line seen for a long time: it may be following a line from the outside
        # (only when driving fairly straight: in a curve seeing one line is normal, just keep following)
        self.one_line_t = (self.one_line_t or time.time()) \
            if lane["ok"] and lane["both"] < 0.05 and abs(self.steer) < CORNER_STRAIGHT and not scanner.keep else None
        if self.one_line_t and time.time() - self.one_line_t > ONE_LINE_MAX:
            print("    only one line for too long - looking for the real lane")
            self.one_line_t = None
            self.hint = self.last_turn
            self.go("STOP_AT_TURN")
            return 0, 0, "ONE LINE ONLY - CHECKING"
        if not lane["ok"]:
            if scanner.keep:                                # planned route part: search toward that side
                self.last_turn = scanner.keep
            if abs(self.steer) < COAST_STEER:
                self.go("COAST")
                v = max(MIN_DRIVE, speed * APPROACH_SPEED)
                return v, v, "LINES GONE - GOING STRAIGHT"
            self.go("SEARCH")
            return 0, 0, "SEARCH"
        corner = lane["blocked"] and lane["vis"] < CORNER_VIS and abs(self.steer) < CORNER_STRAIGHT \
            and lane["block_slope"] < CORNER_FLAT and scanner.keep == 0   # no 90 deg look on planned route parts
        self.cblk = self.cblk + 1 if corner else 0
        if self.cblk >= CORNER_FRAMES:
            self.cblk = 0
            self.hint = lane["open"] if lane["open"] != 0 else self.last_turn
            self.go("APPROACH")
            return 0, 0, "TURN AHEAD"
        l, r = self.follow_cmd(lane, speed)
        return l, r, "FOLLOW"

    def signals(self, lane, speed, st):
        """Stops for red lights, STOP signs, the emergency light, mission markers and the finish.
        Returns a motor command while it is holding the car, else None."""
        now = time.time()
        seen = signals.seen if USE_SIGNALS and self.cam_side == 0 else set()
        hold = ("RED_LIGHT", "STOP_SIGN", "EMERGENCY", "MISSION", "FINISHED")
        dt_, self.sig_t = now - getattr(self, "sig_t", now), now
        if self.finish_t and st in hold[:-1]:
            self.finish_t += dt_        # waiting at a light does not count as driving to the finish
        if st == "RED_LIGHT":
            if "GREEN" in seen or ("RED" not in seen and now - self.t0 > 1.0) or now - self.t0 > RED_MAX_WAIT:
                print("    light is green - go")
                self.go("FOLLOW")
                return None
            return 0, 0, "RED LIGHT - WAITING"
        if st == "STOP_SIGN":
            if now - self.t0 > STOP_SIGN_WAIT:
                self.go("FOLLOW")
                return None
            return 0, 0, "STOP SIGN"
        if st == "EMERGENCY":
            if "EMERGENCY" in seen or "BLUE" in seen:
                self.t0 = now
            if now - self.t0 > EMERGENCY_HOLD:
                print("    emergency vehicle gone - go")
                self.go("FOLLOW")
                return None
            return 0, 0, "EMERGENCY VEHICLE - GIVING WAY"
        if st == "MISSION":
            if now - self.t0 > MISSION_WAIT:
                self.go("FOLLOW")
                return None
            return 0, 0, "MISSION MARKER"
        if st == "FINISHED":
            return 0, 0, "FINISHED - MISSION COMPLETE"
        if st not in ("FOLLOW", "COAST", "ZEBRA", "APPROACH"):
            return None

        def fresh(name):
            return now - self.sig_last.get(name, -99) > SIGN_COOLDOWN
        if "EMERGENCY" in seen:
            print(f"[{time.strftime('%H:%M:%S')}] emergency vehicle light - stopping")
            self.go("EMERGENCY")
            return 0, 0, "EMERGENCY VEHICLE"
        if "RED" in seen and fresh("RED"):
            print(f"[{time.strftime('%H:%M:%S')}] red light - stopping")
            self.sig_last["RED"] = now
            self.go("RED_LIGHT")
            return 0, 0, "RED LIGHT"
        if "STOP" in seen and fresh("STOP"):
            print(f"[{time.strftime('%H:%M:%S')}] STOP sign - stopping {STOP_SIGN_WAIT:.0f} s")
            self.sig_last["STOP"] = now
            self.go("STOP_SIGN")
            return 0, 0, "STOP SIGN"
        if "MISSION" in seen and fresh("MISSION"):
            print(f"[{time.strftime('%H:%M:%S')}] mission marker - stop and flash")
            self.sig_last["MISSION"] = now
            self.flash_until = now + MISSION_WAIT
            self.go("MISSION")
            return 0, 0, "MISSION MARKER"
        if "SCHOOL" in seen and fresh("SCHOOL"):
            print(f"[{time.strftime('%H:%M:%S')}] school zone - slowing down")
            self.sig_last["SCHOOL"] = now
            self.school_until = now + SCHOOL_TIME
        # finish: the lap is (nearly) done and a line across the road / chequered pattern is seen
        if esp.imu_yaw() is not None and road_yaw >= FINISH_YAW and (lane["zebra"] or lane["crossing_y"] is not None):
            self.finish_t = self.finish_t or now
        if self.finish_t and now - self.finish_t > FINISH_EXTRA:
            print(f"[{time.strftime('%H:%M:%S')}] FINISH - mission complete")
            self.go("FINISHED")
            return 0, 0, "FINISHED"
        return None

    def start_look(self, side):
        self.look_side, self.samples, self.both_samples = side, [], []
        scanner.reset()
        self.cam_to(side)
        self.go("LOOK")


class RoutePlan:
    """Steps through ROUTE_STEPS using the IMU (how far the car has turned since the start)."""
    def __init__(self):
        self.i, self.t0, self.arc = -1, 0.0, 0

    def update(self, yaw, auto):
        now = time.time()
        dt, self.t_prev = min(0.3, now - getattr(self, "t_prev", now)), now
        if not USE_ROUTE or yaw is None or not auto or self.i >= len(ROUTE_STEPS):
            self.arc = 0
            if self.i >= 0 and self.i < len(ROUTE_STEPS) and USE_ROUTE:
                return ROUTE_STEPS[self.i][0] if auto is not None and yaw is not None else 0
            return 0
        self.el = getattr(self, "el", 0.0) + dt          # time spent driving in this step
        if self.i < 0:
            if yaw < ROUTE_START:
                return 0
            self.i, self.el = 0, 0.0
            print(f"[{time.strftime('%H:%M:%S')}] route step 1 at {yaw:.0f} deg")
        keep, cond, val, tmax, self.arc = ROUTE_STEPS[self.i]
        min_t = ROUTE_MIN_T[self.i] if self.i < len(ROUTE_MIN_T) else 0.0
        if self.el > tmax or (self.el >= min_t and ((cond == "below" and yaw <= val) or
                                                     (cond == "above" and yaw >= val))):
            self.i, self.el = self.i + 1, 0.0
            print(f"[{time.strftime('%H:%M:%S')}] route step {self.i + 1} at {yaw:.0f} deg")
            if self.i >= len(ROUTE_STEPS):
                return 0
            keep, self.arc = ROUTE_STEPS[self.i][0], ROUTE_STEPS[self.i][4]
        return keep


route = RoutePlan()


def ramp(cur, target):
    return cur + max(-RAMP, min(RAMP, target - cur))


def set_motor(m, v):
    v = max(-1.0, min(1.0, v))
    if MOTORS_REVERSED:
        v = -v
    if v > 0.01:
        m.forward(v)
    elif v < -0.01:
        m.backward(-v)
    else:
        m.stop()


# ---------------- hardware ----------------
# Motors (MDD3A), servo and BNO055 are on the ESP32 (USB serial). Ultrasonics stay on the Pi.
class ESP32:
    def __init__(self):
        ports = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
        if not ports:
            raise SystemExit("ESP32 not found - check the USB cable")
        self.ser = serial.Serial(ports[0], 115200, timeout=0.1)
        time.sleep(2)                                  # ESP32 restarts when the port opens
        self.lock = threading.Lock()
        self.heading, self.last_angle = None, None
        self.yaw, self.imu_t = 0.0, 0.0                 # yaw = total degrees turned since start
        threading.Thread(target=self._read, daemon=True).start()

    def send(self, text):
        with self.lock:
            try:
                self.ser.write((text + "\n").encode())
            except Exception as e:
                print("ESP32 write error:", e)

    def motors(self, l, r):                           # -1..1 each, like gpiozero
        if MOTORS_REVERSED:
            l, r = -l, -r
        l = int(round(max(-1.0, min(1.0, l)) * 100))
        r = int(round(max(-1.0, min(1.0, r)) * 100))
        self.send(f"M {l} {r}")

    def _read(self):                                  # keeps reading so the buffer never fills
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
                if self.heading is not None:            # add up the change (handles 359 -> 0)
                    self.yaw += (h - self.heading + 540) % 360 - 180
                self.heading, self.imu_t = h, time.time()

    def imu_yaw(self):
        """Degrees turned (right = +), or None if the IMU isn't sending."""
        if not USE_IMU or time.time() - self.imu_t > 0.3:
            return None
        return self.yaw * IMU_SIGN


class EspServo:
    """Stands in for gpiozero AngularServo: angle -90..90 -> ESP32 'S 0..180'."""
    def __init__(self, esp):
        self.esp, self._angle = esp, None

    @property
    def angle(self):
        return self._angle

    @angle.setter
    def angle(self, a):
        self._angle = a
        if a is None:                                 # ESP32 just holds the position
            return
        deg = int(round(max(-90.0, min(90.0, a)))) + 90
        if deg != self.esp.last_angle:
            self.esp.last_angle = deg
            self.esp.send(f"S {deg}")

    def close(self):
        pass


esp = ESP32()
sensors = []
if USE_ULTRASONIC:
    for trig, echo in (SENSOR_L_PINS, SENSOR_R_PINS):
        sensors.append(DistanceSensor(echo=echo, trigger=trig, max_distance=2.0, queue_len=1))
servo = EspServo(esp)

cam = Picamera2()
cam.configure(cam.create_preview_configuration(
    main={"size": (W, H), "format": "RGB888"},
    raw={"size": SENSOR_MODE}))
cam.start()
cam.set_controls({"ScalerCrop": cam.camera_properties["ScalerCropMaximum"],
                  "FrameDurationLimits": (int(1e6 / CAM_FPS), int(1e6 / CAM_FPS))})   # limit fps: less power

scanner = LaneScanner()
obj = ObstacleCam()
signals = SignalDetector()
pilot = Autopilot(servo)

pygame.init()
screen = pygame.display.set_mode((W, H + 90))
pygame.display.set_caption("OLYMPUS")
font = pygame.font.SysFont(None, 26)
clock = pygame.time.Clock()

speed, auto, view_mode = SPEED, False, START_VIEW
road_yaw, y_prev = 0.0, None
white_lines = WHITE_LINES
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
                    pilot.cam_to(0)
                    pilot.go("FOLLOW")
                elif k == pygame.K_e:
                    speed = min(1.0, speed + 0.05)
                elif k == pygame.K_q:
                    speed = max(0.15, speed - 0.05)
                elif k == pygame.K_RIGHTBRACKET:
                    scanner.C = min(60, scanner.C + 1)
                elif k == pygame.K_LEFTBRACKET:
                    scanner.C = max(0, scanner.C - 1)
                elif k == pygame.K_EQUALS:
                    scanner.block = min(151, scanner.block + 2)
                elif k == pygame.K_MINUS:
                    scanner.block = max(3, scanner.block - 2)
                elif k == pygame.K_m:
                    view_mode = (view_mode + 1) % 3
                elif k == pygame.K_l:
                    white_lines = not white_lines
                    scanner.reset()
                    scanner.lane_w, scanner.learned = {}, 0        # relearn the lane width
                    print("following", "WHITE" if white_lines else "BLACK", "lines")
                elif k == pygame.K_LEFT:
                    pilot.cam_to(-1)
                elif k == pygame.K_RIGHT:
                    pilot.cam_to(1)
                elif k == pygame.K_DOWN:
                    pilot.cam_to(0)

        frame = cam.capture_array()
        if MIRROR:
            frame = cv2.flip(frame, 1)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if white_lines:
            gray = 255 - gray                     # white lines become "black tape" for the scanner
        # "road yaw": how far the ROAD has turned since the start - only counts the turning done
        # while driving forward along the lane (spins on the spot, searching and backing up from
        # obstacles don't count; overtaking does - it drives along the lane), so the route plan and
        # the finish can't be fooled by them
        y_now = esp.imu_yaw()
        if y_now is not None and y_prev is not None and pilot.state in ("FOLLOW", "COAST", "ZEBRA", "JUNCTION",
                                                                        "A_OVERTAKE") \
                and l_out > 0 and r_out > 0:
            road_yaw += y_now - y_prev
        y_prev = y_now
        scanner.keep = route.update(road_yaw if y_now is not None else None,
                                    auto and pilot.state in ("FOLLOW", "COAST", "ZEBRA", "SEARCH")) \
            if pilot.cam_side == 0 else 0
        if scanner.keep > 0 and getattr(pilot, "junction_done", False) and pilot.state != "JUNCTION":
            scanner.keep = 0                      # after the junction: no more splits, use both lines (the
                                                  # inner line of the last curve is often out of view)
        lane = scanner.scan(gray)
        if scanner.keep and not route.arc and not lane["found_any"]:   # planned line not in view:
            k_, scanner.keep = scanner.keep, 0                           # use both lines this frame
            lane = scanner.scan(gray)
            scanner.keep = k_
        if USE_SIGNALS and pilot.cam_side == 0:
            signals.detect(frame)
        obj.detect(frame, lane, white_lines) if pilot.cam_side == 0 else None
        if pilot.cam_side != 0:
            obj.box, obj.on_lane, obj.ignored = None, False, []
        dl = sensors[0].distance * 100 if sensors else 999
        dr = sensors[1].distance * 100 if len(sensors) > 1 else 999
        cam_near = False
        if obj.box and obj.on_lane:               # 3D object (taller than a floor marking) close ahead
            bx_, by_, bw_, bh_ = obj.box
            lw_ = scanner.width_at(max(0, min(H - 1, by_ + bh_ - lane["y0"])))
            cam_near = by_ + bh_ >= OBJ_STOP_ROW * H and bw_ < 0.7 * lw_ and bh_ > 0.4 * bw_ and obj.coloured
        if obj.path_cm is not None and obj.path_cm <= STOP_CM:   # coloured object close in the car's own path
            cam_near = True
        obs = dict(dl=dl, dr=dr, cam_on_lane=obj.on_lane, cam_offset=obj.offset, cam_near=cam_near)
        if not auto:
            pilot.sense(obs)                      # keep the distance read-out live in manual

        keys = pygame.key.get_pressed()
        throttle = keys[pygame.K_w] - keys[pygame.K_s]
        turn = keys[pygame.K_d] - keys[pygame.K_a]

        if throttle or turn or not auto:
            l = throttle * speed + turn * speed * 0.7
            r = throttle * speed - turn * speed * 0.7
            mode = "MANUAL" if not auto else "AUTO (override)"
            l_out, r_out = l, r
        else:
            l, r, mode = pilot.update(lane, obs, speed)
            if pilot.state in ("FOLLOW", "APPROACH", "COAST", "ZEBRA"):
                if (l_out < 0) != (r_out < 0):            # was spinning on the spot: don't carry the spin on
                    l_out = r_out = 0.0
                l_out, r_out = ramp(l_out, l), ramp(r_out, r)
            else:
                l_out, r_out = l, r
        pilot.servo_rest()

        esp.motors(l_out, r_out)

        # ---------------- display ----------------
        y0 = lane["y0"]
        if view_mode == 1:
            view = np.zeros((H, W, 3), np.uint8)
            view[y0:] = cv2.cvtColor(lane["mask"], cv2.COLOR_GRAY2BGR)
        elif view_mode == 2 and obj.mask is not None:
            view = cv2.cvtColor(obj.mask, cv2.COLOR_GRAY2BGR)
        else:
            view = frame.copy()
        poly = lane_polygon(lane) if lane["ok"] else None
        if poly is not None:
            cv2.polylines(view, [poly], True, (255, 200, 0), 1)       # lane area (blue)
        cv2.line(view, (0, int(H * OBJ_NEAR)), (W, int(H * OBJ_NEAR)), (255, 0, 255), 1)  # obstacle range
        for x, y, w, h in obj.ignored:                                 # off-lane / far: grey
            cv2.rectangle(view, (x, y), (x + w, y + h), (128, 128, 128), 1)
        if obj.box:
            x, y, w, h = obj.box
            cv2.rectangle(view, (x, y), (x + w, y + h), (0, 0, 255), 3)
            cv2.putText(view, "ON LANE", (x, max(20, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        for y, l_, r_ in lane["edges"]:                            # the two tapes it uses (blue)
            cv2.circle(view, (int(l_), y0 + y), 3, (255, 140, 0), -1)
            cv2.circle(view, (int(r_), y0 + y), 3, (255, 140, 0), -1)
        if len(lane["pts"]) > 1:                                    # lane centre it follows (green line)
            cv2.polylines(view, [np.array([(int(c), y0 + y) for y, c in lane["pts"]], np.int32)],
                          False, (0, 255, 0), 3)
        if lane["blocked"] and lane["pts"]:                         # line crossing ahead = turn (red)
            y, c = lane["pts"][-1]
            cv2.circle(view, (c, y0 + y), 10, (0, 0, 255), 3)
        if view_mode == 0:                                          # small lane mask in the corner
            m = np.zeros((H, W), np.uint8)
            m[y0:] = lane["mask"]
            m = cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)
            if len(lane["pts"]) > 1:
                cv2.polylines(m, [np.array([(int(c), y0 + y) for y, c in lane["pts"]], np.int32)],
                              False, (0, 255, 0), 6)
            m = cv2.resize(m, (W // 3, H // 3))
            cv2.rectangle(m, (0, 0), (W // 3 - 1, H // 3 - 1), (0, 200, 255), 1)
            view[H - H // 3:, W - W // 3:] = m
        for lbl_, x_, y_, w_, h_ in signals.boxes:
            cv2.rectangle(view, (x_, y_), (x_ + w_, y_ + h_), (0, 255, 255), 2)
            cv2.putText(view, lbl_, (x_, max(15, y_ - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        if time.time() < pilot.flash_until and int(time.time() * 6) % 2 == 0:
            view[:] = (0, 0, 255)                                   # mission: flash the screen
        cs = pilot.cam_side
        cam_txt = "" if cs == 0 else f"CAM {'RIGHT' if cs > 0 else 'LEFT'} {abs(cs) * LOOK_ANGLE:.0f}"
        cv2.putText(view, f"{mode} {cam_txt}", (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 3)

        rgb = cv2.cvtColor(view, cv2.COLOR_BGR2RGB)
        screen.fill((20, 20, 20))
        screen.blit(pygame.surfarray.make_surface(rgb.swapaxes(0, 1)), (0, 0))
        info = [
            (f"lane: {'OK' if lane['ok'] else 'LOST'}  view: {lane['vis']:.2f}  blocked: {lane['blocked']}  "
             f"end-line slope: {lane['block_slope'] if lane['blocked'] else 0:.2f} (turn if < {CORNER_FLAT})  "
             , (0, 255, 0) if lane["ok"] else (255, 80, 80)),
            (f"US left {pilot.dl:.0f} cm  right {pilot.dr:.0f} cm  "
             f"IMU {'OK' if esp.imu_yaw() is not None else 'OFF (timed turns)'} {esp.yaw * IMU_SIGN:+.0f} deg "
             f"road {road_yaw:+.0f} route {route.i + 1}  "
             f"L: {l_out:+.2f}  R: {r_out:+.2f}  speed: {speed:.2f} (Q/E)  steer: {pilot.steer:+.2f}  "
             f"state: {pilot.state}", (255, 255, 255)),
            (f"lines: {'WHITE' if white_lines else 'BLACK'} (L)  BLOCK={scanner.block} (-/=)  C={scanner.C} ([/])  "
             f"M view  arrows=servo  ESC quit",
             (150, 150, 150)),
        ]
        for i, (txt, col) in enumerate(info):
            screen.blit(font.render(txt, True, col), (10, H + 8 + i * 26))
        pygame.display.flip()
        clock.tick(30)
finally:
    esp.motors(0, 0)
    for s_ in sensors:
        s_.close()
    pilot.mover.running = False
    time.sleep(0.05)
    servo.close()
    cam.stop()
    pygame.quit()
