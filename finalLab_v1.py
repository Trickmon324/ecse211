#!/usr/bin/env python3
"""
ECSE 211 Final Project: snow removal robot.

Phase 1 maps the street with the front touch sensor and the right-facing
ultrasonic sensor. Phase 2 drives the mapped street with the paddle wheel on,
drops the snow at the drop-off through the rear gate, and returns to the origin.

Run:  python3 project.py              (asks for s1, s2, d1, d2)
      python3 project.py 1,3 1,2 2,-1 3,-1
Coordinates are grid points, exactly as the facilitator gives them.
"""
import heapq
import json
from collections import deque
import math
import sys
import time
from threading import Thread, Lock, Event
from utils.brick import (Motor, EV3ColorSensor, EV3UltrasonicSensor, TouchSensor,
                         wait_ready_sensors, reset_brick)

# ---------------------------------------------------------------------------
# What to run
# ---------------------------------------------------------------------------
# "full"          Phase 1, pause, Phase 2 (the demo)
# "phase1"        Phase 1 only (saves the map to MAP_FILE)
# "phase2"        Phase 2 only, using the map saved in MAP_FILE
# "test_sensors"  Print touch, ultrasonic and light readings
# "test_gate"     Open and close the rear gate on Enter
# "test_paddle"   Spin the paddle wheel until Enter
# "calibrate_turn", "calibrate_straight", "float"   Same as Lab 4
RUN_MODE = "full"
MAP_FILE = "street_map.json"

# ---------------------------------------------------------------------------
# Ports
# ---------------------------------------------------------------------------
PADDLE_MOTOR_PORT = "A"
RIGHT_MOTOR_PORT = "B"
LEFT_MOTOR_PORT = "C"
GATE_MOTOR_PORT = "D"
RIGHT_LIGHT_PORT = 1
TOUCH_PORT = 2
ULTRASONIC_PORT = 3
LEFT_LIGHT_PORT = 4

# ---------------------------------------------------------------------------
# Robot geometry. TODO: measure every value marked TODO on the new robot.
#
# The drive wheels are at the BACK and the steel ball at the FRONT. The robot
# turns in place around the midpoint between the two drive wheels (the
# "axle"), and every position in this program is the position of that point.
# All body measurements below are taken from the axle.
# ---------------------------------------------------------------------------
WHEEL_RADIUS = 2.1          # TODO cm (RUN_MODE = "calibrate_straight" suggests a value)
RIGHT_WHEEL_SCALE = 1.0     # distance correction for a wheel of a different size (odometry only)
LEFT_POWER_FACTOR = 1.0     # motor strength: every power sent to the left motor is multiplied
RIGHT_POWER_FACTOR = 1.0    # by this (e.g. 0.95 to tone down a stronger right motor)
TRACK_WIDTH = 15            # TODO cm between the centres of the two drive wheels
RIGHT_TURN_FACTOR = 0.98     # TODO from RUN_MODE = "calibrate_turn"
LEFT_TURN_FACTOR = 1.0      # TODO from RUN_MODE = "calibrate_turn"
SENSOR_OFFSET = 4.7         # TODO cm the light sensors sit ahead of the axle
SENSOR_SEPARATION = 12.65   # TODO cm between the two light sensors

AXLE_TO_FRONT_CM = 19.0     # TODO axle to the frontmost point (funnel tips, paddle, ball)
BALL_FORWARD_CM = 10.0      # TODO axle to the steel ball (the only part that must stay on the table)
AXLE_TO_REAR_CM = 0.0       # axle to the back of the container (the gate): it lines up with the wheels
BODY_HALF_WIDTH_CM = 7.5    # half the body width
FRONT_HALF_WIDTH_CM = 9.5   # TODO half the width across the funnel tips
TOUCH_REACH_CM = 21.5       # TODO axle to the tip of the touch rod; must stick out past
                            # the front (the old file's 11 cm can't be right with
                            # the wheels at the back)
US_SIDE_OFFSET_CM = 9.0     # TODO robot's centre line to the ultrasonic sensor's face
US_FORWARD_CM = 7.0         # TODO how far the ultrasonic sits ahead of the axle
WALL_CLEARANCE_CM = 1.0     # gap to keep from any wall while turning
END_CLEARANCE_CM = 2.5      # gap left in front when stopping at a dead end
TILE = 30.48

START_X = 0.0
START_Y = 0.0
START_THETA = 0.0           # 0 = facing +y, 90 = facing +x

# Map limits from the brief (grid points): x in [-1, 8], y in [-1, 4]
MAP_MIN_X, MAP_MAX_X = -1, 8
MAP_MIN_Y, MAP_MAX_Y = -1, 4

# ---------------------------------------------------------------------------
# Street mapping (Phase 1)
# ---------------------------------------------------------------------------
STREET_ENTRY_HEADING = None  # None = work it out; or force 0/90/180/270
US_WALL_CM = 18.0            # ultrasonic reading below this = wall on the right
US_SAMPLES = 5
US_LATERAL_CORRECTION = True # use the right wall to correct sideways drift
US_SNAP_MAX_CM = 3.0
WALL_FOLLOW = True           # keep correcting sideways position off the right wall while driving
WALL_FOLLOW_PERIOD_S = 0.1
WALL_FOLLOW_GAIN = 0.3       # how much of each reading's correction to apply (0 to 1)
TOUCH_MARGIN_CM = 2.0        # extra distance driven past a cell centre to feel for a wall
MAX_STREET_CELLS = 40
PHASE1_STOP_MAPPING_AT_S = 85.0   # stop mapping and head home after this long

# ---------------------------------------------------------------------------
# Snow removal (Phase 2)
# ---------------------------------------------------------------------------
PADDLE_DPS = -360             # flip the sign if the wheel spins the wrong way
PADDLE_PARK_AFTER_STREET = True   # once out of the street, turn the paddle wheel on to its
                                  # starting angle and stop it there
PADDLE_DEG_PER_TURN = 360.0  # motor degrees for one full paddle-wheel turn (change if geared)
PADDLE_PARK_DPS = 180        # speed while parking the paddle wheel
PADDLE_STOP_IN_TURNS = True  # while turning in the street: park the paddle wheel at its
                             # starting angle so it can't hit the walls, then restart it
TURN_PADDLE_STOP_AT = 0.10   # start parking this far into a turn (0.10 = 10%)
TURN_PADDLE_RESUME_AT = 0.70 # spin again this far into the turn (0.70 = 70%)
TURN_PADDLE_PARK_DPS = 720   # parking speed during a turn (fast, so it's parked in time)
TURN_PADDLE_MIN_DEG = 30.0   # smaller turns (small corrections) don't stop the paddle
GATE_POWER = 35
GATE_OPEN_DEGREES = 90.0     # flip the sign if the gate opens the wrong way
GATE_TIMEOUT_S = 3.0
DROP_EDGE_GAP_CM = 1.5      # gap left between the back of the robot and the board edge
                             # (with the container's back at the wheels, this is also
                             # how far the wheels stay from the edge)
GATE_SPIN_WHILE_DUMPING = True   # spin the gate continuously outward while dumping, then
                                 # carry on round to its starting angle to close
GATE_SPIN_POWER = 40
WIGGLE_COUNT = 6
WIGGLE_CM = 2.0
GATE_OPEN_WAIT_S = 1.0
PHASE2_MAX_PASSES = 1        # 2 = go back for a second pass if time allows
SECOND_PASS_MIN_TIME_LEFT_S = 60.0
PHASE_TIME_LIMIT_S = 120.0
PHASE2_TURN_LATER_CM = 0.5   # Phase 2 corners: start each turn this much later (closer
                             # to the wall ahead), giving more room on the inside of the
                             # turn and less on the outside. Raise it if the inner side
                             # still comes close to the wall; lower it if the front does.
FLYING_LINE_CORRECTION = True    # Phase 2: correct on grid lines without stopping (the
                                 # robot works out its angle from when each sensor
                                 # crosses); the drop-off approach still squares up
FLY_MAX_GAP_CM = 4.0         # give up if the second sensor hasn't seen the line by then
SQUARE_LINES_BEFORE_DROP = 2 # on the way to the drop-off, stop and square up only on the
                             # last this-many lines (the rest are corrected on the move)
SQUARE_WHEN_REVERSING = True # backing up to the drop-off edge: stop each wheel on the
                             # line and square up one last time
TURN_COST = 1.5              # route planner: one 90 deg turn costs this many cells
NEAR_WALL_COST = 0.3         # route planner: extra cost of a square beside a box
TURN_NEAR_WALL_COST = 1.5    # route planner: extra cost of turning in a square near a box

# ---------------------------------------------------------------------------
# Driving (from Lab 4)
# ---------------------------------------------------------------------------
POSITION_TOLERANCE_CM = 0.5
MIN_LEG_CM = 3.0
SETTLE_AT_TARGET = True
AXIS_ORDER = "auto"

# Minimum powers raised to about 20 (from the teammate's tuning): lower powers
# don't overcome friction on the new robot.
DRIVE_POWER = 35            # driving speed OUTSIDE the street (both phases)
STREET_DRIVE_POWER = 35     # driving speed INSIDE the street (Phase 1 mapping, Phase 2 clearing)
REVERSE_POWER = 22
START_POWER = 18
ACCEL_STEP = 0.1
SLOW_DOWN_CM = 8.0
SLOW_POWER = 20
CREEP_POWER = 20
HEADING_KP = 1.4
CROSS_TRACK_KP = 1.8
MAX_CORRECTION = 8

# Anti-stall: if the wheels stop moving, add power in steps (teammate's idea)
STALL_CHECK_S = 0.35
STALL_MOVE_CM = 0.25
STALL_BOOST_STEP = 5
STALL_MAX_BOOST = 16

TURN_POWER = 26
TURN_MIN_POWER = 20
TURN_RAMP_DEG = 10.0
TURN_SLOW_DEG = 40.0
TURN_TOLERANCE_DEG = 0.5
TURN_COAST_DEG = 1.5
TURN_NUDGE_POWER = 22
TURN_NUDGE_SECONDS = 0.04
TURN_MAX_NUDGES = 12
TURN_SETTLE_SECONDS = 0.15
TURN_180_DIRECTION = 1       # preferred 180 direction when both sides are clear
TURN_STUCK_S = 0.6           # Phase 1: a turn that stops rotating this long hit a wall
TURN_UNSTICK_CM = 2.0        # how far to back off when a turn gets caught
TURN_TIMEOUT_S = 8.0         # per 90 degrees
TURN_STARTED_DEG = 5.0       # a turn counts as stuck only after it has started
ARC_TURNS = "auto"           # corners: "auto" = drive a curve when spinning in place
                             # can't clear the walls; True / False to force either
ARC_POWER = 24
ARC_RATIO_KP = 6.0           # how hard the inner wheel is kept on the curve
ARC_LEAD_DEG = 2.0

# Light sensors. TODO: check with RUN_MODE = "test_sensors". The teammate's file
# had the light ports the other way round (left = 1, right = 4): check which
# sensor is really in port 1.
WHITE_LEFT = 380             # replaced at startup when AUTO_WHITE is on
WHITE_RIGHT = 370
AUTO_WHITE = True            # read both sensors on white at the origin before moving
LINE_DROP = 130              # a reading this far below white counts as a black line
LIGHT_FILTER_SAMPLES = 3     # median of the last few readings (rejects dust)
PERP_LINE_TOLERANCE_CM = 7.0
ALIGN_POWER = 22
MAX_ALIGN_PIVOT_DEG = 12.0
APPLY_LATERAL_DRIFT = True
MAX_LATERAL_DRIFT_CM = 3.0
ALIGN_LEVER_RATIO = ((TRACK_WIDTH - SENSOR_SEPARATION) / 2.0) / SENSOR_SEPARATION
LINE_COOLDOWN_SECONDS = 0.8
ALIGN_TIMEOUT_SECONDS = 3.0
MOTION_TIMEOUT_SECONDS = 60.0
LOOP_SECONDS = 0.01

CALIBRATE_DIRECTION = "both"
CALIBRATE_ANGLE = 360.0
CALIBRATE_REPEATS = 3
CALIBRATE_BACKUP_CM = 8.0
CALIBRATE_SQUARE_POWER = 20
CALIBRATE_DISTANCE_TILES = 3

DISPLAY_POSITION = True

# ---------------------------------------------------------------------------
# Hardware
# ---------------------------------------------------------------------------
left_motor = Motor(LEFT_MOTOR_PORT)
right_motor = Motor(RIGHT_MOTOR_PORT)


def _apply_power_factor(motor, factor):
    """Scale every power sent to this drive motor (balances a stronger motor)."""
    if factor == 1.0:
        return
    raw_set_power = motor.set_power

    def set_power(power):
        raw_set_power(int(round(max(-100, min(100, power * factor)))))
    motor.set_power = set_power


_apply_power_factor(left_motor, LEFT_POWER_FACTOR)
_apply_power_factor(right_motor, RIGHT_POWER_FACTOR)
paddle_motor = Motor(PADDLE_MOTOR_PORT)
gate_motor = Motor(GATE_MOTOR_PORT)
right_light = EV3ColorSensor(RIGHT_LIGHT_PORT)
left_light = EV3ColorSensor(LEFT_LIGHT_PORT)
touch = TouchSensor(TOUCH_PORT)
ultrasonic = EV3UltrasonicSensor(ULTRASONIC_PORT)
wait_ready_sensors(True)

x, y, theta = START_X, START_Y, START_THETA
last_left = last_right = 0.0
left_distance = right_distance = travel = 0.0
odo_lock = Lock()
shutdown = Event()
display_paused = Event()

DIRS = {0: (0, 1), 90: (1, 0), 180: (0, -1), 270: (-1, 0)}


# ===========================================================================
# Odometry (Lab 4)
# ===========================================================================
def init_odometer():
    global x, y, theta, last_left, last_right
    global left_distance, right_distance, travel
    with odo_lock:
        left_motor.reset_encoder()
        right_motor.reset_encoder()
        gate_motor.reset_encoder()          # gate closed = 0
        paddle_motor.reset_encoder()        # paddle wheel's starting angle = 0
        last_left = left_motor.get_encoder()
        last_right = right_motor.get_encoder()
        x, y, theta = START_X, START_Y, START_THETA
        left_distance = right_distance = travel = 0.0
    line_gate.reset()
    shutdown.clear()


def encoder_heading_change(left_cm, right_cm):
    raw_angle = math.degrees((left_cm - right_cm) / TRACK_WIDTH)
    factor = RIGHT_TURN_FACTOR if raw_angle >= 0 else LEFT_TURN_FACTOR
    return raw_angle / factor


def update_odometer_locked():
    global x, y, theta, last_left, last_right
    global left_distance, right_distance, travel

    cur_left = left_motor.get_encoder()
    cur_right = right_motor.get_encoder()

    dl = math.radians(cur_left - last_left) * WHEEL_RADIUS
    dr = math.radians(cur_right - last_right) * WHEEL_RADIUS * RIGHT_WHEEL_SCALE
    last_left, last_right = cur_left, cur_right

    left_distance += dl
    right_distance += dr
    travel += (abs(dl) + abs(dr)) / 2.0

    center = (dl + dr) / 2.0
    turn = encoder_heading_change(dl, dr)
    mid = math.radians(theta + turn / 2.0)

    x += center * math.sin(mid)
    y += center * math.cos(mid)
    theta = (theta + turn) % 360.0


def update_odometer():
    with odo_lock:
        update_odometer_locked()


def motion_state():
    with odo_lock:
        return x, y, theta, left_distance, right_distance, travel


def float_motors():
    left_motor.float_motor()
    right_motor.float_motor()
    while True:
        update_odometer()
        time.sleep(0.01)


def odometer_loop():
    while not shutdown.is_set():
        update_odometer()
        time.sleep(LOOP_SECONDS)


def display_loop():
    while not shutdown.is_set():
        if DISPLAY_POSITION and not display_paused.is_set():
            px, py, heading = motion_state()[:3]
            print("x: %6.2f cm | y: %6.2f cm | theta: %5.1f deg"
                  % (px, py, heading % 360.0))
        time.sleep(0.5)


# ===========================================================================
# Light sensors (Lab 3 / Lab 4)
# ===========================================================================
_light_history = {}


def read_light(sensor):
    """R+G+B total, as the median of the last few readings."""
    rgb = sensor.get_value()
    if rgb is None or len(rgb) < 3 or any(v is None for v in rgb[:3]):
        return None
    total = float(sum(rgb[:3]))
    now = time.monotonic()
    hist, last = _light_history.get(id(sensor), (None, 0.0))
    if hist is None or now - last > 0.1:          # stale readings: start over
        hist = deque(maxlen=LIGHT_FILTER_SAMPLES)
    hist.append(total)
    _light_history[id(sensor)] = (hist, now)
    return sorted(hist)[len(hist) // 2]


light_stats = {"squared": 0, "aborted": 0, "missed": 0}


def calibrate_white():
    """Take the white level of each light sensor at the start (the origin is on white)."""
    global WHITE_LEFT, WHITE_RIGHT
    vals = {}
    for name, sensor in (("left", left_light), ("right", right_light)):
        readings = []
        for _ in range(10):
            rgb = sensor.get_value()
            if rgb is not None and len(rgb) >= 3 and all(v is not None for v in rgb[:3]):
                readings.append(float(sum(rgb[:3])))
            time.sleep(0.02)
        vals[name] = sorted(readings)[len(readings) // 2] if readings else None
    for name, v in vals.items():
        if v is None or v < LINE_DROP + 40:
            print("--> WARNING: %s light sensor reads %s on white; keeping the default"
                  " (is it over a line, or unplugged?)" % (name, v))
            continue
        if name == "left":
            WHITE_LEFT = v
        else:
            WHITE_RIGHT = v
    print("Light sensors on white: left %.0f, right %.0f -> a line is below %.0f / %.0f"
          % (WHITE_LEFT, WHITE_RIGHT, WHITE_LEFT - LINE_DROP, WHITE_RIGHT - LINE_DROP))


def print_light_stats(phase):
    print("%s light corrections: squared on %d lines, %d abandoned, %d missed"
          % (phase, light_stats["squared"], light_stats["aborted"], light_stats["missed"]))
    for k in light_stats:
        light_stats[k] = 0


def on_line(sensor):
    total = read_light(sensor)
    white = WHITE_LEFT if sensor is left_light else WHITE_RIGHT
    return None if total is None else total < (white - LINE_DROP)


class LineGate:
    def __init__(self):
        self.reset()

    def reset(self):
        self.ready_at = 0.0

    def ready(self, now):
        return now >= self.ready_at

    def crossed(self, now):
        self.ready_at = now + LINE_COOLDOWN_SECONDS


line_gate = LineGate()


# ===========================================================================
# Touch and ultrasonic sensors
# ===========================================================================
def touch_pressed():
    try:
        return bool(touch.is_pressed())
    except Exception:
        return False


def read_right_distance():
    """Median of a few ultrasonic readings, in cm (255 = nothing seen)."""
    readings = []
    for _ in range(US_SAMPLES):
        value = ultrasonic.get_cm()
        if value is not None and value > 0:
            readings.append(min(float(value), 255.0))
        time.sleep(0.03)
    if not readings:
        return 255.0
    readings.sort()
    return readings[len(readings) // 2]


# ===========================================================================
# Geometry helpers
# ===========================================================================
def wrap180(angle):
    return ((angle + 180.0) % 360.0) - 180.0


def grid_heading(heading):
    return int(round((heading % 360.0) / 90.0)) % 4 * 90


def heading_vector(heading):
    rad = math.radians(heading)
    return math.sin(rad), math.cos(rad)


def heading_error(target):
    return wrap180(target - motion_state()[2])


def bearing_to(target_x, target_y, state=None):
    state = state or motion_state()
    return math.degrees(math.atan2(target_x - state[0], target_y - state[1])) % 360.0


def leg_errors(target_x, target_y, heading, state=None):
    state = state or motion_state()
    hx, hy = heading_vector(heading)
    ex, ey = target_x - state[0], target_y - state[1]
    along = ex * hx + ey * hy
    lateral = -ex * hy + ey * hx
    return along, lateral


def cell_center(cell):
    return (cell[0] + 0.5) * TILE, (cell[1] + 0.5) * TILE


def cell_of(px, py):
    return int(math.floor(px / TILE)), int(math.floor(py / TILE))


def current_cell():
    px, py = motion_state()[:2]
    return cell_of(px, py)


def step(cell, heading):
    dx, dy = DIRS[grid_heading(heading)]
    return cell[0] + dx, cell[1] + dy


def in_bounds(cell):
    return (MAP_MIN_X <= cell[0] < MAP_MAX_X) and (MAP_MIN_Y <= cell[1] < MAP_MAX_Y)


def set_forward_coord(heading, value):
    """Overwrite the odometer's position along a grid heading."""
    global x, y
    h = grid_heading(heading)
    with odo_lock:
        update_odometer_locked()
        if h == 0:
            y = value
        elif h == 180:
            y = -value
        elif h == 90:
            x = value
        else:
            x = -value


def forward_coord(heading, state=None):
    state = state or motion_state()
    hx, hy = DIRS[grid_heading(heading)]
    return state[0] * hx + state[1] * hy


# ===========================================================================
# Turning geometry for a robot whose drive wheels are at the back
# ===========================================================================
def body_corner_reach():
    """Distance from the axle to the farthest front corner of the body (funnel tips)."""
    return math.hypot(AXLE_TO_FRONT_CM, FRONT_HALF_WIDTH_CM)


def corner_reach():
    """
    Farthest point that swings round while turning: the funnel tips or the
    touch rod, whichever sticks out more. The rod counts as touching a wall
    in Phase 2 just like the body does.
    """
    return max(body_corner_reach(), TOUCH_REACH_CM)


def turn_setback():
    """
    How far behind a square's centre the axle stops before turning 90 degrees
    when the square ahead is a wall. The front corners swing out to
    corner_reach() while turning, so the axle has to be far enough from the
    wall ahead; but the robot then sets off sideways-offset by the same amount
    in the new direction, so it can't be too far back either. The middle of
    that window leaves the same clearance on both sides.
    """
    too_close = corner_reach() + WALL_CLEARANCE_CM - TILE / 2
    if too_close <= 0:
        return 0.0
    too_far = TILE / 2 - WALL_CLEARANCE_CM - max(FRONT_HALF_WIDTH_CM, BODY_HALF_WIDTH_CM)
    return (too_close + too_far) / 2.0


def end_setback():
    """How far behind a square's centre the axle stops facing a wall (no turn)."""
    front = max(AXLE_TO_FRONT_CM, TOUCH_REACH_CM)     # the rod mustn't touch either
    return max(0.0, front + END_CLEARANCE_CM - TILE / 2)


def geometry_report():
    plan = turn_plan()
    for side, name in ((1, "right"), (-1, "left")):
        p = plan[side]
        method = "curve" if use_arc(side) else "spin in place"
        print("Corner turns (%s): spin in place leaves %.1f cm; curve (starts %.1f cm before"
              " the corner, radius %.1f cm) leaves %.1f cm -> using %s"
              % (name, p["spin_gap"], p["arc_back"], p["arc_radius"], p["arc_gap"], method))
        best = p["arc_gap"] if use_arc(side) else p["spin_gap"]
        if best < 0.5:
            print("WARNING: %s corner turns will touch the walls (gap %.1f cm). The robot is too"
                  " big for this street: shorten or narrow the front, or the touch rod." % (name, best))
    print("Touch rod: %.1f cm from the axle; the front is at %.1f cm"
          % (TOUCH_REACH_CM, AXLE_TO_FRONT_CM))
    if TOUCH_REACH_CM < AXLE_TO_FRONT_CM + 0.5:
        print("WARNING: the touch rod doesn't reach past the front: the body will hit walls"
              " before the rod does.")
    elif TOUCH_REACH_CM > AXLE_TO_FRONT_CM + 2.5:
        print("Note: the rod sticks out %.1f cm past the front; about 1 cm is enough, and a"
              " shorter rod gives more room when turning." % (TOUCH_REACH_CM - AXLE_TO_FRONT_CM))
    us_from_wall = TOUCH_REACH_CM - US_FORWARD_CM
    if not 6.0 <= us_from_wall <= TILE - 6.0:
        print("WARNING: when the rod touches, the ultrasonic is %.1f cm from the wall ahead, too"
              " near the edge of the corner square to read its right side reliably." % us_from_wall)
    if corner_reach() > TILE / 2 - WALL_CLEARANCE_CM:
        print("Note: the robot can't turn around inside the street, so it reverses out of"
              " dead ends.")


# Boxes the robot knows are there, used to check turns for clearance. Street
# squares are open space, so they are never in here (unlike the planner's
# "avoid" sets, which also keep the robot out of the street).
known_walls = set()

_body_points = []


def body_points():
    """Points around the robot's outline (forward, right) from the axle, plus the rod tip."""
    if not _body_points:
        f, r = AXLE_TO_FRONT_CM, AXLE_TO_REAR_CM
        hw, fw = BODY_HALF_WIDTH_CM, FRONT_HALF_WIDTH_CM
        for k in range(5):
            t = k / 4.0
            _body_points.append((f, -fw + 2 * fw * t))          # front edge (funnels)
            _body_points.append((-r + (f + r) * t, hw))         # right side
            _body_points.append((-r + (f + r) * t, -hw))        # left side
            _body_points.append((-r, -hw + 2 * hw * t))         # rear edge
        _body_points.append((TOUCH_REACH_CM, 0.0))              # touch rod tip
        if US_SIDE_OFFSET_CM > hw:                              # ultrasonic sticking out on the right
            _body_points.append((US_FORWARD_CM - 1.5, US_SIDE_OFFSET_CM))
            _body_points.append((US_FORWARD_CM + 1.5, US_SIDE_OFFSET_CM))
    return _body_points


def clearance_at(px, py, heading, walls):
    """Smallest gap in cm between the robot at this pose and a known box (negative = overlap)."""
    near = [c for c in walls
            if abs((c[0] + 0.5) * TILE - px) < 1.5 * TILE and abs((c[1] + 0.5) * TILE - py) < 1.5 * TILE]
    if not near:
        return float("inf")
    hx, hy = heading_vector(heading)
    rx, ry = hy, -hx
    best = float("inf")
    for f, s in body_points():
        qx, qy = px + f * hx + s * rx, py + f * hy + s * ry
        for c in near:
            x0, y0 = c[0] * TILE, c[1] * TILE
            dx = max(x0 - qx, 0.0, qx - x0 - TILE)
            dy = max(y0 - qy, 0.0, qy - y0 - TILE)
            if dx == 0.0 and dy == 0.0:
                d = -min(qx - x0, x0 + TILE - qx, qy - y0, y0 + TILE - qy)
            else:
                d = math.hypot(dx, dy)
            best = min(best, d)
    return best


def sweep_clearance(px, py, heading, angle, walls):
    """Smallest gap to a known box while turning `angle` degrees in place at (px, py)."""
    n = max(2, int(abs(angle) / 3.0) + 1)
    return min(clearance_at(px, py, heading + angle * i / (n - 1), walls) for i in range(n))


def side_free(cell, heading, blocked):
    nb = step(cell, heading)
    return in_bounds(nb) and nb not in blocked


def edge_setback():
    """How far behind a square's centre the axle stops facing the table edge,
    so the steel ball stays at least 2 cm from the edge (the body may overhang)."""
    return max(0.0, BALL_FORWARD_CM + 2.0 - TILE / 2)


_turn_later = 0.0            # set to PHASE2_TURN_LATER_CM during Phase 2


def leg_stop_point(cell, heading, next_heading, blocked):
    """Where the axle stops at the end of a leg into `cell`."""
    cx, cy = cell_center(cell)
    ahead = step(cell, heading)
    if in_bounds(ahead) and ahead not in blocked:
        return cx, cy
    if not in_bounds(ahead):
        back = edge_setback()
    else:
        back = end_setback() if next_heading is None else max(0.0, turn_setback() - _turn_later)
    hx, hy = DIRS[grid_heading(heading)]
    return cx - hx * back, cy - hy * back


# ===========================================================================
# Motion (Lab 4, with a stop check for the touch sensor)
# ===========================================================================
def stop():
    left_motor.set_power(0)
    right_motor.set_power(0)


class StallBoost:
    """Extra power, added in steps, while the wheels aren't moving."""
    def __init__(self):
        self.boost = 0
        self.last_t = time.monotonic()
        self.last_travel = motion_state()[5]

    def update(self):
        now = time.monotonic()
        trav = motion_state()[5]
        if abs(trav - self.last_travel) > STALL_MOVE_CM:
            self.last_travel, self.last_t, self.boost = trav, now, 0
        elif now - self.last_t >= STALL_CHECK_S:
            self.boost = min(self.boost + STALL_BOOST_STEP, STALL_MAX_BOOST)
            self.last_t = now
        return self.boost


def set_powers(left, right):
    left_motor.set_power(int(round(max(-100, min(100, left)))))
    right_motor.set_power(int(round(max(-100, min(100, right)))))


def drive_powers(target_heading, base_power, bias=0):
    err = heading_error(target_heading)
    corr = max(-MAX_CORRECTION, min(MAX_CORRECTION, HEADING_KP * err + bias))
    p_left = int(round(max(0, min(100, base_power + corr))))
    p_right = int(round(max(0, min(100, base_power - corr))))
    left_motor.set_power(p_left)
    right_motor.set_power(p_right)
    return p_left, p_right


def snap_to_line(target_heading, line_coord, pivot_deg, leg_distance):
    global x, y, theta
    h = int(round(target_heading)) % 360
    hx, hy = (round(v) for v in heading_vector(h))

    drift = 0.0
    if APPLY_LATERAL_DRIFT:
        tilt = -math.radians(pivot_deg * (1.0 + ALIGN_LEVER_RATIO))
        drift = leg_distance * math.sin(tilt)
        drift = max(-MAX_LATERAL_DRIFT_CM, min(MAX_LATERAL_DRIFT_CM, drift))

    with odo_lock:
        update_odometer_locked()
        if h in (0, 180):
            y = line_coord - hy * SENSOR_OFFSET
            x += drift * hy
        else:
            x = line_coord - hx * SENSOR_OFFSET
            y -= drift * hx
        theta = (h - pivot_deg * ALIGN_LEVER_RATIO) % 360.0
    return drift


_flying_lines = False        # on during Phase 2 (except the drop-off approach)
_square_near = None          # (x, y): within _square_radius of it, lines are squared up
_square_radius = 0.0         # properly even when _flying_lines is on
_in_street = False           # True while driving inside the street


def cruise_power():
    return STREET_DRIVE_POWER if _in_street else DRIVE_POWER


def flying_here(state):
    """On-the-move correction, unless close to where it must square up."""
    if not _flying_lines:
        return False
    if _square_near is not None:
        if math.hypot(state[0] - _square_near[0], state[1] - _square_near[1]) <= _square_radius:
            return False
    return True


def fly_snap(target_heading, line_coord, phi_deg, leg_distance):
    """
    Correct heading and position after both light sensors crossed a grid line
    while driving. phi_deg is the robot's real angle to the grid heading
    (positive = turned clockwise), worked out from the travel between the
    two sensors' crossings.
    """
    global x, y, theta
    h = int(round(target_heading)) % 360
    hx, hy = DIRS[h]
    rx, ry = hy, -hx
    phi = math.radians(phi_deg)
    with odo_lock:
        update_odometer_locked()
        true_heading = (h + phi_deg) % 360.0
        err = math.radians(wrap180(true_heading - theta))
        drift = 0.0
        if APPLY_LATERAL_DRIFT:
            drift = max(-MAX_LATERAL_DRIFT_CM, min(MAX_LATERAL_DRIFT_CM,
                                                   leg_distance * math.sin(err)))
        # At the second crossing the axle is this far behind the line.
        behind = SENSOR_OFFSET * math.cos(phi) - (SENSOR_SEPARATION / 2.0) * abs(math.sin(phi))
        if hx == 0:
            y = line_coord - hy * behind
            x += rx * drift
        else:
            x = line_coord - hx * behind
            y += ry * drift
        theta = true_heading
    return drift


def wall_follow_update(target_x, target_y, heading, always=False):
    """
    One ultrasonic reading while driving down the middle of a row of cells.
    Any box on the right has its face half a tile from the lane's centre line,
    so the reading tells us how far the robot sits from that line. Outside the
    street that's only trusted where a known box is on the right (otherwise
    the sensor may be seeing the end of a row of boxes at an angle);
    always=True is for mapping, where the street's right wall is always there.
    """
    global x, y
    if not always:
        px, py, th = motion_state()[:3]
        right_cell = step(cell_of(px, py), grid_heading(th) + 90)
        if right_cell not in known_walls:
            return
    d = ultrasonic.get_cm()
    if d is None or d <= 0 or d >= US_WALL_CM:
        return
    offset_right = 0.5 * TILE - (d + US_SIDE_OFFSET_CM)
    rx, ry = DIRS[(grid_heading(heading) + 90) % 360]
    with odo_lock:
        if rx != 0:
            measured = target_x + rx * offset_right
            if abs(measured - x) <= US_SNAP_MAX_CM * 2:
                x += WALL_FOLLOW_GAIN * (measured - x)
        else:
            measured = target_y + ry * offset_right
            if abs(measured - y) <= US_SNAP_MAX_CM * 2:
                y += WALL_FOLLOW_GAIN * (measured - y)


def drive_to(target_x, target_y, heading, light_correction=True, stop_check=None,
             wall_follow=False, flying=None):
    """
    Drive straight to a point. Returns "arrived", or "stopped" if stop_check()
    returned True on the way. Looks for a perpendicular grid line whenever the
    light sensors should be near one, and squares up on it (Lab 4). With
    wall_follow, the target must be a cell centre (lane centre line).
    """
    heading %= 360.0
    h_int = int(round(heading)) % 360
    if light_correction and (h_int not in (0, 90, 180, 270) or abs(heading - h_int) > 0.5):
        raise ValueError("Light correction needs a grid heading, got %.1f" % heading)
    is_y_axis = h_int in (0, 180)
    fwd_sign = 1 if h_int in (0, 90) else -1

    def fwd(s):
        return s[1] if is_y_axis else s[0]

    state = motion_state()
    started = time.monotonic()
    segment_start_fwd = fwd(state)
    current_base_power = float(START_POWER)
    align = None
    watch = None                         # darkest readings while passing a grid line
    next_wall_read = 0.0
    if not (WALL_FOLLOW and grid_heading(heading) == int(round(heading)) % 360):
        wall_follow = False
    stall = StallBoost()

    try:
        while True:
            now = time.monotonic()
            if wall_follow and align is None and now >= next_wall_read:
                wall_follow_update(target_x, target_y, heading, always=(wall_follow == "always"))
                next_wall_read = now + WALL_FOLLOW_PERIOD_S
            state = motion_state()

            if stop_check is not None and stop_check():
                return "stopped"
            if now - started >= MOTION_TIMEOUT_SECONDS:
                raise RuntimeError("Forward movement timed out")

            along, lateral = leg_errors(target_x, target_y, heading, state)
            if (align is None or align["fly"]) and along <= 0:
                return "arrived"

            l_on = r_on = False
            sensor_fwd = fwd(state) + fwd_sign * SENSOR_OFFSET
            nearest_perp = round(sensor_fwd / TILE) * TILE
            near_line = abs(sensor_fwd - nearest_perp) <= PERP_LINE_TOLERANCE_CM
            if align is not None or (light_correction and near_line and line_gate.ready(now)):
                tl, tr = read_light(left_light), read_light(right_light)
                l_on = tl is not None and tl < WHITE_LEFT - LINE_DROP
                r_on = tr is not None and tr < WHITE_RIGHT - LINE_DROP
                if align is None:
                    if watch is None or watch["line"] != nearest_perp:
                        watch = {"line": nearest_perp, "L": 1e9, "R": 1e9, "seen": False,
                                 "side": sensor_fwd < nearest_perp}
                    watch["L"] = min(watch["L"], tl if tl is not None else 1e9)
                    watch["R"] = min(watch["R"], tr if tr is not None else 1e9)
            elif watch is not None and not near_line:
                crossed = (sensor_fwd < watch["line"]) != watch["side"]
                if crossed and not watch["seen"]:
                    light_stats["missed"] += 1
                    print("--> Light sensors missed the line at %.1f cm (darkest: left %.0f,"
                          " right %.0f; a line needs below %.0f / %.0f)"
                          % (watch["line"], watch["L"], watch["R"],
                             WHITE_LEFT - LINE_DROP, WHITE_RIGHT - LINE_DROP))
                watch = None

            if align is None and (l_on or r_on):
                if watch is not None:
                    watch["seen"] = True
                align = {
                    "L": l_on, "R": r_on,
                    "line": nearest_perp,
                    "theta": state[2],
                    "time": now,
                    "leg_distance": abs(fwd(state) - segment_start_fwd),
                    "fly": flying if flying is not None else flying_here(state),
                    "trav": state[5],
                    "first": "L" if (l_on and not r_on) else ("R" if (r_on and not l_on) else "both"),
                }

            boost = stall.update()
            if align is not None and align["fly"]:
                # Correct without stopping: keep driving and time the second sensor.
                align["L"] = align["L"] or l_on
                align["R"] = align["R"] or r_on
                gap = state[5] - align["trav"]
                if align["L"] and align["R"]:
                    sin_phi = max(-0.5, min(0.5, gap / SENSOR_SEPARATION))
                    phi = math.degrees(math.asin(sin_phi))
                    if align["first"] == "R":
                        phi = -phi
                    elif align["first"] == "both":
                        phi = 0.0
                    drift = fly_snap(heading, align["line"], phi, align["leg_distance"])
                    print("--> Line at %.1f cm (on the move): angle %+.1f deg, drift %+.2f cm"
                          % (align["line"], phi, drift))
                    light_stats["squared"] += 1
                    segment_start_fwd = fwd(motion_state())
                    line_gate.crossed(now)
                    align = None
                elif gap > FLY_MAX_GAP_CM:
                    print("--> Only one light sensor saw the line; no correction")
                    light_stats["aborted"] += 1
                    line_gate.crossed(now)
                    align = None
            if align is None or align["fly"]:
                cruise = cruise_power()
                current_base_power = min(float(cruise), current_base_power + ACCEL_STEP)
                arrive_cap = SLOW_POWER + (cruise - SLOW_POWER) * min(1.0, along / SLOW_DOWN_CM)
                drive_powers(heading, min(current_base_power, arrive_cap) + boost,
                             bias=-CROSS_TRACK_KP * lateral)
            else:
                align["L"] = align["L"] or l_on
                align["R"] = align["R"] or r_on
                left_motor.set_power(0 if align["L"] else ALIGN_POWER + boost)
                right_motor.set_power(0 if align["R"] else ALIGN_POWER + boost)
                pivot = wrap180(state[2] - align["theta"])

                if align["L"] and align["R"]:
                    stop()
                    time.sleep(0.05)
                    pivot = wrap180(motion_state()[2] - align["theta"])
                    drift = snap_to_line(heading, align["line"], pivot, align["leg_distance"])
                    print("--> Line at %.1f cm: angle %+.1f deg, drift %+.2f cm"
                          % (align["line"], -pivot * (1.0 + ALIGN_LEVER_RATIO), drift))
                    light_stats["squared"] += 1
                    segment_start_fwd = fwd(motion_state())
                    line_gate.crossed(time.monotonic())
                    align = None
                    current_base_power = float(START_POWER)

                elif ((now - align["time"] >= ALIGN_TIMEOUT_SECONDS)
                      or abs(pivot) > MAX_ALIGN_PIVOT_DEG):
                    print("--> Alignment aborted (false line or slant). If this happens a lot,"
                          " check the light sensor ports with test_sensors.")
                    light_stats["aborted"] += 1
                    line_gate.crossed(now)
                    align = None

            time.sleep(LOOP_SECONDS)
    finally:
        stop()


def settle_on_target(target_x, target_y, heading):
    for _ in range(3):
        stop()
        time.sleep(0.1)
        along = leg_errors(target_x, target_y, heading)[0]
        if abs(along) <= POSITION_TOLERANCE_CM:
            return
        direction = 1 if along > 0 else -1
        if direction > 0 and touch_pressed():
            return                       # never creep forward into a wall
        started = time.monotonic()
        stall = StallBoost()
        try:
            while time.monotonic() - started < 1.5:
                if leg_errors(target_x, target_y, heading)[0] * direction <= 0:
                    break
                if direction > 0 and touch_pressed():
                    break
                p = direction * (CREEP_POWER + stall.update())
                set_powers(p, p)
                time.sleep(LOOP_SECONDS)
        finally:
            stop()


def reverse_to(target_x, target_y, heading, lane=None, lane_always=False, line_snap=False,
               square=False):
    """
    Back up in a straight line to a point behind the robot while facing
    `heading`. Steers toward the line through the target, like drive_to.
    With `lane` (any point on the street's centre line), it also corrects its
    sideways position off the right wall as it goes. With line_snap, each grid
    line the light sensors cross resets how far along it is (used for the
    drop-off, where it has to stop right at the board edge). With square, it
    also stops the wheel whose sensor reaches the line first and backs the
    other one onto it, so the robot ends up square to the line.
    """
    started = time.monotonic()
    base = float(START_POWER)
    stall = StallBoost()
    next_wall_read = 0.0
    snapped_lines = set()
    grid_h = grid_heading(heading)
    start_fwd = forward_coord(grid_h)
    align = None
    try:
        while True:
            now = time.monotonic()
            if align is not None:
                along = leg_errors(target_x, target_y, heading)[0]
                if along >= 0:
                    break                        # never back past the target
                l_on, r_on = on_line(left_light), on_line(right_light)
                align["L"] = align["L"] or l_on
                align["R"] = align["R"] or r_on
                boost = stall.update()
                pivot = wrap180(motion_state()[2] - align["theta"])
                if align["L"] and align["R"]:
                    stop()
                    time.sleep(0.05)
                    pivot = wrap180(motion_state()[2] - align["theta"])
                    leg = abs(forward_coord(grid_h) - start_fwd)
                    snap_to_line(heading, align["line"], pivot, -leg)
                    print("--> Squared on the line at %.1f cm while reversing (angle %+.1f deg)"
                          % (abs(align["line"]), -pivot * (1.0 + ALIGN_LEVER_RATIO)))
                    light_stats["squared"] += 1
                    align = None
                    base = float(START_POWER)
                elif now - align["time"] >= ALIGN_TIMEOUT_SECONDS or abs(pivot) > MAX_ALIGN_PIVOT_DEG:
                    print("--> Reverse squaring aborted; distance correction only")
                    light_stats["aborted"] += 1
                    align = None
                else:
                    left_motor.set_power(0 if align["L"] else -(ALIGN_POWER + boost))
                    right_motor.set_power(0 if align["R"] else -(ALIGN_POWER + boost))
                    time.sleep(LOOP_SECONDS)
                    continue
            if line_snap:
                sensor_fwd = forward_coord(grid_h) + SENSOR_OFFSET
                line = round(sensor_fwd / TILE) * TILE
                if (abs(sensor_fwd - line) <= PERP_LINE_TOLERANCE_CM and line not in snapped_lines
                        and (on_line(left_light) or on_line(right_light))):
                    l_on, r_on = on_line(left_light), on_line(right_light)
                    set_forward_coord(grid_h, line - SENSOR_OFFSET)
                    snapped_lines.add(line)
                    if square and not (l_on and r_on):
                        align = {"line": line, "L": l_on, "R": r_on,
                                 "theta": motion_state()[2], "time": now}
                        continue
                    light_stats["squared"] += 1
                    print("--> Line at %.1f cm while reversing: distance corrected" % abs(line))
            if lane is not None and WALL_FOLLOW and now >= next_wall_read:
                wall_follow_update(lane[0], lane[1], heading, always=lane_always)
                next_wall_read = now + WALL_FOLLOW_PERIOD_S
            along, lateral = leg_errors(target_x, target_y, heading)
            if along >= 0:
                break
            if time.monotonic() - started >= MOTION_TIMEOUT_SECONDS:
                raise RuntimeError("Reverse movement timed out")
            base = min(float(REVERSE_POWER), base + ACCEL_STEP)
            cap = SLOW_POWER + (REVERSE_POWER - SLOW_POWER) * min(1.0, -along / SLOW_DOWN_CM)
            p = min(base, cap) + stall.update()
            # Going backwards, the sideways correction steers the other way.
            corr = HEADING_KP * heading_error(heading) + CROSS_TRACK_KP * lateral
            corr = max(-MAX_CORRECTION, min(MAX_CORRECTION, corr))
            set_powers(-p + corr, -p - corr)
            time.sleep(LOOP_SECONDS)
    finally:
        stop()
    if SETTLE_AT_TARGET:
        settle_on_target(target_x, target_y, heading)


def drive_leg(target_x, target_y, heading, light_correction=True, wall_follow=False):
    """Drive to a point; stops early if the touch rod hits something."""
    result = drive_to(target_x, target_y, heading, light_correction=light_correction,
                      wall_follow=wall_follow, stop_check=touch_pressed)
    if result == "stopped":
        print("--> Touch rod hit something; stopping this leg here")
        return
    if SETTLE_AT_TARGET:
        settle_on_target(target_x, target_y, heading)


turn_coast = {1: TURN_COAST_DEG, -1: TURN_COAST_DEG}


def turn_by(angle, abort_if_stuck=False):
    """
    Turn in place (wheels in opposite directions). Positive = clockwise.
    With abort_if_stuck, gives up and returns False if the robot stops
    rotating (front pressed against a wall) instead of pushing harder.
    """
    sign = 1 if angle > 0 else -1
    if abs(angle) <= TURN_TOLERANCE_DEG:
        stop()
        return True

    update_odometer()
    start_state = motion_state()

    def turned():
        s = motion_state()
        return encoder_heading_change(s[3] - start_state[3], s[4] - start_state[4])

    lead = turn_coast[sign]
    started = time.monotonic()
    stall = StallBoost()
    guard = PaddleTurnGuard(angle)
    progress_at, progress_deg = started, 0.0
    unsticks = 0
    timeout = TURN_TIMEOUT_S * max(1.0, abs(angle) / 90.0)   # 360s get four times as long
    try:
        powered = False
        while True:
            done = turned() * sign
            remaining = abs(angle) - done
            guard.update(done / abs(angle))
            if remaining <= lead:
                break
            now = time.monotonic()
            if now - started >= timeout:
                print("--> WARNING: turn gave up %.0f deg short" % remaining)
                return False
            # "Stuck" only counts once the turn has got going: a slow start is
            # friction (the stall boost handles it), not a wall.
            moving = done > TURN_STARTED_DEG
            if done - progress_deg > 1.0:
                progress_at, progress_deg = now, done
            elif not moving:
                # Never got going even with the stall boost: blocked from the start.
                if abort_if_stuck and now - started > 3 * TURN_STUCK_S:
                    print("--> Turn blocked from the start")
                    return False
            elif abort_if_stuck and now - progress_at > TURN_STUCK_S:
                print("--> Turn blocked after %.0f deg" % done)
                return False
            elif now - progress_at > 2 * TURN_STUCK_S and unsticks < 3:
                # Front caught on a wall: back off a little and keep turning.
                print("--> Turn caught on something; backing off %.0f cm" % TURN_UNSTICK_CM)
                stop()
                move_straight(-TURN_UNSTICK_CM)
                unsticks += 1
                progress_at = time.monotonic()
            ramp = min(1.0, max(0.0, done) / TURN_RAMP_DEG)
            slow = min(1.0, remaining / TURN_SLOW_DEG)
            boost = 0 if (abort_if_stuck and moving) else stall.update()
            p = int(round(TURN_MIN_POWER + (TURN_POWER - TURN_MIN_POWER) * min(ramp, slow)
                          + boost))
            left_motor.set_power(sign * p)
            right_motor.set_power(-sign * p)
            powered = True
            time.sleep(0.005)

        cut_at = turned()
        stop()
        time.sleep(TURN_SETTLE_SECONDS)
        coast = (turned() - cut_at) * sign
        if powered and abs(angle) > lead + 5.0:
            turn_coast[sign] = max(0.0, min(15.0, 0.5 * lead + 0.5 * coast))

        pulse = TURN_NUDGE_SECONDS
        for _ in range(TURN_MAX_NUDGES):
            remaining = angle - turned()
            if abs(remaining) <= TURN_TOLERANCE_DEG:
                break
            s = 1 if remaining > 0 else -1
            left_motor.set_power(s * TURN_NUDGE_POWER)
            right_motor.set_power(-s * TURN_NUDGE_POWER)
            time.sleep(pulse)
            stop()
            time.sleep(0.08)
            after = angle - turned()
            if after * s < -TURN_TOLERANCE_DEG:
                pulse = max(0.01, pulse / 2.0)
            elif abs(remaining - after) < 0.4 * abs(remaining):
                pulse = min(0.25, pulse * 1.6)
    finally:
        stop()
        guard.finish()
    return True


def minimal_turn(target_heading):
    err = heading_error(target_heading)
    if abs(abs(err) - 180.0) < 1.0:
        return 180.0 * TURN_180_DIRECTION
    return err


def turn_to_heading(target_heading):
    turn_by(minimal_turn(target_heading))


PIVOT_SEARCH_CM = 8          # how far along its lane the robot may shift to turn clear


def turn_safely(target_heading, blocked=frozenset()):
    """
    Turn in place, checking the robot's whole outline (body, funnels, rod)
    against the known boxes all the way round. If the turn would hit one, the
    robot first shifts forward or back along its lane to the nearest spot
    where the turn is clear. A 180 goes whichever way is clear.
    `blocked` is only used to keep forward shifts out of squares to avoid.
    """
    err = heading_error(target_heading)
    if abs(err) <= TURN_TOLERANCE_DEG:
        return
    px, py, th = motion_state()[:3]
    hx, hy = heading_vector(th)
    if abs(abs(err) - 180.0) < 1.0:
        angles = [180.0 * TURN_180_DIRECTION, -180.0 * TURN_180_DIRECTION]
    else:
        angles = [err]
    ahead = step(cell_of(px, py), th)
    can_go_forward = in_bounds(ahead) and ahead not in blocked
    offsets = [0]
    for d in range(1, PIVOT_SEARCH_CM + 1):
        offsets += [-d, d] if can_go_forward else [-d]

    choice, best = None, None
    for d in offsets:
        qx, qy = px + d * hx, py + d * hy
        if d and clearance_at(qx, qy, th, known_walls) < WALL_CLEARANCE_CM:
            continue
        for ang in angles:
            c = sweep_clearance(qx, qy, th, ang, known_walls)
            if best is None or c > best[0]:
                best = (c, d, ang, qx, qy)
            if c >= WALL_CLEARANCE_CM:
                choice = (c, d, ang, qx, qy)
                break
        if choice:
            break
    if choice is None and abs(abs(err) - 90.0) < 1.0:
        # No room to spin: back up along the lane (the way it came) and turn on a curve.
        side = 1 if err > 0 else -1
        radius = turn_plan()[side]["arc_radius"]
        for back in range(0, 31, 2):
            ax, ay = px - back * hx, py - back * hy
            if back and clearance_at(ax, ay, th, known_walls) < WALL_CLEARANCE_CM:
                break
            g = arc_clearance(ax, ay, th, side, radius, known_walls)
            if g >= WALL_CLEARANCE_CM and g > best[0]:
                print("--> No room to spin here; backing up %d cm and turning on a curve" % back)
                if back:
                    reverse_to(ax, ay, th)
                arc_turn(side)
                turn_by(heading_error(target_heading))
                return
    if choice is None:
        choice = best
        if best[0] < 0.5:
            print("--> WARNING: no clear spot for this turn (best gap %.1f cm)" % best[0])
    _, d, ang, qx, qy = choice
    if d:
        print("--> Shifting %+.0f cm along the lane so the turn is clear" % d)
        settle_on_target(qx, qy, th)
    turn_by(ang)


# ===========================================================================
# Curved corner turns
#
# With the wheels at the back, spinning in place swings the funnels and rod
# out in a big circle. If that circle can't fit in the street, the robot turns
# corners the way a car does: it starts the turn earlier and drives a curve.
# The best start point and curve size are worked out at startup from the
# robot's measurements, by checking the robot's outline against the walls of
# a standard corner.
# ===========================================================================
_turn_plan = {}


def corner_boxes(side):
    """Boxes around a corner square (0,0): the robot comes up from below heading +y
    and leaves to the right (side=+1) or left (side=-1)."""
    street = {(0, 0), (0, -1), (0, -2), (side, 0), (2 * side, 0)}
    return {(i, j) for i in range(-3, 4) for j in range(-3, 3)} - street


def arc_pose(ax, ay, h, side, radius, frac=1.0):
    """Axle pose after driving `frac` of a 90-degree curve of `radius` from (ax, ay, h)."""
    rx, ry = heading_vector(h + 90)
    cx, cy = ax + side * radius * rx, ay + side * radius * ry
    th = math.radians(90.0 * frac * side)
    vx, vy = ax - cx, ay - cy
    return (cx + vx * math.cos(th) + vy * math.sin(th),
            cy - vx * math.sin(th) + vy * math.cos(th),
            (h + 90.0 * frac * side) % 360.0)


def arc_clearance(ax, ay, h, side, radius, walls, stop_below=-1e9):
    gap = float("inf")
    for k in range(31):
        px, py, hh = arc_pose(ax, ay, h, side, radius, k / 30.0)
        gap = min(gap, clearance_at(px, py, hh, walls))
        if gap < stop_below:
            break
    return gap


def turn_plan():
    """Best spin-in-place and best curved turn for this robot, for each side."""
    if _turn_plan:
        return _turn_plan
    cx, cy = cell_center((0, 0))
    for side in (1, -1):
        walls = corner_boxes(side)
        spin = max((sweep_clearance(cx, cy - s / 2.0, 0.0, 90.0 * side, walls), s / 2.0)
                   for s in range(0, 25))
        best = (-1e9, 0.0, 0.0)
        for s in range(0, 34, 2):
            for r in range(0, 34, 2):
                g = arc_clearance(cx, cy - s, 0.0, side, r, walls, stop_below=best[0])
                if g > best[0]:
                    best = (g, float(s), float(r))
        _, s0, r0 = best
        for s in [s0 + d / 2.0 for d in range(-4, 5)]:
            for r in [r0 + d / 2.0 for d in range(-4, 5)]:
                if s < 0 or r < 0:
                    continue
                g = arc_clearance(cx, cy - s, 0.0, side, r, walls, stop_below=best[0])
                if g > best[0]:
                    best = (g, s, r)
        _turn_plan[side] = {"spin_gap": spin[0], "spin_back": spin[1],
                            "arc_gap": best[0], "arc_back": best[1], "arc_radius": best[2]}
    return _turn_plan


def use_arc(side):
    if ARC_TURNS in (True, False):
        return ARC_TURNS
    p = turn_plan()[side]
    return p["spin_gap"] < WALL_CLEARANCE_CM and p["arc_gap"] > p["spin_gap"] + 0.3


def arc_start(cell, h, side):
    """Where the axle starts a curved turn out of `cell` (on the lane's centre line)."""
    back = turn_plan()[side]["arc_back"]
    cx, cy = cell_center(cell)
    hx, hy = DIRS[grid_heading(h)]
    return cx - hx * back, cy - hy * back


def corner_method(cell, h, next_h, walls):
    """
    How to turn at a corner `cell` from h to next_h: ("arc", start, end, side)
    or ("spin", turning_spot). Compares spinning in place (where the robot can
    stop, or a little further back) with a curve, allowing for a couple of cm
    of driving error, and picks whichever leaves more room.
    """
    spot = leg_stop_point(cell, h, next_h, walls)
    turn = wrap180(next_h - h)
    side = 1 if turn > 0 else -1
    if abs(abs(turn) - 90.0) >= 1.0 or ARC_TURNS is False:
        return ("spin", spot)
    hx, hy = DIRS[grid_heading(h)]
    spin_gap = max(sweep_clearance(spot[0] - d * hx, spot[1] - d * hy, h, turn, known_walls)
                   for d in range(0, PIVOT_SEARCH_CM + 1, 2))
    if spin_gap >= 3.0 and ARC_TURNS != True:
        return ("spin", spot)
    radius = turn_plan()[side]["arc_radius"]
    rx, ry = DIRS[(grid_heading(h) + 90) % 360]
    a0x, a0y = arc_start(cell, h, side)
    best = None
    for d in range(-6, 7, 2):
        ax, ay = a0x + d * hx, a0y + d * hy
        # the start must not be past the stopping spot (wall or table edge ahead)
        if (ax - spot[0]) * hx + (ay - spot[1]) * hy > 0.5:
            continue
        g = min(arc_clearance(ax, ay, h, side, radius, known_walls, stop_below=-5),
                arc_clearance(ax + 2 * hx, ay + 2 * hy, h, side, radius, known_walls, stop_below=-5),
                arc_clearance(ax - 1.5 * rx, ay - 1.5 * ry, h, side, radius, known_walls, stop_below=-5),
                arc_clearance(ax + 1.5 * rx, ay + 1.5 * ry, h, side, radius, known_walls, stop_below=-5))
        if best is None or g > best[0]:
            best = (g, ax, ay)
    if best and (ARC_TURNS == True or best[0] > spin_gap + 0.3):
        _, ax, ay = best
        ax, ay = ax + _turn_later * hx, ay + _turn_later * hy
        ex, ey, _ = arc_pose(ax, ay, h, side, radius)
        return ("arc", (ax, ay), (ex, ey), side)
    return ("spin", spot)


def arc_turn(side, direction=1, angle=90.0, abort_if_stuck=False):
    """
    Drive a curve until the heading has changed by `angle` degrees (right if
    side=+1, left if -1). direction=-1 drives the same curve backwards, which
    undoes a curve driven forwards. Returns the angle actually turned (less
    than `angle` if abort_if_stuck stopped it against a wall).
    """
    radius = turn_plan()[side]["arc_radius"]
    k = (radius - TRACK_WIDTH / 2.0) / (radius + TRACK_WIDTH / 2.0)   # inner/outer wheel speed
    s0 = motion_state()
    started = time.monotonic()
    progress_at, progress_trav = started, s0[5]
    guard = PaddleTurnGuard(angle)

    def wheel_dists():
        s = motion_state()
        dl, dr = s[3] - s0[3], s[4] - s0[4]
        return (dl, dr) if side > 0 else (dr, dl)       # (outer, inner)

    def turned():
        s = motion_state()
        return encoder_heading_change(s[3] - s0[3], s[4] - s0[4]) * side * direction

    try:
        while True:
            done = turned()
            guard.update(done / angle)
            if done >= angle - ARC_LEAD_DEG:
                break
            now = time.monotonic()
            trav = motion_state()[5]
            if trav - progress_trav > STALL_MOVE_CM:
                progress_at, progress_trav = now, trav
            elif now - progress_at > TURN_STUCK_S and (done > TURN_STARTED_DEG
                                                       or now - started > 3 * TURN_STUCK_S):
                if abort_if_stuck:
                    print("--> Curve blocked after %.0f deg" % done)
                    return done
                if now - progress_at > 4 * TURN_STUCK_S:
                    print("--> WARNING: curve stuck, finishing the turn in place")
                    break
            if now - started > MOTION_TIMEOUT_SECONDS:
                raise RuntimeError("Curved turn timed out")
            outer, inner = wheel_dists()
            err = (k * outer - inner) * direction                # inner wheel lagging = positive
            slow = min(1.0, (angle - done) / 20.0)
            p_out = TURN_MIN_POWER + (ARC_POWER - TURN_MIN_POWER) * slow
            p_in = k * p_out + ARC_RATIO_KP * err
            p_out, p_in = direction * p_out, direction * max(-p_out, min(p_out, p_in))
            if side > 0:
                set_powers(p_out, p_in)
            else:
                set_powers(p_in, p_out)
            time.sleep(LOOP_SECONDS)
    finally:
        stop()
        guard.finish()
    time.sleep(TURN_SETTLE_SECONDS)
    rest = (angle - turned()) * side * direction
    turn_by(rest)                                       # tidy up the last few degrees
    return angle


def drive_along_lane(tx, ty, heading, wall_follow=True):
    """Forward or backward along the current lane to a point on it."""
    if leg_errors(tx, ty, heading)[0] >= -POSITION_TOLERANCE_CM:
        drive_leg(tx, ty, heading, wall_follow=wall_follow)
    else:
        reverse_to(tx, ty, heading, lane=(tx, ty) if wall_follow else None)


def move_straight(dist_cm, power=CREEP_POWER, timeout=5.0):
    """Drive a short distance without steering. Negative = backwards."""
    if abs(dist_cm) <= 0.2:
        return
    sign = 1 if dist_cm > 0 else -1
    start_travel = motion_state()[5]
    started = time.monotonic()
    stall = StallBoost()
    try:
        while (motion_state()[5] - start_travel < abs(dist_cm)
               and time.monotonic() - started < timeout):
            p = sign * (power + stall.update())
            set_powers(p, p)
            time.sleep(LOOP_SECONDS)
    finally:
        stop()
    time.sleep(0.15)


def back_up(distance):
    move_straight(-distance)


def plan_axis_order(target_x, target_y):
    state = motion_state()
    dx, dy = target_x - state[0], target_y - state[1]

    if abs(dx) <= MIN_LEG_CM:
        return ("y", "x")
    if abs(dy) <= MIN_LEG_CM:
        return ("x", "y")
    if AXIS_ORDER != "auto":
        return AXIS_ORDER

    legs = {"x": (dx, 90.0 if dx > 0 else 270.0), "y": (dy, 0.0 if dy > 0 else 180.0)}

    def total_turn(order):
        h, total = state[2], 0.0
        for axis in order:
            rem, leg_heading = legs[axis]
            if abs(rem) > MIN_LEG_CM:
                total += abs(wrap180(leg_heading - h))
                h = leg_heading
        return total

    return min((("x", "y"), ("y", "x")), key=total_turn)


def travel_to_safest(target_x, target_y):
    """Lab 4's L-shaped move: one axis, then the other."""
    prev_x, prev_y = motion_state()[:2]
    order = plan_axis_order(target_x, target_y)
    for axis in order:
        state = motion_state()
        if axis == "x":
            rem = target_x - state[0]
            heading = 90.0 if rem > 0 else 270.0
            leg_end = (target_x, prev_y if axis == order[0] else target_y)
        else:
            rem = target_y - state[1]
            heading = 0.0 if rem > 0 else 180.0
            leg_end = (prev_x if axis == order[0] else target_x, target_y)
        if abs(rem) <= MIN_LEG_CM:
            continue
        turn_safely(heading)
        drive_leg(leg_end[0], leg_end[1], heading)


# ===========================================================================
# Paddle wheel and rear gate
# ===========================================================================
_paddle_wanted = False       # True while the paddle wheel is meant to be spinning


def paddle_on():
    global _paddle_wanted
    print("--> Paddle wheel ON")
    _paddle_wanted = True
    paddle_motor.set_dps(PADDLE_DPS)


def paddle_off():
    global _paddle_wanted
    _paddle_wanted = False
    paddle_motor.set_dps(0)
    paddle_motor.set_power(0)


class PaddleTurnGuard:
    """
    During a turn: about 10% in, keep the paddle wheel turning the way it
    spins until it's at its starting angle and stop it there (so it can't
    catch the far wall); about 70% in, start it spinning again. Call
    update(fraction_done) every loop and finish() when the turn ends.
    """
    def __init__(self, angle):
        self.active = (PADDLE_STOP_IN_TURNS and _paddle_wanted
                       and abs(angle) >= TURN_PADDLE_MIN_DEG)
        self.state = "spinning"
        self.sign = 1 if PADDLE_DPS >= 0 else -1
        self.target = None

    def update(self, fraction):
        if not self.active:
            return
        if self.state == "spinning" and fraction >= TURN_PADDLE_STOP_AT:
            pos = paddle_motor.get_encoder() * self.sign
            turn = PADDLE_DEG_PER_TURN
            self.target = (math.floor(pos / turn) + 1) * turn   # next full turn ahead
            # Position control: the motor itself slows and stops exactly on the
            # starting angle, then holds it there.
            paddle_motor.set_limits(dps=TURN_PADDLE_PARK_DPS)
            paddle_motor.set_position(self.sign * self.target)
            self.state = "parking"
        if self.state == "parking":
            if paddle_motor.get_encoder() * self.sign >= self.target - 3:
                self.state = "parked"
        if self.state in ("parking", "parked") and fraction >= TURN_PADDLE_RESUME_AT:
            if self.state == "parking":
                print("--> Paddle wheel wasn't parked in time (raise TURN_PADDLE_PARK_DPS)")
            self.finish()

    def finish(self):
        if self.active and self.state != "spinning" and _paddle_wanted:
            paddle_motor.set_dps(PADDLE_DPS)
        self.state = "spinning"
        self.active = False


def paddle_park():
    """Keep turning the paddle wheel the way it spins until it's back at its
    starting angle, then stop it there."""
    sign = 1 if PADDLE_DPS >= 0 else -1
    turn = PADDLE_DEG_PER_TURN
    pos = paddle_motor.get_encoder() * sign
    target = (math.floor(pos / turn) + 1) * turn          # next full turn ahead
    print("--> Parking the paddle wheel")
    paddle_motor.set_limits(dps=PADDLE_PARK_DPS)
    paddle_motor.set_position(sign * target)      # stops exactly on the starting angle
    t0 = time.monotonic()
    try:
        while paddle_motor.get_encoder() * sign < target - 3:
            if time.monotonic() - t0 > 4.0:
                print("--> WARNING: paddle wheel didn't reach its starting angle")
                break
            time.sleep(0.01)
        time.sleep(0.2)                           # let it settle on the angle
    finally:
        paddle_off()


def move_gate(degrees):
    start = gate_motor.get_encoder()
    sign = 1 if degrees >= 0 else -1
    gate_motor.set_power(sign * GATE_POWER)
    t0 = time.monotonic()
    try:
        while abs(gate_motor.get_encoder() - start) < abs(degrees):
            if time.monotonic() - t0 >= GATE_TIMEOUT_S:
                print("--> WARNING: gate motor timed out")
                break
            time.sleep(0.01)
    finally:
        gate_motor.set_power(0)


def open_gate():
    print("--> Opening rear gate")
    move_gate(GATE_OPEN_DEGREES)


def close_gate():
    print("--> Closing rear gate")
    move_gate(-GATE_OPEN_DEGREES)


def gate_spin_start():
    """Spin the gate continuously outward (the way it opens) to push pom-poms out."""
    sign = 1 if GATE_OPEN_DEGREES >= 0 else -1
    print("--> Spinning the rear gate outward")
    gate_motor.set_power(sign * GATE_SPIN_POWER)


def gate_spin_close():
    """Carry on in the same direction to the gate's starting (closed) angle."""
    sign = 1 if GATE_OPEN_DEGREES >= 0 else -1
    pos = gate_motor.get_encoder() * sign
    rest = (360.0 - pos % 360.0) % 360.0
    gate_motor.set_power(0)
    time.sleep(0.1)
    if rest > 3.0:
        print("--> Closing rear gate (%.0f deg more)" % rest)
        move_gate(sign * rest)


# ===========================================================================
# Map set-up from s1, s2, d1, d2
# ===========================================================================
def unit_segment_cells(p1, p2):
    """The two cells on either side of a one-tile edge between grid points."""
    (ax, ay), (bx, by) = p1, p2
    if ax == bx and abs(ay - by) == 1:
        low = min(ay, by)
        return (ax, low), (ax - 1, low), 90       # +x side, -x side, heading toward +x
    if ay == by and abs(ax - bx) == 1:
        low = min(ax, bx)
        return (low, ay), (low, ay - 1), 0        # +y side, -y side, heading toward +y
    raise ValueError("Points %s and %s are not one tile apart" % (p1, p2))


def street_entrance(s1, s2):
    """Returns (outside_cell, first_street_cell, heading into the street)."""
    plus, minus, plus_heading = unit_segment_cells(s1, s2)
    if STREET_ENTRY_HEADING is not None:
        h = grid_heading(STREET_ENTRY_HEADING)
        inside = plus if h == plus_heading else minus
    else:
        # The street is on the side of the entrance farther from the origin.
        def dist(c):
            cx, cy = cell_center(c)
            return math.hypot(cx - START_X, cy - START_Y)
        inside = plus if dist(plus) >= dist(minus) else minus
        h = plus_heading if inside == plus else (plus_heading + 180) % 360
    outside = minus if inside == plus else plus
    return outside, inside, h


def drop_off_cell(d1, d2):
    """Returns (cell next to the bucket, heading that points at the bucket)."""
    plus, minus, plus_heading = unit_segment_cells(d1, d2)
    if in_bounds(plus) and not in_bounds(minus):
        return plus, (plus_heading + 180) % 360
    if in_bounds(minus) and not in_bounds(plus):
        return minus, plus_heading
    raise ValueError("d1 and d2 should lie on the edge of the map")


# ===========================================================================
# Route planner (grid cells, avoids known walls, prefers few turns)
# ===========================================================================
def near_wall(cell, neighbours):
    """True if a known box touches this square (4 = sides only, 8 = corners too)."""
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            if (dx or dy) and (neighbours == 8 or dx == 0 or dy == 0):
                if (cell[0] + dx, cell[1] + dy) in known_walls:
                    return True
    return False


def plan_route(start_cell, start_heading, goal_cell, blocked):
    start = (start_cell, grid_heading(start_heading))
    best = {start: 0.0}
    came_from = {}
    queue = [(0.0, 0, start)]
    counter = 1
    while queue:
        cost, _, state = heapq.heappop(queue)
        if cost > best.get(state, float("inf")):
            continue
        cell, h = state
        if cell == goal_cell:
            path = [state]
            while path[-1] in came_from:
                path.append(came_from[path[-1]])
            return cost, path[::-1]
        options = []
        ahead = step(cell, h)
        if in_bounds(ahead) and (ahead not in blocked or ahead == goal_cell):
            options.append(((ahead, h), 1.0 + (NEAR_WALL_COST if near_wall(ahead, 4) else 0.0)))
        turn_extra = TURN_NEAR_WALL_COST if near_wall(cell, 8) else 0.0
        for dh, c in ((90, TURN_COST + turn_extra), (270, TURN_COST + turn_extra),
                      (180, 2 * (TURN_COST + turn_extra))):
            # The front swings out past the square while turning around, so a
            # 180 needs at least one open side (never inside the street).
            if dh == 180 and not (side_free(cell, h + 90, blocked)
                                  or side_free(cell, h + 270, blocked)):
                continue
            options.append(((cell, (h + dh) % 360), c))
        for nxt, c in options:
            new_cost = cost + c
            if new_cost < best.get(nxt, float("inf")):
                best[nxt] = new_cost
                came_from[nxt] = state
                heapq.heappush(queue, (new_cost, counter, nxt))
                counter += 1
    return None


def path_to_legs(states):
    """Turn a list of (cell, heading) into straight legs [(end_cell, heading)]."""
    legs = []
    for (cell, h), (nxt, nh) in zip(states, states[1:]):
        if nxt == cell:
            continue                       # a turn in place
        if legs and legs[-1][1] == nh:
            legs[-1] = (nxt, nh)
        else:
            legs.append((nxt, nh))
    return legs


def cells_to_legs(cells):
    """Straight legs through a list of neighbouring cells."""
    legs = []
    for a, b in zip(cells, cells[1:]):
        h = {(0, 1): 0, (1, 0): 90, (0, -1): 180, (-1, 0): 270}[(b[0] - a[0], b[1] - a[1])]
        if legs and legs[-1][1] == h:
            legs[-1] = (b, h)
        else:
            legs.append((b, h))
    return legs


def follow_legs(legs, blocked, at_stop=None, turn_after=True):
    """
    Drive a list of straight legs. A leg that ends facing a wall stops short
    (turn_setback) so the front never hits it while turning. With
    turn_after=False the last leg only stops short enough not to hit it
    (end_setback), for a dead end the robot will reverse out of.
    """
    walls_here = set(blocked) | known_walls
    curve_next = None
    for i, (cell, h) in enumerate(legs):
        if curve_next is not None:
            arc_turn(curve_next)
            curve_next = None
        else:
            turn_safely(h, blocked)
        if i + 1 < len(legs):
            next_h = legs[i + 1][1]
            ahead = step(cell, h)
            corner = not in_bounds(ahead) or ahead in walls_here
            method = corner_method(cell, h, next_h, walls_here) if corner else None
        else:
            next_h = (h + 90) % 360 if turn_after else None
            method = None
        if method and method[0] == "arc":
            # Curved corner: stop where the curve starts, which can be in the
            # square before the corner.
            drive_along_lane(method[1][0], method[1][1], h)
            curve_next = method[3]
        else:
            tx, ty = leg_stop_point(cell, h, next_h, walls_here)
            drive_along_lane(tx, ty, h)
        if at_stop is not None:
            at_stop(cell, h)


def reverse_out(route, blocked):
    """
    Back out of the street along `route` (entry square first), undoing each
    corner turn at the same spot it was made. Used where the robot can't
    turn around: dead ends and unfinished maps. The robot must already be in
    the last square of the route.
    """
    print("--> Reversing out of the street")
    legs = cells_to_legs(route)
    for k in range(len(legs) - 1, -1, -1):
        end_cell, h = legs[k]
        turn_to_heading(h)
        lane = cell_center(end_cell)
        if k == 0:
            target = cell_center(route[0])
            reverse_to(target[0], target[1], h, lane=lane)
            continue
        prev_cell, prev_h = legs[k - 1]
        method = corner_method(prev_cell, prev_h, h, set(blocked) | known_walls)
        if method[0] == "arc":
            # Back up to where the curve ended, then drive the curve backwards.
            reverse_to(method[2][0], method[2][1], h, lane=lane)
            arc_turn(method[3], direction=-1)
        else:
            reverse_to(method[1][0], method[1][1], h, lane=lane)


def origin_cells():
    ox, oy = cell_of(START_X + 1.0, START_Y + 1.0)
    return [(ox, oy), (ox - 1, oy), (ox, oy - 1), (ox - 1, oy - 1)]


def go_to_cell(goal, blocked):
    """Plan around known walls and drive to the centre of a cell."""
    px, py = motion_state()[:2]
    if math.hypot(px - START_X, py - START_Y) < 5.0:
        # Sitting on the origin point, between four squares: move into the
        # best one's centre first, or it would set off from the grid corner.
        leave_origin(goal, blocked)
        return
    start = current_cell()
    heading = motion_state()[2]
    result = plan_route(start, heading, goal, blocked)
    if result is None:
        print("--> No safe route found; driving an L-shape instead")
        travel_to_safest(*cell_center(goal))
        return
    follow_legs(path_to_legs(result[1]), blocked)


def leave_origin(goal, blocked):
    """
    The robot starts on a grid corner, between four squares. Get into one of
    them with a small L-shaped move (along a grid line, turn, into the square),
    choosing the square and the order of the L so that nothing hits a known
    box, then plan the rest of the way.
    """
    heading = motion_state()[2]
    options = []
    for c in origin_cells():
        if not in_bounds(c) or c in blocked:
            continue
        cx, cy = cell_center(c)
        for order in ("y", "x"):
            if order == "y":
                h1, mid, h2 = (0 if cy > START_Y else 180), (START_X, cy), (90 if cx > START_X else 270)
            else:
                h1, mid, h2 = (90 if cx > START_X else 270), (cx, START_Y), (0 if cy > START_Y else 180)
            # Stop short in the square if the square ahead of it is a box.
            end = leg_stop_point(c, h2, (h2 + 90) % 360, known_walls)
            gap = min(sweep_clearance(START_X, START_Y, heading, wrap180(h1 - heading), known_walls),
                      clearance_at(mid[0], mid[1], h1, known_walls),
                      sweep_clearance(mid[0], mid[1], h1, wrap180(h2 - h1), known_walls),
                      clearance_at(end[0], end[1], h2, known_walls))
            route = plan_route(c, h2, goal, blocked)
            if route is None:
                continue
            cost = (route[0] + TURN_COST * (abs(wrap180(h1 - heading)) / 90.0 + 1) + 1.0
                    + (0.0 if gap >= WALL_CLEARANCE_CM else 1000.0))
            options.append((cost, gap, h1, mid, h2, end))
    if not options:
        print("--> No route from the origin found; driving an L-shape instead")
        travel_to_safest(*cell_center(origin_cells()[0]))
        go_to_cell(goal, blocked)
        return
    _, gap, h1, mid, h2, end = min(options, key=lambda o: o[0])
    if gap < WALL_CLEARANCE_CM:
        print("--> WARNING: every way out of the origin passes close to a box (gap %.1f cm)" % gap)
    turn_safely(h1, blocked)
    drive_leg(mid[0], mid[1], h1)
    turn_safely(h2, blocked)
    drive_leg(end[0], end[1], h2)
    go_to_cell(goal, blocked)


def return_to_origin(blocked, fallback_blocked=None):
    """Plan home around `blocked`; if that fails, try `fallback_blocked`."""
    print("\n--> Returning to the origin")
    start = current_cell()
    heading = motion_state()[2]
    for avoid in (blocked, fallback_blocked):
        if avoid is None:
            continue
        options = []
        for c in origin_cells():
            if not in_bounds(c) or c in avoid:
                continue
            result = plan_route(start, heading, c, avoid)
            if result is not None:
                options.append((result[0], c, result[1]))
        if options:
            _, _, states = min(options, key=lambda o: o[0])
            follow_legs(path_to_legs(states), avoid)
            break
    travel_to_safest(START_X, START_Y)
    px, py = motion_state()[:2]
    print(">>> At origin: (%.2f, %.2f) cm, error %.2f cm"
          % (px, py, math.hypot(px - START_X, py - START_Y)))


# ===========================================================================
# Wall sensing in the street
# ===========================================================================
def right_wall(cell, heading, snap=True):
    """True if the ultrasonic sees a wall on the right. Corrects sideways drift."""
    global x, y
    dist = read_right_distance()
    wall = dist < US_WALL_CM
    if wall and snap and US_LATERAL_CORRECTION:
        h = grid_heading(heading)
        right = (h + 90) % 360
        rx, ry = DIRS[right]
        cx, cy = cell_center(cell)
        # The wall face is half a tile to the right of the cell centre.
        axle_side = 0.5 * TILE - (dist + US_SIDE_OFFSET_CM)
        target_x, target_y = cx + rx * axle_side, cy + ry * axle_side
        with odo_lock:
            update_odometer_locked()
            if rx != 0:
                if abs(target_x - x) <= US_SNAP_MAX_CM:
                    x = target_x
            elif abs(target_y - y) <= US_SNAP_MAX_CM:
                y = target_y
    return wall, dist


def wall_cell_from_touch(heading, cell_hint):
    """Snap position from the touch rod and return the cell the robot is in."""
    h = grid_heading(heading)
    tip = forward_coord(h) + TOUCH_REACH_CM
    edge = round(tip / TILE) * TILE              # wall face lies on a grid line
    set_forward_coord(h, edge - TOUCH_REACH_CM)
    center_fwd = edge - 0.5 * TILE
    hx, hy = DIRS[h]
    cx, cy = cell_center(cell_hint)
    if hx != 0:
        cx = center_fwd * hx
    else:
        cy = center_fwd * hy
    return cell_of(cx, cy)


# ===========================================================================
# Phase 1: mapping
# ===========================================================================
def inferred_walls(street, entry_cell, exit_cell):
    walls = set()
    street_set = set(street)
    for c in street:
        for h in DIRS:
            nb = step(c, h)
            if nb in street_set or nb == entry_cell or nb == exit_cell:
                continue
            if in_bounds(nb):
                walls.add(nb)
    return walls


def print_map(street, walls, entry_cell, exit_cell, drop_cell=None):
    print("\nStreet map (S street, # wall, A entrance, E exit, D drop-off, o origin):")
    origin = set(origin_cells())
    for j in range(MAP_MAX_Y - 1, MAP_MIN_Y - 1, -1):
        row = ""
        for i in range(MAP_MIN_X, MAP_MAX_X):
            c = (i, j)
            ch = "."
            if c in walls:
                ch = "#"
            if c in street:
                ch = "S"
            if c == entry_cell:
                ch = "A"
            if c == exit_cell:
                ch = "E"
            if c == drop_cell:
                ch = "D"
            if ch == "." and c in origin:
                ch = "o"
            row += ch + " "
        print("  y=%2d  %s" % (j, row))
    print("   x =  " + " ".join(str(i) if i >= 0 else "-" for i in range(MAP_MIN_X, MAP_MAX_X))
          + "   (cells by lower-left corner; '-' is x = -1)")


def phase1(coords):
    s1, s2, d1, d2 = coords
    t0 = time.monotonic()
    entry_cell, first_cell, entry_heading = street_entrance(s1, s2)
    print("\n================ PHASE 1: MAPPING ================")
    print("Entrance: outside cell %s, first street cell %s, heading %d"
          % (entry_cell, first_cell, entry_heading))

    # Before mapping, only the entrance and the boxes on each side of it are known.
    left_flank = step(first_cell, (entry_heading + 270) % 360)
    right_flank = step(first_cell, (entry_heading + 90) % 360)
    blocked = {first_cell, left_flank, right_flank}
    known_walls.clear()
    known_walls.update(c for c in (left_flank, right_flank) if in_bounds(c))
    global _in_street
    _in_street = False
    leave_origin(entry_cell, blocked)
    turn_safely(entry_heading, blocked)
    _in_street = True                    # mapping speed from here

    street, turns, readings = [], [], {}
    exit_cell = None
    complete = False
    dead_end = unturn = False
    cell, heading = entry_cell, entry_heading
    just_turned_in = None
    overshoot = max(0.0, 0.5 * TILE - TOUCH_REACH_CM) + TOUCH_MARGIN_CM
    setback = turn_setback()

    while len(street) < MAX_STREET_CELLS:
        if time.monotonic() - t0 > PHASE1_STOP_MAPPING_AT_S:
            print("--> Out of time for mapping; heading home with a partial map")
            break
        nxt = step(cell, heading)
        if not in_bounds(nxt):
            print("--> Next cell is off the map: treating %s as the end" % (cell,))
            complete = True
            break

        tx, ty = cell_center(nxt)
        hx, hy = DIRS[heading]
        # Next to the table edge, stop short so the front ball stays on the table.
        reach = overshoot if in_bounds(step(nxt, heading)) else -edge_setback()
        result = drive_to(tx + hx * reach, ty + hy * reach, heading,
                          stop_check=touch_pressed, wall_follow="always")

        if result == "stopped":
            here = wall_cell_from_touch(heading, nxt)
            if here == just_turned_in:
                print("--> Dead end at %s" % (here,))
                complete = dead_end = unturn = True
                break
            # Read the right side now, while the ultrasonic is still beside the
            # corner square (backing up would move it into the square before).
            wall, dist = right_wall(here, heading)
            readings[str(here)] = dist
            if here not in street:
                street.append(here)
            ahead_box = step(here, heading)
            if in_bounds(ahead_box):
                known_walls.add(ahead_box)
            if wall and in_bounds(step(here, heading + 90)):
                known_walls.add(step(here, heading + 90))
            new_heading = (heading + 270) % 360 if wall else (heading + 90) % 360
            print(">>> Wall ahead in %s, right %s (%.0f cm): turning %s"
                  % (here, "wall" if wall else "open", dist, "LEFT" if wall else "RIGHT"))
            side = -1 if wall else 1
            hx, hy = DIRS[heading]
            cx, cy = cell_center(here)
            if use_arc(side):
                # Back up to where the curve starts and drive it. A left curve
                # that jams against a wall means a dead end: drive back out.
                ax, ay = arc_start(here, heading, side)
                reverse_to(ax, ay, heading, lane=(cx, cy), lane_always=True)
                done = arc_turn(side, abort_if_stuck=wall)
                if done < 90.0 - ARC_LEAD_DEG - 0.5:
                    print("--> Dead end at %s (blocked on the left too)" % (here,))
                    arc_turn(side, direction=-1, angle=done)
                    complete = dead_end = True
                    break
            else:
                # Back off to the turning spot (wheels at the back: the front
                # swings wide, so the axle turns behind the square's centre).
                # Only ever back up here: if the rod is long enough that the
                # robot is already behind that spot, it turns where it is.
                tx, ty = cx - hx * setback, cy - hy * setback
                if leg_errors(tx, ty, heading)[0] < -POSITION_TOLERANCE_CM:
                    settle_on_target(tx, ty, heading)
                if wall:
                    # Turning left into a dead end jams the front against the left
                    # wall: if the turn stops rotating, it's a dead end.
                    if not turn_by(minimal_turn(new_heading), abort_if_stuck=True):
                        print("--> Dead end at %s (blocked on the left too)" % (here,))
                        turn_to_heading(heading)
                        complete = dead_end = True
                        break
                else:
                    turn_to_heading(new_heading)
            turns.append([list(here), heading, new_heading])
            cell, heading, just_turned_in = here, new_heading, here
            continue

        just_turned_in = None
        wall, dist = right_wall(nxt, heading)
        readings[str(nxt)] = dist
        if not wall:
            exit_cell = nxt
            complete = True
            print(">>> Open on the right and ahead at %s: end of the street" % (nxt,))
            break
        street.append(nxt)
        print(">>> Street cell %s (right wall %.0f cm)" % (nxt, dist))
        cell = nxt

    walls = inferred_walls(street, entry_cell, exit_cell)
    known_walls.update(walls)
    street_map = {
        "coords": [list(p) for p in coords],
        "entry_cell": list(entry_cell),
        "entry_heading": entry_heading,
        "street": [list(c) for c in street],
        "exit_cell": list(exit_cell) if exit_cell else None,
        "turns": turns,
        "walls": sorted(list(c) for c in walls),
        "right_readings_cm": readings,
        "complete": complete,
    }
    drop_cell = drop_off_cell(d1, d2)[0]
    print_map(set(street), walls, entry_cell, exit_cell, drop_cell)
    save_map(street_map)

    if exit_cell is None and street:
        # Still inside the street, where the robot can't turn around: back out.
        if unturn:
            # It turned left and then touched a wall: go back to where it
            # turned and face the way it came in before reversing out.
            here, before, after = turns[-1]
            hx, hy = DIRS[before]
            cx, cy = cell_center(tuple(here))
            reverse_to(cx - hx * setback, cy - hy * setback, after)
            turn_to_heading(before)
        reverse_out([entry_cell] + street, walls)
    _in_street = False
    return_to_origin(walls | set(street), walls)
    print("Phase 1 time: %.1f s" % (time.monotonic() - t0))
    print_light_stats("Phase 1")
    return street_map


def save_map(street_map):
    try:
        with open(MAP_FILE, "w") as f:
            json.dump(street_map, f, indent=1)
        print("--> Map saved to %s" % MAP_FILE)
    except OSError as e:
        print("--> Could not save the map: %s" % e)


def load_map():
    with open(MAP_FILE) as f:
        return json.load(f)


# ===========================================================================
# Phase 2: snow removal
# ===========================================================================
def street_pass(street_map, walls):
    entry_cell = tuple(street_map["entry_cell"])
    entry_heading = street_map["entry_heading"]
    street = [tuple(c) for c in street_map["street"]]
    exit_cell = tuple(street_map["exit_cell"]) if street_map["exit_cell"] else None

    go_to_cell(entry_cell, walls | set(street))
    turn_safely(entry_heading, walls | set(street))
    paddle_on()
    global _in_street
    _in_street = True
    try:
        _clear_street(entry_cell, street, exit_cell, walls)
    finally:
        _in_street = False
    if PADDLE_PARK_AFTER_STREET:
        paddle_park()


def _clear_street(entry_cell, street, exit_cell, walls):
    route = [entry_cell] + street + ([exit_cell] if exit_cell else [])

    def at_stop(cell, h):
        if cell in street:
            right_wall(cell, h)          # sideways correction off the right wall

    follow_legs(cells_to_legs(route), walls, at_stop=at_stop,
                turn_after=exit_cell is not None)
    if exit_cell is None and street:
        reverse_out(route, walls)        # dead end: back out the way it came


def deposit(drop_cell, bucket_heading, blocked):
    """
    Stop one square in from the drop-off facing the bucket, turn around so the
    gate faces it, then reverse until the back of the robot is at the edge.
    Driving in nose-first would put the front ball over the edge.
    """
    global _square_near, _square_radius
    inward = (bucket_heading + 180) % 360
    approach = step(drop_cell, inward)
    stand = approach if in_bounds(approach) and approach not in blocked else drop_cell
    print("\n--> Heading to the drop-off %s" % (drop_cell,))
    # Correct on the move most of the way; square up properly on the last
    # lines before the spot where it turns around.
    _square_near = cell_center(stand)
    _square_radius = (SQUARE_LINES_BEFORE_DROP - 0.5) * TILE + SENSOR_OFFSET + 5.0
    try:
        _deposit_at(drop_cell, bucket_heading, blocked, inward, stand)
    finally:
        _square_near = None


def _deposit_at(drop_cell, bucket_heading, blocked, inward, stand):
    go_to_cell(stand, blocked)
    bx, by = DIRS[bucket_heading]
    # If there's a wall on the inward side, turn a little nearer the bucket so
    # the front doesn't hit it when the robot ends up facing it.
    off = 0.0 if side_free(stand, inward, blocked) else turn_setback()
    if stand == drop_cell and off > 0:
        # Moving toward the bucket here would put the front ball over the edge.
        print("--> WARNING: square in front of the drop-off is blocked; the front may"
              " brush the wall while turning")
        off = 0.0
    sx, sy = cell_center(stand)
    pivot = (sx + bx * off, sy + by * off)
    if off > 0:
        turn_safely(bucket_heading, blocked)
        drive_leg(pivot[0], pivot[1], bucket_heading)   # squares on the grid line on the way

    print("--> At the drop-off: turning so the gate faces the bucket")
    turn_safely(inward, blocked)          # a 180 when it arrives facing the bucket
    pivot = motion_state()[:2]            # where it really turned (it may have shifted)
    cx, cy = cell_center(drop_cell)
    to_axle = 0.5 * TILE - AXLE_TO_REAR_CM - DROP_EDGE_GAP_CM
    reverse_to(cx + bx * to_axle, cy + by * to_axle, inward, line_snap=True,
               square=SQUARE_WHEN_REVERSING)

    if GATE_SPIN_WHILE_DUMPING:
        gate_spin_start()
    else:
        open_gate()
    for _ in range(WIGGLE_COUNT):
        move_straight(WIGGLE_CM)          # forward first, so it never backs past the edge
        move_straight(-WIGGLE_CM)
    time.sleep(GATE_OPEN_WAIT_S)
    if GATE_SPIN_WHILE_DUMPING:
        gate_spin_close()
    else:
        close_gate()
    drive_leg(pivot[0], pivot[1], inward, light_correction=False)
    print(">>> Snow deposited")


def phase2(street_map, coords):
    s1, s2, d1, d2 = coords
    t0 = time.monotonic()
    print("\n============== PHASE 2: SNOW REMOVAL ==============")
    street = {tuple(c) for c in street_map["street"]}
    walls = {tuple(c) for c in street_map["walls"]}
    drop_cell, bucket_heading = drop_off_cell(d1, d2)
    avoid = walls | street               # stay out of the street once it's clean
    known_walls.clear()
    known_walls.update(walls)
    global _turn_later, _flying_lines, _in_street
    _in_street = False
    _turn_later = PHASE2_TURN_LATER_CM
    _flying_lines = FLYING_LINE_CORRECTION

    try:
        passes = 0
        while True:
            passes += 1
            print("\n--> Street pass %d" % passes)
            # A move that times out (robot jammed) shouldn't end the demo:
            # skip to the next step instead.
            try:
                street_pass(street_map, walls)
            except RuntimeError as e:
                print("--> WARNING: street pass stopped early (%s)" % e)
            try:
                deposit(drop_cell, bucket_heading, avoid)
            except RuntimeError as e:
                print("--> WARNING: drop-off stopped early (%s)" % e)
                stop()
                if GATE_SPIN_WHILE_DUMPING:
                    gate_spin_close()
                else:
                    close_gate()
            time_left = PHASE_TIME_LIMIT_S - (time.monotonic() - t0)
            if passes >= PHASE2_MAX_PASSES or time_left < SECOND_PASS_MIN_TIME_LEFT_S:
                break
        return_to_origin(avoid, walls)
    finally:
        paddle_off()
        _turn_later = 0.0
        _flying_lines = False
    print("Phase 2 time: %.1f s" % (time.monotonic() - t0))
    print_light_stats("Phase 2")


# ===========================================================================
# Operator input
# ===========================================================================
def parse_point(text):
    parts = text.replace("(", "").replace(")", "").replace(",", " ").split()
    if len(parts) != 2:
        raise ValueError("Expected two numbers, got '%s'" % text)
    return int(parts[0]), int(parts[1])


def get_coordinates():
    names = ["s1", "s2", "d1", "d2"]
    args = sys.argv[1:]
    if len(args) == 4:
        return [parse_point(a) for a in args]
    points = []
    for name in names:
        while True:
            try:
                points.append(parse_point(input("Enter %s as x,y: " % name)))
                break
            except ValueError as e:
                print(e)
    return points


def wait_for_resume():
    display_paused.set()
    stop()
    print("\n>>> Phase 1 done. Waiting for the facilitator to add snow.")
    while True:
        answer = input(">>> Press Enter (or type r) to start Phase 2: ").strip().lower()
        if answer in ("", "r"):
            break
    display_paused.clear()


# ===========================================================================
# Tests and calibration (calibration from Lab 4)
# ===========================================================================
def test_sensors():
    print("Ctrl+C to stop")
    while True:
        print("touch: %d | right US: %5.1f cm | left light: %s | right light: %s"
              % (touch_pressed(), read_right_distance(),
                 read_light(left_light), read_light(right_light)))
        time.sleep(0.3)


def square_up_on_line():
    hits = {"L": False, "R": False}
    theta_first = None
    started = time.monotonic()
    try:
        while not (hits["L"] and hits["R"]):
            if time.monotonic() - started >= 10.0:
                raise RuntimeError("No line found while squaring up")
            l_on = bool(on_line(left_light))
            r_on = bool(on_line(right_light))
            if theta_first is None and (l_on or r_on):
                theta_first = motion_state()[2]
            hits["L"] = hits["L"] or l_on
            hits["R"] = hits["R"] or r_on
            left_motor.set_power(0 if hits["L"] else CALIBRATE_SQUARE_POWER)
            right_motor.set_power(0 if hits["R"] else CALIBRATE_SQUARE_POWER)
            time.sleep(LOOP_SECONDS)
    finally:
        stop()
    time.sleep(0.2)
    return wrap180(motion_state()[2] - theta_first)


def calibrate_turn_routine():
    print("\n--- TURN CALIBRATION ROUTINE ---")
    directions = []
    if CALIBRATE_DIRECTION in ("right", "both"):
        directions.append(("RIGHT", CALIBRATE_ANGLE, RIGHT_TURN_FACTOR))
    if CALIBRATE_DIRECTION in ("left", "both"):
        directions.append(("LEFT", -CALIBRATE_ANGLE, LEFT_TURN_FACTOR))

    def square_exactly():
        square_up_on_line()
        for _ in range(4):
            back_up(3.0)
            if abs(square_up_on_line()) < 0.3:
                break

    square_exactly()
    for name, angle, factor in directions:
        sign = 1 if angle > 0 else -1
        suggestions = []
        for run in range(1, CALIBRATE_REPEATS + 1):
            back_up(CALIBRATE_BACKUP_CM)
            start_state = motion_state()
            turn_by(angle)
            end_state = motion_state()
            odo_turned = abs(encoder_heading_change(end_state[3] - start_state[3],
                                                    end_state[4] - start_state[4]))
            heading_off = -square_up_on_line() * (1.0 + ALIGN_LEVER_RATIO)
            square_exactly()
            physical = abs(angle) + sign * heading_off
            suggestions.append(factor * odo_turned / physical)
            print("  %s run %d: odo %.2f deg, physical %.2f deg" % (name, run, odo_turned, physical))
        if suggestions:
            print("Set %s_TURN_FACTOR = %.4f" % (name, sum(suggestions) / len(suggestions)))
        print("Learned coast: %.2f deg" % turn_coast[sign])


def calibrate_straight_routine():
    distance = CALIBRATE_DISTANCE_TILES * TILE
    drive_to(START_X, START_Y + distance, 0.0, light_correction=False)
    time.sleep(0.3)
    px, py = motion_state()[:2]
    odo = py - START_Y
    print("Odometer forward: %.2f cm (sideways: %+.2f cm)" % (odo, px - START_X))
    display_paused.set()
    answer = input("Measure how far the axle really moved (cm) and type it, or Enter to skip: ")
    try:
        actual = float(answer)
        print("Set WHEEL_RADIUS = %.4f" % (WHEEL_RADIUS * actual / odo))
    except ValueError:
        pass


# ===========================================================================
# Main
# ===========================================================================
if __name__ == "__main__":
    workers = []
    try:
        coords = None
        if RUN_MODE in ("full", "phase1"):
            coords = get_coordinates()
            drop_off_cell(coords[2], coords[3])      # check the input early
            street_entrance(coords[0], coords[1])
        if RUN_MODE in ("full", "phase1", "phase2"):
            geometry_report()

        init_odometer()
        read_light(left_light)
        read_light(right_light)
        time.sleep(0.5)
        if AUTO_WHITE and RUN_MODE in ("full", "phase1", "phase2", "calibrate_turn",
                                       "calibrate_straight"):
            calibrate_white()
        workers = [Thread(target=display_loop, daemon=True),
                   Thread(target=odometer_loop, daemon=True)]
        for w in workers:
            w.start()

        if RUN_MODE == "full":
            street_map = phase1(coords)
            wait_for_resume()
            phase2(street_map, coords)
        elif RUN_MODE == "phase1":
            phase1(coords)
        elif RUN_MODE == "phase2":
            street_map = load_map()
            phase2(street_map, [tuple(p) for p in street_map["coords"]])
        elif RUN_MODE == "test_sensors":
            test_sensors()
        elif RUN_MODE == "test_gate":
            while True:
                input("Enter to open the gate...")
                open_gate()
                input("Enter to close the gate...")
                close_gate()
        elif RUN_MODE == "test_paddle":
            paddle_on()
            input("Enter to stop the paddle wheel...")
            paddle_off()
        elif RUN_MODE == "calibrate_turn":
            calibrate_turn_routine()
        elif RUN_MODE == "calibrate_straight":
            calibrate_straight_routine()
        elif RUN_MODE == "float":
            print("Motors floating...")
            float_motors()
        else:
            raise ValueError("Unknown RUN_MODE: " + str(RUN_MODE))

    except KeyboardInterrupt:
        print("\nProgram stopped by user.")
    finally:
        stop()
        paddle_off()
        gate_motor.set_power(0)
        shutdown.set()
        for w in workers:
            w.join(timeout=0.5)
        reset_brick()
