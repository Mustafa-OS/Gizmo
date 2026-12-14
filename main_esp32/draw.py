# draw.py - This file plans each move of the game, checks every pose, then moves the arm and the rack:
# it draws the grid, the player's dashes and the machine's dots, steers and parks.

# Boxes are 1-9, with row 0 nearest the arm.
# All the calibration is taken from dash.py, dot.py and grid.py.
#
# Version history:
#   7 Dec 2026   first version, on the first calibrated dash and dot scripts
#   8 Dec 2026   grid step added, so the grid is drawn before each game; marks moved
#                to the recalibrated dash and dot scripts
#
# Claude AI was used to code this file, using Opus 5.5. The logic was fed into the LLM and we developed the code alongside it.
# The prompting strategy was to walk through each move step by step, reusing the calibrated scripts.
# The code in dash.py, dot.py and grid.py has its own credit.

import gc
import math
import sys
import time

from machine import Pin

import dot as DOTS     # the calibrated dot script
import dash as DASH    # the calibrated dash script; its arm code serves both marks
REF = DASH.REF                                            # the arm's rest pose
MM_PER_STEP = DASH.MM_PER_TURN / DASH.STEPS_PER_TURN      # rack travel per step (0.39 mm)
MAX_STEP = int(DASH.RACK_TRAVEL_MM / MM_PER_STEP)         # the rack's far end (331)
STEP_GAP_MS = (1000000 // DASH.RACK_STEP_RATE - 20) / 1000   # their gap after each STEP pulse
MOVE_MS = 65                                              # their move(): 65 ms a pose
LOW = -0.01                                               # their check()'s lowest tip (mm)


class Stop(Exception):
    """Raised by the wait when a second long press while paused stops the game."""


class _Row:
    """One kind of mark's poses in one row: hover (raised, for rack moves), ready
    (just above the paper), downs (pen down, per column), after (pen back up),
    low (lowest pen tip allowed, mm), wrist_first (dash, row nearest the arm only)."""

    def __init__(self, hover, ready, downs, after, low=LOW, wrist_first=None):
        """Store the poses."""
        self.hover, self.ready, self.downs, self.after = hover, ready, tuple(downs), after
        self.low, self.wrist_first = low, wrist_first


def _raise_shoulder(q, deg):
    """A pose (shoulder, elbow, wrist) with its shoulder raised by deg."""
    return (q[0] + deg, q[1], q[2])


# ---- Where everything is, worked out as their run()s do ----
_first_line = round(DASH.RACK_INSET_MM / MM_PER_STEP)
EDGES = [_first_line + round(DASH.SQUARE_SIDE_MM * i / (DASH.GRID_CELLS * MM_PER_STEP))
         for i in range(DASH.GRID_CELLS + 1)]             # the grid's lines: 13 115 217 319
if not 0 < EDGES[0] < EDGES[-1] < MAX_STEP:
    raise ValueError("Grid exceeds the configured rack travel")
COLUMN_STEPS = tuple(round((l + r) / 2) for l, r in zip(EDGES, EDGES[1:]))   # 64 166 268
HOME_STEP = 0              # the far left (start end): power-up and parking
GRID_END = EDGES[-1]       # where both calibrated scripts start

_row_depth = DASH.SQUARE_SIDE_MM / DASH.GRID_CELLS
_bounds = DASH.ARM_ROW_BOUNDARIES_MM
# each row's y for their ik() (mm), nearest the arm first
_ROW_Y = [DASH.Y0 - (near + (far - near) * (0.5 + off / _row_depth))
          for far, near, off in zip(_bounds, _bounds[1:], DASH.DOT_FORWARD_OFFSETS_MM)]


def _their_order(start_at_end):
    """Boxes (1-9) in the order their run() draws them: rows 2, 1, 0, zigzagging."""
    out = []
    for i, row in enumerate((2, 1, 0)):
        for col in ((2, 1, 0) if start_at_end != bool(i % 2) else (0, 1, 2)):   # every other row reversed
            out.append(row * 3 + col + 1)
    return out


def _dot_rows():
    """The dot's _Row for each row, nearest the arm first, worked out and checked
    as dot.py's run() does. Raises ValueError if a check fails."""
    contact = [DOTS.ik(y, 0) for y in _ROW_Y]
    for row, offset in enumerate(DOTS.DOT_ELBOW_OFFSETS_DEG):
        if offset:
            contact[row] = DOTS.shoulder_pose_at_height(contact[row], offset)
    # row 0: their extra 5 deg press from 5 mm up, then back up to 8 mm
    shoulder, elbow, wrist = contact[0]
    five_degree_pose = (shoulder - DOTS.FAR_ROW_EXTRA_SHOULDER_DROP_DEG, elbow, wrist)
    stroke_mm = DOTS.FAR_ROW_RETURN_HEIGHT_MM - DOTS.tip_height(five_degree_pose)
    far_row_down_pose = DOTS.shoulder_pose_at_height(
        five_degree_pose, target_height_mm=DOTS.FAR_ROW_PRE_TAP_HEIGHT_MM - stroke_mm)
    far_row_return_pose = DOTS.shoulder_pose_at_height(
        contact[0], target_height_mm=DOTS.FAR_ROW_RETURN_HEIGHT_MM)
    hovers = [DOTS.far_end_lift(contact[0], _ROW_Y[0])[-1]]
    hovers += [DOTS.ik(y, DOTS.TRANSFER_CLEARANCE_MM) for y in _ROW_Y[1:]]
    ready = [_raise_shoulder(c, DOTS.TAP_SHOULDER_DEG) for c in contact]
    ready[0] = DOTS.shoulder_pose_at_height(contact[0], target_height_mm=DOTS.FAR_ROW_PRE_TAP_HEIGHT_MM)
    rack_hovers = [_raise_shoulder(h, DOTS.RACK_SHOULDER_LIFT_DEG) for h in hovers]
    for row in range(3):                       # their checks before powering either axis
        for q in DOTS.joint_path(rack_hovers[row], ready[row]):
            DOTS.check(q)
            if DOTS.tip_height(q) < DOTS.tip_height(ready[row]) - 0.01:
                raise ValueError("Dot approach goes below its pre-tap height")
        if row == 0:
            for q in DOTS.joint_path(ready[0], far_row_down_pose):
                DOTS.check(q, min_tip_height_mm=DOTS.FAR_ROW_MIN_CONTACT_HEIGHT_MM)
        else:
            for q in DOTS.joint_path(ready[row], contact[row]):
                DOTS.check(q)
    DOTS.check(far_row_return_pose)
    for q in DOTS.joint_path(far_row_return_pose, rack_hovers[0]):
        DOTS.check(q)
    downs = [far_row_down_pose] + contact[1:]
    after = [far_row_return_pose] + ready[1:]          # their `recovery`
    lows = (DOTS.FAR_ROW_MIN_CONTACT_HEIGHT_MM, LOW, LOW)
    return [_Row(rack_hovers[r], ready[r], [downs[r]] * 3, after[r], lows[r])
            for r in range(3)]


def _dash_rows():
    """The dash's _Row for each row, nearest the arm first, with each box's own
    pen-down pose (dash.py's row 0 is our row 2). Raises ValueError if a check fails."""
    far_y, middle_y, near_y = _ROW_Y
    # our row 2 (their near row): their wrist and elbow trims
    near_base = DASH.adjusted_contact(DASH.ik(near_y, 0), DASH.DOT_ELBOW_OFFSETS_DEG[2])
    near_down = DASH.adjusted_contact(
        (near_base[0], near_base[1], near_base[2] + DASH.NEAR_WRIST_TRIM_DEG),
        DASH.NEAR_ELBOW_TRIM_DEG, DASH.NEAR_ROW_TIP_HEIGHT_MM)
    # our row 1
    middle_base = DASH.adjusted_contact(DASH.ik(middle_y, 0), DASH.DOT_ELBOW_OFFSETS_DEG[1])
    middle_down = DASH.adjusted_contact(middle_base, 0.0, DASH.MIDDLE_ROW_TIP_HEIGHT_MM)
    # our row 0 (their far row): the tilted pen
    shoulder, elbow, _ = DASH.ik(far_y, 0, DASH.BOX_PEN_TILT_DEG)
    shoulder += DASH.BOX_LEG_MOVE_DEG
    elbow -= DASH.BOX_LEG_MOVE_DEG
    ar, br = math.radians(shoulder), math.radians(elbow)
    wrist_z = DASH.SZ + DASH.L1 * math.sin(ar) + DASH.L2 * math.sin(ar + br)
    if not -DASH.TOOL <= wrist_z <= DASH.TOOL:
        raise ValueError("Wrist cannot reach the sweep pose")
    pen_angle = -180.0 + math.degrees(math.asin(wrist_z / DASH.TOOL))
    wrist = pen_angle - shoulder - elbow + DASH.FAR_ROW_WRIST_OFFSET_DEG
    far_down = DASH.adjusted_contact((shoulder, elbow, wrist), 0.0, DASH.FAR_ROW_TIP_HEIGHT_MM)
    hovers = (DASH.ik(near_y, DASH.TRANSFER_CLEARANCE_MM), DASH.ik(middle_y, DASH.TRANSFER_CLEARANCE_MM),
              DASH.far_end_lift(DASH.ik(far_y, 0), far_y))
    rack_hovers = [_raise_shoulder(h, DASH.RACK_SHOULDER_LIFT_DEG) for h in hovers]
    down_poses = (near_down, middle_down, far_down)
    stroke_poses = {}
    for cell, drop in enumerate(DASH.SHOULDER_STROKE_DROPS_DEG, 1):   # each cell's own shoulder drop
        s, e, w = down_poses[(cell - 1) // DASH.GRID_CELLS]
        stroke_poses[cell] = (s - drop, e, w)
    ready_poses = (near_down, _raise_shoulder(middle_down, DASH.SHOULDER_DROP_DEG),
                   _raise_shoulder(far_down, DASH.SHOULDER_DROP_DEG))
    far_wrist_first = (rack_hovers[2][0], rack_hovers[2][1], far_down[2])
    wrist_path = (rack_hovers[2], far_wrist_first)
    approaches = ((rack_hovers[0], near_down), (rack_hovers[1], ready_poses[1]),
                  (far_wrist_first, ready_poses[2]))
    lift_paths = tuple(zip(ready_poses, rack_hovers))
    for index in range(3):                     # their checks before powering either axis
        ready = ready_poses[index]
        for segment in ((wrist_path, approaches[index]) if index == 2 else (approaches[index],)):
            for q in DASH.joint_path(*segment):
                DASH.check(q)
                if DASH.tip_height(q) < DASH.tip_height(ready) - 0.01:
                    raise ValueError("Approach goes below its planned height")
        for segment in ((ready, down_poses[index]), lift_paths[index]):
            for q in DASH.joint_path(*segment):
                DASH.check(q)
    for cell, down in stroke_poses.items():
        for q in DASH.joint_path(ready_poses[(cell - 1) // DASH.GRID_CELLS], down):
            DASH.check(q, min_tip_height_mm=DASH.MIN_LOWERED_STROKE_TIP_HEIGHT_MM)
    cell_of = {box: cell for cell, box in enumerate(_their_order(DASH.START_AT_GRID_END), 1)}
    rows = []
    for row in range(3):                       # their row index i is our row 2 - i
        i = 2 - row
        downs = [stroke_poses[cell_of[row * 3 + col + 1]] for col in range(3)]
        rows.append(_Row(rack_hovers[i], ready_poses[i], downs, ready_poses[i],
                         DASH.MIN_LOWERED_STROKE_TIP_HEIGHT_MM,
                         far_wrist_first if i == 2 else None))
    return rows


_half_dash = round(DASH.DASH_HALF_WIDTH_MM / MM_PER_STEP)   # half a dash (steps)
# each row's dash stroke (steps); row 0 is the scripts' far row
STROKES = (round(DASH.FAR_ROW_STROKE_MM / MM_PER_STEP), 2 * _half_dash, 2 * _half_dash)
# each kind of mark: (its start step in each column, its _Row for each row)
MARKS = {"dot": (COLUMN_STEPS, _dot_rows()),
         "dash": (tuple(c + _half_dash for c in COLUMN_STEPS), _dash_rows())}
TURN_HOVER = MARKS["dash"][1][1].hover            # their hover over the middle row
for _left, _x, _right in zip(EDGES, MARKS["dash"][0], EDGES[1:]):   # every dash inside its box
    if not _left < _x - max(STROKES) < _x < _right:
        raise ValueError("Dash does not fit inside its grid cell")


def _their_arrivals(xs, strokes, start_at_end):
    """Which way the carriage comes into each box in their run(), as a list by
    box - 1: +1 away from the start end, -1 towards it. strokes: steps, 0 for a dot."""
    rack, way, out = (GRID_END if start_at_end else 0), -1, [0] * 9
    for box in _their_order(start_at_end):
        row, col = divmod(box - 1, 3)
        if xs[col] != rack:
            way = 1 if xs[col] > rack else -1
        rack = xs[col]
        out[box - 1] = way
        if strokes[row]:                       # a dash ends moving towards the start end
            rack, way = rack - strokes[row], -1
    return out


ARRIVE = {"dot": _their_arrivals(MARKS["dot"][0], (0, 0, 0), DOTS.START_AT_GRID_END),
          "dash": _their_arrivals(MARKS["dash"][0], STROKES, DASH.START_AT_GRID_END)}
_VIAS = [MARKS["dash"][1][r].hover for r in (1, 0, 2)] + [REF]   # detours for raised moves

ROW_NAMES = ("row nearest the arm", "middle row", "row furthest from the arm")
COLUMN_NAMES = ("left column", "middle column", "right column")


def box_name(box):
    """Name a box (1-9), e.g. "box 5 (middle row, middle column)"."""
    row, col = divmod(box - 1, 3)
    return "box %d (%s, %s)" % (box, ROW_NAMES[row], COLUMN_NAMES[col])


def _poses(action):
    """The poses a ("go", a, b) action moves through (their joint_path), or a
    ("back", a, b) one (their reverse_from walk from b back to a)."""
    a, b = action[1], action[2]
    if action[0] == "go":
        return DASH.joint_path(a, b)
    return DASH.joint_path(a, b, sum(1 for _ in DASH.joint_path(a, b)))


def _low(action, n):
    """Lowest pen tip allowed (mm): action[n] if it has one, else check()'s own."""
    return action[n] if len(action) > n else LOW


def _same_pose(p, q):
    """True if two poses match to within rounding."""
    return all(abs(a - b) < 1e-6 for a, b in zip(p, q))


def _check_rack(target):
    """Raise ValueError if a rack step is off the rack."""
    if not 0 <= target <= MAX_STEP:
        raise ValueError("Rack target %d outside 0..%d" % (target, MAX_STEP))


class _Clock:
    """The grid script's `time` while it draws: waits go through the game's wait,
    so a long press pauses it. The 20 us STEP pulse stays exact."""

    def __init__(self, wait_ms):
        """wait_ms: the game's wait function (ms)."""
        self.wait_ms = wait_ms

    def sleep_ms(self, ms):
        """The game's wait."""
        self.wait_ms(ms)

    def sleep_us(self, us):
        """Exact under 1000 us, else the game's wait."""
        if us < 1000:
            time.sleep_us(us)
        else:
            self.wait_ms(us / 1000)


class _RackPin:
    """One of the grid script's rack pins, set through the drawer so it keeps
    count of the carriage, its direction and the motor."""

    def __init__(self, drawer, n, value):
        """n: the GPIO (25, 26 or 27); value: its first level."""
        self.drawer, self.n = drawer, n
        self.value(value)

    def value(self, v):
        """Set the pin to v (0 or 1)."""
        d = self.drawer
        if self.n == 25:                         # EN: high = motor off
            d.enable.value(v)
            d.motor_on = not v
        elif self.n == 27:                       # DIR
            d.direction.value(v)
            d.dir_val = v
        else:                                    # STEP: each pulse counted
            d.step_pin.value(v)
            if v:
                d.rack += 1 if d.dir_val == DASH.AWAY_FROM_START_DIR else -1


class _Pins:
    """The grid script's `Pin` while it draws: only its three rack pins."""
    OUT = Pin.OUT

    def __init__(self, drawer):
        """Keep the drawer."""
        self.drawer = drawer

    def __call__(self, n, mode=None, value=0):
        """A _RackPin for GPIO n; raises ValueError for any other pin."""
        if n not in (25, 26, 27):
            raise ValueError("the grid script asked for pin %d" % n)
        return _RackPin(self.drawer, n, value)


class Drawer:
    """The arm (through the dash script's servo code) and the rack (an A4988
    stepper driver): everything the game asks the machine to draw or move."""
    COLUMN_STEPS = COLUMN_STEPS                   # the column centres (rack steps)
    STEER_LIMITS = (EDGES[0], EDGES[-1])          # the grid's left and right lines

    def __init__(self, wait_ms):
        """wait_ms: the game's wait, which every pause in the drawing goes through."""
        self.wait_ms = wait_ms
        self.enable = Pin(25, Pin.OUT, value=1)       # A4988 EN: high = motor off
        self.step_pin = Pin(26, Pin.OUT, value=0)     # A4988 STEP: one pulse, one step
        self.direction = Pin(27, Pin.OUT, value=DASH.AWAY_FROM_START_DIR)   # A4988 DIR
        self.dir_val = DASH.AWAY_FROM_START_DIR
        self.rack = HOME_STEP    # steps from the start end, counted from power-up
        self.motor_on = False
        self.pose = REF          # the last pose sent to the servos
        self.pen = None          # (kind, row) while a mark is under way, else None
        self.on_pose = None      # called with every pose sent, if set (laptop tests)

    # ---- Servos and rack ----
    def start_servos(self):
        """Start the servo board as their scripts do and send the arm to REF."""
        DASH.bus = DASH.start_servo_driver()
        DASH.output(REF)
        self._at(REF)
        time.sleep_ms(DASH.SETTLE_MS)

    def motor_off(self):
        """Rack motor off."""
        self.enable.value(1)
        self.motor_on = False

    def _start_step(self, target, way):
        """Check the target, wake the driver and set DIR for way (+1 away from the
        start end, -1 back). Returns True if DIR changed."""
        _check_rack(target)
        if not self.motor_on:
            self.enable.value(0)
            self.motor_on = True
            self.wait_ms(2)                  # 2 ms after enabling, as their run() does
        d = DASH.AWAY_FROM_START_DIR if way > 0 else 1 - DASH.AWAY_FROM_START_DIR
        self.direction.value(d)
        changed, self.dir_val = d != self.dir_val, d
        return changed

    def _pulse(self, way):
        """One STEP pulse, counted (way is +1 or -1)."""
        self.step_pin.value(1)
        time.sleep_us(20)
        self.step_pin.value(0)
        self.rack += way

    def rack_to(self, target):
        """Their rack_move() to a step, without its settle at the end (the plans add it)."""
        delta = target - self.rack
        if delta:
            way = 1 if delta > 0 else -1
            self._start_step(target, way)
            self.wait_ms(2)
            for _ in range(abs(delta)):
                self._pulse(way)
                self.wait_ms(STEP_GAP_MS)

    def step(self, way):
        """One step while steering: +1 away from the start end, -1 back."""
        if self._start_step(self.rack + way, way):
            time.sleep_ms(2)                 # a new direction: let DIR settle
        self._pulse(way)

    def nearest_column(self):
        """The column (0-2) whose centre the carriage is nearest."""
        gaps = [abs(s - self.rack) for s in COLUMN_STEPS]
        return gaps.index(min(gaps))

    def at_ref(self):
        """True if the arm's last pose is REF."""
        return _same_pose(self.pose, REF)

    # ---- What the game calls ----
    def draw_dash(self, box):
        """Draw the player's dash in a box (1-9)."""
        self._run("dash", box)

    def draw_dot(self, box):
        """Draw the machine's dot in a box (1-9)."""
        self._run("dot", box)

    def draw_grid(self):
        """Draw the grid with grid.py's own run(), from REF at step 0 to REF at
        step 319. Raises Stop if the game is stopped, RuntimeError if it stops part way."""
        self._run("park")
        import grid                               # loaded only now, to save memory
        send, failed = grid.output, []

        def output(q):
            """Their output(), also noting the arm's pose and any servo-board error."""
            try:
                send(q)
            except OSError:
                failed.append(q)                  # their run() only prints it
                raise
            self._at(q)
        # Skip its button wait and servo-board start (both done already); use our
        # waits and rack pins, so a long press pauses it and the carriage is counted.
        grid.wait_for_start = lambda: None
        grid.start_servo_driver = lambda: DASH.bus
        grid.output = output
        grid.time = _Clock(self.wait_ms)
        grid.Pin = _Pins(self)
        try:
            try:
                grid.run()
            finally:                              # stopped with the pen low: lift it
                grid.time = time                  # (the lift itself doesn't pause)
                if DASH.tip_height(self.pose) < DASH.MIN_TRANSFER_CLEARANCE_MM:
                    # its own lift to REF, as in its lift_at()
                    up, high, to_ref = grid.pen_lift_stages(self.pose, REF)
                    grid.move(grid.joint_path(self.pose, up), lift=True)
                    grid.move(grid.joint_path(up, high), lift=True)
                    grid.move(to_ref, lift=True)
        finally:
            del sys.modules["grid"]               # unload it to free the memory
            gc.collect()
        if failed or not self.at_ref() or self.rack != GRID_END:
            raise RuntimeError("the grid stopped part way")

    def grid(self):
        """For a whiteboard that already has its grid: arm to REF and carriage to
        step 319, drawing nothing."""
        self._run("grid")

    def hover_for_turn(self, first):
        """Arm up over the middle row for the player's turn. On the first turn the
        carriage goes to the middle column, else it stays (inside the grid's lines)."""
        lo, hi = self.STEER_LIMITS
        self._run("turn", COLUMN_STEPS[1] if first else min(max(self.rack, lo), hi))

    def park(self):
        """Pen up, arm to REF, rack to step 0, then motor off (even if parking fails)."""
        try:
            self._run("park")
        finally:
            self.motor_off()

    def validate(self, kind, arg=None):
        """Work out a plan from the pose now and check it all, moving nothing.
        Returns (its end pose, its actions)."""
        pose, plan = self.pose, []
        for action in self._plan(kind, arg, self.pose):
            pose = self._check(action, pose)
            plan.append(action)
        return pose, plan

    # ---- Plans ----
    # A plan yields actions; low is the lowest pen tip allowed (mm):
    #   ("go", a, b[, low])  their move() along joint_path(a, b), 65 ms a pose
    #   ("back", a, b)       the same, walking back from b to a
    #   ("out", q[, low])    their output(q): straight to one pose
    #   ("rack", step)  ("wait", ms)  ("pen", (kind, row) during a mark, else None)
    def _plan(self, kind, arg, pose):
        """Yield a plan's actions from a starting pose. kind: "dot" or "dash" (arg
        the box), "turn" (arg the rack step), "grid" or "park"."""
        if kind in MARKS:
            yield from self._mark(kind, arg, pose)
        elif kind == "turn":
            yield from self._transfer(pose, TURN_HOVER)
            yield ("rack", arg)
        elif kind == "grid":
            yield from self._transfer(pose, REF)
            yield ("rack", GRID_END)
        elif kind == "park":
            pose, pen_up = self._pen_up(pose)
            yield from pen_up
            yield from self._transfer(pose, REF)
            yield ("rack", HOME_STEP)
        else:
            raise ValueError("unknown plan " + str(kind))

    def _transfer(self, pose, end):
        """("go", a, b) actions that pass their raised_transfer() check: straight
        there, else via one of their hover poses or REF. ValueError if none pass."""
        if pose == end:
            return []
        first = None
        for via in [None] + _VIAS:
            legs = [(pose, end)] if via is None else [(pose, via), (via, end)]
            try:
                for a, b in legs:
                    DASH.raised_transfer(a, b)
            except ValueError as e:
                first = first or e
                continue
            return [("go", a, b) for a, b in legs]
        raise first

    def _mark(self, kind, box, pose):
        """One cell of their run(): to the row's hover, rack to the column, the
        mark, their settle."""
        row, col = divmod(box - 1, 3)
        xs, rows = MARKS[kind]
        poses, x = rows[row], xs[col]
        down = poses.downs[col]
        yield from self._transfer(pose, poses.hover)
        yield ("wait", DASH.RACK_CLEARANCE_SETTLE_MS)
        way = ARRIVE[kind][box - 1]               # the way their run() comes into this box
        last = 1 if self.dir_val == DASH.AWAY_FROM_START_DIR else -1   # the way the rack last moved
        if (x - self.rack) * way < 0 or (x == self.rack and last != way):
            yield ("rack", x - way * _half_dash)  # from the wrong side: go 5 mm past first
        yield ("rack", x)
        yield ("wait", 300)                       # the end of their rack_move()
        yield ("pen", (kind, row))
        if kind == "dot":                         # their tap_dot()
            yield ("go", poses.hover, poses.ready)
            yield ("wait", DOTS.TAP_SETTLE_MS)
            yield ("out", down, poses.low)
            yield ("wait", DOTS.DOT_HOLD_MS)
            yield ("out", poses.after)
            yield ("wait", DOTS.TAP_SETTLE_MS)
            yield ("go", poses.after, poses.hover)
        elif row == 2:                            # a dash in their row 1 (furthest from the arm)
            yield ("go", poses.hover, poses.ready)
            yield ("out", down, poses.low)
            yield ("wait", DASH.PRE_STROKE_SETTLE_MS)
            yield ("rack", x - STROKES[row])      # the stroke: the rack slides the pen
            yield ("out", poses.after)
            yield ("back", poses.hover, poses.ready)
        else:                                     # a dash in their rows 2 and 3
            start = poses.hover
            if poses.wrist_first:
                yield ("go", poses.hover, poses.wrist_first)
                yield ("wait", DASH.TAP_SETTLE_MS)
                start = poses.wrist_first
            yield ("go", start, poses.ready)
            yield ("wait", DASH.TAP_SETTLE_MS)
            yield ("out", down, poses.low)
            yield ("wait", DASH.PRE_STROKE_SETTLE_MS)
            yield ("rack", x - STROKES[row])      # the stroke
            yield ("out", poses.after)
            yield ("wait", DASH.TAP_SETTLE_MS)
            yield ("go", poses.after, poses.hover)
        yield ("pen", None)
        yield ("wait", DASH.RACK_CLEARANCE_SETTLE_MS)

    def _pen_up(self, pose):
        """After a stop mid-mark, lift the pen their way: back to `after` first if
        only the shoulder moved, then to the row's hover. Returns (pose, actions)."""
        if self.pen is None or DASH.tip_height(pose) >= DASH.MIN_TRANSFER_CLEARANCE_MM:
            return pose, []
        kind, row = self.pen
        poses = MARKS[kind][1][row]
        actions = []
        held = _same_pose(pose[1:], poses.after[1:])
        if held and DASH.tip_height(pose) < DASH.tip_height(poses.after) - 0.01:
            actions.append(("go", pose, poses.after, poses.low))
            pose = poses.after
        actions.append(("go", pose, poses.hover))
        return poses.hover, actions

    # ---- Doing a plan ----
    def _check(self, action, pose):
        """Their checks on one action, moving nothing; returns the pose after it."""
        if action[0] in ("go", "back"):
            low = _low(action, 3)
            for q in _poses(action):
                DASH.check(q, low)
            return action[2] if action[0] == "go" else action[1]   # "back" ends at a
        if action[0] == "out":
            DASH.check(action[1], _low(action, 2))
            return action[1]
        if action[0] == "rack":
            _check_rack(action[1])
        return pose

    def _run(self, kind, arg=None):
        """Check the whole plan first (as their run() does), then carry it out."""
        for action in self.validate(kind, arg)[1]:
            what = action[0]
            if what in ("go", "back"):           # pose by pose, checked as it goes
                low = _low(action, 3)
                for q in _poses(action):
                    DASH.check(q, low)
                    DASH.output(q)
                    self._at(q)
                    self.wait_ms(MOVE_MS)
            elif what == "out":
                DASH.check(action[1], _low(action, 2))
                DASH.output(action[1])
                self._at(action[1])
            elif what == "rack":
                self.rack_to(action[1])
            elif what == "wait":
                self.wait_ms(action[1])
            else:                                # "pen"
                self.pen = action[1]

    def _at(self, q):
        """Note the pose just sent to the servos."""
        self.pose = q
        if self.on_pose:
            self.on_pose(q)
