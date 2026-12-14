# grid.py - This file draws the 120 mm, 3 x 3 grid on a clean whiteboard, from the far
# left (step 0) to step 319. draw.py runs its run() at the start of every game.
#
# Version history:
#   5 Dec 2026   built on the arm and rack bench scripts
#   8 Dec 2026   first used by the game to draw the grid
#
# ChatGPT was used help code this file, but the numbers were calibrated by us, and after a lot of iterations and adjusting we managed to calibrate it fairly well.

"""Run alone: arm at REF, carriage at the far left (step 0); press the button."""
from machine import Pin, I2C, PWM
import math
import time

# Arm geometry (mm) and servo scale (us per degree).
L1, L2, TOOL = 99.987, 121.368, 50.0
SY, SZ = -45.0, 87.4
S = E = W = 2000.0 / 180.0
REF = (90.0, -90.0, 0.0)
Y0 = 133.0
ADDR = 0x40
START_BUTTON_PIN = 4  # Normally open button to GND.
BUZZER_PIN = 33
BUZZER_ACTIVE = False  # True for an active buzzer.
BUZZER_FREQUENCY_HZ = 2000
BUZZER_DURATION_MS = 250
BUTTON_DEBOUNCE_MS = 30
# Shoulder A, shoulder B (mirrored), elbow, wrist.
SERVO_CHANNELS = (0, 15, 4, 5)
# Software pulse limits (us), same order.
LIMITS = ((1100,1900),(1100,1900),(1070,1980),(900,1750))

# Outer lines calibrated; inner two interpolated from measured gaps.
ARM_ROW_COMMANDS_MM = (130.0, 95.33, 63.70, 26.0)  # Far edge to near edge.
TRANSFER_CLEARANCE_MM = 30.0
TRANSFER_LIFT_TILT_DEG = 4.0
LIFT_SETTLE_MS = 1500
SETTLE_MS = 1500
GRID_CELLS = 3
MIN_TRANSFER_CLEARANCE_MM = 29.9
PEN_SHOULDER_LEAD_DEG = 8.0
RACK_SHOULDER_LIFT_DEG = 6.0
MM_PER_TURN = 78.54
STEPS_PER_TURN = 200
AWAY_FROM_START_DIR = 0
RACK_STEP_RATE = 40
RACK_TRAVEL_MM = 130.0
RACK_INSET_MM = 5.0
SQUARE_SIDE_MM = 120.0

def ik(y, z, pen_tilt=0.0):
    """Inverse kinematics: joint angles (deg) for the pen tip at y, z (mm)."""
    tilt = math.radians(pen_tilt)
    d = y - SY - TOOL * math.sin(tilt)
    h = z + TOOL * math.cos(tilt) - SZ
    co = (d*d+h*h-L1*L1-L2*L2)/(2*L1*L2)
    if not -1 <= co <= 1:
        raise ValueError('Unreachable target')
    b = -math.acos(co)
    a = math.atan2(h,d)-math.atan2(L2*math.sin(b),L1+L2*math.cos(b))
    a,b = a*180/math.pi,b*180/math.pi
    return a, b, -90 + pen_tilt - a - b

def pwm(q):
    """Pose (deg) to pulse widths (us): shoulder A, shoulder B, elbow, wrist."""
    a,b,c = q
    return tuple(int(round(v)) for v in (1170+S*(90-a),1830-S*(90-a),1297+E*(-90-b),1120-W*c))

def check(q):
    """ValueError unless the pose is inside its limits and clear of the board."""
    for v,(lo,hi) in zip(pwm(q),LIMITS):
        if not lo <= v <= hi:
            raise ValueError('PWM outside test limits: '+str(pwm(q)))
    if not (20 <= q[0] <= 90.001 and -152 <= q[1] <= -69 and -51 <= q[2] <= 5.001):
        raise ValueError('Joint outside test range')
    a,b,c = [v*math.pi/180 for v in q]
    ez = SZ+L1*math.sin(a)
    wz = ez+L2*math.sin(a+b)
    tip = wz+TOOL*math.sin(a+b+c)
    if min(ez,wz)<10 or tip < -0.01:
        raise ValueError('Predicted board collision')

def output_pwm(p):
    """Send the pulses (us) in one I2C write, so both shoulders move together."""
    for v,(lo,hi) in zip(p,LIMITS):
        if not lo <= v <= hi:
            raise ValueError('PWM outside test limits: '+str(p))
    data = bytearray(b'\x00\x00\x00\x10' * 16)
    for channel, pulse_us in zip(SERVO_CHANNELS, p):
        ticks = int(pulse_us * 4096 / 20000 + 0.5)
        offset = 4 * channel
        data[offset:offset + 4] = bytes((0, 0, ticks & 255, (ticks >> 8) & 15))
    bus.writeto_mem(ADDR, 6, data)

def output(q):
    """Move the servos to a pose (deg)."""
    output_pwm(pwm(q))

def joint_path(a,b):
    """List of poses from a to b, at most 0.35 deg per joint a step."""
    n = max(1,int(math.ceil(max(abs(x-y) for x,y in zip(a,b))/0.35)))
    return [tuple(x+(y-x)*i/n for x,y in zip(a,b)) for i in range(1,n+1)]

def cartesian_path(d,z,dd,zz):
    """Straight pen line from d to dd mm in from Y0 (z to zz up), 0.5 mm steps."""
    n = max(1,int(math.ceil(max(abs(dd-d),abs(zz-z))/0.5)))
    return [ik(Y0-d-(dd-d)*i/n,z+(zz-z)*i/n) for i in range(1,n+1)]

def tip_height(q):
    """Pen tip height above the board (mm) for a pose."""
    a, b, c = [angle * math.pi / 180 for angle in q]
    return SZ + L1 * math.sin(a) + L2 * math.sin(a + b) + TOOL * math.sin(a + b + c)


def far_end_lift(contact_pose):
    """Lift at the far edge, elbow fixed: list of poses until the tip is 30 mm up."""
    target_y = Y0 - ARM_ROW_COMMANDS_MM[0]
    shoulder, elbow, _ = contact_pose
    path = []
    # Not plain IK: here it would pass the elbow's pulse limit.
    for index in range(1, 121):
        a = shoulder + index * 0.25
        ar, br = a * math.pi / 180, elbow * math.pi / 180
        wrist_y = SY + L1 * math.cos(ar) + L2 * math.cos(ar + br)
        cosine = (target_y - wrist_y) / TOOL
        if not -1 <= cosine <= 1:
            raise ValueError("Far-end lift geometry out of range")
        pen_angle = -math.acos(cosine) * 180 / math.pi
        pose = (a, elbow, pen_angle - a - elbow)
        check(pose)
        path.append(pose)
        if tip_height(pose) >= TRANSFER_CLEARANCE_MM:
            return path
    raise ValueError("Far-end lift cannot reach its planned clearance")


DRAW_CRUISE_MS = 110
DRAW_SLOW_MS = 300
DRAW_RAMP_STEPS = 28


def drawing_delay(i, n):
    """Wait (ms) before step i of n: slow at both ends, faster in the middle."""
    # Cosine ramp; short lines never reach cruise speed.
    edge = min(i, n - 1 - i)
    t = min(1.0, edge / float(DRAW_RAMP_STEPS))
    blend = (1.0 - math.cos(math.pi * t)) / 2.0
    slow_speed = 1.0 / DRAW_SLOW_MS
    cruise_speed = 1.0 / DRAW_CRUISE_MS
    return int(round(1.0 / (slow_speed + (cruise_speed - slow_speed) * blend)))


def move(path, smooth=False, lift=False):
    """Check all poses, then send each; smooth = drawn line, lift = 140 ms a pose."""
    for q in path: check(q)
    n = len(path)
    for i,q in enumerate(path):
        delay = drawing_delay(i,n) if smooth else (140 if lift else 65)
        # Wait first, so a line's first step is slow too.
        if smooth:
            time.sleep_ms(delay)
        output(q)
        if not smooth:
            time.sleep_ms(delay)
    time.sleep_ms(300)


def start_servo_driver():
    """Start the PCA9685 servo board at 50 Hz, all outputs off; return the bus."""
    servo_bus = I2C(0, sda=Pin(23), scl=Pin(22), freq=100000)
    if ADDR not in servo_bus.scan():
        raise RuntimeError("PCA9685 not found")
    servo_bus.writeto_mem(ADDR, 0, bytes([0x30]))
    servo_bus.writeto_mem(ADDR, 0xFE, bytes([121]))
    servo_bus.writeto_mem(ADDR, 1, bytes([4]))
    for channel in range(16):
        servo_bus.writeto_mem(ADDR, 6 + 4 * channel, bytes([0, 0, 0, 16]))
    servo_bus.writeto_mem(ADDR, 0, bytes([0x20]))
    time.sleep_ms(10)
    servo_bus.writeto_mem(ADDR, 0, bytes([0xA0]))
    time.sleep_ms(10)
    return servo_bus


def raised_transfer(start, end):
    """Check a pen-up move keeps the tip 29.9 mm up. Out: its poses."""
    path = joint_path(start, end)
    for pose in path:
        check(pose)
        if tip_height(pose) < MIN_TRANSFER_CLEARANCE_MM:
            raise ValueError("Pen-up transfer is too close to the board")
    return path


def pen_lift_stages(contact_pose, hover_pose):
    """Pen lift: shoulder up, elbow up to 30 mm, then to hover_pose.
    Out: (shoulder-up pose, elbow-up pose, path to hover_pose)."""
    shoulder, elbow, wrist = contact_pose
    shoulder_up = (shoulder + PEN_SHOULDER_LEAD_DEG, elbow, wrist)

    # Wrist turns back as the elbow lifts, so the pen keeps its angle.
    for step in range(1, 161):
        bend = step * 0.25
        elbow_up = (shoulder_up[0], elbow + bend, wrist - bend)
        check(elbow_up)
        if tip_height(elbow_up) >= TRANSFER_CLEARANCE_MM:
            break
    else:
        raise ValueError("Elbow lift cannot reach the planned clearance")

    shoulder_path = joint_path(contact_pose, shoulder_up)
    elbow_path = joint_path(shoulder_up, elbow_up)
    last_height = tip_height(contact_pose)
    for path in (shoulder_path, elbow_path):
        for pose in path:
            check(pose)
            height = tip_height(pose)
            if height < last_height - 0.01:
                raise ValueError("Pen would drop during the lift")
            last_height = height

    return shoulder_up, elbow_up, raised_transfer(elbow_up, hover_pose)


def wait_for_start():
    """Wait for a clean press of the start button, then beep (run alone only)."""
    button = Pin(START_BUTTON_PIN, Pin.IN, Pin.PULL_UP)
    buzzer = Pin(BUZZER_PIN, Pin.OUT, value=0)
    print("Press the start button to draw the grid.")
    # Debounce: wait for a release, then a press.
    for expected in (1, 0):
        while True:
            while button.value() != expected:
                time.sleep_ms(5)
            time.sleep_ms(BUTTON_DEBOUNCE_MS)
            if button.value() == expected:
                break

    if BUZZER_ACTIVE:
        buzzer.value(1)
        try:
            time.sleep_ms(BUZZER_DURATION_MS)
        finally:
            buzzer.value(0)
    else:
        tone = PWM(buzzer, freq=BUZZER_FREQUENCY_HZ, duty=512)
        try:
            time.sleep_ms(BUZZER_DURATION_MS)
        finally:
            tone.deinit()
            buzzer.init(Pin.OUT, value=0)


def run():
    """Draw the four arm lines, then the four rack lines; end at step 319, pen up."""
    global bus
    mm_per_step = MM_PER_TURN / STEPS_PER_TURN
    first_x = round(RACK_INSET_MM / mm_per_step)
    columns = [
        first_x + round(SQUARE_SIDE_MM * index / (GRID_CELLS * mm_per_step))
        for index in range(GRID_CELLS + 1)
    ]
    if not 0 < columns[0] < columns[-1] < int(RACK_TRAVEL_MM / mm_per_step):
        raise ValueError("Grid exceeds the configured rack travel")

    distances = ARM_ROW_COMMANDS_MM
    contact = [ik(Y0 - distance, 0) for distance in distances]
    hovers = [far_end_lift(contact[0])[-1]]
    for index in range(1, len(distances)):
        tilt = TRANSFER_LIFT_TILT_DEG if index == GRID_CELLS else 0.0
        hovers.append(ik(Y0 - distances[index], TRANSFER_CLEARANCE_MM, tilt))
    lift_stages = [pen_lift_stages(down, hover) for down, hover in zip(contact, hovers)]
    drawing_path = cartesian_path(distances[0], 0, distances[-1], 0)
    # Higher hover for changing rows, except the far edge (near the shoulder limit).
    rack_hovers = [hovers[0]] + [
        (shoulder + RACK_SHOULDER_LIFT_DEG, elbow, wrist)
        for shoulder, elbow, wrist in hovers[1:]
    ]
    high_rack_pose = rack_hovers[-1]

    # Check the whole plan first; paths are rebuilt later to save ESP32 memory.
    for path in (contact, drawing_path):
        for pose in path:
            check(pose)
    check(REF)
    raised_transfer(REF, hovers[-1])
    raised_transfer(hovers[-1], hovers[0])
    raised_transfer(hovers[-1], high_rack_pose)
    raised_transfer(high_rack_pose, hovers[-1])
    raised_transfer(hovers[0], REF)
    for source_row in range(1, GRID_CELLS + 1):
        raised_transfer(hovers[source_row], rack_hovers[source_row])
        raised_transfer(rack_hovers[source_row], hovers[source_row - 1])

    enable = Pin(25, Pin.OUT, value=1)
    step = Pin(26, Pin.OUT, value=0)
    direction = Pin(27, Pin.OUT, value=AWAY_FROM_START_DIR)
    rack_position = 0

    def rack_move(target):
        """Step the carriage to rack step target, then wait 300 ms."""
        nonlocal rack_position
        delta = target - rack_position
        increment = 1 if delta > 0 else -1
        direction.value(AWAY_FROM_START_DIR if delta > 0 else 1 - AWAY_FROM_START_DIR)
        time.sleep_ms(2)
        for _ in range(abs(delta)):
            step.value(1)
            time.sleep_us(20)
            step.value(0)
            rack_position += increment
            time.sleep_us(1_000_000 // RACK_STEP_RATE - 20)
        time.sleep_ms(300)

    def lower_at(row):
        """Pen down in this row: the lift stages in reverse."""
        shoulder_up, elbow_up, _ = lift_stages[row]
        move(raised_transfer(hovers[row], elbow_up), lift=True)
        move(joint_path(elbow_up, shoulder_up), lift=True)
        move(joint_path(shoulder_up, contact[row]), lift=True)
        time.sleep_ms(SETTLE_MS)

    def lift_at(row):
        """Pen up in this row, then to its hover pose."""
        shoulder_up, elbow_up, to_hover = lift_stages[row]
        move(joint_path(contact[row], shoulder_up), lift=True)
        move(joint_path(shoulder_up, elbow_up), lift=True)
        move(to_hover, lift=True)
        time.sleep_ms(LIFT_SETTLE_MS)

    try:
        wait_for_start()
        print("Starting grid. Maximum rack position: %.1f mm from the starting end."
              % (columns[-1] * mm_per_step))
        bus = start_servo_driver()
        output(REF)
        time.sleep_ms(SETTLE_MS)

        move(raised_transfer(REF, hovers[-1]))
        enable.value(0)
        time.sleep_ms(2)
        rack_move(columns[0])
        move(raised_transfer(hovers[-1], hovers[0]))

        # Keep the shoulder lift in place for the first column shift.
        for index, column in enumerate(columns):
            if index == 1:
                move(raised_transfer(hovers[-1], high_rack_pose), lift=True)
                time.sleep_ms(LIFT_SETTLE_MS)
                rack_move(column)
                move(raised_transfer(high_rack_pose, hovers[-1]), lift=True)
                move(raised_transfer(hovers[-1], hovers[0]))
            elif index:
                move(raised_transfer(hovers[-1], hovers[0]))
                rack_move(column)
            lower_at(0)
            move(drawing_path, smooth=True)
            time.sleep_ms(SETTLE_MS)
            lift_at(GRID_CELLS)

        # Rack lines: alternate direction so every move draws.
        for index, row in enumerate(range(GRID_CELLS, -1, -1)):
            if index:
                previous_row = row + 1
                move(raised_transfer(hovers[previous_row], rack_hovers[previous_row]), lift=True)
                move(raised_transfer(rack_hovers[previous_row], hovers[row]))
            lower_at(row)
            target = columns[-1] if index % 2 else columns[0]
            rack_move(target)
            time.sleep_ms(SETTLE_MS)
            lift_at(row)

        move(raised_transfer(hovers[0], REF))
        print("Grid complete. Pen lifted and arm at reference.")
    except (KeyboardInterrupt, OSError, RuntimeError) as error:
        print("Stopped:", error)
    finally:
        step.value(0)
        enable.value(1)
        print("Rack disabled. Servos may still hold their last pose.")


if __name__ == "__main__":
    run()
