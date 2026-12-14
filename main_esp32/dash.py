# dash.py - This file has the calibrated dash. 
#  draw.py uses its numbers and checks for every mark.
#
# Version history:
#   7 Dec 2026   first calibrated dashes
#   8 Dec 2026   all nine boxes; recalibrated with a shoulder drop for each box
#
# ChatGPT was used to code this file: the numbers were calibrated by us, and we iterated through this code many times till eventually calibrating the robot well enough.
# The prompting strategy was to give it our arm lengths, then feed back each test dash until it lined up.

from machine import Pin, I2C
import gc
import math
import time

# Arm geometry (mm) and servo scale (us per degree).
L1, L2, TOOL = 99.987, 121.368, 50.0
SY, SZ = -45.0, 87.4
S = E = W = 2000.0 / 180.0
REF = (90.0, -90.0, 0.0)
Y0 = 133.0
ADDR = 0x40
# Shoulder A, shoulder B (mirrored), elbow, wrist.
SERVO_CHANNELS = (0, 15, 4, 5)
# Software pulse limits (us), same order.
LIMITS = ((1100,1900),(1100,1900),(1070,1980),(900,1750))

# True: start at step 319, where grid.py ends; False: start at step 0.
START_AT_GRID_END = True
ARM_ROW_BOUNDARIES_MM = (130.0, 95.33, 63.70, 26.0)
DOT_FORWARD_OFFSETS_MM = (0.0, -10.0, -10.0)  # Far row to near row.
DASH_HALF_WIDTH_MM = 5.0
FAR_ROW_STROKE_MM = 10.0
RUN_ROWS = (1, 2, 3)
PRE_STROKE_SETTLE_MS = 1000
SHOULDER_DROP_DEG = 4.0
# Extra shoulder drop (deg) for each box, 1 to 9.
SHOULDER_STROKE_DROPS_DEG = (0.5, 0.5, 0.5, 1.0, 1.0, 2.0, 3.0, 1.0, 3.0)
MIN_LOWERED_STROKE_TIP_HEIGHT_MM = -1.5
NEAR_ROW_TIP_HEIGHT_MM = 10.0
MIDDLE_ROW_TIP_HEIGHT_MM = 6.0
NEAR_WRIST_TRIM_DEG = 4.0
NEAR_ELBOW_TRIM_DEG = -1.0
BOX_PEN_TILT_DEG = -16.75
FAR_ROW_TIP_HEIGHT_MM = 3.0
FAR_ROW_WRIST_OFFSET_DEG = 5.0
BOX_LEG_MOVE_DEG = 2.0
TAP_SETTLE_MS = 150
RACK_CLEARANCE_SETTLE_MS = 300
TRANSFER_CLEARANCE_MM = 30.0
SETTLE_MS = 1500
GRID_CELLS = 3
MIN_TRANSFER_CLEARANCE_MM = 29.9
DOT_ELBOW_OFFSETS_DEG = (0.0, 3.0, 2.0)  # Far row to near row.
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

def check(q, min_tip_height_mm=-0.01):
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
    if min(ez,wz)<10 or tip < min_tip_height_mm:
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

def joint_path(start, end, reverse_from=None):
    """Poses start to end, max 0.35 deg a step; or back from step reverse_from."""
    a, b, c = start
    da, db, dc = end[0] - a, end[1] - b, end[2] - c
    count = max(1, int(math.ceil(max(abs(da), abs(db), abs(dc)) / 0.35)))
    indices = range(1, count + 1) if reverse_from is None else range(reverse_from - 1, -1, -1)
    for index in indices:
        yield (a + da * index / count, b + db * index / count, c + dc * index / count)

def tip_height(q):
    """Pen tip height above the board (mm) for a pose."""
    a, b, c = [angle * math.pi / 180 for angle in q]
    return SZ + L1 * math.sin(a) + L2 * math.sin(a + b) + TOOL * math.sin(a + b + c)


def adjusted_contact(pose, elbow_offset, target_height_mm=0.0):
    """Add elbow_offset, then turn the shoulder so the tip is at target_height_mm."""
    shoulder, elbow, wrist = pose
    elbow += elbow_offset

    a, b, c = (math.radians(angle) for angle in (shoulder, elbow, wrist))
    reach = L1 * math.cos(a) + L2 * math.cos(a + b) + TOOL * math.cos(a + b + c)
    height = tip_height((shoulder, elbow, wrist)) - SZ
    radius = math.sqrt(reach * reach + height * height)
    correction = math.asin((target_height_mm - SZ) / radius) - math.atan2(height, reach)
    return shoulder + math.degrees(correction), elbow, wrist


def far_end_lift(contact_pose, target_y):
    """Lift at the far row, elbow fixed: the first pose with the tip 30 mm up."""
    shoulder, elbow, _ = contact_pose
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
        if tip_height(pose) >= TRANSFER_CLEARANCE_MM:
            return pose
    raise ValueError("Far-end lift cannot reach its planned clearance")


def move(path, delay_ms=65):
    """Check, send and hold (delay_ms) each pose in turn."""
    for pose in path:
        check(pose)
        output(pose)
        time.sleep_ms(delay_ms)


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
    """Check a pen-up move keeps the tip 29.9 mm up. Out: (start, end)."""
    path = joint_path(start, end)
    for pose in path:
        check(pose)
        if tip_height(pose) < MIN_TRANSFER_CLEARANCE_MM:
            raise ValueError("Pen-up transfer is too close to the board")
    return start, end


def run():
    """Run alone: check every pose, then draw a dash in each box of RUN_ROWS."""
    global bus
    gc.collect()
    if not RUN_ROWS or any(row not in (1, 2, 3) for row in RUN_ROWS):
        raise ValueError("Choose one or more rows from 1, 2, and 3")

    mm_per_step = MM_PER_TURN / STEPS_PER_TURN
    first_x = round(RACK_INSET_MM / mm_per_step)
    cell_depth_mm = SQUARE_SIDE_MM / GRID_CELLS
    column_edges = [
        first_x + round(SQUARE_SIDE_MM * index / (GRID_CELLS * mm_per_step))
        for index in range(GRID_CELLS + 1)
    ]
    if not 0 < column_edges[0] < column_edges[-1] < int(RACK_TRAVEL_MM / mm_per_step):
        raise ValueError("Grid exceeds the configured rack travel")

    half_steps = round(DASH_HALF_WIDTH_MM / mm_per_step)
    far_stroke_steps = round(FAR_ROW_STROKE_MM / mm_per_step)
    starts = [round((left + right) / 2) + half_steps
              for left, right in zip(column_edges, column_edges[1:])]
    for left, start, right in zip(column_edges, starts, column_edges[1:]):
        if not left < start - max(2 * half_steps, far_stroke_steps) < start < right:
            raise ValueError("Dash does not fit inside its grid cell")

    distances = [
        near + (far - near) * (0.5 + offset / cell_depth_mm)
        for far, near, offset in zip(
            ARM_ROW_BOUNDARIES_MM, ARM_ROW_BOUNDARIES_MM[1:], DOT_FORWARD_OFFSETS_MM
        )
    ]
    far_y, middle_y, near_y = [Y0 - distance for distance in distances]
    near_base = adjusted_contact(ik(near_y, 0), DOT_ELBOW_OFFSETS_DEG[2])
    near_down = adjusted_contact(
        (near_base[0], near_base[1], near_base[2] + NEAR_WRIST_TRIM_DEG),
        NEAR_ELBOW_TRIM_DEG, NEAR_ROW_TIP_HEIGHT_MM,
    )
    middle_base = adjusted_contact(ik(middle_y, 0), DOT_ELBOW_OFFSETS_DEG[1])
    middle_down = adjusted_contact(middle_base, 0.0, MIDDLE_ROW_TIP_HEIGHT_MM)

    shoulder, elbow, _ = ik(far_y, 0, BOX_PEN_TILT_DEG)
    shoulder += BOX_LEG_MOVE_DEG
    elbow -= BOX_LEG_MOVE_DEG
    ar, br = math.radians(shoulder), math.radians(elbow)
    wrist_z = SZ + L1 * math.sin(ar) + L2 * math.sin(ar + br)
    if not -TOOL <= wrist_z <= TOOL:
        raise ValueError("Wrist cannot reach the sweep pose")
    pen_angle = -180.0 + math.degrees(math.asin(wrist_z / TOOL))
    wrist = pen_angle - shoulder - elbow + FAR_ROW_WRIST_OFFSET_DEG
    far_down = adjusted_contact((shoulder, elbow, wrist), 0.0, FAR_ROW_TIP_HEIGHT_MM)

    hovers = (
        ik(near_y, TRANSFER_CLEARANCE_MM),
        ik(middle_y, TRANSFER_CLEARANCE_MM),
        far_end_lift(ik(far_y, 0), far_y),
    )
    rack_hovers = [(shoulder + RACK_SHOULDER_LIFT_DEG, elbow, wrist)
                   for shoulder, elbow, wrist in hovers]
    down_poses = (near_down, middle_down, far_down)
    stroke_poses = {}
    for cell, drop in enumerate(SHOULDER_STROKE_DROPS_DEG, 1):
        shoulder, elbow, wrist = down_poses[(cell - 1) // GRID_CELLS]
        stroke_poses[cell] = (shoulder - drop, elbow, wrist)
    ready_poses = (near_down,
                   (middle_down[0] + SHOULDER_DROP_DEG, middle_down[1], middle_down[2]),
                   (far_down[0] + SHOULDER_DROP_DEG, far_down[1], far_down[2]))
    far_wrist_first = (rack_hovers[2][0], rack_hovers[2][1], far_down[2])
    wrist_path = (rack_hovers[2], far_wrist_first)
    approaches = (
        (rack_hovers[0], near_down),
        (rack_hovers[1], ready_poses[1]),
        (far_wrist_first, ready_poses[2]),
    )

    check(REF)
    last_row = max(RUN_ROWS)
    entry_path = raised_transfer(REF, rack_hovers[0])
    row_transfers = [
        raised_transfer(rack_hovers[index], rack_hovers[index + 1])
        for index in range(last_row - 1)
    ]
    return_path = raised_transfer(rack_hovers[last_row - 1], REF)
    lift_paths = tuple(zip(ready_poses, rack_hovers))
    for row in RUN_ROWS:
        index = row - 1
        ready = ready_poses[index]
        segments = (wrist_path, approaches[index]) if row == 3 else (approaches[index],)
        for segment in segments:
            for pose in joint_path(*segment):
                check(pose)
                if tip_height(pose) < tip_height(ready) - 0.01:
                    raise ValueError("Approach goes below its planned height")
        for segment in ((ready, down_poses[index]), lift_paths[index]):
            for pose in joint_path(*segment):
                check(pose)

    for cell, down in stroke_poses.items():
        row_index = (cell - 1) // GRID_CELLS
        if row_index + 1 in RUN_ROWS:
            # The extra press has its own lower tip limit.
            for pose in joint_path(ready_poses[row_index], down):
                check(pose, min_tip_height_mm=MIN_LOWERED_STROKE_TIP_HEIGHT_MM)

    enable = Pin(25, Pin.OUT, value=1)
    step = Pin(26, Pin.OUT, value=0)
    direction = Pin(27, Pin.OUT, value=AWAY_FROM_START_DIR)
    rack_position = column_edges[-1] if START_AT_GRID_END else 0

    def rack_move(target, settle_ms=300):
        """Step the carriage to rack step target, then wait settle_ms."""
        nonlocal rack_position
        delta = target - rack_position
        direction.value(AWAY_FROM_START_DIR if delta > 0 else 1 - AWAY_FROM_START_DIR)
        time.sleep_ms(2)
        for _ in range(abs(delta)):
            step.value(1)
            time.sleep_us(20)
            step.value(0)
            time.sleep_us(1_000_000 // RACK_STEP_RATE - 20)
        rack_position = target
        time.sleep_ms(settle_ms)

    try:
        bus = start_servo_driver()
        output(REF)
        time.sleep_ms(SETTLE_MS)
        move(joint_path(*entry_path))
        enable.value(0)
        time.sleep_ms(2)

        for row in range(1, last_row + 1):
            index = row - 1
            if index:
                move(joint_path(*row_transfers[index - 1]))
                time.sleep_ms(RACK_CLEARANCE_SETTLE_MS)
            if row not in RUN_ROWS:
                continue

            from_right = START_AT_GRID_END != bool(index % 2)
            row_starts = reversed(starts) if from_right else starts
            stroke_steps = far_stroke_steps if row == 3 else 2 * half_steps
            for cell, start in enumerate(row_starts, index * GRID_CELLS + 1):
                rack_move(start)
                stroke_pose = stroke_poses[cell]
                print("Cell %d | estimated tip %.1f mm" % (cell, tip_height(stroke_pose)))
                if row == 1:
                    completed = 0
                    start_pose, end_pose = approaches[index]
                    try:
                        for pose in joint_path(start_pose, end_pose):
                            check(pose)
                            output(pose)
                            completed += 1
                            time.sleep_ms(65)
                        try:
                            output(stroke_pose)
                            time.sleep_ms(PRE_STROKE_SETTLE_MS)
                            rack_move(start - stroke_steps, settle_ms=0)
                        finally:
                            output(end_pose)
                    finally:
                        move(joint_path(start_pose, end_pose, reverse_from=completed))
                else:
                    if row == 3:
                        move(joint_path(*wrist_path))
                        time.sleep_ms(TAP_SETTLE_MS)
                    move(joint_path(*approaches[index]))
                    time.sleep_ms(TAP_SETTLE_MS)
                    output(stroke_pose)
                    try:
                        time.sleep_ms(PRE_STROKE_SETTLE_MS)
                        rack_move(start - stroke_steps, settle_ms=0)
                    finally:
                        output(ready_poses[index])
                        time.sleep_ms(TAP_SETTLE_MS)
                        move(joint_path(*lift_paths[index]))
                time.sleep_ms(RACK_CLEARANCE_SETTLE_MS)

        move(joint_path(*return_path))
        print("Selected cells complete. Arm at reference.")
    except (KeyboardInterrupt, OSError, RuntimeError) as error:
        print("Stopped:", error)
    finally:
        step.value(0)
        enable.value(1)


if __name__ == "__main__":
    run()
