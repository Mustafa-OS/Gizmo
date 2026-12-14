# dot.py - This file has the calibrated dot - the arm taps the pen in each of the nine boxes.
# draw.py uses its numbers for the machine's dots.
#
# Version history:
#   7 Dec 2026   first calibrated dots
#   8 Dec 2026   recalibrated
#
# ChatGPT was used to code this file: the numbers were calibrated by us, and we iterated through this code many times till eventually calibrating the robot well enough.
# The prompting strategy was to ask for one tap per box, then correct it from each test dot. 
# To test, instead of drawing a dot in all 9 boxes, we also got it to only makes dots in each of the rows
# This was because we found that performance was generally consistent within the rows.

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

# True: start at step 319, where grid.py ends; False: start at step 0.
START_AT_GRID_END = True
ARM_ROW_BOUNDARIES_MM = (130.0, 95.33, 63.70, 26.0)
DOT_FORWARD_OFFSETS_MM = (0.0, -10.0, -10.0)  # Far row to near row.
DOT_HOLD_MS = 100
TAP_SETTLE_MS = 150
RACK_CLEARANCE_SETTLE_MS = 300
TRANSFER_CLEARANCE_MM = 30.0
SETTLE_MS = 1500
GRID_CELLS = 3
MIN_TRANSFER_CLEARANCE_MM = 29.9
TAP_SHOULDER_DEG = 6.0
FAR_ROW_PRE_TAP_HEIGHT_MM = 5.0
FAR_ROW_RETURN_HEIGHT_MM = 8.0
FAR_ROW_EXTRA_SHOULDER_DROP_DEG = 5.0
FAR_ROW_MIN_CONTACT_HEIGHT_MM = -8.5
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

def joint_path(a,b):
    """List of poses from a to b, at most 0.35 deg per joint a step."""
    n = max(1,int(math.ceil(max(abs(x-y) for x,y in zip(a,b))/0.35)))
    return [tuple(x+(y-x)*i/n for x,y in zip(a,b)) for i in range(1,n+1)]

def tip_height(q):
    """Pen tip height above the board (mm) for a pose."""
    a, b, c = [angle * math.pi / 180 for angle in q]
    return SZ + L1 * math.sin(a) + L2 * math.sin(a + b) + TOOL * math.sin(a + b + c)


def shoulder_pose_at_height(pose, elbow_offset=0.0, target_height_mm=0.0):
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
    """Lift at the far row, elbow fixed: list of poses until the tip is 30 mm up."""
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


def move(path, delay_ms=65):
    """Check every pose first, then send each and hold it delay_ms."""
    for pose in path:
        check(pose)
    for pose in path:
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
    """Check a pen-up move keeps the tip 29.9 mm up. Out: its poses."""
    path = joint_path(start, end)
    for pose in path:
        check(pose)
        if tip_height(pose) < MIN_TRANSFER_CLEARANCE_MM:
            raise ValueError("Pen-up transfer is too close to the board")
    return path


def wait_for_start():
    """Wait for a clean press of the start button, then beep (run alone only)."""
    button = Pin(START_BUTTON_PIN, Pin.IN, Pin.PULL_UP)
    buzzer = Pin(BUZZER_PIN, Pin.OUT, value=0)
    print("Press the start button to add nine dots.")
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
    """Run alone: check every pose, wait for the button, then tap all nine dots."""
    global bus
    mm_per_step = MM_PER_TURN / STEPS_PER_TURN
    first_x = round(RACK_INSET_MM / mm_per_step)
    column_edges = [
        first_x + round(SQUARE_SIDE_MM * index / (GRID_CELLS * mm_per_step))
        for index in range(GRID_CELLS + 1)
    ]
    if not 0 < column_edges[0] < column_edges[-1] < int(RACK_TRAVEL_MM / mm_per_step):
        raise ValueError("Grid exceeds the configured rack travel")
    columns = [round((left + right) / 2) for left, right in zip(column_edges, column_edges[1:])]
    cell_depth_mm = SQUARE_SIDE_MM / GRID_CELLS
    distances = [
        near + (far - near) * (0.5 + offset / cell_depth_mm)
        for far, near, offset in zip(
            ARM_ROW_BOUNDARIES_MM, ARM_ROW_BOUNDARIES_MM[1:], DOT_FORWARD_OFFSETS_MM
        )
    ]
    contact = [ik(Y0 - distance, 0) for distance in distances]
    for row, offset in enumerate(DOT_ELBOW_OFFSETS_DEG):
        if offset:
            contact[row] = shoulder_pose_at_height(contact[row], offset)
    shoulder, elbow, wrist = contact[0]
    five_degree_pose = (shoulder - FAR_ROW_EXTRA_SHOULDER_DROP_DEG, elbow, wrist)
    stroke_mm = FAR_ROW_RETURN_HEIGHT_MM - tip_height(five_degree_pose)
    far_row_down_pose = shoulder_pose_at_height(
        five_degree_pose, target_height_mm=FAR_ROW_PRE_TAP_HEIGHT_MM - stroke_mm
    )
    far_row_return_pose = shoulder_pose_at_height(
        contact[0], target_height_mm=FAR_ROW_RETURN_HEIGHT_MM
    )
    hovers = [far_end_lift(contact[0], Y0 - distances[0])[-1]]
    hovers.extend(ik(Y0 - distance, TRANSFER_CLEARANCE_MM) for distance in distances[1:])
    ready_to_tap = [(shoulder + TAP_SHOULDER_DEG, elbow, wrist) for shoulder, elbow, wrist in contact]
    ready_to_tap[0] = shoulder_pose_at_height(
        contact[0], target_height_mm=FAR_ROW_PRE_TAP_HEIGHT_MM
    )
    rack_hovers = [(shoulder + RACK_SHOULDER_LIFT_DEG, elbow, wrist) for shoulder, elbow, wrist in hovers]

    # Check the whole plan before powering either axis.
    check(REF)
    raised_transfer(REF, rack_hovers[-1])
    raised_transfer(rack_hovers[0], REF)
    for row, (rack_hover, ready, down) in enumerate(zip(rack_hovers, ready_to_tap, contact)):
        for pose in joint_path(rack_hover, ready):
            check(pose)
            if tip_height(pose) < tip_height(ready) - 0.01:
                raise ValueError("Dot approach goes below its pre-tap height")
        if row == 0:
            # Allow the extra press only on the far-row tap path.
            for pose in joint_path(ready, far_row_down_pose):
                check(pose, min_tip_height_mm=FAR_ROW_MIN_CONTACT_HEIGHT_MM)
        else:
            for pose in joint_path(ready, down):
                check(pose)
        if row:
            raised_transfer(rack_hover, rack_hovers[row - 1])

    check(far_row_return_pose)
    for pose in joint_path(far_row_return_pose, rack_hovers[0]):
        check(pose)

    enable = Pin(25, Pin.OUT, value=1)
    step = Pin(26, Pin.OUT, value=0)
    direction = Pin(27, Pin.OUT, value=AWAY_FROM_START_DIR)
    rack_position = column_edges[-1] if START_AT_GRID_END else 0

    def rack_move(target):
        """Step the carriage to rack step target, then wait 300 ms."""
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
        time.sleep_ms(300)

    def tap_dot(row):
        """Tap one dot in this row (0-2) and go back up to the row's hover."""
        ready = ready_to_tap[row]
        move(joint_path(rack_hovers[row], ready))
        time.sleep_ms(TAP_SETTLE_MS)

        # The elbow and wrist hold their angles through the quick tap.
        output(far_row_down_pose if row == 0 else contact[row])
        time.sleep_ms(DOT_HOLD_MS)
        recovery = far_row_return_pose if row == 0 else ready
        output(recovery)
        time.sleep_ms(TAP_SETTLE_MS)

        move(joint_path(recovery, rack_hovers[row]))
        time.sleep_ms(RACK_CLEARANCE_SETTLE_MS)

    try:
        wait_for_start()
        bus = start_servo_driver()
        output(REF)
        time.sleep_ms(SETTLE_MS)
        move(raised_transfer(REF, rack_hovers[-1]))
        enable.value(0)
        time.sleep_ms(2)

        dot_number = 0
        for index, row in enumerate(range(GRID_CELLS - 1, -1, -1)):
            if index:
                move(raised_transfer(rack_hovers[row + 1], rack_hovers[row]))
                time.sleep_ms(RACK_CLEARANCE_SETTLE_MS)
            from_right = START_AT_GRID_END != bool(index % 2)
            for column in reversed(columns) if from_right else columns:
                rack_move(column)
                dot_number += 1
                print("Dot %d of 9" % dot_number)
                tap_dot(row)

        move(raised_transfer(rack_hovers[0], REF))
        print("Nine dots complete. Arm at reference.")
    except (KeyboardInterrupt, OSError, RuntimeError) as error:
        print("Stopped:", error)
    finally:
        step.value(0)
        enable.value(1)


if __name__ == "__main__":
    run()
