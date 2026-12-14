#!/usr/bin/env python3
"""calibrate_headband.py: this file measures how the GY-521 sits on the head and writes it into
headband/src/HeadbandConfig.h, so looking at the board reads zero. This is crucial as otherwise you would have false readings and uncalled for movement.

How it works - you wear the headband, sit at the board and follow the voice: look at the board, then tip
each ear down, holding each position until the click.

Claude AI was used to code this file, using Opus 5.5. This file runs locally on the laptop and not in the microcontroller.
The prompting strategy was to describe the poses we hold still (for example: 'I want to tilt my right ear towards my right shoulder and same for the left side') and ask it to work out the angle.
"""
# Version history:
#   5 Dec 2026   first version: ear tilts and nods, held still, said aloud
#   7 Dec 2026   forward can come from the two ear tips alone
#   8 Dec 2026   asks only for the tilts, as the game steers with roll alone (ie left and right movement)


import argparse
import glob
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.abspath(os.path.join(HERE, ".."))                 # the folder with headband/ in it
CONFIG = os.path.join(BUILD, "headband", "src", "HeadbandConfig.h")
POSES_FILE = os.path.join(HERE, "calibration_poses.json")         # the last run's readings
FQBN = "esp32:esp32:XIAO_ESP32S3:USBMode=hwcdc"   # arduino-cli's name for the XIAO ESP32-S3
MOUNT_BLOCK = r"// BEGIN MOUNT\n(.*?)// END MOUNT(?=\n)"   # kMount's block in HeadbandConfig.h
MOVES = ("left", "right")                       # the two ear tips
STEPS = [               # (position, what it says), in order
    ("centre", "Look straight at the board."),
    ("left", "Tip your left ear down, towards your left shoulder."),
    ("centre", "Back to the centre."),
    ("right", "Tip your right ear down, towards your right shoulder."),
    ("centre", "Back to the centre."),
]
EXPECT = {"centre": "should be 0, 0", "left": "roll -, pitch about 0", "right": "roll +, pitch about 0"}
HOLD_S = 2.0            # each position: the last 2 s of readings
SETTLE_S = 2.0          # after each instruction, time to get there before it records
TRIES = 3               # goes at each position before it gives up
MIN_TURN_DEG = 12       # a tip smaller than this says little about the axes: left out
ASK_TURN_DEG = 15       # while recording, smaller than this and it asks you to go further
CENTRE_TOL_DEG = 8      # back to the centre: within this of the first centre
GYRO_PER_DPS = 65.5     # the headband's D lines: raw gyro units per deg/s
CLICK = "/System/Library/Sounds/Tink.aiff"


# ---- 3-vector helpers (lists); angle is in degrees
def sub(a, b): return [x - y for x, y in zip(a, b)]
def add(a, b): return [x + y for x, y in zip(a, b)]
def dot(a, b): return sum(x * y for x, y in zip(a, b))
def norm(a): return math.sqrt(dot(a, a))
def unit(a):
    n = norm(a)
    return [x / n for x in a]
def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
def angle(a, b):
    return math.degrees(math.acos(max(-1.0, min(1.0, dot(unit(a), unit(b))))))
def mean_dir(vs):
    return unit([sum(unit(v)[k] for v in vs) for k in range(3)])


def tilt(head):
    """(roll, pitch) in degrees of a head-frame gravity reading, as TiltFilter does it."""
    ax, ay, az = head
    return (math.degrees(math.atan2(ay, az)), math.degrees(math.atan2(-ax, math.hypot(ay, az))))


def apply(mount, v):
    """Module axes -> head frame (forward, left, up)."""
    return [dot(row, v) for row in mount]


def unapply(mount, v):
    """Head frame -> module axes (the transpose, as the rows are at right angles)."""
    return [sum(mount[i][j] * v[i] for i in range(3)) for j in range(3)]


# ---- HeadbandConfig.h
def read_mount(text):
    """(kMount rows, kMountFrom) from HeadbandConfig.h's text; exits if it can't read them."""
    m = re.search(MOUNT_BLOCK, text, re.S)
    if not m:
        sys.exit("HeadbandConfig.h has no BEGIN MOUNT / END MOUNT block")
    rows = re.findall(r"\{\s*([-\d.]+)f,\s*([-\d.]+)f,\s*([-\d.]+)f\}", m.group(1))
    label = re.search(r'kMountFrom = "([^"]*)"', m.group(1))
    if len(rows) != 3 or not label:
        sys.exit("couldn't read kMount from HeadbandConfig.h")
    return [[float(x) for x in r] for r in rows], label.group(1)


def write_mount(text, mount, label):
    """HeadbandConfig.h's text with a new mount block and label in place of the old."""
    fmt = lambda r: "{%s}" % ", ".join("%8.5ff" % (v + 0.0) for v in r)
    block = ("// BEGIN MOUNT\nconstexpr float kMount[3][3] = {\n"
             "    %s,   // forward\n    %s,   // left\n    %s,   // up\n};\n"
             'constexpr const char* kMountFrom = "%s";\n// END MOUNT'
             % (fmt(mount[0]), fmt(mount[1]), fmt(mount[2]), label))
    new, n = re.subn(MOUNT_BLOCK, lambda _: block, text, flags=re.S)
    if n != 1:
        sys.exit("HeadbandConfig.h has no BEGIN MOUNT / END MOUNT block")
    return new


# ---- the headband's serial lines
def parse_d(line):
    """(ms, accel, gyro in deg/s) from a 'D,ms,ax,ay,az,temp,gx,gy,gz' line, else None."""
    i = line.find("D,")
    if i < 0:
        return None
    f = line[i:].strip().split(",")
    if len(f) != 9:
        return None
    try:
        v = [int(x) for x in f[1:]]
    except ValueError:
        return None
    return v[0], v[1:4], [g / GYRO_PER_DPS for g in v[5:8]]


def ready_label(lines):
    """The mount label from the headband's last 'headband ready' line, or None."""
    for line in reversed(lines):
        m = re.search(r"headband ready:.*mount: (.*)$", line.strip())
        if m:
            return m.group(1).strip()
    return None


def pose_check(samples, hold_s=HOLD_S):
    """(mean gravity, None) if the last hold_s seconds were still, else (None, the problem)."""
    if len(samples) < 20:
        return None, "only %d readings: is the headband sending?" % len(samples)
    end = samples[-1][0]
    hold = [s for s in samples if end - s[0] <= hold_s * 1000]
    turning = max(norm(s[2]) for s in hold)
    mean = [sum(s[1][k] for s in hold) / len(hold) for k in range(3)]
    spread = max(angle(s[1], mean) for s in hold)
    if turning > 15 or spread > 4:           # deg/s, deg
        return None, "you moved (up to %.0f deg/s, %.1f deg)" % (turning, spread)
    return mean, None


# ---- the maths
def forward_from(name, g, up):
    """Forward from one ear tip: the tip turns the head about forward, along g x up."""
    axis = unit(cross(g, up))
    if name == "left":                        # the left tip turns the other way
        axis = [-x for x in axis]
    return unit(sub(axis, [dot(axis, up) * u for u in up]))


def solve_all(poses):
    """(mount, notes) from each position's gravity readings (module axes); one tip is enough."""
    centres = poses.get("centre") or []
    if not centres:
        sys.exit("no centre reading: look straight at the board first")
    up = mean_dir(centres)                    # the centres averaged
    est, small = [], []                       # (name, forward, size) per tip; too small ones
    for name in MOVES:
        for g in poses.get(name, []):
            size = angle(g, up)
            if size < MIN_TURN_DEG:
                small.append((name, size))
            else:
                est.append((name, forward_from(name, g, up), size))
    if not est:
        sizes = " and ".join("%s %.0f deg" % (n, s) for n, s in small) or "nothing"
        sys.exit("the tips moved too little (%s): tip further (about 30 deg) and do it again" % sizes)
    if len(est) == 2:                         # the two tips should give the same forward
        apart = angle(est[0][1], est[1][1])
        if apart > 120:
            sys.exit("forward from the left and from the right are %.0f deg apart: one went the wrong "
                     "way: did you tip the LEFT ear for right? Do it again." % apart)
    # Average the tips, bigger ones counting more: a chin lift skews left and right
    # opposite ways, so it cancels.
    t = [0.0, 0.0, 0.0]
    for name, f, size in est:
        t = add(t, [math.sin(math.radians(size)) ** 2 * x for x in f])
    fwd = unit(sub(t, [dot(t, up) * u for u in up]))     # exactly at right angles to up
    mount = [fwd, cross(up, fwd), up]
    notes = {"small": small, "centre_spread_deg": max(angle(c, up) for c in centres), "poses": {}}
    for name in ("centre",) + MOVES:
        if poses.get(name):
            notes["poses"][name] = [tilt(apply(mount, g)) for g in poses[name]]
    return mount, notes


def report(mount, notes):
    """Prints the mount, what each position reads with it, and any warnings."""
    print("\nMeasured mount (forward, left, up in the module's x, y, z):")
    for name, row in zip(("forward", "left", "up"), mount):
        print("  %-8s %+.3f %+.3f %+.3f" % (name, *row))
    print("With it, your positions read:")
    for name, readings in notes["poses"].items():
        for roll, pitch in readings:
            print("  %-8s roll %+6.1f  pitch %+6.1f   (%s)" % (name, roll, pitch, EXPECT[name]))
    for name, size in notes["small"]:
        print("Left out: the %s moved only %.0f deg." % (name, size))
    print("Left and right only: the tips set it, and pitch wasn't checked.")
    if len(notes["poses"].get("centre", [])) > 1:
        spread = notes["centre_spread_deg"]
        print("Your centre came back to within %.1f deg of its average each time." % spread)
        if spread > 10:
            print("The machine's dead zone (DEADZONE_DEG, 20 deg in head_tilt.py) must be wider than "
                  "that, or it will creep while you look at the board.")


# ---- the headband
def flash(port):
    """Compiles headband/ for the S3 and uploads it; exits if it fails."""
    print("Flashing the headband on %s (about a minute)..." % port)
    r = subprocess.run(["arduino-cli", "compile", "--upload", "-p", port, "--fqbn", FQBN,
                        os.path.join(BUILD, "headband")])
    if r.returncode:
        sys.exit("Flashing failed. If it can't connect: hold the XIAO's B button, tap R, let go of B, try again.")
    print("Flashed.")


def find_port():
    """The first /dev/cu.usbmodem*; exits if there's none."""
    ports = sorted(glob.glob("/dev/cu.usbmodem*"))
    if not ports:
        sys.exit("No headband on USB (no /dev/cu.usbmodem*): plug it in, or give --port")
    return ports[0]


def restart(port, label):
    """Resets the headband (it says it's ready only as it starts) and returns the open
    port; exits if it isn't ready in 15 s or runs another mount than label."""
    import serial
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, 115200, 0.1
    s.dtr = s.rts = False                     # DTR low: boot normally, not into the loader
    s.open()
    print("Headband on %s. It restarts now: keep it still for 5 s..." % port)
    s.rts = True                              # RTS high resets the XIAO (as esptool does)
    time.sleep(0.2)
    s.rts = False
    lines, buf, end = [], b"", time.time() + 15
    while time.time() < end and ready_label(lines) is None:
        buf += s.read(4096)
        *done, buf = buf.split(b"\n")
        lines += [l.decode(errors="replace") for l in done]
    running = ready_label(lines)
    if running is None:
        sys.exit("The headband didn't say it was ready within 15 s (is it on the new firmware?).")
    if running != label:
        sys.exit("The headband runs mount '%s' but HeadbandConfig.h says '%s': flash it first (--flash)."
                 % (running, label))
    return s


def voice(on):
    """(speak, click): print, and say aloud with the Mac's `say` if on (off for --quiet)."""
    on = on and shutil.which("say") is not None

    def speak(text, wait=True):
        print(">>> " + text, flush=True)
        if on:
            p = subprocess.Popen(["say", "-r", "185", text])
            if wait:
                p.wait()

    def click():
        if on and os.path.exists(CLICK) and shutil.which("afplay"):
            subprocess.Popen(["afplay", CLICK])
    return speak, click


def collect(s, seconds):
    """The D lines (ms, accel, gyro) that arrive in the next few seconds."""
    s.reset_input_buffer()
    samples, buf, end = [], b"", time.time() + seconds
    while time.time() < end:
        buf += s.read(4096)
        *done, buf = buf.split(b"\n")
        samples += [d for d in (parse_d(l.decode(errors="replace")) for l in done) if d]
    return samples


def guided(s, mount, speak, click, settle_s=SETTLE_S, hold_s=HOLD_S):
    """Talks the wearer through STEPS, asking again after a bad hold; returns the
    readings by pose (module axes)."""
    poses = {}
    for name, words in STEPS:
        say = words
        for attempt in range(TRIES):
            speak(say)
            time.sleep(settle_s if attempt == 0 else settle_s / 2)
            mean, problem = pose_check(collect(s, hold_s + 0.3), hold_s)
            if mean is not None:
                g = unapply(mount, mean)
                if name == "centre" and poses.get("centre"):
                    off = angle(g, poses["centre"][0])
                    if off > CENTRE_TOL_DEG:
                        problem, again = "%.0f deg from your first centre" % off, "Look straight at the board."
                elif name != "centre":
                    size = angle(g, mean_dir(poses["centre"]))
                    if size < ASK_TURN_DEG:           # every move in STEPS is a tip
                        problem, again = "only %.0f deg" % size, "Tip further."
            else:
                again = "You moved. Hold still."
            if problem is None:
                break
            print("    (%s)" % problem)
            say = again
        else:                                 # no good reading in TRIES goes
            sys.exit("%s: %s, %d times. Stopping: run it again." % (name, problem, TRIES))
        poses.setdefault(name, []).append(g)
        click()
        print("    %s recorded%s" % (name, "" if name == "centre" else
                                     " (%.0f deg from the centre)" % angle(g, mean_dir(poses["centre"]))))
    return poses


def watch(port, label, seconds, speak):
    """After flashing: shows the headband's roll and pitch, to check neutral reads 0, 0."""
    s = restart(port, label)
    speak("Look straight at the board. Roll and pitch should stay near zero.", wait=False)
    buf, end, last = b"", time.time() + seconds, 0
    while time.time() < end:
        buf += s.read(4096)
        *done, buf = buf.split(b"\n")
        for l in done:
            l = l.decode(errors="replace").strip()
            if l.startswith("# roll") and time.time() - last >= 0.5:   # twice a second
                print("  " + l[2:])
                last = time.time()
    s.close()


def save(text, mount):
    """Writes the mount into HeadbandConfig.h with a date-time label; returns the label."""
    label = "calibrated " + time.strftime("%d %b %H:%M")
    open(CONFIG, "w").write(write_mount(text, mount, label))
    print('Written to HeadbandConfig.h as "%s".' % label)
    return label


def finish(text, mount, notes, port, do_flash, speak, ask=True):
    """Shows the result and saves it if agreed (or ask is False); do_flash then flashes."""
    report(mount, notes)
    if ask:
        q = "\nWrite it into HeadbandConfig.h%s? [y/n]: " % (" and flash the headband" if do_flash else "")
        if not input(q).strip().lower().startswith("y"):
            print("Not written.")
            return
    label = save(text, mount)
    if do_flash:
        flash(port)
        time.sleep(2)                         # the port comes back after the flash
        watch(port, label, 15, speak)
    else:
        print("Flash the headband to use it.")


def interactive(port, do_flash, speak, click):
    """The normal run: guide the wearer, save the readings to POSES_FILE, solve, finish."""
    text = open(CONFIG).read()
    mount, label = read_mount(text)
    speak("Keep still while the headband starts.", wait=False)
    s = restart(port, label)
    speak("Ready. Sit at the board with the headband on. Hold each position until you hear the click.")
    time.sleep(1)
    try:
        poses = guided(s, mount, speak, click)
    finally:
        s.close()
    json.dump(poses, open(POSES_FILE, "w"), indent=1)
    speak("All done. Look at the screen.", wait=False)
    new, notes = solve_all(poses)
    finish(text, new, notes, port, do_flash, speak)


def main():
    """Reads the options and runs --solve or the normal run."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="the headband's port (default: the first /dev/cu.usbmodem*)")
    ap.add_argument("--flash", action="store_true", help="flash the headband after writing")
    ap.add_argument("--quiet", action="store_true", help="instructions on screen only, no voice")
    ap.add_argument("--solve", action="store_true", help="work it out from the saved readings")
    ap.add_argument("--write", action="store_true", help="with --solve: write HeadbandConfig.h")
    a = ap.parse_args()
    speak, click = voice(not a.quiet)
    if a.solve:                               # again from the saved readings
        if not os.path.exists(POSES_FILE):
            sys.exit("no saved readings: run it without --solve first")
        new, notes = solve_all(json.load(open(POSES_FILE)))
        if a.write:
            port = (a.port or find_port()) if a.flash else None   # a port only to flash
            finish(open(CONFIG).read(), new, notes, port, a.flash, speak, ask=False)
        else:
            report(new, notes)
    else:
        interactive(a.port or find_port(), a.flash, speak, click)


if __name__ == "__main__":
    main()
