# head_tilt.py - this file is what allows us to use the headband to control the robot.
#  It hears the headband over ESP-NOW and recieves the tilt angle.

# Version history:
#   5 Dec 2026   dead zone widened to 20 deg in our headband-and-rack bench tests
#   7 Dec 2026   first version for the game

# Claude AI (Opus 5.5) was used alongside our coding to fix issues with connections - this took a long time our robot would randomly disconnect from time to time.
# Hence AI was used to debug these issues.
# The prompting strategy was to describe each disconnect we saw and test one fix at a time.

import struct
import time

RADIO_CHANNEL = 1        # must match kRadioChannel in headband/src/HeadbandConfig.h
DEADZONE_DEG = 20.0      # tilt less than this from level: the robot doesnt move
FULL_TILT_DEG = 30.0     # tilt this far (or more) for full speed
LEVEL_HOLD_MS = 1000     # hold still this long...
LEVEL_STEADY_DEG = 4.0   # ...moving less than this, to set level
LEVEL_MAX_WAIT_MS = 3000  # if never still, take the latest second after this long
LOST_MS = 500            # no packet for this long: the headband is lost

PACKET = '<BBBBBhhh'
PACKET_SIZE = struct.calcsize(PACKET)   # 11 bytes


def parse_roll(msg):
    """Roll (deg) from one ESP-NOW message, or None if it isn't a headband packet."""
    if msg is None or len(msg) != PACKET_SIZE:
        return None
    magic, version, _seq, _claps, _spare, _spare16, roll, _pitch = struct.unpack(PACKET, msg)
    if magic != ord('G') or version != 2:
        return None
    return roll / 10.0


def tilt_fraction(t):
    """0 inside the dead zone, rising to 1 at FULL_TILT_DEG; signed like t (deg)."""
    if abs(t) < DEADZONE_DEG:
        return 0
    frac = min(1.0, (abs(t) - DEADZONE_DEG) / (FULL_TILT_DEG - DEADZONE_DEG))
    return frac if t > 0 else -frac


def start_radio():
    """Start ESP-NOW listening on RADIO_CHANNEL; returns the ESPNow object."""
    import network
    import espnow
    sta = network.WLAN(network.STA_IF)
    sta.active(True)
    try:
        sta.disconnect()                 # ESP-NOW needs the radio off any Wi-Fi network
    except OSError:
        pass
    try:
        sta.config(channel=RADIO_CHANNEL)
    except (OSError, ValueError) as e:
        print("Note: couldn't set the radio channel (%s); carrying on on the default, 1." % e)
    try:
        sta.config(pm=sta.PM_NONE)       # Wi-Fi power saving can make it miss packets
    except (AttributeError, OSError, ValueError):
        pass
    r = espnow.ESPNow()
    r.active(True)
    return r


class Head:
    """The headband as the game sees it: its latest roll and when it was heard."""

    def __init__(self):
        """Start the radio."""
        self._radio = start_radio()
        self.roll = 0.0          # degrees, newest packet
        self.count = 0           # packets heard so far
        self._last_ms = None     # ticks_ms of the newest packet

    def poll(self):
        """Read every waiting packet (the newest roll wins); returns how many."""
        n = 0
        while True:
            msg = self._radio.recv(0)[1]
            if msg is None:
                break
            roll = parse_roll(msg)
            if roll is not None:
                self.roll = roll
                n += 1
        if n:
            self.count += n
            self._last_ms = time.ticks_ms()
        return n

    def heard(self):
        """True if a packet came in the last LOST_MS."""
        return self._last_ms is not None and \
            time.ticks_diff(time.ticks_ms(), self._last_ms) <= LOST_MS


class Leveller:
    """Finds the player's level: the average roll over the last LEVEL_HOLD_MS once
    the head has held within LEVEL_STEADY_DEG that long (or after LEVEL_MAX_WAIT_MS)."""

    def __init__(self):
        """Start with no samples."""
        self.reset()

    def reset(self):
        """Forget every sample (the headband was lost)."""
        self._first = None       # time of the first sample
        self._recent = []        # (t_ms, roll) for the last LEVEL_HOLD_MS
        # add() also sets _still_from and _lo, _hi (the roll range since then)

    def add(self, t_ms, roll):
        """Add a sample (ms, deg); returns the level (deg) once it's set, else None."""
        if self._first is None:
            self._first = self._still_from = t_ms
            self._lo = self._hi = roll
        self._recent.append((t_ms, roll))
        while time.ticks_diff(t_ms, self._recent[0][0]) > LEVEL_HOLD_MS:
            self._recent.pop(0)
        self._lo, self._hi = min(self._lo, roll), max(self._hi, roll)
        if self._hi - self._lo >= LEVEL_STEADY_DEG:        # moved: start again from here
            self._still_from, self._lo, self._hi = t_ms, roll, roll
        if time.ticks_diff(t_ms, self._still_from) >= LEVEL_HOLD_MS or \
                time.ticks_diff(t_ms, self._first) >= LEVEL_MAX_WAIT_MS:
            return sum(r for _, r in self._recent) / len(self._recent)
        return None
