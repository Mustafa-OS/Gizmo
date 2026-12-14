# button.py - This is the code file for the red arcade button. It tells short presses from long presses.
# Version history:
#   3 Dec 2026   button first wired to the ESP32 and tested
#   7 Dec 2026   first version of this file
#
# Claude AI was used to proofread this file, fix any errors and potentially complications using Opus 5.5.
# The prompting strategy was to paste in our code and ask for bugs and simpler ways to write it.

from machine import Pin
import time

LONG_MS = 1000           # held this long means a long press (pause)
SETTLE_MS = 20           # debounce time (ms)


class Button:
    """The button's settled state and the presses made on it."""

    def __init__(self, pin):
        """Takes the GPIO the button is on."""
        self._pin = Pin(pin, Pin.IN, Pin.PULL_UP)
        now = time.ticks_ms()
        self._raw = self._pin.value()    # latest reading
        self._raw_since = now            # when that reading started
        self._down = self._raw == 0      # settled state
        self._down_at = now              # when the settled press began
        self._long_sent = self._down     # held at start-up: no long press for it

    def is_down(self):
        """True while the button is held (settled)."""
        return self._down

    def held_at_power_up(self, ms=60):
        """True if the button reads pressed for the next ms milliseconds."""
        end = time.ticks_add(time.ticks_ms(), ms)
        while time.ticks_diff(end, time.ticks_ms()) > 0:
            if self._pin.value():
                return False
            time.sleep_ms(5)
        return True

    def poll(self):
        """Read the button once; call it every few ms. Returns "short" on a quick
        release, "long" once as soon as it's held LONG_MS, else None."""
        now = time.ticks_ms()
        raw = self._pin.value()
        if raw != self._raw:                        # contacts moved so restart settle time
            self._raw, self._raw_since = raw, now
        settled = time.ticks_diff(now, self._raw_since) >= SETTLE_MS
        if settled and (raw == 0) != self._down:    # a real press or release
            self._down = raw == 0
            if self._down:
                self._down_at, self._long_sent = now, False
            elif not self._long_sent:
                if time.ticks_diff(now, self._down_at) >= LONG_MS:
                    return "long"                   # held long but not polled in time
                return "short"
        if self._down and not self._long_sent \
                and time.ticks_diff(now, self._down_at) >= LONG_MS:
            self._long_sent = True
            return "long"
        return None
