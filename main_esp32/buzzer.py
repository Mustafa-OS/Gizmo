# buzzer.py: This file has the game's 12 sounds on a passive piezo buzzer.
# Sounds for play(): your_turn (two beeps), press, taken (square used or an error), win, lose, draw, ready, cancel, pause, resume, headband_lost, headband_found.
# Version history:
#   3 Dec 2026   buzzer added with the button
#   7 Dec 2026   first version of this file, for the game
#   9 Dec 2026   headband_found sound added
#
# In this file, Claude AI was used to come up with the different tunes/sounds to use in the game, using Opus 5.5. We went back and forth till we got the right sounds.
# The prompting strategy here was to describe the sounds we wanted, or examples of common sound effects, like a 'loud negative beep sound'.

from machine import Pin, PWM
import time

from settings import BUZZER_PIN

VOLUME = 1.0             # 0..1; 1 = loudest

# Notes in Hz
C6, E6, F6, FS6, G6, A6 = 1047, 1319, 1397, 1480, 1568, 1760
C7, E7, G7 = 2093, 2637, 3136
REST = 0                 # silence


def _trill(first, second, ms, every_ms=20):
    """Swap two notes (Hz) every every_ms for ms: a buzz if fast, a wobble if slow."""
    return tuple((second if i % 2 else first, every_ms) for i in range(ms // every_ms))


def _slide(start, end, ms, steps=25):
    """A slide in pitch from start to end (Hz) over ms, in steps."""
    return tuple((int(start + (end - start) * i / (steps - 1)), ms // steps)
                 for i in range(steps))


# Each sound is (frequency Hz, length ms) pairs; REST is a gap.
SOUNDS = {
    "your_turn": ((C7, 90), (REST, 90), (C7, 90)),
    "win": ((C6, 110), (E6, 110), (G6, 110), (C7, 220), (REST, 70),
            (G6, 120), (C7, 500)),
    "lose": ((G6, 300), (FS6, 300), (F6, 300)) + _trill(E6 + 20, E6 - 20, 800, 40),
    "draw": ((G6, 200), (E6, 200), (G6, 200), (E6, 400)),
    "press": ((E7, 120),),
    "taken": _trill(831, 880, 400),
    "ready": ((C7, 60), (E7, 60), (G7, 90)),
    "cancel": _slide(C7, C6, 500),
    "headband_lost": ((A6, 150), (E6, 150), (A6, 150), (E6, 150)),
    "headband_found": ((E6, 90), (A6, 90), (E7, 160)),
    "pause": ((G6, 150), (C6, 300)),
    "resume": _slide(C6, C7, 400),
}


class Buzzer:
    """Plays SOUNDS without holding up the rest of the program."""

    def __init__(self, pin=BUZZER_PIN):
        """Set up the buzzer on its GPIO, silent."""
        self._pwm = PWM(Pin(pin), freq=1000, duty_u16=0)
        self._duty = int(32768 * max(0.0, min(1.0, VOLUME)))
        self._notes = ()     # the sound playing now
        self._i = 0          # which of its notes is sounding
        self._due = 0        # ticks_ms when that note ends

    def play(self, name):
        """Start a sound from SOUNDS and return at once; call update() often after."""
        self._notes = SOUNDS[name]
        self._i = 0
        self._start_note(time.ticks_ms())

    def update(self):
        """Move on to the next note when it's due; call it each time round the main loop."""
        if self._i >= len(self._notes):
            return
        if time.ticks_diff(time.ticks_ms(), self._due) >= 0:
            self._i += 1
            if self._i < len(self._notes):
                self._start_note(self._due)   # from when it was due: no drift
            else:
                self._pwm.duty_u16(0)

    def busy(self):
        """True while a sound is playing."""
        return self._i < len(self._notes)

    def play_and_wait(self, name):
        """Play a sound and return when it ends."""
        self.play(name)
        while self.busy():
            self.update()
            time.sleep_ms(1)

    def deinit(self):
        """Silence the buzzer and free its pin."""
        self._pwm.duty_u16(0)
        self._pwm.deinit()

    def _start_note(self, start):
        """Sound note self._i from start (ticks_ms)."""
        freq, ms = self._notes[self._i]
        if freq == REST:
            self._pwm.duty_u16(0)
        else:
            self._pwm.freq(freq)
            self._pwm.duty_u16(self._duty)
        self._due = time.ticks_add(start, ms)


# ---- Run on its own: name each sound, then play it ----
NAMES = (
    ("your_turn", "Your turn."),
    ("press", "Button press taken."),
    ("taken", "That square is taken."),
    ("win", "You win."),
    ("lose", "The machine wins."),
    ("draw", "A draw."),
    ("ready", "Ready for a new game."),
    ("cancel", "Game stopped."),
    ("headband_lost", "Headband lost."),
    ("headband_found", "Headband heard."),
    ("pause", "Paused."),
    ("resume", "Carrying on."),
)

if __name__ == "__main__":
    buzzer = Buzzer()
    try:
        print("Buzzer on GPIO%d. Playing every sound." % BUZZER_PIN)
        for name, words in NAMES:
            print(">> " + words)     # the laptop reads ">>" lines aloud
            time.sleep_ms(1800)      # let the voice finish first
            buzzer.play_and_wait(name)
            time.sleep_ms(1200)
        print("Done.")
    finally:
        buzzer.deinit()
        print("Buzzer off.")
