# game.py: this is the file that runs the actual Dots & Dashes game 
# main.py calls run() at power-up.
#
# Each round (repeats forever):
#   READY      you hear ready chirp from the buzzer - a short press of the button starts once the headband is heard
#   GRID       grid.py draws the grid
#   LEVEL      hold your head still 1 s
#   YOUR TURN  two beeps, then you tilt to steer, press 1-3 times for the row
#   DRAWING    the arm draws your dash
#   MACHINE    the machine draws its dot
#   ...        this continues until someone wins or the board is full, ie a draw
#   END        win / lose / draw tune, park, READY
# Stop or error: pen up, park, READY.
#
# Version history:
#   7 Dec 2026   first version
#   8 Dec 2026   GRID step added, so the grid is drawn before the game starts
#   9 Dec 2026   READY waits until the headband is heard
#
# Claude AI (opus 5.5) was used alongside us coding to code this file.
# The prompting strategy was to describe each game state in order, then report back what went wrong during our testing - this way we slowly debugged till issues were resolved.

import sys
import time

import settings
import rules
import draw
from button import Button
from buzzer import Buzzer
from draw import Stop
from head_tilt import Head, Leveller, tilt_fraction

STATE = "start"          # what the game is doing (for the laptop tests)
CURRENT = None           # the Game being played
ENDINGS = {rules.PLAYER: ("win", "You win!"),           # result: (tune, message)
           rules.MACHINE: ("lose", "The machine wins."),
           None: ("draw", "A draw.")}


def set_state(name, message=None):
    """Set STATE and print the message, if any."""
    global STATE
    STATE = name
    if message:
        print(message)


def print_error(e):
    """Print an exception and its traceback (ESP32 or laptop)."""
    try:
        sys.print_exception(e)       # MicroPython
    except AttributeError:
        import traceback             # a laptop
        traceback.print_exception(type(e), e, e.__traceback__)


class Controls:
    """Looks after the button, buzzer and headband while the game waits."""

    def __init__(self, button, buzzer, head):
        """Takes the Button, Buzzer and Head."""
        self.button, self.buzzer, self.head = button, buzzer, head
        self.pausable = False
        self.resumed = False     # set when a pause ends with a short press
        self.missed = 0          # short presses made while something was moving

    def _poll(self):
        """Update the buzzer and headband; return the button event or None."""
        self.buzzer.update()
        self.head.poll()
        return self.button.poll()

    def tick(self):
        """Check the button, buzzer and headband once; a long press pauses if
        pausable. Returns the button's event, or "paused" after a pause."""
        event = self._poll()
        if event == "long" and self.pausable:
            self.pause()
            return "paused"
        return event

    def pause(self):
        """Wait for a short press (carry on) or a long press (raise Stop)."""
        print("Paused. Short press: carry on. Hold 1 s: stop the game.")
        self.buzzer.play("pause")
        while True:
            event = self._poll()
            if event == "short":
                self.buzzer.play("resume")
                self.resumed = True
                print("Carrying on.")
                return
            if event == "long":
                self.buzzer.play("cancel")
                print("Stopping the game.")
                raise Stop()
            time.sleep_ms(5)

    def wait_ms(self, ms):
        """Wait ms milliseconds, still checking the button and headband.
        Paused time doesn't count."""
        end = time.ticks_add(time.ticks_us(), int(ms * 1000))
        while True:
            left = time.ticks_diff(end, time.ticks_us())
            if left <= 0:
                return
            event = self.tick()
            # count presses made while busy (your_turn uses them)
            if event == "short":
                self.missed += 1
            elif event == "paused":
                end = time.ticks_add(time.ticks_us(), left)
            left = time.ticks_diff(end, time.ticks_us())
            if left > 0:
                time.sleep_us(min(left, 2000))

    def wait_sound(self):
        """Wait until the current sound has finished."""
        while self.buzzer.busy():
            self.wait_ms(10)


class Game:
    """One player's games, round after round."""

    def __init__(self, ctl, drawer):
        """Takes the Controls and the draw.Drawer."""
        self.ctl, self.drawer = ctl, drawer
        self.level = rules.EASY     # Easy at every power-up
        self.board = rules.new_board()
        self.results = []        # (result, level) for each game
        self.player_boxes = []   # for the laptop tests
        self.level_roll = 0.0    # head roll when level (deg)
        self._next_step = None   # next steering step due (ticks_us)
        self._alarm_at = None    # last headband alarm (ticks_ms)

    def forever(self):
        """Play round after round; never returns."""
        while True:
            self.one_round()

    def one_round(self):
        """READY, then one game. A stop or error parks and ends the round."""
        try:
            self.ready()
            result = self.play()
            self.results.append((result, self.level))
            self.level = rules.next_level(self.level, result)
            print("Next game: %s." % rules.LEVEL_NAMES[self.level])
        except Stop:                             # held again while paused
            print("Game stopped: lifting the pen and parking.")
            self.safe_park()
        except Exception as e:
            print("Something went wrong; parking and starting again:")
            print_error(e)
            self.ctl.buzzer.play("taken")
            self.safe_park()

    def safe_park(self):
        """Lift the pen and park; if that fails, switch the rack motor off."""
        self.ctl.pausable = False
        try:
            self.drawer.park()
        except Exception as e:
            print("Couldn't park (%s). The rack motor is off: move the arm by hand." % e)
            self.drawer.motor_off()
        self.ctl.wait_sound()

    def ready(self):
        """Wait for a short press while the headband is heard."""
        paper = "a clean whiteboard" if settings.DRAW_GRID else "a whiteboard with the grid on it"
        set_state("ready", "READY: the carriage at the start end, %s under the pen, "
                  "hands clear, then press the button to start a game." % paper)
        ctl, head = self.ctl, self.ctl.head
        ctl.pausable = False                 # READY ignores long presses
        ctl.buzzer.play("ready")
        head.poll()
        was_heard = head.heard()
        print("Headband: heard." if was_heard else
              "Can't hear the headband yet: switch it on and keep it still for a few seconds.")
        while True:
            event = ctl.tick()
            heard = head.heard()
            if heard and not was_heard:
                print("Headband: heard.")
                ctl.buzzer.play("headband_found")
            elif was_heard and not heard:
                print("Can't hear the headband: is it on?")
            was_heard = heard
            if event == "short":
                if heard:
                    ctl.buzzer.play("press")
                    return
                print("Can't hear the headband, so the game isn't starting. Switch it on, "
                      "keep it still for a few seconds, wait for three rising notes, then press again.")
                ctl.buzzer.play("headband_lost")
            time.sleep_ms(5)

    def play(self):
        """One game, from GRID to the parked arm.
        Returns the winner (PLAYER or MACHINE), or None for a draw."""
        self.board = board = rules.new_board()
        self.ctl.pausable = True
        if settings.DRAW_GRID:
            set_state("grid", "Drawing the grid (about 10 minutes).")
            self.drawer.draw_grid()
        else:
            set_state("grid", "Moving the carriage to where the grid script stops.")
            self.drawer.grid()
        self.measure_level()
        self.ctl.pausable = True             # back on after LEVEL
        first = True
        while True:
            box = self.your_turn(board, first)
            first = False
            board[box - 1] = rules.PLAYER
            self.player_boxes.append(box)
            set_state("drawing", "Drawing your dash in %s." % draw.box_name(box))
            self.drawer.draw_dash(box)
            if self.game_over(board):
                return self.finish(rules.winner(board))
            set_state("machine")
            self.ctl.wait_ms(settings.MACHINE_THINK_MS)
            index = rules.machine_move(board, self.level)
            board[index] = rules.MACHINE
            print("The machine (%s) plays %s." % (rules.LEVEL_NAMES[self.level],
                                                  draw.box_name(index + 1)))
            self.drawer.draw_dot(index + 1)
            if self.game_over(board):
                return self.finish(rules.winner(board))

    def game_over(self, board):
        """Print the board; True if the game is won or the board is full."""
        print(rules.board_text(board))
        return rules.winner(board) is not None or rules.is_full(board)

    def finish(self, result):
        """Play the end message and tune (ENDINGS), park, return the result."""
        sound, message = ENDINGS[result]
        set_state("end", message)
        self.ctl.buzzer.play(sound)
        self.ctl.wait_sound()
        self.drawer.park()
        return result

    def measure_level(self):
        """Measure level_roll while the player holds their head still."""
        set_state("level", "Hold your head still for a second...")
        self.ctl.pausable = False            # LEVEL ignores long presses
        head = self.ctl.head
        leveller = Leveller()
        seen = head.count
        self._alarm_at = None
        while True:
            self.ctl.tick()
            if head.count != seen:           # a new packet
                seen = head.count
                level = leveller.add(time.ticks_ms(), head.roll)
                if level is not None:
                    self.level_roll = level
                    print("Level: roll %+.1f deg." % level)
                    return
            if not head.heard():
                leveller.reset()
                self.lost_alarm()
            time.sleep_ms(5)

    def lost_alarm(self):
        """Sound the headband alarm, at most every LOST_ALARM_EVERY_MS."""
        now = time.ticks_ms()
        if self._alarm_at is None or \
                time.ticks_diff(now, self._alarm_at) >= settings.LOST_ALARM_EVERY_MS:
            self._alarm_at = now
            print("Can't hear the headband: is it on?")
            self.ctl.buzzer.play("headband_lost")

    def your_turn(self, board, first):
        """Steer and press until a free box is chosen; returns it (1-9).
        first is True on the game's first turn."""
        set_state("your turn")
        ctl, drawer = self.ctl, self.drawer
        drawer.hover_for_turn(first)
        print("YOUR TURN: tip your head to move the carriage, then press 1-3 times "
              "(1 = the row %s the arm)."
              % ("nearest" if settings.ONE_PRESS_ROW == "near" else "furthest from"))
        ctl.buzzer.play("your_turn")
        ctl.resumed = False
        ctl.missed = 0
        presses, last_press = 0, None
        self._next_step = self._alarm_at = None
        while True:
            event = ctl.tick()
            if event is None and ctl.missed:     # a press made during the snap
                ctl.missed -= 1
                event = "short"
            if ctl.resumed:                      # after a pause: start again
                ctl.resumed = False
                ctl.missed = 0
                presses = 0
                ctl.buzzer.play("your_turn")
                continue
            now = time.ticks_ms()
            if event == "short":
                if presses == 0:                 # first press: snap to the column centre
                    drawer.rack_to(drawer.COLUMN_STEPS[drawer.nearest_column()])
                    if ctl.resumed:              # paused during the snap: start again
                        continue
                presses += 1
                last_press = time.ticks_ms()     # read again: the snap takes time
                if presses > settings.MAX_PRESSES:
                    print("More than %d presses: choose again." % settings.MAX_PRESSES)
                    ctl.buzzer.play("taken")
                    presses = 0
                else:
                    ctl.buzzer.play("press")
                continue
            if presses and not ctl.button.is_down() and \
                    time.ticks_diff(now, last_press) >= settings.COMMIT_MS:
                row = presses - 1 if settings.ONE_PRESS_ROW == "near" else 3 - presses
                box = row * 3 + drawer.nearest_column() + 1
                if board[box - 1] != rules.EMPTY:
                    print("%s is taken: choose again." % draw.box_name(box))
                    ctl.buzzer.play("taken")
                    presses = 0
                    continue
                return box
            if presses == 0:
                self.steer()
            time.sleep_ms(2)

    def steer(self):
        """Step the carriage once if the head is tipped past the dead zone and a
        step is due; faster the further it's tipped."""
        head, drawer = self.ctl.head, self.drawer
        if not head.heard():
            self._next_step = None
            self.lost_alarm()
            return
        self._alarm_at = None
        tilt = tilt_fraction(head.roll - self.level_roll) * settings.TILT_SIGN
        if tilt == 0:                            # inside the dead zone
            self._next_step = None
            return
        direction = 1 if tilt > 0 else -1
        lo, hi = drawer.STEER_LIMITS
        if not lo <= drawer.rack + direction <= hi:   # at a grid line already
            return
        now = time.ticks_us()
        if self._next_step is None or time.ticks_diff(now, self._next_step) >= 0:
            drawer.step(direction)
            rate = settings.STEER_MIN_RATE + \
                (settings.STEER_MAX_RATE - settings.STEER_MIN_RATE) * abs(tilt)
            self._next_step = time.ticks_add(now, int(1000000 / rate))


def start_servos(drawer, ctl):
    """Start the servo board, retrying every 2 s until it answers."""
    while True:
        try:
            drawer.start_servos()
            return
        except (RuntimeError, OSError) as e:
            print("The servo board isn't answering (%s); trying again in 2 s." % e)
            ctl.buzzer.play("taken")
            ctl.wait_ms(2000)


def run():
    """Power-up: set up the parts, then play for ever."""
    global CURRENT
    set_state("start")
    buzzer = Buzzer(settings.BUZZER_PIN)
    button = Button(settings.BUTTON_PIN)
    if button.held_at_power_up():
        print("The red button was held at power-up, so the game isn't starting.")
        buzzer.deinit()
        return
    head = Head()
    ctl = Controls(button, buzzer, head)
    drawer = draw.Drawer(ctl.wait_ms)
    CURRENT = Game(ctl, drawer)
    try:
        print("Dots & Dashes: starting.")
        start_servos(drawer, ctl)
        CURRENT.forever()
    finally:
        drawer.motor_off()
        buzzer.deinit()
        print("Stopped: rack motor off. The arm holds where it is.")
