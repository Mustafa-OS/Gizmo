# settings.py - This is an important file that contains numbers and settings about the game that we can change.
#
# Version history:
#   7 Dec 2026   first version
#   8 Dec 2026   the marks now come from the recalibrated scripts

# Pins
BUTTON_PIN = 4           
BUZZER_PIN = 33          

# Steering the robot with the head
TILT_SIGN = 1            # possible values are 1 or -1 : which way a tilt moves the robot
STEER_MIN_RATE = 10      # steps/s just past the dead zone (20 deg)
STEER_MAX_RATE = 40      # steps/s at full tilt (30 deg)

# Choosing a box
COMMIT_MS = 1500         # choice made this long after the last press (ms)
MAX_PRESSES = 3          # more presses than this means the buzzer buzzes and you start again
ONE_PRESS_ROW = "near"   # 1 press = the row nearest from the arm

# The grid
DRAW_GRID = True         # False if the grid is already on the whiteboard

# The machine and the sounds
MACHINE_THINK_MS = 1000     # pause before the machine starts its dot (ms)
LOST_ALARM_EVERY_MS = 5000  # if headband connection is lost, the alarm repeats this often (ms)
