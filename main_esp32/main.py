# main.py - starts the Dots & Dashes game (game.py) when the ESP32 powers up.

import gc

gc.collect()             # this frees RAM before MicroPython compiles the game
import game  

gc.collect()             # free what compiling used
game.run()
