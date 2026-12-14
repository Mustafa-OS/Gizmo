# Dots & Dashes

A robot that plays noughts and crosses with you on a whiteboard. You wear a headband and tilt your head to steer its pen, then press a big arcade button to pick a row. It draws your move, and then its own.

Physical Computing (Gizmo project), MEng Design Engineering, Imperial College London, December 2026. I built it with Musa bin Ali Sajjad.

MicroPython · Arduino C++ · ESP32 · ESP-NOW · Fusion 360

[![Render of Dots & Dashes: the drawing arm on its rack above the whiteboard](docs/hero.png)](https://www.youtube.com/watch?v=xFsspitdbnM)

**[Watch the video](https://www.youtube.com/watch?v=xFsspitdbnM)** · [60-second promo (mp4)](https://github.com/Mustafa-OS/Gizmo/releases/download/media/Dots-and-Dashes-promo.mp4) · [Portfolio slides (PDF)](docs/slides/Dots-and-Dashes-portfolio.pdf)

## How a game goes

1. Switch it on and the arm draws a 3 × 3 grid, 120 mm across, on a clean board.
2. Two beeps mean it's your turn. Tilt your head left or right to move the pen, then press the button once, twice or three times to choose the row.
3. The arm draws a dash in your square. Then the machine plays a dot.
4. When someone wins or the board is full, it plays a tune and parks, ready for the next game. Hold the button for a second at any time to pause.

We used dots and dashes instead of O and X because they're the two marks the arm could draw cleanly every time. An X needs the arm and the rack to move in perfect sync, which we couldn't make reliable.

The machine changes difficulty as you play. It starts on Easy, where it takes its wins but only blocks you half the time. On Hard it always blocks. On Impossible it opens in the centre or a corner and then plays perfectly using minimax. Each win moves you up a level and each loss moves you down.

## How it's built

Our first idea was a different sensor on each of the nine squares, then a wireless controller. Neither felt like you were actually moving the robot, so we went with the headband.

- **Headband:** a Seeed XIAO ESP32-S3 and a GY-521 (MPU-6050) in a 3D-printed pod. It turns the gyroscope and accelerometer readings into a head-tilt angle and sends it to the machine over ESP-NOW, 50 times a second. A calibration script works out how the sensor sits on your head, so looking straight at the board reads zero. There's a 20° dead zone so small head movements don't move the arm.
- **Machine:** an ESP32 running MicroPython. A NEMA 17 stepper drives a rack and pinion that slides the arm left and right. Three 20 kg servos (shoulder and elbow) and a micro servo (wrist) on a PCA9685 board move the pen. Before each move it checks every pose against the joint limits.
- **Body:** designed in Fusion 360 and printed in PLA, with wooden dowels as the rails, after several rounds of printed parts.

## Slides

![Portfolio page 1](docs/slides/page-1.jpg)
![Portfolio page 2](docs/slides/page-2.jpg)
![Portfolio page 3](docs/slides/page-3.jpg)
![Portfolio page 4](docs/slides/page-4.jpg)
![Portfolio page 5](docs/slides/page-5.jpg)

## Code

| Folder | What's in it |
|---|---|
| [`main_esp32/`](main_esp32/) | The machine: the game, the rules and levels, drawing the grid, dots and dashes, reading the head tilt, the button and the buzzer. `main.py` starts the game at power-up. |
| [`headband/`](headband/) | The headband firmware: the tilt filter, how the sensor sits on the head, and the radio packet. |
| [`headband_calibration/`](headband_calibration/) | A Python script you run on a laptop while wearing the headband. It writes the calibration into the headband's config. |

Most files start with a version history and a note on where we used Claude.

---

<sub>Built by <b>Mustafa Suleman</b>, MEng Design Engineering, Imperial College London · <a href="https://github.com/Mustafa-OS">More projects</a> · <a href="https://www.linkedin.com/in/mustafaosuleman/">LinkedIn</a></sub>
