# ESP-BOX Fluidsim

Water in a box that fits in your hand. Tilt it and the water runs to the other
side. Drag your finger through it and it splashes.

<p align="center">
  <img src="docs/fluidsim.webp" width="480" alt="An ESP32-S3-BOX with simulated water on its display. A ball splashes through the water, then the BOX is tilted to both sides and turned upside down, and the water always runs to the lowest corner" />
</p>

It is a real fluid simulation, not an animation: 728 particles, computed on an
ESP32-S3-BOX or ESP32-S3-BOX-3 for every picture. The motion sensor says where
down is, and the touchscreen moves the ball.

<sub>The clip is a recording of what a BOX computed and drew, at its own speed. (It is
from v1.3.0. Now there are three times as many pictures a second.) A script did the
tilting and touching, and the outline of the BOX is drawn round it.</sub>

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [ESP-BOX Fluidsim](#esp-box-fluidsim)
  - [Try it](#try-it)
    - [Without building it](#without-building-it)
    - [Build and flash](#build-and-flash)
  - [What to do with it](#what-to-do-with-it)
  - [How it works](#how-it-works)
    - [What makes it fast](#what-makes-it-fast)
  - [Make it your own](#make-it-your-own)
  - [On the real thing](#on-the-real-thing)
  - [Credits](#credits)
  - [Developing](#developing)
    - [Code style](#code-style)

<!-- markdown-toc end -->

## Try it

### Without building it

Each [release](https://github.com/finger563/esp-box-fluidsim/releases) has a
program for Windows, macOS and Linux that flashes the BOX. Plug it in and run the
one for your computer.

### Build and flash

You need ESP-IDF v6.1 or newer. Clone this repository, build the project, flash
it to the board, and run the monitor to view the serial output:

``` sh
git clone https://github.com/finger563/esp-box-fluidsim
cd esp-box-fluidsim
idf.py -p PORT flash monitor
```

(Replace PORT with the name of the serial port to use. To exit the serial
monitor, type ``Ctrl-]``. The Getting Started Guide of ESP-IDF has the full steps
to configure and use it.)

## What to do with it

- **Tilt it.** The water runs to whichever side is down.
- **Turn it upside down**, or all the way round.
- **Drag the ball** through the water. It goes where you touch, and stays where you
  let go.
- **Turn it fast** and the water sprays. Spray is white, as foam is.

## How it works

The simulation is FLIP (fluid implicit particle), which film effects use too. It
uses particles for what moves, and a grid for what keeps water from being
squeezed. For each picture it goes through these steps:

1. **Move** each particle as gravity and its own speed say.
2. **Push apart** particles that overlap, and stop them at the walls and the ball.
3. **Carry over** the speeds of the particles to a grid of 54 x 41 cells.
4. **Solve**: change the speeds in the grid until as much water flows out of each
   cell as into it. That takes 50 rounds.
5. **Carry back** the change to the particles.

A BOX does that about 48 times a second, and draws it:

| Core | What it does |
|---|---|
| 0 | Reads the motion sensor 100 times a second, draws the particles and the ball, and sends what has changed to the display |
| 1 | Simulates the water |

The simulation is a single header,
[`fluidsim.hpp`](./components/fluidsim/include/fluidsim.hpp), that knows nothing
about the BOX. The board, the sensor's filter and the timers come from
[espp](https://github.com/esp-cpp/espp).

### What makes it fast

- **The data of the simulation is in the internal memory**, as far as there is room. The
  external one is much slower, and each picture reads and writes all of it many times.
- **The solver works out once what stays the same** in all of its 50 rounds: which cells have
  water in them, and how each depends on its neighbors.
- **The pictures are drawn in strips of 40 lines**, in internal memory too, on the other core
  while the next step is simulated.
- **Only what has changed is sent**, which
  [`dirty_regions`](https://components.espressif.com/components/espp/dirty_regions) finds out.
  That is a little more than half of the picture while the water moves. Sending all of it would
  take longer than the simulation.

## Make it your own

These are all in [`main/main.cpp`](./main/main.cpp):

| Change | And you get |
|---|---|
| `relWaterWidth`, `relWaterHeight` | More or less water, and slower or faster pictures |
| `flip_ratio` | Livelier water near 1, thicker near 0 (it is for 1/16 s, however many pictures there are) |
| `num_pressure_iters` | Stiffer water with more rounds, faster pictures with fewer |
| `obstacle_radius` | A larger or smaller ball, up to 53 |
| `g` | The Moon, with -1.62 |
| `4 * dt` | How fast time goes by: 1 is real, 4 looks better at this size |

## On the real thing

https://github.com/user-attachments/assets/d6483866-30f6-4c09-b3e8-c47c18a84001

https://github.com/user-attachments/assets/37ce65c0-ff92-4d34-8756-d0fdd518413c

https://github.com/user-attachments/assets/4c19dea8-bcb9-4b38-93b3-ad01f3c6f904

<p align="center">
  <img width="32%" alt="The simulation on the BOX" src="https://github.com/user-attachments/assets/19921856-58a1-4680-b37f-32216320a8ce" />
  <img width="32%" alt="The simulation on the BOX" src="https://github.com/user-attachments/assets/26bc0268-bc53-4949-91d0-7f540449c2ac" />
  <img width="32%" alt="The simulation on the BOX" src="https://github.com/user-attachments/assets/3f373d48-71a2-4acc-9d72-eb133fbd9ee0" />
</p>

## Credits

- The simulation is an embedded C++ version of [Ten Minute Physics' FLIP Fluid
  Simulation](https://matthias-research.github.io/pages/tenMinutePhysics/index.html).
- The project was inspired by [a fluid simulation on a 16x16 LED
  matrix](https://hackaday.io/project/202470-esp32-fluid-simulation-on-16x16-led-matrix).

## Developing

If you're developing code for this repository, it's recommended to configure
your development environment:

### Code style

1. Ensure `clang-format` is installed
2. Ensure [pre-commit](https://pre-commit.com) is installed
3. Set up `pre-commit` for this repository:

  ``` console
  pre-commit install
  ```

This helps ensure that consistent code formatting is applied, by running
`clang-format` each time you change the code (via a git pre-commit hook) using
the [./.clang-format](./.clang-format) code style configuration file.

If you ever want to re-run the code formatting on all files in the repository,
you can do so:

``` console
pre-commit run --all-files
```
