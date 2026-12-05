# microbot-policies

Tiny vision policies for a small two-wheeled robot, found by evolution.

The robot has a camera board (ESP32-CAM or similar) and an Arduino Nano. Ten
times a second it takes a gray picture, reduces it to a handful of numbers,
multiplies those by a small table of weights, and gets two wheel commands.
The whole controller is 20 to 300 numbers. A search method called CMA-ES
finds those numbers by trial and error, first in a simulator on your laptop
and then on the robot itself.

Two tasks are set up: following an object, and covering ground.

You do not need the robot to start. Everything in the first two guide pages
runs on a laptop.

## Start here

| Page | What it covers | Needs a robot |
|---|---|---|
| [1. How it works](docs/1-concepts.md) | The ideas in plain words, and a glossary | no |
| [2. On your laptop](docs/2-laptop.md) | Install, evolve a policy in the simulator, look at it | no |
| [3. Building and flashing](docs/3-hardware.md) | Parts, wiring for each motor driver, uploading the two sketches | yes |
| [4. First drive](docs/4-robot.md) | The guided checkup, sending a policy to the robot, running it | yes |
| [5. Evolving on the robot](docs/5-evolving-on-the-robot.md) | Scoring with an overhead camera or by hand with a ruler | yes |
| [Troubleshooting](docs/troubleshooting.md) | Symptoms and fixes | |
| [Command reference](docs/commands.md) | Every command and option | |

## Ten-minute version

Python 3.10 or newer. In the project folder:

```bash
python -m venv .venv
```

```bash
source .venv/bin/activate
```

(On Windows: `.venv\Scripts\Activate.ps1`)

```bash
pip install -e .
```

Evolve a policy that follows a bright ball, in the simulator:

```bash
python -m microbot evolve --task follow --out runs/follow
```

Print what it found, and draw the paths it drives:

```bash
python -m microbot show runs/follow
```

```bash
python -m microbot replay runs/follow --out replay.png
```

## What you can build it from

| Part | Supported |
|---|---|
| Camera board | AI-Thinker ESP32-CAM, ESP32-WROVER-KIT and Freenove WROVER CAM, Seeed XIAO ESP32S3 Sense, ESP32-S3-EYE and Freenove S3 CAM, or any ESP32 camera board if you enter its pins |
| Motor board | Arduino Nano or Uno |
| Motor driver | DRV8833, L9110S, MX1508, TB6612, L298N, or one transistor per motor |
| Drive | Two driven wheels, left and right |
| Measuring fitness on the robot | A webcam above the arena with printed tags, or a ruler |
| Wi-Fi | The robot makes its own network, or joins yours |
| Laptop | Developed on Linux. Nothing in the Python code is specific to it, but macOS and Windows are untested. |

Each choice is one line in a settings file. [Page 3](docs/3-hardware.md)
lists them.

## The two kinds of policy

| Encoder | What it reads from the picture | What evolution decides |
|---|---|---|
| `glimpse` | The brightness at `k` points, over the last few pictures | Where the points are, and the weights |
| `scope` | The `k` x `k` coarsest components of the picture's cosine transform | The weights |

Either encoder feeds an `affine` head (one weight per input per wheel) or a
`bilinear` head (one weight per row and per column of the inputs, far fewer
numbers). With two wheels, glimpse with 8 points and 2 pictures of history is
50 parameters, and SCOPE with an 8 x 8 block and a bilinear head is 26.

A policy is a short list of pixel positions and weights, so you can print it
and see what the robot responds to. [Page 1](docs/1-concepts.md) shows how to
read one.

## What to expect

In the simulator's default follow task the robot starts facing a random
direction, so it usually has to find the target first. Scores for one run
each at the default 80 generations, on 100 held-out episodes:

| Policy | Parameters | Held-out fitness |
|---|---|---|
| glimpse, `k=8` | 50 | 0.29 |
| glimpse, `k=16` | 98 | 0.33 |
| scope, `k=8`, bilinear | 26 | 0.24 |
| scope, `k=16`, bilinear | 50 | 0.44 |

For scale: random policies score about 0, and a controller that is given the
target's true position scores about 0.68. These are single runs with one
random seed, so do not read them as a ranking. None had finished improving
at 80 generations.

A simulator policy is a starting point. The simulator's floor, light and
motors are not yours, and a policy evolved only there will usually not work
on the real robot until it has been evolved further on it.

## How it has been tested

On a laptop, by the test suite (`python -m pytest tests`):

- The C code the robot runs gives the same outputs as the Python reference,
  for both encoders and both heads, to within 0.0002.
- Both Arduino sketches, compiled against stand-in hardware, do the right
  thing for every command: loading a policy, running an episode, sending
  wheel commands, stopping the motors when commands stop.
- The laptop side of the robot link, evolution on the robot, and continuing
  after an interruption, against a simulated robot that speaks the real
  protocol.
- The overhead tracker, on generated pictures with known positions.

With the Arduino toolchain:

- The camera sketch compiles for all four board presets with the esp32 boards
  package 2.0.17 and 4.0.0.
- The motor sketch compiles for the Nano and the Uno with each of the three
  driver settings.

Not tested: anything on physical hardware. The camera, the Wi-Fi link, the
wire between the boards and the pin presets have been compiled, not run on a
board. Run `python -m microbot checkup --robot 192.168.4.1` on your robot
first. It tests each of those and tells you what to change.

## Layout

```
docs/                 the guide
examples/             simulator settings to start from
microbot/             the Python package
  policy.py           the policies, about 150 lines; start reading here
  sim.py              the simulator
  evolve.py           the search, with save and continue
  robot.py            talking to the robot
  checkup.py          the guided first-power-on check
  overhead.py         the overhead camera tracker
  onrobot.py          fitness measured on the robot
  fakebot.py          a pretend robot for practice
firmware/esp32cam/    sketch for the camera board; settings in config.h
firmware/nano/        sketch for the motor board; settings in config.h
core/                 C code shared by the sketches and the tests
tests/
```

## Background reading

- Playing Atari Space Invaders with Sparse Cosine Optimized Policy Evolution. arXiv:2508.08526, 2025. The SCOPE encoder and bilinear head.
- V. Mnih, N. Heess, A. Graves, K. Kavukcuoglu. Recurrent Models of Visual Attention. NeurIPS 2014. Where looking at a few chosen locations comes from.
- Y. Tang, D. Nguyen, D. Ha. Neuroevolution of Self-Interpretable Agents. GECCO 2020. Small evolved policies that attend to parts of the picture.
- N. Hansen. The CMA Evolution Strategy: A Tutorial. arXiv:1604.00772.

## License

MIT. See [LICENSE](LICENSE).
