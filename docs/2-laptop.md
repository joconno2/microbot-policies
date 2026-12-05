# 2. On your laptop, no robot needed

Everything on this page runs on a laptop alone. Do this first, even if the
robot is already built. It takes about fifteen minutes.

## Install

You need Python 3.10 or newer. Check with:

```bash
python --version
```

If that prints an older version or an error, try `python3 --version`. On
Windows, install Python from python.org and tick "Add python.exe to PATH" in
the installer. On macOS, install it from python.org or with Homebrew. On
Linux it is already there or in your package manager.

Get the code (or download the ZIP from the repository page and unpack it),
then open a terminal in its folder.

Make a private Python environment for this project, so its packages do not
mix with anything else on your computer:

```bash
python -m venv .venv
```

Turn it on. You do this once per terminal window.

On Linux or macOS:

```bash
source .venv/bin/activate
```

On Windows (PowerShell):

```powershell
.venv\Scripts\Activate.ps1
```

On Windows (the old Command Prompt): `.venv\Scripts\activate.bat`

Install the project and what it needs:

```bash
pip install -e .
```

Check that it works:

```bash
python -m microbot -h
```

You should see a list of commands. If you see `No module named microbot`,
the environment is not turned on in this terminal, or you are not in the
project folder.

## Evolve your first policy

```bash
python -m microbot evolve --task follow --out runs/follow
```

This evolves a glimpse policy that follows a bright ball in the simulator. It
uses all your processor cores but one and takes about five minutes on an
eight-core laptop. You will see one line per generation:

```
gen  12  best   0.1561  gen_best   0.1561  gen_mean   0.0220  sigma 0.470      44s
```

| Column | Meaning |
|---|---|
| `gen` | Generation number, starting at 0 |
| `best` | Best training fitness seen so far in the run |
| `gen_best` | Best in this generation |
| `gen_mean` | Average over this generation. Watch this one. It should creep upward. |
| `sigma` | How widely the search is still spreading its guesses |
| last | Seconds since the start |

Fitness starts near 0 and climbs slowly. That is normal. At the end it prints
the held-out scores:

```
held-out, best genome: 0.2881 +- 0.2561 over 100 episodes
held-out, mean genome: 0.1779 +- 0.1902 over 100 episodes
```

The first number is the average, the second is how much single episodes vary.
For the follow task in the default arena, a controller that is told exactly
where the target is scores about 0.68. That is the ceiling. Anything clearly
above 0 has learned something.

You can stop a run with Ctrl-C at any time. The same command continues it.

## Look at what it learned

Print the policy:

```bash
python -m microbot show runs/follow
```

Draw the paths it drives, seen from above, on six starting positions it never
trained on:

```bash
python -m microbot replay runs/follow --out replay.png
```

Open `replay.png`. Green dot is the start, red dot the end, the circle is the
target. The number in each panel is the fitness of that episode.

Score it on more episodes:

```bash
python -m microbot score runs/follow --episodes 100
```

## Two genomes per run: best and mean

Every run saves two candidate policies.

- `best` is the single genome that scored highest during training.
- `mean` is the center of where the search ended up.

Neither is always better. Commands use `best` unless you add `--which mean`.
Score both and keep the higher one:

```bash
python -m microbot score runs/follow --which mean --episodes 100
```

## Keep going

If `gen_mean` was still rising when the run ended, it was not finished. Give
it more generations. The number is the new total, not an extra amount:

```bash
python -m microbot evolve --out runs/follow --gens 200
```

## Try other policies

Each of these makes a new run in its own folder.

SCOPE encoder with a bilinear head, 26 parameters:

```bash
python -m microbot evolve --task follow --encoder scope --head bilinear --k 8 --out runs/follow_scope
```

SCOPE with a 16 x 16 block, 50 parameters:

```bash
python -m microbot evolve --task follow --encoder scope --head bilinear --k 16 --out runs/follow_scope16
```

Glimpse with 16 points and 3 pictures of history:

```bash
python -m microbot evolve --task follow --k 16 --stack 3 --out runs/follow_g16
```

The locomotion task:

```bash
python -m microbot evolve --task locomotion --out runs/loco
```

A different random seed. Results vary from seed to seed, sometimes a lot. One
run tells you little. Run three to five seeds before you conclude that one
setting beats another.

```bash
python -m microbot evolve --task follow --seed 1 --out runs/follow_seed1
```

The settings that shape the policy:

| Option | Applies to | Meaning | Range |
|---|---|---|---|
| `--encoder` | | `glimpse` or `scope` | |
| `--head` | | `affine` or `bilinear` | |
| `--k` | glimpse | number of points looked at | 1 to 16 |
| `--k` | scope | side of the block kept, so `k` x `k` numbers | 1 to 16 |
| `--stack` | glimpse | pictures of history, including the current one | 1 to 4 |
| `--sparsity` | scope | percent of the smallest numbers set to zero | 0 to 99 |

The settings that shape the search:

| Option | Meaning | Default |
|---|---|---|
| `--gens` | generations | 80 |
| `--pop` | genomes per generation | 24 |
| `--episodes` | training episodes per genome | 10 |
| `--steps` | control steps per episode (100 steps = 10 seconds) | 100 |
| `--seed` | random seed | 0 |
| `--workers` | processor cores to use | all but one |

More parameters is not automatically better. A bigger policy can do more, but
the search has more numbers to find and needs more generations.

## Change the simulated world

The simulator's settings live in a small text file. Make a file called, say,
`my_arena.json`:

```json
{
  "arena_x": 0.9,
  "arena_y": 0.6,
  "start_bearing_deg": 25
}
```

and pass it to `evolve`:

```bash
python -m microbot evolve --task follow --sim-config my_arena.json --out runs/small_arena
```

The folder `examples/` has a few of these ready to use. The settings you are
most likely to change:

| Setting | Meaning | Default |
|---|---|---|
| `arena_x`, `arena_y` | arena size in meters | 1.2, 1.2 |
| `start_bearing_deg` | the target starts within this angle of straight ahead. 180 means anywhere, including behind the robot. | 180 |
| `start_min`, `start_max` | starting distance to the target, meters | 0.35, 0.80 |
| `target_speed` | meters per second. Above 0 the target wanders. | 0 |
| `target_r` | target radius, meters | 0.03 |
| `v_max` | robot speed at full power, meters per second | 0.12 |
| `track` | distance between the two wheels, meters | 0.05 |
| `cam_h` | camera height above the floor, meters | 0.04 |
| `fov_deg` | camera's horizontal field of view, degrees | 62 |
| `dt` | control period, seconds | 0.1 |
| `motor_noise` | random variation in wheel speed, as a fraction | 0.10 |
| `pixel_noise` | camera noise, in gray levels | 4 |

Every setting is listed at the top of `microbot/sim.py`, with a comment each.

With the default `start_bearing_deg` of 180 the target is in view at the
start of only about one episode in six, because the camera sees 62 of 360
degrees. The policy has to find the target before it can follow it. That is a
hard version of the task. `examples/start_in_view.json` is an easier one to
begin with.

## Practice the robot commands with a pretend robot

Open a second terminal, turn the environment on in it, and start a simulated
robot:

```bash
python -m microbot fakebot --speed 20
```

Leave it running. In the first terminal, every robot command now works with
`--robot 127.0.0.1`:

```bash
python -m microbot checkup --robot 127.0.0.1 --no-motors
```

```bash
python -m microbot deploy runs/follow --robot 127.0.0.1
```

```bash
python -m microbot run --robot 127.0.0.1 --seconds 10
```

`--speed 20` makes the pretend robot live twenty times faster than real time,
so a ten-second episode takes half a second.

## Where things are saved

Each run is one folder:

| File | Contents |
|---|---|
| `run.json` | Settings, the score of every generation, and the two genomes. Plain text; open it in any editor. |
| `state.pkl` | The search's internal state, used to continue the run |
| `heldout.json` | The held-out scores |

To keep a result, keep the folder. To share a policy, send the folder.

## If something goes wrong

Error messages from `microbot` start with `error:` and say what to do. If you
get a long Python error instead, see [troubleshooting](troubleshooting.md).
