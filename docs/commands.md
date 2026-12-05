# Command reference

Every command is `python -m microbot <command> [options]`. Add `-h` to any
command for its full option list, for example `python -m microbot evolve -h`.

`RUN` below means a run folder, the one you gave to `evolve --out`.
`HOST` is the robot's address: `192.168.4.1` when the robot makes its own
network, `127.0.0.1` for the pretend robot.

## On the laptop

| Command | What it does |
|---|---|
| `evolve --out RUN` | Evolve a policy in the simulator. Run it again to continue. |
| `show RUN` | Print the policy and its scores |
| `replay RUN --out replay.png` | Draw the paths the policy drives in the simulator |
| `score RUN --episodes 100` | Score a policy on held-out simulator episodes |
| `fakebot` | Start a pretend robot on this computer |
| `tags --out tags.png` | Write the printable tag sheet for the overhead camera |
| `track` | Print what the overhead camera sees |

## With the robot

| Command | What it does |
|---|---|
| `checkup --robot HOST` | Check link, camera, motors, speed and arithmetic. Says what to fix. |
| `ping --robot HOST` | Print the robot's status |
| `frame --robot HOST --out frame.png` | Save what the robot's camera sees |
| `drive --robot HOST --cmd L R --seconds S` | Drive the wheels directly. L and R from -1 to 1. |
| `deploy RUN --robot HOST` | Load a policy onto the robot. `--save` also stores it in flash. |
| `run --robot HOST --seconds S` | Run the loaded policy. `--seconds 0` runs until `stop`. |
| `stop --robot HOST` | Stop the motors |
| `parity RUN --robot HOST` | Compare the robot's arithmetic with the laptop's for one policy |
| `evolve --robot HOST --out RUN` | Evolve on the robot, one real episode per genome |
| `score RUN --robot HOST --episodes 10` | Score a policy on the robot |

## Options of `evolve`

Policy:

| Option | Default | Meaning |
|---|---|---|
| `--task` | `follow` | `follow` or `locomotion` |
| `--encoder` | `glimpse` | `glimpse` or `scope` |
| `--head` | `affine` | `affine` or `bilinear` |
| `--k` | 8 | glimpse points, or side of the SCOPE block. 1 to 16. |
| `--stack` | 2 | glimpse: pictures of history. 1 to 4. |
| `--sparsity` | 0 | SCOPE: percent of the smallest numbers set to zero. 0 to 99. |

Search:

| Option | Default | Meaning |
|---|---|---|
| `--gens` | 80 in the simulator, 30 on the robot | generations. On a finished run, a larger number continues it. |
| `--pop` | 24 in the simulator, 12 on the robot | genomes per generation |
| `--seed` | 0 | random seed |
| `--sigma0` | 0.5 | starting spread of the search |
| `--init RUN` | | start from another run's policy and settings |
| `--which` | `best` | which genome of the `--init` run to start from |

Simulator only:

| Option | Default | Meaning |
|---|---|---|
| `--episodes` | 10 | training episodes per genome |
| `--steps` | 100 | control steps per episode |
| `--heldout` | 100 | episodes in the final held-out score |
| `--workers` | all cores but one | processes |
| `--sim-config FILE` | | JSON file that changes simulator settings |
| `--target-speed` | 0 | meters per second; above 0 the target wanders |

Robot only:

| Option | Default | Meaning |
|---|---|---|
| `--robot HOST` | | evolve on the robot at this address |
| `--measure` | `camera` | `camera` (overhead webcam) or `manual` (you type distances) |
| `--start-cm` | 50 | manual, follow: start distance to the target |
| `--episode-s` | 10 | seconds per episode |
| `--camera` | 0 | which webcam is the overhead one |
| `--home-radius` | 0.15 | camera, locomotion: how close to the arena center the robot has to start, meters |
| `--sim-config FILE` | | used here for the arena size (`arena_x`, `arena_y`) and the control period (`dt`) |

## Options shared by the robot commands

| Option | Default | Meaning |
|---|---|---|
| `--robot HOST` or `HOST:PORT` | | robot address |
| `--timeout` | 5 | seconds to wait for the robot |
| `--which` | `best` | for commands that take a RUN: `best` or `mean` genome |

## The `--debug` flag

Put it right after `microbot` to get the full Python error for any command:

```bash
python -m microbot --debug deploy runs/follow --robot 192.168.4.1
```

## Fitness

| Task | With the simulator or overhead camera | Measured by hand |
|---|---|---|
| `follow` | 1 - (mean distance to target during the episode) / (distance at start) | 1 - (distance at end) / (distance at start) |
| `locomotion` | straight-line distance from start to end, meters | the same, from the number you type |

## Policy sizes

Number of parameters for a two-wheel robot:

| Policy | Formula | Example |
|---|---|---|
| glimpse + affine | 2k + 2(k x stack) + 2 | k=8, stack=2: 50 |
| glimpse + bilinear | 2k + stack + 2k + 2 | k=8, stack=2: 36 |
| scope + affine | 2(k x k) + 2 | k=8: 130 |
| scope + bilinear | k + 2k + 2 | k=8: 26 |
