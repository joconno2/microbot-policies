# 5. Evolving on the real robot

On the robot, each genome gets one real ten-second episode and a score. The
only new problem is the score: something has to measure how the robot did.
There are two ways.

| | Overhead camera | By hand |
|---|---|---|
| You need | A USB webcam above the arena, six printed tags | A ruler or tape measure |
| Your work per episode | Sometimes move the robot or target back | Place the robot, measure, type a number |
| What follow fitness measures | Average distance through the whole episode | Distance at the end only |
| Good for | Long runs, results you want to report | Getting started, small arenas, no webcam |

Scores from the two ways are not comparable with each other. Pick one for a
project and stay with it.

## Before you start: set up the arena

- A flat floor of one plain color, with a low wall or border if you can.
  About 1.2 m square suits a palm-sized robot. Smaller is fine.
- A target that stands out in a gray picture: a white ball on a dark floor,
  or a dark object on a light floor. Check with `frame` (page 4).
- Steady light. Sunlight that moves across the floor during a run changes
  what the camera sees and confuses the search.
- A charged battery. A run takes an hour or more. Motor speed drops as the
  battery drains, which shifts the scores, so start full.

## Measuring by hand

The quickest way to start.

For the follow task, mark a start spot on the floor 50 cm from the target.
Then:

```bash
python -m microbot evolve --task follow --robot 192.168.4.1 --measure manual --start-cm 50 --out runs/follow_real
```

For each genome the program:

1. Asks you to put the robot on the start mark, facing the same way every
   time, and press Enter.
2. Runs the episode.
3. Asks for the distance from the robot to the target, in centimeters.
   Measure from the same point on the robot each time. Type the number.
   Type `r` instead if something went wrong (you bumped it, the battery
   died) and that episode is run again.

Fitness is `1 - (distance at the end) / (distance at the start)`. Reaching
the target scores near 1, not moving scores 0, ending farther away is
negative.

For locomotion, mark a start spot and leave out `--start-cm`. You type how
far the robot ended from the mark.

The default is 12 genomes per generation for 30 generations: 360 episodes.
At about half a minute each, that is three hours. For a first try, use a
smaller run:

```bash
python -m microbot evolve --task follow --robot 192.168.4.1 --measure manual --start-cm 50 --gens 10 --pop 8 --out runs/follow_try
```

You can stop any time with Ctrl-C and continue later with the same command.
Nothing already measured is lost.

## Measuring with an overhead camera

### Set it up

1. Make the tag sheet and print it:

   ```bash
   python -m microbot tags --out tags.png
   ```

   Printed to fill a page, each tag is about 5 cm across. Cut them apart and
   keep the white border around each one. The camera needs that border.

2. Tape tags 0, 1, 2 and 3 flat on the floor, one at each corner of the
   arena, going around it in order: 0, then 1 along one side, then 2
   diagonally opposite 0, then 3. The centers of the tags are the arena
   corners. Measure the distance from tag 0 to tag 1 (that is `arena_x`) and
   from tag 0 to tag 3 (`arena_y`), in meters.

3. Stick tag 10 on top of the robot, flat, with the edge marked FRONT on
   the sheet toward the front of the robot. Stick tag 11 on top of the target, or on a card
   beside it if the target is a ball.

4. Mount a webcam looking down at the arena. As close to straight overhead
   as you can manage. All four corner tags must be in view. A tripod, a shelf
   or a broom handle taped to a chair all work.

5. Write your arena's size in a file, for example `arena.json`:

   ```json
   {"arena_x": 0.90, "arena_y": 0.60}
   ```

6. Check what the camera sees:

   ```bash
   python -m microbot track --arena 0.90 0.60
   ```

   It prints the robot's position and heading four times a second. Move the
   robot around by hand. The numbers should match where it is: (0, 0) at tag
   0, and positions in meters. If it prints `not found`, see
   [troubleshooting](troubleshooting.md).

   If your laptop has a built-in camera, the USB webcam is probably camera 1.
   Add `--camera 1`.

### Measure how your robot moves (optional, for the simulator)

```bash
python -m microbot drive --robot 192.168.4.1 --cmd 1 1 --seconds 2 --track --arena 0.90 0.60
```

This drives straight at full power for two seconds and prints the speed in
meters per second. Put that number in your sim config as `v_max`. Measure the
distance between your wheels and put it in as `track`. The simulator then
moves a little more like your robot, which makes a simulator run a better
starting point.

### Evolve

```bash
python -m microbot evolve --task follow --robot 192.168.4.1 --sim-config arena.json --out runs/follow_real
```

Before each episode the program checks the start. For follow, the target has
to be at least 35 cm from the robot. For locomotion, the robot has to be
within 15 cm of the arena center. When the check fails, it tells you what to
move and waits for Enter. Otherwise it runs episode after episode without
stopping, so most of the time you only step in when the robot has reached
the target or wedged itself in a corner.

## Starting from a simulator run

Starting from random numbers, the first generations on the robot are mostly
spinning and sitting still. To skip some of that, start from a policy the
simulator already shaped:

```bash
python -m microbot evolve --task follow --robot 192.168.4.1 --init runs/follow --out runs/follow_real
```

`--init` takes the policy type and the starting genome from that run, and
searches close to it. Add `--measure manual --start-cm 50` or
`--sim-config arena.json` as above.

It helps only as much as the simulator resembles your robot. If the
simulator-evolved policy does nothing sensible on the real robot, starting
from scratch can be just as fast.

## When the run finishes

One ten-second episode is a noisy measurement. The genome with the best
single score was partly lucky. Before you call a result good, run it several
times:

```bash
python -m microbot score runs/follow_real --robot 192.168.4.1 --episodes 10
```

and the same for the other candidate:

```bash
python -m microbot score runs/follow_real --robot 192.168.4.1 --episodes 10 --which mean
```

Add `--measure manual --start-cm 50` if you measure by hand, or
`--sim-config arena.json` for the overhead camera. Keep the one with the
higher average, and deploy it:

```bash
python -m microbot deploy runs/follow_real --robot 192.168.4.1 --save
```

Add `--which mean` if that was the better one.

## Choices that change how long it takes

| Option | Default on the robot | Effect |
|---|---|---|
| `--pop` | 12 | Genomes per generation. Fewer is quicker per generation and less reliable. |
| `--gens` | 30 | Generations. You can raise it later and continue. |
| `--episode-s` | 10 | Seconds per episode. Shorter saves time but the robot has less chance to show what it can do. |
| `--k`, `--stack`, `--encoder`, `--head` | as in the simulator | A smaller policy has fewer numbers to find. With few episodes to spend, small is good: try `--k 4 --stack 1` (18 parameters) or `--encoder scope --head bilinear --k 8` (26). |

## Things that go wrong during long runs

- The battery runs down. The robot slows, scores drop, and the search
  blames the genomes. Swap or recharge at a generation boundary and continue.
- The light changes. Close the blinds or run in the evening.
- A tag peels up or the webcam gets bumped. The program says tracking was
  lost and repeats the episode. Fix it and press Enter.
- The robot resets when the motors start. That is the power supply. See
  the power section on page 3.
- Scores stay flat near zero for many generations. See "fitness does not
  improve" in [troubleshooting](troubleshooting.md).
