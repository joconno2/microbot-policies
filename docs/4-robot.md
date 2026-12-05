# 4. First drive

The robot is wired and both sketches are uploaded
([page 3](3-hardware.md)). You have evolved at least one policy on the laptop
([page 2](2-laptop.md)).

In the commands below, `192.168.4.1` is the robot's address when it makes its
own Wi-Fi network. If your robot joins an existing network instead, use the
address it prints on the serial monitor.

## Connect

1. Switch the robot on and wait ten seconds.
2. On the laptop, join the Wi-Fi network named in your `secrets.h`.
3. Turn on the Python environment in your terminal (`source .venv/bin/activate`,
   or the Windows line from page 2).

## Run the checkup

Put the robot on a box or hold it so the wheels are off the table. Then:

```bash
python -m microbot checkup --robot 192.168.4.1
```

It runs five checks and stops to ask you two questions about the wheels.

| Check | What it does | What you do |
|---|---|---|
| 1. Link | Asks the robot for its status | Nothing |
| 2. Camera | Saves a picture to `checkup_frame.png` | Open the picture. It should show what is in front of the robot. |
| 3. Motors | Sends "forward" to the left wheel, then to the right | Type what you saw: `lf` for left wheel forward, `lb` left backward, `rf`, `rb`, or `n` if nothing moved |
| 4. Control rate | Runs a do-nothing policy for two seconds and times it | Nothing |
| 5. Arithmetic | Has the robot and the laptop compute the same policy on the same pictures and compares | Nothing |

At the end it lists what to fix, in plain words, for example "Set MOTOR_SIGN
to { -1, 1 }". Make the change in the config file it names, upload that
sketch again, and rerun the checkup until it says all checks passed.

"Forward" for a wheel means the direction that would move the robot in the
direction the camera faces.

## Send a policy to the robot

```bash
python -m microbot deploy runs/follow --robot 192.168.4.1
```

This loads the `best` genome of that run into the robot's memory. It is gone
when the robot is switched off. To keep it across power cycles:

```bash
python -m microbot deploy runs/follow --robot 192.168.4.1 --save
```

## Run it

Put the robot on the floor with room around it.

```bash
python -m microbot run --robot 192.168.4.1 --seconds 10
```

The robot drives for ten seconds and stops. The command then prints how many
control steps ran, how long each took, and the average command to each wheel.

Press Ctrl-C to stop early. From another terminal, this also stops it:

```bash
python -m microbot stop --robot 192.168.4.1
```

If the robot loses the laptop, or the camera board crashes, the Nano stops
the motors by itself within a third of a second.

A policy that was evolved only in the simulator will probably not follow
anything yet. Expect it to move in some consistent way, a curve or a spin.
That is enough for now: the whole chain works. [Page 5](5-evolving-on-the-robot.md)
is where it learns your real robot.

## Useful things to do at this point

See what the robot sees:

```bash
python -m microbot frame --robot 192.168.4.1 --out frame.png
```

Save twenty pictures, one every half second, while you move the target around:

```bash
python -m microbot frame --robot 192.168.4.1 --out view.png --count 20 --interval 0.5
```

Look through them. Can you tell the target from the background at a glance
in the gray picture? If you cannot, the policy cannot either. Change the
target, the floor or the lighting until you can.

Drive the wheels directly, without any policy. Left and right, each from -1
to 1:

```bash
python -m microbot drive --robot 192.168.4.1 --cmd 0.5 0.5 --seconds 2
```

Try `--cmd 0.3 0.3`, then `0.2 0.2`, to find the smallest command that still
moves the robot. If small commands only make the motors hum, raise `MIN_PWM`
in `firmware/nano/config.h`.

Ask the robot how it is doing:

```bash
python -m microbot ping --robot 192.168.4.1
```

## Run without the laptop

1. Deploy with `--save`.
2. In `firmware/esp32cam/config.h`, set `AUTORUN_ON_BOOT 1` and upload the
   sketch again.

From then on the robot waits five seconds after power-on and starts driving
with the saved policy. It keeps going until you switch it off. You can still
connect and send `stop`.

Set `AUTORUN_ON_BOOT` back to 0 before you do more evolution, or the robot
will drive off every time it resets.

## Using the robot from your own Python code

The command line is a thin layer over a small Python class. This does the
same as the commands above:

```python
from microbot.evolve import load_run
from microbot.robot import Robot
from microbot.spec import PolicySpec

run = load_run("runs/follow")
spec = PolicySpec.from_dict(run["spec"])

with Robot("192.168.4.1") as bot:
    print(bot.ping())
    bot.load(spec, run["best_genome"])
    picture = bot.frame()              # numpy array, 120 rows by 160 columns
    bot.run(seconds=5)
```

`microbot/robot.py` lists everything the robot can be asked to do.
