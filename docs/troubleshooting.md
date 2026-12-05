# Troubleshooting

Find the symptom, try the fixes in order.

## On the laptop

### `python: command not found`, or it prints version 2
Use `python3` to create the environment: `python3 -m venv .venv`. Once the
environment is turned on, plain `python` works.

### `No module named microbot`
The environment is not turned on in this terminal, or you are not in the
project folder, or `pip install -e .` has not been run.

### PowerShell says running scripts is disabled when turning the environment on
Run this once, then try again:
`Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`

### `pip install` fails on opencv or numpy
Your Python is probably very new or very old. Versions 3.10 to 3.13 are the
safe range. Upgrade pip first: `python -m pip install --upgrade pip`.

### `evolve` is very slow
It uses every processor core but one. On a two-core laptop a default run
takes around half an hour. Use fewer episodes to try things out:
`--episodes 4 --gens 40`.

### The laptop is unusable while `evolve` runs
Limit it: `--workers 2`.

### `error: There is no run in '...'`
The path is not a run folder. A run folder contains `run.json`.

### `... holds a run with different settings; use a new directory`
You reused an `--out` folder with a different policy size or population.
Pick a new folder name, or delete the old folder.

### The tests fail with a compiler error
`pytest` compiles some C code and needs `gcc` and `g++`. On Linux install
`build-essential` (or your distribution's equivalent). On macOS run
`xcode-select --install`. Without a compiler those tests are skipped and
everything else still works.

## Uploading the sketches

### Nano: `avrdude: stk500_getsync() not in sync` or `programmer is not responding`
Choose Tools > Processor > ATmega328P (Old Bootloader). Check the port. Try
another USB cable: many cables carry power only.

### Nano: no port shows up
Low-cost Nanos use a CH340 USB chip. Windows and older macOS need its driver;
search for "CH340 driver". Also try another cable.

### ESP32: `Failed to connect to ESP32: Timed out waiting for packet header` or `Wrong boot mode detected`
The board was not in upload mode. For an ESP32-CAM with a serial adapter:
IO0 must be connected to GND, then press reset, then upload. For boards with
a BOOT button: hold BOOT, press and release RESET, release BOOT, then upload.

### ESP32: uploads fail at random points
Power. Use a short USB cable on a port that can supply 500 mA, and disconnect
the motors while uploading.

### The sketch does not compile: `Set BOARD in config.h to one of the BOARD_ names`
The `BOARD` line in `firmware/esp32cam/config.h` has a typo.

### The sketch does not compile, with an error that mentions `pin_sccb_sda`
The esp32 boards package is older than 2.0.5. Update it in the Boards Manager.

### Warning `secrets.h not found, using the defaults`
Not an error. The robot will use the network name `microbot` and password
`change-me-1234`. Make your own `secrets.h` as described on page 3.

## Powering on

### The serial monitor shows garbage
Set it to 115200 baud.

### The serial monitor shows nothing (XIAO and other boards with the USB socket on the chip)
Set Tools > USB CDC On Boot > Enabled and upload again.

### `camera init failed`, then it restarts every five seconds
In order: the `BOARD` setting does not match your board; the camera ribbon
cable is not seated (open the little latch, push the cable in fully, close
the latch); the camera module is broken.

### `Brownout detector was triggered`, or the board restarts when the motors start
The 5 V supply sags. Add a 470 uF or larger capacitor across the camera
board's 5V and GND. Use a regulator rated for 1 A or more. Power the motors
from the battery, not from the 5 V regulator. Shorten and thicken the power
wires.

### `access point failed`
The password in `secrets.h` is shorter than 8 characters.

### `wifi connect failed` (station mode)
Wrong name or password, or the network is 5 GHz only, or it is a school or
company network that needs a login. Use access-point mode instead
(`WIFI_AP_MODE 1`).

## Reaching the robot

### `error: Cannot reach the robot`
- Is the laptop on the robot's Wi-Fi network? Some laptops drop it after a
  minute because it has no internet and switch back to another network. Tell
  the laptop to stay connected, or turn off "connect automatically" for your
  usual network while you work.
- Wait ten seconds after power-on.
- In access-point mode the address is `192.168.4.1`.
- A VPN on the laptop can block it. Turn the VPN off.
- On Windows, the firewall may ask whether to allow Python on private
  networks. Allow it.

### It connects, then `error: lost the connection to the robot`
The robot reset. Nearly always the power supply (see above). Watch the serial
monitor while it happens.

### Commands are slow or time out now and then
Move the laptop closer. Keep the camera board's antenna away from the
battery and the motors.

## Camera

### The picture from `frame` is black or very dark
Remove the protective film from the lens. Add light.

### The picture is upside down or mirrored
Set `CAM_VFLIP 1` or `CAM_HMIRROR 1` in `firmware/esp32cam/config.h`.

### The picture is blurry
The lens on most of these cameras can be turned to focus. It is often held
with a dot of glue that has to be broken first.

### Bands or tearing in the picture, or `checkup` reports camera failures
Reseat the ribbon cable. Check the 5 V supply.

### Brightness jumps up and down as the robot moves
That is the camera's automatic exposure. Set `LOCK_EXPOSURE 1`.

## Motors

### Nothing moves, and the Nano's LED is dark
No commands are arriving. Check the wire from the camera board's command pin
to Nano D2, and the ground wire between the boards. Check that `MOTOR_BAUD`
and `LINK_BAUD` are both 19200.

### Nothing moves, and the Nano's LED is lit
Commands arrive, so the fault is after the Nano. Check the motor battery, the
`MOTOR_DRIVER` setting, the `MOTOR_PINS`, and any enable pin on the driver
(STBY on a TB6612, SLP on some DRV8833 boards, the ENA and ENB jumpers on an
L298N).

### The motors hum but the robot does not move at small commands
Raise `MIN_PWM` in `firmware/nano/config.h`, for example from 60 to 90.

### The robot lurches at the smallest command
Lower `MIN_PWM`.

### A wheel turns the wrong way, or left and right are swapped
Run `checkup`. It tells you which line to change.

### The robot will not drive straight with `--cmd 0.5 0.5`
Two motors are never identical. A slight curve is normal and evolution on the
robot adapts to it. A strong curve usually means one motor is on pin 5 or 6
and the other is not (see the pin advice in the Nano's `config.h`), or one
wheel is rubbing.

## Overhead camera

### `error: Cannot open webcam 0`
Try `--camera 1`. Close other programs that use the camera.

### `track` prints `not found`
- All four corner tags must be fully in the picture at least once.
- Each tag needs its white border. Cut too close and it disappears.
- Tags must be flat and not shiny. Glossy tape over a tag makes glare.
- Tags that are too small in the picture are not detected. Move the camera
  closer or print bigger tags.
- More light, less shadow.

### Positions are mirrored or rotated compared with what you expect
The corner tags are in a different order from the one on page 5. It does not
affect fitness, which only uses distances.

### The heading is off by 90 or 180 degrees
Tag 10 is turned on the robot. The edge marked FRONT has to face the robot's
front. It does not affect fitness either.

## Evolution

### Fitness does not improve in the simulator
- Give it more generations. Follow from a random starting direction is slow
  to get going; 80 generations is often not enough.
- Start with the easier version: `--sim-config examples/start_in_view.json`.
- Try another seed. Some seeds stall.
- Try a smaller policy.

### Training fitness is high but held-out fitness is near zero
The policy memorized the training episodes. Use more of them:
`--episodes 20`.

### Fitness does not improve on the robot
- Look at `frame` pictures. If the target does not stand out, nothing can be
  learned. Check this first.
- Drive by hand with `drive`. If the robot cannot move reliably at command
  0.3, the policy's small outputs do nothing. Raise `MIN_PWM`.
- Check the battery.
- Use a smaller policy and a simpler start: the target in view, 40 to 50 cm
  away.
- Give it ten generations before judging.

### A policy that scored well does badly when I run it again
Single episodes are noisy. Use `score` with ten episodes to get a number you
can rely on, and compare `best` with `mean`.

### The robot works in the evening and fails in the morning
Light. The policy reads raw brightness. Evolve under the light you will run
in, or block the daylight.

## `checkup` says the arithmetic does not match

The sketch on the robot and the Python code on the laptop come from different
versions of this project. Upload `firmware/esp32cam` again from the same copy
of the project you run the commands from.

## Still stuck

Run the failing command with `--debug` right after `microbot` to see the full
Python error:

```bash
python -m microbot --debug ping --robot 192.168.4.1
```
