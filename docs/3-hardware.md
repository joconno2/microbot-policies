# 3. Building and flashing the robot

## What the robot is made of

| Part | Job | Options that work with this code |
|---|---|---|
| Camera board | Takes pictures, runs the policy, talks to the laptop over Wi-Fi | An ESP32 board with a camera. See the table below. |
| Motor board | Turns wheel commands into motor power. Stops the motors if the camera board goes quiet. | Arduino Nano or Uno (ATmega328P) |
| Motor driver | The power stage between the Nano and the motors | DRV8833, L9110S, MX1508, TB6612, L298N, or two transistors |
| Two motors with wheels | Differential drive: left wheel and right wheel | Any small DC gear motors |
| Third contact point | Keeps the robot level | A caster, a ball, or a skid |
| Power | 5 V for the two boards, and a supply for the motors | See "Power" below |

Two boards are used because the common camera boards have almost no spare
pins. The camera board sends wheel commands to the Nano over one wire.

### Camera boards

Pick yours in `firmware/esp32cam/config.h` by changing the `BOARD` line.

| Board | `BOARD` setting | Board name in the Arduino IDE | Command wire comes from |
|---|---|---|---|
| AI-Thinker ESP32-CAM, and most boards sold as "ESP32-CAM" | `BOARD_AI_THINKER` | AI Thinker ESP32-CAM | pin IO14 |
| Espressif ESP32-WROVER-KIT, Freenove ESP32-WROVER CAM | `BOARD_WROVER_KIT` | ESP32 Wrover Module | pin 14 |
| Seeed Studio XIAO ESP32S3 Sense | `BOARD_XIAO_S3` | XIAO_ESP32S3 | pad D6 (TX) |
| Espressif ESP32-S3-EYE, Freenove ESP32-S3-WROOM CAM | `BOARD_S3_EYE` | ESP32S3 Dev Module | pin 14 |
| Anything else | `BOARD_CUSTOM` | your board | your choice |

For `BOARD_CUSTOM`, open `firmware/esp32cam/boards.h` and fill in the pin
numbers in the last block. Your board's documentation lists them, usually
under "camera pins". The sketch asks the camera for 160x120 gray pictures,
which the OV2640 camera on most of these boards provides.

All four presets compile. Only you can test them on the hardware, so run
`checkup` (next page) before trusting anything.

## Wiring

Three groups of wires: the command wire between the boards, the Nano to the
motor driver, and power.

### Between the two boards

| From | To |
|---|---|
| Camera board command pin (table above) | Nano pin D2 |
| Camera board GND | Nano GND |

That is the whole link. The shared ground wire is required. Without it the
link does not work at all.

Keep the command wire short, a few centimeters, and away from the motor
wires.

Do not connect any Nano output to a camera board pin. The Nano works at 5 V
and the camera board's pins take 3.3 V at most. The command wire is safe
because it only carries a signal from the camera board to the Nano.

Leave Nano pin D4 empty. The software reserves it.

### Nano to the motor driver

Motor 0 is the left wheel, motor 1 the right, looking forward from behind the
robot. If you get them backward, `checkup` will tell you, and it is a
one-line fix in the config file.

#### DRV8833, L9110S, MX1508

These use different names for the same four inputs. Set
`MOTOR_DRIVER DRIVER_IN_IN`.

| Nano | DRV8833 | L9110S |
|---|---|---|
| D9 | IN1 (AIN1) | A-IA |
| D10 | IN2 (AIN2) | A-IB |
| D3 | IN3 (BIN1) | B-IA |
| D11 | IN4 (BIN2) | B-IB |
| GND | GND | GND |

Left motor on the A outputs, right motor on the B outputs. If your DRV8833
board has a pin marked SLP, SLEEP or EEP, connect it to 5 V unless the
board's documentation says it is already pulled high.

#### L298N

Set `MOTOR_DRIVER DRIVER_PWM_DIR` and
`MOTOR_PINS { {9, 7, 8}, {3, 5, 6} }`. Pull off the two jumpers on ENA and
ENB first, or the speed pins have no effect.

| Nano | L298N |
|---|---|
| D9 | ENA |
| D7 | IN1 |
| D8 | IN2 |
| D3 | ENB |
| D5 | IN3 |
| D6 | IN4 |
| GND | GND |

The L298N loses about 2 V inside itself. With a small battery the motors may
be weak. A DRV8833 or TB6612 is a better match for a small robot.

#### TB6612

Same setting and pins as the L298N: PWMA on D9, AIN1 on D7, AIN2
on D8, PWMB on D3, BIN1 on D5, BIN2 on D6. Also connect STBY to 5 V, VCC to
5 V, and VM to the motor supply. With STBY unconnected the motors never move.

#### Two transistors, one per motor

Set `MOTOR_DRIVER DRIVER_PWM_ONLY` and
`MOTOR_PINS { {9, 0, 0}, {3, 0, 0} }`. The wheels can only turn forward, so
the robot cannot back up or turn on the spot. Policies still evolve; they
have less to work with.

### Power

The camera board is the fussy one. Its radio pulls short bursts of several
hundred milliamps. If the 5 V supply sags during a burst, the board resets,
and the serial monitor shows `Brownout detector was triggered`. Motors
starting up cause the same sag.

What works:

- A 5 V regulator rated for 1 A or more feeding the camera board and the Nano.
- A capacitor of 470 uF or more across the camera board's 5V and GND pins,
  close to the board. Mind the polarity: the stripe goes to GND.
- The motor driver powered straight from the battery, not from the 5 V
  regulator.
- All grounds joined: battery, regulator, both boards, driver.

Common battery choices: four AA cells (about 6 V) with a 5 V regulator; a
two-cell lithium pack (7.4 V) with a 5 V step-down regulator; or one lithium
cell (3.7 V) with a 5 V step-up regulator rated for at least 1 A. Check your
motor driver's voltage range against the battery.

Power the Nano through its 5V pin from the regulator. Do not also plug in its
USB cable while the battery is connected unless you know your board allows it;
unplug the battery when uploading.

## Flashing

You upload a program ("sketch") to each board once. After that, policies go
to the robot over Wi-Fi and you do not need the cable again unless you change
a `config.h`.

### Get the Arduino IDE ready

1. Install the Arduino IDE (version 2) from arduino.cc.
2. Open File > Preferences. In "Additional boards manager URLs" paste

   ```
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```

3. Open Tools > Board > Boards Manager. Search for "esp32" and install
   "esp32 by Espressif Systems". Any version from 2.0.5 up works. It is a
   large download.

Support for the Nano is installed with the IDE.

### The Nano

1. Open `firmware/nano/nano.ino` in the IDE. The other files in that folder
   appear as tabs.
2. In the `config.h` tab, set `MOTOR_DRIVER` and `MOTOR_PINS` to match your
   wiring. The file explains each setting.
3. Plug the Nano in with a USB cable. Choose Tools > Board > Arduino AVR
   Boards > Arduino Nano, and pick its port under Tools > Port.
4. Click Upload (the arrow button).
5. If the upload fails with `not in sync` or `programmer is not responding`,
   choose Tools > Processor > ATmega328P (Old Bootloader) and upload again.
   Most low-cost Nanos need this.
6. Open Tools > Serial Monitor and set it to 115200 baud. Once a second it
   prints a line like `packets/s 0  last cmd 0 0`. Zero packets is right at
   this point: the camera board is not connected yet.

For an Uno, choose Arduino Uno in step 3. Everything else is the same.

### The camera board

1. In the folder `firmware/esp32cam/`, make a copy of `secrets.example.h` and
   name the copy `secrets.h`. Open it and choose a network name and a password
   of at least 8 characters. This is the Wi-Fi network your robot will create.
2. Open `firmware/esp32cam/esp32cam.ino` in the IDE.
3. In the `config.h` tab, set `BOARD` to your board.
4. Choose the board under Tools > Board > esp32, using the name from the
   table at the top of this page.
5. Connect the board to the computer. This depends on the board:
   - Boards with a USB socket (XIAO, Freenove, WROVER-KIT): plug in the
     cable.
   - ESP32-CAM with the ESP32-CAM-MB programmer board (a small board with
     a USB socket that the ESP32-CAM plugs into): plug it in.
   - ESP32-CAM with a USB-to-serial adapter: set the adapter to 3.3 V
     logic. Wire adapter 5V to 5V, GND to GND, adapter TX to U0R, adapter RX
     to U0T. Connect IO0 to GND with a jumper wire. Press the reset button.
6. Pick the port under Tools > Port and click Upload.
7. If you used the IO0 jumper, remove it now and press reset.
8. Open the serial monitor at 115200 baud and press reset. You should see

   ```
   microbot esp32cam
   access point up, address 192.168.4.1
   ```

On boards with a built-in USB socket on the ESP32-S3 chip (the XIAO), set
Tools > USB CDC On Boot > Enabled, or the serial monitor stays empty.

If you see `camera init failed`, the `BOARD` setting does not match the
board, or the camera's ribbon cable is loose.

### Wi-Fi: two ways to connect

The robot makes its own network (the default, `WIFI_AP_MODE 1`). After
power-on, a Wi-Fi network with the name from `secrets.h` appears. Join it
from your laptop like any other network. The robot's address is always
`192.168.4.1`. Your laptop has no internet while it is on the robot's
network. This works anywhere, including places where the building's Wi-Fi
does not allow devices like this.

The robot joins an existing network (`WIFI_AP_MODE 0`). Put that
network's name and password in `secrets.h`. The robot prints its address on
the serial monitor after each reset; use that address instead of
`192.168.4.1`. Your laptop keeps its internet. This works with home routers
and phone hotspots. It usually does not work on school or company networks
that need a username, or that keep devices from talking to each other. Only
2.4 GHz networks work; the ESP32 has no 5 GHz radio.

## After wiring and flashing

With both boards powered and wired together:

- The Nano's on-board LED is lit steadily. It lights while commands are
  arriving, and the camera board sends "stop" ten times a second when idle.
- The Nano's serial monitor shows `packets/s 10`.

If the LED is dark, the command wire or the ground wire is not connected, or
the camera board is not running.

Then go to [the next page](4-robot.md) and run `checkup`.

## If you change the C code

The folder `core/` holds C code that both sketches and the laptop tests share.
The sketch folders contain copies of those files, because the Arduino IDE
only compiles what is inside the sketch folder. If you edit a file in `core/`,
run

```bash
python tools/sync_core.py
```

to refresh the copies. Editing a `config.h` needs no such step.
