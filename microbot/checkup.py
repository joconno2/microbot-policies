"""First power-on checks, one at a time, with what to fix when one fails.

    python -m microbot checkup --robot 192.168.4.1

Lift the robot so its wheels are off the table before you start.
"""

import time

import numpy as np

from .policy import Policy
from .spec import PolicySpec

WHEEL_ANSWERS = {
    "lf": "left wheel, forward", "lb": "left wheel, backward",
    "rf": "right wheel, forward", "rb": "right wheel, backward",
    "n": "nothing moved",
}


def _wheel_question(ask, which):
    menu = ", ".join(f"{k} = {v}" for k, v in WHEEL_ANSWERS.items())
    while True:
        a = ask(f"  Sent FORWARD to the {which} wheel. What moved? ({menu}): ").strip().lower()
        if a in WHEEL_ANSWERS:
            return a
        print("  Type one of: " + ", ".join(WHEEL_ANSWERS))


def motor_advice(left_seen, right_seen):
    """What to change in firmware/nano/config.h, given what moved for each command."""
    if left_seen == "n" and right_seen == "n":
        return ["Neither wheel moved. Check, in this order: the motor battery is on; the "
                "Nano's LED is lit (it lights while commands arrive; if it is dark, check the "
                "wire from the ESP32 TX pin to Nano D2 and the shared ground); MOTOR_DRIVER in "
                "firmware/nano/config.h matches your driver board; MIN_PWM is high enough."]
    if "n" in (left_seen, right_seen):
        dead = "left" if left_seen == "n" else "right"
        return [f"The {dead} wheel did not move. Check its two driver wires against MOTOR_PINS "
                "in firmware/nano/config.h, and the motor's own wires on the driver."]
    out = []
    swapped = left_seen[0] == "r" and right_seen[0] == "l"
    if left_seen[0] == right_seen[0]:
        return ["Both commands moved the same wheel. Two entries of MOTOR_PINS point at the "
                "same driver channel, or one motor is not connected."]
    if swapped:
        out.append("Left and right are swapped. Swap the two entries of MOTOR_PINS "
                   "(or swap the motor plugs on the driver).")
    # After un-swapping, which physical wheel ran backward?
    left_dir = right_seen[1] if swapped else left_seen[1]
    right_dir = left_seen[1] if swapped else right_seen[1]
    sign = [-1 if left_dir == "b" else 1, -1 if right_dir == "b" else 1]
    if sign != [1, 1]:
        out.append(f"A wheel runs backward. Set MOTOR_SIGN to {{ {sign[0]}, {sign[1]} }}"
                   + (" after swapping the pins." if swapped else "."))
    return out


def frame_advice(img):
    mean, spread = float(img.mean()), float(img.std())
    if mean < 25:
        return [f"The picture is very dark (mean gray {mean:.0f} of 255). Take the lens cap or "
                "protective film off, and add light."]
    if mean > 235:
        return [f"The picture is washed out (mean gray {mean:.0f} of 255). Point the camera "
                "away from lamps and windows."]
    if spread < 4:
        return ["The picture is one flat gray. The camera ribbon cable may be loose: "
                "open the latch, reseat the cable, close the latch."]
    return []


def run_checkup(bot, ask=None, frame_path="checkup_frame.png", motors=True, sleep=time.sleep):
    """Run every check. Returns the list of things to fix (empty when all is well)."""
    ask = ask or (lambda message: input(message))
    problems = []

    print("1. Link")
    st = bot.ping()
    print(f"  ok. firmware {st.fw_major}.{st.fw_minor}, camera {st.frame_w}x{st.frame_h}")
    if st.running:
        bot.stop()
        print("  A policy was running. Stopped it.")

    print("2. Camera")
    img = bot.frame()
    import cv2
    cv2.imwrite(str(frame_path), img)
    advice = frame_advice(img)
    print(f"  saved {frame_path}. Open it. It should show what is in front of the robot, "
          "right way up.")
    for a in advice:
        print("  " + a)
    problems += advice
    if not advice:
        print("  If it is upside down, set CAM_VFLIP 1 in firmware/esp32cam/config.h. "
              "If it is mirrored, set CAM_HMIRROR 1.")

    if motors:
        print("3. Motors (wheels off the table)")
        ask("  Lift the robot so the wheels spin freely. Press Enter. ")
        seen = []
        for which, cmd in (("LEFT", [0.7, 0.0]), ("RIGHT", [0.0, 0.7])):
            bot.drive(cmd, 1.5)
            sleep(1.7)
            bot.stop()
            seen.append(_wheel_question(ask, which))
        advice = motor_advice(*seen)
        if advice:
            for a in advice:
                print("  " + a)
            print("  Change firmware/nano/config.h, upload the Nano sketch again, "
                  "and rerun checkup.")
        else:
            print("  ok. Both wheels are wired the right way round.")
        problems += advice
    else:
        print("3. Motors: skipped")

    print("4. Control rate")
    spec = PolicySpec("glimpse", "affine", 2, 1, 1, 0, st.frame_w, st.frame_h)
    bot.load(spec, np.zeros(spec.n_params))      # outputs are zero: the wheels stay still
    bot.run(2.0, 20)
    while bot.ping().running:
        sleep(0.1)
    st2 = bot.ping()
    step_ms = st2.mean_step_us / 1000.0
    period = int(max(50, np.ceil(step_ms * 1.25 / 10.0) * 10))
    print(f"  one control step takes {step_ms:.0f} ms (camera frame + policy + motor packet).")
    if st2.camera_failures > st.camera_failures:
        msg = (f"The camera failed to deliver {st2.camera_failures - st.camera_failures} "
               "frames in two seconds. Check the ribbon cable and the 5 V supply.")
        print("  " + msg)
        problems.append(msg)
    if period > 100:
        msg = (f"That is slower than the default 100 ms control period. Use --period-ms {period} "
               f"with `run`, and put {{\"dt\": {period / 1000:.2f}}} in your sim config.")
        print("  " + msg)
        problems.append(msg)
    else:
        print("  ok. The default 100 ms control period has room to spare.")

    print("5. Arithmetic")
    rng = np.random.default_rng(0)
    worst = 0.0
    for check_spec in (PolicySpec("glimpse", "affine", 2, 8, 2, 0, st.frame_w, st.frame_h),
                       PolicySpec("scope", "bilinear", 2, 8, 1, 50, st.frame_w, st.frame_h)):
        genome = rng.normal(0, 0.5, check_spec.n_params)
        bot.load(check_spec, genome)
        ref = Policy(check_spec, genome)
        for _ in range(3):
            frame = rng.integers(0, 256, (st.frame_h, st.frame_w), dtype=np.uint8)
            _, out = bot.infer(frame)
            ref.reset()
            worst = max(worst, float(np.max(np.abs(out - ref.step(frame)))))
    bot.load(spec, np.zeros(spec.n_params))      # leave a policy that does nothing
    if worst < 2e-4:
        print(f"  ok. The robot and the laptop compute the same outputs (largest difference {worst:.1e}).")
    else:
        msg = (f"The robot's outputs differ from the laptop's by {worst:.3f}. The sketch and "
               "this Python package are from different versions. Upload the sketch again.")
        print("  " + msg)
        problems.append(msg)

    print()
    if problems:
        print(f"{len(problems)} thing(s) to fix:")
        for i, p in enumerate(problems, 1):
            print(f"  {i}. {p}")
    else:
        print("All checks passed. The policy slot on the robot now holds a do-nothing policy; "
              "use `deploy` to load yours.")
    return problems
