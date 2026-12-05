# Example simulator settings

Pass one of these to `evolve` with `--sim-config`:

```bash
python -m microbot evolve --task follow --sim-config examples/start_in_view.json --out runs/easy
```

| File | What it changes |
|---|---|
| `start_in_view.json` | The target starts within 25 degrees of straight ahead, so the camera sees it from the first picture. The easier follow task. |
| `small_arena.json` | A 0.9 m by 0.6 m arena with shorter starting distances |
| `moving_target.json` | The target starts in view and wanders at 3 cm per second |
| `measured_robot.json` | A template for your own robot's numbers: top speed, wheel spacing, camera height, control period. Replace the values with what you measure. |

To combine settings, copy the lines you want into one file of your own. Every
available setting is listed at the top of `microbot/sim.py`.
