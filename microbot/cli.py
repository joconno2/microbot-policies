"""Command line. `python -m microbot <command> -h` for the options of each."""

import argparse
import json
import multiprocessing as mp
import sys
import time
from dataclasses import fields
from pathlib import Path

import numpy as np

from .evolve import evolve
from .evolve import load_run as _load_run
from .policy import Policy, describe
from .sim import TASKS, Sim, SimConfig, SimEvaluator
from .spec import PolicySpec

HELDOUT_START = 1000


class UserError(Exception):
    """Something the person at the keyboard can fix. Printed without a traceback."""


def load_run(path):
    if not (Path(path) / "run.json").exists():
        raise UserError(f"There is no run in '{path}'. A run directory is what `evolve --out` "
                        "writes; it holds run.json. Check the path, or evolve one first:\n"
                        f"  python -m microbot evolve --out {path}")
    return _load_run(path)


def open_tracker(camera, arena):
    from .overhead import ArucoTracker
    try:
        return ArucoTracker(camera, arena)
    except RuntimeError:
        raise UserError(f"Cannot open webcam {camera}. Try --camera 1 (or 2) if the laptop has "
                        "a built-in camera, and close any other program that is using the webcam.")


# ---- helpers -----------------------------------------------------------------

def sim_config(args, base=None) -> SimConfig:
    """SimConfig from `base`, then --sim-config (a JSON file of overrides), then --target-speed."""
    over = dict(base or {})
    if getattr(args, "sim_config", None):
        with open(args.sim_config) as f:
            over.update(json.load(f))
    known = {f.name for f in fields(SimConfig)}
    unknown = set(over) - known
    if unknown:
        raise UserError(f"Unknown sim settings: {sorted(unknown)}. The valid names are the "
                        "fields of SimConfig in microbot/sim.py.")
    if "walls" in over:
        over["walls"] = tuple(over["walls"])
    if getattr(args, "target_speed", None) is not None:
        over["target_speed"] = args.target_speed
    return SimConfig(**over)


def run_spec(run) -> PolicySpec:
    return PolicySpec.from_dict(run["spec"])


def run_genome(run, which):
    g = run["best_genome"] if which == "best" else run["mean_genome"]
    if g is None:
        raise UserError("That run has no genome yet. Let `evolve` finish at least one generation.")
    return g


def connect(args):
    from .robot import PORT, Robot
    host, _, port = args.robot.partition(":")
    bot = Robot(host, int(port) if port else PORT, timeout=args.timeout)
    try:
        bot.connect()
    except OSError as e:
        raise UserError(
            f"Cannot reach the robot at {args.robot} ({e}).\n"
            "  - Is the robot powered, and has it had ten seconds to start?\n"
            "  - Is this computer joined to the robot's Wi-Fi network (the name in secrets.h)?\n"
            "  - In access-point mode the address is 192.168.4.1. In station mode it is the\n"
            "    address the robot prints on the serial monitor at 115200 baud.\n"
            "  - To practice without a robot: python -m microbot fakebot, then --robot 127.0.0.1")
    return bot


def save_gray(path, img):
    import cv2
    cv2.imwrite(str(path), img)


def robot_evaluator(bot, args, spec, task, cfg, episode_s, period_ms, measure, start_cm):
    """The on-robot fitness function, by overhead camera or by hand. Returns (evaluator, tracker)."""
    from .onrobot import ManualEvaluator, RobotEvaluator
    if measure == "manual":
        return ManualEvaluator(bot, spec, task, episode_s=episode_s, period_ms=period_ms,
                               start_m=start_cm / 100.0), None
    tracker = open_tracker(args.camera, (cfg.arena_x, cfg.arena_y))
    home = (cfg.arena_x / 2, cfg.arena_y / 2, args.home_radius) if task == "locomotion" else None
    return RobotEvaluator(bot, tracker, spec, task, episode_s=episode_s, period_ms=period_ms,
                          home=home, min_start=cfg.start_min), tracker


# ---- evolve ------------------------------------------------------------------

def cmd_evolve(args):
    out = Path(args.out)
    if (out / "run.json").exists():
        # Resuming: the stored settings win, so the run stays one consistent experiment.
        run = load_run(out)
        spec, task = run_spec(run), run["task"]
        cfg = SimConfig(**{**run["sim"], "walls": tuple(run["sim"]["walls"])})
        where = run["where"]
        meta = {k: run[k] for k in ("spec", "task", "sim", "where", "episodes", "steps",
                                    "episode_s", "period_ms", "init", "measure", "start_cm")
                if k in run}
        gens, pop, sigma0, seed = run["generations"], run["popsize"], run["sigma0"], run["seed"]
        if args.gens is not None and args.gens > gens:
            gens = args.gens          # extending a finished run is allowed
        x0 = None
    else:
        task = args.task
        where = "robot" if args.robot else "sim"
        gens = args.gens if args.gens is not None else (30 if args.robot else 80)
        pop = args.pop if args.pop is not None else (12 if args.robot else 24)
        sigma0, seed = args.sigma0, args.seed
        x0 = None
        if args.init:
            # Continue from another run: same policy architecture and arena, its genome
            # as the starting point, and a small step size to stay near it.
            prior = load_run(args.init)
            cfg = sim_config(args, base=prior["sim"])
            spec = run_spec(prior)
            x0 = run_genome(prior, args.which)
            if args.sigma0 == 0.5:
                sigma0 = 0.15
        else:
            cfg = sim_config(args)
            spec = PolicySpec(args.encoder, args.head, cfg.n_out, args.k, args.stack,
                              args.sparsity, cfg.frame_w, cfg.frame_h)
        meta = {"spec": json.loads(spec.to_json()), "task": task, "sim": cfg.to_dict(),
                "where": where, "episodes": args.episodes, "steps": args.steps,
                "episode_s": args.episode_s, "period_ms": int(round(cfg.dt * 1000)),
                "init": args.init, "measure": args.measure, "start_cm": args.start_cm}

    print(f"{spec.encoder} + {spec.head}, {spec.n_params} parameters, task {task}, on {where}")

    if where == "robot":
        if not args.robot:
            raise UserError("This run scores policies on the robot. Add --robot HOST.")
        bot = connect(args)
        evaluate, tracker = robot_evaluator(bot, args, spec, task, cfg, meta["episode_s"],
                                            meta["period_ms"], meta.get("measure", "camera"),
                                            meta.get("start_cm", 50.0))
        print(f"{gens} generations of {pop} episodes, {meta['episode_s']:.0f} s each. "
              "Ctrl-C stops the robot and saves; the same command picks up where it stopped.")
        try:
            run = evolve(evaluate, spec.n_params, out, generations=gens, popsize=pop,
                         sigma0=sigma0, seed=seed, x0=x0, meta=meta)
        finally:
            try:
                bot.stop()
            finally:
                bot.close()
                if tracker:
                    tracker.close()
        print(f"done. best fitness on the robot {run['best_fitness']:.4f} "
              f"after {run['evaluations']} episodes")
        return

    evaluate = SimEvaluator(spec, cfg, task, range(meta["episodes"]), meta["steps"])
    workers = args.workers if args.workers else max(1, (mp.cpu_count() or 2) - 1)
    if workers > 1:
        with mp.Pool(workers) as pool:
            run = evolve(evaluate, spec.n_params, out, generations=gens, popsize=pop,
                         sigma0=sigma0, seed=seed, x0=x0, pool=pool, meta=meta)
    else:
        run = evolve(evaluate, spec.n_params, out, generations=gens, popsize=pop,
                     sigma0=sigma0, seed=seed, x0=x0, meta=meta)

    # Training fitness is on the fixed training episodes. Re-score on episodes
    # evolution never saw; that is the number to quote.
    held = range(HELDOUT_START, HELDOUT_START + args.heldout)
    scores = {w: evaluate.episodes(run_genome(run, w), held) for w in ("best", "mean")}
    run["heldout"] = {w: {"mean": float(np.mean(s)), "std": float(np.std(s)), "n": len(s)}
                      for w, s in scores.items()}
    with open(out / "heldout.json", "w") as f:
        json.dump(run["heldout"], f, indent=1)
    for w in ("best", "mean"):
        h = run["heldout"][w]
        print(f"held-out, {w} genome: {h['mean']:.4f} +- {h['std']:.4f} over {h['n']} episodes")


# ---- inspecting a run -----------------------------------------------------------

def cmd_show(args):
    run = load_run(args.run)
    spec = run_spec(run)
    print(f"task {run['task']}, evolved on {run['where']}, "
          f"{run['generations_done']}/{run['generations']} generations, "
          f"{run['evaluations']} evaluations, {run['elapsed_seconds']:.0f} s")
    print(f"training fitness of best genome: {run['best_fitness']}")
    held = Path(args.run) / "heldout.json"
    if held.exists():
        print("held-out:", json.loads(held.read_text()))
    print()
    print(describe(spec, run_genome(run, args.which)))


def cmd_replay(args):
    """Roll the policy out in the simulator and draw the paths from above."""
    import cv2
    run = load_run(args.run)
    spec = run_spec(run)
    cfg = SimConfig(**{**run["sim"], "walls": tuple(run["sim"]["walls"])})
    sim = Sim(cfg, run["task"])
    policy = Policy(spec, run_genome(run, args.which))
    scale, tiles, fits = 300, [], []
    for ep in range(args.episodes):
        frame = sim.reset(HELDOUT_START + ep)
        policy.reset()
        path = [sim.pos.copy()]
        for _ in range(args.steps):
            frame = sim.step(policy.step(frame))
            path.append(sim.pos.copy())
        fits.append(sim.fitness())
        img = np.full((int(cfg.arena_y * scale), int(cfg.arena_x * scale), 3), 255, np.uint8)
        pts = (np.array(path) * scale).astype(np.int32)
        cv2.polylines(img, [pts.reshape(-1, 1, 2)], False, (160, 80, 0), 2)
        cv2.circle(img, tuple(int(v) for v in pts[0]), 6, (0, 150, 0), -1)
        cv2.circle(img, tuple(int(v) for v in pts[-1]), 6, (0, 0, 200), -1)
        if sim.has_target:
            cv2.circle(img, tuple(int(v) for v in sim.target * scale),
                       max(2, int(cfg.target_r * scale)), (0, 0, 0), 2)
        cv2.putText(img, f"{fits[-1]:.2f}", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2)
        tiles.append(cv2.copyMakeBorder(img, 2, 2, 2, 2, cv2.BORDER_CONSTANT, value=(0, 0, 0)))
    cv2.imwrite(args.out, np.hstack(tiles))
    print(f"wrote {args.out}. green start, red end, circle target. "
          f"mean fitness {np.mean(fits):.4f} over {len(fits)} held-out episodes")


def cmd_score(args):
    """Score one genome over several episodes: held-out simulator episodes, or real ones."""
    run = load_run(args.run)
    spec = run_spec(run)
    genome = run_genome(run, args.which)
    cfg = sim_config(args, base=run["sim"])
    if args.robot:
        bot = connect(args)
        ev, tracker = robot_evaluator(bot, args, spec, run["task"], cfg, args.episode_s,
                                      int(round(cfg.dt * 1000)), args.measure, args.start_cm)
        try:
            scores = []
            for i in range(args.episodes):
                scores.append(ev(genome))
                print(f"episode {i + 1}: {scores[-1]:.4f}")
        finally:
            try:
                bot.stop()
            finally:
                bot.close()
                if tracker:
                    tracker.close()
        where = "on the robot"
    else:
        ev = SimEvaluator(spec, cfg, run["task"], [], args.steps)
        scores = ev.episodes(genome, range(HELDOUT_START, HELDOUT_START + args.episodes))
        where = "in the simulator, held-out episodes"
    print(f"{args.which} genome, {run['task']}, {where}: "
          f"{np.mean(scores):.4f} +- {np.std(scores):.4f} over {len(scores)} episodes")


# ---- robot commands -----------------------------------------------------------

def cmd_ping(args):
    bot = connect(args)
    s = bot.ping()
    print(f"firmware {s.fw_major}.{s.fw_minor}, camera {s.frame_w}x{s.frame_h}, "
          f"policy {'loaded' if s.policy_loaded else 'none'}"
          f"{f' ({s.n_out} outputs)' if s.policy_loaded else ''}, "
          f"{'running' if s.running else 'idle'}")
    print(f"last run: {s.steps} steps, {s.mean_step_us / 1000:.1f} ms mean, "
          f"{s.max_step_us / 1000:.1f} ms max per step. "
          f"camera failures {s.camera_failures}, free heap {s.free_heap}")
    bot.close()


def cmd_frame(args):
    bot = connect(args)
    for i in range(args.count):
        img = bot.frame()
        path = args.out if args.count == 1 else args.out.replace(".png", f"_{i:04d}.png")
        save_gray(path, img)
        if args.count > 1:
            time.sleep(args.interval)
    print(f"wrote {args.count} frame(s), last one {path}, mean gray {img.mean():.0f}")
    bot.close()


def cmd_deploy(args):
    run = load_run(args.run)
    spec = run_spec(run)
    bot = connect(args)
    bot.load(spec, run_genome(run, args.which))
    if args.save:
        bot.save()
    print(f"loaded {spec.encoder} + {spec.head} ({spec.n_params} parameters)"
          + (", saved to flash" if args.save else ""))
    bot.close()


def cmd_run(args):
    bot = connect(args)
    bot.run(args.seconds, args.period_ms)
    print("running" + (f" for {args.seconds} s" if args.seconds else " until `stop`")
          + ". Ctrl-C stops the robot.")
    try:
        if args.seconds and args.wait:
            while bot.ping().running:
                time.sleep(0.2)
            s = bot.ping()
            cmds = bot.log()
            print(f"{s.steps} steps, {s.mean_step_us / 1000:.1f} ms per step")
            if len(cmds):
                print("mean command, left and right wheel:", np.round(cmds.mean(axis=0), 3),
                      " mean |command|:", np.round(np.abs(cmds).mean(axis=0), 3))
    except KeyboardInterrupt:
        bot.stop()
        print("stopped")
    bot.close()


def cmd_checkup(args):
    from .checkup import run_checkup
    bot = connect(args)
    try:
        problems = run_checkup(bot, frame_path=args.out, motors=args.motors)
    finally:
        try:
            bot.stop()
        finally:
            bot.close()
    if problems:
        sys.exit(1)


def cmd_stop(args):
    bot = connect(args)
    bot.stop()
    bot.close()
    print("stopped")


def cmd_drive(args):
    """Raw motor command. With --track, measures speed and turn rate from the overhead camera."""
    bot = connect(args)
    tracker = None
    if args.track:
        tracker = open_tracker(args.camera, tuple(args.arena))
        start = None
        for _ in range(40):
            start = tracker.read()
            if start is not None:
                break
            time.sleep(0.05)
        if start is None:
            raise UserError("The overhead camera cannot see the robot tag (10) and all four corner "
                            "tags (0 to 3). Run `python -m microbot track` and adjust the camera.")
    bot.drive(args.cmd, args.seconds)
    time.sleep(args.seconds + 0.5)
    bot.stop()
    if tracker:
        end = None
        for _ in range(40):
            end = tracker.read()
            if end is not None:
                break
            time.sleep(0.05)
        if end is None:
            raise UserError("The overhead camera lost the robot tag after the move.")
        dist = float(np.hypot(*(end.robot_xy - start.robot_xy)))
        turn = (end.robot_theta - start.robot_theta + np.pi) % (2 * np.pi) - np.pi
        print(f"moved {dist:.3f} m ({dist / args.seconds:.3f} m/s), "
              f"turned {np.degrees(turn):.1f} deg ({turn / args.seconds:.2f} rad/s; "
              "wrong if it turned more than half a circle)")
        tracker.close()
    bot.close()


def cmd_parity(args):
    """Check that the robot computes the same numbers as the Python reference."""
    run = load_run(args.run)
    spec = run_spec(run)
    genome = run_genome(run, args.which)
    cfg = SimConfig(**{**run["sim"], "walls": tuple(run["sim"]["walls"])})
    sim = Sim(cfg, run["task"])
    ref = Policy(spec, genome)
    bot = connect(args)
    bot.load(spec, genome)
    worst_f = worst_o = 0.0

    def compare(frame, feat, out):
        nonlocal worst_f, worst_o
        ref.reset()
        want = ref.step(frame)
        worst_f = max(worst_f, float(np.max(np.abs(feat - ref.features))))
        worst_o = max(worst_o, float(np.max(np.abs(out - want))))

    rng = np.random.default_rng(0)
    for i in range(args.frames):
        frame = sim.reset(i) if i % 2 else rng.integers(0, 256, (spec.frame_h, spec.frame_w), dtype=np.uint8)
        compare(frame, *bot.infer(frame))
    for _ in range(args.camera_frames):
        frame, feat, out = bot.snap()
        compare(frame, feat, out)
    bot.close()
    ok = worst_f < 2e-4 and worst_o < 2e-4
    print(f"{args.frames} uploaded frames, {args.camera_frames} camera frames. "
          f"largest difference: features {worst_f:.2e}, outputs {worst_o:.2e}. "
          + ("MATCH" if ok else "MISMATCH"))
    if not ok:
        sys.exit(1)


def cmd_track(args):
    """Print what the overhead camera sees, for setting it up."""
    tracker = open_tracker(args.camera, tuple(args.arena))
    try:
        for _ in range(args.count):
            o = tracker.read()
            if o is None:
                print("not found: need the robot tag (10) in view, and all four corner tags "
                      "(0 to 3) seen at least once")
            else:
                t = "none" if o.target_xy is None else f"({o.target_xy[0]:.3f}, {o.target_xy[1]:.3f})"
                print(f"robot ({o.robot_xy[0]:.3f}, {o.robot_xy[1]:.3f}) "
                      f"heading {np.degrees(o.robot_theta):6.1f} deg   target {t}")
            time.sleep(0.25)
    finally:
        tracker.close()


def cmd_tags(args):
    from .overhead import tag_sheet
    save_gray(args.out, tag_sheet())
    print(f"wrote {args.out}")


def cmd_fakebot(args):
    from .fakebot import FakeBot
    bot = FakeBot(sim_config(args), args.task, port=args.port, speed=args.speed).start()
    print(f"fake robot on {bot.host}:{bot.port}, task {args.task}. Ctrl-C to quit.")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        bot.close()


# ---- parser --------------------------------------------------------------------

def build_parser():
    p = argparse.ArgumentParser(prog="microbot", description=__doc__)
    sub = p.add_subparsers(dest="command", required=True)

    def robot_args(sp, required=True):
        sp.add_argument("--robot", required=required, metavar="HOST[:PORT]",
                        help="robot address (192.168.4.1 in access-point mode)")
        sp.add_argument("--timeout", type=float, default=5.0)

    def run_arg(sp):
        sp.add_argument("run", help="run directory written by evolve")
        sp.add_argument("--which", choices=["best", "mean"], default="best",
                        help="best: the genome with the highest training fitness (default). "
                             "mean: center of the final search distribution. Compare the two "
                             "with `score` before trusting either")

    def measure_args(sp):
        sp.add_argument("--measure", choices=["camera", "manual"], default="camera",
                        help="robot: how fitness is measured. camera: overhead webcam and tags. "
                             "manual: you measure with a ruler and type the distance")
        sp.add_argument("--start-cm", type=float, default=50.0,
                        help="manual, follow: distance from robot to target at the start")

    def sim_args(sp):
        sp.add_argument("--target-speed", type=float, help="m/s; above 0 the target wanders")
        sp.add_argument("--sim-config", help="JSON file overriding any SimConfig field")

    e = sub.add_parser("evolve", help="evolve a policy, in the simulator or on the robot")
    e.add_argument("--out", required=True, help="run directory; rerun the same command to resume")
    e.add_argument("--task", choices=TASKS, default="follow")
    e.add_argument("--encoder", choices=["glimpse", "scope"], default="glimpse")
    e.add_argument("--head", choices=["affine", "bilinear"], default="affine")
    e.add_argument("--k", type=int, default=8, help="glimpse locations, or DCT block side")
    e.add_argument("--stack", type=int, default=2, help="glimpse: frames of history")
    e.add_argument("--sparsity", type=int, default=0, help="scope: percentile of coefficients zeroed")
    e.add_argument("--gens", type=int, help="default 80 in sim, 30 on the robot")
    e.add_argument("--pop", type=int, help="default 24 in sim, 12 on the robot")
    e.add_argument("--sigma0", type=float, default=0.5)
    e.add_argument("--seed", type=int, default=0)
    e.add_argument("--episodes", type=int, default=10, help="sim: training episodes per evaluation")
    e.add_argument("--steps", type=int, default=100, help="sim: control steps per episode")
    e.add_argument("--heldout", type=int, default=100, help="sim: episodes for the final re-score")
    e.add_argument("--workers", type=int, default=0, help="sim: processes (default: all cores but one)")
    e.add_argument("--init", help="start from another run's genome, with its policy settings "
                                  "and arena (e.g. simulator first, then robot)")
    e.add_argument("--which", choices=["best", "mean"], default="best", help="genome taken from --init")
    e.add_argument("--episode-s", type=float, default=10.0, help="robot: seconds per episode")
    e.add_argument("--camera", type=int, default=0, help="robot: overhead webcam index")
    e.add_argument("--home-radius", type=float, default=0.15,
                   help="robot, locomotion: start within this distance of the arena center")
    measure_args(e)
    sim_args(e)
    robot_args(e, required=False)
    e.set_defaults(func=cmd_evolve)

    s = sub.add_parser("show", help="print a run's policy and scores")
    run_arg(s)
    s.set_defaults(func=cmd_show)

    sc = sub.add_parser("score", help="score a run's genome over several episodes, "
                                      "in the simulator or with --robot on the real robot")
    run_arg(sc)
    sc.add_argument("--episodes", type=int, default=10)
    sc.add_argument("--steps", type=int, default=100, help="sim: control steps per episode")
    sc.add_argument("--episode-s", type=float, default=10.0, help="robot: seconds per episode")
    sc.add_argument("--camera", type=int, default=0, help="robot: overhead webcam index")
    sc.add_argument("--home-radius", type=float, default=0.15)
    measure_args(sc)
    sim_args(sc)
    robot_args(sc, required=False)
    sc.set_defaults(func=cmd_score)

    r = sub.add_parser("replay", help="draw the policy's paths in the simulator")
    run_arg(r)
    r.add_argument("--out", default="replay.png")
    r.add_argument("--episodes", type=int, default=6)
    r.add_argument("--steps", type=int, default=100)
    r.set_defaults(func=cmd_replay)

    d = sub.add_parser("deploy", help="load a run's policy onto the robot")
    run_arg(d)
    d.add_argument("--save", action="store_true", help="also store it in flash")
    robot_args(d)
    d.set_defaults(func=cmd_deploy)

    for name, func, text in [("ping", cmd_ping, "robot status"), ("stop", cmd_stop, "stop the motors")]:
        sp = sub.add_parser(name, help=text)
        robot_args(sp)
        sp.set_defaults(func=func)

    ck = sub.add_parser("checkup", help="first power-on: check link, camera, motors, speed "
                                        "and arithmetic, and say what to fix")
    ck.add_argument("--out", default="checkup_frame.png", help="where the camera picture goes")
    ck.add_argument("--no-motors", dest="motors", action="store_false",
                    help="skip the wheel test")
    robot_args(ck)
    ck.set_defaults(func=cmd_checkup)

    f = sub.add_parser("frame", help="save what the robot's camera sees")
    f.add_argument("--out", default="frame.png")
    f.add_argument("--count", type=int, default=1)
    f.add_argument("--interval", type=float, default=0.2)
    robot_args(f)
    f.set_defaults(func=cmd_frame)

    rn = sub.add_parser("run", help="run the loaded policy")
    rn.add_argument("--seconds", type=float, default=10.0, help="0 runs until stop")
    rn.add_argument("--period-ms", type=int, default=100)
    rn.add_argument("--no-wait", dest="wait", action="store_false")
    robot_args(rn)
    rn.set_defaults(func=cmd_run)

    dv = sub.add_parser("drive", help="send a raw motor command; --track measures the motion")
    dv.add_argument("--cmd", type=float, nargs="+", required=True, help="left and right wheel, each in [-1, 1]")
    dv.add_argument("--seconds", type=float, default=2.0)
    dv.add_argument("--track", action="store_true")
    dv.add_argument("--camera", type=int, default=0)
    dv.add_argument("--arena", type=float, nargs=2, default=[1.2, 1.2])
    robot_args(dv)
    dv.set_defaults(func=cmd_drive)

    pa = sub.add_parser("parity", help="check the robot's arithmetic against the Python reference")
    run_arg(pa)
    pa.add_argument("--frames", type=int, default=20, help="frames uploaded from the laptop")
    pa.add_argument("--camera-frames", type=int, default=5, help="frames from the robot's camera")
    robot_args(pa)
    pa.set_defaults(func=cmd_parity)

    t = sub.add_parser("track", help="print overhead camera readings")
    t.add_argument("--camera", type=int, default=0)
    t.add_argument("--arena", type=float, nargs=2, default=[1.2, 1.2])
    t.add_argument("--count", type=int, default=40)
    t.set_defaults(func=cmd_track)

    tg = sub.add_parser("tags", help="write the printable ArUco tag sheet")
    tg.add_argument("--out", default="tags.png")
    tg.set_defaults(func=cmd_tags)

    fb = sub.add_parser("fakebot", help="run a simulated robot that speaks the robot protocol")
    fb.add_argument("--task", choices=TASKS, default="follow")
    fb.add_argument("--port", type=int, default=3333)
    fb.add_argument("--speed", type=float, default=1.0, help="simulated seconds per real second")
    sim_args(fb)
    fb.set_defaults(func=cmd_fakebot)

    return p


def main(argv=None):
    from .robot import RobotError
    parser = build_parser()
    parser.add_argument("--debug", action="store_true", help="show the full Python error")
    args = parser.parse_args(argv)
    try:
        args.func(args)
    except UserError as e:
        if args.debug:
            raise
        sys.exit(f"error: {e}")
    except RobotError as e:
        if args.debug:
            raise
        hints = {
            "NO_POLICY": "No policy is loaded on the robot. Run `deploy` first.",
            "BUSY": "The robot is in the middle of an episode. Wait for it, or run `stop`.",
            "FRAME_SIZE": "The policy was made for a different camera size than the robot's. "
                          "Evolve it with frame_w and frame_h matching the sketch (160x120).",
            "CAMERA": "The robot could not get a camera frame. Check the camera ribbon cable "
                      "and the 5 V supply, then reset the robot.",
            "BAD_ARG": "The robot rejected the request. The sketch and this Python package are "
                       "probably from different versions; upload the sketch again.",
            "FLASH": "The robot could not write to its flash memory.",
        }
        hint = next((h for k, h in hints.items() if k in str(e)), "")
        sys.exit(f"error: {e}. {hint}".rstrip())
    except (ConnectionError, TimeoutError) as e:
        if args.debug:
            raise
        sys.exit(f"error: lost the connection to the robot ({e}). It may have reset: a weak "
                 "5 V supply does that when the motors start. Rerun the command.")
    except KeyboardInterrupt:
        sys.exit("\ninterrupted")


if __name__ == "__main__":
    main()
