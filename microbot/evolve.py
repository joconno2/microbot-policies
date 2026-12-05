"""CMA-ES over the policy genome, checkpointed after every evaluation.

Fitness is maximized. Separable CMA-ES by default, as in the glimpse paper.
A run lives in one directory:

    run.json    spec, settings, per-generation history, best and mean genomes
    state.pkl   optimizer state, for resuming

Both are written to a temp file and renamed, so a crash or a dead battery
mid-run never leaves a half-written file. Run the same command again to resume.
"""

import json
import os
import pickle
import time
from pathlib import Path

import cma
import numpy as np


def _atomic_write(path: Path, data: bytes):
    tmp = path.with_suffix(path.suffix + ".tmp")
    with open(tmp, "wb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def load_run(run_dir):
    """Read run.json. Returns the dict, with genomes as numpy arrays."""
    with open(Path(run_dir) / "run.json") as f:
        run = json.load(f)
    for key in ("best_genome", "mean_genome"):
        if run.get(key) is not None:
            run[key] = np.asarray(run[key], dtype=np.float64)
    return run


def evolve(evaluate, n_params, run_dir, *, generations=80, popsize=24, sigma0=0.5, seed=0,
           x0=None, diagonal=True, pool=None, meta=None, log=print):
    """Evolve a genome.

    evaluate    genome -> fitness, higher is better. Must be picklable if pool is given.
    pool        optional multiprocessing pool; evaluations in a generation run in parallel.
                Leave it None on the real robot, where episodes run one at a time.
    meta        extra fields stored in run.json (spec, task, settings).
    """
    run_dir = Path(run_dir)
    run_dir.mkdir(parents=True, exist_ok=True)
    state_path, json_path = run_dir / "state.pkl", run_dir / "run.json"

    if state_path.exists():
        with open(state_path, "rb") as f:
            st = pickle.load(f)
        if st["n_params"] != n_params or st["popsize"] != popsize:
            raise ValueError(f"{run_dir} holds a run with different settings; use a new directory")
        np.random.set_state(st["np_random"])
        log(f"resuming {run_dir} at generation {st['gen']}, {len(st['fits'])}/{popsize} evaluated")
    else:
        opts = {"popsize": popsize, "seed": seed + 1, "verbose": -9,
                "tolfun": 1e-20, "tolx": 1e-20, "tolflatfitness": 10 ** 9}
        if diagonal:
            opts["CMA_diagonal"] = True
        start = np.zeros(n_params) if x0 is None else np.asarray(x0, dtype=float)
        st = {"es": cma.CMAEvolutionStrategy(start, sigma0, opts), "n_params": n_params,
              "popsize": popsize, "gen": 0, "solutions": None, "fits": [],
              "best_fit": -np.inf, "best_genome": None, "history": [], "elapsed": 0.0,
              "np_random": None}

    es = st["es"]

    def save():
        st["np_random"] = np.random.get_state()
        _atomic_write(state_path, pickle.dumps(st))
        out = dict(meta or {})
        out.update({
            "generations_done": st["gen"], "generations": generations, "popsize": popsize,
            "sigma0": sigma0, "seed": seed, "diagonal": diagonal, "n_params": n_params,
            "evaluations": st["gen"] * popsize + len(st["fits"]),
            "elapsed_seconds": st["elapsed"],
            "best_fitness": None if st["best_genome"] is None else float(st["best_fit"]),
            "best_genome": None if st["best_genome"] is None else [float(v) for v in st["best_genome"]],
            "mean_genome": [float(v) for v in es.mean],
            "history": st["history"],
        })
        _atomic_write(json_path, json.dumps(out, indent=1).encode())

    while st["gen"] < generations:
        t0 = time.time()
        if st["solutions"] is None:
            st["solutions"] = [np.asarray(s) for s in es.ask()]
            st["fits"] = []
            save()

        todo = st["solutions"][len(st["fits"]):]
        if pool is not None:
            st["fits"].extend(float(f) for f in pool.map(evaluate, todo))
        else:
            for genome in todo:
                st["fits"].append(float(evaluate(genome)))
                st["elapsed"] += time.time() - t0
                t0 = time.time()
                save()

        fits = st["fits"]
        es.tell(st["solutions"], [-f for f in fits])   # CMA minimizes
        i = int(np.argmax(fits))
        if fits[i] > st["best_fit"]:
            st["best_fit"], st["best_genome"] = fits[i], np.array(st["solutions"][i])
        st["elapsed"] += time.time() - t0
        st["history"].append({"gen": st["gen"], "best": float(st["best_fit"]),
                              "gen_best": float(fits[i]), "gen_mean": float(np.mean(fits)),
                              "sigma": float(es.sigma), "elapsed_seconds": st["elapsed"]})
        log(f"gen {st['gen']:3d}  best {st['best_fit']:8.4f}  gen_best {fits[i]:8.4f}  "
            f"gen_mean {np.mean(fits):8.4f}  sigma {es.sigma:.3f}  {st['elapsed']:6.0f}s")
        st["gen"] += 1
        st["solutions"], st["fits"] = None, []
        save()

    save()
    return load_run(run_dir)
