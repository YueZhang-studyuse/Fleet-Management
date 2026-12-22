#!/usr/bin/env python3
"""Run simulation sweeps sequentially from the repository root.

Examples:
    python3 run_exp.py
        Run warehouseSmallMix with commit window 1 and the settings below.

    python3 run_exp.py --domains empty:3
        Run instances/empty/ with commitWindow=3: schedule and plan once,
        then execute three simulation steps before replanning.

    python3 run_exp.py --domains empty:3 random:2 warehouseSmallMix:5 --skipLess
        Run three domains with their own commit windows, keeping only
        instances whose team size is greater than the task-reveal count.

    python3 run_exp.py --domains room:2 sortation_small:3 sortation_smallmedium:5 sortation_medium:5
        Run the additional domains, each with its own commit window.

    python3 run_exp.py --domains warehouseSmallES:5 warehouseSmallSE:5 warehouseSmallMix:5
        Run all three small-warehouse domains with commit window 5.

Command-line options:
    --domains DOMAIN[:WINDOW] [DOMAIN[:WINDOW] ...]
        Domains: empty, random, room, warehouseSmallES, warehouseSmallSE,
                 warehouseSmallMix, warehouseLarge,
                 sortationLarge, sortation_small, sortation_smallmedium,
                 sortation_medium.
        WINDOW is a positive commit window, not a parking-model number.
        A bare name such as empty uses window 1. Default: warehouseSmallMix:1.
    --skipLess
        Skip instances with team size <= task-reveal count when
        AGENT_TASK_PAIRS is empty. Explicit pairs override this option.
    -h, --help
        Show command-line help without running experiments.

Edit these settings inside this script:
    AGENT_TASK_PAIRS = []        Run all instances, filtered by --skipLess if set.
    AGENT_TASK_PAIRS = [(300, 100), (500, 200)]
                                Run only these (agents, task-reveal count) pairs
                                in each selected domain, overriding --skipLess.
                                These match WS_100_300.json and WS_200_500.json
                                in the small-warehouse domains. Missing pairs
                                are skipped; duplicate pairs run only once.
    PARKING_MODELS = []          Use the executable's default parking model.
    PARKING_MODELS = [7]         Run sequential additive clearance/traffic parking.
    PARKING_MODELS = [5, 6, 7, 8] Sweep clearance-only, normalized traffic-only,
                                  sequential additive, and joint additive parking.
    ITERATIVE_CLEARANCE_VALUES = []  Use the executable's default (static).
    ITERATIVE_CLEARANCE_VALUES = [True]  Enable virtual placements before smoothing.
    ITERATIVE_CLEARANCE_VALUES = [False, True]  Compare static and iterative clearance
                                with parking models 3, 4, 5, 7 or 8.
    B_C_VALUES = []              Omit --b_c; use the executable's default (currently 2.0).
    B_T_VALUES = []              Omit --b_t; use the executable's default (currently 0.5).
    B_C_VALUES = [1.0, 2.0]      Sweep clearance penalty coefficients.
    B_T_VALUES = [0.0, 0.5, 1.0] Sweep traffic penalty coefficients.
                                These examples produce 2 * 3 = 6 combinations.
                                Values must be finite and non-negative; duplicates
                                run once. Model 5 keeps b_t=0, model 6 keeps b_c=0,
                                and models 1-4 ignore these coefficients.
    SCHEDULE_MODELS              Scheduler-model values passed to --scheduleModel.
    USE_TRAFFIC_VALUES          [True], [False], or [False, True]; controls
                                traffic-aware scheduling movement costs.
    SIMULATION_TIME             Number of simulation steps per run.
    PLAN_TIME_LIMIT             Budget per step in ms; each planning call gets
                                commitWindow * PLAN_TIME_LIMIT milliseconds.
    PREPROCESS_TIME_LIMIT       Initialization budget in milliseconds.
    OUTPUT_SCREEN              Result detail level: 1 full, 2 omit schedules,
                                errors, events/tasks, 3 also omit starts/paths.
                                Timing and parking summaries remain included.
    EXPERIMENT_NAME             Subfolder identifying this experiment batch.
    CONTINUE_ON_ERROR           Whether to continue after a failed simulation.

Each instance runs every combination of the scheduler, parking, clearance, traffic, and
coefficient settings. Each empty coefficient list contributes one default case
and omits that CLI option. An empty PARKING_MODELS list runs once per other combination and
omits --parkingModel, allowing the executable's default to apply.
Results go to outputs/<domain>_sweep/<EXPERIMENT_NAME>/{json,logs,cout}/.
Filenames include the commit window and, when selected explicitly, parking model.
Explicit coefficients add tags such as _bc2.0_bt0.5 to all output filenames.
Explicit clearance choices add _iter0 (static) or _iter1 (iterative).
Every run enables --gzip and writes compact JSON to a .json.gz file; logs and
cout remain plain text. Read results with gzip.open(path, "rt") and json.load().
"""

import argparse
import itertools
import math
import subprocess
import sys
from pathlib import Path


# Basic paths
EXE_PATH = Path("./build/lifelong")
INSTANCES_ROOT = Path("./instances")
OUTPUT_ROOT = Path("./outputs")
DOMAIN_PREFIXES = {
    "warehouseSmallES": ("WS",),
    "warehouseSmallSE": ("WS",),
    "warehouseSmallMix": ("WS",),
    "warehouseLarge": ("WL", "warehouseLarge"),
    "sortationLarge": ("SL", "sortationLarge"),
    "random": ("R", "random"),
    "empty": ("empty",),
    "room": ("room",),
    "sortation_small": ("sortation_small",),
    # Current smallmedium instances retain the sortation_medium filename prefix.
    "sortation_smallmedium": ("sortation_medium", "sortation_smallmedium"),
    "sortation_medium": ("sortation_medium",),
}

# Name this run to keep outputs from different sweeps separated.
EXPERIMENT_NAME = "ws_small_exp_01"

# Common runtime options
SIMULATION_TIME = 1000
PLAN_TIME_LIMIT = 1000
PREPROCESS_TIME_LIMIT = 30000
OUTPUT_SCREEN = 1

# Sweep options from src/driver.cpp
SCHEDULE_MODELS = [1]          # -m / --scheduleModel
PARKING_MODELS = []            # --parkingModel; empty uses the executable's default
ITERATIVE_CLEARANCE_VALUES = []  # --iterativeClearance, e.g. [False, True]
USE_TRAFFIC_VALUES = [True]   # -u / --useTraffic
B_C_VALUES = []              # --b_c; empty uses the executable's default
B_T_VALUES = []              # --b_t; empty uses the executable's default

# Optional subset, shared by all selected domains: (agents, task-reveal count).
# Example: [(300, 100), (500, 200)]. Explicit pairs override --skipLess.
# Empty means all discovered instances, subject to --skipLess.
AGENT_TASK_PAIRS = []

# Set True if you want to keep running after a failed command.
CONTINUE_ON_ERROR = False


def tf(value: bool) -> str:
    return "true" if value else "false"


def parse_domain(value: str) -> tuple[str, int]:
    domain, separator, window_text = value.partition(":")
    if domain not in DOMAIN_PREFIXES:
        raise argparse.ArgumentTypeError(
            f"Unknown domain '{domain}'; choose from {', '.join(DOMAIN_PREFIXES)}."
        )
    try:
        window = int(window_text) if separator else 1
    except ValueError:
        raise argparse.ArgumentTypeError(
            f"Invalid commit window in '{value}'; use DOMAIN:POSITIVE_INTEGER."
        ) from None
    if window <= 0 or window > 2_147_483_647 // PLAN_TIME_LIMIT:
        raise argparse.ArgumentTypeError(
            "Commit window must be positive and window * PLAN_TIME_LIMIT must fit in a C++ int."
        )
    return domain, window


def main() -> int:
    parser = argparse.ArgumentParser(description="Run sweeps for selected domains.")
    parser.add_argument(
        "--domains",
        nargs="+",
        type=parse_domain,
        metavar="DOMAIN[:WINDOW]",
        default=[("warehouseSmallMix", 1)],
        help=(
            "Domains with individual commit windows, e.g. warehouseSmallMix:5 random:2. "
            "Bare names use window 1 (default: warehouseSmallMix:1). "
            f"Domains: {', '.join(DOMAIN_PREFIXES)}."
        ),
    )
    parser.add_argument(
        "--skipLess",
        action="store_true",
        help="Skip cases where team size <= task reveal unless AGENT_TASK_PAIRS is set.",
    )
    args = parser.parse_args()
    domain_windows = {}
    for domain, window in args.domains:
        if domain in domain_windows and domain_windows[domain] != window:
            parser.error(f"Domain '{domain}' has conflicting commit windows; specify one per domain.")
        domain_windows[domain] = window
    domains = list(domain_windows)
    parking_models = list(dict.fromkeys(PARKING_MODELS)) or [None]
    if any(type(value) is not bool for value in ITERATIVE_CLEARANCE_VALUES):
        parser.error("ITERATIVE_CLEARANCE_VALUES must contain only False or True.")
    iterative_values = list(dict.fromkeys(ITERATIVE_CLEARANCE_VALUES)) or [None]
    coefficient_sweeps = []
    for name, values in (("B_C_VALUES", B_C_VALUES), ("B_T_VALUES", B_T_VALUES)):
        normalized = []
        for value in values:
            if type(value) not in (int, float):
                parser.error(f"{name} must contain finite, non-negative numbers.")
            try:
                value = float(value)
            except OverflowError:
                parser.error(f"{name} must contain finite, non-negative numbers.")
            if not math.isfinite(value) or value < 0:
                parser.error(f"{name} must contain finite, non-negative numbers.")
            normalized.append(0.0 if value == 0 else value)
        coefficient_sweeps.append(list(dict.fromkeys(normalized)) or [None])
    b_c_values, b_t_values = coefficient_sweeps
    selected_pairs = set()
    for pair in AGENT_TASK_PAIRS:
        if (not isinstance(pair, (tuple, list)) or len(pair) != 2 or
                any(type(value) is not int or value <= 0 for value in pair)):
            parser.error("AGENT_TASK_PAIRS must contain (agents, task-reveal count) pairs of positive integers.")
        selected_pairs.add(tuple(pair))

    if not EXE_PATH.exists():
        print(f"Executable not found: {EXE_PATH}", file=sys.stderr)
        return 2

    instances_by_domain = {}
    for domain in domains:
        instances_dir = INSTANCES_ROOT / domain
        patterns = [f"{prefix}_*_*.json" for prefix in DOMAIN_PREFIXES[domain]]
        if not instances_dir.is_dir():
            print(f"Instances directory not found: {instances_dir}", file=sys.stderr)
            return 2
        instance_files = sorted({
            path for pattern in patterns for path in instances_dir.glob(pattern)
        })
        if not instance_files:
            print(
                f"No instance files matching {patterns} under {instances_dir}",
                file=sys.stderr,
            )
            return 2
        instances_by_domain[domain] = instance_files

    combos = list(
        itertools.product(
            SCHEDULE_MODELS,
            parking_models,
            USE_TRAFFIC_VALUES,
            b_c_values,
            b_t_values,
            iterative_values,
        )
    )

    jobs = []
    matched_pairs = set()
    for domain, instance_files in instances_by_domain.items():
        for instance in instance_files:
            # Instance name is <domain>_<taskReveal>_<teamSize>.
            parts = instance.stem.rsplit("_", 2)
            if selected_pairs or args.skipLess:
                if len(parts) != 3 or not parts[1].isdigit() or not parts[2].isdigit():
                    print(f"Cannot read task/agent counts from instance name: {instance}", file=sys.stderr)
                    return 2
                reveal, team_size = int(parts[1]), int(parts[2])
                if selected_pairs:
                    if (team_size, reveal) not in selected_pairs:
                        continue
                    matched_pairs.add((team_size, reveal))
                elif team_size <= reveal:
                    print(f"Skipping {instance.name}: team size {team_size} <= task reveal {reveal}")
                    continue
            jobs.append((domain, instance))

    missing_pairs = selected_pairs - matched_pairs
    if missing_pairs:
        print(f"Pairs not found in any selected domain (agents, tasks): {sorted(missing_pairs)}", file=sys.stderr)
    if selected_pairs and not jobs:
        print("No instances match AGENT_TASK_PAIRS; no experiments were run.", file=sys.stderr)
        return 2

    total_runs = len(jobs) * len(combos)
    failures = 0
    run_idx = 0

    print(f"Experiment: {EXPERIMENT_NAME}")
    print("Result format: gzip-compressed JSON (.json.gz)")
    print("Domains: " + ", ".join(
        f"{domain} (commitWindow={window})" for domain, window in domain_windows.items()
    ))
    print("Parking models: " + ", ".join(
        str(model) if model is not None else "executable default" for model in parking_models
    ))
    for name, values in (("b_c", b_c_values), ("b_t", b_t_values),
                         ("iterativeClearance", iterative_values)):
        print(f"{name} values: " + ", ".join(
            str(value) if value is not None else "executable default" for value in values
        ))
    if selected_pairs:
        print(f"Selected (agents, task-reveal count) pairs: {sorted(selected_pairs)} (--skipLess ignored)")
    for domain in domains:
        print(f"Run folder: {OUTPUT_ROOT / f'{domain}_sweep' / EXPERIMENT_NAME}")
    print(f"Instance jobs: {len(jobs)}")
    print(f"Option combinations: {len(combos)}")
    print(f"Total runs: {total_runs}")

    # Sequential execution in the main thread: one command at a time.
    for domain, instance in jobs:
        window = domain_windows[domain]
        run_root = OUTPUT_ROOT / f"{domain}_sweep" / EXPERIMENT_NAME
        json_dir = run_root / "json"
        log_dir = run_root / "logs"
        cout_dir = run_root / "cout"
        for directory in (json_dir, log_dir, cout_dir):
            directory.mkdir(parents=True, exist_ok=True)
        for model, parking_model, use_traffic, b_c, b_t, iterative in combos:
            run_idx += 1
            parking_tag = f"_pm{parking_model}" if parking_model is not None else ""
            coefficient_tag = (f"_bc{b_c}" if b_c is not None else "") + (
                f"_bt{b_t}" if b_t is not None else ""
            )
            clearance_tag = f"_iter{int(iterative)}" if iterative is not None else ""
            run_tag = (
                f"{instance.stem}_m{model}{parking_tag}_w{window}_u{int(use_traffic)}"
                f"{coefficient_tag}{clearance_tag}"
            )
            out_file = json_dir / f"{run_tag}.json.gz"
            log_file = log_dir / f"{run_tag}.log"
            cout_file = cout_dir / f"{run_tag}.txt"

            cmd = [
                str(EXE_PATH),
                "--inputFile",
                str(instance),
                "-o",
                str(out_file),
                "--gzip",
                "-s",
                str(SIMULATION_TIME),
                "-t",
                str(PLAN_TIME_LIMIT),
                "-p",
                str(PREPROCESS_TIME_LIMIT),
                "-c",
                str(OUTPUT_SCREEN),
                "-l",
                str(log_file),
                "-m",
                str(model),
                "-w",
                str(window),
                "-u",
                tf(use_traffic),
            ]
            if parking_model is not None:
                cmd.extend(["--parkingModel", str(parking_model)])
            if b_c is not None:
                cmd.extend(["--b_c", str(b_c)])
            if b_t is not None:
                cmd.extend(["--b_t", str(b_t)])
            if iterative is not None:
                cmd.extend(["--iterativeClearance", tf(iterative)])

            print(
                f"[{run_idx}/{total_runs}] {instance.name} "
                f"m={model} parking={parking_model if parking_model is not None else 'default'} "
                f"w={window} u={int(use_traffic)} "
                f"b_c={b_c if b_c is not None else 'default'} "
                f"b_t={b_t if b_t is not None else 'default'} "
                f"iterativeClearance={iterative if iterative is not None else 'default'}"
            )
            with cout_file.open("w", encoding="utf-8") as fout:
                result = subprocess.run(
                    cmd,
                    stdout=fout,
                    stderr=subprocess.STDOUT,
                    text=True,
                )

            if result.returncode != 0:
                failures += 1
                print(f"  FAILED with exit code {result.returncode}", file=sys.stderr)
                print(f"  cout: {cout_file}", file=sys.stderr)
                print(f"  log:  {log_file}", file=sys.stderr)
                if not CONTINUE_ON_ERROR:
                    print("Stopping on first failure.", file=sys.stderr)
                    return 1

    if failures > 0:
        print(f"Completed with {failures} failures.", file=sys.stderr)
        return 1

    print("All runs completed successfully.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
