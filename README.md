# Start-Kit

## Join the competition

Log in to the [competition website](http://www.leagueofrobotrunners.org/) with a GitHub account, and we will automatically create a private GitHub submission repo for you.
The repo will be the place where you submit codes. In the `My Submission` page, you can click "My Repo" to open your GitHub submission repo page.

## Clone your submission repo

Clone your submission repo to your local machine. The repo contains starter codes to help you prepare your submission.

```
$ git clone git@github.com:your_submission_repo_address
$ cd your_submission_repo
```

## Compile the start-kit

### Dependencies

- [cmake >= 3.16](https://cmake.org/)
- [libboost >= 1.49.0](https://www.boost.org/)
- zlib development library (for gzip result output).
- Python3 >= 3.11 and [pybind11](https://pybind11.readthedocs.io/en/stable/) >=2.10.1 are recommanded for python interface user.

Install dependencies on Ubuntu or Debian Linux:
```shell
sudo apt-get update
sudo apt-get install build-essential libboost-all-dev zlib1g-dev python3-dev python3-pybind11
```

[Homebrew](https://brew.sh/) is recomanded for installing dependencies on Mac OS.

### Compiling

Using `compile.sh`:
```shell
./compile.sh
```

Using cmake: 
```shell
mkdir build
cmake -B build ./ -DCMAKE_BUILD_TYPE=Release
make -C build -j
```

## Run the start kit

Running the start-kit using commands: 
```shell
./build/lifelong --inputFile the_input_file_name -o output_file_location
```

for example:
```shell
./build/lifelong --inputFile ./example_problems/random.domain/random_32_32_20_100.json -o test.json
```

more info on help:
```shell
./build/lifelong --help
```

## Parking models

Select a parking strategy with `--parkingModel N`:

| N | Strategy |
|---|---|
| 1 | Random parking locations |
| 2 | Stay at the current location |
| 3 | Clearance preselection |
| 4 | Parking flow with clearance-preselected destinations |
| 5 | Parking flow over all eligible cells with a clearance penalty |
| 6 | Parking flow with a normalized linear traffic penalty |
| 7 | Task assignment first, then parking flow with combined clearance and traffic penalties |
| 8 | One joint flow assigning tasks and parking goals |

Models 5–8 use `B = beta * (map width + map height) / 3.0`, computed once
during scheduler initialization. Configure `beta` with `--parkingBeta` (default
`0.75`; finite and non-negative). This gives `B=22.5` on warehouseSmall,
`B=32` on random64 and `B=160` on sortationLarge. Logs include both
`beta` and the effective `B`. Explicit `B` arguments remain available in the
C++ parking APIs; omitting `B` uses the initialized map-dependent value.

Model 7 retains the separate `schedule_plan_flow`
task assignment. Model 8 skips it and calls `schedule_plan_flow_joint_task_parking`
directly. The joint objective can trade task travel distance against parking cost
while assigning as many tasks as possible and preserving already-opened tasks.
`--useTraffic` independently controls traffic-aware movement costs.

Sequential parking models 4–7 include the first task-assignment flow's pickup
traffic by default. The task flow still uses delivery-only traffic; after it
solves, positive grid movement-arc flows are added to a temporary parking field
using the outgoing E/S/W/N convention. The second flow uses that field for both
traffic-weighted movement (when `--useTraffic true`) and normalized destination
traffic penalties. The mean positive vertex traffic is recomputed from the
augmented field. Source/sink arcs are excluded, and pickup traffic never persists
into the next scheduling call. Delivery guides contain only opened tasks, while
the first flow assigns unopened pickups, so those contributions are disjoint.

Use `--pickupTraffic false` to recover delivery-only sequential parking, or
`--pickupTraffic true` to enable augmentation explicitly. Model 8's joint flow
and models 1–3 ignore this option. Model 7 defaults to `b_c=2`, `b_t=0.5` and the
map-adaptive B. Compare otherwise identical runs, for example:

```shell
./build/lifelong --inputFile input.json --parkingModel 7 --pickupTraffic false --output baseline.json --gzip
./build/lifelong --inputFile input.json --parkingModel 7 --pickupTraffic true --output pickup.json --gzip
```

`[pickup-traffic]` logs total delivery flow, added pickup flow and the mean
positive vertex traffic before/after augmentation. Flow totals count directed
edge traversals, not agents. `[parking-summary]` reports requested relocation
distances; the final
`[simulation-summary]` reports completed tasks and tasks per simulated step.

Models 5–8 use the normalized additive destination penalty
`B * avg_step_cost * (b_c * F_C + b_t * T / mean_T)`.
`T` is the sum of the four directional background-flow values; `mean_T` is
computed once per parking call over all traversable cells with positive traffic,
including protected task targets. An all-zero field contributes zero traffic cost.
The traffic term is skipped when `b_t=0`; clearance work is skipped when `b_c=0`.
Traffic-weighted movement costs and task-assignment semantics are unchanged.

Models 5–7 all call `schedule_plan_flow_dummy_combined` after task assignment:

| Model | `b_c` | `b_t` |
|---|---:|---:|
| 5 (clearance only) | 2 | 0 |
| 6 (traffic only) | 0 | 0.5 |
| 7 (clearance + traffic) | 2 | 0.5 |
| 8 (joint task + parking) | 2 | 0.5 |

Configure the scheduler's coefficients with `--b_c` (default `2.0`) and `--b_t`
(default `0.5`). Values must be finite and non-negative; zero disables a penalty
term. Model 5 uses only `--b_c` and keeps `b_t=0`; model 6 uses only `--b_t`
and keeps `b_c=0`. Models 7 and 8 use both options. Models 1–4 ignore them.

```shell
./build/lifelong --inputFile instances/empty/empty_300_300.json --parkingModel 7 --b_c 1.25 --b_t 0.8 --output result.json --gzip
```

The C++ scheduler settings are `SharedEnvironment::parking_b_c` and
`parking_b_t`. Solver logs show the effective `b_c` and `b_t`. These options
do not change `B`, traffic-weighted movement costs, or either clearance cache.

Model 8 retains its joint task-and-parking solver and delivery-only traffic input.
The separate model 5/6 functions have been removed. Both remaining penalty APIs
retain their direct-call defaults `b_c=1`, `b_t=0.5`; the scheduler passes its
configured coefficients explicitly.
These coefficients remain independent of `beta` and configurable in the C++ APIs.
Equal-cost assignments may differ after switching to the shared solver.
The former model 9 has been removed; select models 6–8 for traffic-based parking.

Parking-flow models 4–8 print a common `[parking-summary]` line after each
successful call, alongside their existing solver diagnostics. `method` identifies
`preselected`, `clearance`, `traffic`, `combined`, or `joint`; `timestep` identifies
the planning step. The shared fields are:

| Field | Meaning |
|---|---|
| `parking` | Number of agents assigned parking destinations |
| `stay`, `moved` | Destinations equal to / different from the agent's current cell |
| `stay_fraction` | `stay / parking` |
| `relocation_steps` | Sum of parking guide-path edge counts |
| `avg_relocation_steps` | Mean over all parking agents, including those staying |
| `avg_moved_relocation_steps` | Mean over agents assigned a different cell |
| `max_relocation_steps` | Longest parking guide path, measured in edges |

These are planned spatial distances, not executed PIBT movement or waiting time.
Joint-flow statistics exclude task-assigned agents and their paths. Calls with
no parking agents report zero counts and averages; an all-stay call reports a
stay fraction of 1 and zero relocation distances. Models 5–7 share the `[parking-second-flow]` solver diagnostics, including timing,
average movement cost, and active clearance/traffic statistics.
The `w_bar` field is the reference movement-step cost used in that solve's parking
penalty; `avg_step_cost` is retained as an identical alias. Penalty-table headers
also include `w_bar`. For model 8, this is the reference used by the completed
solve, not the updated reference saved for the next call.

Task and parking flows also print `[path-costs]` with `purpose=pickup` or
`purpose=parking`, the method, timestep, path count, `use_traffic`, and `w_bar`:

| Field | Meaning |
|---|---|
| `avg_weighted_path_cost` | Sum of movement-edge costs along the selected paths, divided by the number of paths |
| `avg_unit_path_cost` | Sum of movement steps along those same paths, divided by the number of paths |

The weighted average uses the solver's actual movement costs, including traffic
when `use_traffic=1`; with traffic weighting disabled, both averages coincide.
Costs exclude parking destination penalties and the integer scaling factor of
100. The unit-cost average measures the selected routes; it does not solve a
separate shortest-path problem. Zero-length pickup/parking paths are included,
and an empty group reports zero averages. Pickup statistics cover the assignments
made by this flow, excluding previously opened delivery tasks. Joint model 8
reports pickup and parking groups separately, using the reference `w_bar` that
was available before its solve. In sequential parking, the reference comes from
the pickup flow, so it need not equal the parking group's cost-per-step ratio.

Models 5–8 also print a `[parking-penalty-table]` grid at the first parking
calculation and at steps 100, 200, 300, etc. If a commit window or timeout skips
a boundary, the first parking calculation after it prints the current table,
labelled with its actual timestep. Calls with no parking demand skip the table.
Rows/columns follow the map's row-major layout; `#` marks obstacles and `P`
marks protected task destinations excluded from parking. Numeric values are
the calculated destination penalties before the existing scale-by-100 rounding,
including B, the average movement-cost reference, and any active clearance and
traffic terms. The header records these parameters, and
`[parking-penalty-table-end]` marks the end of the grid. Models 1–4 do not use
these destination penalties.

Clearance preprocessing stores one shared table of `(double clearance, int tie-breaker)`.
Models 3–5, 7 and 8 build it during initialization, before timestep 0, so its
construction counts toward preprocessing rather than the online planning budget.
Choose the base clearance method with `--iterativeClearance`.

| Option | Base clearance | Cache beside the map |
| --- | --- | --- |
| `--iterativeClearance false` (default) | Chebyshev distance to the nearest wall on the original map | `<map>.clearance.json` |
| `--iterativeClearance true` or `--iterativeClearance` | Select the cell with the greatest clearance, record its score and treat it as a wall for the remaining cells. Repeat until every traversable cell has a score. | `<map>.iterative.clearance.json` |

Iterative selection breaks ties by fewer nearest walls, then lower cell ID.
Virtual walls only affect preprocessing. Both methods smooth the completed
table once on the original map. The scheduler uses decay 0.25 and a
minimum weight of 0.01, which includes Chebyshev rings 1–3. Smoothed scores have
zero tie-breakers. Models 3–5 sort the final table, models 7 and 8 use it
directly, and models 1, 2 and 6 skip clearance preprocessing.

Base clearance treats outside-map cells as walls by default. A traversable edge
cell has base clearance 1. Interior cells use the smaller of the nearest obstacle
distance and the distance to an outside wall. The base obstacle-count
tie-breaker also counts outside walls. Use
`--boundaryAwareClearance false` to ignore outside walls, or explicitly
enable it with `--boundaryAwareClearance true`. The C++ setting is
`SharedEnvironment::boundary_aware_clearance`, configured before initialization.
Neighbourhood smoothing only averages in-map traversable cells,
so a final smoothed edge score can exceed 1.

Here `<map>` includes the file extension, for example `sortation_small.map`.
Each run loads or builds only the selected table. Models share the cache
regardless of agent count, tasks or commit window. Version 4 checks the method,
map fingerprint, dimensions, boundary setting and neighbourhood settings.
Changing the boundary setting rebuilds the selected method's cache in place.
Missing, invalid or stale caches are recomputed and replaced. Cache writes are atomic and
write failures leave the computed table available for the current run.
Maps without `SharedEnvironment::map_path`
use in-memory preprocessing only.

For unsmoothed clearance in either mode, set `kUseNeighbourhoodClearance`
to `false` in `default_planner/scheduler.cpp` and rebuild. This setting, along with
`kNeighbourhoodDecay` and `kNeighbourhoodMinWeight`, automatically invalidates
incompatible caches. Bump `kClearanceCacheVersion` after changing the underlying
algorithm, or delete the cache file to force recomputation.

Parking flows in models 5–8 scale costs by 100 before integer optimization,
rounding parking penalties to the nearest 0.01 cost unit (at most 0.005
rounding error per parking assignment). Movement costs use the same scale.
Near-tied assignments can differ from the previous scale of 1000. Invalid
or oversized parking costs are rejected rather than clamped.

```shell
./build/lifelong --inputFile input.json --parkingModel 8 --commitWindow 5
```

## Multi-step commits

Result files use compact JSON (no indentation or formatting whitespace) at all
output detail levels. Enable lossless gzip compression with `--gzip`:

```shell
./build/lifelong --inputFile input.json --output results.json --gzip
```

This writes `results.json.gz` directly. An output filename already ending in
`.gz` is used as-is. Without `--gzip`, output remains plain compact JSON.
Compression also applies to the existing Ctrl+C save path. Building requires
the zlib development library, detected by CMake.

The result JSON includes `parking`, an ordered array of change points:

```json
{"simulationSteps":40,"parking":[{"t":0,"agents":[1,3]},{"t":20,"agents":[3]},{"t":35,"agents":[]}]}
```

Each entry lists the zero-based agent IDs without a task at the start of step
`t -> t+1`, after accepting any new schedule. It applies until the next change,
or until `simulationSteps` for the final entry. In the example, agents 1 and 3
are unassigned for steps 0–19, only agent 3 for steps 20–34, and all agents have
tasks for steps 35–39. The list describes assignment status, not whether agents
are moving. The first executed step always records an entry, including when
its agent list is empty; unchanged steps are omitted. Changes during committed
actions and timeout waits are both captured. `simulationSteps` is the actual
number of executed steps (not task-cost makespan), available at all detail levels.
A zero-step run produces `"simulationSteps":0,"parking":[]`.

Readers of the former per-step parking array must now select the last entry
whose `t` is no greater than the requested step. Gzip readers must decompress
before parsing JSON, for example with Python's `gzip.open(path, "rt")`.

Use `--commitWindow W` (or `-w W`) to schedule and plan once per W simulated
steps. `--planTimeLimit T` remains the budget **per step**, in milliseconds;
each planning call receives a total budget of `W * T`. Both options must be
positive, and their product must fit in a C++ `int`.

```shell
./build/lifelong --inputFile input.json --commitWindow 5 --planTimeLimit 100
```

`Entry::compute` returns `std::vector<std::vector<Action>>`, indexed as
`plan[step][agent]`, and one task assignment for the window. To implement a
native multi-step planner, override:

```cpp
void plan(int time_limit, std::vector<std::vector<Action>>& commits) override;
```

The requested length is `env->commit_window`. `MAPFPlanner.cpp` forwards the
remaining time budget to `DefaultPlanner::plan` in `default_planner/planner.cpp`.
That function optimizes guide paths once, then runs W joint PIBT steps using
predicted positions and per-agent errand indices. It resets move reservations
each step and refreshes guides when goals change, using goal distances if the
refresh budget is exhausted. The shared simulation states and tasks are never
advanced during planning. The scheduler runs once per window.

The single-step `plan(int, std::vector<Action>&)` interface remains available
for explicit single-step calls. Custom committed planners should implement the
batch overload above; overriding only the single-step overload does not replace
the committed planner.

The simulator executes up to W returned steps in order, fills a short or empty
batch with ordinary waits, and ignores steps beyond W. Every step validates
joint moves and advances tasks. An invalid move becomes an all-agent wait and
the rest of that batch is replaced with waits because its predicted starting
states are no longer valid. Task assignments are accepted once per window;
new-task and free-agent notifications accumulate until the next planning call.

Planning runs synchronously. After executing the window, the simulator appends
`ceil(max(0, elapsed_ms - W*T - 5) / T)` all-agent timeout waits. A hard-coded
5 ms tolerance applies once per planning call, regardless of W; the budget
passed to the planner remains W*T. For example, W=3 and T=100 allow up to
305 ms without a timeout; a 350 ms call adds one timeout wait after the commits.
Timeout waits also advance task errands. Execution always stops at
`simulationTime`, including within a batch or its timeout waits.
`numEntryTimeouts` counts timeout waits actually executed; `plannerTimes` has
one elapsed time in seconds per planning call. Timeout waits appear as `T` in
the output paths, ordinary waits as `W`.

Because planning is synchronous, timeout accounting happens after a planner
returns; it cannot interrupt a planner that never returns. Preprocessing keeps
its existing separate timeout enforcement.

The default path planner prints one `[path-planner]` summary per commit, labelled
with its starting `timestep`, `commit_steps`, and agent count. Counters reset for
each call and include guide refreshes after goal changes within the window:

| Field | Meaning |
|---|---|
| `guides_needed` | Unique agents needing a missing or changed-goal guide |
| `guide_requests` | Total required refresh requests across the window; an agent can request more than once |
| `guides_imported` | Requests served by importing the scheduler's guide path |
| `guides_computed` | Requests served by a new path search, excluding Frank–Wolfe replans |
| `guide_requests_deferred` | Requests left unserved when the refresh budget expired |
| `fw_iterations` | Frank–Wolfe loop iterations: individual agent visits, including skipped visits, not full sweeps |
| `fw_replans` | Frank–Wolfe visits that actually recomputed a guide |
| `guide_refresh_ms` | Goal/heuristic preparation, stale-guide removal, imports, required path searches and distance-table updates |
| `fw_ms` | Frank–Wolfe time, including its metric preparation, ordering and path replans |
| `guide_ms` | `guide_refresh_ms + fw_ms`, accumulated across the commit |
| `planner_ms` | Total path-planner call time through the completed PIBT rollout, before printing this summary |

`guide_requests = guides_imported + guides_computed + guide_requests_deferred`.
A deferred request may be counted again at a later step if its guide is still
missing. Guides already valid for the current goal do not count as required
refreshes, but Frank–Wolfe can still optimize them. These times exclude the task
scheduler's earlier flow solve. Frank–Wolfe runs once at the start of each commit;
its iteration count depends on the remaining time budget.

Build and run the C++ regression tests with:

```shell
cmake -S . -B build -DBUILD_TESTING=ON -DPYTHON=OFF
cmake --build build -j
ctest --test-dir build --output-on-failure
```

For experiment sweeps, give each domain its own commit window in `run_exp.py`:

```shell
python3 run_exp.py --domains warehouseSmallMix:5 random:2 --skipLess
```

Every instance in a domain uses that domain's window. Bare domain names default
to window 1, and omitting `--domains` runs `warehouseSmallMix:1`. Conflicting
windows for the same domain are rejected. Output filenames include `_w5`,
`_w2`, etc. so different windows remain distinguishable.

Supported domains are `empty`, `random`, `room`, `warehouseSmallES`,
`warehouseSmallSE`, `warehouseSmallMix`,
`warehouseLarge`, `sortationLarge`, `sortation_small`, `sortation_smallmedium`,
and `sortation_medium`. Domain names match folders under `instances`;
`sortation_smallmedium` also recognizes its current `sortation_medium_...json`
filenames. `--skipLess` supports domain names containing underscores.

For a partial sweep, edit the script's list of `(agents, task-reveal count)` pairs:

```python
AGENT_TASK_PAIRS = [(300, 100), (500, 200)]
```

This selects only matching instances in each requested domain, for example
`WS_100_300.json` and `WS_200_500.json`. Explicit pairs override `--skipLess`;
the default empty list runs all instances subject to that flag. Duplicate pairs
run only once, and unavailable pairs are skipped. If no selected domain has any
matching instance, the script reports an error before launching simulations.

```shell
python3 run_exp.py --domains warehouseSmallES:5 warehouseSmallSE:5 warehouseSmallMix:5
```

The sweep script always enables `--gzip` and stores results as `.json.gz`;
logs and cout remain plain text. For example:

```shell
python3 run_exp.py --domains room:2 sortation_small:3 sortation_smallmedium:5 sortation_medium:5 --skipLess
```

Select parking models inside `run_exp.py`, alongside the other sweep settings:

```python
PARKING_MODELS = [5, 6, 7, 8]
```

Sweep coefficients with two independent lists in the script:

```python
B_C_VALUES = [1.0, 2.0]
B_T_VALUES = [0.0, 0.5, 1.0]
```

This runs all six coefficient combinations for each instance and other setting
combination. Both lists default to `[]`; an empty list omits its CLI option and
uses the executable's default. One list can be empty while the other is swept.
Duplicate numeric values run once, and invalid or negative values are rejected
before simulations start. Explicit values add filename tags such as
`_bc2.0_bt0.5` to results and logs. Model 5 still disables the traffic term,
model 6 disables clearance, and models 1–4 ignore these coefficients.

To compare both clearance methods in `run_exp.py`, set
`PARKING_MODELS = [7]` and `ITERATIVE_CLEARANCE_VALUES = [False, True]`.
Results and logs use `_iter0` for static and `_iter1` for iterative.
Use `[True]` for iterative alone. The default `[]` omits the flag and keeps
existing filenames. Models 1, 2 and 6 skip clearance in both modes.

```shell
python3 run_exp.py --domains empty:3 warehouseSmallMix:5
```

Use model numbers 1–8. The default `PARKING_MODELS = []` leaves
`--parkingModel` out of the simulator command, so its
default applies. Explicit models add `_pm5`, `_pm7`, etc. to output filenames.

## Windows users
If you are a Windows user, the most straightforward method to utilize our start-kits is by employing the WSL (Windows Subsystem for Linux) subsystem. Follow these steps:
1. Install WSL, please refer to [https://learn.microsoft.com/en-us/windows/wsl/install](https://learn.microsoft.com/en-us/windows/wsl/install)
2. Open a shell in WSL and execute the following commands to install the necessary tools (CMake, GCC, Boost, pip, Pybind11):
```shell
sudo apt-get update
sudo apt-get install cmake g++ libboost-all-dev python3-dev python3-pip
pip install pybind11-global numpy
```
3. Employ the commands provided above to compile the start-kit.

While it's technically possible to use our start-kit with Cygwin, Mingw, and MSVC, doing so would be more complex compared to using WSL. You would likely need to configure the environment yourself.

If you are a docker user, another choice is to develop and test your python implementation under a docker environment. You can the re-create the evaluation environment locally on your machine. For more details, check out the [Test in Docker](./Prepare_Your_Submission.md#test-in-docker) section.

## Upgrade Your Start-Kit

If your private start-kit copy repo was created before a start-kit upgrade, you could run the script `./upgrade_start_kit.sh` to upgrade your start-kit to the latest version.

You can check `version.txt` to know the current version of your start-kit.

The `upgrade_start_kit.sh` will check which file is marked as an upgrade needed and pull those files from the start-kit. It will pull and stage the files, but not commit them. This allows you to review the changes before committing them. 

For files stated as unmodifiable in [Parepare_Your_Planner.md](./Prepare_Your_Submission.md), you always commit their changes.

⚠️ But please be aware that, the start-kit v2.1.0 introduces requested API changes on `task_pool`. This requires minor revision to your implementation to adapt to the new API.  
This change also impacts the implementation of function `update_goal_locations` in `src/Entry.cpp`, therefore, the upgrade script will pull the new version of `src/Entry.cpp` and may overwrite your changes. You could compare the difference using `git diff` and decide whether to revert some modifications or partially accept changes on this file. 

The upgrade script will not touch most of the participants' implementation file.
How every the example implementation in `python/pyMAPFPlanner.py`,`python/pyTaskScheduler.py`, `inc/MAPFPlanner.h`, `inc/TaskScheduler.h`, `src/MAPFPlanner.cpp`, `src/TaskScheduler.cpp`, `default_planner/planner.cpp` and `default_planner/scheduler.cpp` are updated with with new API and additional documentaion. You may want to view changes on these files. 

## Input output description

Please refer to the [Input_Output_Format.md](./Input_Output_Format.md).

## Prepare Your Planner

Please refer to the [Prepare_Your_Submission.md](./Prepare_Your_Submission.md).

## Debug and Visualise Your Planner
We provide a visualisation tool written in Python: [https://github.com/MAPF-Competition/PlanViz](https://github.com/MAPF-Competition/PlanViz).
It is able to visualise the output of the start-kit program and help participants debug the implementations. 

Please refer to the project website for more information. Also the document [Debug_and_Visualise_Your_Planner](./Debug_and_Visualise_Your_Planner.md) which provides helpful hints for interpreting and diagnosing planner output.

## Submission Instruction

Please refer to the [Submission_Instruction.md](./Submission_Instruction.md).



