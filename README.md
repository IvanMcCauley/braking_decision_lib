# Braking_decision_lib

![C++17](https://img.shields.io/badge/C++-17-blue.svg)
![CMake](https://img.shields.io/badge/CMake-≥3.16-brightgreen.svg)
![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)
![Platform](https://img.shields.io/badge/platform-Ubuntu%20%7C%20WSL2-lightgrey.svg)


A small, production-shaped **C++17** library + CLI for basic **longitudinal safety** checks.
It computes **reaction distance**, **brake distance**, and a simple **“brake now?”** decision with a configurable policy margin.

> Built during an ADAS/Autonomy upskilling sprint with a focus on clean C++, clear units/contracts, and small, testable tools.

---

## Project Context

This repo is **Stage 1** of a project during my [ADAS Learning Sprint](https://github.com/IvanMcCauley/Adas_Learning_Sprint):

1. **Braking decision library (C++17) (this repo)** - standalone math + unit tests  
2. **[ROS 2 integration](https://github.com/IvanMcCauley/ros2_brake_decider/edit/main/README.md)** - parameterized node with pub/sub  
3. **[1D longitudinal simulation](https://github.com/IvanMcCauley/ros2_brake_validation_sim)** - validate decisions in a simulation

---

## Why this exists

Most autonomy demos show *perception*. This repo demos the **glue** needed between perception and actuation:
- a **clean C++ API** for stopping‐distance logic,
- a **CLI** you can script or demo,
- **tests/fixtures** and **input validation**,
- an **optional** micro-benchmark to sanity-check cost.

It’s intentionally small and grounded in physics you can verify.

---

## Equations (SI)

- **Reaction distance (m):** $d_r = v \cdot t_r$
- **Brake distance (m, constant decel):** $d_b = \dfrac{v^2}{2a}$, $a > 0$
- **Decision with margin $m$:** brake if $\,(d_r + d_b)(1+m) \ge D_{\mathrm{obs}}$.

**Equivalent form used elsewhere in this project: brake if $d_r + d_b \ge D_{\mathrm{obs}}(1-m)$; both are consistent if $m$ is a fraction.**


| Symbol            | Meaning                     | Unit  |
|------------------|-----------------------------|-------|
| $v$              | speed                       | m/s   |
| $t_r$            | reaction time               | s     |
| $a$              | deceleration magnitude      | m/s²  |
| $D_{\mathrm{obs}}$ | distance to obstacle        | m     |
| $m$              | safety margin (fraction)    | -     |
| $d_r$            | reaction distance           | m     |
| $d_b$            | brake distance              | m     |


---

## Features

- **C++17 library API** (headers + sources)
- **CLI** with interactive mode, `--margin` policy knob, and `--csv` batch mode
- **Input contracts** (asserts in Debug) + **runtime validation/clamping** in the CLI
- Tiny **assert-based tests** + CSV **fixtures** and a shell test
- Simple **micro-benchmark** (optional) (ns/iter) using `<chrono>`
- CMake **install rules** (headers, static lib, CLI)

---

## Project layout
```
├── include/
│ └── braking/
│ └── braking.hpp # declarations (free fns + class)
├── src/
│ └── braking.cpp # definitions + input asserts
├── app/
│ └── brake_cli.cpp # interactive CLI (supports --margin, --csv)
├── tests/
│ ├── fixtures/
│ │ ├── data_ok.csv
│ │ └── expected.csv
│ ├── csv_tests.sh # fixture-based CSV test (diff)
│ └── test_braking.cpp # tiny assert-based tests
├── bench/
│ └── bench_braking.cpp # micro-benchmark (ns/iter)
├── CMakeLists.txt
├── LICENSE
└── README.md
```

---

## Quick start

**Requirements:** CMake ≥ 3.16, a C++17 compiler (tested with g++ 11.x on Ubuntu/WSL2).
```bash
mkdir -p build && cd build
cmake -DCMAKE_BUILD_TYPE=Release -DBRK_STRICT=ON ..   # BRK_STRICT=ON makes warnings → errors (optional)
make -j
```
#### Install locally (optional):
```bash
make install                           # default prefix
# or choose a local prefix:
cmake -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=../_install ..
make -j && make install
# installed files:
#   _install/bin/brake_cli
#   _install/lib/libbraking.a
#   _install/include/braking/...
```

#### One-liner (no CMake, for quick experiments):
```bash
g++ -std=c++17 -O3 -DNDEBUG -Wall -Wextra src/braking.cpp app/brake_cli.cpp -Iinclude -o brake_cli
```

--- 

## CLI usage
#### Interactive (default margin = 0.10):
```bash
./brake_cli
```
#### Custom margin (e.g., 20%):
```bash
./brake_cli --margin 0.20
```
#### CSV mode - read speed,reaction_time,decel,obstacle_distance, write decisions:
```bash
./brake_cli --csv ./tests/fixtures/data_ok.csv
./brake_cli --csv ./tests/fixtures/data_ok.csv --margin 0.15
```
#### Input CSV example (first non-comment line is treated as header):
```csv
# speed,reaction_time,decel,obstacle_distance
speed,reaction_time,decel,obstacle_distance
20,1.5,8,60
25,1.0,5,70
15,2.0,6,30
```

#### Output:
```csv
speed,reaction_time,decel,obstacle_distance,decision
20,1.5,8,60,BRAKE
25,1,5,70,BRAKE
15,2,6,30,BRAKE
```

#### Example interactive session:
```
Enter speed (m/s): 20
Enter reaction time (s): 3
Enter decel magnitude (m/s^2): 10
Enter distance to obstacle (m): 90

Policy margin used:           20.000 %
Reaction distance:            60.000 m
Brake distance:               20.000 m
Total distance (no margin):   80.000 m
Total distance (+20.000% margin): 96.000 m
Decision (margin=20.000%):    BRAKE
```

---

## Library API
#### Free functions (stateless):
```cpp
// SI units: speed (m/s), decel (m/s^2), time (s), distance (m)
double compute_brake_distance(double speed, double decel);
double reaction_distance(double speed, double reaction_time);
bool needs_brake(double distance_to_obstacle,
                 double speed,
                 double reaction_time,
                 double decel,
                 double safety_margin = 0.10);
```
#### Value-type class (store policy once, then query):
```cpp
class BrakingDecision {
public:
    BrakingDecision(double reaction_time, double decel, double safety_margin = 0.10);

    double reaction_time() const noexcept;
    double decel()         const noexcept;
    double safety_margin() const noexcept;

    double reaction_distance(double speed) const;
    double compute_brake_distance(double speed) const;
    double total_distance(double speed) const;
    bool needs_brake(double distance_to_obstacle, double speed) const;
};
```
#### Example:
```cpp
#include "braking/braking.hpp"

BrakingDecision bd(1.0, 5.0, 0.10);        // t = 1 s, a = 5 m/s^2, m = 10%
bool brake = bd.needs_brake(70.0, 20.0);   // D = 70 m, v = 20 m/s
```

---

## Contracts, validation & clamping

**Contracts** (dev-time; enforced with `assert(...)` in Debug builds):
- `reaction_time >= 0`
- `decel > 0` (positive magnitude)
- `safety_margin >= 0`
- (where relevant) `speed >= 0`, `distance_to_obstacle >= 0`

**Runtime validation** (CLI behavior):
- Negative `speed`, `reaction_time`, or `distance_to_obstacle` → **clamped to 0** (warns).
- `decel <= 0` → **invalid**: interactive mode exits with an error; CSV mode **skips** the row.

---

## Tests

**Unit tests (assert-based):**
```bash
cd build
make -j braking_tests
./braking_tests    # silent on success
```

#### CSV fixture test (CLI end-to-end)
```bash
cd <repo root>
bash tests/csv_tests.sh
# prints PASS/OK on success
```

---

## Micro-benchmark (optional)
A small bench mark to estimate per-call cost:
```bash
cd build
cmake .. && make -j bench_braking
./bench_braking
```

Interpretation: the math is extremely cheap. This is a sanity check that the decision logic isn’t your bottleneck.

---
## Limitations (by design)
- Constant deceleration model (no jerk limits, no ABS/ESP dynamics).
- 1D longitudinal only; no actuator delays or perception uncertainty here.
- No probabilistic risk or tracking; this is a deterministic policy check.
These are deliberate: the goal is a transparent, verifiable core you can wire into ROS 2 and validate in a tiny sim.

---
## Version & roadmap
- **Current**: C++17 lib + CLI, --margin, --csv, asserts & validation, tests/fixtures, benchmark, install rules.
- **Next (separate repos)**:
 - ros2_brake_decider - ROS 2 node: sub /ego_speed + /obstacle_distance, pub /brake_cmd (params: reaction_time, decel, safety_margin).
 - longitudinal_1d_sim - tiny 1D point-mass sim to compare theoretical vs actual stopping distance.

---

## Build notes
- Headers declare, sources define. The app includes the header; the build links compiled definitions.
- -DBRK_STRICT=ON toggles strict builds (treat warnings as errors).
- Tested on Ubuntu/WSL2 with g++ 11.x and CMake ≥ 3.16.

---

## License
MIT - see [LICENSE](LICENSE)

---

## Process
Built during a guided ADAS upskilling sprint. I wrote and ran the code end-to-end and iterated on scope/docs/tests with a structured plan.



