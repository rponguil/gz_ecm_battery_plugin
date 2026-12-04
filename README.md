# gz_ecm_battery_plugin

[![build-and-test](https://github.com/rponguil/gz_ecm_battery_plugin/actions/workflows/ci.yml/badge.svg)](https://github.com/rponguil/gz_ecm_battery_plugin/actions/workflows/ci.yml)
[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.22311394.svg)](https://doi.org/10.5281/zenodo.22311394)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

A **chemistry-agnostic** Equivalent-Circuit-Model (ECM) battery plugin for **Gazebo Sim**
(tested on Gazebo Harmonic, Ionic and Jetty, with or without ROS 2), implementing Plett's
"Enhanced Self-Correcting" (ESC) model — up to two RC polarization branches plus
dynamic/instantaneous hysteresis — for a single cell or a pack of identical cells, as a
**drop-in alternative to the stock `LinearBatteryPlugin`**. It adds what a battery system has
around its cells: series/parallel packs, a constant-current/constant-voltage charger and a
low-voltage cutoff, and it takes its load from SDF, from other Gazebo systems or from a topic.

Verified: **no drone-racing/agile-flight simulation framework we surveyed ships with any
battery model at all** — not Aerostack2 (CVAR-UPM), not Flightmare (UZH-RPG). Even Gazebo's own
default battery plugin is a plain linear open-circuit-voltage model. This plugin exists to fill
that gap without forcing anyone to hand-tune C++ for their specific cell — every physical
parameter (including the whole OCV(SOC) curve) is set from SDF, no recompilation needed to
model a different cell chemistry.

## Why not just use LinearBatteryPlugin?

`V = e0 + e1*(1 - q/c) - r*i` is a single series resistance and a **linear** OCV curve. Real
Li-ion cells have a non-linear OCV(SOC) curve, a slow polarization/diffusion dynamic a single
resistor can't capture, and charge/discharge hysteresis. This plugin adds exactly those three
things while keeping the interface of `LinearBatteryPlugin`: the same SDF parameters for the
shared subset, the same `BatteryState` topic, `BatterySoC` component and `BatteryPowerLoad`
consumers, the same draining topics and recharge services, and the same rule that draining
starts when the model is commanded to move. Swapping between them is an SDF edit (see
[SDF parameters](#sdf-parameters)).

## Build

Gazebo Harmonic (`gz-sim8`), Ionic (`gz-sim9`) or Jetty (`gz-sim10`), a C++17 compiler, and
the ZeroMQ C++ headers that `gz-transport` needs but the Gazebo metapackages do not pull in:

```bash
sudo apt install gz-harmonic cppzmq-dev libzmq3-dev cmake build-essential   # or gz-ionic, gz-jetty
sudo apt install libgtest-dev        # optional, enables the unit tests
```

Without `cppzmq-dev` the CMake configure step fails with `Target "CPPZMQ::CPPZMQ" not found`.

```bash
# plain CMake: the Gazebo release is detected, or set it with -DGZ_VERSION=harmonic|ionic|jetty
cmake -S . -B build && cmake --build build
export GZ_SIM_SYSTEM_PLUGIN_PATH=$PWD/build:$GZ_SIM_SYSTEM_PLUGIN_PATH
```

**Inside a ROS 2 workspace** (tested on Jazzy, which pairs with Harmonic), the dependencies are
the `gz_*_vendor` packages and `rosdep` installs them:

```bash
cd ~/ros2_ws/src && git clone https://github.com/rponguil/gz_ecm_battery_plugin.git && cd ..
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select gz_ecm_battery_plugin
source install/setup.bash      # also adds the plugin to GZ_SIM_SYSTEM_PLUGIN_PATH
```

The plugin code itself has no ROS 2 dependency.

**In Docker**, with nothing installed on the host:

```bash
docker build -t gz_ecm_battery_plugin .                                  # Harmonic
docker build --build-arg GZ_VERSION=jetty -t gz_ecm_battery_plugin:jetty .
docker run --rm gz_ecm_battery_plugin all    # unit, end-to-end and feature tests
```

## Test

Unit tests run via GTest/CTest, built automatically if `libgtest-dev` (or, inside a ROS 2
workspace, `ros-jazzy-gtest-vendor`) is found:

- `test_esc_model`: CubicSpline and EscModel invariants (SOC stays in [0,1], voltage never
  negative, RC branches disabled without NaN/Inf, SOC-dependent curves override the constant
  fallback, coulombic efficiency applied on charge and not on discharge, hysteresis moving
  opposite to the current sign).
- `test_battery_pack`: a 1S1P pack is bit-identical to the bare cell model; series/parallel
  scaling of voltage, current and capacity; constant-current charge to full; the
  constant-voltage phase holds its limit and tapers; the charger feeds the load first; the
  cutoff latches until a charger is connected.

```bash
cd build && ctest --output-on-failure
```

These cover the simulator-independent core. The layer the user actually runs is covered by two
tests that launch Gazebo headless:

```bash
python3 test/test_end_to_end.py   # SDF -> plugin -> BatteryState topic, demo world
python3 test/test_features.py     # power-load topic, start on motion, 4S2P pack,
                                  # CC-CV recharge, low-voltage cutoff
```

All of them run in CI on every push, on Harmonic, Ionic and Jetty and in a ROS 2 Jazzy
workspace. The against-real-cell validation
(comparing the plugin's output to measured voltage from public battery datasets) is a
separate, heavier check documented in `validation_data/`. Its Python environment is pinned in
`validation_data/requirements.txt` (`pip install -r validation_data/requirements.txt`); with
those versions the validators reproduce `validation_data/results/paper_numbers.json` on x86-64
Linux, and the same numbers were obtained with numpy 2.5.3 (x86-64) and numpy 2.2.6 with
scipy 1.15.3 (ARM64).

## Validated envelope

What the model has actually been checked against, so you know where you can lean on it:

| | |
|---|---|
| Cells | Panasonic 18650PF (NCA, 2.9 Ah) 34.3 mV, LG 18650HG2 (NMC, 3.0 Ah) 34.0 mV, Molicel INR-21700-P42A (NMC, 4.2 Ah) 33.4 mV — three cells, two laboratories, all three RMSE within 1 mV of each other |
| Temperature | **−20 °C to 25 °C** (five points), RMSE 34–55 mV throughout |
| Current | up to 6C (Panasonic HPPC) and ±32 A (Molicel GITT) |
| Cell state | fresh cells |

Reproduce with `validate_across_temperature.py`. Each temperature is parameterized
independently from its own file; the fitted series resistance rises from 25.4 mΩ at 25 °C to
87.9 mΩ at −20 °C and the usable capacity falls from 2.773 Ah to 2.182 Ah, both recovered
from the data rather than assumed — the physics comes out right without being put in.

## Does the parameterization transfer to a different kind of load?

Partly, and the part that does not is worth knowing before you trust the model.

`validate_dynamic_profiles.py` takes everything from the 25 °C HPPC session — OCV curve, R0,
R1, C1 — refits nothing, and runs the model **open loop** (coulomb counting from a full cell,
no anchoring) over the drive-cycle files of the same cell: US06, UDDS, LA92, HWFET and two
mixed profiles, 19.8 h reaching 8.1C with regeneration.

| | ECM | `LinearBatteryPlugin` Eq. (1) |
|---|---|---|
| RMSE over the whole profile | 23.8–70.2 mV | 27.8–72.6 mV |
| RMSE over load transients (top decile of \|di/dt\|, mean removed) | **25.2–59.6 mV** | 31.2–78.4 mV |

On aggregate RMSE the two are not separated by this test — nothing like the 1.7–3.4× obtained
on characterization traces. The reason is that the aggregate is dominated by a **static offset**
(mean signed error −3 to +47 mV), and the linear model's fitted `r`, having no physical role,
absorbs it. Score the samples where the load is actually moving and the ECM is better on 6 of
6 profiles.

The offset itself is diagnostic: the series resistance identified from pulse onsets (25.4 mΩ)
under-predicts what a continuous dynamic load sees — a single R0 of 32.9–52.9 mΩ would absorb
it. **Practical guidance:** identify the resistances from a load resembling your intended duty,
or expect the model to read high. This is the same lesson as the OCV provenance one, along a
different axis.

## What does it cost to run?

`benchmark_step_cost.cc` — build with
`g++ -O2 -std=c++17 -I../include benchmark_step_cost.cc -o benchmark_step_cost`:

| Configuration | ns per `Step()` |
|---|---|
| 1 RC branch, scalar R0/R1 | 32 |
| 2 RC branches | 38 |
| 2 RC branches + R0(z)/R1(z) splines | 51 |

344 bytes per model instance. In the worst configuration that is 0.005 % of a 1 ms physics
step, measured on an AMD Ryzen 5 7535HS. These are the best of fifteen runs of five million
calls each: a timing is noisy in one direction only, so the minimum is the least-biased
estimate. Expect a few percent of run-to-run variation, which is why they are quoted to two
significant figures.

## How much better than the stock plugin?

Measured, not asserted. The same three traces, scored against `LinearBatteryPlugin`'s
model form (`V = e0 + e1*(1 - q/c) - r*i`) with its three coefficients fitted by least
squares — which is generous to the baseline, since it minimizes the reported metric
directly while the ECM parameters come from pulse-relaxation sub-experiments that never
see it:

| Cell | This plugin | Stock linear | Held out: this plugin | Held out: stock |
|---|---|---|---|---|
| Panasonic 18650PF | **34.3 mV** | 36.0 mV | **44.2 mV** | 76.2 mV |
| LG 18650HG2 | **34.0 mV** | 56.2 mV | **38.0 mV** | 118.6 mV |
| Molicel INR-21700-P42A | **33.4 mV** | 105.5 mV | **39.8 mV** | 134.5 mV |

"Held out" scores both models on the second half of each trace only, with the baseline's
coefficients fitted on the first half. On the Panasonic cell the in-sample baseline is
essentially tied with this plugin; on held-out data the gap opens to 1.7x. Reproduce with
`validation_data/validate_vs_linear_baseline.py`.

Every number quoted here and in the accompanying paper is written to
`validation_data/results/paper_numbers.json` by the script that computes it, so the
documentation and the artifact cannot drift apart silently.

**Outside that envelope accuracy is not established.** In particular: aged or cycled cells,
temperatures below −20 °C, and real flight discharge profiles (all validation here is
laboratory pulse testing) have not been checked. Do not assume parameters fitted at one
temperature transfer to another — they demonstrably do not.

## Parameterizing it for your own cell — read this first

Where you get the OCV(SOC) curve from matters **more than the model structure**. In a
controlled experiment on the same cell, the same test and the same fitted `R0`/`R1`/`C1`,
changing only the source of the OCV curve moved RMSE by a factor of 2.6:

| OCV curve taken from | RMSE vs. measured cell |
|---|---|
| A separate slow-discharge (C/20) session, recorded ~2 months earlier | 88.2 mV |
| The rest periods **inside the same pulse-test file** | **34.3 mV** |

Reproduce it with `python3 validation_data/validate_ocv_provenance.py`.

**Guidance:** extract your OCV curve from the same test session as the pulse data you use to
fit the resistances, using the relaxation voltage at the end of each rest period — not from a
separately recorded discharge curve, and not from a datasheet plot. Cells age between
sessions (6.6% capacity difference in the case above), and that mismatch propagates into
every voltage the model predicts. A same-session curve gave ~34 mV RMSE on all three cells
tested, spanning two chemistries and two laboratories.

A second, independent requirement: **the OCV curve must reach down to a genuinely depleted
rest point.** An equivalent-circuit model can only reproduce the end-of-discharge voltage
collapse if its OCV floor is low enough that the ohmic drop can carry it to the cell's real
cutoff. This is a real failure mode, though not a common one: of the three datasets tested,
two have floors within ~310-360 mV of the measured minimum and behave correctly, while the
Panasonic file's floor sits 733 mV above it, leaving the model *structurally* unable to
predict the collapse — the simulated low-voltage failsafe fired hours late. Worth checking
rather than assuming, which is why the plugin checks it for you.

The plugin checks both conditions at load time and tells you:

```
[Wrn] EscBatteryPlugin: the OCV curve starts at SOC=0.2, so everything below that is
      flat-extrapolated. Real cells drop steeply near 0% SOC; end-of-discharge
      behaviour will be optimistic. Add <ocv_point> entries down to SOC=0.
[Msg] EscBatteryPlugin: OCV curve spans SOC [0.2, 1], voltage [3.55, 4.2] V. Deepest
      terminal voltage this configuration can reach is about 3.4588 V ...
```

Compare that last number against your cell's datasheet cutoff. If the cutoff is lower, the
model cannot reproduce the final part of the discharge, and any decision your simulation
makes there (return-to-home, mission abort) will be wrong.

## Packs, charging, cutoff and load input

**Packs.** `<capacity>` and every ECM parameter describe **one cell**. `<series_cells>` and
`<parallel_cells>` build a pack of identical cells: pack voltage = series × cell voltage, each
cell carries 1/parallel of the pack current, pack capacity = parallel × cell capacity. With
the default 1S1P the "cell" is the whole battery, which is how worlds written for earlier
versions are read. `<initial_charge>` and every pack-level limit below refer to the whole
battery.

**Charging.** With `<enable_recharge>true</enable_recharge>` the charger is connected and
disconnected through the services (or, with `<recharge_by_topic>`, topics)
`/model/<model>/battery/<battery>/recharge/start` and `.../recharge/stop`, as in
`LinearBatteryPlugin`. The charger delivers `<charge_current>` amperes (or
capacity / `<charging_time>`, the `LinearBatteryPlugin` form) and, if `<charge_voltage_limit>`
is set, switches to constant voltage when the terminal voltage reaches it; charging ends when
the current falls below `<charge_termination_current>` (default: a tenth of the charge
current) or the state of charge reaches 1. The charger supplies the loads first, so a robot
that keeps working on the charger charges more slowly, or still discharges. The coulombic
efficiency applies to the charge. When the constant-voltage phase starts depends on the cell
parameters: with the NCR18650PF parameters in `validation_data/`, whose open-circuit voltage is
4.165 V per cell at full charge, a 0.5C charger limited to the datasheet 4.20 V per cell reaches
its limit only at 99 % state of charge, and the charge ends at full state of charge before the
current falls to the end-of-charge value. Those parameters were fitted to discharge data; a
real cell reaches 4.20 V earlier in the charge.

**Low-voltage cutoff.** With `<cutoff_voltage>` set, a pack whose terminal voltage falls below
it while discharging is cut off, as a battery management system or an ESC low-voltage
protection would do: it stops delivering current until a charger is connected. Gazebo's
Physics, Sensors and Thruster systems act on a model whose `BatterySoC` component is at or below
zero; the plugin reports 0 there while cut off, while the `BatteryState` message keeps the true
state of charge (and the status `DISCHARGING`, with zero current). Without a cutoff the same
happens when the state of charge reaches zero. Physics stops driving the model's joints: it
applies no force and ignores their commands, but does not brake them, so a model whose joints
have no damping or friction keeps moving on its momentum.

**Load input.** The load is the sum of `<power_load>`, the `BatteryPowerLoad` components that
other systems attach to the battery, and the last value received on the power-load topic
(`gz.msgs.Double`, watts; default `/model/<model>/battery/<battery>/power_load`, set another
with `<power_load_topic>`). A positive value on that topic also starts draining. This is how a
flight stack, a ROS 2 node or a script feeds a time-varying load:

```bash
gz topic -t /model/pack_6s3p/battery/ncr18650pf_6s3p/power_load -m gz.msgs.Double -p "data: 350"
gz service -s /model/pack_6s3p/battery/ncr18650pf_6s3p/recharge/start \
  --reqtype gz.msgs.Boolean --reptype gz.msgs.Empty --timeout 1000 --req "data: true"
```

**Telemetry.** `BatteryState` on `/model/<model>/battery/<battery>/state`, at most 50 Hz: header
with the simulation time, terminal voltage, current (positive = discharge, or negative with
`<invert_current_sign>`, the ROS `sensor_msgs/BatteryState` convention), charge and capacity in
Ah, state of charge as a fraction in [0, 1], and status `DISCHARGING`, `CHARGING`, `FULL` or
`NOT_CHARGING`. With ROS 2, `ros_gz_bridge` maps it to `sensor_msgs/msg/BatteryState`.

## Try it

```bash
export GZ_SIM_SYSTEM_PLUGIN_PATH=$PWD/build:$GZ_SIM_SYSTEM_PLUGIN_PATH   # plain cmake build
# or, if built with colcon: source install/setup.bash (sets the plugin path)

gz sim worlds/ecm_battery_demo.sdf
```

Watch the battery state live:
```bash
gz topic -e -t /model/battery_test_box/battery/lir18650_esc/state
```

`worlds/battery_pack_6s3p_ncr18650pf.sdf` is a 6S3P pack (about 8.3 Ah, 22 V) of Panasonic
NCR18650PF cells, the cell validated in `validation_data/`, with the parameters fitted there,
a 15 V cutoff and a CC-CV charger at the datasheet limits. Its header comment shows how to
drive its load from a topic and start the charger.

There's also a second, more interesting example: `worlds/quadrotor_cvar_racing_with_battery.sdf`
attaches this plugin to CVAR-UPM's own racing drone model (`quadrotor_cvar_racing`, from
`aerostack2`) via `<include>+<plugin>`, without touching the original model file. Needs
`GZ_SIM_RESOURCE_PATH` to include the `as2_simulation_assets/as2_gazebo_assets/models`
directory so `model://quadrotor_cvar_racing` resolves.

Worked examples, each with a test that checks what it claims, are in a separate repository,
[gz_ecm_battery_examples](https://github.com/rponguil/gz_ecm_battery_examples): a PX4 SITL
x500 flying on the battery model, a ROS 2 rover that returns to its dock and recharges (with a
simple controller or with Nav2), packs, charging and cutoff in Gazebo alone, and a live ROS 2
plot of the battery state.

**Troubleshooting: `gz topic -l`/`gz topic -e` show nothing even though the sim is running.**
This is a gz-transport multicast discovery issue, not a plugin bug -- on machines with
multiple network interfaces (Docker bridges are a common culprit), the client tool and the
`gz sim` server can fail to discover each other. Fix: set `GZ_IP=127.0.0.1` and a fixed
`GZ_PARTITION` (any string, just needs to match between processes started in the same shell)
before launching.

## SDF parameters

Three groups: the ones shared with `LinearBatteryPlugin`, which keep their
original meaning so that migrating a world is an SDF edit rather than a
redesign; the ECM parameters of one cell; and the pack, charger, cutoff and
load-input parameters.

### Inherited from LinearBatteryPlugin

| Parameter | Meaning | Units | Default |
|---|---|---|---|
| `<battery_name>` | Name of the battery this plugin drives | — | **required** |
| `<capacity>` | Capacity of one cell (of the whole battery with the default 1S1P) | Ah | **required** |
| `<voltage>` | Initial terminal voltage reported before the first step | V | rest voltage at `<initial_charge>` |
| `<initial_charge>` | Charge of the whole battery at start, clamped to the pack capacity | Ah | pack capacity (SOC = 1) |
| `<power_load>` | Constant load registered at startup; the `BatteryPowerLoad` components of other systems are added to it | W | `0` (external loads only) |
| `<smooth_current_tau>` | Time constant of the first-order lag applied to the current demanded by the world's power loads, **before** it reaches the ECM. It shapes the model's input, not its state: the RC branches, hysteresis and coulomb counting all see the smoothed current. Values <= 0 are rejected and replaced by the default. | s | `1.0` |
| `<start_draining>` | Start discharging immediately. Otherwise draining starts when a joint of the model is commanded to move, when a draining topic receives a message, or when the power-load topic receives a positive value | bool | `false` |
| `<power_draining_topic>` | Topic (repeatable); any message starts draining | — | none |
| `<stop_power_draining_topic>` | Topic (repeatable); any message stops draining | — | none |
| `<enable_recharge>` | Advertise the recharge start/stop services | bool | `false` |
| `<charging_time>` | Charge current = pack capacity / this time (ignored if `<charge_current>` is set) | h | — |
| `<recharge_by_topic>` | Also accept recharge start/stop as topics | bool | `false` |
| `<invert_current_sign>` | Publish discharge current as negative (ROS convention) | bool | `false` |

### ECM-specific

| Parameter | Meaning | Units | Default |
|---|---|---|---|
| `<r0>` | Series (instantaneous) resistance | Ohm | `0.05` |
| `<r1>`, `<c1>` | First polarization branch (`r1` <= 0 disables it) | Ohm, F | `0.0`, `1.0` |
| `<r2>`, `<c2>` | Optional second polarization branch (`r2` <= 0 disables it) | Ohm, F | `0.0`, `1.0` |
| `<hysteresis_m>` | Dynamic hysteresis amplitude (0 disables) | V | `0.0` |
| `<hysteresis_m0>` | Instantaneous hysteresis amplitude (0 disables) | V | `0.0` |
| `<hysteresis_gamma>` | Hysteresis decay rate | — | `50.0` |
| `<coulombic_efficiency>` | Coulombic (charge) efficiency, in (0, 1]. Applied only while charging (negative current); on discharge it is 1. Versions up to 1.3.0 applied it to discharge instead — see the corrections under *Citation* | — | `1.0` |
| `<ocv_point soc="..." voltage="...">` | One point of the OCV(SOC) curve. **At least 2 required, ascending SOC order.** This is what makes the plugin work for any cell — drop in your own discharge curve. | —, V | **required** |
| `<r0_point soc="..." ohm="...">` | Optional SOC-dependent R0 curve; overrides `<r0>` when present | —, Ohm | unset |
| `<r1_point soc="..." ohm="...">` | Optional SOC-dependent R1 curve; overrides `<r1>` when present | —, Ohm | unset |

### Pack, charger, cutoff and load input

| Parameter | Meaning | Units | Default |
|---|---|---|---|
| `<series_cells>` | Cells in series | — | `1` |
| `<parallel_cells>` | Cells in parallel | — | `1` |
| `<cutoff_voltage>` | Pack voltage below which the battery is cut off while discharging (<= 0 disables) | V | `0` |
| `<charge_current>` | Charger current, constant-current phase | A | — |
| `<charge_voltage_limit>` | Charger voltage limit; enables the constant-voltage phase (<= 0: constant current to full) | V | `0` |
| `<charge_termination_current>` | End of charge in the constant-voltage phase | A | charge current / 10 |
| `<power_load_topic>` | Power-load topic (`gz.msgs.Double`, W) | — | `/model/<model>/battery/<battery>/power_load` |

Defaults are the values in `src/EscBatteryPlugin.cc`; a disabled RC branch holds
its current at zero rather than dividing by its time constant, so leaving `r1`
and `r2` at their defaults gives a pure OCV-plus-series-resistance model.

See `worlds/ecm_battery_demo.sdf` (one cell) and `worlds/battery_pack_6s3p_ncr18650pf.sdf`
(pack, charger and cutoff) for complete working examples.

## Relationship to other work in this line of research

- Math ported 1:1 from the Python reference implementation in
  `validation_data/esc_battery_model.py` (Plett 2015, Chapter 2), which produces every RMSE
  number reported here. This plugin is the **live, in-simulation** version of that same model.
- Built to attach to any Gazebo model — including `aerostack2`'s `quadrotor_cvar_racing` and
  `x500`, neither of which ship with any battery plugin (verified by inspecting their SDF
  descriptions at `aerostack2` commit `d8b150a`, 31 August 2026).
- Gazebo integration scaffolding (Configure/PreUpdate/Update/PostUpdate, `common::Battery`
  consumer bookkeeping, `BatterySoC` component, `BatteryState` topic) follows the structure of
  Gazebo Sim's own `LinearBatteryPlugin.cc` (Apache-2.0, Open Source Robotics Foundation) — the
  established, tested way to integrate a battery into the ECM (Entity Component Manager, not to
  be confused with the battery model also called ECM — unfortunate acronym collision, both are
  standard terms in their own fields).

## Citation

See `CITATION.cff`. Archived on Zenodo with a permanent DOI:

- **Concept DOI** (always the latest version): [10.5281/zenodo.22311394](https://doi.org/10.5281/zenodo.22311394)
- **Article**: R. Ponguillo-Intriago, O. Vanegas-Guillén, J. C. Yturralde-Villagómez,
  L. Vasquez-Cevallos, "gz_ecm_battery_plugin: A chemistry-configurable equivalent-circuit
  battery model plugin for Gazebo Sim", *SoftwareX* 36 (2026) 103143,
  [doi:10.1016/j.softx.2026.103143](https://doi.org/10.1016/j.softx.2026.103143)
- **Archived snapshots**: v1.4.0 — [10.5281/zenodo.24841796](https://doi.org/10.5281/zenodo.24841796) · v1.3.0 — [10.5281/zenodo.22905761](https://doi.org/10.5281/zenodo.22905761) · v1.2.1 — [10.5281/zenodo.22442172](https://doi.org/10.5281/zenodo.22442172) · v1.2.0 — [10.5281/zenodo.22435787](https://doi.org/10.5281/zenodo.22435787) · v1.1.0 — [10.5281/zenodo.22408025](https://doi.org/10.5281/zenodo.22408025)

Repository: https://github.com/rponguil/gz_ecm_battery_plugin

**Changes in v1.4.0.** Corrections first, then what is new.

(1) Versions 1.0.0–1.3.0 applied `<coulombic_efficiency>` when the
current was positive (discharge) instead of negative (charge), so a value below 1 made a
discharge draw *less* charge than it should and left charging lossless. The article describes
that earlier behaviour ("applied on discharge only", section *Software functionalities*). No
reported result is affected: every validation in `validation_data/` runs with an efficiency of
1.0, where both branches coincide, and re-running every validator with the corrected code gives
outputs bit-identical to those of 1.3.0 on the same machine. Worlds that set a value below 1
(the two examples in `worlds/` use 0.998) now discharge 0.2 % faster than under 1.3.0.

(2) The pseudo-OCV curve built from the Panasonic C/20 file (`extract_ocv_curve` in
`validate_against_panasonic18650pf.py`) sorted the discharge, rest and charge samples of that
file together and interpolated over the mixture, so each grid point took whichever neighbouring
sample came first; at SOC = 0 the value depended on how `np.argsort` ordered 62 tied samples,
which changes with the numpy version and the CPU; the resulting curve was also not monotonic
(4.117 V at SOC 0.85, 4.045 V at 0.90). The curve is now the average of the discharge and charge
branches, interpolated separately. Above SOC 0.88, where the charge branch of that file ends,
the discharge branch is shifted up by the half-gap between the branches, interpolated linearly
from its value at the end of the charge branch (87 mV) to the offset measured at the start of
the discharge (14 mV, the rest voltage before it minus the first discharge voltage). The curve
is continuous and monotonic, rises to 4.165 V at SOC 1, and no longer depends on tie order. The
OCV points of `worlds/battery_pack_6s3p_ncr18650pf.sdf` come from this curve and were updated.
This affects only the separate-session C/20 comparisons: RMSE 87.05 → 89.56 mV
(`panasonic.rmse_cross_session_mv`; 87.1 mV in the article) and 85.74 → 88.16 mV
(`panasonic.rmse_separate_session_mv`; 85.7 mV), provenance factor 2.50 → 2.57, worst-case
error with the C/20 curve 475 → 497 mV, and in the C++ layer 88.6 → 93.0 mV with a C++/Python
difference of 4.5 mV (2.4 mV in the article). The
headline same-session results (33.4–34.3 mV) and every other number in
`results/paper_numbers.json` are unchanged. These figures are sensitive to the OCV value at SOC
= 0: in the tests run for this correction, changing that single point moved them between about
77 and 123 mV, so they illustrate the effect of OCV provenance and should not be read as
accuracy figures.

(3) Up to 1.3.0 the plugin registered its battery consumer only when the SDF declared
`<power_load>`. Without that element, the `BatteryPowerLoad` components that other systems
attach to the battery were never applied: the battery stayed at full charge and every step
logged "failed to set consumer power load". The consumer is now always registered, with an
initial load of 0 W when `<power_load>` is absent, so external loads drain the battery as
intended. Worlds that declare `<power_load>`, including both examples in `worlds/`, behave
exactly as before.

(4) **Behaviour change.** Draining now also starts when a joint of the model is commanded to
move, as in `LinearBatteryPlugin`. Up to 1.3.0 a world without `<start_draining>true` never
drained, so a world migrated from the stock plugin kept a full battery. Worlds that set
`<start_draining>true`, including both examples, are unaffected.

(5) Installation. Up to 1.3.0 `package.xml` declared dependencies that `rosdep` cannot resolve
and the build looked only for `gz-sim8`, so in a clean ROS 2 workspace neither `rosdep install`
nor `colcon build` succeeded, and the claim that colcon sets the plugin path was not true. The
dependencies are now the `gz_*_vendor` packages, an environment hook adds the plugin to
`GZ_SIM_SYSTEM_PLUGIN_PATH`, and the build supports Harmonic, Ionic and Jetty.

New in 1.4.0: the rest of the `LinearBatteryPlugin` interface (draining topics, recharge
services and topics, `<invert_current_sign>`, a simulation-time header and the `CHARGING` and
`FULL` states in `BatteryState`); series/parallel packs; a constant-current/constant-voltage
charger; a low-voltage cutoff; the power-load topic; a 6S3P example world; feature tests in
Gazebo; CI on Harmonic, Ionic, Jetty and ROS 2 Jazzy; a pinned Python environment for
`validation_data/` (`requirements.txt`, also installed in the Docker image). The ECM equations
are unchanged: the C++ validation harness gives byte-identical output, and with the default
1S1P pack the plugin steps the same model as before.

## License

MIT — see `LICENSE`. Deliberately permissive (unlike some other academic robotics software in
this space, which restricts reuse to non-commercial purposes) so anyone can adopt it, modify
it, and cite it back.
