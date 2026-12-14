<div align="center">

# ⚙️ CONVEYOR DYNAMICS SIM
### Industrial Chain Conveyor · Rotational Dynamics · Control Simulation

**An applied-physics simulation project for studying the dynamic response of an industrial chain-conveyor drivetrain.**

Modeling motor dynamics, planetary gearing, torque limitation, chain loading, and controller performance through a Python-based numerical model.

<br>

![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?style=for-the-badge&logo=python&logoColor=white)
![SciPy](https://img.shields.io/badge/SciPy-Numerical%20Solver-8CAAE6?style=for-the-badge&logo=scipy&logoColor=white)
![GUI](https://img.shields.io/badge/Interface-Tkinter-2C3E50?style=for-the-badge)
![Model](https://img.shields.io/badge/Model-Drive%20%26%20Chain-0A7B83?style=for-the-badge)
![Status](https://img.shields.io/badge/Project-Research%20Prototype-orange?style=for-the-badge)

[🚀 Quick Start](#-quick-start) · [🖥️ Desktop GUI](#️-desktop-gui) · [🐍 Python Simulation](#-run-the-python-simulation) · [🧰 MATLAB--simscape](#-matlab--simscape-integration) · [📁 Project Structure](#-project-structure)

</div>

---

## 📌 About the Project

**CONVEYOR DYNAMICS SIM** is an applied-physics and engineering simulation project focused on the transient behavior of an industrial chain-conveyor drive system.

The model brings together an induction-motor drive representation, a two-stage planetary gearbox, a torsional torque limiter, a sprocket, a segmented elastic chain, and a material-load representation. These subsystems are integrated into a time-domain Python simulation to investigate drivetrain response under different operating and disturbance conditions.

The project is being developed as the computational foundation for a physics case-study paper. Its purpose is not only to produce simulation plots, but also to make the physical assumptions, governing equations, numerical methods, verification steps, and engineering limitations traceable.

### What can it do?

- Simulate the dynamic response of a motor-driven chain conveyor.
- Represent two planetary gearbox stages and their kinematic relationships.
- Study torque transmission through a torsional torque-limiter model.
- Represent chain behavior using multiple lumped elastic/damped segments.
- Compare fixed-PID and adaptive-PID control configurations.
- Investigate start-up, gradual loading, sudden loading, and repeated load disturbances.
- Calculate drivetrain, chain-force, speed-response, and energy-related metrics.
- Explore simulation results through a Tkinter desktop GUI.
- Replay the simulated drivetrain motion in an embedded 3D visualization.
- Invoke an optional MATLAB/Simscape physical-plant prototype.

> [!IMPORTANT]
> **Scientific scope:** this repository contains a numerical engineering model and software workflows. A successful simulation or passing software test is not experimental validation of a real conveyor. Parameter provenance, independent physical verification, and field or laboratory comparison must be established before making real-world performance claims.

---

## 🚀 Quick Start

### Option A — Windows

1. Download or clone this repository.
2. Install **Python 3.10 or newer**.
3. Open a terminal in the repository folder.
4. Create and activate a virtual environment:

```powershell
py -3 -m venv .venv
.\.venv\Scripts\Activate.ps1
```

5. Install the dependencies:

```powershell
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

6. Launch the desktop application:

```powershell
python conveyor_gui_v2.py
```

### Option B — macOS / Linux

Create and activate the environment:

```bash
python3 -m venv .venv
source .venv/bin/activate
```

Install dependencies:

```bash
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

Launch the GUI:

```bash
python conveyor_gui_v2.py
```

**Note:** the desktop application requires Tkinter and a graphical display. On some Linux distributions, Tkinter is installed through a separate system package.

---

## 🖥️ Desktop GUI

The Tkinter application provides the main interactive entry point for running simulations and examining their outputs.

### Launch

From the repository root:

```bash
python conveyor_gui_v2.py
```

### Main capabilities

| Feature | Purpose |
|---|---|
| **Simulation controls** | Select operating scenarios and controller configurations. |
| **Results visualization** | Inspect time histories and calculated performance quantities. |
| **3D replay** | View the drivetrain and conveyor motion reconstructed from simulation output. |
| **Configuration comparison** | Examine the behavior of the available control configurations. |
| **Simscape bridge** | Invoke the optional MATLAB physical-plant workflow when configured. |

The exact controls and available views are defined by the current GUI implementation.

---

## 🐍 Run the Python Simulation

The numerical model can be used independently of the desktop GUI.

### Run the model module

```bash
python conveyor_model.py
```

### Run a simulation from Python

```python
from conveyor_model import Params, simulate, metrics

# Default model parameters
P = Params()

# Run configuration C under scenario 4
results, scenario = simulate(
    P,
    cfg_key="C",
    scen_id=4,
)

# Calculate summary metrics
summary = metrics(P, results, scenario)

for name, value in summary.items():
    print(f"{name}: {value}")
```

### Controller configurations

| Key | Controller | Torque limiter |
|---|---|---|
| **A** | Fixed PID | Disabled |
| **B** | Fixed PID | Enabled |
| **C** | Adaptive PID (gain scheduling) | Enabled |

The adaptive controller schedules its PID gains using normalized operating indicators, including speed error and estimated load-related quantities.

### Operating scenarios

| ID | Scenario | Description |
|---:|---|---|
| **1** | Undisturbed operation | Reference operating condition without an added disturbance. |
| **2** | Loaded start | Start-up from rest with the load applied. |
| **3** | Gradual load increase | Conveyor resistance increases progressively. |
| **4** | Sudden load | A rapid load disturbance is applied. |
| **5** | Repeated shocks | The system experiences repeated load disturbances. |

Scenario definitions, durations, and disturbance settings are maintained in `SCENARIOS` inside `conveyor_model.py`.

### Main simulation outputs

The model exposes time-dependent quantities such as:

| Output | Description | Unit |
|---|---|---|
| `w_m` | Motor angular speed | rad/s |
| `w_sprocket` | Sprocket angular speed | rad/s |
| `v_chain` | Chain linear speed | m/s |
| `Te` | Electromagnetic motor torque | N·m |
| `T_gb` | Gearbox output torque | N·m |
| `T_tl` | Torque-limiter torque | N·m |
| `F_chain_max` | Maximum modeled chain force | N |
| `e_w` | Motor-speed tracking error | rad/s |
| `Kgamma` | Planetary load-sharing indicator | – |
| `E_mech` | Accumulated mechanical energy term | J |
| `E_elec` | Accumulated electrical-energy estimate | J |
| `E_slip` | Accumulated slip-energy term | J |

The `metrics()` function calculates summary quantities including peak torques, maximum chain force, speed deviation, recovery time, load-sharing indicators, and energy totals.

> **Interpretation note:** output names and units describe the quantities exposed by the current implementation. Their physical definitions, sign conventions, and suitability as real sensor measurements should be checked against the governing equations before using them in the paper.

---

## ⚙️ Physical Model & Numerical Method

The Python model is organized as a coupled dynamic representation of the conveyor drivetrain.

### System overview

```text
                 Speed reference
                       │
                       ▼
               PID / Adaptive PID
                       │
                       ▼
              Induction Motor Model
                    (d–q / FOC)
                       │
                       ▼
              Planetary Gear Stage 1
                       │
                       ▼
              Planetary Gear Stage 2
                       │
                       ▼
                Torque Limiter
                       │
                       ▼
                 Output Sprocket
                       │
                       ▼
              Segmented Chain Model
                       │
                       ▼
                  Material Load
```

This is a functional block diagram, not a detailed mechanical drawing or a complete representation of every feedback and internal state.

### Numerical integration

The current implementation integrates the model's first-order state equations using `scipy.integrate.solve_ivp`.

Current solver settings:

| Setting | Value |
|---|---|
| Default integration method | `LSODA` |
| Relative tolerance | `1e-6` |
| Absolute tolerance | `1e-8` |
| Maximum solver step | `2e-3 s` |
| Default output interval | `2e-3 s` |

These settings describe the current numerical configuration. They do not, by themselves, demonstrate numerical convergence. A convergence study should compare selected outputs under tighter tolerances and smaller maximum step sizes.

### Planetary gearbox kinematics

The planetary stage relationships are implemented in `planetary_kinematics.py`. The test suite checks the Willis relationships and the configured overall reduction.

For the current default model, the total reduction is represented as **25:1**.

---

## 🧰 MATLAB / Simscape Integration

The repository includes a Python-to-MATLAB bridge and a separate Simscape physical-plant prototype.

### Requirements

The integration documentation specifies:

- MATLAB **R2026b**
- Simulink
- Simscape
- Simscape Electrical
- Simscape Driveline

The optional 3D Multibody workflow additionally requires Simscape Multibody.

The bridge searches for MATLAB through `MATLAB_EXECUTABLE` or the system `PATH`.

### Launch from the GUI

1. Install the required MATLAB release and toolboxes.
2. Ensure MATLAB is accessible from the command line, or configure `MATLAB_EXECUTABLE`.
3. Launch the Python GUI:

```bash
python conveyor_gui_v2.py
```

4. Use the GUI's Simscape physical-plant action.

The Python bridge prepares input data and invokes the MATLAB-side workflow. Refer to the files in `Simscape/`, `conveyor_matlab/`, and `README_3D_INTEGRATION.md` for implementation-specific instructions.

> [!WARNING]
> **The Simscape plant is not currently equivalent to the Python drivetrain model.** The documented physical-plant prototype uses a separate 24 V brushed-DC motor and simplified driveline, whereas the main Python model represents a 55 kW induction motor with d–q/FOC dynamics and a segmented chain. Simscape output must therefore be treated as a separate prototype—not as direct validation of the Python model.

Do not claim Python–Simscape agreement until the two plants have been physically aligned, executed, and compared using defined acceptance criteria.

---

## 🎞️ 3D Visualization

The project includes an embedded 3D replay implemented in `conveyor_3d_view.py`.

It reconstructs visible drivetrain motion from the simulation's angular-speed histories and displays components such as:

- Motor
- Planetary gear stages
- Torque limiter
- Output shaft and sprockets
- Conveyor chain
- Supporting frame

The replay supports playback, time scrubbing, camera reset, visibility controls, and playback-speed selection.

> [!NOTE]
> The Python 3D view is a **prescribed-motion kinematic visualization**. It is not a multibody dynamics solver, a tooth-contact simulation, or a structural stress analysis.

---

## 📁 Project Structure

```text
Paper-Applied-Physics/
│
├── README.md                       # Project overview and usage guide
├── README.txt                      # Earlier project notes
├── README_3D_INTEGRATION.md         # 3D / Simscape integration notes
├── requirements.txt                # Python dependencies
│
├── conveyor_model.py               # Main dynamic model, solver, scenarios, metrics
├── planetary_kinematics.py         # Planetary gear kinematic relations
├── conveyor_gui_v2.py              # Tkinter desktop application
├── conveyor_3d_view.py              # Embedded 3D prescribed-motion replay
├── simscape_gui_bridge.py           # Python–MATLAB bridge
├── apply_integration_patch.py       # Integration helper
│
├── Simscape/                        # MATLAB / Simscape assets
├── conveyor_matlab/                 # MATLAB-side model and support files
├── Definitions/                     # Supporting definitions
├── documentation/                   # Technical documentation
│
├── tests/
│   └── test_project.py              # Model, kinematics, GUI, bridge checks
│
└── results/
    ├── metrics_all.csv              # Aggregate metrics (generated by tests)
    └── view3d.png                   # 3D view image (generated by GUI test)
```

This is a high-level map of the main project files. Some directories contain additional supporting assets and implementation files.

---

## 🧪 Testing & Verification

Run the test suite from the repository root:

```bash
python -m pytest -q
```

### Current test coverage

| Test | What it checks |
|---|---|
| `test_willis` | Planetary-stage kinematic identities and total reduction. |
| `test_all_runs` | All five scenarios across configurations A, B, and C; finite outputs; simulation horizon; limiter bounds; selected energy and chain-speed consistency checks. |
| `test_gui_and_3d` | GUI result update and 3D replay behavior. Requires a graphical display. |
| `test_simscape_bridge_and_guard` | Python-side parameter guard and optional bridge path using a stand-in. Does not establish a successful MATLAB simulation. |

### Run numerical tests separately

On a machine without a graphical desktop, run the headless numerical checks individually:

```bash
python -m pytest -q tests/test_project.py::test_willis
python -m pytest -q tests/test_project.py::test_all_runs
python -m pytest -q tests/test_project.py::test_simscape_bridge_and_guard
```

The aggregate simulation test writes `results/metrics_all.csv`. The GUI/3D test writes `results/view3d.png` when it completes successfully.

### What verification means

- A passing test shows that a specific software or mathematical check met its programmed condition.
- A planetary kinematics identity check does not validate gearbox strength or efficiency.
- Finite simulation outputs do not prove that the governing equations accurately represent a physical conveyor.
- A numerical solver completing successfully does not establish numerical convergence.
- A separate Simscape prototype does not validate the Python model while the plants remain different.

For academic use, independent analytical benchmarks, dimensional checks, convergence analysis, and—where available—experimental comparisons are still required.

---

## ⚠️ Model Assumptions & Limitations

The current implementation is a reduced-order engineering model. Its results should be interpreted within the scope of its assumptions.

### Known development boundaries

1. **Motor representation** — the induction motor uses simplified d–q current-loop and rotor-flux dynamics. It is not a switching-level inverter model or electromagnetic finite-element model.
2. **Chain representation** — the chain is modeled using a finite set of lumped segments rather than detailed link-by-link contact mechanics.
3. **Planetary load sharing** — the planet-force calculation is currently diagnostic / post-processed; it is not fully coupled back into the drivetrain state equations as a detailed gear-mesh contact model.
4. **Load disturbances** — the scenarios use prescribed disturbance profiles. Real process loading may be spatially distributed, stochastic, or dependent on material-flow conditions.
5. **Parameter provenance** — default values are defined in the model source. Their source, uncertainty, calibration status, and applicability to a real installation must be documented.
6. **Simscape equivalence** — the separate physical-plant prototype does not currently reproduce the Python plant's motor and chain model.
7. **Experimental validation** — no field or laboratory validation is claimed by the presence of simulation code or software tests.

These limitations define the boundary between what the current project computes and what future research must establish.

---

## 🛠️ Recommended Research Continuation

The following work is recommended before treating the model as a validated engineering study:

- [ ] Document the source and uncertainty of all important physical parameters.
- [ ] Produce a complete drivetrain diagram, free-body diagrams, and coordinate definitions.
- [ ] Derive the governing equations with consistent units and stated assumptions.
- [ ] Add independent analytical benchmarks for motor, gearbox, sprocket, and chain behavior.
- [ ] Perform numerical tolerance and time-step convergence studies.
- [ ] Investigate at least two independent parameters using controlled multi-value sweeps.
- [ ] Compare controller configurations using quantitative metrics and physically interpreted plots.
- [ ] Clarify the physical meaning and measurement path of every reported metric.
- [ ] Define an instrumentation plan for speed, torque, chain tension, and electrical quantities.
- [ ] Couple planetary mesh/contact forces into the drivetrain equations if required by the research scope.
- [ ] Align the Python and Simscape plants before using one to validate the other.
- [ ] Separate headless numerical tests from GUI-dependent tests in automated workflows.

---

## 📚 Documentation

| Resource | Description |
|---|---|
| [`README_3D_INTEGRATION.md`](README_3D_INTEGRATION.md) | 3D and Simscape integration notes. |
| [`conveyor_model.py`](conveyor_model.py) | Main physical model, parameters, scenarios, and numerical integration. |
| [`planetary_kinematics.py`](planetary_kinematics.py) | Planetary gear kinematic relations. |
| [`simscape_gui_bridge.py`](simscape_gui_bridge.py) | Python-to-MATLAB integration bridge. |
| [`tests/test_project.py`](tests/test_project.py) | Current automated checks. |
| [`documentation/`](documentation/) | Supporting project documentation. |
| [`Simscape/`](Simscape/) | MATLAB / Simscape project assets. |

---

## 🤝 Project Continuation & Contribution

This repository is intended to remain a traceable engineering project as the model and academic paper develop.

When changing the model:

1. Identify the physical assumption or equation being changed.
2. Update the implementation and its parameter definitions.
3. Add or revise tests for the affected behavior.
4. Record solver settings and model configuration for generated results.
5. Distinguish analytical checks, numerical results, and experimental measurements.
6. Update the documentation so that the next contributor can reproduce the work.

A useful research extension should state its hypothesis, independent variables, controlled conditions, dependent metrics, and limitations before new simulations are run.

---

## 📖 Academic Use

When using this repository in a report, presentation, or further research:

- Cite the exact repository revision used.
- Cite authoritative sources for physical laws and modeling methods.
- Cite manufacturer documentation or traceable engineering references for machine parameters.
- Explain the assumptions and validity limits of the implemented model.
- Do not describe simulation-only results as experimental findings.

**Repository:** [KrimG/Paper-Applied-Physics](https://github.com/KrimG/Paper-Applied-Physics)

## 📄 License

No license terms are specified in the inspected repository files. Unless a license is added, reuse, redistribution, and modification should not be assumed to be permitted by default.

---

<div align="center">

### ⚙️ Built for applied physics and engineering research

*Rotational dynamics · Conveyor systems · Control engineering · Numerical simulation*

</div>
