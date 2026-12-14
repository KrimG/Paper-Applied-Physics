::: {align="center"}
# ⚙️ Chain Conveyor Drive System

### Applied Physics · Rotational Dynamics · Numerical Simulation

**A Python-based dynamic simulation and engineering study of an
industrial chain-conveyor drivetrain.**

[![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![NumPy](https://img.shields.io/badge/NumPy-numerical-013243?logo=numpy)](https://numpy.org/)
[![SciPy](https://img.shields.io/badge/SciPy-integration-8CAAE6?logo=scipy)](https://scipy.org/)
[![Matplotlib](https://img.shields.io/badge/Matplotlib-visualization-11557C)](https://matplotlib.org/)
[![Status](https://img.shields.io/badge/Project-research%20prototype-orange)](#project-status--scope)

[Repository](https://github.com/KrimG/Paper-Applied-Physics) ·
[Issues](https://github.com/KrimG/Paper-Applied-Physics/issues)
:::

------------------------------------------------------------------------

## Overview

This project models the coupled dynamics of an industrial chain-conveyor
drive. It brings together an induction-motor drive representation, a
two-stage planetary gearbox, a torque limiter, a sprocket, a segmented
elastic chain, and a material load in one time-domain Python simulation.

The repository is intended to support an applied-physics case study:
translating a physical system into governing equations, solving the
resulting dynamic model, comparing control strategies, and documenting
what the simulation can---and cannot---establish.

> **Research scope:** this is a numerical engineering model and
> visualization project. It is not, by itself, experimental proof that a
> real conveyor will behave identically.

## At a glance

  -----------------------------------------------------------------------
  Subsystem                           Current model representation
  ----------------------------------- -----------------------------------
  Motor                               55 kW, four-pole induction motor;
                                      simplified rotor-flux-oriented d--q
                                      / FOC representation

  Gearbox                             Two planetary stages; fixed ring
                                      gear, sun input, carrier output

  Torque limiter                      Torsional spring-damper coupling
                                      with configurable torque limit and
                                      slip representation

  Conveyor drive                      Sprocket and chain represented by
                                      multiple lumped elastic/damped
                                      segments

  Material load                       Equivalent moving mass and
                                      resistance based on material flow
                                      and conveyor parameters

  Controller                          Fixed PID and gain-scheduled
                                      adaptive PID configurations

  Numerical solver                    `scipy.integrate.solve_ivp`,
                                      default LSODA method

  Visualization                       Tkinter GUI, Matplotlib plots, and
                                      a prescribed-motion 3D replay
  -----------------------------------------------------------------------

The parameter values in the source are model inputs, not a substitute
for manufacturer datasheets or field measurements. Their provenance and
sensitivity should be documented before using the model for design
decisions.

## System concept

``` text
       Speed reference
             │
             ▼
      PID / Adaptive PID
             │ torque command
             ▼
     Induction motor (d–q)
             │
             ▼
     Planetary gearbox 1
             │
             ▼
     Planetary gearbox 2
             │
             ▼
       Torque limiter
             │
             ▼
       Output sprocket
             │
             ▼
    Segmented chain model ─────► Material load
             │
             └──── feedback / estimated load
```

The diagram is a functional overview, not a detailed mechanical drawing.
Refer to the source model and project documentation for the implemented
state variables and constitutive relationships.

## Main capabilities

-   **Time-domain drivetrain simulation** with motor, gearbox, limiter,
    sprocket, chain, and load states.
-   **Three control configurations** for comparative studies:
    -   **A --- Fixed PID, no torque limiter**
    -   **B --- Fixed PID with torque limiter**
    -   **C --- Adaptive PID with torque limiter**
-   **Five load/operating scenarios**, from undisturbed operation to
    loaded start, gradual loading, sudden loading, and repeated load
    shocks.
-   **Performance metrics** including peak gearbox torque, peak motor
    torque, maximum chain force, speed deviation, recovery time,
    planetary load-sharing factor, and accumulated energy terms.
-   **Desktop GUI** for running simulations and inspecting plots.
-   **3D kinematic replay** driven by the Python simulation output.
-   **Optional MATLAB/Simscape integration** for a separate
    physical-plant prototype (see [Simscape
    integration](#optional-matlabsimscape-integration)).

## Repository map

``` text
.
├── conveyor_model.py                 # Parameters, model equations, scenarios, solver, metrics
├── planetary_kinematics.py           # Planetary gear kinematic relations
├── conveyor_gui_v2.py                # Tkinter simulation and results GUI
├── conveyor_3d_view.py               # Embedded 3D prescribed-motion replay
├── simscape_gui_bridge.py            # Python-to-MATLAB job bridge
├── apply_integration_patch.py        # Simscape integration helper
├── requirements.txt                  # Python dependencies
├── tests/
│   └── test_project.py               # Kinematics, simulation, GUI and bridge checks
├── Simscape/                         # MATLAB/Simscape model assets and run files
├── conveyor_matlab/                  # MATLAB-side model/support files
├── Definitions/                      # Supporting definitions
├── documentation/                    # Project documentation
└── results/
    ├── metrics_all.csv               # Generated aggregate metrics (when produced)
    └── view3d.png                    # Generated visualization (when produced)
```

Some directories contain additional model assets and supporting files.
This map highlights the main entry points rather than every file.

## Getting started

### 1. Requirements

-   Python 3.10 or newer is recommended.
-   NumPy
-   SciPy
-   Matplotlib
-   pytest (for tests)
-   Tkinter, normally included with standard desktop Python
    distributions, for the GUI.

### 2. Create an environment

**Windows PowerShell**

``` powershell
py -3 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

**macOS / Linux**

``` bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

### 3. Run the desktop application

From the repository root:

``` bash
python conveyor_gui_v2.py
```

The GUI requires a graphical desktop session. For numerical work without
opening the GUI, use the model API below.

## Run a simulation from Python

The core model can be called directly:

``` python
from conveyor_model import Params, simulate, metrics

parameters = Params()

# Configuration C, scenario 4 (sudden load application)
results, scenario = simulate(
    parameters,
    cfg_key="C",
    scen_id=4,
)

summary = metrics(parameters, results, scenario)

for name, value in summary.items():
    print(f"{name}: {value}")
```

### Configurations

  Key   Controller                       Torque limiter
  ----- -------------------------------- ----------------
  `A`   Fixed PID                        Disabled
  `B`   Fixed PID                        Enabled
  `C`   Adaptive PID (gain scheduling)   Enabled

### Scenarios

  ------------------------------------------------------------------------
                            ID Scenario              Description
  ---------------------------- --------------------- ---------------------
                           `1` Undisturbed operation Steady operation
                                                     without an added load
                                                     disturbance

                           `2` Full-load start       Start-up from rest
                                                     with the load applied

                           `3` Gradual load increase Smooth increase in
                                                     conveyor resistance

                           `4` Sudden load           Rapid load increase
                               application           

                           `5` Repeated load shocks  Repeated transient
                                                     load increases
  ------------------------------------------------------------------------

The scenario definitions and simulation horizons are maintained in
`SCENARIOS` in `conveyor_model.py`.

### Important output signals

The simulation returns time histories including:

-   `w_m` --- motor angular speed (rad/s)
-   `w_sprocket` --- sprocket angular speed (rad/s)
-   `v_chain` --- chain linear speed (m/s)
-   `Te` --- electromagnetic motor torque (N·m)
-   `T_gb` --- gearbox output torque (N·m)
-   `T_tl` --- torque-limiter torque (N·m)
-   `F_chain_max` --- maximum modeled chain-segment force including
    pretension (N)
-   `e_w` --- motor-speed tracking error (rad/s)
-   `Kgamma` --- calculated planetary load-sharing indicator
-   `E_mech`, `E_elec`, `E_slip` --- accumulated energy terms (J)

Use the `metrics()` function for the repository's current summary
metrics. Check the equations and definitions before interpreting any
output as a directly measurable physical quantity.

## Numerical method

The current implementation integrates a coupled first-order state-space
representation using:

``` python
scipy.integrate.solve_ivp(
    ...,
    method="LSODA",
    rtol=1e-6,
    atol=1e-8,
    max_step=2e-3,
)
```

The default output sampling interval is 2 ms. These are numerical
settings, not proof of numerical convergence. A formal study should
repeat selected cases with tighter tolerances and/or smaller maximum
step sizes, then quantify changes in the reported metrics.

## Tests and reproducibility

Run the test suite from the repository root:

``` bash
python -m pytest -q
```

The tests currently cover:

-   Planetary-gear kinematic identities and the overall reduction ratio.
-   Execution of all 15 combinations (five scenarios × three
    configurations), finite outputs, simulation horizon, torque-limiter
    bounds, energy-sign checks, and chain-speed consistency.
-   GUI/3D replay behavior (requires a working graphical display).
-   Python-side Simscape bridge parameter guards; MATLAB execution is
    not automatically established by this test.

**Headless note:** `test_gui_and_3d` opens a Tkinter window. On a
machine without a display, run the numerical test separately:

``` bash
python -m pytest -q tests/test_project.py::test_willis
python -m pytest -q tests/test_project.py::test_all_runs
python -m pytest -q tests/test_project.py::test_simscape_bridge_and_guard
```

The `test_all_runs` test writes `results/metrics_all.csv`. The GUI test
writes `results/view3d.png` when it completes successfully.

For a reproducible study, record the Python version, dependency
versions, parameter set, configuration, scenario, solver settings, and
code revision alongside every exported result.

## Visualization

### Desktop GUI

`conveyor_gui_v2.py` provides a dark-themed Tkinter interface for
selecting simulations and inspecting their results.

### 3D replay

`conveyor_3d_view.py` reconstructs the drivetrain and conveyor motion
from the simulated angular-speed histories.

> **Interpretation limit:** the embedded 3D view is a prescribed-motion
> / kinematic replay. It is a visualization of simulation output, not a
> 3D multibody dynamics solver and not a contact-stress or detailed
> gear-mesh analysis.

## Optional MATLAB/Simscape integration

The repository includes MATLAB/Simscape assets and a Python bridge. This
pathway is optional and requires a compatible local MATLAB installation.

The current bridge expects **MATLAB R2026b** and the relevant products
documented by the integration files. The physical-plant prototype
requires Simscape, Simscape Electrical, and Simscape Driveline. The 3D
Multibody builder additionally requires Simulink and Simscape Multibody.

To launch the physical-plant run from the GUI:

1.  Install the required MATLAB release and toolboxes.

2.  Make `matlab` available on `PATH`, or set `MATLAB_EXECUTABLE` to the
    full executable path.

3.  Start the Python GUI:

    ``` bash
    python conveyor_gui_v2.py
    ```

4.  Use **Run Simscape physical plant (MATLAB R2026b)**.

The bridge writes per-configuration input CSV files under
`Simscape/gui_runs/` and expects corresponding MATLAB output files.
Refer to the files under `Simscape/` and `README.txt` for the exact
MATLAB-side procedure.

### Critical model-equivalence limitation

The current Simscape physical-plant prototype is **not equivalent** to
the main Python model. Its documented implementation uses a 24 V
brushed-DC motor and a simplified driveline; it does not reproduce the
Python model's 55 kW induction motor, FOC, PID/adaptive configurations,
or six-segment chain dynamics.

Therefore:

-   Treat Simscape results as a **separate physical-plant prototype**.
-   Do not present Python-versus-Simscape plots as validation or direct
    model agreement.
-   Do not claim the Simscape workflow has been validated until the
    MATLAB model has been compiled, run, and checked in the target
    installation.

The Simscape 3D builder is also documented as requiring local
MATLAB/Simscape Multibody verification. The embedded Python replay and
the native Simscape Multibody model serve different purposes.

## Model assumptions and limitations

The following points should be considered when interpreting results and
extending the project:

1.  **Reduced-order motor representation.** The motor uses simplified
    d--q current-loop and rotor-flux dynamics; it is not a complete
    switching-level inverter or electromagnetic finite-element model.
2.  **Lumped chain representation.** The chain is represented by a
    finite number of lumped segments, not a detailed link-by-link
    contact model.
3.  **Planetary load-sharing calculation.** The current planet-force
    calculation is a quasi-static / diagnostic calculation based on
    output torque, mesh stiffness variation, and planet position errors.
    It is not a fully coupled tooth-contact dynamics model.
4.  **Idealized disturbance profiles.** Load changes are prescribed
    scenario functions; real process loads may be stochastic, spatially
    distributed, or dependent on material flow.
5.  **Parameter provenance.** Default parameters are coded in `Params`.
    Their physical source, uncertainty, and calibration status should be
    established before making engineering claims.
6.  **No field validation claimed.** The presence of unit/consistency
    tests does not demonstrate agreement with a real conveyor.
    Independent analytical benchmarks and experimental measurements
    remain necessary.

These are development boundaries, not reasons to disregard the model.
They define the next verification and refinement tasks.

## Recommended next steps

-   [ ] Document the origin and uncertainty of every major physical
    parameter.
-   [ ] Publish a complete free-body / drivetrain diagram and derive the
    governing equations with units.
-   [ ] Add independent analytical benchmarks for motor, gearbox,
    sprocket, and chain behavior.
-   [ ] Perform solver tolerance and time-step convergence studies.
-   [ ] Design controlled parameter sweeps and report quantitative
    trends with labeled plots.
-   [ ] Clarify the physical meaning and measurement path for each
    reported metric.
-   [ ] Define a sensor and instrumentation chain for speed, torque,
    chain tension, and electrical quantities.
-   [ ] Couple planetary mesh/contact forces into the drivetrain
    dynamics if the research question requires it.
-   [ ] Align the Python and Simscape plants before using one to
    validate the other.
-   [ ] Separate headless numerical tests from GUI-dependent tests in
    continuous integration.

## Contributing and project continuation

This repository is also intended as a technical handover point for
future development. When extending it:

1.  Preserve a traceable relationship between physical assumptions,
    equations, parameters, and code.
2.  Add or update tests when changing a governing equation or state
    variable.
3.  Record solver settings and parameter changes with generated
    datasets.
4.  Distinguish simulated, analytically verified, and experimentally
    measured quantities.
5.  Update this README and the technical documentation when workflows or
    model scope change.

For research extensions, describe the hypothesis, independent variables,
controlled conditions, dependent metrics, and limitations before running
a parameter study.

## Citation and academic use

If you use this repository in an academic report, cite the repository
revision you actually used and cite external sources for physical laws,
machine data, and parameter values. The repository itself is not a
substitute for peer-reviewed literature or manufacturer documentation.

**Project:**
[KrimG/Paper-Applied-Physics](https://github.com/KrimG/Paper-Applied-Physics)

## License

No license terms are specified here. Unless a license file is added to
the repository, assume that reuse, redistribution, and modification are
not granted by default. Add an explicit license before inviting external
contributions or reuse.

------------------------------------------------------------------------

::: {align="center"}
**Built for applied-physics modeling, transparent simulation, and
iterative engineering development.**
:::
