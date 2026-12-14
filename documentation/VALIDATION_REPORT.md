# Verification report

## Setup and run
    python -m pip install -r requirements.txt
MATLAB R2026b needs Simulink, Simscape, Simscape Driveline, Electrical and Multibody
(all present on the test PC). Once, in the Simscape folder:

    APPLY_PARAMS    % builds _v2 (gear ratio, sprocket radius, inertia)
    RUN_ALL         % builds _v4 and compares all 15 cases

Then run `python conveyor_gui_v2.py`. Set MATLAB_EXECUTABLE if MATLAB is not on PATH.

## Method
Python (55 kW motor, FOC, PID) produces motor torque and load change. Simscape replays
both through library planetary stages and custom motor, limiter and six-segment chain
components. Sprocket speeds are compared. This is model-to-model verification, not
experimental validation, and it does not test FOC or PID.

## Sprocket speed difference, R2026b (rad/s, running speed about 6.16)
| Scenario | rms (A/B/C) | max (A/B/C) |
|---|---|---|
| 1 Normal | .0096 / .0096 / .0097 | .014 / .014 / .014 |
| 2 Full-load start | .0092 / .0092 / .0092 | .020 / .020 / .020 |
| 3 Gradual load | .013 / .013 / .013 | .022 / .022 / .022 |
| 4 Sudden load | .015 / .015 / .015 | .028 / .026 / .026 |
| 5 Repeated shocks | .011 / .010 / .010 | .034 / .037 / .036 |

The GUI button was also run on Windows (scenario 5): max .034 / .037 / .035.

## Controller findings (Python)
- Sudden load: max speed deviation A 4.32, B 3.87, C 4.37 rad/s (motor); peak gearbox
  torque B 16.40, C 16.25 kNm. Adaptive PID is not uniformly better.
- Repeated shocks: the limiter cuts peak torque 20.9 to 16.6 kNm, but the sprocket
  speed dips to about 5.2 rad/s (A: about 5.9).

## Modelling differences
- Python speed has a fast ripple (about 0.013 rad/s) that Simscape lacks, probably
  gear-mesh stiffness variation.
- Simscape has no gearbox torsional elasticity; gearbox efficiency is lumped at the motor.
- Simscape component values are fixed at the Python defaults.

## Other checks
4 Python tests pass on Linux (Python 3.12), using a stand-in for MATLAB.
The APPLY_PARAMS check gave an overall gear ratio of 25.0000.

## Limitations
- The 3D view is prescribed motion with schematic sizes; not tested by a user on Windows.
- No Simscape Multibody model was completed, and FOC/PID are not in Simscape.
- No MATLAB cancel button or toolbox diagnostics. The older run_simscape_gui.m and
  Build_Simscape_*.m remain for reference; the GUI no longer calls the runner.
