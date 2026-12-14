SIMSCAPE GUI INTEGRATION PATCH — MATLAB R2026b

1. Extract this ZIP into the repository root (same folder as conveyor_gui_v2.py).
2. Run: python apply_integration_patch.py
3. Add MATLAB R2026b to PATH, or set MATLAB_EXECUTABLE to the full path of matlab.exe.
4. Confirm Simscape, Simscape Electrical, and Simscape Driveline are installed.
5. Run: python conveyor_gui_v2.py
6. Click "Run Simscape physical plant (MATLAB R2026b)".

The run creates Simscape/simscape_gui_output.csv and plots motor-shaft torque and
conveyor angular speed in a GUI window.

IMPORTANT SCOPE:
This integrates the current separate Simscape physical-plant prototype. The existing
builder uses a 24 V brushed DC motor and simplified physical driveline. It does NOT
yet reproduce the Python model's 55 kW induction motor, FOC, PID variants A/B/C,
adaptive controller, or six-segment chain dynamics. Treat the outputs as a separate
physical prototype, not as a directly equivalent comparison against Python.

The patch has not been executed in MATLAB. It requires validation in your R2026b
installation; MATLAB's diagnostic output is passed back to the GUI if simulation fails.
