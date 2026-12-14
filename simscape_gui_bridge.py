"""Run the Simscape plant on torque/load computed by the Python model."""
from __future__ import annotations
import os
import shutil
import subprocess
from pathlib import Path
import numpy as np
from conveyor_model import Params, simulate

# Values hard-coded in the Simscape components; the GUI must match them.
PLANT = ("Pn w_ref Jm Bm Ns1 Nr1 Ns2 Nr2 eta1 eta2 Jc Tlim_pu k_tl c_tl pc Z Js n_seg L "
         "m_chain_per_m EA zeta_ch mdot mu_eff mu_static_gain alpha g").split()


def run_simscape_job(repo_root, P, scenario_id, configs):
    ref = Params()
    changed = [n for n in PLANT if not np.isclose(getattr(P, n), getattr(ref, n))]
    if changed:
        raise ValueError("Simscape plant uses default values; reset: " + ", ".join(changed))
    if not configs:
        raise ValueError("Select at least one configuration.")
    folder = Path(repo_root).resolve() / "Simscape"
    matlab = os.environ.get("MATLAB_EXECUTABLE") or shutil.which("matlab")
    if not matlab:
        raise RuntimeError("MATLAB not found. Add R2026b to PATH or set MATLAB_EXECUTABLE.")
    runs = folder / "gui_runs"
    runs.mkdir(exist_ok=True)
    for c in configs:
        (runs / f"out_{c}.csv").unlink(missing_ok=True)   # never show stale results
        o, _ = simulate(P, c, scenario_id)
        np.savetxt(runs / f"in_{c}.csv", np.c_[o["t"], o["Te"], o["w_sprocket"], o["dF_pu"]],
                   delimiter=",", fmt="%.9g")
    quoted = folder.as_posix().replace("'", "''")
    cmd = f"addpath('{quoted}'); run_conveyor_plant({int(scenario_id)}, '{''.join(configs)}');"
    done = subprocess.run([matlab, "-batch", cmd], cwd=str(folder), capture_output=True, text=True,
                          encoding="utf-8", errors="replace", timeout=3600, check=False)
    paths = {c: runs / f"out_{c}.csv" for c in configs}
    if done.returncode != 0 or not all(p.is_file() for p in paths.values()):
        raise RuntimeError("MATLAB/Simscape failed:\n" + ((done.stdout or "") + (done.stderr or ""))[-5000:])
    return paths
