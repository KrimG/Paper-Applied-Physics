import sys, pathlib, numpy as np
ROOT = pathlib.Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from conveyor_model import Params, SCENARIOS, simulate, metrics
from planetary_kinematics import stage
P = Params()

def test_willis():
    for Ns, Nr in ((P.Ns1, P.Nr1), (P.Ns2, P.Nr2)):
        ws = 100.0; wc, wp = stage(ws, Ns, Nr); Np = (Nr - Ns) // 2
        assert np.isclose(Ns*(ws-wc) + Nr*(0-wc), 0)
        assert np.isclose(Ns*(ws-wc), -Np*(wp-wc))
        assert np.isclose(Np*(wp-wc), Nr*(0-wc))
    assert np.isclose(stage(stage(25.0, 24, 96)[0], 24, 96)[0], 1.0) and P.itot == 25

def test_all_runs():
    rows = []
    for s in SCENARIOS:
        for c in "ABC":
            out, sc = simulate(P, c, s)
            assert all(np.isfinite(v).all() for v in out.values())
            assert np.isclose(out["t"][-1], sc["T"])
            if c != "A": assert np.abs(out["T_tl"]).max() <= P.Tlim*(1+1e-9)
            assert out["E_slip"][-1] >= -1 and out["E_elec"][-1] >= out["E_mech"][-1]
            assert np.allclose(out["v_chain"], P.Rp*out["w_sprocket"])
            rows.append(dict(scenario=s, config=c, **metrics(P, out, sc)))
    import csv
    (ROOT/"results").mkdir(exist_ok=True)
    with open(ROOT/"results/metrics_all.csv", "w", newline="") as f:
        w = csv.DictWriter(f, rows[0]); w.writeheader(); w.writerows(rows)

def test_gui_and_3d():
    import conveyor_gui_v2 as g
    app = g.App()
    out, sc = simulate(P, "C", 4)
    app.update_results(P, sc, [("C", out, metrics(P, out, sc))]); app.update()
    v = app.view3d; v.seek(5.0); app.update()
    assert "stage2p2" in v.lines
    v.play(); app.after(300, v.stop); app.after(600, app.quit); app.mainloop()
    assert v.now > 5.0
    v.fig.savefig(ROOT/"results/view3d.png", dpi=100); app.destroy()

def test_simscape_bridge_and_guard():
    """Python side only: a stand-in replaces MATLAB (set MATLAB_EXECUTABLE to run it)."""
    import os, pytest, simscape_gui_bridge as b
    with pytest.raises(ValueError):
        b.run_simscape_job(ROOT, Params(mdot=200.0), 1, ["C"])
    if "stand_in" not in os.environ:
        return
    import conveyor_gui_v2 as g
    app = g.App()
    app.show_simscape_results(b.run_simscape_job(ROOT, P, 4, ["B", "C"])); app.update(); app.destroy()
