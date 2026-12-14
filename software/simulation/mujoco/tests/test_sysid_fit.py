"""System identification (sysid_fit.py): it finds known numbers again, and the console's test poses are safe."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import braccio_hd1910_light as builder  # noqa: E402
import free_move as fm  # noqa: E402
import sysid_fit as sf  # noqa: E402


@pytest.fixture(scope="module")
def synthetic():
    logs = [sf.RunLog(d, f"synthetic_{d['test']}_{d['joint']}") for d in sf.synthetic_logs(sf.SYNTH_TRUE, sf.SYNTH_KT)]
    return logs, sf.fit_all(logs, quiet=True)


def test_finds_kt_from_the_poses(synthetic):
    _, res = synthetic
    for key in ("J2", "J3"):
        assert res["kts"][key] == pytest.approx(sf.SYNTH_KT, rel=0.03)
    assert res["kt_nm_per_a"] == pytest.approx(sf.SYNTH_KT, rel=0.03)


def test_finds_friction_damping_and_armature(synthetic):
    _, res = synthetic
    for key, true in sf.SYNTH_TRUE.items():
        got = res["joints"][key]
        assert got["frictionloss"] == pytest.approx(true["frictionloss"], rel=0.06), key
        assert got["damping"] == pytest.approx(true["damping"], rel=0.1), key
        assert got["armature"] == pytest.approx(true["armature"], rel=0.06), key
        assert res["details"][key]["steps"]["rms_deg"] < 1.0


def test_current_without_sign_is_handled(synthetic):
    logs, _ = synthetic
    for lg in logs:
        if lg.test == "sweep":
            lg.i = np.abs(lg.i)
    bench = sf.Bench()
    s = sf.sweep_fit(bench, logs, "J2", sf.SYNTH_KT)
    assert s["unsigned_current"]
    assert s["frictionloss"] == pytest.approx(sf.SYNTH_TRUE["J2"]["frictionloss"], rel=0.1)


def test_console_test_poses_are_clear_of_table_and_base():
    con = sf.console_tests()
    poses = [(0, q2, q3, 0) for key in con.POSES for q2, q3 in con.POSES[key]]
    for key, (lo, hi, (p2, p3)) in con.SWEEP.items():
        for x in np.linspace(lo, hi, 7):
            poses.append((x if key == "J1" else 0, x if p2 is None else p2, x if p3 is None else p3, 0))
    for key, (j1, q2, q3) in con.STEP_START.items():
        for d in (-20, 0, 20):
            q = [j1, q2, q3, 0]
            q[["J1", "J2", "J3"].index(key)] += d
            poses.append(tuple(q))
    for q in poses:
        assert con.pose_problem(q[1], q[2]) is None, q
        p, ncon = fm.tip_of_pose(np.radians(q))
        assert ncon == 0 and p[2] > 0.05, q


def test_builder_uses_the_params_file(tmp_path, monkeypatch):
    cad = json.loads((builder.CARTELLA / "modello_light.json").read_text())
    assert builder.mjcf(cad, builder.HD1910(), 0.010) == builder.mjcf(cad, builder.HD1910(), 0.010, sysid=False)
    p = tmp_path / "sysid_params.json"
    p.write_text(json.dumps({"format": sf.PARAMS_FORMAT, "version": 1,
                             "joints": {"J2": {"armature": 0.0031, "frictionloss": 0.045}}}))
    monkeypatch.setattr(builder, "SYSID", p)
    xml = builder.mjcf(cad, builder.HD1910(), 0.010)
    j2 = next(line for line in xml.splitlines() if 'name="J2"' in line)
    j1 = next(line for line in xml.splitlines() if 'name="J1"' in line)
    assert 'armature="0.0031" damping="0.005" frictionloss="0.045"' in j2
    assert 'armature="0.002" damping="0.005" frictionloss="0.02"' in j1


def test_check_params_and_merge(tmp_path, synthetic):
    assert sf.check_params({"format": "x"})[0] is None
    bad = {"format": sf.PARAMS_FORMAT, "version": 1, "joints": {"J2": {"armature": -1}}}
    assert sf.check_params(bad)[0] is None
    bad["joints"] = {"J9": {}}
    assert sf.check_params(bad)[0] is None
    logs, res = synthetic
    out = tmp_path / "p.json"
    sf.write_params({"kt_nm_per_a": None, "joints": {"J1": {"armature": 0.004}}}, logs[:1], out)
    doc = sf.write_params({"kt_nm_per_a": 0.6, "joints": {"J2": {"damping": 0.01}}}, logs[1:2], out)
    assert doc["joints"] == {"J1": {"armature": 0.004}, "J2": {"damping": 0.01}}
    assert len(doc["logs"]) == 2 and sf.check_params(doc)[0] is not None
