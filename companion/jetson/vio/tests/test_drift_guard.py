"""
Regression for the field log (vio_trajectory_6dof.csv): short hand-held motion, camera
constraints lost -> IMU-only integration ran at the 5 m/s clamp for 175 frames (+77 m), then
a 26 m jump. These tests check the vision-loss guard (MSCKF.end_frame), the speed limit, the
map freeze and the per-frame diagnostic log.

Run: cd companion/jetson/vio && python3 -m pytest -q tests/test_drift_guard.py
"""

import csv
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))

from scipy.spatial.transform import Rotation as Rot  # noqa: E402

from vio_system.msckf import MSCKF  # noqa: E402

G = 9.80665
FPS, IMU_HZ = 10.0, 100.0


def run_blind_motion(guard: bool, seconds=17.5, tilt_err_deg=1.0, max_speed=5.0):
    """Hand-held still board whose reported attitude is off by `tilt_err_deg` (what makes
    gravity leak into the velocity); the camera sees moving features but no update is
    accepted (no depth, no MSCKF) - like the field log."""
    m = MSCKF(max_speed=max_speed, vision_timeout=1.0 if guard else 1e9)
    R_true = Rot.from_euler("xyz", [0.0, 0.0, 0.0]).as_matrix()
    acc = R_true.T @ np.array([0.0, 0.0, G])
    rpy_meas = np.array([tilt_err_deg, 0.0, 0.0])
    t = 0.0
    feats = {}
    max_v = 0.0
    for k in range(int(seconds * FPS)):
        for _ in range(int(IMU_HZ / FPS)):
            t += 1.0 / IMU_HZ
            m.propagate_imu(acc, np.zeros(3), t, rpy_deg=rpy_meas)
        m.augment_camera_state(t)
        # features move 3 px/frame (not still) and have no valid depth (too close)
        feats = {i: (100.0 + 20 * (i % 10) + 3.0 * k, 100.0 + 20 * (i // 10)) for i in range(40)}
        m.update_rgbd_pnp(feats, np.zeros((480, 640), np.float32), t, has_real_imu=True)
        if guard:
            m.end_frame(t, has_real_imu=True)
        m.accumulate_dense_map(np.full((480, 640), 1.5, np.float32))
        max_v = max(max_v, float(np.linalg.norm(m.v_wi)))
    return m, max_v


def test_without_guard_reproduces_runaway():
    m, max_v = run_blind_motion(guard=False)
    drift = float(np.linalg.norm(m.p_wi))
    assert m.is_stationary is False and m.frame_diag["n_depth"] == 0
    assert max_v > 2.0 and drift > 10.0, (max_v, drift)


def test_guard_bounds_velocity_and_position():
    m, max_v = run_blind_motion(guard=True)
    drift = float(np.linalg.norm(m.p_wi))
    assert not m.vision_ok and m.stats["vision_lost_events"] == 1 and m.stats["coast_updates"] > 100
    assert max_v < 0.6, max_v
    assert drift < 3.0, drift


def test_map_frozen_while_vision_lost():
    m, _ = run_blind_motion(guard=True)
    n_lost = m.global_pts_count
    m2, _ = run_blind_motion(guard=False)
    assert n_lost < m2.global_pts_count, (n_lost, m2.global_pts_count)


def test_speed_limit_parameter():
    m, max_v = run_blind_motion(guard=False, tilt_err_deg=5.0, max_speed=2.0)
    assert max_v <= 2.0 + 1e-9


def test_guard_recovers_when_stationary():
    m, _ = run_blind_motion(guard=True, seconds=3.0)
    assert not m.vision_ok
    m.is_stationary = True                     # e.g. visual ZUPT confirmed by the IMU
    assert m.end_frame(100.0) is True and m.vision_ok


def test_frame_logger_writes_diagnostics(tmp_path):
    from vio_system.main_vio import FrameLogger
    m, _ = run_blind_motion(guard=True, seconds=2.0)
    path = str(tmp_path / "vio_log.csv")
    log = FrameLogger(path)
    log.write(1.0, 0.1, 10.0, m, m.get_6dof_pose(), 10, 0.003)
    log.close()
    rows = list(csv.DictReader(open(path)))
    assert len(rows) == 1
    r = rows[0]
    assert r["vision_ok"] == "0" and r["n_depth"] == "0" and int(r["n_feat"]) == 40
    assert float(r["speed"]) >= 0.0 and int(r["coast_updates"]) > 0


def test_log_analyzer_explains_vision_loss(tmp_path, capsys):
    """End-to-end: guarded blind run logged frame by frame, then tools/analyze_vio_log.py
    must report the vision-loss episode and blame the missing depth."""
    import importlib.util
    from vio_system.main_vio import FrameLogger
    m = MSCKF(vision_timeout=1.0)
    path = str(tmp_path / "vio_log.csv")
    log = FrameLogger(path)
    acc = np.array([0.0, 0.0, G])
    t = 0.0
    for k in range(40):
        for _ in range(10):
            t += 0.01
            m.propagate_imu(acc, np.zeros(3), t, rpy_deg=np.array([1.0, 0.0, 0.0]))
        m.augment_camera_state(t)
        feats = {i: (100.0 + 20 * (i % 10) + 3.0 * k, 100.0 + 20 * (i // 10)) for i in range(40)}
        m.update_rgbd_pnp(feats, np.zeros((480, 640), np.float32), t)
        m.end_frame(t)
        log.write(t, 0.1, 10.0, m, m.get_6dof_pose(), 10, 0.004)
    log.close()
    spec = importlib.util.spec_from_file_location("ana", os.path.join(HERE, "..", "tools", "analyze_vio_log.py"))
    ana = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ana)
    sys.argv = ["x", path]
    ana.main()
    out = capsys.readouterr().out
    assert "Mat thi giac: 1 lan" in out and "KHONG co do sau" in out
