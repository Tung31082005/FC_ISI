import ctypes
import os
import subprocess
import sys
import tempfile

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
LD_SRC = os.path.join(REPO_ROOT, "firmware", "src", "safety", "land_detector.c")
ALT_SRC = os.path.join(REPO_ROOT, "firmware", "src", "control", "altitude", "alt_control.c")
INC_SAFETY = os.path.join(REPO_ROOT, "firmware", "src", "safety")
INC_ALT = os.path.join(REPO_ROOT, "firmware", "src", "control", "altitude")
INC_MATH = os.path.join(REPO_ROOT, "firmware", "src", "math")
DLL_PATH = os.path.join(tempfile.gettempdir(), "indoor_land_host.dll")


class LandDetector(ctypes.Structure):
    _fields_ = [
        ("state", ctypes.c_int),
        ("land_timer_s", ctypes.c_float),
        ("takeoff_timer_s", ctypes.c_float),
        ("ground_contact", ctypes.c_bool),
    ]


class AltitudeController(ctypes.Structure):
    _fields_ = [
        ("p_pos", ctypes.c_float),
        ("p_vel", ctypes.c_float),
        ("i_vel", ctypes.c_float),
        ("d_vel", ctypes.c_float),
        ("t_hover", ctypes.c_float),
        ("hover_learn", ctypes.c_bool),
        ("max_climb_ms", ctypes.c_float),
        ("max_descend_ms", ctypes.c_float),
        ("deadband", ctypes.c_float),
        ("thrust_min", ctypes.c_float),
        ("thrust_max", ctypes.c_float),
        ("integ_max", ctypes.c_float),
        ("target_height_m", ctypes.c_float),
        ("height_locked", ctypes.c_bool),
        ("integrator", ctypes.c_float),
        ("prev_vel_error", ctypes.c_float),
        ("d_lpf", ctypes.c_float),
        ("in_air", ctypes.c_bool),
        ("takeoff_state", ctypes.c_int),
        ("takeoff_ramp", ctypes.c_float),
        ("takeoff_origin_m", ctypes.c_float),
        ("land_detect_timer_s", ctypes.c_float),
        ("last_thrust_eff", ctypes.c_float),
        ("last_vz_sp", ctypes.c_float),
    ]


def compile_and_load():
    cmd = [
        "gcc", "-shared", "-O2", "-Wall", "-Wextra",
        f"-I{INC_SAFETY}", f"-I{INC_ALT}", f"-I{INC_MATH}",
        LD_SRC, ALT_SRC, "-lm", "-o", DLL_PATH,
    ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        print("GCC STDERR:\n", res.stderr)
        sys.exit(1)

    lib = ctypes.CDLL(DLL_PATH)
    lib.land_detector_init.argtypes = [ctypes.POINTER(LandDetector)]
    lib.land_detector_update.argtypes = [
        ctypes.POINTER(LandDetector), ctypes.c_bool,
        ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.c_float, ctypes.c_bool, ctypes.c_float,
    ]
    lib.land_detector_is_landed.restype = ctypes.c_bool
    lib.land_detector_is_maybe_landed.restype = ctypes.c_bool
    lib.land_detector_is_flying.restype = ctypes.c_bool

    lib.altitude_control_init.argtypes = [ctypes.POINTER(AltitudeController)]
    lib.altitude_control_update_autoland.argtypes = [
        ctypes.POINTER(AltitudeController), ctypes.c_float,
        ctypes.c_float, ctypes.c_float, ctypes.c_float,
    ]
    lib.altitude_control_update_autoland.restype = ctypes.c_float
    lib.altitude_control_bleed_integrator.argtypes = [
        ctypes.POINTER(AltitudeController), ctypes.c_float,
    ]
    return lib


def test_1_ground_to_flying(lib):
    ld = LandDetector()
    lib.land_detector_init(ctypes.byref(ld))
    assert lib.land_detector_is_landed(ctypes.byref(ld))

    # Idle on ground while armed must stay LANDED
    for _ in range(25):
        lib.land_detector_update(ctypes.byref(ld), True, 0.05, 0.45, 0.0, 0.0, 0.0, 0.0, False, 0.02)
    assert lib.land_detector_is_landed(ctypes.byref(ld)), "Idle armed should stay LANDED"

    # Liftoff in STABILIZE (thrust > 0.75 * 0.45 for 0.16s) -> FLYING
    for _ in range(10):
        lib.land_detector_update(ctypes.byref(ld), True, 0.50, 0.45, 0.25, 0.5, 1.0, 1.0, False, 0.02)
    assert lib.land_detector_is_flying(ctypes.byref(ld)), "Expected FLYING after liftoff"
    print("[PASS] Test 1 Ground -> Liftoff -> FLYING")


def test_2_ground_effect_bounce_rejection(lib):
    ld = LandDetector()
    lib.land_detector_init(ctypes.byref(ld))
    for _ in range(10):
        lib.land_detector_update(ctypes.byref(ld), True, 0.50, 0.45, 0.30, 0.2, 0.0, 0.0, True, 0.02)
    assert lib.land_detector_is_flying(ctypes.byref(ld))

    # Low thrust, but vertical bounce acceleration az = 2.0 m/s^2 -> must NOT declare LANDED
    for _ in range(50):
        lib.land_detector_update(ctypes.byref(ld), True, 0.10, 0.45, 0.05, 2.0, 1.0, 1.0, True, 0.02)
    assert lib.land_detector_is_flying(ctypes.byref(ld)), "Bounce az=2.0 must reject LANDED"
    print("[PASS] Test 2 Ground-Effect Bounce Rejection")


def test_3_two_stage_touchdown_and_bleed(lib):
    ld = LandDetector()
    alt = AltitudeController()
    lib.land_detector_init(ctypes.byref(ld))
    lib.altitude_control_init(ctypes.byref(alt))
    alt.integrator = 2.0

    for _ in range(10):
        lib.land_detector_update(ctypes.byref(ld), True, 0.50, 0.45, 0.30, 0.1, 0.0, 0.0, True, 0.02)

    # 0.30s stationary -> MAYBE_LANDED, bleed integrator
    for _ in range(15):
        lib.land_detector_update(ctypes.byref(ld), True, 0.10, 0.45, 0.03, 0.1, 1.0, 1.0, True, 0.02)
        if lib.land_detector_is_maybe_landed(ctypes.byref(ld)):
            lib.altitude_control_bleed_integrator(ctypes.byref(alt), 0.02)
    assert lib.land_detector_is_maybe_landed(ctypes.byref(ld)), "Expected MAYBE_LANDED at 0.30s"
    assert alt.integrator < 2.0, "Integrator must bleed during MAYBE_LANDED"

    # +0.56s (total 0.86s >= 0.80s) -> LANDED
    for _ in range(28):
        lib.land_detector_update(ctypes.byref(ld), True, 0.10, 0.45, 0.03, 0.1, 1.0, 1.0, True, 0.02)
    assert lib.land_detector_is_landed(ctypes.byref(ld)), "Expected LANDED at 0.86s"
    print(f"[PASS] Test 3 2-Stage Touchdown (MAYBE_LANDED bled I to {alt.integrator:.2f} -> LANDED)")


def test_4_autoland_descent_thrust(lib):
    alt = AltitudeController()
    lib.altitude_control_init(ctypes.byref(alt))
    # Hovering at 0.0 m/s, autoland commands -0.50 m/s -> thrust should drop below hover (0.45)
    t_out = lib.altitude_control_update_autoland(ctypes.byref(alt), -0.50, 0.0, 1.0, 0.02)
    assert 0.05 <= t_out < alt.t_hover, f"Expected autoland thrust < hover {alt.t_hover}, got {t_out}"
    print(f"[PASS] Test 4 Indoor Auto-Land Descent Thrust: {t_out:.3f} (< hover {alt.t_hover:.2f})")


def test_5_takeoff_cancel_maybe_landed(lib):
    ld = LandDetector()
    lib.land_detector_init(ctypes.byref(ld))
    for _ in range(10):
        lib.land_detector_update(ctypes.byref(ld), True, 0.50, 0.45, 0.30, 0.1, 0.0, 0.0, True, 0.02)
    for _ in range(15):
        lib.land_detector_update(ctypes.byref(ld), True, 0.10, 0.45, 0.02, 0.1, 0.0, 0.0, True, 0.02)
    assert lib.land_detector_is_maybe_landed(ctypes.byref(ld))

    # Pilot pushes throttle up -> immediately resets to FLYING
    lib.land_detector_update(ctypes.byref(ld), True, 0.48, 0.45, 0.10, 0.5, 0.0, 0.0, True, 0.02)
    assert lib.land_detector_is_flying(ctypes.byref(ld)), "Throttle up must cancel MAYBE_LANDED"
    print("[PASS] Test 5 Throttle-Up Cancels MAYBE_LANDED -> FLYING")


def test_6_closed_loop_autoland_to_floor(lib):
    """Simulate airborne drone entering Auto-Land, touching floor z=0, and confirming LANDED."""
    ld = LandDetector()
    alt = AltitudeController()
    lib.land_detector_init(ctypes.byref(ld))
    lib.altitude_control_init(ctypes.byref(alt))
    # Use real Pixhawk MPC_Z_VEL_P=4.0, MPC_Z_VEL_I=2.0
    alt.p_vel = 4.0
    alt.i_vel = 2.0

    # Airborne first
    for _ in range(10):
        lib.land_detector_update(ctypes.byref(ld), True, 0.45, 0.45, 0.2, 0.0, 0.0, 0.0, True, 0.02)
    assert lib.land_detector_is_flying(ctypes.byref(ld))

    # Drone touches floor (vz=0, az=0) while Auto-Land runs at 50Hz
    landed_tick = None
    for tick in range(300):  # up to 6.0s
        thrust = lib.altitude_control_update_autoland(ctypes.byref(alt), -0.50, 0.0, 1.0, 0.02)
        lib.land_detector_update(ctypes.byref(ld), True, thrust, 0.45, 0.0, 0.0, 0.0, 0.0, True, 0.02)
        if lib.land_detector_is_maybe_landed(ctypes.byref(ld)):
            lib.altitude_control_bleed_integrator(ctypes.byref(alt), 0.02)
        if lib.land_detector_is_landed(ctypes.byref(ld)):
            landed_tick = tick
            break

    assert landed_tick is not None, f"Auto-Land failed to reach LANDED within 6s (last thrust={thrust:.3f}, I={alt.integrator:.2f})"
    print(f"[PASS] Test 6 Closed-Loop Auto-Land Floor Touchdown: LANDED in {landed_tick * 0.02:.2f}s (thrust={thrust:.3f})")


def main():
    lib = compile_and_load()
    try:
        test_1_ground_to_flying(lib)
        test_2_ground_effect_bounce_rejection(lib)
        test_3_two_stage_touchdown_and_bleed(lib)
        test_4_autoland_descent_thrust(lib)
        test_5_takeoff_cancel_maybe_landed(lib)
        test_6_closed_loop_autoland_to_floor(lib)
        print("ALL 6 INDOOR LAND DETECTOR & AUTO-LAND TESTS PASSED!")
    finally:
        try:
            if os.path.exists(DLL_PATH):
                os.remove(DLL_PATH)
        except PermissionError:
            pass


if __name__ == "__main__":
    main()
