"""Frame conversion so Pixhawk data looks like the Xsens 6-axis data it replaces.

Pixhawk firmware sends body FRD (x forward, y right, z down), specific force:
    level & still  ->  acc = (0, 0, -9.81)
Xsens MTi (sensor frame S) and ROS REP-103 use FLU (x forward, y left, z up):
    level & still  ->  acc = (0, 0, +9.81)
FRD -> FLU is a 180 deg rotation about x:  (x, y, z) -> (x, -y, -z), for both accel and gyro.

If the Pixhawk is mounted rotated with respect to where the Xsens was, set `mount_rpy_deg`
(rotation of the Pixhawk body w.r.t. the old Xsens frame); the camera-IMU extrinsic of the
VIO must still be re-calibrated (Kalibr) because the IMU position changed.
"""

import math
from collections import namedtuple

#: One sample ready for the VIO, in the Xsens/ROS FLU convention.
#: t: host time [s] (aligned to the Jetson clock), t_dev: Pixhawk time [s]
#: rpy_deg: attitude like the Xsens Euler output used by the ISILAB MSCKF
#:          (roll, pitch, yaw) [deg] of the FLU body in a z-up world, scipy 'xyz' convention,
#:          or None if the Pixhawk AHRS is not valid yet
XsensLikeSample = namedtuple("XsensLikeSample", "t t_dev acc gyr temp_c seq flags rpy_deg")


def ned_frd_euler_to_zup_flu_rpy_deg(roll, pitch, yaw):
    """Pixhawk Mahony Euler (FRD body w.r.t. NED, rad) -> (roll, pitch, yaw) deg of the FLU body
    w.r.t. a z-up world (north-west-up), as consumed by the MSCKF (R.from_euler('xyz', rpy)).

    With F = diag(1,-1,-1):  R_zup_flu = F * R_ned_frd * F
    and F Rz(a) F = Rz(-a), F Ry(b) F = Ry(-b), F Rx(c) F = Rx(c)
    => (roll, pitch, yaw) -> (roll, -pitch, -yaw).
    """
    return (math.degrees(roll), -math.degrees(pitch), -math.degrees(yaw))


def frd_to_flu(v):
    return (v[0], -v[1], -v[2])


def _rot_rpy(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


class FrameConverter:
    def __init__(self, target="flu", mount_rpy_deg=(0.0, 0.0, 0.0)):
        if target not in ("flu", "frd"):
            raise ValueError("target must be 'flu' (Xsens/ROS) or 'frd' (Pixhawk native)")
        self.target = target
        r, p, y = (math.radians(a) for a in mount_rpy_deg)
        self._R = None if (r, p, y) == (0.0, 0.0, 0.0) else _rot_rpy(r, p, y)

    def _mount(self, v):
        if self._R is None:
            return v
        R = self._R
        return tuple(R[i][0] * v[0] + R[i][1] * v[1] + R[i][2] * v[2] for i in range(3))

    def convert(self, acc_frd, gyr_frd):
        if self.target == "flu":
            acc, gyr = frd_to_flu(acc_frd), frd_to_flu(gyr_frd)
        else:
            acc, gyr = tuple(acc_frd), tuple(gyr_frd)
        return self._mount(acc), self._mount(gyr)
