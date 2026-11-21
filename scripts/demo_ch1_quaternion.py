"""
DEMO CHẶNG 1: ĐẠI SỐ QUATERNION & HIỆN TƯỢNG GIMBAL LOCK
Tác giả: Antigravity Autonomous Flight Controller
Mục đích: Mô phỏng sự khác biệt giữa phép quay bằng góc Euler và Quaternion 4 chiều.
"""

import math
import numpy as np

class Quaternion:
    def __init__(self, w=1.0, x=0.0, y=0.0, z=0.0):
        self.w = w
        self.x = x
        self.y = y
        self.z = z
        self.normalize()

    def normalize(self):
        norm = math.sqrt(self.w**2 + self.x**2 + self.y**2 + self.z**2)
        if norm > 1e-9:
            self.w /= norm
            self.x /= norm
            self.y /= norm
            self.z /= norm

    @classmethod
    def from_axis_angle(cls, axis, angle_rad):
        """Tạo Quaternion từ một trục quay u và góc quay theta"""
        norm = math.sqrt(axis[0]**2 + axis[1]**2 + axis[2]**2)
        ax, ay, az = axis[0]/norm, axis[1]/norm, axis[2]/norm
        half_angle = angle_rad / 2.0
        s = math.sin(half_angle)
        return cls(math.cos(half_angle), ax * s, ay * s, az * s)

    def to_euler_deg(self):
        """Chuyển đổi sang Roll, Pitch, Yaw theo độ"""
        # Roll (trục X)
        sinr_cosp = 2.0 * (self.w * self.x + self.y * self.z)
        cosr_cosp = 1.0 - 2.0 * (self.x**2 + self.y**2)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        # Pitch (trục Y)
        sinp = 2.0 * (self.w * self.y - self.z * self.x)
        if abs(sinp) >= 1.0:
            pitch = math.copysign(math.pi / 2.0, sinp)
        else:
            pitch = math.asin(sinp)

        # Yaw (trục Z)
        siny_cosp = 2.0 * (self.w * self.z + self.x * self.y)
        cosy_cosp = 1.0 - 2.0 * (self.y**2 + self.z**2)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)

    def rotate_vector(self, v):
        """Xoay một vector 3D bằng công thức: v_rot = q * v * q_conjugate"""
        # q_v = [0, vx, vy, vz]
        # v_rot = v + 2*r x (r x v + w*v) với r = [x, y, z]
        r = np.array([self.x, self.y, self.z])
        v_arr = np.array(v)
        t = 2.0 * np.cross(r, v_arr)
        v_rot = v_arr + self.w * t + np.cross(r, t)
        return v_rot

def test_gimbal_lock_euler(pitch_deg):
    """Mô phỏng phép tính vi phân góc Euler khi Pitch tiệm cận 90 độ"""
    theta = math.radians(pitch_deg)
    cos_theta = math.cos(theta)
    print(f"\n--- [KIỂM TRA GÓC EULER TẠI PITCH = {pitch_deg:.1f}°] ---")
    print(f"cos(Pitch) = {cos_theta:.6e}")
    try:
        # Công thức tính đạo hàm Yaw: dYaw/dt = (q*sin(phi) + r*cos(phi)) / cos(theta)
        deriv_yaw = 1.0 / cos_theta
        print(f"Hệ số khuếch đại sai số Yaw (1 / cos(Pitch)) = {deriv_yaw:,.2f}")
    except ZeroDivisionError:
        print("[!] THẢM HỌA: Chia cho 0! Xảy ra hiện tượng Gimbal Lock hoàn toàn!")

def test_quaternion_at_vertical():
    """Kiểm tra Quaternion khi máy bay dựng đứng 90 độ"""
    print("\n--- [KIỂM TRA QUATERNION KHI DRONE DỰNG ĐỨNG 90°] ---")
    # Quay quanh trục Y (Pitch) đúng 90 độ
    q = Quaternion.from_axis_angle([0, 1, 0], math.radians(90.0))
    print(f"Quaternion q: [w={q.w:.4f}, x={q.x:.4f}, y={q.y:.4f}, z={q.z:.4f}]")
    r, p, y = q.to_euler_deg()
    print(f"Góc Euler quy đổi: Roll={r:.1f}°, Pitch={p:.1f}°, Yaw={y:.1f}°")

    # Xoay vector trọng lực [0, 0, 9.81] trong hệ Trái Đất về hệ Thân máy bay
    # Khi máy bay chúi mũi 90 độ, trọng lực phải dồn hết về phía sau đuôi (trục X)
    gravity_earth = [0.0, 0.0, 9.80665]
    # Lấy liên hợp để biến đổi từ Earth -> Body
    q_inv = Quaternion(q.w, -q.x, -q.y, -q.z)
    gravity_body = q_inv.rotate_vector(gravity_earth)
    print(f"Trọng lực đo được trong thân drone: X={gravity_body[0]:.2f}m/s², Y={gravity_body[1]:.2f}m/s², Z={gravity_body[2]:.2f}m/s²")
    print("[V] Quaternion hoạt động trơn tru, không có bất kỳ phép chia cho 0 nào!")

if __name__ == '__main__':
    print("==========================================================")
    print("  CHẶNG 1: THỰC NGHIỆM ĐẠI SỐ QUATERNION & GIMBAL LOCK    ")
    print("==========================================================")
    test_gimbal_lock_euler(85.0)
    test_gimbal_lock_euler(89.9)
    test_gimbal_lock_euler(90.0)
    test_quaternion_at_vertical()
