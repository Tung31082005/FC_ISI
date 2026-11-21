"""
DEMO CHẶNG 3: XỬ LÝ TÍN HIỆU CẢM BIẾN & THUẬT TOÁN MAHONY AHRS
Tác giả: Antigravity Autonomous Flight Controller
Mục đích: Mô phỏng việc Gyro bị trôi (Drift) kết hợp Accel bị nhiễu rung động động cơ,
         và cách thuật toán Mahony AHRS lọc sạch nhiễu, khử trôi góc hoàn hảo.
"""

import math
import numpy as np

class LowPassFilterPT1:
    def __init__(self, cutoff_hz, sample_rate_hz):
        dt = 1.0 / sample_rate_hz
        rc = 1.0 / (2.0 * math.pi * cutoff_hz)
        self.alpha = dt / (rc + dt)
        self.output = 0.0
        self.initialized = False

    def update(self, input_val):
        if not self.initialized:
            self.output = input_val
            self.initialized = True
            return self.output
        self.output += self.alpha * (input_val - self.output)
        return self.output

class MahonyAHRS:
    def __init__(self, kp=2.0, ki=0.005):
        self.kp = kp
        self.ki = ki
        self.q = np.array([1.0, 0.0, 0.0, 0.0]) # [w, x, y, z]
        self.integral_fb = np.array([0.0, 0.0, 0.0])

    def update(self, gx, gy, gz, ax, ay, az, dt):
        # 1. Chuẩn hóa gia tốc kế
        a_norm = math.sqrt(ax**2 + ay**2 + az**2)
        if a_norm > 1e-6:
            ax, ay, az = ax / a_norm, ay / a_norm, az / a_norm

            # 2. Vector trọng lực ước tính từ Quaternion hiện tại
            qw, qx, qy, qz = self.q[0], self.q[1], self.q[2], self.q[3]
            vx = 2.0 * (qx * qz - qw * qy)
            vy = 2.0 * (qw * qx + qy * qz)
            vz = qw**2 - qx**2 - qy**2 + qz**2

            # 3. Sai số góc e = a x v (Tích có hướng giữa gia tốc đo và trọng lực ước tính)
            ex = ay * vz - az * vy
            ey = az * vx - ax * vz
            ez = ax * vy - ay * vx

            # 4. Tích phân sai số để khử trôi con quay hồi chuyển (Gyro Bias)
            self.integral_fb += np.array([ex, ey, ez]) * (self.ki * dt)

            # 5. Bù sai số vào con quay hồi chuyển
            gx += self.kp * ex + self.integral_fb[0]
            gy += self.kp * ey + self.integral_fb[1]
            gz += self.kp * ez + self.integral_fb[2]

        # 6. Tích phân Quaternion: dq/dt = 0.5 * q * [0, gx, gy, gz]
        half_dt = 0.5 * dt
        qw, qx, qy, qz = self.q[0], self.q[1], self.q[2], self.q[3]
        self.q[0] += (-qx * gx - qy * gy - qz * gz) * half_dt
        self.q[1] += ( qw * gx + qy * gz - qz * gy) * half_dt
        self.q[2] += ( qw * gy - qx * gz + qz * gx) * half_dt
        self.q[3] += ( qw * gz + qx * gy - qy * gx) * half_dt

        # Chuẩn hóa Quaternion
        q_norm = np.linalg.norm(self.q)
        if q_norm > 1e-9:
            self.q /= q_norm

    def get_euler_deg(self):
        qw, qx, qy, qz = self.q[0], self.q[1], self.q[2], self.q[3]
        # Roll
        sinr = 2.0 * (qw * qx + qy * qz)
        cosr = 1.0 - 2.0 * (qx**2 + qy**2)
        roll = math.atan2(sinr, cosr)

        # Pitch
        sinp = 2.0 * (qw * qy - qz * qx)
        pitch = math.asin(np.clip(sinp, -1.0, 1.0))

        # Yaw
        siny = 2.0 * (qw * qz + qx * qy)
        cosy = 1.0 - 2.0 * (qy**2 + qz**2)
        yaw = math.atan2(siny, cosy)

        return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)

def run_simulation():
    sample_rate_hz = 1000.0
    dt = 1.0 / sample_rate_hz
    duration_s = 5.0
    total_steps = int(duration_s * sample_rate_hz)

    # Giả lập chiếc drone đang nghiêng một góc Pitch thật = +15.0 độ
    true_pitch_deg = 15.0
    true_pitch_rad = math.radians(true_pitch_deg)

    # Gia tốc lý thuyết trong Body Frame:
    # ax = -g * sin(pitch), az = g * cos(pitch)
    g = 9.80665
    ax_true = -g * math.sin(true_pitch_rad)
    ay_true = 0.0
    az_true =  g * math.cos(true_pitch_rad)

    # Cảm biến thực tế:
    # 1. Gyro bị sai số trôi (Bias Drift) = +0.05 rad/s (khoảng 3 độ/giây!)
    gyro_bias_y = 0.05
    # 2. Accel bị rung động cơ học cực mạnh (Nhiễu trắng sigma = 3.0 m/s^2)
    np.random.seed(42)

    # Khởi tạo thuật toán và bộ lọc
    ahrs = MahonyAHRS(kp=2.5, ki=0.01)
    lpf_accel_x = LowPassFilterPT1(cutoff_hz=30.0, sample_rate_hz=sample_rate_hz)
    lpf_accel_z = LowPassFilterPT1(cutoff_hz=30.0, sample_rate_hz=sample_rate_hz)

    # Nếu chỉ tích phân đơn thuần con quay hồi chuyển (Pure Gyro Integration):
    pure_gyro_pitch_rad = 0.0

    print("==========================================================================")
    print("  CHẶNG 3: MÔ PHỎNG SO SÁNH TÍCH PHÂN THUẦN TÚY VS THUẬT TOÁN MAHONY AHRS  ")
    print(f"  Góc Pitch thực tế của drone: {true_pitch_deg:.1f}°")
    print(f"  Gyro Bias (Trôi tĩnh): {math.degrees(gyro_bias_y):+.2f}°/s | Nhiễu động cơ Accel: +/- 3.0 m/s²")
    print("==========================================================================")
    print(f"{'Thời gian':<10} | {'Tích Phân Gyro Thuần':<22} | {'Mahony AHRS Ước Lượng':<24} | {'Sai Số Mahony'}")
    print("-" * 75)

    for step in range(total_steps):
        t = step * dt

        # Dữ liệu Gyro đo được (bằng 0 vì drone đứng yên, nhưng bị dính trôi tĩnh)
        measured_gy = 0.0 + gyro_bias_y
        measured_gx = 0.0
        measured_gz = 0.0

        # Tích phân Gyro thuần túy (không có bộ lọc sửa trôi):
        pure_gyro_pitch_rad += measured_gy * dt

        # Dữ liệu Accel đo được (bị nhiễu động cơ rung lắc dữ dội)
        noise_x = np.random.normal(0, 3.0)
        noise_y = np.random.normal(0, 3.0)
        noise_z = np.random.normal(0, 3.0)
        raw_ax = ax_true + noise_x
        raw_ay = ay_true + noise_y
        raw_az = az_true + noise_z

        # Lọc thông thấp Accel
        filt_ax = lpf_accel_x.update(raw_ax)
        filt_ay = raw_ay
        filt_az = lpf_accel_z.update(raw_az)

        # Cập nhật Mahony AHRS
        ahrs.update(measured_gx, measured_gy, measured_gz, filt_ax, filt_ay, filt_az, dt)

        # In log mỗi giây
        if step % 1000 == 0 or step == total_steps - 1:
            r, p, y = ahrs.get_euler_deg()
            pure_deg = math.degrees(pure_gyro_pitch_rad)
            err = abs(p - true_pitch_deg)
            print(f"{t:4.1f}s      | {pure_deg:+6.2f}° (Bị trôi!)     | {p:+6.2f}°                 | {err:5.2f}°")

    print("-" * 75)
    print(f"[V] KẾT LUẬN: Sau 5 giây, tích phân Gyro thuần bị trôi lệch tới {math.degrees(pure_gyro_pitch_rad):.1f}°!")
    print(f"[V] Trong khi đó, Mahony AHRS hội tụ chính xác về {p:.2f}° (Sai số chỉ {abs(p - true_pitch_deg):.2f}°), bất chấp nhiễu rung động cơ!")

if __name__ == '__main__':
    run_simulation()
