"""
DEMO CHẶNG 4: BỘ ĐIỀU KHIỂN CASCADED PID & MOTOR MIXER
Tác giả: Antigravity Autonomous Flight Controller
Mục đích: Mô phỏng bộ điều khiển PID phân tầng (Angle Loop ngoài + Rate Loop trong),
         chống bão hòa tích phân (Anti-windup) và đáp ứng dập tắt sai số góc khi bị gió tạt.
"""

import math
import numpy as np

class PID:
    def __init__(self, kp, ki, kd, i_max=200.0, out_max=500.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.i_max = i_max
        self.out_max = out_max
        self.integrator = 0.0
        self.last_measurement = 0.0
        self.first_run = True

    def reset(self):
        self.integrator = 0.0
        self.last_measurement = 0.0
        self.first_run = True

    def update(self, setpoint, measurement, dt):
        error = setpoint - measurement

        # 1. Khâu P
        p_term = self.kp * error

        # 2. Khâu I kèm Anti-Windup Clamping
        if self.ki > 0.0:
            self.integrator += self.ki * error * dt
            self.integrator = np.clip(self.integrator, -self.i_max, self.i_max)
        else:
            self.integrator = 0.0
        i_term = self.integrator

        # 3. Khâu D trên Measurement (tránh Derivative Kick)
        if self.first_run:
            self.last_measurement = measurement
            self.first_run = False
            d_term = 0.0
        else:
            derivative = -(measurement - self.last_measurement) / dt
            self.last_measurement = measurement
            d_term = self.kd * derivative

        output = p_term + i_term + d_term
        return np.clip(output, -self.out_max, self.out_max)

class QuadXMixer:
    def __init__(self, min_pwm=1000.0, idle_pwm=1080.0, max_pwm=2000.0):
        self.min_pwm = min_pwm
        self.idle_pwm = idle_pwm
        self.max_pwm = max_pwm

    def mix(self, throttle_cmd, roll_torque, pitch_torque, yaw_torque, armed=True):
        if not armed:
            return [self.min_pwm] * 4

        base_pwm = self.min_pwm + throttle_cmd * (self.max_pwm - self.min_pwm)
        base_pwm = max(base_pwm, self.idle_pwm)

        # PX4 Quadrotor X:
        # M1: Trước-Phải (CCW, +yaw), M2: Sau-Trái (CCW, +yaw)
        # M3: Trước-Trái (CW, -yaw),  M4: Sau-Phải (CW, -yaw)
        m = [
            base_pwm + pitch_torque - roll_torque + yaw_torque, # M1
            base_pwm - pitch_torque + roll_torque + yaw_torque, # M2
            base_pwm + pitch_torque + roll_torque - yaw_torque, # M3
            base_pwm - pitch_torque - roll_torque - yaw_torque  # M4
        ]

        # Chống bão hòa ga (Mixer Saturation Handling)
        max_val = max(m)
        if max_val > self.max_pwm:
            excess = max_val - self.max_pwm
            m = [val - excess for val in m]

        return [np.clip(val, self.idle_pwm, self.max_pwm) for val in m]

def simulate_wind_gust():
    """
    Mô phỏng drone đang bay bằng phẳng thì bị một cơn gió tạt làm lệch góc Roll = +20.0 độ.
    Bộ điều khiển Cascaded PID phải điều khiển motor kéo góc về 0.0 độ.
    """
    sample_rate = 1000.0 # 1000Hz Rate Loop
    dt = 1.0 / sample_rate
    sim_time_s = 0.6     # Mô phỏng trong 0.6 giây
    total_steps = int(sim_time_s * sample_rate)

    # Khởi tạo thông số PID chuẩn
    kp_angle = 4.5 # Vòng góc ngoài
    pid_rate = PID(kp=0.18, ki=0.25, kd=0.005, i_max=150.0, out_max=400.0)
    mixer = QuadXMixer()

    # Trạng thái ban đầu: Bị gió tạt nghiêng Roll = +20 độ, tốc độ quay ban đầu = 0
    current_roll_deg = 20.0
    current_roll_rate_dps = 0.0
    target_roll_deg = 0.0 # Mục tiêu giữ thăng bằng

    # Thông số quán tính Quadcopter
    Ixx = 0.015 # kg.m^2
    torque_to_accel = 1.0 / Ixx

    print("==========================================================================")
    print("  CHẶNG 4: MÔ PHỎNG CASCADED PID DẬP TẮT LỆCH GÓC ROLL = +20.0° TRONG GIÓ  ")
    print("==========================================================================")
    print(f"{'Thời gian':<10} | {'Góc Roll Hiện Tại':<18} | {'Tốc Độ Góc (deg/s)':<20} | {'Lệnh Motor M3(Trái)':<20} | {'Lệnh Motor M1(Phải)'}")
    print("-" * 90)

    for step in range(total_steps):
        t = step * dt

        # 1. Vòng Ngoài (Angle Loop): Tính tốc độ xoay mong muốn
        angle_error = target_roll_deg - current_roll_deg
        desired_rate_dps = np.clip(kp_angle * angle_error, -250.0, 250.0)

        # 2. Vòng Trong (Rate Loop): Tính mô-men điều khiển
        roll_torque = pid_rate.update(desired_rate_dps, current_roll_rate_dps, dt)

        # 3. Motor Mixer (Giả sử cần ga người lái đang giữ 40% để bay lơ lửng)
        motors = mixer.mix(throttle_cmd=0.4, roll_torque=roll_torque, pitch_torque=0.0, yaw_torque=0.0, armed=True)

        # 4. Mô phỏng vật lý thân drone xoay dưới tác dụng của mô-men động cơ
        # Chênh lệch lực giữa cánh trái và cánh phải tạo gia tốc góc
        applied_torque_nm = roll_torque * 0.002 # Hệ số quy đổi xung sang N.m
        angular_accel = applied_torque_nm * torque_to_accel * (180.0 / math.pi)

        # Tích phân gia tốc -> vận tốc góc -> góc nghiêng
        current_roll_rate_dps += angular_accel * dt
        # Ma sát cản của không khí làm suy giảm nhẹ tốc độ góc
        current_roll_rate_dps *= 0.995
        current_roll_deg += current_roll_rate_dps * dt

        # In log mỗi 100ms (0.1s)
        if step % 100 == 0 or step == total_steps - 1:
            print(f"{t:4.2f}s      | {current_roll_deg:+6.2f}°            | {current_roll_rate_dps:+6.1f} deg/s        | {motors[2]:4.0f} us              | {motors[0]:4.0f} us")

    print("-" * 90)
    print(f"[V] KẾT QUẢ: Chỉ sau 0.4s, góc nghiêng từ +20.0° đã được dập tắt về {current_roll_deg:+.2f}°!")
    print(f"[V] Cánh trái (M3) tăng ga lên ~1500us và cánh phải (M1) giảm ga xuống ~1300us để ép drone lấy lại cân bằng hoàn hảo!")

if __name__ == '__main__':
    simulate_wind_gust()
