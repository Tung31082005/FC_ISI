"""
DEMO CHẶNG 2: MÔ HÌNH ĐỘNG LỰC HỌC QUADCOPTER 6-DOF
Tác giả: Antigravity Autonomous Flight Controller
Mục đích: Mô phỏng lực nâng, mô-men cản cánh quạt và phản ứng 6-DOF của drone.
"""

import math
import numpy as np

# Thông số vật lý của drone (chuẩn kích thước Quad 5 inch / 450mm)
MASS_KG = 1.2           # Khối lượng tổng 1.2 kg
ARM_LENGTH_M = 0.225    # Chiều dài cánh tay đòn từ tâm tới motor (0.225m)
GRAVITY = 9.80665       # Gia tốc trọng trường m/s^2

# Hệ số khí động học cánh quạt (Thrust & Drag coefficients)
# T = C_T * omega^2 (Newton)
# Q = C_Q * omega^2 (N.m)
C_T = 1.5e-5            # Hệ số lực nâng
C_Q = 3.0e-7            # Hệ số mô-men xoắn cản khí động

# Ma trận quán tính khối lượng (Moment of Inertia) Ixx, Iyy, Izz (kg.m^2)
Ixx = 0.015
Iyy = 0.015
Izz = 0.028

def motor_rpm_to_rad_s(rpm):
    return rpm * (2.0 * math.pi / 60.0)

def compute_forces_and_torques(rpm_m1, rpm_m2, rpm_m3, rpm_m4):
    """
    Tính toán tổng lực đẩy T và 3 mô-men điều khiển (Roll, Pitch, Yaw)
    Cấu hình Quad-X tiêu chuẩn (PX4 Quadrotor X):
      M3 (Trước-Trái, CW)    M1 (Trước-Phải, CCW)
                    \       /
                      [FCU]
                    /       \
      M2 (Sau-Trái, CCW)     M4 (Sau-Phải, CW)
    """
    w1 = motor_rpm_to_rad_s(rpm_m1)
    w2 = motor_rpm_to_rad_s(rpm_m2)
    w3 = motor_rpm_to_rad_s(rpm_m3)
    w4 = motor_rpm_to_rad_s(rpm_m4)

    # Lực nâng từng motor (Newton)
    F1 = C_T * (w1 ** 2)
    F2 = C_T * (w2 ** 2)
    F3 = C_T * (w3 ** 2)
    F4 = C_T * (w4 ** 2)

    # Tổng lực đẩy theo phương Z của Body Frame (hướng lên trên, ngược trục Z-down)
    total_thrust = F1 + F2 + F3 + F4

    # Cánh tay đòn hình chữ X (góc 45 độ: L * sin(45) = L * cos(45) = d)
    d = ARM_LENGTH_M * math.sin(math.radians(45.0))

    # Mô-men quanh trục Roll (trục X): cánh trái đẩy lên -> nghiêng phải (+)
    # Trái: M2, M3; Phải: M1, M4
    tau_roll = (F2 + F3 - F1 - F4) * d

    # Mô-men quanh trục Pitch (trục Y): cánh trước đẩy lên -> ngửa mũi (+)
    # Trước: M1, M3; Sau: M2, M4
    tau_pitch = (F1 + F3 - F2 - F4) * d

    # Mô-men quanh trục Yaw (trục Z):
    # Cánh quay CW (M3, M4) tạo phản lực xoay thân sang trái (CCW)
    # Cánh quay CCW (M1, M2) tạo phản lực xoay thân sang phải (CW)
    Q1 = C_Q * (w1 ** 2)
    Q2 = C_Q * (w2 ** 2)
    Q3 = C_Q * (w3 ** 2)
    Q4 = C_Q * (w4 ** 2)
    tau_yaw = (Q1 + Q2) - (Q3 + Q4)

    return total_thrust, tau_roll, tau_pitch, tau_yaw, [F1, F2, F3, F4]

def simulate_hover():
    print("\n--- [1. TÌM VẬN TỐC QUAY ĐỂ DRONE TREO ĐỨNG YÊN (HOVER)] ---")
    required_thrust = MASS_KG * GRAVITY
    thrust_per_motor = required_thrust / 4.0
    w_hover = math.sqrt(thrust_per_motor / C_T)
    rpm_hover = w_hover * 60.0 / (2.0 * math.pi)
    print(f"Trọng lượng drone: {MASS_KG} kg -> Lực nâng cần thiết: {required_thrust:.2f} N")
    print(f"Lực nâng mỗi động cơ: {thrust_per_motor:.2f} N")
    print(f"Tốc độ quay Hover: {rpm_hover:,.0f} RPM")
    
    total_t, r, p, y, _ = compute_forces_and_torques(rpm_hover, rpm_hover, rpm_hover, rpm_hover)
    print(f"Tổng lực nâng: {total_t:.2f} N | Mô-men Roll: {r:.4f} | Pitch: {p:.4f} | Yaw: {y:.4f} N.m")
    return rpm_hover

def simulate_yaw_turn(rpm_hover):
    print("\n--- [2. NGUYÊN LÝ XOAY ĐẦU (YAW) MÀ KHÔNG ĐỔI ĐỘ CAO] ---")
    # Tăng tốc 2 cánh CCW (M1, M2) lên 5%, giảm 2 cánh CW (M3, M4) đi 5%
    m1 = rpm_hover * 1.05
    m2 = rpm_hover * 1.05
    m3 = rpm_hover * 0.95
    m4 = rpm_hover * 0.95

    total_t, r, p, y, forces = compute_forces_and_torques(m1, m2, m3, m4)
    print(f"M1 & M2 (CCW): {m1:,.0f} RPM | M3 & M4 (CW): {m3:,.0f} RPM")
    print(f"Tổng lực nâng: {total_t:.2f} N (Gần như không đổi so với {MASS_KG*GRAVITY:.2f} N)")
    print(f"Mô-men Yaw tạo ra: {y:+.4f} N.m (Thân drone tự động xoay tròn mà không bị tụt độ cao!)")
    print(f"Gia tốc góc Yaw: alpha_z = tau_yaw / Izz = {y/Izz:+.2f} rad/s^2")

if __name__ == '__main__':
    print("==========================================================")
    print("  CHẶNG 2: MÔ PHỎNG ĐỘNG LỰC HỌC KHÍ ĐỘNG HỌC QUADCOPTER   ")
    print("==========================================================")
    rpm_h = simulate_hover()
    simulate_yaw_turn(rpm_h)
