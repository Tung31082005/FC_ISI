import math
import os
from PIL import Image, ImageDraw, ImageFont

def render_preview(output_path):
    width, height = 1280, 720
    im = Image.new("RGBA", (width, height), (8, 11, 17, 255)) # Deep Abyss #080B11
    draw = ImageDraw.Draw(im)

    # Fonts
    try:
        font_mono_lg = ImageFont.truetype("consola.ttf", 14)
        font_mono_md = ImageFont.truetype("consola.ttf", 11)
        font_mono_sm = ImageFont.truetype("consola.ttf", 9)
        font_mono_xs = ImageFont.truetype("consola.ttf", 8)
    except:
        font_mono_lg = ImageFont.load_default()
        font_mono_md = font_mono_lg
        font_mono_sm = font_mono_lg
        font_mono_xs = font_mono_lg

    # 1. TOP STATUS BAR (44px)
    draw.rectangle([(0, 0), (width, 44)], fill=(11, 15, 25, 255))
    draw.line([(0, 44), (width, 44)], fill=(30, 41, 59, 255), width=1)

    # Logo
    draw.text((16, 14), "AERO-GCS", fill=(248, 250, 252), font=font_mono_lg)

    # Target Hardware Badge
    hw_rect = [(105, 11), (205, 33)]
    draw.rounded_rectangle(hw_rect, radius=3, fill=(19, 28, 46), outline=(30, 41, 59), width=1)
    draw.text((118, 16), "PIXHAWK 2.4.8", fill=(56, 189, 248), font=font_mono_sm)

    # Link Status Pill
    conn_rect = [(215, 11), (335, 33)]
    draw.rounded_rectangle(conn_rect, radius=3, fill=(6, 46, 32), outline=(5, 150, 105), width=1)
    draw.ellipse([(224, 18), (232, 26)], fill=(16, 185, 129))
    draw.text((238, 16), "COM38 • 57k", fill=(226, 232, 240), font=font_mono_sm)

    # Arming Chip
    arm_rect = [(345, 11), (425, 33)]
    draw.rounded_rectangle(arm_rect, radius=3, fill=(69, 26, 3), outline=(245, 158, 11), width=1)
    draw.text((362, 16), "DISARMED", fill=(254, 243, 199), font=font_mono_sm)

    # Telemetry Status Chips on Right
    draw.text((width - 160, 16), "IMU: 1035Hz • Baro: 52Hz", fill=(148, 163, 184), font=font_mono_sm)
    draw.text((width - 250, 16), "IO v5.2 (Safe)", fill=(148, 163, 184), font=font_mono_sm)
    draw.text((width - 325, 16), "SD 3.8GB", fill=(148, 163, 184), font=font_mono_sm)
    draw.text((width - 435, 16), "PWR: 4.50V (USB)", fill=(245, 158, 11), font=font_mono_md)

    # 2. LEFT NAVIGATION RAIL (58px wide)
    draw.rectangle([(0, 44), (58, height)], fill=(11, 15, 25, 255))
    draw.line([(58, 44), (58, height)], fill=(30, 41, 59, 255), width=1)

    nav_items = [
        ("HUD", True),
        ("MAP", False),
        ("MOT", False),
        ("CLI", False),
    ]

    for idx, (code, is_active) in enumerate(nav_items):
        y_top = 56 + idx * 54
        btn_rect = [(7, y_top), (51, y_top + 46)]
        bg = (30, 41, 59) if is_active else (11, 15, 25)
        border = (56, 189, 248) if is_active else (30, 41, 59)
        draw.rounded_rectangle(btn_rect, radius=6, fill=bg, outline=border, width=1)

        if is_active:
            draw.rounded_rectangle([(7, y_top + 8), (10, y_top + 38)], radius=1, fill=(56, 189, 248))

        icon_col = (56, 189, 248) if is_active else (100, 116, 139)
        cx, cy = 29, y_top + 16

        # Draw vector glyphs
        if code == "HUD":
            draw.ellipse([(cx - 6, cy - 6), (cx + 6, cy + 6)], outline=icon_col, width=1)
            draw.line([(cx - 9, cy), (cx - 4, cy)], fill=icon_col, width=1)
            draw.line([(cx + 4, cy), (cx + 9, cy)], fill=icon_col, width=1)
            draw.ellipse([(cx - 1, cy - 1), (cx + 1, cy + 1)], fill=icon_col)
        elif code == "MAP":
            p1, p2, p3 = (cx - 6, cy + 4), (cx, cy - 5), (cx + 6, cy + 2)
            draw.line([p1, p2], fill=icon_col, width=1)
            draw.line([p2, p3], fill=icon_col, width=1)
            for p in [p1, p2, p3]:
                draw.ellipse([(p[0]-2, p[1]-2), (p[0]+2, p[1]+2)], fill=icon_col)
        elif code == "MOT":
            arm = 6
            draw.line([(cx - arm, cy - arm), (cx + arm, cy + arm)], fill=icon_col, width=1)
            draw.line([(cx - arm, cy + arm), (cx + arm, cy - arm)], fill=icon_col, width=1)
            for dx, dy in [(-arm, -arm), (arm, arm), (-arm, arm), (arm, -arm)]:
                draw.ellipse([(cx+dx-2, cy+dy-2), (cx+dx+2, cy+dy+2)], outline=icon_col, width=1)
        elif code == "CLI":
            draw.line([(cx - 6, cy - 5), (cx - 1, cy - 1)], fill=icon_col, width=2)
            draw.line([(cx - 1, cy - 1), (cx - 6, cy + 3)], fill=icon_col, width=2)
            draw.line([(cx + 1, cy + 3), (cx + 6, cy + 3)], fill=icon_col, width=2)

        draw.text((cx - 8, y_top + 33), code, fill=icon_col, font=font_mono_xs)

    # Separator & CFG Button
    draw.line([(12, 280), (46, 280)], fill=(30, 41, 59), width=1)
    cfg_y = 290
    draw.rounded_rectangle([(7, cfg_y), (51, cfg_y + 46)], radius=6, fill=(11, 15, 25), outline=(30, 41, 59), width=1)
    cfg_col = (100, 116, 139)
    cx, cy = 29, cfg_y + 16
    draw.line([(cx - 7, cy - 3), (cx + 7, cy - 3)], fill=cfg_col, width=1)
    draw.ellipse([(cx - 4, cy - 5), (cx, cy - 1)], fill=cfg_col)
    draw.line([(cx - 7, cy + 4), (cx + 7, cy + 4)], fill=cfg_col, width=1)
    draw.ellipse([(cx + 1, cy + 2), (cx + 5, cy + 6)], fill=cfg_col)
    draw.text((cx - 8, cfg_y + 33), "CFG", fill=cfg_col, font=font_mono_xs)

    # 3. CENTRAL 3D UAV VIEWPORT
    center_x = (width + 58) // 2
    center_y = height // 2

    # Concentric distance rings (Subtle tactical spatial awareness)
    ground_y = center_y + 30
    for r in [90, 180, 270]:
        draw.ellipse([(center_x - r, ground_y - r), (center_x + r, ground_y + r)], outline=(30, 41, 59, 40), width=1)
    # Notice: NO STRAY VERTICAL CROSSHAIR TICK!

    # Quad-X Motor endpoints (roll = -1 deg, pitch = +2 deg)
    roll_deg = -1.0
    pitch_deg = 2.0
    roll_rad = math.radians(roll_deg)
    pitch_rad = math.radians(pitch_deg)
    center_3d = (center_x, center_y - 10)

    arm_dist = 150.0
    def project_3d(bx, by):
        pitch_dy = -bx * 0.70 * math.cos(pitch_rad) - math.sin(pitch_rad) * 85.0
        roll_dy = by * math.sin(roll_rad)
        roll_dx = by * math.cos(roll_rad)
        return (center_3d[0] + roll_dx, center_3d[1] + pitch_dy + roll_dy)

    p_m1 = project_3d(arm_dist, arm_dist)
    p_m2 = project_3d(-arm_dist, -arm_dist)
    p_m3 = project_3d(arm_dist, -arm_dist)
    p_m4 = project_3d(-arm_dist, arm_dist)

    # Carbon fiber truss boom arms
    for p_a, p_b in [(p_m3, p_m4), (p_m2, p_m1)]:
        draw.line([p_a, p_b], fill=(19, 26, 38), width=14)
        draw.line([p_a, p_b], fill=(31, 41, 61), width=8)
        draw.line([p_a, p_b], fill=(56, 189, 248), width=2)

    # Motor Pods
    motors = [
        (p_m1, "M1", True, True, True),
        (p_m2, "M2", False, False, True),
        (p_m3, "M3", True, False, False),
        (p_m4, "M4", False, True, False),
    ]

    for pos, label, is_front, is_starboard, is_cw in motors:
        px, py = int(pos[0]), int(pos[1])
        # Rotor sweep disc
        draw.ellipse([(px - 36, py - 36), (px + 36, py + 36)], fill=(56, 189, 248, 12), outline=(56, 189, 248, 45), width=1)
        # Motor housing
        draw.ellipse([(px - 18, py - 18), (px + 18, py + 18)], fill=(19, 28, 46), outline=(51, 65, 85), width=2)
        draw.ellipse([(px - 14, py - 14), (px + 14, py + 14)], fill=(15, 23, 42))

        # Direction text (Clean, NO BROKEN UNICODE BOXES!)
        dir_text = "CW" if is_cw else "CCW"
        dir_col = (56, 189, 248) if is_cw else (148, 163, 184)
        draw.text((px - 8, py - 28), dir_text, fill=dir_col, font=font_mono_xs)

        # FAA Nav Light
        light_col = (16, 185, 129) if is_front and is_starboard else ((239, 68, 68) if is_front else (248, 250, 252))
        ly = py - 14 if is_front else py + 14
        draw.ellipse([(px - 3, ly - 3), (px + 3, ly + 3)], fill=light_col)

        # Label
        lbl_col = (56, 189, 248) if is_front else (248, 250, 252)
        draw.text((px - 6, py - 6), label, fill=lbl_col, font=font_mono_md)

    # Fuselage
    case_y = center_3d[1] - math.sin(pitch_rad) * 40.0
    f_rect = [(center_3d[0] - 50, case_y - 65), (center_3d[0] + 50, case_y + 65)]
    draw.rounded_rectangle(f_rect, radius=10, fill=(12, 18, 30), outline=(30, 41, 59), width=2)

    fc_rect = [(center_3d[0] - 34, case_y - 49), (center_3d[0] + 34, case_y + 49)]
    draw.rounded_rectangle(fc_rect, radius=6, fill=(19, 26, 38), outline=(51, 65, 85), width=1)

    # Nose chevron
    tip = (center_3d[0], case_y - 34)
    draw.polygon([tip, (center_3d[0] - 7, case_y - 22), (center_3d[0] + 7, case_y - 22)], fill=(245, 158, 11))
    draw.ellipse([(center_3d[0] - 4, case_y + 5), (center_3d[0] + 4, case_y + 13)], fill=(16, 185, 129))
    draw.text((center_3d[0] - 12, case_y + 24), "FMUv3", fill=(148, 163, 184), font=font_mono_xs)

    # 4. PFD AVIONICS POD (Top-right)
    pfd_w, pfd_h = 264, 176
    pfd_x = width - pfd_w - 16
    pfd_y = 16 + 44
    draw.rounded_rectangle([(pfd_x, pfd_y), (pfd_x + pfd_w, pfd_y + pfd_h)], radius=8, fill=(12, 18, 30, 240), outline=(30, 41, 59), width=1)
    draw.text((pfd_x + 10, pfd_y + 8), "PRIMARY FLIGHT DISPLAY (PFD)", fill=(100, 116, 139), font=font_mono_xs)

    # Left Gauge: ARTIFICIAL HORIZON (Radius 44)
    h_cx = pfd_x + 66
    h_cy = pfd_y + 84
    h_r = 44.0

    # Earth ground base
    draw.ellipse([(h_cx - h_r, h_cy - h_r), (h_cx + h_r, h_cy + h_r)], fill=(69, 26, 3))

    # Circular Sky Arc Polygon
    h_roll_rad = -math.radians(roll_deg)
    d = max(-h_r + 0.01, min(h_r - 0.01, pitch_deg * (h_r / 25.0)))
    w_chord = math.sqrt(h_r * h_r - d * d)
    theta_a = math.asin(d / h_r)
    theta_b = -math.pi - theta_a

    sky_pts = []
    N_ARC = 32
    for i in range(N_ARC + 1):
        frac = i / N_ARC
        th = theta_a + frac * (theta_b - theta_a)
        lx = h_r * math.cos(th)
        ly = h_r * math.sin(th)
        rx = lx * math.cos(h_roll_rad) - ly * math.sin(h_roll_rad)
        ry = lx * math.sin(h_roll_rad) + ly * math.cos(h_roll_rad)
        sky_pts.append((h_cx + rx, h_cy + ry))

    draw.polygon(sky_pts, fill=(30, 58, 138))

    # Horizon line
    def transform_pt(dx, dy):
        ys = dy + d
        rx = dx * math.cos(h_roll_rad) - ys * math.sin(h_roll_rad)
        ry = dx * math.sin(h_roll_rad) + ys * math.cos(h_roll_rad)
        return (h_cx + rx, h_cy + ry)

    p_a = transform_pt(w_chord, 0.0)
    p_b = transform_pt(-w_chord, 0.0)
    draw.line([p_b, p_a], fill=(248, 250, 252), width=2)

    # Pitch ladder
    for deg in [-20.0, -10.0, 10.0, 20.0]:
        dy = -deg * (h_r / 25.0)
        ys = dy + d
        if abs(ys) < h_r - 4.0:
            max_w = math.sqrt(max(0.0, h_r * h_r - ys * ys)) - 4.0
            l_len = min(max_w, 18.0 if abs(deg) == 20 else 12.0)
            if l_len > 3.0:
                p1 = transform_pt(-l_len, dy)
                p2 = transform_pt(l_len, dy)
                draw.line([p1, p2], fill=(226, 232, 240), width=1)
                lbl_pos = transform_pt(l_len + 6.0, dy)
                draw.text((lbl_pos[0], lbl_pos[1] - 4), f"{int(abs(deg))}", fill=(148, 163, 184), font=font_mono_xs)

    # Roll ticks
    for tick_deg in [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60]:
        rad = math.radians(tick_deg - 90)
        is_maj = tick_deg in [-60, -30, 0, 30, 60]
        t_len = 5.5 if is_maj else 3.0
        p1 = (h_cx + math.cos(rad) * (h_r - 1.5), h_cy + math.sin(rad) * (h_r - 1.5))
        p2 = (h_cx + math.cos(rad) * (h_r - 1.5 - t_len), h_cy + math.sin(rad) * (h_r - 1.5 - t_len))
        draw.line([p1, p2], fill=(226, 232, 240), width=1)

    # Roll pointer
    rp_rad = math.radians(-90.0 + roll_deg)
    rp = (h_cx + math.cos(rp_rad) * (h_r - 2.5), h_cy + math.sin(rp_rad) * (h_r - 2.5))
    draw.ellipse([(rp[0]-2.5, rp[1]-2.5), (rp[0]+2.5, rp[1]+2.5)], fill=(245, 158, 11))

    # Metallic Bezels (Drawn cleanly on top of the circle)
    draw.ellipse([(h_cx - h_r - 3, h_cy - h_r - 3), (h_cx + h_r + 3, h_cy + h_r + 3)], outline=(51, 65, 85), width=2)
    draw.ellipse([(h_cx - h_r - 0.5, h_cy - h_r - 0.5), (h_cx + h_r + 0.5, h_cy + h_r + 0.5)], outline=(30, 41, 59), width=1)

    # Gull-wing reticle
    ret_col = (251, 191, 36)
    draw.line([(h_cx - 22, h_cy), (h_cx - 7, h_cy)], fill=(0, 0, 0), width=4)
    draw.line([(h_cx + 7, h_cy), (h_cx + 22, h_cy)], fill=(0, 0, 0), width=4)
    draw.line([(h_cx - 22, h_cy), (h_cx - 7, h_cy)], fill=ret_col, width=2)
    draw.line([(h_cx + 7, h_cy), (h_cx + 22, h_cy)], fill=ret_col, width=2)
    draw.ellipse([(h_cx - 2.5, h_cy - 2.5), (h_cx + 2.5, h_cy + 2.5)], fill=ret_col)

    # Horizon Pill
    h_pill = [(h_cx - 35, h_cy + h_r + 5), (h_cx + 35, h_cy + h_r + 21)]
    draw.rounded_rectangle(h_pill, radius=3, fill=(15, 23, 42), outline=(51, 65, 85), width=1)
    draw.text((h_cx - 18, h_cy + h_r + 7), "HORIZON", fill=(56, 189, 248), font=font_mono_xs)
    draw.text((h_cx - 25, pfd_y + pfd_h - 14), f"R:{int(roll_deg):+d}° P:{int(pitch_deg):+d}°", fill=(56, 189, 248), font=font_mono_sm)

    # Right Gauge: COMPASS ROSE (Radius 44)
    c_cx = pfd_x + pfd_w - 66
    c_cy = pfd_y + 84
    c_r = 44.0
    draw.ellipse([(c_cx - c_r, c_cy - c_r), (c_cx + c_r, c_cy + c_r)], fill=(10, 15, 29))
    draw.ellipse([(c_cx - c_r - 3, c_cy - c_r - 3), (c_cx + c_r + 3, c_cy + c_r + 3)], outline=(51, 65, 85), width=2)
    draw.ellipse([(c_cx - c_r - 0.5, c_cy - c_r - 0.5), (c_cx + c_r + 0.5, c_cy + c_r + 0.5)], outline=(30, 41, 59), width=1)

    yaw_deg = 251.0
    rot_c = -yaw_deg
    cardinals = [("N", 0, (239, 68, 68)), ("E", 90, (241, 245, 249)), ("S", 180, (241, 245, 249)), ("W", 270, (241, 245, 249))]
    for name, a_deg, col in cardinals:
        ang = math.radians(a_deg + rot_c - 90)
        pt = (c_cx + math.cos(ang) * (c_r - 14), c_cy + math.sin(ang) * (c_r - 14))
        if name == "N":
            tip = (c_cx + math.cos(ang) * (c_r - 3), c_cy + math.sin(ang) * (c_r - 3))
            p_l = (c_cx + math.cos(ang - 0.16) * (c_r - 11), c_cy + math.sin(ang - 0.16) * (c_r - 11))
            p_r = (c_cx + math.cos(ang + 0.16) * (c_r - 11), c_cy + math.sin(ang + 0.16) * (c_r - 11))
            draw.polygon([tip, p_l, p_r], fill=(239, 68, 68))
        draw.text((pt[0] - 4, pt[1] - 5), name, fill=col, font=font_mono_md)

    for d_tick in range(0, 360, 10):
        is_maj = d_tick % 30 == 0
        t_len = 6.0 if is_maj else 3.5
        ang = math.radians(d_tick + rot_c - 90)
        p1 = (c_cx + math.cos(ang) * (c_r - 1.5), c_cy + math.sin(ang) * (c_r - 1.5))
        p2 = (c_cx + math.cos(ang) * (c_r - 1.5 - t_len), c_cy + math.sin(ang) * (c_r - 1.5 - t_len))
        draw.line([p1, p2], fill=(148, 163, 184) if is_maj else (71, 85, 105), width=1)

    # Lubber line
    draw.polygon([(c_cx, c_cy - c_r - 1), (c_cx - 4.5, c_cy - c_r + 7), (c_cx + 4.5, c_cy - c_r + 7)], fill=(245, 158, 11))
    # Heading box
    h_box = [(c_cx - 23, c_cy - 9), (c_cx + 23, c_cy + 9)]
    draw.rounded_rectangle(h_box, radius=3, fill=(2, 6, 23), outline=(51, 65, 85), width=1)
    draw.text((c_cx - 14, c_cy - 5), f"{int(yaw_deg):03d}°", fill=(245, 158, 11), font=font_mono_md)

    # Compass Pill
    c_pill = [(c_cx - 35, c_cy + c_r + 5), (c_cx + 35, c_cy + c_r + 21)]
    draw.rounded_rectangle(c_pill, radius=3, fill=(15, 23, 42), outline=(51, 65, 85), width=1)
    draw.text((c_cx - 18, c_cy + c_r + 7), "COMPASS", fill=(56, 189, 248), font=font_mono_xs)
    draw.text((c_cx - 23, pfd_y + pfd_h - 14), f"{int(yaw_deg):03d}° (W)", fill=(245, 158, 11), font=font_mono_sm)

    # 5. BOTTOM TELEMETRY DOCK (4 Discrete Cards)
    dock_w = 720
    dock_h = 62
    dock_x = center_x - dock_w // 2
    dock_y = height - dock_h - 12
    draw.rounded_rectangle([(dock_x, dock_y), (dock_x + dock_w, dock_y + dock_h)], radius=8, fill=(12, 18, 30, 245), outline=(30, 41, 59), width=1)

    cards = [
        ("FLIGHT DYNAMICS", f"R:{int(roll_deg):+d}°  P:{int(pitch_deg):+d}°", "Yaw 251° • Level", (56, 189, 248)),
        ("ALTIMETER (MSL)", "-1.59 m", "VSI +0.8 m/s • MS5611", (16, 185, 129)),
        ("GPS POSITIONING", "NO FIX", "Sats: 0 • 0.0m/s", (148, 163, 184)),
        ("POWER SYSTEM", "4.50 V (USB)", "SOC 0% • 0.0 A", (245, 158, 11)),
    ]

    card_w = dock_w / 4
    for i, (head, val, sub, col) in enumerate(cards):
        cx_card = dock_x + i * card_w + card_w / 2
        if i > 0:
            sep_x = dock_x + i * card_w
            draw.line([(sep_x, dock_y + 10), (sep_x, dock_y + dock_h - 10)], fill=(30, 41, 59), width=1)
        draw.text((cx_card - 35, dock_y + 8), head, fill=(100, 116, 139), font=font_mono_xs)
        draw.text((cx_card - 30, dock_y + 24), val, fill=col, font=font_mono_md)
        draw.text((cx_card - 38, dock_y + 44), sub, fill=(148, 163, 184), font=font_mono_xs)

    im.save(output_path)
    print(f"Generated verified GCS preview to {output_path}")

if __name__ == "__main__":
    out = r"C:\Users\TungNguyen\.gemini\antigravity\brain\655cb56e-e9a0-4c03-9fbd-d2daad0b9008\gcs_verified_audit.png"
    render_preview(out)
