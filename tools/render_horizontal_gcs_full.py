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

    # Filter Mode Selector Badge
    filter_rect = [(215, 11), (307, 33)]
    draw.rounded_rectangle(filter_rect, radius=3, fill=(19, 28, 46), outline=(2, 132, 199), width=1)
    draw.text((226, 16), "⚡ BALANCED", fill=(56, 189, 248), font=font_mono_sm)

    # Tare Yaw Button
    tare_rect = [(317, 11), (395, 33)]
    draw.rounded_rectangle(tare_rect, radius=3, fill=(19, 28, 46), outline=(51, 65, 85), width=1)
    draw.text((326, 16), "⟲ TARE YAW", fill=(148, 163, 184), font=font_mono_sm)

    # Link Status Pill
    conn_rect = [(405, 11), (525, 33)]
    draw.rounded_rectangle(conn_rect, radius=3, fill=(6, 46, 32), outline=(5, 150, 105), width=1)
    draw.ellipse([(414, 18), (422, 26)], fill=(16, 185, 129))
    draw.text((428, 16), "COM38 • 57k", fill=(226, 232, 240), font=font_mono_sm)

    # Arming Chip
    arm_rect = [(535, 11), (615, 33)]
    draw.rounded_rectangle(arm_rect, radius=3, fill=(69, 26, 3), outline=(245, 158, 11), width=1)
    draw.text((552, 16), "DISARMED", fill=(254, 243, 199), font=font_mono_sm)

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

    # 3. CENTRAL 3D UAV VIEWPORT (EYE-LEVEL HORIZONTAL PERSPECTIVE)
    center_x = (width + 58) // 2
    center_y = height // 2 + 15
    center_3d = (center_x, center_y)

    # Camera Elevation 16.0° + Azimuth 18.0°
    elev_deg = 16.0
    azim_deg = 18.0
    elev = math.radians(elev_deg)
    azim = math.radians(azim_deg)
    cos_e, sin_e = math.cos(elev), math.sin(elev)
    cos_a, sin_a = math.cos(azim), math.sin(azim)

    # Attitude angles (Yaw rotated 35° clockwise to show head turning!)
    roll_deg = -0.5
    pitch_deg = 1.0
    yaw_deg = 35.0
    roll_rad = math.radians(roll_deg)
    pitch_rad = math.radians(pitch_deg)
    yaw_rad = math.radians(yaw_deg)

    cos_y, sin_y = math.cos(yaw_rad), math.sin(yaw_rad)
    cos_p, sin_p = math.cos(pitch_rad), math.sin(pitch_rad)
    cos_r, sin_r = math.cos(roll_rad), math.sin(roll_rad)

    def project_3d(bx, by, bz):
        # 1. Roll around X
        x1 = bx
        y1 = by * cos_r - bz * sin_r
        z1 = by * sin_r + bz * cos_r
        # 2. Pitch around Y
        x2 = x1 * cos_p + z1 * sin_p
        y2 = y1
        z2 = -x1 * sin_p + z1 * cos_p
        # 3. Yaw around Z (Turn head/heading!)
        x3 = x2 * cos_y - y2 * sin_y
        y3 = x2 * sin_y + y2 * cos_y
        z3 = z2
        # 4. Camera Azimuth rotation
        x_cam = x3 * cos_a + y3 * sin_a
        y_cam = -x3 * sin_a + y3 * cos_a
        z_cam = z3
        # 5. Camera Elevation projection
        sx = center_3d[0] + y_cam
        sy = center_3d[1] - (x_cam * sin_e - z_cam * cos_e)
        return (sx, sy)

    def project_ground(gx, gy, gz):
        x_cam = gx * cos_a + gy * sin_a
        y_cam = -gx * sin_a + gy * cos_a
        z_cam = gz
        sx = center_3d[0] + y_cam
        sy = center_3d[1] - (x_cam * sin_e - z_cam * cos_e)
        return (sx, sy)

    # Alpha composite layer for translucent grid, shadow, and rotor sweeps
    overlay = Image.new("RGBA", (width, height), (0, 0, 0, 0))
    ov_draw = ImageDraw.Draw(overlay)

    # Tactical Perspective Ground Grid at Z = 28.0 (Landing surface)
    grid_spacing = 90.0
    grid_range = 360.0
    gy = -grid_range
    while gy <= grid_range + 0.1:
        p1 = project_ground(grid_range, gy, 28.0)
        p2 = project_ground(-grid_range, gy, 28.0)
        ov_draw.line([p1, p2], fill=(30, 41, 59, 50), width=1)
        gy += grid_spacing

    gx = -grid_range
    while gx <= grid_range + 0.1:
        p1 = project_ground(gx, -grid_range, 28.0)
        p2 = project_ground(gx, grid_range, 28.0)
        ov_draw.line([p1, p2], fill=(30, 41, 59, 50), width=1)
        gx += grid_spacing

    # Ambient Ground Contact Shadow
    sh_pts = []
    for i in range(16):
        th = i * math.tau / 16.0
        sh_pts.append(project_ground(210.0 * math.cos(th), 210.0 * math.sin(th), 28.0))
    ov_draw.polygon(sh_pts, fill=(5, 8, 14, 180))

    im.alpha_composite(overlay)
    draw = ImageDraw.Draw(im)

    # Quad-X Motor Endpoints (Arm span = 175px)
    arm_span = 175.0
    p_m1 = project_3d(arm_span, arm_span, 0.0)   # FR
    p_m2 = project_3d(-arm_span, -arm_span, 0.0) # RL
    p_m3 = project_3d(arm_span, -arm_span, 0.0)  # FL
    p_m4 = project_3d(-arm_span, arm_span, 0.0)  # RR

    # Carbon-Fiber Boom Arms (Dual-truss structural shading)
    for p_a, p_b in [(p_m3, p_m4), (p_m2, p_m1)]:
        draw.line([p_a, p_b], fill=(19, 26, 38), width=14)
        draw.line([p_a, p_b], fill=(31, 41, 61), width=8)
        draw.line([p_a, p_b], fill=(56, 189, 248), width=2)

    # 4 Landing Gear Skids/Legs extending down to ground plane (bz = 28.0)
    for bx, by in [(arm_span, arm_span), (-arm_span, -arm_span), (arm_span, -arm_span), (-arm_span, arm_span)]:
        leg_top = project_3d(bx, by, 0.0)
        leg_foot = project_3d(bx, by, 28.0)
        draw.line([leg_top, leg_foot], fill=(51, 65, 85), width=3)
        draw.ellipse([(leg_foot[0]-3, leg_foot[1]-2), (leg_foot[0]+3, leg_foot[1]+2)], fill=(15, 23, 42))

    # Fuselage Baseplate
    f_w, f_l = 48.0, 68.0
    base_pts = [
        project_3d(f_l, f_w, 0.0),
        project_3d(-f_l, f_w, 0.0),
        project_3d(-f_l, -f_w, 0.0),
        project_3d(f_l, -f_w, 0.0)
    ]
    draw.polygon(base_pts, fill=(12, 18, 30), outline=(30, 41, 59))

    # Pixhawk 2.4.8 Extruded Box (Height = 16px)
    fc_w, fc_l, fc_h = 34.0, 50.0, -16.0
    top_c = [
        project_3d(fc_l, fc_w, fc_h),
        project_3d(-fc_l, fc_w, fc_h),
        project_3d(-fc_l, -fc_w, fc_h),
        project_3d(fc_l, -fc_w, fc_h)
    ]
    bot_c = [
        project_3d(fc_l, fc_w, 0.0),
        project_3d(-fc_l, fc_w, 0.0),
        project_3d(-fc_l, -fc_w, 0.0),
        project_3d(fc_l, -fc_w, 0.0)
    ]

    # Shaded side walls
    draw.polygon([bot_c[3], bot_c[0], top_c[0], top_c[3]], fill=(16, 22, 34), outline=(30, 41, 59))
    draw.polygon([bot_c[0], bot_c[1], top_c[1], top_c[0]], fill=(10, 15, 24), outline=(30, 41, 59))
    draw.polygon([bot_c[2], bot_c[3], top_c[3], top_c[2]], fill=(18, 26, 38), outline=(30, 41, 59))
    draw.polygon([bot_c[1], bot_c[2], top_c[2], top_c[1]], fill=(14, 20, 31), outline=(30, 41, 59))

    # Top Deck
    draw.polygon(top_c, fill=(22, 32, 48), outline=(51, 65, 85))

    # Nose Chevron
    arr_tip = project_3d(fc_l - 12.0, 0.0, fc_h - 0.5)
    arr_left = project_3d(fc_l - 26.0, -9.0, fc_h - 0.5)
    arr_right = project_3d(fc_l - 26.0, 9.0, fc_h - 0.5)
    draw.polygon([arr_tip, arr_left, arr_right], fill=(245, 158, 11))

    # Heartbeat LED
    led_pt = project_3d(-2.0, 0.0, fc_h - 0.5)
    draw.ellipse([(led_pt[0]-4, led_pt[1]-4), (led_pt[0]+4, led_pt[1]+4)], fill=(16, 185, 129))

    # FMUv3 Label
    lbl_pt = project_3d(-22.0, 0.0, fc_h - 0.5)
    draw.text((lbl_pt[0] - 14, lbl_pt[1] - 5), "FMUv3", fill=(148, 163, 184), font=font_mono_xs)

    # Motors & Horizontal Perspective Rotor Discs
    motors = [
        (arm_span, arm_span, "M1", True, True, True),
        (-arm_span, -arm_span, "M2", False, False, True),
        (arm_span, -arm_span, "M3", True, False, False),
        (-arm_span, arm_span, "M4", False, True, False),
    ]

    rotor_overlay = Image.new("RGBA", (width, height), (0, 0, 0, 0))
    rot_draw = ImageDraw.Draw(rotor_overlay)

    for bx, by, label, is_front, is_starboard, is_cw in motors:
        bot_m = project_3d(bx, by, 0.0)
        top_m = project_3d(bx, by, -10.0)

        # Vertical Stator Cylinder
        draw.line([bot_m, top_m], fill=(51, 65, 85), width=14)
        draw.line([bot_m, top_m], fill=(19, 28, 46), width=10)

        # 3D Projected Rotor Sweep Disc (Perspective Ellipse)
        disc_pts = []
        for i in range(16):
            th = i * math.tau / 16.0
            disc_pts.append(project_3d(bx + 42.0 * math.cos(th), by + 42.0 * math.sin(th), -10.0))
        rot_draw.polygon(disc_pts, fill=(56, 189, 248, 25), outline=(56, 189, 248, 65))

        # Motor Hub Cap
        hub_pts = []
        for i in range(12):
            th = i * math.tau / 12.0
            hub_pts.append(project_3d(bx + 16.0 * math.cos(th), by + 16.0 * math.sin(th), -10.0))
        draw.polygon(hub_pts, fill=(15, 23, 42), outline=(51, 65, 85))

        # Direction text
        dir_text = "CW" if is_cw else "CCW"
        dir_col = (56, 189, 248) if is_cw else (148, 163, 184)
        draw.text((top_m[0] - 8, top_m[1] - 22), dir_text, fill=dir_col, font=font_mono_xs)

        # FAA Nav Light
        nav_col = (16, 185, 129) if is_front and is_starboard else ((239, 68, 68) if is_front else (248, 250, 252))
        draw.ellipse([(top_m[0]-3, top_m[1]+10), (top_m[0]+3, top_m[1]+14)], fill=nav_col)

        # Label
        lbl_col = (56, 189, 248) if is_front else (248, 250, 252)
        draw.text((top_m[0] - 7, top_m[1] - 5), label, fill=lbl_col, font=font_mono_sm)

    im.alpha_composite(rotor_overlay)
    draw = ImageDraw.Draw(im)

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

    # Aircraft Reticle
    draw.line([(h_cx - 16, h_cy), (h_cx - 5, h_cy)], fill=(245, 158, 11), width=2)
    draw.line([(h_cx + 5, h_cy), (h_cx + 16, h_cy)], fill=(245, 158, 11), width=2)
    draw.ellipse([(h_cx - 2, h_cy - 2), (h_cx + 2, h_cy + 2)], fill=(245, 158, 11))

    # Horizon Bezel & Labels
    draw.ellipse([(h_cx - h_r, h_cy - h_r), (h_cx + h_r, h_cy + h_r)], outline=(51, 65, 85), width=2)
    draw.rounded_rectangle([(h_cx - 30, pfd_y + 138), (h_cx + 30, pfd_y + 154)], radius=4, fill=(19, 28, 46), outline=(30, 41, 59), width=1)
    draw.text((h_cx - 20, pfd_y + 141), "HORIZON", fill=(56, 189, 248), font=font_mono_xs)
    draw.text((h_cx - 28, pfd_y + 158), f"R:{int(roll_deg)}°  P:{int(pitch_deg)}°", fill=(56, 189, 248), font=font_mono_xs)

    # Right Gauge: COMPASS ROSE (Radius 44)
    c_cx = pfd_x + pfd_w - 66
    c_cy = pfd_y + 84
    c_r = 44.0
    yaw_deg = 251.0

    draw.ellipse([(c_cx - c_r, c_cy - c_r), (c_cx + c_r, c_cy + c_r)], fill=(11, 15, 25), outline=(51, 65, 85), width=2)

    # Compass ticks and labels
    for deg in range(0, 360, 30):
        angle = math.radians(deg - yaw_deg - 90)
        p1 = (c_cx + math.cos(angle) * (c_r - 4), c_cy + math.sin(angle) * (c_r - 4))
        p2 = (c_cx + math.cos(angle) * c_r, c_cy + math.sin(angle) * c_r)
        draw.line([p1, p2], fill=(100, 116, 139), width=1)

    for name, deg, col in [("N", 0, (239, 68, 68)), ("E", 90, (241, 245, 249)), ("S", 180, (241, 245, 249)), ("W", 270, (241, 245, 249))]:
        angle = math.radians(deg - yaw_deg - 90)
        tx = c_cx + math.cos(angle) * (c_r - 12)
        ty = c_cy + math.sin(angle) * (c_r - 12)
        draw.text((tx - 4, ty - 5), name, fill=col, font=font_mono_xs)

    # Lubber Line (Top Gold Pointer)
    draw.polygon([(c_cx, c_cy - c_r - 2), (c_cx - 5, c_cy - c_r + 6), (c_cx + 5, c_cy - c_r + 6)], fill=(245, 158, 11))

    # Center Heading Readout
    draw.rounded_rectangle([(c_cx - 20, c_cy - 8), (c_cx + 20, c_cy + 8)], radius=3, fill=(11, 15, 25), outline=(30, 41, 59), width=1)
    draw.text((c_cx - 14, c_cy - 5), f"{int(yaw_deg)}°", fill=(245, 158, 11), font=font_mono_sm)

    draw.rounded_rectangle([(c_cx - 30, pfd_y + 138), (c_cx + 30, pfd_y + 154)], radius=4, fill=(19, 28, 46), outline=(30, 41, 59), width=1)
    draw.text((c_cx - 20, pfd_y + 141), "COMPASS", fill=(56, 189, 248), font=font_mono_xs)
    draw.text((c_cx - 24, pfd_y + 158), f"{int(yaw_deg)}° (W)", fill=(245, 158, 11), font=font_mono_xs)

    # 5. BOTTOM TELEMETRY DOCK
    dock_w = 640
    dock_h = 72
    dock_x = (width + 58 - dock_w) // 2
    dock_y = height - dock_h - 16
    draw.rounded_rectangle([(dock_x, dock_y), (dock_x + dock_w, dock_y + dock_h)], radius=8, fill=(12, 18, 30, 245), outline=(30, 41, 59), width=1)

    cards = [
        ("ATTITUDE", "R:-0°  P:+1°", "Yaw 251° (W)", (56, 189, 248)),
        ("ALTITUDE", "-1.59 m", "VSI +0.0 m/s", (16, 185, 129)),
        ("NAVIGATION", "NO FIX", "Sats: 0 • 0.0m/s", (148, 163, 184)),
        ("POWER", "4.50 V", "SOC 0% • 0.0A", (245, 158, 11)),
    ]

    card_w = dock_w // 4
    for idx, (title, val, sub, col) in enumerate(cards):
        cx = dock_x + idx * card_w + card_w // 2
        draw.text((cx - 22, dock_y + 10), title, fill=(100, 116, 139), font=font_mono_xs)
        draw.text((cx - 28, dock_y + 26), val, fill=col, font=font_mono_md)
        draw.text((cx - 32, dock_y + 48), sub, fill=(100, 116, 139), font=font_mono_xs)
        if idx < 3:
            sep_x = dock_x + (idx + 1) * card_w
            draw.line([(sep_x, dock_y + 12), (sep_x, dock_y + dock_h - 12)], fill=(30, 41, 59), width=1)

    im.save(output_path)
    print(f"Saved complete horizontal GCS preview to {output_path}")

if __name__ == "__main__":
    out = r"C:\Users\TungNguyen\.gemini\antigravity\brain\655cb56e-e9a0-4c03-9fbd-d2daad0b9008\preview_horizontal_gcs.png"
    render_preview(out)
