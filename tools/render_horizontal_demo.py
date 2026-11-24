import math
from PIL import Image, ImageDraw, ImageFont

def render_horizontal_full(output_path):
    width, height = 1280, 720
    im = Image.new('RGBA', (width, height), (8, 11, 17, 255))
    draw = ImageDraw.Draw(im)

    try:
        font_mono_lg = ImageFont.truetype("consola.ttf", 13)
        font_mono_md = ImageFont.truetype("consola.ttf", 11)
        font_mono_sm = ImageFont.truetype("consola.ttf", 9)
    except:
        font_mono_lg = ImageFont.load_default()
        font_mono_md = font_mono_lg
        font_mono_sm = font_mono_lg

    center = (width // 2, height // 2 + 15)

    # Low Elevation (16°) + Side-Rear Azimuth (18°) = True Horizontal Ground-Level Eye Perspective
    elev_deg = 16.0
    azim_deg = 18.0

    elev = math.radians(elev_deg)
    azim = math.radians(azim_deg)
    cos_e, sin_e = math.cos(elev), math.sin(elev)
    cos_a, sin_a = math.cos(azim), math.sin(azim)

    # Drone orientation
    roll_deg = 0.0
    pitch_deg = 0.0
    roll_rad = math.radians(roll_deg)
    pitch_rad = math.radians(pitch_deg)

    cos_p, sin_p = math.cos(pitch_rad), math.sin(pitch_rad)
    cos_r, sin_r = math.cos(roll_rad), math.sin(roll_rad)

    def project(bx, by, bz):
        # 1. Pitch around Y
        x1 = bx * cos_p + bz * sin_p
        y1 = by
        z1 = -bx * sin_p + bz * cos_p
        
        # 2. Roll around X
        x2 = x1
        y2 = y1 * cos_r - z1 * sin_r
        z2 = y1 * sin_r + z1 * cos_r
        
        # 3. Camera Azimuth rotation
        x_cam = x2 * cos_a + y2 * sin_a
        y_cam = -x2 * sin_a + y2 * cos_a
        z_cam = z2
        
        # 4. Camera Elevation projection
        sx = center[0] + y_cam
        sy = center[1] - (x_cam * sin_e - z_cam * cos_e)
        return (sx, sy)

    # Tactical Perspective Ground Grid (Z = 28.0)
    for gy in range(-360, 361, 90):
        p1 = project(360, gy, 28.0)
        p2 = project(-360, gy, 28.0)
        draw.line([p1, p2], fill=(30, 41, 59, 40), width=1)
    for gx in range(-360, 361, 90):
        p1 = project(gx, -360, 28.0)
        p2 = project(gx, 360, 28.0)
        draw.line([p1, p2], fill=(30, 41, 59, 40), width=1)

    # Ambient ground shadow under quadcopter
    sh_c = project(0, 0, 28.0)
    draw.ellipse([(sh_c[0] - 210, sh_c[1] - 50), (sh_c[0] + 210, sh_c[1] + 50)], fill=(5, 8, 14, 180))

    # Scale drone arm span = 175px
    arm = 175.0
    p_m1 = project(arm, arm, 0.0)   # FR
    p_m2 = project(-arm, -arm, 0.0) # RL
    p_m3 = project(arm, -arm, 0.0)  # FL
    p_m4 = project(-arm, arm, 0.0)  # RR

    # Carbon-fiber boom arms (Truss shading)
    for p_a, p_b in [(p_m3, p_m4), (p_m2, p_m1)]:
        draw.line([p_a, p_b], fill=(19, 26, 38), width=14)
        draw.line([p_a, p_b], fill=(31, 41, 61), width=8)
        draw.line([p_a, p_b], fill=(56, 189, 248), width=2)

    # 4 Landing Legs extending down to ground (Z = 28.0)
    for m_pos, (bx, by) in [(p_m1, (arm, arm)), (p_m2, (-arm, -arm)), (p_m3, (arm, -arm)), (p_m4, (-arm, arm))]:
        foot = project(bx, by, 28.0)
        draw.line([m_pos, foot], fill=(51, 65, 85), width=3)
        draw.ellipse([(foot[0]-6, foot[1]-3), (foot[0]+6, foot[1]+3)], fill=(15, 23, 42))

    # Carbon fuselage baseplate
    f_w, f_l = 48.0, 68.0
    base_pts = [
        project(f_l, f_w, 0.0),
        project(-f_l, f_w, 0.0),
        project(-f_l, -f_w, 0.0),
        project(f_l, -f_w, 0.0)
    ]
    draw.polygon(base_pts, fill=(12, 18, 30), outline=(30, 41, 59))

    # Pixhawk 2.4.8 Extruded 3D casing (Height h = -16.0)
    fc_w, fc_l, fc_h = 34.0, 50.0, -16.0
    top_c = [
        project(fc_l, fc_w, fc_h),
        project(-fc_l, fc_w, fc_h),
        project(-fc_l, -fc_w, fc_h),
        project(fc_l, -fc_w, fc_h)
    ]
    bot_c = [
        project(fc_l, fc_w, 0.0),
        project(-fc_l, fc_w, 0.0),
        project(-fc_l, -fc_w, 0.0),
        project(fc_l, -fc_w, 0.0)
    ]

    # Shaded side walls
    draw.polygon([bot_c[3], bot_c[0], top_c[0], top_c[3]], fill=(16, 22, 34), outline=(30, 41, 59))
    draw.polygon([bot_c[0], bot_c[1], top_c[1], top_c[0]], fill=(10, 15, 24), outline=(30, 41, 59))
    draw.polygon([bot_c[2], bot_c[3], top_c[3], top_c[2]], fill=(18, 26, 38), outline=(30, 41, 59))
    draw.polygon([bot_c[1], bot_c[2], top_c[2], top_c[1]], fill=(14, 20, 31), outline=(30, 41, 59))

    # 3D Top Deck Plate
    draw.polygon(top_c, fill=(22, 32, 48), outline=(51, 65, 85))

    # Forward Nose Chevron Arrow
    arr_tip = project(fc_l - 12.0, 0.0, fc_h - 0.5)
    arr_left = project(fc_l - 26.0, -9.0, fc_h - 0.5)
    arr_right = project(fc_l - 26.0, 9.0, fc_h - 0.5)
    draw.polygon([arr_tip, arr_left, arr_right], fill=(245, 158, 11))

    # Heartbeat LED
    led_pt = project(-2.0, 0.0, fc_h - 0.5)
    draw.ellipse([(led_pt[0]-4, led_pt[1]-4), (led_pt[0]+4, led_pt[1]+4)], fill=(16, 185, 129))

    # FMUv3 Label
    lbl_pt = project(-22.0, 0.0, fc_h - 0.5)
    draw.text((lbl_pt[0] - 14, lbl_pt[1] - 5), "FMUv3", fill=(148, 163, 184), font=font_mono_sm)

    # Motors with perspective horizontal rotor sweep discs
    motors = [
        (p_m1, (arm, arm), "M1", True, True, True),
        (p_m2, (-arm, -arm), "M2", False, False, True),
        (p_m3, (arm, -arm), "M3", True, False, False),
        (p_m4, (-arm, arm), "M4", False, True, False),
    ]

    for pos, (bx, by), label, is_front, is_starboard, is_cw in motors:
        top_m = project(bx, by, -10.0)
        bot_m = project(bx, by, 0.0)
        draw.line([bot_m, top_m], fill=(51, 65, 85), width=14)
        draw.line([bot_m, top_m], fill=(19, 28, 46), width=10)

        # Perspective Horizontal Rotor Disc (flat ellipse 84px x 22px)
        px, py = int(top_m[0]), int(top_m[1])
        rx, ry = 42, 12
        draw.ellipse([(px - rx, py - ry), (px + rx, py + ry)], fill=(56, 189, 248, 16), outline=(56, 189, 248, 55), width=1)
        draw.ellipse([(px - 16, py - 6), (px + 16, py + 6)], fill=(15, 23, 42), outline=(51, 65, 85), width=1)

        # Direction text
        dir_text = "CW" if is_cw else "CCW"
        dir_col = (56, 189, 248) if is_cw else (148, 163, 184)
        draw.text((px - 8, py - 24), dir_text, fill=dir_col, font=font_mono_sm)

        # FAA Nav Light
        light_col = (16, 185, 129) if is_front and is_starboard else ((239, 68, 68) if is_front else (248, 250, 252))
        draw.ellipse([(px - 3, py + 9), (px + 3, py + 15)], fill=light_col)

        # Label
        lbl_col = (56, 189, 248) if is_front else (248, 250, 252)
        draw.text((px - 7, py - 6), label, fill=lbl_col, font=font_mono_md)

    im.save(output_path)
    print(f"Saved horizontal view test to {output_path}")

if __name__ == "__main__":
    out = r"C:\Users\TungNguyen\.gemini\antigravity\brain\655cb56e-e9a0-4c03-9fbd-d2daad0b9008\preview_horizontal_view.png"
    render_horizontal_full(out)
