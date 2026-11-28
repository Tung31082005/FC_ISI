import math
from PIL import Image, ImageDraw, ImageFont

def render_3d_attitude_demo(output_path):
    width, height = 1280, 720
    im = Image.new("RGBA", (width, height), (8, 11, 17, 255))
    draw = ImageDraw.Draw(im)

    try:
        font_lg = ImageFont.truetype("consola.ttf", 14)
        font_md = ImageFont.truetype("consola.ttf", 11)
        font_sm = ImageFont.truetype("consola.ttf", 9)
    except:
        font_lg = ImageFont.load_default()
        font_md = font_lg
        font_sm = font_lg

    # Demo at roll = +22 deg, pitch = +12 deg (Nose up and banked right)
    roll_deg = 22.0
    pitch_deg = 12.0
    roll_rad = math.radians(roll_deg)
    pitch_rad = math.radians(pitch_deg)

    center_3d = (width // 2, height // 2 - 10)
    elev_rad = math.radians(35.0)
    cos_elev = math.cos(elev_rad)
    sin_elev = math.sin(elev_rad)

    cos_p = math.cos(pitch_rad)
    sin_p = math.sin(pitch_rad)
    cos_r = math.cos(roll_rad)
    sin_r = math.sin(roll_rad)

    def project_3d(bx, by, bz):
        x1 = bx * cos_p + bz * sin_p
        y1 = by
        z1 = -bx * sin_p + bz * cos_p

        x2 = x1
        y2 = y1 * cos_r - z1 * sin_r
        z2 = y1 * sin_r + z1 * cos_r

        sx = center_3d[0] + y2
        sy = center_3d[1] - (x2 * cos_elev - z2 * sin_elev)
        return (sx, sy)

    # Concentric ground circles
    for r in [90, 180, 270]:
        draw.ellipse([(center_3d[0] - r, center_3d[1] + 30 - r), (center_3d[0] + r, center_3d[1] + 30 + r)], outline=(30, 41, 59, 40), width=1)

    # Boom arms
    arm = 145.0
    p_m1 = project_3d(arm, arm, 0.0)
    p_m2 = project_3d(-arm, -arm, 0.0)
    p_m3 = project_3d(arm, -arm, 0.0)
    p_m4 = project_3d(-arm, arm, 0.0)

    for p_a, p_b in [(p_m3, p_m4), (p_m2, p_m1)]:
        draw.line([p_a, p_b], fill=(19, 26, 38), width=14)
        draw.line([p_a, p_b], fill=(31, 41, 61), width=8)
        draw.line([p_a, p_b], fill=(56, 189, 248), width=2)

    # 1. 3D Carbon-Fiber Baseplate
    f_w, f_l = 42.0, 58.0
    base_pts = [
        project_3d(f_l, f_w, 0.0),
        project_3d(-f_l, f_w, 0.0),
        project_3d(-f_l, -f_w, 0.0),
        project_3d(f_l, -f_w, 0.0)
    ]
    draw.polygon(base_pts, fill=(12, 18, 30), outline=(30, 41, 59))

    # 2. 3D Extruded Pixhawk 2.4.8 Casing (Height = 10px)
    fc_w, fc_l, fc_h = 30.0, 44.0, -10.0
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

    # Shaded side skirts
    draw.polygon([bot_c[3], bot_c[0], top_c[0], top_c[3]], fill=(16, 22, 34), outline=(30, 41, 59))
    draw.polygon([bot_c[0], bot_c[1], top_c[1], top_c[0]], fill=(10, 15, 24), outline=(30, 41, 59))
    draw.polygon([bot_c[2], bot_c[3], top_c[3], top_c[2]], fill=(18, 26, 38), outline=(30, 41, 59))
    draw.polygon([bot_c[1], bot_c[2], top_c[2], top_c[1]], fill=(14, 20, 31), outline=(30, 41, 59))

    # 3D Top deck
    draw.polygon(top_c, fill=(22, 32, 48), outline=(51, 65, 85))

    # 3. 3D Forward Nose Chevron Arrow
    arr_tip = project_3d(fc_l - 12.0, 0.0, fc_h - 0.5)
    arr_left = project_3d(fc_l - 24.0, -8.0, fc_h - 0.5)
    arr_right = project_3d(fc_l - 24.0, 8.0, fc_h - 0.5)
    draw.polygon([arr_tip, arr_left, arr_right], fill=(245, 158, 11))

    # 4. LED
    led_pt = project_3d(-2.0, 0.0, fc_h - 0.5)
    draw.ellipse([(led_pt[0]-4, led_pt[1]-4), (led_pt[0]+4, led_pt[1]+4)], fill=(16, 185, 129))

    # 5. FMUv3 Label
    lbl_pt = project_3d(-20.0, 0.0, fc_h - 0.5)
    draw.text((lbl_pt[0] - 12, lbl_pt[1] - 5), "FMUv3", fill=(148, 163, 184), font=font_sm)

    # 6. Motor Pods
    motors = [
        (p_m1, "M1", True, True, False),
        (p_m2, "M2", False, False, False),
        (p_m3, "M3", True, False, True),
        (p_m4, "M4", False, True, True),
    ]
    for pos, label, is_front, is_starboard, is_cw in motors:
        px, py = int(pos[0]), int(pos[1])
        draw.ellipse([(px - 36, py - 36), (px + 36, py + 36)], fill=(56, 189, 248, 12), outline=(56, 189, 248, 45), width=1)
        draw.ellipse([(px - 18, py - 18), (px + 18, py + 18)], fill=(19, 28, 46), outline=(51, 65, 85), width=2)
        draw.ellipse([(px - 14, py - 14), (px + 14, py + 14)], fill=(15, 23, 42))

        dir_text = "CW" if is_cw else "CCW"
        dir_col = (56, 189, 248) if is_cw else (148, 163, 184)
        draw.text((px - 8, py - 28), dir_text, fill=dir_col, font=font_sm)

        light_col = (16, 185, 129) if is_front and is_starboard else ((239, 68, 68) if is_front else (248, 250, 252))
        ly = py - 14 if is_front else py + 14
        draw.ellipse([(px - 3, ly - 3), (px + 3, ly + 3)], fill=light_col)

        lbl_col = (56, 189, 248) if is_front else (248, 250, 252)
        draw.text((px - 6, py - 6), label, fill=lbl_col, font=font_md)

    im.save(output_path)
    print(f"Saved 3D attitude demo to {output_path}")

if __name__ == "__main__":
    out = r"C:\Users\TungNguyen\.gemini\antigravity\brain\655cb56e-e9a0-4c03-9fbd-d2daad0b9008\preview_3d_attitude.png"
    render_3d_attitude_demo(out)
