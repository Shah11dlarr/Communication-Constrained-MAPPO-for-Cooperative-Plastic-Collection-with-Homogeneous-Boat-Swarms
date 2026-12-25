import math
import random
import cv2
import numpy as np

CLASSES = ["plastic_bottle", "plastic_bag", "plastic_wrapper", "rock", "fish"]
CLASS_TO_ID = {c: i for i, c in enumerate(CLASSES)}


def render_water_bg(w: int = 320, h: int = 240, rng: random.Random = None, wave_phase: float = 0.0):
    r = rng or random
    img = np.zeros((h, w, 3), dtype=np.uint8)
    horizon = int(h * r.uniform(0.16, 0.24))

    # Sky gradient (BGR)
    sky_top = np.array([r.randint(215, 245), r.randint(175, 205), r.randint(135, 165)], dtype=np.float32)
    sky_bot = np.array([r.randint(230, 250), r.randint(215, 235), r.randint(195, 215)], dtype=np.float32)
    for y in range(horizon):
        a = y / max(1, horizon)
        img[y, :] = (sky_top * (1 - a) + sky_bot * a).astype(np.uint8)

    # Ocean water gradient (BGR: teal/deep blue)
    wat_top = np.array([r.randint(120, 155), r.randint(85, 115), r.randint(20, 45)], dtype=np.float32)
    wat_bot = np.array([r.randint(75, 110), r.randint(55, 80), r.randint(10, 30)], dtype=np.float32)
    for y in range(horizon, h):
        a = (y - horizon) / max(1, h - horizon)
        row = wat_top * (1 - a) + wat_bot * a
        ripple = 10.0 * math.sin(0.22 * y + wave_phase)
        img[y, :] = np.clip(row + ripple, 0, 255).astype(np.uint8)

    # Wave streaks & specular sun glints
    for _ in range(r.randint(18, 32)):
        wy = r.randint(horizon + 4, h - 4)
        wx = r.randint(0, w - 30)
        wl = r.randint(14, 55)
        col = (r.randint(155, 210), r.randint(130, 180), r.randint(75, 120))
        cv2.line(img, (wx, wy), (min(w - 1, wx + wl), wy), col, 1)

    return img, horizon


def draw_marine_object(img: np.ndarray, cls_name: str, cx: int, cy: int, scale: float, rng: random.Random = None):
    """Draws a marine object and returns clamped bounding box (x1, y1, x2, y2)."""
    r = rng or random
    h, w = img.shape[:2]
    s = max(8, int(round(scale)))
    ang = r.uniform(-35, 35)

    if cls_name == "plastic_bottle":
        # Translucent cyan/white bottle body + bright red/orange cap
        bw, bh = int(s * 1.15), max(5, int(s * 0.45))
        box_pts = cv2.boxPoints(((cx, cy), (bw, bh), ang)).astype(np.int32)
        cv2.fillPoly(img, [box_pts], (245, 235, 210))
        cv2.polylines(img, [box_pts], True, (255, 255, 255), 1)
        rad = math.radians(ang)
        cap_x = int(cx + math.cos(rad) * bw * 0.52)
        cap_y = int(cy + math.sin(rad) * bw * 0.52)
        cv2.circle(img, (cap_x, cap_y), max(2, int(bh * 0.36)), (30, 60, 240), -1)
        x1 = min(int(box_pts[:, 0].min()), cap_x - 3)
        y1 = min(int(box_pts[:, 1].min()), cap_y - 3)
        x2 = max(int(box_pts[:, 0].max()), cap_x + 3)
        y2 = max(int(box_pts[:, 1].max()), cap_y + 3)

    elif cls_name == "plastic_bag":
        # Crinkled bright yellow/white floating polythene bag
        pts = []
        n_pts = 7
        for k in range(n_pts):
            a = 2 * math.pi * k / n_pts
            rad_k = s * r.uniform(0.50, 0.88)
            pts.append([int(cx + math.cos(a) * rad_k), int(cy + math.sin(a) * rad_k * 0.72)])
        pts_arr = np.array(pts, dtype=np.int32)
        bag_col = r.choice([(70, 235, 250), (225, 240, 245), (160, 245, 255)])
        cv2.fillPoly(img, [pts_arr], bag_col)
        cv2.polylines(img, [pts_arr], True, (255, 255, 255), 1)
        # Crinkle crease
        cv2.line(img, tuple(pts_arr[0]), tuple(pts_arr[3]), (170, 190, 200), 1)
        x1, y1 = int(pts_arr[:, 0].min()), int(pts_arr[:, 1].min())
        x2, y2 = int(pts_arr[:, 0].max()), int(pts_arr[:, 1].max())

    elif cls_name == "plastic_wrapper":
        # Vivid magenta/pink or lime foil snack wrapper with metallic stripe
        ww, wh = int(s * 0.95), max(5, int(s * 0.55))
        box_pts = cv2.boxPoints(((cx, cy), (ww, wh), ang)).astype(np.int32)
        wrap_col = r.choice([(185, 65, 245), (210, 90, 255), (80, 120, 255)])
        cv2.fillPoly(img, [box_pts], wrap_col)
        cv2.line(img, tuple(box_pts[0]), tuple(box_pts[2]), (245, 245, 255), 2)
        cv2.polylines(img, [box_pts], True, (40, 20, 90), 1)
        x1, y1 = int(box_pts[:, 0].min()), int(box_pts[:, 1].min())
        x2, y2 = int(box_pts[:, 0].max()), int(box_pts[:, 1].max())

    elif cls_name == "rock":
        # Dark rugged charcoal/brown obstacle rock protruding above water with white foam ring
        rw, rh = int(s * 1.15), int(s * 0.85)
        cv2.ellipse(img, (cx, cy + int(rh * 0.35)), (int(rw * 0.95), max(3, int(rh * 0.35))), 0, 0, 360, (220, 230, 235), 1)
        pts = np.array([
            [cx - rw, cy + int(rh * 0.4)],
            [cx - int(rw * 0.75), cy - int(rh * 0.45)],
            [cx - int(rw * 0.1), cy - int(rh * 0.85)],
            [cx + int(rw * 0.65), cy - int(rh * 0.5)],
            [cx + rw, cy + int(rh * 0.38)],
            [cx + int(rw * 0.3), cy + int(rh * 0.55)],
            [cx - int(rw * 0.4), cy + int(rh * 0.52)],
        ], dtype=np.int32)
        cv2.fillPoly(img, [pts], (55, 62, 72))
        cv2.fillPoly(img, [pts[:4]], (82, 90, 102))
        cv2.polylines(img, [pts], True, (30, 35, 42), 1)
        x1, y1 = int(pts[:, 0].min()), int(pts[:, 1].min())
        x2, y2 = int(pts[:, 0].max()), int(pts[:, 1].max())

    else:  # fish
        # Streamlined orange/coral fish with distinct V-tail and dark eye
        fw, fh = int(s * 0.90), max(4, int(s * 0.42))
        cv2.ellipse(img, (cx, cy), (fw, fh), 0, 0, 360, (35, 145, 255), -1)
        cv2.ellipse(img, (cx, cy), (fw, fh), 0, 0, 360, (20, 85, 195), 1)
        tail = np.array([
            [cx - fw + 1, cy],
            [cx - int(fw * 1.65), cy - int(fh * 0.95)],
            [cx - int(fw * 1.65), cy + int(fh * 0.95)],
        ], dtype=np.int32)
        cv2.fillPoly(img, [tail], (25, 115, 235))
        cv2.circle(img, (cx + int(fw * 0.55), cy - max(1, int(fh * 0.2))), max(1, int(fh * 0.22)), (15, 15, 15), -1)
        x1 = cx - int(fw * 1.65)
        y1 = cy - max(fh, int(fh * 0.95))
        x2 = cx + fw
        y2 = cy + max(fh, int(fh * 0.95))

    x1, y1 = max(0, x1 - 2), max(0, y1 - 2)
    x2, y2 = min(w - 1, x2 + 2), min(h - 1, y2 + 2)
    return x1, y1, x2, y2
