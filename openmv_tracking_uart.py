import sensor, image, time
from pyb import UART

# =====================================
# 1) Camera init
# =====================================
sensor.reset()
sensor.set_pixformat(sensor.GRAYSCALE)
sensor.set_framesize(sensor.QVGA)  # 320x240
sensor.skip_frames(time=2000)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)

# Optional: freeze exposure after settling to reduce threshold jitter.
FREEZE_EXPOSURE = False

clock = time.clock()

IMG_W = 320
IMG_H = 240
IMG_CX = IMG_W // 2
IMG_CY = IMG_H // 2

# =====================================
# 2) UART init
# =====================================
uart = UART(3, 115200)
SEND_LEGACY_T = False  # IBVS mode: M packet only; set True for fallback.

# =====================================
# 3) ROI and detection params
# =====================================
# Preset switch:
# - "bright": existing bright-environment tuned params
# - "dark":   low-light tuned params
# - "auto":   decide once at boot by ROI brightness
ENV_PRESET = "dark"
AUTO_DARK_MEAN_THRESHOLD = 78
AUTO_SAMPLE_FRAMES = 6

ROI_X = 40
ROI_Y = 30
ROI_W = 240
ROI_H = 180
ROI_FULL = (ROI_X, ROI_Y, ROI_W, ROI_H)

PIXELS_THRESHOLD = 150
AREA_THRESHOLD = 150

MIN_PIXELS_SEARCH = 220
MIN_PIXELS_TRACK = 140
MAX_PIXELS = 14000

RATIO_MIN_SEARCH = 0.60
RATIO_MAX_SEARCH = 1.80
RATIO_MIN_TRACK = 0.40
RATIO_MAX_TRACK = 2.60

MIN_DENSITY_SEARCH = 0.28
MIN_DENSITY_TRACK = 0.18

# Ring-contrast suppression (paper background vs dark target)
MIN_OUTER_MEAN_SEARCH = 58
MIN_OUTER_MEAN_TRACK = 44
MIN_CONTRAST_SEARCH = 12
MIN_CONTRAST_TRACK = 8
RING_MARGIN = 6

# Dynamic black threshold
THR_SCALE_SEARCH = 0.29
THR_SCALE_TRACK = 0.34
THR_MIN_SEARCH = 16
THR_MAX_SEARCH = 40
THR_MIN_TRACK = 18
THR_MAX_TRACK = 54

# Rectangle detector branch (robust to perspective distortion)
USE_RECT_DETECT = True
RECT_THR_SEARCH = 14000
RECT_THR_TRACK = 9000
RECT_MIN_AREA = 120
RECT_MAX_AREA = 22000
RECT_RATIO_MIN = 0.28
RECT_RATIO_MAX = 3.50
RECT_INNER_MARGIN = 2

# =====================================
# 4) Tracking state machine params
# =====================================
ACQUIRE_STABLE_FRAMES = 3
MISS_HOLD_FRAMES = 7
MAX_TRACK_MISS = 26

TRACK_ROI_W_NEAR = 150
TRACK_ROI_H_NEAR = 120
TRACK_ROI_W_MID = 200
TRACK_ROI_H_MID = 150
TRACK_ROI_W_FAR = 240
TRACK_ROI_H_FAR = 180

MAX_JUMP_NEAR = 40
MAX_JUMP_MID = 72
AREA_RATIO_MIN = 0.35
AREA_RATIO_MAX = 2.90

FULL_SCAN_PERIOD = 10
PREDICT_GAIN = 1.25

# =====================================
# 5) Output smoothing params
# =====================================
alpha_x = 0.52
alpha_y = 0.56

err_alpha_x = 0.72
err_alpha_y = 0.75

ERR_DEADBAND_X = 3
ERR_DEADBAND_Y = 2
ERR_SLEW_MAX = 11
ERR_UPDATE_MIN_STEP = 1

# =====================================
# 6) Appearance consistency model
# =====================================
APPEAR_ALPHA = 0.93
APPEAR_MAX_DRIFT = 26
APPEAR_RELAX_PER_MISS = 3

# =====================================
# 6.5) Debug assist
# =====================================
SHOW_LOSS_REASON = True
PRINT_LOSS_REASON = True
PRINT_LOSS_EVERY_N_MISS = 5

if ENV_PRESET not in ("bright", "dark", "auto"):
    ENV_PRESET = "bright"


def decide_active_preset():
    if ENV_PRESET in ("bright", "dark"):
        return ENV_PRESET

    # "auto": choose preset once at startup to keep runtime stable.
    mean_sum = 0
    for _ in range(AUTO_SAMPLE_FRAMES):
        sensor.skip_frames(time=40)
        img_auto = sensor.snapshot()
        mean_sum += img_auto.get_statistics(roi=ROI_FULL).mean()
    mean_boot = mean_sum / AUTO_SAMPLE_FRAMES
    return "dark" if mean_boot < AUTO_DARK_MEAN_THRESHOLD else "bright"


ACTIVE_PRESET = decide_active_preset()
PRESET_TAG = "D" if ACTIVE_PRESET == "dark" else "B"

# Dark environment preset overrides (must be after all default params).
if ACTIVE_PRESET == "dark":
    FREEZE_EXPOSURE = True

    MIN_PIXELS_SEARCH = 180
    MIN_PIXELS_TRACK = 110

    RATIO_MIN_SEARCH = 0.50
    RATIO_MAX_SEARCH = 2.10
    RATIO_MIN_TRACK = 0.35
    RATIO_MAX_TRACK = 3.00

    MIN_DENSITY_SEARCH = 0.22
    MIN_DENSITY_TRACK = 0.14

    MIN_OUTER_MEAN_SEARCH = 40
    MIN_OUTER_MEAN_TRACK = 26
    MIN_CONTRAST_SEARCH = 7
    MIN_CONTRAST_TRACK = 4

    THR_SCALE_SEARCH = 0.35
    THR_SCALE_TRACK = 0.42
    THR_MIN_SEARCH = 18
    THR_MAX_SEARCH = 58
    THR_MIN_TRACK = 18
    THR_MAX_TRACK = 72

    RECT_THR_SEARCH = 11000
    RECT_THR_TRACK = 7000
    RECT_RATIO_MIN = 0.22
    RECT_RATIO_MAX = 4.00

    ACQUIRE_STABLE_FRAMES = 2
    MISS_HOLD_FRAMES = 9
    MAX_TRACK_MISS = 34
    MAX_JUMP_NEAR = 50
    MAX_JUMP_MID = 88
    AREA_RATIO_MIN = 0.25
    AREA_RATIO_MAX = 3.80
    FULL_SCAN_PERIOD = 8
    PREDICT_GAIN = 1.35

    alpha_x = 0.58
    alpha_y = 0.62
    err_alpha_x = 0.78
    err_alpha_y = 0.82

    APPEAR_ALPHA = 0.95
    APPEAR_MAX_DRIFT = 42
    APPEAR_RELAX_PER_MISS = 5

# Apply exposure freeze after preset selection.
if FREEZE_EXPOSURE:
    try:
        sensor.skip_frames(time=500)
        sensor.set_auto_exposure(False)
        sensor.skip_frames(time=300)
    except Exception:
        pass

if PRINT_LOSS_REASON:
    print("loss-reason print ON, every_n_miss=%d, preset=%s" % (PRINT_LOSS_EVERY_N_MISS, ACTIVE_PRESET))

# =====================================
# 7) Runtime state
# =====================================
x_filtered = float(IMG_CX)
y_filtered = float(IMG_CY)
filter_inited = False

ex_filt = 0.0
ey_filt = 0.0
err_filter_inited = False

last_cx = None
last_cy = None
last_pixels = 0
last_score = 0
last_inner_mean = 0
last_source = "none"
last_ex = 0
last_ey = 0

appearance_ref = None

locked = False
stable_hits = 0
lost_count = 0
frame_id = 0

vx = 0.0
vy = 0.0
last_print_reason = ""

# Per-frame reject counters (for loss-reason debug)
rej_blob_pixels = 0
rej_blob_shape = 0
rej_blob_density = 0
rej_blob_dark = 0
rej_blob_contrast = 0
rej_rect_area = 0
rej_rect_shape = 0
rej_rect_dark = 0
rej_rect_contrast = 0


def clamp(v, vmin, vmax):
    if v < vmin:
        return vmin
    if v > vmax:
        return vmax
    return v


def absf(v):
    return v if v >= 0 else -v


def roi_from_center(cx, cy, rw, rh):
    rw = int(clamp(rw, 8, ROI_W))
    rh = int(clamp(rh, 8, ROI_H))
    rx = int(cx - rw // 2)
    ry = int(cy - rh // 2)
    rx = clamp(rx, ROI_X, ROI_X + ROI_W - rw)
    ry = clamp(ry, ROI_Y, ROI_Y + ROI_H - rh)
    return (int(rx), int(ry), int(rw), int(rh))


def sanitize_roi(roi):
    if roi is None or len(roi) != 4:
        return None
    x = int(roi[0])
    y = int(roi[1])
    w = int(roi[2])
    h = int(roi[3])
    if w <= 0 or h <= 0:
        return None
    x0 = clamp(x, 0, IMG_W - 1)
    y0 = clamp(y, 0, IMG_H - 1)
    x1 = clamp(x + w - 1, 0, IMG_W - 1)
    y1 = clamp(y + h - 1, 0, IMG_H - 1)
    if x1 < x0 or y1 < y0:
        return None
    return (int(x0), int(y0), int(x1 - x0 + 1), int(y1 - y0 + 1))


def safe_mean(img, roi, default_val):
    roi_s = sanitize_roi(roi)
    if roi_s is None:
        return default_val
    try:
        return img.get_statistics(roi=roi_s).mean()
    except Exception:
        return default_val


def calc_black_thr(img, roi, is_track_mode):
    fallback_mean = 70 if is_track_mode else 80
    mean_val = safe_mean(img, roi, fallback_mean)
    if is_track_mode:
        thr = int(mean_val * THR_SCALE_TRACK)
        return int(clamp(thr, THR_MIN_TRACK, THR_MAX_TRACK))
    thr = int(mean_val * THR_SCALE_SEARCH)
    return int(clamp(thr, THR_MIN_SEARCH, THR_MAX_SEARCH))


def expanded_roi(x, y, w, h, margin):
    x0 = clamp(x - margin, ROI_X, ROI_X + ROI_W - 1)
    y0 = clamp(y - margin, ROI_Y, ROI_Y + ROI_H - 1)
    x1 = clamp(x + w + margin - 1, ROI_X, ROI_X + ROI_W - 1)
    y1 = clamp(y + h + margin - 1, ROI_Y, ROI_Y + ROI_H - 1)
    if x1 < x0:
        x1 = x0
    if y1 < y0:
        y1 = y0
    return (int(x0), int(y0), int(x1 - x0 + 1), int(y1 - y0 + 1))


def quality_from_score(score, pixels, contrast, density):
    q = (score * 0.08) + (pixels * 0.05) + (contrast * 10.0) + (density * 320.0)
    return int(clamp(q, 0, 1000))


def candidate_score(cx, cy, pixels, ratio, density, inner_mean, contrast, prev_x, prev_y, is_track_mode, source):
    square_bonus = (1.0 - min(absf(ratio - 1.0), 1.0)) * 220.0
    density_bonus = density * 180.0
    dark_bonus = (255 - inner_mean) * 0.8
    contrast_bonus = contrast * 2.2
    source_bonus = 22.0 if source == "rect" else 0.0
    score = pixels + square_bonus + density_bonus + dark_bonus + contrast_bonus + source_bonus

    if prev_x is not None and prev_y is not None:
        dist = absf(cx - prev_x) + absf(cy - prev_y)
        score -= dist * (2.4 if is_track_mode else 1.8)
    else:
        score -= (absf(cx - IMG_CX) + absf(cy - IMG_CY)) * 0.7

    return score


def summarize_reject_reason(has_blob, has_rect):
    if (not has_blob) and (not has_rect):
        return "no_feat"

    reasons = [
        ("contrast", rej_blob_contrast + rej_rect_contrast),
        ("dark", rej_blob_dark + rej_rect_dark),
        ("shape", rej_blob_shape + rej_rect_shape),
        ("density", rej_blob_density),
        ("area", rej_rect_area),
        ("pixels", rej_blob_pixels),
    ]

    best_name = "filtered"
    best_cnt = 0
    for name, cnt in reasons:
        if cnt > best_cnt:
            best_cnt = cnt
            best_name = name

    if best_cnt == 0:
        return "filtered"
    return best_name


def build_blob_candidate(img, b, black_thr, prev_x, prev_y, is_track_mode):
    global rej_blob_pixels, rej_blob_shape, rej_blob_density, rej_blob_dark, rej_blob_contrast

    w = b.w()
    h = b.h()
    p = b.pixels()
    if w <= 0 or h <= 0:
        rej_blob_shape += 1
        return None
    if p > MAX_PIXELS:
        rej_blob_pixels += 1
        return None

    if is_track_mode:
        min_pixels = MIN_PIXELS_TRACK
        ratio_min = RATIO_MIN_TRACK
        ratio_max = RATIO_MAX_TRACK
        min_density = MIN_DENSITY_TRACK
        min_outer_mean = MIN_OUTER_MEAN_TRACK
        min_contrast = MIN_CONTRAST_TRACK
    else:
        min_pixels = MIN_PIXELS_SEARCH
        ratio_min = RATIO_MIN_SEARCH
        ratio_max = RATIO_MAX_SEARCH
        min_density = MIN_DENSITY_SEARCH
        min_outer_mean = MIN_OUTER_MEAN_SEARCH
        min_contrast = MIN_CONTRAST_SEARCH

    if p < min_pixels:
        rej_blob_pixels += 1
        return None

    ratio = w / h
    size_small = (p < 700)
    local_ratio_min = ratio_min
    local_ratio_max = ratio_max
    local_min_density = min_density
    local_min_outer_mean = min_outer_mean
    local_min_contrast = min_contrast
    if size_small:
        local_ratio_min -= 0.25
        local_ratio_max += 0.45
        local_min_density *= 0.68
        local_min_outer_mean -= 8
        local_min_contrast *= 0.60

    if ratio < local_ratio_min or ratio > local_ratio_max:
        rej_blob_shape += 1
        return None

    density = p / (w * h)
    if density < local_min_density:
        rej_blob_density += 1
        return None

    bx = b.x()
    by = b.y()
    cx = b.cx()
    cy = b.cy()
    inner_mean = safe_mean(img, (bx, by, w, h), 255)
    if inner_mean > (black_thr + 30):
        rej_blob_dark += 1
        return None

    ex_roi = expanded_roi(bx, by, w, h, RING_MARGIN)
    outer_mean = safe_mean(img, ex_roi, inner_mean)
    contrast = outer_mean - inner_mean
    if outer_mean < local_min_outer_mean or contrast < local_min_contrast:
        rej_blob_contrast += 1
        return None

    raw_score = candidate_score(cx, cy, p, ratio, density, inner_mean, contrast, prev_x, prev_y, is_track_mode, "blob")
    quality = quality_from_score(raw_score, p, contrast, density)
    return {
        "source": "blob",
        "cx": int(cx),
        "cy": int(cy),
        "x": int(bx),
        "y": int(by),
        "w": int(w),
        "h": int(h),
        "pixels": int(p),
        "inner_mean": int(inner_mean),
        "quality": int(quality),
        "raw_score": raw_score,
        "corners": None
    }


def bbox_from_corners(corners):
    min_x = 10000
    min_y = 10000
    max_x = -1
    max_y = -1
    for p in corners:
        x = p[0]
        y = p[1]
        if x < min_x:
            min_x = x
        if y < min_y:
            min_y = y
        if x > max_x:
            max_x = x
        if y > max_y:
            max_y = y
    return (min_x, min_y, max_x - min_x + 1, max_y - min_y + 1)


def build_rect_candidate(img, r, black_thr, prev_x, prev_y, is_track_mode):
    global rej_rect_area, rej_rect_shape, rej_rect_dark, rej_rect_contrast

    corners = r.corners()
    if not corners or len(corners) != 4:
        rej_rect_shape += 1
        return None

    bx, by, bw, bh = bbox_from_corners(corners)
    bx = clamp(bx, ROI_X, ROI_X + ROI_W - 1)
    by = clamp(by, ROI_Y, ROI_Y + ROI_H - 1)
    bw = clamp(bw, 1, ROI_X + ROI_W - bx)
    bh = clamp(bh, 1, ROI_Y + ROI_H - by)
    if bw <= 2 or bh <= 2:
        rej_rect_shape += 1
        return None

    bbox_area = bw * bh
    if bbox_area < RECT_MIN_AREA or bbox_area > RECT_MAX_AREA:
        rej_rect_area += 1
        return None

    ratio = bw / bh
    if ratio < RECT_RATIO_MIN or ratio > RECT_RATIO_MAX:
        rej_rect_shape += 1
        return None

    inner_x = bx + RECT_INNER_MARGIN
    inner_y = by + RECT_INNER_MARGIN
    inner_w = bw - 2 * RECT_INNER_MARGIN
    inner_h = bh - 2 * RECT_INNER_MARGIN
    if inner_w < 2 or inner_h < 2:
        inner_x, inner_y, inner_w, inner_h = bx, by, bw, bh

    inner_mean = safe_mean(img, (inner_x, inner_y, inner_w, inner_h), 255)
    if inner_mean > (black_thr + 34):
        rej_rect_dark += 1
        return None

    ex_roi = expanded_roi(bx, by, bw, bh, RING_MARGIN)
    outer_mean = safe_mean(img, ex_roi, inner_mean)
    contrast = outer_mean - inner_mean

    min_outer = MIN_OUTER_MEAN_TRACK if is_track_mode else MIN_OUTER_MEAN_SEARCH
    min_contrast = MIN_CONTRAST_TRACK if is_track_mode else MIN_CONTRAST_SEARCH
    if outer_mean < min_outer or contrast < min_contrast:
        rej_rect_contrast += 1
        return None

    # Estimated dark area from inner darkness.
    dark_factor = clamp((black_thr + 32 - inner_mean) / 48.0, 0.22, 1.00)
    pixels_est = int(bbox_area * dark_factor * 0.78)
    density_est = pixels_est / bbox_area

    cx = bx + bw // 2
    cy = by + bh // 2
    raw_score = candidate_score(cx, cy, pixels_est, ratio, density_est, inner_mean, contrast, prev_x, prev_y, is_track_mode, "rect")
    quality = quality_from_score(raw_score, pixels_est, contrast, density_est)

    return {
        "source": "rect",
        "cx": int(cx),
        "cy": int(cy),
        "x": int(bx),
        "y": int(by),
        "w": int(bw),
        "h": int(bh),
        "pixels": int(pixels_est),
        "inner_mean": int(inner_mean),
        "quality": int(quality),
        "raw_score": raw_score,
        "corners": corners
    }


def choose_best_candidate(blob_cand, rect_cand):
    if blob_cand is None:
        return rect_cand
    if rect_cand is None:
        return blob_cand

    qb = blob_cand["quality"]
    qr = rect_cand["quality"]

    # Slightly prefer rectangle when quality is close (better perspective robustness).
    if qr >= (qb - 28):
        return rect_cand if qr >= (qb - 10) else blob_cand
    return blob_cand


while True:
    clock.tick()
    img = sensor.snapshot()
    frame_id += 1

    rej_blob_pixels = 0
    rej_blob_shape = 0
    rej_blob_density = 0
    rej_blob_dark = 0
    rej_blob_contrast = 0
    rej_rect_area = 0
    rej_rect_shape = 0
    rej_rect_dark = 0
    rej_rect_contrast = 0
    drop_reason = "ok"

    do_full_scan = (frame_id % FULL_SCAN_PERIOD) == 0
    if locked and last_cx is not None and last_cy is not None and (not do_full_scan):
        pred_x = int(last_cx + vx * PREDICT_GAIN)
        pred_y = int(last_cy + vy * PREDICT_GAIN)
        if lost_count <= 2:
            search_roi = roi_from_center(pred_x, pred_y, TRACK_ROI_W_NEAR, TRACK_ROI_H_NEAR)
        elif lost_count <= 7:
            search_roi = roi_from_center(pred_x, pred_y, TRACK_ROI_W_MID, TRACK_ROI_H_MID)
        else:
            search_roi = roi_from_center(pred_x, pred_y, TRACK_ROI_W_FAR, TRACK_ROI_H_FAR)
    else:
        search_roi = ROI_FULL

    black_thr = calc_black_thr(img, search_roi, locked)
    thresholds = [(0, black_thr)]

    img.draw_cross(IMG_CX, IMG_CY, color=180)
    img.draw_rectangle(ROI_FULL, color=100)
    if search_roi != ROI_FULL:
        img.draw_rectangle(search_roi, color=80)

    blob_cand = None
    rect_cand = None
    rects = []

    blobs = img.find_blobs(
        thresholds,
        roi=search_roi,
        pixels_threshold=PIXELS_THRESHOLD,
        area_threshold=AREA_THRESHOLD,
        merge=True
    )
    best_blob_score = -1e9
    for b in blobs:
        try:
            c = build_blob_candidate(img, b, black_thr, last_cx, last_cy, locked)
        except Exception:
            c = None
            rej_blob_shape += 1
        if c is not None and c["raw_score"] > best_blob_score:
            best_blob_score = c["raw_score"]
            blob_cand = c

    if USE_RECT_DETECT:
        rect_thr = RECT_THR_TRACK if locked else RECT_THR_SEARCH
        try:
            rects = img.find_rects(roi=search_roi, threshold=rect_thr)
        except Exception:
            rects = []
        best_rect_score = -1e9
        for r in rects:
            try:
                c = build_rect_candidate(img, r, black_thr, last_cx, last_cy, locked)
            except Exception:
                c = None
                rej_rect_shape += 1
            if c is not None and c["raw_score"] > best_rect_score:
                best_rect_score = c["raw_score"]
                rect_cand = c

    target = choose_best_candidate(blob_cand, rect_cand)

    # Motion/area/appearance gates while locked.
    if locked and target is not None and last_cx is not None and last_cy is not None:
        jump = absf(target["cx"] - last_cx) + absf(target["cy"] - last_cy)
        jump_limit = MAX_JUMP_NEAR if lost_count <= 2 else MAX_JUMP_MID
        if target["source"] != last_source:
            jump_limit += 20
        if lost_count >= 2:
            jump_limit += 14

        area_ok = True
        if last_pixels > 0:
            area_ratio = target["pixels"] / last_pixels
            area_min = AREA_RATIO_MIN
            area_max = AREA_RATIO_MAX
            if lost_count >= 2:
                area_min *= 0.75
                area_max *= 1.35
            if last_source != target["source"]:
                area_min = min(area_min, 0.12)
                area_max = max(area_max, 7.0)
            area_ok = (area_ratio >= area_min) and (area_ratio <= area_max)

        appear_ok = True
        if appearance_ref is not None:
            relax = APPEAR_RELAX_PER_MISS * min(lost_count, 4)
            if absf(target["inner_mean"] - appearance_ref) > (APPEAR_MAX_DRIFT + relax):
                appear_ok = False

        gate_code = ""
        if jump > jump_limit:
            gate_code += "J"
        if not area_ok:
            gate_code += "A"
        if not appear_ok:
            gate_code += "P"

        if gate_code != "":
            drop_reason = "gate_" + gate_code
            target = None

    if target is not None:
        x = target["cx"]
        y = target["cy"]

        if last_cx is not None and last_cy is not None:
            vx = 0.58 * vx + 0.42 * (x - last_cx)
            vy = 0.58 * vy + 0.42 * (y - last_cy)
        else:
            vx = 0.0
            vy = 0.0

        last_cx = x
        last_cy = y
        last_pixels = target["pixels"]
        last_score = target["quality"]
        last_inner_mean = target["inner_mean"]
        last_source = target["source"]
        lost_count = 0
        stable_hits += 1

        if appearance_ref is None:
            appearance_ref = float(last_inner_mean)
        else:
            appearance_ref = APPEAR_ALPHA * appearance_ref + (1.0 - APPEAR_ALPHA) * last_inner_mean

        if not locked and stable_hits >= ACQUIRE_STABLE_FRAMES:
            locked = True
            filter_inited = False
            err_filter_inited = False

        if locked:
            if not filter_inited:
                x_filtered = float(x)
                y_filtered = float(y)
                filter_inited = True
            else:
                x_filtered = alpha_x * x_filtered + (1.0 - alpha_x) * x
                y_filtered = alpha_y * y_filtered + (1.0 - alpha_y) * y

            ex_raw = x_filtered - IMG_CX
            ey_raw = y_filtered - IMG_CY

            if not err_filter_inited:
                ex_filt = ex_raw
                ey_filt = ey_raw
                err_filter_inited = True
            else:
                ex_filt = err_alpha_x * ex_filt + (1.0 - err_alpha_x) * ex_raw
                ey_filt = err_alpha_y * ey_filt + (1.0 - err_alpha_y) * ey_raw

            ex = int(round(ex_filt))
            ey = int(round(ey_filt))

            if absf(ex) <= ERR_DEADBAND_X:
                ex = 0
            if absf(ey) <= ERR_DEADBAND_Y:
                ey = 0

            ex = int(clamp(ex, last_ex - ERR_SLEW_MAX, last_ex + ERR_SLEW_MAX))
            ey = int(clamp(ey, last_ey - ERR_SLEW_MAX, last_ey + ERR_SLEW_MAX))

            if absf(ex - last_ex) < ERR_UPDATE_MIN_STEP:
                ex = last_ex
            if absf(ey - last_ey) < ERR_UPDATE_MIN_STEP:
                ey = last_ey

            last_ex = ex
            last_ey = ey

            cx_out = int(round(x_filtered))
            cy_out = int(round(y_filtered))
            area_out = int(last_pixels)
            score_out = int(last_score)
            state_out = 1

            img.draw_rectangle((target["x"], target["y"], target["w"], target["h"]), color=255)
            if target["corners"] is not None:
                c = target["corners"]
                img.draw_line(c[0][0], c[0][1], c[1][0], c[1][1], color=180)
                img.draw_line(c[1][0], c[1][1], c[2][0], c[2][1], color=180)
                img.draw_line(c[2][0], c[2][1], c[3][0], c[3][1], color=180)
                img.draw_line(c[3][0], c[3][1], c[0][0], c[0][1], color=180)
            img.draw_cross(int(x_filtered), int(y_filtered), color=255)
            img.draw_string(2, 2, "L%s %s q=%d t=%d" % (PRESET_TAG, last_source, score_out, black_thr), color=255)
        else:
            cx_out = int(x)
            cy_out = int(y)
            area_out = int(last_pixels)
            score_out = int(last_score)
            state_out = 0
            img.draw_rectangle((target["x"], target["y"], target["w"], target["h"]), color=180)
            img.draw_string(2, 2, "A%s %d/%d %s q=%d" % (PRESET_TAG, stable_hits, ACQUIRE_STABLE_FRAMES, last_source, score_out), color=255)
    else:
        if drop_reason == "ok":
            drop_reason = summarize_reject_reason(len(blobs) > 0, len(rects) > 0)

        lost_count += 1
        stable_hits = 0

        if PRINT_LOSS_REASON:
            need_print = (lost_count == 1) or (drop_reason != last_print_reason) or ((lost_count % PRINT_LOSS_EVERY_N_MISS) == 0)
            if need_print:
                print("LOSS P=%s r=%s miss=%d thr=%d q=%d area=%d src=%s frame=%d" %
                      (PRESET_TAG, drop_reason, lost_count, black_thr, last_score, last_pixels, last_source, frame_id))
                last_print_reason = drop_reason

        if locked and lost_count <= MISS_HOLD_FRAMES:
            cx_out = int(clamp(IMG_CX + last_ex, 0, IMG_W - 1))
            cy_out = int(clamp(IMG_CY + last_ey, 0, IMG_H - 1))
            area_out = int(last_pixels)
            score_out = int(last_score)
            state_out = 1
            img.draw_string(2, 2, "H%s %s q=%d m=%d" % (PRESET_TAG, last_source, score_out, lost_count), color=255)
            if SHOW_LOSS_REASON:
                img.draw_string(2, 14, "r=%s" % drop_reason, color=255)
        else:
            cx_out = 0
            cy_out = 0
            area_out = 0
            score_out = 0
            state_out = 0
            img.draw_string(2, 2, "S%s t=%d m=%d" % (PRESET_TAG, black_thr, lost_count), color=255)
            if SHOW_LOSS_REASON:
                img.draw_string(2, 14, "r=%s" % drop_reason, color=255)

        if lost_count > MAX_TRACK_MISS:
            locked = False
            filter_inited = False
            err_filter_inited = False
            last_cx = None
            last_cy = None
            last_pixels = 0
            last_score = 0
            last_inner_mean = 0
            last_source = "none"
            appearance_ref = None
            vx = 0.0
            vy = 0.0
            last_print_reason = ""
            x_filtered = float(IMG_CX)
            y_filtered = float(IMG_CY)
            ex_filt = 0.0
            ey_filt = 0.0
            last_ex = 0
            last_ey = 0

    ex_out = int(clamp(cx_out - IMG_CX, -IMG_W, IMG_W))
    ey_out = int(clamp(cy_out - IMG_CY, -IMG_H, IMG_H))

    uart.write("M,%d,%d,%d,%d,%d,%d\r\n" % (
        int(cx_out), int(cy_out), int(area_out), int(score_out), int(state_out), int(frame_id)))
    if SEND_LEGACY_T:
        uart.write("T,%d,%d,%d\r\n" % (ex_out, ey_out, int(state_out)))

    # print("fps:", clock.fps())
