"""
Before/after image comparison for the MCS health checks (checkerboard target).

Works for both cameras:
  - DFM frames saved from the IC4 viewer (PNG/TIFF/BMP, 8 or 16 bit, colour or mono)
  - Lepton images saved by shaker_log.py (raw 16-bit PNG, or 8-bit)

What it measures, on the checkerboard corners found in both images:
  shift      : movement of the whole board image, in pixels (and degrees with --hfov)
               -> lens/sensor/bracket moved (boresight change)
  rotation   : rotation of the board image -> camera rotated on its mount
  scale      : size change of the board image -> lens moved along the axis or target distance changed
  residual   : corner movement left after shift/rotation/scale -> local warping
  edge width : 10-90 % width of the black/white (or hot/cold) edges, in pixels -> focus/sharpness
  sharpness  : gradient energy inside the board area (second focus measure)
  SSIM / diff: similarity after aligning the two images -> local changes (debris, dead pixels, cracks)
  bad pixels : (raw 16-bit / small images) pixels that stick out from their neighbours, new ones only

The target must not move between the two images: everything is relative to "before".

Usage (Anaconda Prompt):
    pip install opencv-python numpy matplotlib          (once)
    python compare_images.py BEFORE AFTER --pattern 9x6
    python compare_images.py HC02_MOUNTED_lepton.png HC03_X_SINE_lepton.png --pattern 5x4 --hfov 95
    python compare_images.py HC02_MOUNTED_dfm.png HC03_X_SINE_dfm.png --pattern 9x6 --hfov 30.5

--pattern = INNER corners of the checkerboard (squares across - 1 x squares down - 1).
--hfov    = horizontal field of view of the camera in degrees (optional, to give angles).
A figure compare_<before>_vs_<after>.png is saved and one line is added to compare_results.csv.
"""
import argparse
import csv
import os
import sys
from datetime import datetime

import cv2
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

# Limits for the verdict: (warn, fail). Change them here or with the options below.
LIMITS = {
    "shift_px": (0.5, 1.0),
    "rotation_deg": (0.1, 0.3),
    "scale_pct": (0.3, 1.0),
    "residual_px": (0.3, 0.6),
    "edge_ratio": (1.10, 1.25),     # after / before, > 1 = blurrier
    "sharp_ratio": (0.90, 0.80),    # after / before, < 1 = blurrier (lower is worse)
    "ssim": (0.95, 0.90),           # lower is worse
    "new_bad_px": (1, 5),
}


# ---------------------------------------------------------------- loading
def load(path):
    img = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    if img is None:
        sys.exit(f"Cannot read {path}")
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGRA2GRAY if img.shape[2] == 4 else cv2.COLOR_BGR2GRAY)
    return img


def to8(img, lo_pct=1, hi_pct=99):
    """Robust 8-bit view: percentiles, so a single hot pixel does not squash the contrast."""
    f = img.astype(np.float32)
    lo, hi = np.percentile(f, lo_pct), np.percentile(f, hi_pct)
    return np.clip((f - lo) / max(hi - lo, 1e-6) * 255, 0, 255).astype(np.uint8)


def radiometric(img):
    """Lepton TLinear raw values are centi-kelvin (about 20000..40000 indoors)."""
    return img.dtype == np.uint16 and 20000 < np.median(img) < 40000


# ---------------------------------------------------------------- checkerboard
def find_corners(img, pattern):
    """Returns Nx2 corner positions in original pixels, or None."""
    g = to8(img)
    up = 1
    if g.shape[1] < 400:            # Lepton: 160 px wide, upscale for the detector
        up = 4
        g = cv2.resize(g, None, fx=up, fy=up, interpolation=cv2.INTER_CUBIC)
    for candidate in (g, 255 - g):  # thermal board may be hot-on-cold or the other way round
        ok, c = False, None
        if hasattr(cv2, "findChessboardCornersSB"):
            ok, c = cv2.findChessboardCornersSB(
                candidate, pattern, flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
        if not ok:
            ok, c = cv2.findChessboardCorners(
                candidate, pattern, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
            if ok:
                c = cv2.cornerSubPix(candidate, c, (11, 11), (-1, -1),
                                     (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.01))
        if ok:
            return c.reshape(-1, 2).astype(np.float64) / up
    return None


def match_order(cb, ca):
    """Both detections must list the corners in the same order; the detector can flip it."""
    best = ca
    for cand in (ca, ca[::-1]):
        if np.mean(np.linalg.norm(cand - cb, axis=1)) < np.mean(np.linalg.norm(best - cb, axis=1)):
            best = cand
    return best


def similarity(cb, ca):
    """Fit after = s*R*before + t. Returns dx, dy, rotation deg, scale, residual rms, matrix."""
    m, _ = cv2.estimateAffinePartial2D(cb.astype(np.float32), ca.astype(np.float32), method=cv2.LMEDS)
    a, b = m[0, 0], m[1, 0]
    scale = float(np.hypot(a, b))
    rot = float(np.degrees(np.arctan2(b, a)))
    centre = cb.mean(axis=0)
    moved = (m[:, :2] @ centre) + m[:, 2]
    dx, dy = moved - centre                        # shift of the board centre
    pred = (cb @ m[:, :2].T) + m[:, 2]
    resid = float(np.sqrt(np.mean(np.sum((ca - pred) ** 2, axis=1))))
    return float(dx), float(dy), rot, scale, resid, m


# ---------------------------------------------------------------- focus
def bilinear(img, x, y):
    x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
    x0 = np.clip(x0, 0, img.shape[1] - 2)
    y0 = np.clip(y0, 0, img.shape[0] - 2)
    fx, fy = x - x0, y - y0
    return (img[y0, x0] * (1 - fx) * (1 - fy) + img[y0, x0 + 1] * fx * (1 - fy)
            + img[y0 + 1, x0] * (1 - fx) * fy + img[y0 + 1, x0 + 1] * fx * fy)


def edge_widths(img, corners, pattern):
    """10-90 % rise width across every checker edge between two neighbouring corners (pixels)."""
    f = img.astype(np.float64)
    cols, rows = pattern
    grid = corners.reshape(rows, cols, 2)
    widths = []
    for r in range(rows):
        for c in range(cols):
            for dr, dc in ((0, 1), (1, 0)):
                if r + dr >= rows or c + dc >= cols:
                    continue
                p, q = grid[r, c], grid[r + dr, c + dc]
                seg = q - p
                length = np.linalg.norm(seg)
                if length < 4:
                    continue
                along = seg / length
                normal = np.array([-along[1], along[0]])
                half = 0.35 * length                    # stay inside the two neighbouring squares
                t = np.arange(-half, half, 0.1)
                for frac in (0.35, 0.5, 0.65):          # three profiles along the edge
                    mid = p + seg * frac
                    prof = bilinear(f, mid[0] + t * normal[0], mid[1] + t * normal[1])
                    n = max(3, len(prof) // 6)
                    lo_v, hi_v = np.mean(prof[:n]), np.mean(prof[-n:])
                    if abs(hi_v - lo_v) < 1e-6:
                        continue
                    p01 = (prof - lo_v) / (hi_v - lo_v)  # 0..1 across the edge
                    try:
                        x10 = t[np.where(p01 >= 0.1)[0][0]]
                        x90 = t[np.where(p01 >= 0.9)[0][0]]
                    except IndexError:
                        continue
                    w = abs(x90 - x10)
                    if 0 < w < half:
                        widths.append(w)
    return np.array(widths)


def board_mask(shape, corners):
    hull = cv2.convexHull(corners.astype(np.float32)).astype(np.int32)
    m = np.zeros(shape, np.uint8)
    cv2.fillConvexPoly(m, hull, 1)
    return m.astype(bool)


def norm_in_mask(img, mask):
    f = img.astype(np.float64)
    lo, hi = np.percentile(f[mask], 5), np.percentile(f[mask], 95)
    return (f - lo) / max(hi - lo, 1e-9)


def gradient_energy(img_n, mask):
    gx = cv2.Sobel(img_n, cv2.CV_64F, 1, 0, ksize=3)
    gy = cv2.Sobel(img_n, cv2.CV_64F, 0, 1, ksize=3)
    return float(np.mean((gx ** 2 + gy ** 2)[mask]))


def ssim(a, b, mask):
    c1, c2 = 0.01 ** 2, 0.03 ** 2
    blur = lambda x: cv2.GaussianBlur(x, (7, 7), 1.5)  # noqa: E731
    mu_a, mu_b = blur(a), blur(b)
    s_a = blur(a * a) - mu_a ** 2
    s_b = blur(b * b) - mu_b ** 2
    s_ab = blur(a * b) - mu_a * mu_b
    m = ((2 * mu_a * mu_b + c1) * (2 * s_ab + c2)) / ((mu_a ** 2 + mu_b ** 2 + c1) * (s_a + s_b + c2))
    return float(np.mean(m[mask])), m


def bad_pixels(img):
    """Isolated pixels (dead / stuck / hot): higher or lower than ALL 8 neighbours by far more than the noise.
    Edges of the target are not counted: an edge pixel always has neighbours on its own side."""
    f = img.astype(np.float32)
    k = np.ones((3, 3), np.uint8)
    k[1, 1] = 0
    nmax = cv2.dilate(f, k)
    nmin = cv2.erode(f, k)
    sigma = 1.4826 * np.median(np.abs(f - cv2.medianBlur(f, 3))) + 1e-6
    thr = 10 * sigma
    return ((f - nmax) > thr) | ((nmin - f) > thr)


# ---------------------------------------------------------------- verdict
def grade(name, value, higher_is_worse=True):
    warn, fail = LIMITS[name]
    v = abs(value) if name in ("shift_px", "rotation_deg", "scale_pct") else value
    if higher_is_worse:
        return "FAIL" if v >= fail else "WARN" if v >= warn else "ok"
    return "FAIL" if v <= fail else "WARN" if v <= warn else "ok"


def main():
    ap = argparse.ArgumentParser(description="Compare a before/after checkerboard image pair.")
    ap.add_argument("before")
    ap.add_argument("after")
    ap.add_argument("--pattern", required=True, help="inner corners, e.g. 9x6")
    ap.add_argument("--hfov", type=float, default=None, help="horizontal field of view in degrees")
    ap.add_argument("--shift-warn", type=float, default=None)
    ap.add_argument("--shift-fail", type=float, default=None)
    args = ap.parse_args()
    if args.shift_warn is not None or args.shift_fail is not None:
        LIMITS["shift_px"] = (args.shift_warn or LIMITS["shift_px"][0], args.shift_fail or LIMITS["shift_px"][1])

    pattern = tuple(int(v) for v in args.pattern.lower().split("x"))
    ib, ia = load(args.before), load(args.after)
    if ib.shape != ia.shape:
        sys.exit(f"Images have different sizes: {ib.shape} vs {ia.shape}")
    h, w = ib.shape

    cb, ca = find_corners(ib, pattern), find_corners(ia, pattern)
    results = {}
    rows = []

    if cb is None or ca is None:
        print("!! Checkerboard not found in", "BEFORE" if cb is None else "AFTER",
              "- check --pattern (inner corners) and contrast. Falling back to whole-image comparison.")
        nb, na = to8(ib).astype(np.float32) / 255, to8(ia).astype(np.float32) / 255
        (dx, dy), _ = cv2.phaseCorrelate(nb.astype(np.float64), na.astype(np.float64))
        rot, scale, resid, m = 0.0, 1.0, float("nan"), np.array([[1, 0, dx], [0, 1, dy]], np.float64)
        mask = np.ones_like(nb, bool)
        ew_b = ew_a = np.array([])
        cb = ca = None
    else:
        ca = match_order(cb, ca)
        dx, dy, rot, scale, resid, m = similarity(cb, ca)
        mask = board_mask(ib.shape, cb)
        ew_b, ew_a = edge_widths(ib, cb, pattern), edge_widths(ia, ca, pattern)

    shift = float(np.hypot(dx, dy))
    ifov = args.hfov / w if args.hfov else None
    results["shift_px"] = shift
    rows.append(("shift", f"{shift:.2f} px (dx {dx:+.2f}, dy {dy:+.2f})"
                 + (f" = {shift * ifov:.3f} deg" if ifov else ""), grade("shift_px", shift)))
    if cb is not None:
        results.update(rotation_deg=rot, scale_pct=(scale - 1) * 100, residual_px=resid)
        rows.append(("rotation", f"{rot:+.3f} deg", grade("rotation_deg", rot)))
        rows.append(("scale", f"{(scale - 1) * 100:+.3f} %", grade("scale_pct", (scale - 1) * 100)))
        rows.append(("residual", f"{resid:.2f} px rms (local warping)", grade("residual_px", resid)))

    # focus: edge width
    if len(ew_b) >= 5 and len(ew_a) >= 5:
        eb, ea = float(np.median(ew_b)), float(np.median(ew_a))
        results["edge_ratio"] = ea / eb
        rows.append(("edge width", f"{eb:.2f} -> {ea:.2f} px  (x{ea / eb:.2f})", grade("edge_ratio", ea / eb)))

    # focus: gradient energy, on each image normalised by its own board contrast
    nb_n, na_n = norm_in_mask(ib, mask), norm_in_mask(ia, mask)
    ge_b, ge_a = gradient_energy(nb_n, mask), gradient_energy(na_n, mask)
    results["sharp_ratio"] = ge_a / ge_b
    rows.append(("sharpness", f"x{ge_a / ge_b:.2f} (gradient energy after/before)",
                 grade("sharp_ratio", ge_a / ge_b, higher_is_worse=False)))

    # similarity after aligning AFTER onto BEFORE (removes the shift found above)
    inv = cv2.invertAffineTransform(m)
    na_al = cv2.warpAffine(na_n, inv, (w, h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    s, smap = ssim(np.clip(nb_n, 0, 1), np.clip(na_al, 0, 1), mask)
    results["ssim"] = s
    rows.append(("SSIM (aligned)", f"{s:.3f}", grade("ssim", s, higher_is_worse=False)))
    diff = np.abs(np.clip(na_al, 0, 1) - np.clip(nb_n, 0, 1))

    # new bad pixels (sensor level, no alignment)
    new_bad = int(np.sum(bad_pixels(ia) & ~bad_pixels(ib)))
    results["new_bad_px"] = new_bad
    rows.append(("new bad pixels", f"{new_bad}", grade("new_bad_px", new_bad)))

    # thermal target contrast (information, not graded)
    if radiometric(ib) and radiometric(ia) and cb is not None:
        def hot_cold(img):
            v = img[mask].astype(float) / 100 - 273.15
            return np.percentile(v, 90), np.percentile(v, 10)
        hb, cb_t = hot_cold(ib)
        ha, ca_t = hot_cold(ia)
        rows.append(("target temp", f"hot {hb:.1f}->{ha:.1f} C, cold {cb_t:.1f}->{ca_t:.1f} C", "info"))

    verdict = "FAIL" if any(r[2] == "FAIL" for r in rows) else "WARN" if any(r[2] == "WARN" for r in rows) else "PASS"

    # ---------------- print
    print(f"\nBEFORE: {args.before}\nAFTER : {args.after}\n")
    for name, text, g in rows:
        print(f"  {name:<16} {text:<52} {g}")
    print(f"\n  RESULT: {verdict}")

    # ---------------- figure
    stem = f"compare_{os.path.splitext(os.path.basename(args.before))[0]}_vs_" \
           f"{os.path.splitext(os.path.basename(args.after))[0]}"
    fig, ax = plt.subplots(2, 3, figsize=(15, 9))
    for a_, img, c, title in ((ax[0, 0], ib, cb, "BEFORE"), (ax[0, 1], ia, ca, "AFTER")):
        a_.imshow(to8(img), cmap="inferno" if img.dtype == np.uint16 else "gray")
        if c is not None:
            a_.plot(c[:, 0], c[:, 1], "c+", ms=6)
        a_.set_title(f"{title}: {os.path.basename(args.before if title == 'BEFORE' else args.after)}", fontsize=9)
        a_.axis("off")
    if cb is not None:
        d = ca - cb
        ax[0, 2].imshow(to8(ib), cmap="gray", alpha=0.4)
        ax[0, 2].quiver(cb[:, 0], cb[:, 1], d[:, 0], d[:, 1], color="r", angles="xy",
                        scale_units="xy", scale=max(1e-3, np.abs(d).max() / (0.05 * w)))
        ax[0, 2].set_title("corner movement (arrows exaggerated)", fontsize=9)
    else:
        ax[0, 2].text(0.5, 0.5, "checkerboard not found", ha="center")
    ax[0, 2].axis("off")
    im = ax[1, 0].imshow(np.where(mask, diff, np.nan), cmap="magma", vmin=0, vmax=0.5)
    ax[1, 0].set_title("difference after alignment (0 = same)", fontsize=9)
    ax[1, 0].axis("off")
    fig.colorbar(im, ax=ax[1, 0], fraction=0.046)
    if len(ew_b) and len(ew_a):
        bins = np.linspace(0, max(ew_b.max(), ew_a.max()), 30)
        ax[1, 1].hist(ew_b, bins, alpha=0.6, label="before")
        ax[1, 1].hist(ew_a, bins, alpha=0.6, label="after")
        ax[1, 1].set_xlabel("edge width 10-90 % (px)")
        ax[1, 1].legend()
        ax[1, 1].set_title("focus: edge widths (smaller = sharper)", fontsize=9)
    else:
        ax[1, 1].axis("off")
    ax[1, 2].axis("off")
    txt = "\n".join(f"{n:<15} {t}  [{g}]" for n, t, g in rows) + f"\n\nRESULT: {verdict}"
    ax[1, 2].text(0, 1, txt, va="top", family="monospace", fontsize=8)
    fig.suptitle(stem, fontsize=10)
    fig.tight_layout()
    fig.savefig(stem + ".png", dpi=110)
    print(f"  figure : {stem}.png")

    # ---------------- csv
    new = not os.path.exists("compare_results.csv")
    with open("compare_results.csv", "a", newline="") as fh:
        wr = csv.writer(fh)
        keys = ["shift_px", "rotation_deg", "scale_pct", "residual_px", "edge_ratio", "sharp_ratio", "ssim", "new_bad_px"]
        if new:
            wr.writerow(["time", "before", "after"] + keys + ["result"])
        wr.writerow([datetime.now().strftime("%Y-%m-%d %H:%M"), args.before, args.after]
                    + [f"{results[k]:.4f}" if k in results else "" for k in keys] + [verdict])
    print("  added to compare_results.csv")


if __name__ == "__main__":
    main()
