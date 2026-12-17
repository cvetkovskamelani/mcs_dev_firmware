"""
Live focus helper for the DFM 47GR2020 (M12 lens): shows the camera picture with a sharpness score,
so the lens can be turned to the exact best focus instead of judging by eye.

    python focus_dfm.py            (from the Vibration testing folder, camera powered, IC4 viewer closed)

Sharpness = variance of the Laplacian (edge strength) in a region of the picture: higher = sharper.
Turn the lens slowly; the score rises, peaks and falls again. Turn back to the peak (the bar shows
the score as % of the best seen so far). Exposure, gain and white balance are set by the camera's
auto functions for ~3 s and then LOCKED, so a brighter or darker picture cannot fake a better score.

Zones: by default the centre plus the 4 corners are scored. A fisheye/wide lens is never perfect
everywhere, so aim for the best centre score with corners that are still balanced (similar values
left/right and top/bottom = the lens sits straight).

Keys (click the picture window first):
    q / Esc  quit
    r        reset the peak values
    z        switch zones: centre + 4 corners  /  centre only (larger)
    a        run auto exposure / white balance again, then lock (after changing light or target)
    s        save the current full-resolution picture as focus_<time>.png with the scores

Use a target with fine detail (the checkerboard, printed text) at the distance the camera will see.
When the score is at its peak, lock the lens (set screw / threadlocker) and check the score again.
"""
import sys
import time

import cv2
import numpy as np

import dfm_snap                                   # same camera set-up as the health checks

ZONE_FRAC = 0.22          # size of each zone, fraction of the picture width/height
CENTRE_ONLY_FRAC = 0.40   # zone size in "centre only" mode
HISTORY = 150             # points in the graph
VIEW_W = 1400             # width of the preview window (pixels)
SETTLE_FRAMES = 18        # frames of auto exposure / white balance before locking


def sharpness(gray):
    g = cv2.GaussianBlur(gray, (3, 3), 0)          # take the sensor noise out of the score
    return float(cv2.Laplacian(g, cv2.CV_32F, ksize=3).var())


def zones(w, h, centre_only):
    if centre_only:
        zw, zh = int(w * CENTRE_ONLY_FRAC), int(h * CENTRE_ONLY_FRAC)
        return {"centre": ((w - zw) // 2, (h - zh) // 2, zw, zh)}
    zw, zh = int(w * ZONE_FRAC), int(h * ZONE_FRAC)
    mx, my = int(w * 0.12), int(h * 0.12)          # corners kept inside the lens image circle
    return {"centre": ((w - zw) // 2, (h - zh) // 2, zw, zh),
            "top-left": (mx, my, zw, zh), "top-right": (w - mx - zw, my, zw, zh),
            "bottom-left": (mx, h - my - zh, zw, zh), "bottom-right": (w - mx - zw, h - my - zh, zw, zh)}


def lock_auto(ic4, pm, sink, timeout_ms):
    dfm_snap._try_set(pm, ic4.PropId.EXPOSURE_AUTO, "Continuous")
    dfm_snap._try_set(pm, ic4.PropId.GAIN_AUTO, "Continuous")
    if not dfm_snap._try_set(pm, "BalanceWhiteAuto", "Continuous"):
        dfm_snap._try_set(pm, "BalanceWhiteAuto", "Once")
    print("Auto exposure / white balance settling ...", flush=True)
    for _ in range(SETTLE_FRAMES):
        sink.snap_single(timeout_ms).release()
    try:
        e = pm.get_value_float(ic4.PropId.EXPOSURE_TIME)
        g = pm.get_value_float(ic4.PropId.GAIN)
    except Exception:  # noqa: BLE001
        e = g = None
    wb = dfm_snap.wb_read(pm)
    dfm_snap._try_set(pm, ic4.PropId.EXPOSURE_AUTO, "Off")
    dfm_snap._try_set(pm, ic4.PropId.GAIN_AUTO, "Off")
    dfm_snap._try_set(pm, "BalanceWhiteAuto", "Off")
    if e is not None:
        dfm_snap._try_set(pm, ic4.PropId.EXPOSURE_TIME, float(e))
        dfm_snap._try_set(pm, ic4.PropId.GAIN, float(g))
    if wb:
        dfm_snap.wb_write(pm, wb)
    print(f"Locked: exposure {e:.0f} us, gain {g:.2f} dB, white balance {wb}" if e is not None
          else "Locked (values not readable)", flush=True)


def main():
    import imagingcontrol4 as ic4
    try:
        ic4.Library.init()
    except Exception:  # noqa: BLE001
        pass
    devices = ic4.DeviceEnum.devices()
    t0 = time.time()
    while not devices and time.time() - t0 < 60:
        print(f"   waiting for the DFM ({int(time.time() - t0)} s) ...", flush=True)
        time.sleep(3)
        devices = ic4.DeviceEnum.devices()
    if not devices:
        sys.exit("No camera found: powered? Ethernet link up? IC4 viewer closed?")

    grabber = ic4.Grabber()
    grabber.device_open(devices[0])
    pm = grabber.device_property_map
    print(f"Camera: {devices[0].model_name} {devices[0].serial}")
    for pid in (ic4.PropId.BINNING_HORIZONTAL, ic4.PropId.BINNING_VERTICAL,
                ic4.PropId.DECIMATION_HORIZONTAL, ic4.PropId.DECIMATION_VERTICAL):
        pm.try_set_value(pid, 1)
    pm.try_set_value(ic4.PropId.OFFSET_X, 0)
    pm.try_set_value(ic4.PropId.OFFSET_Y, 0)
    pm.try_set_value_maximum(ic4.PropId.WIDTH)
    pm.try_set_value_maximum(ic4.PropId.HEIGHT)
    pm.try_set_value(ic4.PropId.TRIGGER_MODE, "Off")
    pm.try_set_value(ic4.PropId.ACQUISITION_MODE, "Continuous")
    pm.try_set_value(ic4.PropId.ACQUISITION_FRAME_RATE, float(dfm_snap.DFM_FPS))

    sink = ic4.SnapSink(accepted_pixel_formats=[ic4.PixelFormat.BGRa8])
    grabber.stream_setup(sink, setup_option=ic4.StreamSetupOption.ACQUISITION_START)
    timeout_ms = 15000
    lock_auto(ic4, pm, sink, timeout_ms)

    centre_only = False
    peaks = {}
    hist = []
    cv2.namedWindow("DFM focus", cv2.WINDOW_NORMAL)
    print("Turn the lens slowly. Keys: q quit, r reset peak, z zones, a re-run auto, s save picture.")
    try:
        while True:
            buf = sink.snap_single(timeout_ms)
            frame = np.ascontiguousarray(buf.numpy_copy()[..., :3])
            buf.release()
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            h, w = gray.shape
            zs = zones(w, h, centre_only)
            scores = {k: sharpness(gray[y:y + zh, x:x + zw]) for k, (x, y, zw, zh) in zs.items()}
            for k, v in scores.items():
                peaks[k] = max(peaks.get(k, 0.0), v)
            hist.append(scores["centre"])
            del hist[:-HISTORY]

            # ---- preview with overlay
            s = VIEW_W / w
            view = cv2.resize(frame, (VIEW_W, int(h * s)), interpolation=cv2.INTER_AREA)
            vh = view.shape[0]
            for k, (x, y, zw, zh) in zs.items():
                pct = 100 * scores[k] / peaks[k] if peaks[k] else 0
                col = (0, 220, 0) if pct >= 97 else ((0, 200, 255) if pct >= 85 else (0, 0, 255))
                p1, p2 = (int(x * s), int(y * s)), (int((x + zw) * s), int((y + zh) * s))
                cv2.rectangle(view, p1, p2, col, 2)
                cv2.putText(view, f"{scores[k]:.0f} ({pct:.0f}%)", (p1[0] + 5, p1[1] + 22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2, cv2.LINE_AA)
            c, pc = scores["centre"], peaks["centre"]
            pct = 100 * c / pc if pc else 0
            cv2.rectangle(view, (0, 0), (430, 120), (0, 0, 0), -1)
            cv2.putText(view, f"Centre sharpness: {c:.0f}", (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.85,
                        (0, 255, 0), 2, cv2.LINE_AA)
            cv2.putText(view, f"Peak: {pc:.0f}   now {pct:.0f}% of peak", (12, 62), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (0, 200, 255), 2, cv2.LINE_AA)
            cv2.rectangle(view, (12, 78), (412, 100), (80, 80, 80), 1)
            cv2.rectangle(view, (12, 78), (12 + int(4 * min(pct, 100)), 100),
                          (0, 220, 0) if pct >= 97 else (0, 200, 255), -1)
            if not centre_only:
                lr = scores["top-left"] + scores["bottom-left"]
                rr = scores["top-right"] + scores["bottom-right"]
                tt = scores["top-left"] + scores["top-right"]
                bb = scores["bottom-left"] + scores["bottom-right"]
                tilt = f"L/R {lr / rr:.2f}  T/B {tt / bb:.2f}" if rr and bb else ""
                cv2.putText(view, f"corner balance {tilt} (1.00 = even)", (12, 115),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (220, 220, 220), 1, cv2.LINE_AA)
            # graph of the centre score
            gw, gh = 320, 90
            gx, gy = VIEW_W - gw - 12, 12
            cv2.rectangle(view, (gx, gy), (gx + gw, gy + gh), (30, 30, 30), -1)
            if len(hist) > 1:
                mx = max(hist) or 1
                pts = [(gx + int(i * gw / HISTORY), gy + gh - int(v / mx * (gh - 6)) - 3)
                       for i, v in enumerate(hist)]
                for a, b in zip(pts, pts[1:]):
                    cv2.line(view, a, b, (0, 255, 0), 2)
            cv2.putText(view, "q quit  r reset  z zones  a auto  s save", (12, vh - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.imshow("DFM focus", view)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("r"):
                peaks.clear()
                hist.clear()
                print("Peaks reset")
            elif key == ord("z"):
                centre_only = not centre_only
                peaks.clear()
                hist.clear()
            elif key == ord("a"):
                lock_auto(ic4, pm, sink, timeout_ms)
                peaks.clear()
                hist.clear()
            elif key == ord("s"):
                name = time.strftime("focus_%Y%m%d_%H%M%S.png")
                cv2.imwrite(name, frame)
                print(f"Saved {name}: " + ", ".join(f"{k} {v:.0f}" for k, v in scores.items()))
    finally:
        cv2.destroyAllWindows()
        try:
            grabber.stream_stop()
        except Exception:  # noqa: BLE001
            pass
        grabber.device_close()


if __name__ == "__main__":
    main()
