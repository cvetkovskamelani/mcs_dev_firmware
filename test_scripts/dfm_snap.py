"""
Take a DFM 47GR2020 picture over Ethernet (The Imaging Source IC4 library) and check the link.

Used automatically by shaker_log.py at the end of every health check, or on its own:
    python dfm_snap.py HC03_X_SINE            -> HC03_X_SINE_dfm.png (+ _dfm_avg.png)
    python dfm_snap.py test --exposure 20000  -> try an exposure time (microseconds)
    python dfm_snap.py wbcal --exposure 40000 -> white balance calibration: point the camera at the
                                                 target (or a white/grey sheet) under the test lighting;
                                                 the camera balances itself once, the values are saved to
                                                 dfm_white_balance.json and then used FIXED in every picture

Auto mode (DFM_AUTO = True, like the IC4 viewer): before every picture the camera runs auto exposure,
auto gain and auto white balance for a few seconds, then the values it found are LOCKED for the frames
that are saved, and printed in the log (so each health check records what was used).
    python dfm_snap.py test               -> uses DFM_AUTO (auto by default)
    python dfm_snap.py test --exposure N  -> fixed exposure N us instead (auto off for that call)
    python dfm_snap.py test --fixed       -> the fixed DFM_EXPOSURE_US / DFM_GAIN_DB / saved white balance
Note: with auto, brightness and colour can differ between checks. The geometry checks of
compare_images.py (shift, rotation, scale, focus edge width) do not depend on brightness.

White balance: without a calibration the camera's raw balance is used (green/yellow under lab lights).
After "wbcal" every picture uses the same saved values, so colours look natural and stay comparable.

For before/after comparison the camera settings must be the SAME every time: auto exposure and
auto gain are switched off and the values below are used. Choose them once with the target in place
(the picture should not be saturated: the script prints the min/max/mean grey levels).

Saved per call:
    <name>_dfm.png       one frame, in colour (as the camera delivers it), for looking at
    <name>_dfm_avg.png   average of DFM_FRAMES frames, 16-bit grey: less noise, use this one for
                         compare_images.py (the comparison works in grey anyway)
The saturation warning checks every colour channel: one clipped channel already hides edge detail.

Needs:  pip install imagingcontrol4 numpy opencv-python
        and the IC4 GenTL driver for GigE cameras (installed with the IC4 viewer).
"""
import json
import os
import socket
import struct
import subprocess
import sys

import cv2
import numpy as np

DFM_AUTO = True                 # True: auto exposure / gain / white balance like IC4, then locked
DFM_AUTO_SETTLE_FRAMES = 25     # frames (~4 s at 6 fps) for the auto functions to settle
DFM_EXPOSURE_US = 110000.0       # fixed exposure time, microseconds (DFM_AUTO False or --fixed)
DFM_GAIN_DB = 0.0               # fixed gain
DFM_FRAMES = 8                  # frames averaged into _dfm_avg.png (at least 3 must arrive)
DFM_FPS = 6.0                   # frame rate while grabbing (20 MP x 6 fps is close to the 1 Gbit/s limit)
# Resolution: always the full sensor (binning/decimation 1, no region of interest), set on every call.
DFM_BOOT_WAIT_S = 60            # the camera needs ~20-40 s after power-on before the link is up and it is found
ETH_ADAPTER = "Ethernet"
DFM_WB_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dfm_white_balance.json")
DFM_WB_SETTLE_FRAMES = 15       # frames with auto white balance running during "wbcal"


def _try_set(pm, name, value):
    try:
        return bool(pm.try_set_value(name, value))
    except Exception:  # noqa: BLE001
        return False


def wb_read(pm):
    """Current white balance values {Red, Green, Blue} (TIS names or the GenICam BalanceRatio)."""
    vals = {}
    for ch in ("Red", "Green", "Blue"):
        try:
            vals[ch] = round(float(pm.get_value_float(f"BalanceWhite{ch}")), 4)
            continue
        except Exception:  # noqa: BLE001
            pass
        try:
            pm.set_value("BalanceRatioSelector", ch)
            vals[ch] = round(float(pm.get_value_float("BalanceRatio")), 4)
        except Exception:  # noqa: BLE001
            pass
    return vals


def wb_write(pm, vals):
    for ch, v in vals.items():
        ok = False
        try:
            ok = bool(pm.try_set_value(f"BalanceWhite{ch}", float(v)))
        except Exception:  # noqa: BLE001
            ok = False
        if not ok:
            try:
                pm.set_value("BalanceRatioSelector", ch)
                pm.set_value("BalanceRatio", float(v))
            except Exception:  # noqa: BLE001
                pass


def wb_load():
    try:
        with open(DFM_WB_FILE, encoding="utf-8") as f:
            return json.load(f)
    except Exception:  # noqa: BLE001
        return None        # Windows adapter name the camera is connected to (Get-NetAdapter)


def link_speed():
    """Link speed of the PC Ethernet adapter, e.g. '1 Gbps', or a short error text."""
    try:
        out = subprocess.run(
            ["powershell", "-NoProfile", "-Command",
             f"$a = Get-NetAdapter -Name '{ETH_ADAPTER}'; \"$($a.Status) $($a.LinkSpeed)\""],
            capture_output=True, text=True, timeout=15)
        return out.stdout.strip() or out.stderr.strip()[:60]
    except Exception as ex:  # noqa: BLE001
        return f"unknown ({ex})"


def ip_from_arp(mac_prefix="00-07-48"):
    """Camera IP from the PC's ARP table (The Imaging Source MAC addresses start with 00-07-48)."""
    try:
        out = subprocess.run(["arp", "-a"], capture_output=True, text=True, timeout=10).stdout
        for line in out.splitlines():
            parts = line.split()
            if len(parts) >= 2 and parts[1].lower().startswith(mac_prefix.lower()):
                return parts[0]
    except Exception:  # noqa: BLE001
        pass
    return "-"


def ping(ip, count=4):
    """Returns (received, sent)."""
    try:
        out = subprocess.run(["ping", "-n", str(count), ip], capture_output=True, text=True, timeout=30)
        received = out.stdout.count("TTL=")
        return received, count
    except Exception:  # noqa: BLE001
        return 0, count


def snap(name, exposure_us=DFM_EXPOSURE_US, gain_db=DFM_GAIN_DB, frames=DFM_FRAMES, wb_calibrate=False,
         auto=None):
    """Grab pictures and check the link. Returns a dict with the results (never raises).
    wb_calibrate=True: let the camera balance itself, save the values, then use them (see "wbcal")."""
    import time
    if auto is None:
        auto = DFM_AUTO and not wb_calibrate
    t0 = time.time()
    link = link_speed()
    while not link.startswith("Up") and time.time() - t0 < DFM_BOOT_WAIT_S:
        print(f"   waiting for the DFM Ethernet link ({link}), {int(time.time() - t0)} s ...", flush=True)
        time.sleep(3)
        link = link_speed()
    res = {"link": link, "ip": "-", "ping": "-", "file": "-", "avg_file": "-", "stats": "-",
           "error": ""}
    try:
        import imagingcontrol4 as ic4
    except ImportError:
        res["error"] = "imagingcontrol4 not installed (pip install imagingcontrol4)"
        return res

    try:
        ic4.Library.init()
    except Exception:  # noqa: BLE001  (already initialised)
        pass
    grabber = ic4.Grabber()
    try:
        devices = ic4.DeviceEnum.devices()
        while not devices and time.time() - t0 < DFM_BOOT_WAIT_S:
            print(f"   link up, waiting for the camera to answer, {int(time.time() - t0)} s ...", flush=True)
            time.sleep(3)
            devices = ic4.DeviceEnum.devices()
        if not devices:
            res["error"] = "no camera found (powered? link up? IC4 GigE driver installed?)"
            return res
        dev = devices[0]
        grabber.device_open(dev)
        pm = grabber.device_property_map
        res["camera"] = f"{dev.model_name} {dev.serial}"

        for read_ip in (
                lambda: socket.inet_ntoa(struct.pack(">I", pm.get_value_int(ic4.PropId.GEV_CURRENT_IP_ADDRESS) & 0xFFFFFFFF)),
                lambda: pm.get_value_str(ic4.PropId.GEV_CURRENT_IP_ADDRESS)):
            try:
                ip = read_ip()
                if ip and ip != "0.0.0.0":
                    res["ip"] = ip
                    break
            except Exception:  # noqa: BLE001
                pass

        # full sensor resolution: no binning/decimation, no region of interest (order matters:
        # binning first, then offsets to 0, then width/height to their maximum)
        for pid in (ic4.PropId.BINNING_HORIZONTAL, ic4.PropId.BINNING_VERTICAL,
                    ic4.PropId.DECIMATION_HORIZONTAL, ic4.PropId.DECIMATION_VERTICAL):
            pm.try_set_value(pid, 1)
        pm.try_set_value(ic4.PropId.OFFSET_X, 0)
        pm.try_set_value(ic4.PropId.OFFSET_Y, 0)
        pm.try_set_value_maximum(ic4.PropId.WIDTH)
        pm.try_set_value_maximum(ic4.PropId.HEIGHT)
        try:
            w, h = pm.get_value_int(ic4.PropId.WIDTH), pm.get_value_int(ic4.PropId.HEIGHT)
            res["resolution"] = f"{w} x {h}"
            try:
                sw, sh = pm.get_value_int(ic4.PropId.SENSOR_WIDTH), pm.get_value_int(ic4.PropId.SENSOR_HEIGHT)
                if (w, h) != (sw, sh):
                    res["resolution"] += f"  !! sensor is {sw} x {sh}"
            except Exception:  # noqa: BLE001
                pass
        except Exception:  # noqa: BLE001
            pass

        # free-running continuous acquisition (a trigger mode left on by IC Capture = no images at all)
        pm.try_set_value(ic4.PropId.TRIGGER_MODE, "Off")
        pm.try_set_value(ic4.PropId.ACQUISITION_MODE, "Continuous")
        pm.try_set_value(ic4.PropId.ACQUISITION_FRAME_RATE, float(DFM_FPS))

        if auto:
            # like the IC4 viewer: the camera chooses; the values are locked after settling (below)
            _try_set(pm, ic4.PropId.EXPOSURE_AUTO, "Continuous")
            _try_set(pm, ic4.PropId.GAIN_AUTO, "Continuous")
        else:
            # fixed settings, identical for every health check
            pm.try_set_value(ic4.PropId.EXPOSURE_AUTO, "Off")
            pm.try_set_value(ic4.PropId.GAIN_AUTO, "Off")
            pm.try_set_value(ic4.PropId.EXPOSURE_TIME, float(exposure_us))
            pm.try_set_value(ic4.PropId.GAIN, float(gain_db))
        # white balance: auto only while calibrating, otherwise the saved fixed values
        wb_saved = None if (wb_calibrate or auto) else wb_load()
        if auto:
            if not _try_set(pm, "BalanceWhiteAuto", "Continuous"):
                _try_set(pm, "BalanceWhiteAuto", "Once")
            res["wb"] = "auto"
        elif wb_calibrate:
            if not _try_set(pm, "BalanceWhiteAuto", "Continuous"):
                _try_set(pm, "BalanceWhiteAuto", "Once")
            res["wb"] = "calibrating"
        else:
            _try_set(pm, "BalanceWhiteAuto", "Off")
            if wb_saved and wb_saved.get("values"):
                wb_write(pm, wb_saved["values"])
                res["wb"] = "fixed " + ", ".join(f"{k} {v}" for k, v in wb_read(pm).items())
            else:
                res["wb"] = "camera raw (no dfm_white_balance.json: run  python dfm_snap.py wbcal)"
        try:
            res["exposure_us"] = pm.get_value_float(ic4.PropId.EXPOSURE_TIME)
            res["gain_db"] = pm.get_value_float(ic4.PropId.GAIN)
        except Exception:  # noqa: BLE001
            pass
        res.setdefault("mode", "fixed")

        # Colour only (BGRa8), 2 attempts.
        # Generous timeout: a 20 MP frame needs the exposure plus ~0.2-0.6 s on 1 Gbit/s.
        timeout_ms = int(max(10000, 4 * exposure_us / 1000 + 5000))
        if auto:
            timeout_ms = 15000                  # auto may choose a long exposure
        last_err = ""
        acc = None
        for attempt in (1, 2):
            try:
                sink = ic4.SnapSink(accepted_pixel_formats=[ic4.PixelFormat.BGRa8])
                grabber.stream_setup(sink, setup_option=ic4.StreamSetupOption.ACQUISITION_START)
                n_settle = DFM_AUTO_SETTLE_FRAMES if auto else (DFM_WB_SETTLE_FRAMES if wb_calibrate else 2)
                for _ in range(n_settle):               # let exposure (and the auto functions) settle
                    sink.snap_single(timeout_ms).release()
                if auto:
                    # lock what the camera found, so all averaged frames are identical
                    try:
                        e = pm.get_value_float(ic4.PropId.EXPOSURE_TIME)
                        g = pm.get_value_float(ic4.PropId.GAIN)
                    except Exception:  # noqa: BLE001
                        e = g = None
                    wbv = wb_read(pm)
                    _try_set(pm, ic4.PropId.EXPOSURE_AUTO, "Off")
                    _try_set(pm, ic4.PropId.GAIN_AUTO, "Off")
                    _try_set(pm, "BalanceWhiteAuto", "Off")
                    if e is not None:
                        _try_set(pm, ic4.PropId.EXPOSURE_TIME, float(e))
                        _try_set(pm, ic4.PropId.GAIN, float(g))
                    if wbv:
                        wb_write(pm, wbv)
                    res["wb"] = "auto, locked at " + (", ".join(f"{k} {v}" for k, v in wbv.items()) or "?")
                    res["mode"] = "auto (locked after settling)"
                    for _ in range(2):
                        sink.snap_single(timeout_ms).release()
                if wb_calibrate and res.get("wb") == "calibrating":
                    vals = wb_read(pm)
                    _try_set(pm, "BalanceWhiteAuto", "Off")
                    if vals:
                        wb_write(pm, vals)
                        with open(DFM_WB_FILE, "w", encoding="utf-8") as f:
                            json.dump({"values": vals, "exposure_us": exposure_us,
                                       "date": time.strftime("%Y-%m-%d %H:%M")}, f, indent=2)
                        res["wb"] = ("calibrated and saved to dfm_white_balance.json: "
                                     + ", ".join(f"{k} {v}" for k, v in vals.items()))
                        for _ in range(2):              # frames with the fixed values
                            sink.snap_single(timeout_ms).release()
                    else:
                        res["wb"] = "!! could not read white balance values from the camera"
                acc = None
                clipped = 0.0
                full = 255.0
                got = 0
                for k in range(frames):
                    try:
                        buf = sink.snap_single(timeout_ms)
                    except Exception as ex:  # noqa: BLE001
                        if got >= 3:                    # enough frames for a usable average
                            res["frames_note"] = f"averaged {got} of {frames} frames ({getattr(ex, 'message', ex)})"
                            break
                        raise
                    raw = buf.numpy_copy()
                    if k == 0:
                        buf.save_as_png(f"{name}_dfm.png")
                        res["file"] = f"{name}_dfm.png"
                        full = 65535.0 if raw.dtype == np.uint16 else 255.0
                        chans = (raw[..., :3] if (raw.ndim == 3 and raw.shape[2] >= 3)
                                 else raw.reshape(raw.shape[0], raw.shape[1], -1)[..., :1])
                        clipped = float((chans >= 0.99 * full).any(axis=2).mean())   # ANY channel at max
                    if raw.ndim == 3 and raw.shape[2] >= 3:     # colour: to grey for the average (fast, 8-bit)
                        g = cv2.cvtColor(np.ascontiguousarray(raw[..., :3]), cv2.COLOR_BGR2GRAY)
                    else:
                        g = raw.reshape(raw.shape[0], raw.shape[1])
                    a = g.astype(np.float32)
                    acc = a if acc is None else acc + a
                    buf.release()                       # give the buffer back at once, or the stream runs dry
                    got += 1
                grabber.stream_stop()
                try:
                    res["exposure_us"] = round(pm.get_value_float(ic4.PropId.EXPOSURE_TIME), 1)
                    res["gain_db"] = round(pm.get_value_float(ic4.PropId.GAIN), 2)
                except Exception:  # noqa: BLE001
                    pass
                res["format"] = "colour" + (f" (attempt 2, first failed: {last_err})" if attempt == 2 else "")
                break
            except Exception as ex:  # noqa: BLE001
                last_err = str(getattr(ex, "message", ex))
                try:
                    st = grabber.stream_statistics
                    last_err += (f" [frames delivered {st.device_delivered}, transmission errors "
                                 f"{st.device_transmission_error}, underruns {st.device_underrun}]")
                except Exception:  # noqa: BLE001
                    pass
                try:
                    if grabber.is_streaming:
                        grabber.stream_stop()
                except Exception:  # noqa: BLE001
                    pass
                acc = None
        if acc is None:
            raise RuntimeError(last_err or "no image received")

        avg = acc / max(got, 1)
        res["stats"] = (f"min {avg.min():.0f} max {avg.max():.0f} mean {avg.mean():.0f} of {full:.0f}, "
                        f"clipped {clipped * 100:.2f} %"
                        + ("  !! SATURATED: lower the exposure" if clipped > 0.001 else ""))
        cv2.imwrite(f"{name}_dfm_avg.png", np.clip(avg * (65535.0 / full), 0, 65535).astype(np.uint16))
        res["avg_file"] = f"{name}_dfm_avg.png"
    except Exception as ex:  # noqa: BLE001
        res["error"] = str(getattr(ex, "message", ex))
    finally:
        try:
            if grabber.is_streaming:
                grabber.stream_stop()
            if grabber.is_device_open:
                grabber.device_close()
        except Exception:  # noqa: BLE001
            pass

    if res["ip"] == "-":
        res["ip"] = ip_from_arp()           # fallback: the camera has talked to the PC, so it is in the ARP table
    if res["ip"] != "-":
        rx, tx = ping(res["ip"])
        res["ping"] = f"{rx}/{tx} replies"
    return res


def report(res):
    lines = [f"DFM link: {res['link']}",
             f"DFM camera: {res.get('camera', '-')}  IP {res['ip']}  ping {res['ping']}",
             f"DFM settings ({res.get('mode', '-')}): {res.get('resolution', '-')} px,"
             f" exposure {res.get('exposure_us', '-')} us,"
             f" gain {res.get('gain_db', '-')} dB, white balance {res.get('wb', '-')}",
             f"DFM picture: {res['file']}  average: {res['avg_file']}  ({res['stats']})",
             f"DFM image format: {res.get('format', '-')}"
             + (f", {res['frames_note']}" if res.get("frames_note") else "")]
    if res["error"]:
        lines.append(f"!! DFM FAIL: {res['error']}")
    return lines


if __name__ == "__main__":
    name = sys.argv[1] if len(sys.argv) > 1 else "dfm_test"
    exp = DFM_EXPOSURE_US
    use_auto = None
    if "--exposure" in sys.argv:
        exp = float(sys.argv[sys.argv.index("--exposure") + 1])
        use_auto = False
    if "--fixed" in sys.argv:
        use_auto = False
    if "--auto" in sys.argv:
        use_auto = True
    for ln in report(snap(name, exposure_us=exp, wb_calibrate=(name == "wbcal"), auto=use_auto)):
        print(ln)
