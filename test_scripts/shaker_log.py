"""
PC logger for the MCS_ETH health checks (vibration campaign) and the shaker test.

The board gives every health check a unique number (HC01, HC02, ... printed as "HCID HCnn").
You give the test stage (e.g. PRE, MOUNTED, X_SINE, X_RANDOM, X_DISMOUNT). Files are named

    HCnn_<stage>_<date>_<time>.txt          console log of that check
    HCnn_<stage>_lepton.png                 Lepton image of that check (raw 16-bit when the board sends IMG16:
                                            the values are the radiometric counts, centi-kelvin with TLinear)
    HCnn_<stage>_lepton_view.png            8-bit view of it, for looking at
    HCnn_<stage>_dfm.png / _dfm_avg.png     DFM picture taken over Ethernet at the end of the check
                                            (dfm_snap.py, fixed exposure; skip with --no-dfm)

A repeated check gets the next HC number from the board, so nothing is overwritten.
At the end of each check a table row is printed and added to health_checks.csv (one row per check,
opens in Excel; the "notes" column is left empty for you).

Close the CCS Serial Console and PuTTY first: only one program can use the COM port.
Stop with Ctrl+C.

Usage (Anaconda Prompt):
    pip install pyserial numpy pillow python-can   (once)
    python shaker_log.py COM3 X_SINE           stage given on the command line (UART through the MSP-FET)
    python shaker_log.py COM3                  asks for the stage
    python shaker_log.py COM3 X_SINE --no-dfm  without the automatic DFM picture

Over CAN instead of the MSP-FET (box closed). The board sends the same text on CAN ID 0x151 at 1 Mbit/s
(SHAKER_CAN_CONSOLE 1 in bringup.c); CAN_H / CAN_L are Gecko pins 11 / 10, GND pin 12:
    python shaker_log.py CANFD2 X_SINE                 Waveshare USB-CAN-FD(-B), channel CAN2 (CANFD1 = CAN1);
                                                       needs x64/ControlCANFD.dll from Waveshare next to this script,
                                                       switches the adapter's 120 ohm termination on by itself
    python shaker_log.py CAN X_SINE                    PEAK PCAN-USB (channel PCAN_USBBUS1)
    python shaker_log.py CAN:kvaser:0 X_SINE           Kvaser, channel 0
    python shaker_log.py CAN:slcan:COM7 X_SINE         CANable / slcan adapter on COM7
    python shaker_log.py CAN:ixxat:0 X_SINE            IXXAT
    python shaker_log.py CAN:vector:0 X_SINE           Vector
"""
import csv
import os
import re
import sys
from datetime import datetime

import numpy as np
import serial
from PIL import Image

NO_DFM = "--no-dfm" in sys.argv
ARGS = [a for a in sys.argv[1:] if not a.startswith("--")]
PORT = ARGS[0] if len(ARGS) > 0 else "COM3"
STAGE = ARGS[1] if len(ARGS) > 1 else input("Test stage of this health check (e.g. X_SINE): ").strip()
STAGE = STAGE.upper().replace(" ", "_") or "NOSTAGE"
W, H = 160, 120
RED, GREEN, YELLOW, RESET = "\033[91m", "\033[92m", "\033[93m", "\033[0m"

CAN_TEXT_ID = 0x151        # health-check text from the board (uart.h: UART_CAN_TEXT_ID)
CAN_STATUS_ID = 0x150      # 8-byte status frame at the end of each check
CAN_BITRATE = 1000000


class CanLines:
    """Reads the board's CAN text frames and gives them back line by line, like serial.readline()."""

    def __init__(self, spec):
        import can                                  # pip install python-can
        parts = spec.split(":")
        iface = parts[1] if len(parts) > 1 and parts[1] else "pcan"
        default_ch = {"pcan": "PCAN_USBBUS1"}.get(iface, "0")
        chan = parts[2] if len(parts) > 2 and parts[2] else default_ch
        self.bus = can.Bus(interface=iface, channel=chan, bitrate=CAN_BITRATE)
        self.buf = bytearray()
        self.desc = f"CAN ({iface}, {chan}, {CAN_BITRATE // 1000} kbit/s)"

    def readline(self):
        while b"\n" not in self.buf:
            msg = self.bus.recv(timeout=1.0)
            if msg is None:
                return b""                          # nothing for 1 s: like a serial timeout
            if msg.is_extended_id or msg.is_error_frame:
                continue
            if msg.arbitration_id == CAN_TEXT_ID:
                self.buf += bytes(msg.data)
            elif msg.arbitration_id == CAN_STATUS_ID and len(msg.data) == 8:
                d = msg.data
                fail = d[0] | (d[1] << 8)
                print(f"{YELLOW}[CAN status frame: HC{(d[2] << 8) | d[3]:02d}, fail mask 0x{fail:04X}, "
                      f"5V5 {d[6] * 2} mA, U13 {int.from_bytes(d[7:8], 'big', signed=True)} C]{RESET}")
        i = self.buf.index(b"\n")
        line = bytes(self.buf[:i + 1])
        del self.buf[:i + 1]
        return line

    def close(self):
        self.bus.shutdown()


class WaveshareLines:
    """Waveshare USB-CAN-FD / USB-CAN-FD-B through its own ControlCANFD.dll (ZLG-compatible API), Windows only."""

    DEV_TYPE = 41                       # ZCAN_USBCANFD_200U (ControlCANFD.h)

    def __init__(self, channel_no):
        import ctypes as ct
        import struct

        class CanFrame(ct.Structure):
            _fields_ = [("can_id", ct.c_uint), ("can_dlc", ct.c_ubyte), ("pad", ct.c_ubyte),
                        ("res0", ct.c_ubyte), ("res1", ct.c_ubyte), ("data", ct.c_ubyte * 8)]

        class RxData(ct.Structure):
            _fields_ = [("frame", CanFrame), ("timestamp", ct.c_ulonglong)]

        class FdCfg(ct.Structure):
            _fields_ = [("acc_code", ct.c_uint), ("acc_mask", ct.c_uint), ("abit_timing", ct.c_uint),
                        ("dbit_timing", ct.c_uint), ("brp", ct.c_uint), ("filter", ct.c_ubyte),
                        ("mode", ct.c_ubyte), ("pad", ct.c_ushort), ("reserved", ct.c_uint)]

        class InitCfg(ct.Structure):
            _fields_ = [("can_type", ct.c_uint), ("canfd", FdCfg)]

        here = os.path.dirname(os.path.abspath(__file__))
        arch = "x64" if struct.calcsize("P") == 8 else "x86"
        dll_path = os.path.join(here, arch, "ControlCANFD.dll")
        if not os.path.exists(dll_path):
            raise RuntimeError(f"{dll_path} not found (unzip Waveshare's USB-CAN-FD library next to this script)")
        dll = ct.WinDLL(dll_path)
        dll.ZCAN_OpenDevice.restype = ct.c_void_p
        dll.ZCAN_OpenDevice.argtypes = [ct.c_uint, ct.c_uint, ct.c_uint]
        dll.ZCAN_CloseDevice.argtypes = [ct.c_void_p]
        for fn in ("ZCAN_SetAbitBaud", "ZCAN_SetDbitBaud", "ZCAN_SetCANFDStandard", "ZCAN_SetResistanceEnable"):
            getattr(dll, fn).argtypes = [ct.c_void_p, ct.c_uint, ct.c_uint]
            getattr(dll, fn).restype = ct.c_uint
        dll.ZCAN_InitCAN.restype = ct.c_void_p
        dll.ZCAN_InitCAN.argtypes = [ct.c_void_p, ct.c_uint, ct.POINTER(InitCfg)]
        dll.ZCAN_StartCAN.argtypes = [ct.c_void_p]
        dll.ZCAN_ResetCAN.argtypes = [ct.c_void_p]
        dll.ZCAN_GetReceiveNum.argtypes = [ct.c_void_p, ct.c_ubyte]
        dll.ZCAN_GetReceiveNum.restype = ct.c_uint
        dll.ZCAN_Receive.argtypes = [ct.c_void_p, ct.POINTER(RxData), ct.c_uint, ct.c_int]
        dll.ZCAN_Receive.restype = ct.c_uint

        self.dll, self.RxData = dll, RxData
        self.dev = dll.ZCAN_OpenDevice(self.DEV_TYPE, 0, 0)
        if not self.dev:
            raise RuntimeError("Waveshare adapter not found: USB plugged in? driver installed? "
                               "Close the Waveshare CAN tool first (only one program can open it).")
        idx = channel_no - 1                    # CAN1 = 0, CAN2 = 1
        if not dll.ZCAN_SetAbitBaud(self.dev, idx, CAN_BITRATE):
            raise RuntimeError("could not set 1 Mbit/s on the adapter")
        dll.ZCAN_SetDbitBaud(self.dev, idx, CAN_BITRATE)    # data phase unused (classic frames)
        dll.ZCAN_SetCANFDStandard(self.dev, idx, 0)         # ISO CAN FD
        term = dll.ZCAN_SetResistanceEnable(self.dev, idx, 1)   # 120 ohm termination in the adapter
        cfg = InitCfg()
        cfg.can_type = 1                        # TYPE_CANFD: the USB-CAN-FD is a CAN FD device (also receives classic)
        cfg.canfd.acc_code, cfg.canfd.acc_mask, cfg.canfd.mode = 0, 0xFFFFFFFF, 0   # accept all, normal mode (ACKs)
        self.ch = dll.ZCAN_InitCAN(self.dev, idx, ct.byref(cfg))
        if not self.ch or not dll.ZCAN_StartCAN(self.ch):
            dll.ZCAN_CloseDevice(self.dev)
            raise RuntimeError(f"could not start channel CAN{channel_no}")
        self.buf = bytearray()
        self.rx = (RxData * 200)()
        self.desc = (f"Waveshare USB-CAN-FD, CAN{channel_no}, {CAN_BITRATE // 1000} kbit/s, "
                     f"termination {'ON' if term else 'not confirmed (set the DIP switch)'}")

    def _poll(self):
        n = self.dll.ZCAN_GetReceiveNum(self.ch, 0)         # classic CAN frames waiting
        if n == 0:
            return 0
        got = self.dll.ZCAN_Receive(self.ch, self.rx, min(n, len(self.rx)), 0)
        for i in range(got):
            f = self.rx[i].frame
            if f.can_id & 0xE0000000:                       # extended, remote or error frame: not ours
                continue
            ident = f.can_id & 0x7FF
            data = bytes(f.data[:min(f.can_dlc, 8)])
            if ident == CAN_TEXT_ID:
                self.buf += data
            elif ident == CAN_STATUS_ID and len(data) == 8:
                fail = data[0] | (data[1] << 8)
                print(f"{YELLOW}[CAN status frame: HC{(data[2] << 8) | data[3]:02d}, fail mask 0x{fail:04X}, "
                      f"5V5 {data[6] * 2} mA, U13 {int.from_bytes(data[7:8], 'big', signed=True)} C]{RESET}")
        return got

    def readline(self):
        import time
        t0 = time.time()
        while b"\n" not in self.buf:
            if self._poll() == 0:
                if time.time() - t0 > 1.0:
                    return b""                  # nothing for 1 s: like a serial timeout
                time.sleep(0.01)
        i = self.buf.index(b"\n")
        line = bytes(self.buf[:i + 1])
        del self.buf[:i + 1]
        return line

    def close(self):
        try:
            self.dll.ZCAN_ResetCAN(self.ch)
        finally:
            self.dll.ZCAN_CloseDevice(self.dev)


_ws = re.match(r"^CANFD([12])$", PORT.upper())
if _ws:
    try:
        ser = WaveshareLines(int(_ws.group(1)))
    except Exception as ex:  # noqa: BLE001
        print(f"{RED}!! Could not open the Waveshare CAN adapter: {ex}{RESET}")
        sys.exit(1)
    source = ser.desc
elif PORT.upper().startswith("CAN"):
    try:
        ser = CanLines(PORT)
    except Exception as ex:  # noqa: BLE001
        print(f"{RED}!! Could not open the CAN adapter ({PORT}): {ex}{RESET}")
        print("   Check: adapter plugged in, its driver installed (PEAK: PCAN-Basic), python-can installed,")
        print("   and the right interface name, e.g. CAN, CAN:kvaser:0, CAN:slcan:COM7.")
        sys.exit(1)
    source = ser.desc
else:
    ser = serial.Serial(PORT, 9600, timeout=1)
    source = PORT
print(f"Listening on {source}, stage {STAGE}. Switch the 28 V supply on now.  (Ctrl+C to stop)")

log = None              # file of the current health check
pending = []            # lines received before the board printed its HCID
hcid = None
result = "?"
img_name = "-"
rows, img_hdr, img_bits = [], None, 8
saved_files = []        # images saved before the HC number was known (renamed once it is)
HC_RE = re.compile(r"\b(HC\d{2,})\b")


def set_hcid(new):
    """Take the board's HC number (from the HCID line or, if that was missed, from the summary)."""
    global hcid, img_name
    if hcid:
        return
    hcid = new
    open_log(f"{hcid}_{STAGE}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.txt")
    for old in list(saved_files):               # rename images saved under a temporary name
        tail = old.split("_lepton", 1)[1] if "_lepton" in old else ""
        new_name = f"{hcid}_{STAGE}_lepton{tail}"
        try:
            os.replace(old, new_name)
            if img_name == old:
                img_name = new_name
        except OSError:
            pass
    saved_files.clear()


def open_log(name):
    global log
    if log:
        log.close()
    log = open(name, "a", encoding="utf-8", buffering=1)
    for ln in pending:
        log.write(ln + "\n")
    pending.clear()
    print(f"{YELLOW}--> logging to {name}{RESET}")


def write(line):
    if log:
        log.write(line + "\n")
    else:
        pending.append(line)
        if len(pending) > 400:          # no HCID (other firmware mode): fall back to a stage-only name
            open_log(f"{STAGE}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.txt")


def save_image(rows, vmin, vmax):
    prefix = f"{hcid}_{STAGE}" if hcid else f"{STAGE}_{datetime.now().strftime('%H%M%S')}"
    name = f"{prefix}_lepton.png"
    if not hcid:
        saved_files.extend([name, f"{prefix}_lepton_view.png"])
    if img_bits == 16:
        img = np.frombuffer(b"".join(rows), dtype=">u2").reshape(H, W).astype(np.uint16)
        Image.fromarray(img).save(name)                              # raw 16-bit, full resolution
        view = ((img.astype(float) - img.min()) / max(1, img.max() - img.min()) * 255).astype(np.uint8)
        Image.fromarray(view).resize((W * 4, H * 4), Image.NEAREST).save(f"{prefix}_lepton_view.png")
    else:
        img = np.frombuffer(b"".join(rows), dtype=np.uint8).reshape(H, W)
        Image.fromarray(img).resize((W * 4, H * 4), Image.NEAREST).save(name)
    text = f"[saved image {name}, raw {vmin}..{vmax}"
    if vmin > 20000:
        text += f" = {vmin / 100 - 273.15:.1f}..{vmax / 100 - 273.15:.1f} C"
    return name, text + "]"


try:
    while True:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("ascii", "replace").rstrip("\r\n")
        now = datetime.now().strftime("%H:%M:%S")

        # A new start of the board while the logger keeps running: next check, new file.
        if "SHAKER TEST:" in line and log:
            log.close()
            log, hcid, result, img_name = None, None, "?", "-"

        # Lepton image rows: saved as PNG, not written to the text log.
        if line.startswith("IMG"):
            parts = line.split()
            img_bits = 16 if parts[0] == "IMG16" else 8
            img_hdr = (int(parts[3]), int(parts[4]))
            rows = []
            continue
        if img_hdr and line == "END":
            if len(rows) == H:
                img_name, msg = save_image(rows, *img_hdr)
            else:
                msg = f"[image incomplete: {len(rows)}/{H} rows, not saved]"
            write(f"{now}  {msg}")
            print(f"{now}  {msg}")
            img_hdr = None
            continue
        if img_hdr and len(line) == (4 if img_bits == 16 else 2) * W:
            try:
                rows.append(bytes.fromhex(line))
            except ValueError:
                rows.append(rows[-1] if rows else bytes(W * img_bits // 8))
            if len(rows) % 30 == 0:
                print(f"{now}  image {len(rows)}/{H} rows")
            continue

        write(f"{now}  {line}")

        if line.startswith("HCID "):
            set_hcid(line.split()[1])
        elif not hcid and ("HEALTH CHECK" in line or "your table" in line):
            m = HC_RE.search(line)              # HCID line missed: take the number from the summary
            if m:
                set_hcid(m.group(1))

        if "RESULT:" in line:
            result = "PASS" if "PASS" in line else "FAIL"

        if "FAIL" in line or "!!" in line:
            print(f"{RED}{now}  {line}{RESET}")
        elif "RESULT: PASS" in line:
            print(f"{GREEN}{now}  {line}{RESET}")
        else:
            print(f"{now}  {line}")

        if "switch the 28 V supply OFF" in line and hcid:
            dfm_file, dfm_link, dfm_ping = "-", "-", "-"
            if not NO_DFM:
                print(f"{YELLOW}Taking the DFM picture over Ethernet... keep the supply ON{RESET}")
                try:
                    import dfm_snap
                    res = dfm_snap.snap(f"{hcid}_{STAGE}")
                    for ln in dfm_snap.report(res):
                        write(f"{datetime.now().strftime('%H:%M:%S')}  {ln}")
                        print(f"{RED if ln.startswith('!!') else ''}{ln}{RESET}")
                    dfm_file, dfm_link, dfm_ping = res["avg_file"], res["link"], res["ping"]
                except Exception as ex:  # noqa: BLE001
                    print(f"{RED}!! DFM picture failed: {ex}{RESET}")
            row = (f"{hcid} | {STAGE} | {datetime.now().strftime('%Y-%m-%d %H:%M')} | {result} | {img_name}"
                   f" | {dfm_file} | link {dfm_link} | ping {dfm_ping}")
            print(f"{YELLOW}TABLE ROW:  {row}{RESET}")
            write(f"TABLE ROW: {row}")
            new_csv = not os.path.exists("health_checks.csv")
            try:
                with open("health_checks.csv", "a", newline="", encoding="utf-8") as fh:
                    wr = csv.writer(fh, delimiter=";")      # ";" so Excel with Swiss/European settings splits the columns
                    if new_csv:
                        wr.writerow(["HC", "stage", "date time", "result", "lepton image", "dfm image",
                                     "link", "ping", "log file", "notes"])
                    wr.writerow([hcid, STAGE, datetime.now().strftime("%Y-%m-%d %H:%M"), result, img_name,
                                 dfm_file, dfm_link, dfm_ping, log.name if log else "-", ""])
                print(f"{YELLOW}Row added to health_checks.csv{RESET}")
            except PermissionError:
                print(f"{RED}!! health_checks.csv is open in Excel: row NOT added, close Excel and copy the row above{RESET}")
            print(f"{YELLOW}You can switch the 28 V supply OFF now.{RESET}")
except KeyboardInterrupt:
    pass
finally:
    ser.close()
    if log:
        log.close()
    print("\nStopped.")
