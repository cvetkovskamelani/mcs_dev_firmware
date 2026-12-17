"""
Shows every CAN frame the Waveshare USB-CAN-FD(-B) receives, for checking the bus.

    python can_watch.py            channel CAN2, 1 Mbit/s
    python can_watch.py 1          channel CAN1

Needs x64/ControlCANFD.dll (Waveshare library) next to this script. Close the Waveshare tool first.
The board in RAILS_CAN_TEST mode sends ID 0x152 every second: count, PG bits, 3V3 and 5V5 current.
Ctrl+C to stop.
"""
import ctypes as ct
import os
import struct
import sys
import time

CHANNEL = int(sys.argv[1]) if len(sys.argv) > 1 else 2
BITRATE = 1000000
DEV_TYPE = 41                   # ZCAN_USBCANFD_200U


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
dll = ct.WinDLL(os.path.join(here, "x64" if struct.calcsize("P") == 8 else "x86", "ControlCANFD.dll"))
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

# Try the device types the Waveshare/ZLG library knows (41 = USBCANFD_200U is the documented one).
dev = None
for dev_type in (41, 42, 43, 33, 21, 20, 4):
    for dev_index in (0, 1):
        dev = dll.ZCAN_OpenDevice(dev_type, dev_index, 0)
        if dev and dev != 0xFFFFFFFF and dev != 0xFFFFFFFFFFFFFFFF:
            print(f"Adapter opened as device type {dev_type}, index {dev_index}")
            break
        dev = None
    if dev:
        break
if not dev:
    sys.exit("Adapter not found with any device type.\n"
             "Check: Waveshare tool (CANFDTool) closed? USB cable in? In Device Manager the adapter must\n"
             "show without a yellow warning sign (driver installed). Does the Waveshare tool itself find it?")
idx = CHANNEL - 1
dll.ZCAN_SetAbitBaud(dev, idx, BITRATE)
dll.ZCAN_SetDbitBaud(dev, idx, BITRATE)
dll.ZCAN_SetCANFDStandard(dev, idx, 0)
term = dll.ZCAN_SetResistanceEnable(dev, idx, 1)
cfg = InitCfg()
cfg.can_type = 1
cfg.canfd.acc_code, cfg.canfd.acc_mask, cfg.canfd.mode = 0, 0xFFFFFFFF, 0
ch = dll.ZCAN_InitCAN(dev, idx, ct.byref(cfg))
if not ch or not dll.ZCAN_StartCAN(ch):
    dll.ZCAN_CloseDevice(dev)
    sys.exit(f"Could not start CAN{CHANNEL}")
print(f"Listening on CAN{CHANNEL}, {BITRATE // 1000} kbit/s, termination {'ON' if term else 'not confirmed'}. "
      "Power the board now. Ctrl+C to stop.")

rx = (RxData * 200)()
count = 0
last = time.time()
try:
    while True:
        n = dll.ZCAN_GetReceiveNum(ch, 0)
        if n == 0:
            if time.time() - last > 5:
                print("  ... nothing received for 5 s")
                last = time.time()
            time.sleep(0.02)
            continue
        got = dll.ZCAN_Receive(ch, rx, min(n, len(rx)), 0)
        for i in range(got):
            f = rx[i].frame
            ident = f.can_id & 0x1FFFFFFF
            data = bytes(f.data[:min(f.can_dlc, 8)])
            count += 1
            line = f"{count:6d}  ID 0x{ident:03X}  [{len(data)}] {data.hex(' ')}"
            if ident == 0x152 and len(data) == 8:
                pg = data[2]
                line += (f"   #{(data[0] << 8) | data[1]}  PG3V3 {'ok' if pg & 1 else 'LOW'}"
                         f"  PG5V5 {'ok' if pg & 2 else 'LOW'}"
                         f"  3V3 {((data[4] << 8) | data[5]) / 10:.1f} mA"
                         f"  5V5 {((data[6] << 8) | data[7]) / 10:.1f} mA")
            print(line)
        last = time.time()
except KeyboardInterrupt:
    pass
finally:
    dll.ZCAN_ResetCAN(ch)
    dll.ZCAN_CloseDevice(dev)
