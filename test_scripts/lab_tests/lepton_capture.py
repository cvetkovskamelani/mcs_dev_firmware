"""
Grab one Lepton 3.1R frame from the MCS_ETH board and save it as PNG.

The board must be running the bring-up firmware (BRINGUP_TEST 1, AUTO_CAPTURE 1). With R21 removed the
board cannot receive commands: it captures and sends a frame by itself after power-up and then every few
seconds. This script just listens on the MSP-FET application UART for the next complete 160 x 120 frame
(up to about 1.5 minutes at 9600 baud) and saves:
    lepton_gray.png     grey scale, 4x enlarged
    lepton_color.png    false colour (inferno), with a scale bar in raw counts

Close the CCS Serial Console and PuTTY first: only one program can use the COM port.

Usage (Anaconda Prompt):
    pip install pyserial            (once)
    python lepton_capture.py COM3
"""
import sys
import time

import numpy as np
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM3"
W, H = 160, 120
TIMEOUT_S = 240

ser = serial.Serial(PORT, 9600, timeout=2)
time.sleep(0.2)
ser.reset_input_buffer()
ser.write(b"c")     # harmless without R21; triggers a capture if R21 is fitted and AUTO_CAPTURE is 0
print(f"Listening on {PORT} for the next image (up to ~1.5 min)...")

rows = []
vmin = vmax = None
in_image = False
t0 = time.time()

while time.time() - t0 < TIMEOUT_S:
    line = ser.readline().decode("ascii", "replace").strip()
    if not line:
        continue
    if line.startswith("IMG"):
        parts = line.split()
        vmin, vmax = int(parts[3]), int(parts[4])
        in_image = True
        print(line)
        continue
    if line == "END":
        if in_image:
            break
        continue                                           # end of an image we joined halfway
    if line.startswith("CAPTURE") or line.startswith("Lepton"):
        print(line)
        continue
    if in_image:
        if len(line) == 2 * W:
            rows.append(bytes.fromhex(line))
            if len(rows) % 20 == 0:
                print(f"  {len(rows)}/{H} rows")
        else:
            print(f"  skipped a damaged row ({len(line)} chars)")
            rows.append(rows[-1] if rows else bytes(W))   # keep the image shape
    elif len(line) != 2 * W:
        print(line)                                        # status / capture report from the board
    # else: a row of an image that started before this script did - skip it, wait for the next IMG

ser.close()

if len(rows) != H:
    sys.exit(f"Got {len(rows)} of {H} rows - no image saved. See the board's messages above.")

img = np.frombuffer(b"".join(rows), dtype=np.uint8).reshape(H, W)

from PIL import Image
Image.fromarray(img).resize((W * 4, H * 4), Image.NEAREST).save("lepton_gray.png")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

raw = vmin + img.astype(float) / 255.0 * (vmax - vmin)
fig, ax = plt.subplots(figsize=(6.4, 4.8))
im = ax.imshow(raw, cmap="inferno")
ax.set_title(f"Lepton 3.1R  (raw {vmin}..{vmax})")
ax.axis("off")
cb = fig.colorbar(im, ax=ax)
cb.set_label("raw counts (centi-kelvin if TLinear is on)")
fig.savefig("lepton_color.png", dpi=150, bbox_inches="tight")

print("Saved lepton_gray.png and lepton_color.png")
if vmin > 20000:
    print(f"Values look like centi-kelvin: {vmin / 100 - 273.15:.1f} C .. {vmax / 100 - 273.15:.1f} C")
