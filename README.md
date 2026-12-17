# MCS firmware and test scripts

Firmware and bench/vibration test tools for the Modular Camera System (MCS) payload, board MCS_ETH rev 1.3.

## Contents

- `firmware/msp5964_skeleton/`: Code Composer Studio project for the MSP430FR5964 (bring-up, health checks, TCAN4550 CAN, FLIR Lepton capture, rail and temperature monitoring). Open it in CCS with *File > Import > CCS Projects*.
  Main build flags are at the top of `bringup.c`: `SHAKER_MODE`, `RAILS_CAN_TEST`, `I3V3_SENSE_FITTED`, `SHAKER_CAN_CONSOLE`, `LEPTON_SPI_DIV`.
- `test_scripts/`: PC-side Python tools.
  - `shaker_log.py`: runs a health check and logs it (`COM3`, `CANFD1`/`CANFD2` for the Waveshare USB-CAN-FD, or `CAN[:iface:chan]` for python-can).
  - `dfm_snap.py`: DFM GigE camera snapshot (auto exposure/gain/white balance, then locked; `wbcal`, `--exposure`, `--fixed`, `--auto`).
  - `dfm_white_balance.json`: saved white-balance values.
  - `focus_dfm.py`: live lens-focus helper (sharpness at centre and four corners).
  - `compare_images.py`: before/after image comparison.
  - `can_watch.py`: CAN frame viewer for the Waveshare adapter.
  - `lab_tests/lepton_capture.py`: early Lepton capture helper.
  - `MassDump/`: Fusion 360 script that dumps mass properties.
  - `x64/`, `x86/`: Waveshare ControlCANFD library used by the CAN scripts.

Test logs, images and CSV results are not tracked (see `.gitignore`).
