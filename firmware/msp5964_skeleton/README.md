# DPHI MSP430FR5964 DevKit skeleton

A bare-metal starting point for the DPHI MSP430FR5964 DevKit: a Code Composer Studio
project using TI driverlib. Every file is flat and polled, so it reads top to bottom,
starting with `main.c`.

On the UART, the demo prints a banner, a FRAM boot counter (skipped if no FRAM answers)
and the TCAN4550 device ID. After that, every second it prints the uptime and both
temperatures (`up 12 s  ext 24.7 C  int 27 C`) and sends CAN frame `0x123` with a
counter in bytes 0-3. It prints every CAN frame it receives and echoes anything you type.

## Layout

| Path | Content |
|------|---------|
| `main.c` | Demo: init, then the main loop |
| `board.h` / `board.c` | Every pin and clock, `clock_init()` (16 MHz), `gpio_init()` |
| `uart.c` | UART output (strings, numbers) and `uart_getc()` |
| `tick.c` | 1 ms timer interrupt, `millis()` |
| `temp.c` | LM94022 board sensor and MCU internal sensor (ADC12_B) |
| `fram.c` | FM24V10 I2C FRAM: presence check, read, write |
| `can.c` / `can.h` | `can_init()`, `can_send()`, `can_receive()`, `CAN_FD_ENABLE` switch |
| `tcan_spi.c` | SPI register access that the TI TCAN4550 driver calls |
| `tcan/` | TI TCAN4550 driver, copied unchanged from `msp430fr5964-firmware` |
| `driverlib/` | TI MSP430 driverlib |
| `lnk_msp430fr5964.cmd`, `targetConfigs/` | Linker script and debug probe configuration |

## Build and flash (CCS 21)

1. **File → Import Projects…** and select this folder.
2. Select the `Debug` or `Release` build configuration and build with
   **Project → Build Project**. This needs the MSP430 compiler 21.6 LTS.
3. Connect an MSP-FET to the `X_SbW1` header and power the board.
4. Choose **Run → Start Debugging** (F5). This flashes the MCU using
   `targetConfigs/MSP430FR5964.ccxml` and stops at `main()`. Press **Continue** (F5)
   to run. The program stays in FRAM and runs again on every reset.
5. Open a terminal on the UART: 115200 baud, 8N1.

To switch to CAN-FD, set `CAN_FD_ENABLE` to `1` in `can.h`. That gives a 1 Mbit/s
arbitration phase, a 2 Mbit/s data phase and 64-byte frames. The default is classic
CAN at 1 Mbit/s.

## Default pinout

| Function | Pin | Peripheral |
|----------|-----|------------|
| UART TX / RX (`X_UART`, TTL-232R-3V3 cable) | P2.0 / P2.1 | eUSCI_A0 |
| TCAN4550 SIMO / SOMI / SCLK | P5.0 / P5.1 / P5.2 | eUSCI_B1 SPI |
| TCAN4550 /CS | P5.3 | GPIO |
| TCAN4550 /INT (not used, the demo polls) | P3.6 | GPIO input |
| TCAN4550 RST (active high) | P3.7 | GPIO |
| TCAN4550 WAKE | P6.0 | GPIO, held low |
| FM24V10 FRAM SDA / SCL (address 0x52) | P1.6 / P1.7 | eUSCI_B0 I2C |
| LM94022 temperature sensor | P1.0 (A0) | ADC12_B |
| LED1, also RS-485 /RE | P2.2 | GPIO, held high |
| LED2 heartbeat, also RS-485 DE | P2.7 | GPIO |

The RS-485 transceiver shares the UART lines with `X_UART`. `gpio_init()` drives
P2.2 high to switch its receiver off. Otherwise the receiver drives the RX line and
the UART receives garbage. That is why LED1 is always on.

Do not edit the files in `tcan/`. To update the driver, copy them again from
`msp430fr5964-firmware/common/platform/drivers`.
