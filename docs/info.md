
## How it works

**ProtoHub** is a 4-tile reconfigurable protocol hub and autonomous hardware protocol bridge built for the Jane Street Protocol Emulator Challenge (8×4 tiles, IHP 130nm CMOS5L, 60 MHz).

Instead of dedicating fixed silicon to individual peripherals, ProtoHub exposes a single Host SPI Mode 0 interface (`HOST_SCLK`, `HOST_MOSI`, `HOST_CS_N`, `HOST_MISO`, `HOST_IRQ_N`) to a host MCU and routes the remaining 19 user pins through a non-blocking Pin Crossbar to four identical, reprogrammable **Proto-Tiles**. Each tile pairs a compact 16-bit micro-sequencer with strictly generic 1-bit datapath primitives (programmable fractional divider, configurable shifter, 3-input Bit-Codec LUT for NRZ/Manchester/NRZI, run-length counter, and programmable LFSR) so any tile can be loaded at runtime to emulate protocols such as UART, SPI, I2C, CAN, JTAG/SWD, WS2812B, 10BASE-T Ethernet, Low-Speed USB, or custom wire protocols. Tiles can also stream directly into one another via an internal **Tile-to-Tile Stream Crossbar** for zero-CPU protocol translation.

## How to test

1. Supply a 60 MHz system clock (`clk`) and pulse `rst_n` low to reset the design.
2. Connect an SPI Mode 0 master to the host bus:
   - `ui[0]`: `HOST_SCLK`
   - `ui[1]`: `HOST_MOSI`
   - `ui[2]`: `HOST_CS_N` (active low)
   - `uo[0]`: `HOST_MISO`
   - `uo[1]`: `HOST_IRQ_N` (active low)
3. **Bring-up check:** Pull `HOST_CS_N` low and clock out 1 byte over SPI Mode 0. The chip responds with its Chip ID `0x46` (`'F'`) on `HOST_MISO`.
4. **Protocol emulation:** Load a compiled tile program and crossbar configuration over the Host SPI bus, then push/pop payload bytes through the tile TX/RX FIFOs while probing the mapped pins on `ui[3:7]`, `uo[2:7]`, and `uio[0:7]`.

## External hardware

- **Host controller:** Any SPI-capable microcontroller (e.g., the Tiny Tapeout RP2350 demo board) to load bitstreams and exchange FIFO data over the 4-wire Host SPI bus.
- **Protocol-specific Pmods (optional):** Pull-up resistors for open-drain buses (I2C, 1-Wire), a CAN transceiver Pmod for CAN bus, or a 10BASE-T Ethernet transformer/PHY Pmod for Ethernet testing.
