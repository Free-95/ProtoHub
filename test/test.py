# SPDX-FileCopyrightText: © 2027 Tejas Patel
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


async def spi_txrx(dut, tx_bytes, ui_high=0):
    """Full-duplex Host SPI Mode 0 transaction. Preserves ui_in[7:3] via ui_high."""
    rx_bytes = []
    base = (ui_high & 0x1F) << 3

    # Assert CS_N low, SCLK low
    dut.ui_in.value = base | 0b000
    await ClockCycles(dut.clk, 5)

    for tx in tx_bytes:
        rx = 0
        for bit in range(7, -1, -1):
            mosi = (tx >> bit) & 1
            dut.ui_in.value = base | (0 << 2) | (mosi << 1) | 0
            await ClockCycles(dut.clk, 5)

            miso = int(dut.uo_out.value) & 1
            rx = (rx << 1) | miso

            # Rising edge
            dut.ui_in.value = base | (0 << 2) | (mosi << 1) | 1
            await ClockCycles(dut.clk, 5)

            # Falling edge
            dut.ui_in.value = base | (0 << 2) | (mosi << 1) | 0
            await ClockCycles(dut.clk, 5)
        rx_bytes.append(rx)

    # Deassert CS_N high
    dut.ui_in.value = base | 0b100
    await ClockCycles(dut.clk, 5)
    return rx_bytes


async def reg_write(dut, addr, values, ui_high=0):
    if isinstance(values, int):
        values = [values]
    return await spi_txrx(dut, [0x80 | (addr & 0x7F)] + list(values), ui_high=ui_high)


async def reg_read(dut, addr, count=1, ui_high=0):
    rx = await spi_txrx(dut, [addr & 0x7F] + [0x00] * count, ui_high=ui_high)
    return rx[0], rx[1:]


@cocotb.test()
async def test_protohub(dut):
    dut._log.info("Starting ProtoHub Bus & Crossbar Test")

    clock = Clock(dut.clk, 16, "ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0b100
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    # 1. Verify safe reset state and Chip ID / Version burst read
    assert int(dut.uio_oe.value) == 0
    id_byte, data = await reg_read(dut, 0x00, count=2)
    assert id_byte == 0x46, f"Expected Byte-0 Chip ID 0x46, got 0x{id_byte:02X}"
    assert data == [0x46, 0x01], f"Expected [0x46, 0x01], got {data}"

    # 2. Verify scratchpad write/readback
    await reg_write(dut, 0x05, 0xA5)
    _, data = await reg_read(dut, 0x05, count=1)
    assert data[0] == 0xA5

    # 3. Push-pull routing: route tile_out[0] to uio[0] (pin_en=1, od=0, src=0 -> 0x10)
    #    and tile_out[2] to uo_out[2] (pin_en=1, src=2 -> 0x0A)
    await reg_write(dut, 0x10, 0x10)
    await reg_write(dut, 0x18, 0x0A)
    # scratch_reg = 0xA5 = 0b1010_0101 -> bit0=1, bit2=1
    assert (int(dut.uio_oe.value) & 1) == 1
    assert (int(dut.uio_out.value) & 1) == 1
    assert ((int(dut.uo_out.value) >> 2) & 1) == 1

    # 4. Open-drain routing (I2C mode) on uio[1]: pin_en=1, od=1, src=1 -> 0x19
    await reg_write(dut, 0x11, 0x19)
    # bit1 of 0xA5 is 0 -> open-drain must drive low (oe=1, out=0)
    assert ((int(dut.uio_oe.value) >> 1) & 1) == 1
    assert ((int(dut.uio_out.value) >> 1) & 1) == 0

    # Flip bit1 to 1 (0xA7) -> open-drain must release bus (oe=0)
    await reg_write(dut, 0x05, 0xA7)
    assert ((int(dut.uio_oe.value) >> 1) & 1) == 0

    # 5. Input crossbar: route ui_in[3] (sel=8) to tile_in[0], uio_in[5] (sel=5) to tile_in[1]
    await reg_write(dut, 0x20, (5 << 4) | 8)
    dut.uio_in.value = 1 << 5
    _, mon = await reg_read(dut, 0x06, count=1, ui_high=0b00001)  # ui_in[3] = 1
    assert (mon[0] & 0x03) == 0b11, f"Expected tile_in[1:0]=0b11, got 0x{mon[0]:02X}"
