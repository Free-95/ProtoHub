# SPDX-FileCopyrightText: © 2027 Tejas Patel
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


async def spi_transfer(dut, tx_byte):
    """Bit-bang 1 byte over Host SPI Mode 0 (ui_in[0]=SCLK, ui_in[1]=MOSI, ui_in[2]=CS_N)."""
    rx_byte = 0

    # Assert CS_N low, SCLK low
    dut.ui_in.value = 0b000
    await ClockCycles(dut.clk, 5)

    for bit in range(7, -1, -1):
        mosi = (tx_byte >> bit) & 1
        # Setup MOSI with SCLK=0
        dut.ui_in.value = (0 << 2) | (mosi << 1) | 0
        await ClockCycles(dut.clk, 5)

        # Sample MISO (uo_out[0]) before rising edge
        miso = int(dut.uo_out.value) & 1
        rx_byte = (rx_byte << 1) | miso

        # Rising edge of SCLK
        dut.ui_in.value = (0 << 2) | (mosi << 1) | 1
        await ClockCycles(dut.clk, 5)

        # Falling edge of SCLK
        dut.ui_in.value = (0 << 2) | (mosi << 1) | 0
        await ClockCycles(dut.clk, 5)

    # Deassert CS_N high
    dut.ui_in.value = 0b100
    await ClockCycles(dut.clk, 5)
    return rx_byte


@cocotb.test()
async def test_protohub(dut):
    dut._log.info("Starting ProtoHub Smoke Test")

    # 60 MHz clock (~16.67 ns period)
    clock = Clock(dut.clk, 16, "ns")
    cocotb.start_soon(clock.start())

    # Reset
    dut.ena.value = 1
    dut.ui_in.value = 0b100  # CS_N high (idle)
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    # Confirm all bidirectional pins are safely inputs after reset
    assert int(dut.uio_oe.value) == 0, f"Expected uio_oe=0, got {dut.uio_oe.value}"

    # Transfer 0xA5 and expect Chip ID 0x46 ('F') back on MISO
    rx = await spi_transfer(dut, 0xA5)
    dut._log.info(f"SPI RX: 0x{rx:02X}, uo_out: 0x{int(dut.uo_out.value):02X}")
    assert rx == 0x46, f"Expected Chip ID 0x46, got 0x{rx:02X}"

    # Confirm scratchpad lower 6 bits appeared on uo_out[7:2]
    assert (int(dut.uo_out.value) >> 2) == (0xA5 & 0x3F)
