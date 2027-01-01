# SPDX-FileCopyrightText: © 2027 Tejas Patel
# SPDX-License-Identifier: Apache-2.0

import cocotb
import os
import sys
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "tools")))
from protoasm import assemble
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

    # 3. Push-pull + Open-drain routing driven by Tile 1 (tile_out[2]=1, tile_out[3]=0)
    await load_tile_imem(dut, 0x40, assemble("""
        SET_PIN oe0=1 oe1=1 out0=1 out1=0
    hold:
        JMP hold
    """))
    await reg_write(dut, 0x02, 0x02)  # Enable Tile 1
    await ClockCycles(dut.clk, 10)

    await reg_write(dut, 0x10, 0x12)  # uio[0] = push-pull, src=2 (Tile 1 out0 = 1)
    await reg_write(dut, 0x18, 0x0A)  # uo_out[2] = src=2 (Tile 1 out0 = 1)
    await reg_write(dut, 0x11, 0x1B)  # uio[1] = open-drain, src=3 (Tile 1 out1 = 0 -> drives low)
    assert (int(dut.uio_oe.value) & 1) == 1
    assert (int(dut.uio_out.value) & 1) == 1
    assert ((int(dut.uo_out.value) >> 2) & 1) == 1
    assert ((int(dut.uio_oe.value) >> 1) & 1) == 1
    assert ((int(dut.uio_out.value) >> 1) & 1) == 0

    # Route uio[1] (open-drain) to src=2 (Tile 1 out0 = 1) -> open-drain must release bus (oe=0)
    await reg_write(dut, 0x11, 0x1A)
    assert ((int(dut.uio_oe.value) >> 1) & 1) == 0

    # 5. Input crossbar: route ui_in[3] (sel=8) to tile_in[0], uio_in[5] (sel=5) to tile_in[1]
    await reg_write(dut, 0x20, (5 << 4) | 8)
    dut.uio_in.value = 1 << 5
    _, mon = await reg_read(dut, 0x06, count=1, ui_high=0b00001)  # ui_in[3] = 1
    assert (mon[0] & 0x03) == 0b11, f"Expected tile_in[1:0]=0b11, got 0x{mon[0]:02X}"


async def load_tile_imem(dut, tile_base, words):
    """Load 16-bit instructions into a Proto-Tile IMEM starting at address 0."""
    await reg_write(dut, tile_base + 0x02, 0x00)  # IMEM_ADDR = 0
    for w in words:
        await reg_write(dut, tile_base + 0x03, [w & 0xFF, (w >> 8) & 0xFF])


@cocotb.test()
async def test_protohub_uart_tx(dut):
    """Load a 7-instruction UART 8N1 TX program into Tile 0 and decode 0x48 ('H') on uo_out[2]."""
    dut._log.info("Starting ProtoHub Tile 0 UART TX Test")

    clock = Clock(dut.clk, 16, "ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0b100
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    TILE0 = 0x30

    # 8-instruction cycle-exact UART 8N1 TX program (12 clocks/bit when div_val = 9)
    # 0: SET_PIN   oe0=1, out0=1, wait=0   -> idle high
    # 1: FIFO_POP  blocking=1              -> wait for TX byte
    # 2: SET_PIN   oe0=1, out0=0, wait=1   -> start bit (low, 12 clks with LOAD_CNT)
    # 3: LOAD_CNT  X, 8                    -> 8 data bits
    # 4: SHIFT_OUT pin=0, lsb, adv=1, w=1  -> shift out 1 bit (12 clks with DJNZ)
    # 5: DJNZ      X, 4                    -> loop 8 times
    # 6: SET_PIN   oe0=1, out0=1, wait=1   -> stop bit (high)
    # 7: JMP_COND  Always, 1               -> wait for next byte
    uart_tx_prog = [
        0x1550,  # SET_PIN   oe_mask=01, oe_val=01, out_mask=01, out_val=01, wait=0
        0x6800,  # FIFO_POP  blocking=1
        0x1541,  # SET_PIN   oe_mask=01, oe_val=01, out_mask=01, out_val=00, wait=1
        0x8008,  # LOAD_CNT  X, 8
        0x4011,  # SHIFT_OUT pin=0, codec=0, lsb=0, adv=1, wait=1
        0x9004,  # DJNZ      X, pc=4
        0x1551,  # SET_PIN   oe_mask=01, oe_val=01, out_mask=01, out_val=01, wait=1
        0xA001,  # JMP       pc=1
    ]

    await load_tile_imem(dut, TILE0, uart_tx_prog)
    await reg_write(dut, TILE0 + 0x05, [9, 0])  # div_val = 9 -> 12 clocks/bit
    await reg_write(dut, 0x18, 0x08)            # Route tile_out[0] -> uo_out[2] (pin_en=1, src=0)
    await reg_write(dut, 0x02, 0x01)            # GLOBAL_CTRL: enable Tile 0

    await ClockCycles(dut.clk, 10)
    assert ((int(dut.uo_out.value) >> 2) & 1) == 1, "UART TX line must idle high"

    # Push 'H' (0x48 = 0b0100_1000) into Tile 0 TX FIFO and sample the wire concurrently
    async def capture_uart_byte(bit_clks=12):
        # Wait for start bit falling edge on uo_out[2]
        for _ in range(1000):
            if ((int(dut.uo_out.value) >> 2) & 1) == 0:
                break
            await ClockCycles(dut.clk, 1)
        else:
            raise AssertionError("Timed out waiting for UART start bit")

        # Move to center of start bit, verify low
        await ClockCycles(dut.clk, bit_clks // 2)
        assert ((int(dut.uo_out.value) >> 2) & 1) == 0, "Start bit not low at mid-bit"

        # Sample 8 data bits LSB-first
        val = 0
        for b in range(8):
            await ClockCycles(dut.clk, bit_clks)
            bit_val = (int(dut.uo_out.value) >> 2) & 1
            val |= (bit_val << b)

        # Verify stop bit high
        await ClockCycles(dut.clk, bit_clks)
        assert ((int(dut.uo_out.value) >> 2) & 1) == 1, "Stop bit not high"
        return val

    rx_task = cocotb.start_soon(capture_uart_byte(bit_clks=12))
    await reg_write(dut, TILE0 + 0x01, 0x48)
    decoded = await rx_task

    dut._log.info(f"Decoded UART byte from Tile 0: 0x{decoded:02X} ('{chr(decoded)}')")
    assert decoded == 0x48, f"Expected 0x48, got 0x{decoded:02X}"


@cocotb.test()
async def test_protohub_uart_rx(dut):
    """Assemble and run UART 8N1 RX on Tile 0, receive 0x5A on ui_in[3], verify IRQ + RX FIFO."""
    dut._log.info("Starting ProtoHub UART RX Test")

    clock = Clock(dut.clk, 16, "ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = (0b00001 << 3) | 0b100  # ui_in[3]=1 (UART idle high), CS_N=1
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    TILE0 = 0x30
    uart_rx_prog = assemble("""
    wait_start:
        WAIT_PIN pin=0 mode=FALL
        WAIT_TICK 2 half          ; 1.5 bit periods -> center of Bit 0
        LOAD_CNT X, 8
    bit_loop:
        SHIFT_IN pin=0 lsb wait=1 ; sample bit into rx_shift, wait 1 bit period
        DJNZ X, bit_loop
        FIFO_PUSH noblock irq     ; push byte to RX FIFO & assert HOST_IRQ_N
        WAIT_PIN pin=0 mode=HIGH  ; ensure stop bit / idle high before next frame
        JMP wait_start
    """)

    await load_tile_imem(dut, TILE0, uart_rx_prog)
    await reg_write(dut, TILE0 + 0x05, [9, 0], ui_high=0b00001)  # div_val=9 -> 12 clks/bit
    await reg_write(dut, 0x20, 0x08, ui_high=0b00001)            # XBAR_TIN[0]: ui_in[3] (sel=8) -> tile_in[0]
    await reg_write(dut, 0x04, 0x01, ui_high=0b00001)            # IRQ_ENABLE: Tile 0
    await reg_write(dut, 0x02, 0x01, ui_high=0b00001)            # GLOBAL_CTRL: enable Tile 0
    await ClockCycles(dut.clk, 5)

    # Bit-bang 0x5A (LSB-first: 0,1,0,1,1,0,1,0) on ui_in[3] at 12 clocks/bit
    tx_val = 0x5A
    bit_clks = 12
    frame = [0] + [(tx_val >> i) & 1 for i in range(8)] + [1]
    for b in frame:
        dut.ui_in.value = (b << 3) | 0b100
        await ClockCycles(dut.clk, bit_clks)

    await ClockCycles(dut.clk, 10)
    # Confirm HOST_IRQ_N (uo_out[1]) asserted low
    assert ((int(dut.uo_out.value) >> 1) & 1) == 0, "Expected HOST_IRQ_N low after UART RX"

    # Read RX FIFO from Tile 0 (0x31)
    _, rx_data = await reg_read(dut, TILE0 + 0x01, count=1, ui_high=0b00001)
    dut._log.info(f"UART RX FIFO byte: 0x{rx_data[0]:02X}")
    assert rx_data[0] == tx_val, f"Expected 0x{tx_val:02X}, got 0x{rx_data[0]:02X}"


@cocotb.test()
async def test_protohub_spi_master(dut):
    """Assemble and run full-duplex SPI Mode 0 Master on Tile 0 (TX 0xA3, RX 0x5C)."""
    dut._log.info("Starting ProtoHub SPI Master Test")

    clock = Clock(dut.clk, 16, "ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0b100
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    TILE0 = 0x30
    spi_master_prog = assemble("""
        SET_PIN oe0=1 oe1=1 out0=0 out1=0
    idle:
        FIFO_POP block
        LOAD_CNT X, 8
    bit_loop:
        SHIFT_OUT pin=0 msb adv=1 wait=1 ; drive MOSI, hold SCLK=0
        SET_PIN out1=1                   ; SCLK rising edge
        SHIFT_IN pin=0 msb wait=1        ; sample MISO, hold SCLK=1
        SET_PIN out1=0                   ; SCLK falling edge
        DJNZ X, bit_loop
        FIFO_PUSH noblock irq
        JMP idle
    """)

    await load_tile_imem(dut, TILE0, spi_master_prog)
    await reg_write(dut, TILE0 + 0x05, [4, 0])  # div_val=4 -> fast SPI clock
    await reg_write(dut, 0x18, 0x08)            # tile_out[0] (MOSI) -> uo_out[2]
    await reg_write(dut, 0x19, 0x09)            # tile_out[1] (SCLK) -> uo_out[3]
    await reg_write(dut, 0x20, 0x09)            # ui_in[4] (sel=9, MISO) -> tile_in[0]
    await reg_write(dut, 0x04, 0x01)            # Enable Tile 0 IRQ
    await reg_write(dut, 0x02, 0x01)            # Enable Tile 0

    slave_tx = 0x5C
    slave_rx = 0

    async def spi_slave_bfm():
        nonlocal slave_rx
        prev_sclk = 0
        # Present MSB on MISO (ui_in[4]) before first rising edge
        miso_bit = (slave_tx >> 7) & 1
        dut.ui_in.value = (miso_bit << 4) | 0b100
        bits_done = 0
        for _ in range(2000):
            await ClockCycles(dut.clk, 1)
            uo = int(dut.uo_out.value)
            mosi = (uo >> 2) & 1
            sclk = (uo >> 3) & 1
            if prev_sclk == 0 and sclk == 1:
                slave_rx = (slave_rx << 1) | mosi
                bits_done += 1
            elif prev_sclk == 1 and sclk == 0:
                if bits_done == 8:
                    return
                miso_bit = (slave_tx >> (7 - bits_done)) & 1
                dut.ui_in.value = (miso_bit << 4) | 0b100
            prev_sclk = sclk
        raise AssertionError("SPI slave BFM timed out")

    # Kick off TX byte 0xA3 over Host SPI, then start slave BFM
    await reg_write(dut, TILE0 + 0x01, 0xA3)
    await spi_slave_bfm()
    await ClockCycles(dut.clk, 20)

    assert ((int(dut.uo_out.value) >> 1) & 1) == 0, "Expected HOST_IRQ_N low after SPI transfer"
    _, rx_data = await reg_read(dut, TILE0 + 0x01, count=1)
    dut._log.info(f"SPI Slave got MOSI=0x{slave_rx:02X}, Tile 0 got MISO=0x{rx_data[0]:02X}")
    assert slave_rx == 0xA3, f"Expected MOSI 0xA3, got 0x{slave_rx:02X}"
    assert rx_data[0] == 0x5C, f"Expected MISO 0x5C, got 0x{rx_data[0]:02X}"


@cocotb.test()
async def test_protohub_i2c_master(dut):
    """Assemble and run I2C Master (Open-Drain START, 8-bit TX 0xD6, ACK sample, STOP) on Tile 0."""
    dut._log.info("Starting ProtoHub I2C Master Test")

    clock = Clock(dut.clk, 16, "ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0b100
    dut.uio_in.value = 0b11  # External pull-ups on uio[0] (SDA) and uio[1] (SCL)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    TILE0 = 0x30
    i2c_master_prog = assemble("""
        SET_PIN oe0=1 oe1=1 out0=1 out1=1 ; Idle: release SDA=1, SCL=1
    idle:
        FIFO_POP block
        SET_PIN out0=0 wait=1             ; START: SDA falls while SCL=1
        SET_PIN out1=0 wait=1             ; SCL=0
        LOAD_CNT X, 8
    bit_loop:
        SHIFT_OUT pin=0 msb adv=1 wait=1  ; drive SDA=MSB while SCL=0
        SET_PIN out1=1 wait=1             ; SCL=1 (slave samples)
        SET_PIN out1=0 wait=1             ; SCL=0
        DJNZ X, bit_loop
        SET_PIN out0=1 wait=1             ; Release SDA for slave ACK
        SET_PIN out1=1 wait=1             ; SCL=1
        SHIFT_IN pin=0 msb                ; Sample ACK bit into rx_shift[0] (0=ACK)
        SET_PIN out1=0 wait=1             ; SCL=0
        FIFO_PUSH noblock irq             ; Push ACK status to host
        SET_PIN out0=0 wait=1             ; SDA=0 before STOP
        SET_PIN out1=1 wait=1             ; SCL=1
        SET_PIN out0=1 wait=1             ; STOP: SDA rises while SCL=1
        JMP idle
    """)

    await load_tile_imem(dut, TILE0, i2c_master_prog)
    await reg_write(dut, TILE0 + 0x05, [6, 0])  # div_val=6
    # Open-drain routing: pin_en=1, open_drain=1, src=0 (SDA) -> 0x18; src=1 (SCL) -> 0x19
    await reg_write(dut, 0x10, 0x18)            # uio[0] = SDA (open-drain)
    await reg_write(dut, 0x11, 0x19)            # uio[1] = SCL (open-drain)
    await reg_write(dut, 0x20, 0x10)            # tile_in[0]=uio_in[0] (SDA), tile_in[1]=uio_in[1] (SCL)
    await reg_write(dut, 0x04, 0x01)            # Enable Tile 0 IRQ
    await reg_write(dut, 0x02, 0x01)            # Enable Tile 0

    seen_start = False
    seen_stop = False
    captured_byte = 0

    async def i2c_slave_bfm():
        nonlocal seen_start, seen_stop, captured_byte
        prev_sda = 1
        prev_scl = 1
        bit_cnt = 0
        slave_drive_sda_low = False

        for _ in range(3000):
            oe = int(dut.uio_oe.value)
            # Open-drain bus model: line is 0 if master drives OE=1 or slave pulls low, else 1
            sda = 0 if ((oe & 1) or slave_drive_sda_low) else 1
            scl = 0 if (oe & 2) else 1
            dut.uio_in.value = (scl << 1) | sda
            await ClockCycles(dut.clk, 1)

            if prev_scl == 1 and scl == 1:
                if prev_sda == 1 and sda == 0:
                    seen_start = True
                elif prev_sda == 0 and sda == 1 and bit_cnt >= 9:
                    seen_stop = True
                    return

            if seen_start:
                if prev_scl == 0 and scl == 1:
                    if bit_cnt < 8:
                        captured_byte = (captured_byte << 1) | sda
                    bit_cnt += 1
                elif prev_scl == 1 and scl == 0:
                    # Pull SDA low for ACK right after 8th clock falls; release after 9th
                    slave_drive_sda_low = (bit_cnt == 8)

            prev_sda = sda
            prev_scl = scl
        raise AssertionError("I2C slave BFM timed out")

    bfm_task = cocotb.start_soon(i2c_slave_bfm())
    await reg_write(dut, TILE0 + 0x01, 0xD6)
    await bfm_task
    await ClockCycles(dut.clk, 10)

    _, ack_data = await reg_read(dut, TILE0 + 0x01, count=1)
    ack_bit = ack_data[0] & 1
    dut._log.info(f"I2C START={seen_start}, Byte=0x{captured_byte:02X}, ACK_bit={ack_bit}, STOP={seen_stop}")
    assert seen_start and seen_stop, "Missing I2C START or STOP condition"
    assert captured_byte == 0xD6, f"Expected I2C byte 0xD6, got 0x{captured_byte:02X}"
    assert ack_bit == 0, f"Expected I2C ACK (0), got NACK ({ack_bit})"


@cocotb.test()
async def test_protohub_uart_to_spi_bridge(dut):
    """Autonomous Zero-CPU Bridge: Tile 0 (UART RX) -> Stream Crossbar -> Tile 1 (SPI Master)."""
    dut._log.info("Starting ProtoHub Autonomous UART->SPI Bridge Test")

    clock = Clock(dut.clk, 16, "ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = (0b00001 << 3) | 0b100  # ui_in[3]=1 (UART idle high), CS_N=1
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    # Tile 0 (0x30): UART RX on ui_in[3]
    await load_tile_imem(dut, 0x30, assemble("""
    wait_start:
        WAIT_PIN pin=0 mode=FALL
        WAIT_TICK 2 half
        LOAD_CNT X, 8
    bit_loop:
        SHIFT_IN pin=0 lsb wait=1
        DJNZ X, bit_loop
        FIFO_PUSH noblock
        WAIT_PIN pin=0 mode=HIGH
        JMP wait_start
    """))
    await reg_write(dut, 0x35, [9, 0], ui_high=0b00001)  # 12 clks/bit

    # Tile 1 (0x40): SPI Mode 0 Master on uo_out[2] (MOSI), uo_out[3] (SCLK)
    await load_tile_imem(dut, 0x40, assemble("""
        SET_PIN oe0=1 oe1=1 out0=0 out1=0
    idle:
        FIFO_POP block
        LOAD_CNT X, 8
    bit_loop:
        SHIFT_OUT pin=0 msb adv=1 wait=1
        SET_PIN out1=1 wait=1
        SET_PIN out1=0
        DJNZ X, bit_loop
        JMP idle
    """))
    await reg_write(dut, 0x45, [4, 0], ui_high=0b00001)

    # Crossbars: ui_in[3]->Tile0 in0, Tile1 out0/1->uo_out[2..3], Tile0 RX -> Tile1 TX
    await reg_write(dut, 0x20, 0x08, ui_high=0b00001)  # XBAR_TIN[0] = ui_in[3]
    await reg_write(dut, 0x18, 0x0A, ui_high=0b00001)  # uo_out[2] = tile_out[2] (Tile 1 MOSI)
    await reg_write(dut, 0x19, 0x0B, ui_high=0b00001)  # uo_out[3] = tile_out[3] (Tile 1 SCLK)
    await reg_write(dut, 0x25, 0x01, ui_high=0b00001)  # XBAR_STREAM[1] = 1 (Tile 0 RX -> Tile 1 TX)
    await reg_write(dut, 0x02, 0x03, ui_high=0b00001)  # Enable Tile 0 & Tile 1
    await ClockCycles(dut.clk, 10)

    captured_spi = 0

    async def spi_sniffer():
        nonlocal captured_spi
        prev_sclk = 0
        bits = 0
        for _ in range(3000):
            await ClockCycles(dut.clk, 1)
            uo = int(dut.uo_out.value)
            mosi = (uo >> 2) & 1
            sclk = (uo >> 3) & 1
            if prev_sclk == 0 and sclk == 1:
                captured_spi = (captured_spi << 1) | mosi
                bits += 1
                if bits == 8:
                    return
            prev_sclk = sclk
        raise AssertionError("Timed out waiting for bridged SPI byte")

    sniff_task = cocotb.start_soon(spi_sniffer())

    # Send 0xC9 over UART RX — Host SPI does not touch the bus again!
    tx_val = 0xC9
    for b in [0] + [(tx_val >> i) & 1 for i in range(8)] + [1]:
        dut.ui_in.value = (b << 3) | 0b100
        await ClockCycles(dut.clk, 12)

    await sniff_task
    dut._log.info(f"Bridged UART 0x{tx_val:02X} -> SPI MOSI 0x{captured_spi:02X} (Zero Host CPU)")
    assert captured_spi == tx_val, f"Expected 0x{tx_val:02X}, got 0x{captured_spi:02X}"


@cocotb.test()
async def test_protohub_4tiles_parallel(dut):
    """Run all 4 Proto-Tiles simultaneously: 4 independent UART TX channels on uo_out[2..5]."""
    dut._log.info("Starting ProtoHub All-4-Tiles Parallel Test")

    clock = Clock(dut.clk, 16, "ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0b100
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    uart_tx = assemble("""
        SET_PIN oe0=1 out0=1
    idle:
        FIFO_POP block
        SET_PIN out0=0 wait=1
        LOAD_CNT X, 8
    bit_loop:
        SHIFT_OUT pin=0 lsb adv=1 wait=1
        DJNZ X, bit_loop
        SET_PIN out0=1 wait=1
        JMP idle
    """)

    payloads = [0x41, 0x42, 0x43, 0x44]  # 'A', 'B', 'C', 'D'
    for idx in range(4):
        base = 0x30 + idx * 0x10
        await load_tile_imem(dut, base, uart_tx)
        await reg_write(dut, base + 0x05, [9, 0])         # 12 clks/bit
        await reg_write(dut, 0x18 + idx, 0x08 | (idx * 2)) # tile_out[2*idx] -> uo_out[2+idx]
        await reg_write(dut, base + 0x01, payloads[idx])   # Preload TX FIFO

    async def cap_uart(uo_bit, bit_clks=12):
        prev = (int(dut.uo_out.value) >> uo_bit) & 1
        for _ in range(1000):
            await ClockCycles(dut.clk, 1)
            cur = (int(dut.uo_out.value) >> uo_bit) & 1
            if prev == 1 and cur == 0:
                break
            prev = cur
        else:
            raise AssertionError(f"Timeout waiting for start bit on uo_out[{uo_bit}]")

        await ClockCycles(dut.clk, bit_clks // 2)
        assert ((int(dut.uo_out.value) >> uo_bit) & 1) == 0
        val = 0
        for b in range(8):
            await ClockCycles(dut.clk, bit_clks)
            val |= (((int(dut.uo_out.value) >> uo_bit) & 1) << b)
        await ClockCycles(dut.clk, bit_clks)
        assert ((int(dut.uo_out.value) >> uo_bit) & 1) == 1
        return val

    # Start capture tasks before enabling so all 4 start-bit falling edges are caught
    tasks = [cocotb.start_soon(cap_uart(2 + i)) for i in range(4)]
    await reg_write(dut, 0x02, 0x0F)
    results = [await t for t in tasks]

    dut._log.info(f"4-Tile Parallel Decoded Bytes: {[hex(r) for r in results]}")
    assert results == payloads, f"Expected {payloads}, got {results}"

