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
    """Load a 8-instruction UART 8N1 TX program into Tile 0 and decode 0x48 ('H') on uo_out[2]."""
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


@cocotb.test()
async def test_protohub_10baset_tx(dut):
    """10BASE-T Ethernet TX (10 Mbps IEEE 802.3 Manchester) on Tile 0."""
    dut._log.info("Starting ProtoHub 10BASE-T Ethernet TX Test")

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
    # IEEE 802.3 Manchester: bit 0 -> High-to-Low, bit 1 -> Low-to-High (LUT = 0xC3)
    # 3 clocks per half-bit (6 clocks/bit = 10 Mbps @ 60 MHz) with div_val = 0
    eth_tx_prog = assemble("""
        SET_PIN oe0=1 out0=0
    idle:
        JMP_COND TX_EMPTY, idle
    byte_loop:
        FIFO_POP noblock
        LOAD_CNT X, 7
    bit_loop:
        SHIFT_OUT pin=0 codec lsb phase=0 adv=0 wait=2
        SHIFT_OUT pin=0 codec lsb phase=1 adv=1 wait=1
        DJNZ X, bit_loop
        SHIFT_OUT pin=0 codec lsb phase=0 adv=0 wait=2
        SHIFT_OUT pin=0 codec lsb phase=1 adv=1 wait=0
        JMP_COND TX_NEMPTY, byte_loop
        SET_PIN out0=0 wait=2
        JMP idle
    """)

    await load_tile_imem(dut, TILE0, eth_tx_prog)
    await reg_write(dut, TILE0 + 0x05, [0, 0])  # div_val = 0 -> 3 clks/half-bit
    await reg_write(dut, TILE0 + 0x07, 0xC3)    # IEEE 802.3 Manchester LUT
    await reg_write(dut, 0x18, 0x08)            # tile_out[0] -> uo_out[2]

    frame_bytes = [0x55, 0xD5, 0xA3, 0x5C]      # Preamble, SFD, 2 payload bytes
    for b in frame_bytes:
        await reg_write(dut, TILE0 + 0x01, b)

    async def decode_manchester(num_bytes):
        # Wait for first rising edge (mid-bit transition of Preamble bit 0 = '1')
        prev = (int(dut.uo_out.value) >> 2) & 1
        for _ in range(1000):
            await ClockCycles(dut.clk, 1)
            cur = (int(dut.uo_out.value) >> 2) & 1
            if prev == 0 and cur == 1:
                break
            prev = cur
        else:
            raise AssertionError("Timed out waiting for 10BASE-T preamble")

        bits = [1]  # Rising edge = 1
        for _ in range(num_bytes * 8 - 1):
            # Skip past any bit-boundary transition (at +3 or +4 clks), then catch mid-bit edge
            await ClockCycles(dut.clk, 4)
            prev = (int(dut.uo_out.value) >> 2) & 1
            for _ in range(6):
                await ClockCycles(dut.clk, 1)
                cur = (int(dut.uo_out.value) >> 2) & 1
                if cur != prev:
                    bits.append(1 if cur == 1 else 0)  # Rise=1, Fall=0
                    break
            else:
                raise AssertionError(f"Lost Manchester clock sync at bit {len(bits)}")

        out = []
        for i in range(num_bytes):
            val = 0
            for b in range(8):
                val |= (bits[i * 8 + b] << b)
            out.append(val)
        return out

    rx_task = cocotb.start_soon(decode_manchester(len(frame_bytes)))
    await reg_write(dut, 0x02, 0x01)  # Enable Tile 0
    decoded = await rx_task

    dut._log.info(f"10BASE-T Decoded Frame: {[hex(x) for x in decoded]}")
    assert decoded == frame_bytes, f"Expected {frame_bytes}, got {decoded}"


@cocotb.test()
async def test_protohub_usb_ls_tx(dut):
    """Low-Speed USB (1.5 Mbps NRZI + N=6 bit-stuffing + SE0 EOP) on Tile 1."""
    dut._log.info("Starting ProtoHub Low-Speed USB TX Test")

    clock = Clock(dut.clk, 16, "ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0b100
    dut.uio_in.value = 0b10  # Idle J-state: D+ (uio0)=0, D- (uio1)=1
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    TILE1 = 0x40
    # LUT = 0x65: phase=0 is NRZI (0->toggle, 1->hold), phase=1 forces toggle (stuffed '0')
    # rl_thresh = 7 triggers after 6 consecutive '1's (1 initial transition bit + 6 holds)
    # 40 clocks/bit (1.5 Mbps @ 60 MHz) when div_val = 29
    usb_tx_prog = assemble("""
        SET_PIN oe0=1 oe1=1 out0=0 out1=1
    idle:
        JMP_COND TX_EMPTY, idle
        CTRL_OP clr_flags rst_rl
    byte_loop:
        FIFO_POP noblock
        LOAD_CNT X, 8
    bit_loop:
        SHIFT_OUT pin=0 codec lsb rl phase=0 adv=1
        NOP 3
        JMP_COND PIN0_H, drv_k
        SET_PIN out1=1 wait=1
        JMP chk_rl
    drv_k:
        SET_PIN out1=0 wait=1
        NOP 0
    chk_rl:
        JMP_COND RL_HIT, stuff_bit
    bit_done:
        DJNZ X, bit_loop
        JMP_COND TX_NEMPTY, byte_loop
        SET_PIN out0=0 out1=0 wait=2
        SET_PIN out0=0 out1=1 wait=1
        JMP idle
    stuff_bit:
        CTRL_OP clr_flags
        SHIFT_OUT pin=0 codec lsb rl phase=1 adv=0
        NOP 3
        JMP_COND PIN0_H, stf_k
        SET_PIN out1=1 wait=1
        JMP bit_done
    stf_k:
        SET_PIN out1=0 wait=1
        NOP 0
        JMP bit_done
    """)

    await load_tile_imem(dut, TILE1, usb_tx_prog)
    await reg_write(dut, TILE1 + 0x05, [29, 0])  # div_val = 29 -> 40 clks/bit (1.5 Mbps)
    await reg_write(dut, TILE1 + 0x07, 0x65)     # NRZI + forced-toggle stuff LUT
    await reg_write(dut, TILE1 + 0x08, 7)        # rl_thresh = 7 (stuff after six '1's)

    # Route Tile 1 out0 (src=2) -> uio[0] (D+), out1 (src=3) -> uio[1] (D-)
    await reg_write(dut, 0x10, 0x12)
    await reg_write(dut, 0x11, 0x13)
    # Loop uio_in[0] (D+) back to Tile 1 pin_in[0] (XBAR_TIN[1] = 0x21)
    await reg_write(dut, 0x21, 0x00)

    # Payload: SYNC (0x80 = 00000001 LSB-first) + 0xFF (eight '1's -> forces 1 stuff bit!)
    await reg_write(dut, TILE1 + 0x01, 0x80)
    await reg_write(dut, TILE1 + 0x01, 0xFF)

    # Continuous pad loopback task so uio_in mirrors uio_out when driven
    stop_loopback = False

    async def pad_loopback():
        while not stop_loopback:
            oe = int(dut.uio_oe.value) & 0x3
            out = int(dut.uio_out.value) & 0x3
            dut.uio_in.value = (out & oe) | (0b10 & ~oe)
            await ClockCycles(dut.clk, 1)

    async def usb_receiver():
        # Wait for first K-state (D+=1) starting SYNC
        for _ in range(2000):
            if (int(dut.uio_out.value) & 1) == 1:
                break
            await ClockCycles(dut.clk, 1)
        else:
            raise AssertionError("Timed out waiting for USB SYNC K-state")

        # Move to mid-bit (20 clks into 40-clk bit period)
        await ClockCycles(dut.clk, 20)
        prev_dp = 0  # Idle J had D+=0
        nrzi_bits = []
        seen_se0 = False

        for _ in range(25):
            dp = int(dut.uio_out.value) & 1
            dm = (int(dut.uio_out.value) >> 1) & 1
            if dp == 0 and dm == 0:
                seen_se0 = True
                break
            assert dp != dm, f"Invalid USB state D+={dp}, D-={dm} at bit {len(nrzi_bits)}"
            nrzi_bits.append(1 if dp == prev_dp else 0)
            prev_dp = dp
            await ClockCycles(dut.clk, 40)

        return nrzi_bits, seen_se0

    lb_task = cocotb.start_soon(pad_loopback())
    rx_task = cocotb.start_soon(usb_receiver())
    await reg_write(dut, 0x02, 0x02)  # Enable Tile 1
    raw_bits, seen_se0 = await rx_task
    stop_loopback = True
    await lb_task

    # Verify 17 wire bits (16 data bits + 1 stuffed '0' right after six '1's) and SE0 EOP
    expected_wire = [0, 0, 0, 0, 0, 0, 0, 1,  1, 1, 1, 1, 1, 0, 1, 1, 1]
    dut._log.info(f"USB LS Decoded Wire Bits ({len(raw_bits)}): {raw_bits}, SE0={seen_se0}")
    assert seen_se0, "Missing USB SE0 End-of-Packet"
    assert raw_bits == expected_wire, f"Expected {expected_wire}, got {raw_bits}"


@cocotb.test()
async def test_protohub_can_stuff_and_arb(dut):
    """CAN 2.0 (Open-Drain, N=5 bit-stuffing, LFSR CRC, live ARB_LOST) on Tile 2."""
    dut._log.info("Starting ProtoHub CAN 2.0 Bit-Stuffing & Arbitration Test")

    clock = Clock(dut.clk, 16, "ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0b100
    dut.uio_in.value = 1  # CAN bus idle recessive (1)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    TILE2 = 0x50
    # LUT = 0x74: phase=0 is NRZ, phase=1 forces ~prev_out_bit (CAN stuff bit)
    # Two half-bit SHIFT_OUTs per bit: 1st drives + updates LFSR/RL, 2nd checks mid-bit ARB
    can_tx_prog = assemble("""
        SET_PIN oe0=1 out0=1
    idle:
        JMP_COND TX_EMPTY, idle
        CTRL_OP clr_flags rst_rl rst_lfsr
    byte_loop:
        FIFO_POP noblock
        LOAD_CNT X, 8
    bit_loop:
        SHIFT_OUT pin=0 codec msb lfsr rl phase=0 adv=0 wait=1
        SHIFT_OUT pin=0 codec msb arb phase=0 adv=1 wait=1
        JMP_COND ARB_LOST, arb_abort
        JMP_COND RL_HIT, stuff_bit
    bit_done:
        DJNZ X, bit_loop
        JMP_COND TX_NEMPTY, byte_loop
        SET_PIN out0=1 wait=1
        JMP idle
    stuff_bit:
        CTRL_OP clr_flags
        SHIFT_OUT pin=0 codec msb rl phase=1 adv=0 wait=2
        JMP bit_done
    arb_abort:
        SET_PIN out0=1
        CTRL_OP irq
    halt_arb:
        JMP halt_arb
    """)

    await load_tile_imem(dut, TILE2, can_tx_prog)
    await reg_write(dut, TILE2 + 0x05, [12, 0])        # div_val=12 -> ~30 clks/bit
    await reg_write(dut, TILE2 + 0x07, 0x74)           # NRZ + forced-invert stuff LUT
    await reg_write(dut, TILE2 + 0x08, 5)              # CAN N=5 bit-stuffing
    await reg_write(dut, TILE2 + 0x09, [0x99, 0x45])   # CAN CRC-15 poly (0x4599)

    # Open-drain uio[0] driven by Tile 2 out0 (src=4 -> 0x1C), looped back to Tile 2 in0
    await reg_write(dut, 0x10, 0x1C)
    await reg_write(dut, 0x22, 0x00)  # XBAR_TIN[2]: tile_in[4] = uio_in[0]
    await reg_write(dut, 0x04, 0x04)  # Enable Tile 2 IRQ
    await reg_write(dut, 0x02, 0x04)  # Enable Tile 2

    force_dominant = False
    stop_bus = False

    async def can_bus_model():
        while not stop_bus:
            oe0 = int(dut.uio_oe.value) & 1
            bus_level = 0 if (oe0 or force_dominant) else 1
            dut.uio_in.value = bus_level
            await ClockCycles(dut.clk, 1)

    bus_task = cocotb.start_soon(can_bus_model())

    # Phase A: Send 0x07 (0000_0111 MSB-first -> five '0's in a row, must insert stuffed '1')
    # Start sampling on the first dominant (0) bit
    async def capture_can_bits(n_bits, bit_clks=30):
        for _ in range(2000):
            if (int(dut.uio_in.value) & 1) == 0:
                break
            await ClockCycles(dut.clk, 1)
        else:
            raise AssertionError("Timed out waiting for CAN dominant bit")
        await ClockCycles(dut.clk, bit_clks // 2)
        bits = []
        for _ in range(n_bits):
            bits.append(int(dut.uio_in.value) & 1)
            await ClockCycles(dut.clk, bit_clks)
        return bits

    cap_task = cocotb.start_soon(capture_can_bits(9, bit_clks=30))
    await reg_write(dut, TILE2 + 0x01, 0x07)  # 0,0,0,0,0,[1],1,1,1
    wire_bits = await cap_task

    expected_can = [0, 0, 0, 0, 0, 1, 1, 1, 1]
    dut._log.info(f"CAN Phase A Wire Bits (with N=5 stuff bit): {wire_bits}")
    assert wire_bits == expected_can, f"Expected {expected_can}, got {wire_bits}"

    # Verify LFSR CRC register updated to a non-zero value
    _, crc_bytes = await reg_read(dut, TILE2 + 0x0B, count=2)
    crc_val = crc_bytes[0] | (crc_bytes[1] << 8)
    dut._log.info(f"CAN Phase A LFSR CRC15 State: 0x{crc_val:04X}")
    assert crc_val != 0, "Expected non-zero CAN LFSR CRC state"

    # Phase B: Competing node pulls bus dominant (0) while Tile 2 sends recessive (1) in 0x80
    force_dominant = True
    await reg_write(dut, TILE2 + 0x01, 0x80)
    await ClockCycles(dut.clk, 80)

    # Tile 2 must detect ARB_LOST, release bus (uio_oe[0]=0), and assert HOST_IRQ_N (uo_out[1]=0)
    _, status = await reg_read(dut, TILE2 + 0x00, count=1)
    arb_lost = (status[0] >> 5) & 1
    irq_n = (int(dut.uo_out.value) >> 1) & 1
    oe0 = int(dut.uio_oe.value) & 1
    dut._log.info(f"CAN Phase B Arbitration Loss: arb_lost={arb_lost}, HOST_IRQ_N={irq_n}, oe0={oe0}")

    stop_bus = True
    await bus_task
    assert arb_lost == 1, "Expected flag_arb_lost=1 on CAN collision"
    assert irq_n == 0, "Expected HOST_IRQ_N low on CAN arbitration loss"
    assert oe0 == 0, "Expected Tile 2 to release open-drain bus after losing arbitration"


@cocotb.test()
async def test_protohub_ws2812b_tx(dut):
    """WS2812B (NeoPixel 800 kHz PWM) 24-bit GRB pixel on Tile 3."""
    dut._log.info("Starting ProtoHub WS2812B (NeoPixel) TX Test")

    clock = Clock(dut.clk, 16, "ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0b100
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    TILE3 = 0x60
    # div_val = 23 -> wait=1 is 25 clks (417 ns @ 60 MHz)
    # Bit 0: High 25 clks (417 ns), Low 51 clks (850 ns)
    # Bit 1: High 50 clks (833 ns), Low 26 clks (433 ns)
    ws_prog = assemble("""
        SET_PIN oe0=1 out0=0
    idle:
        FIFO_POP block
        LOAD_CNT X, 8
    bit_loop:
        SET_PIN out0=1 wait=1
        SHIFT_OUT pin=0 msb adv=1 wait=1
        SET_PIN out0=0 wait=1
        DJNZ X, bit_loop
        JMP idle
    """)

    await load_tile_imem(dut, TILE3, ws_prog)
    await reg_write(dut, TILE3 + 0x05, [23, 0])
    await reg_write(dut, 0x1B, 0x0E)  # tile_out[6] (Tile 3 out0) -> uo_out[5]

    grb_pixel = [0xA5, 0x3C, 0x81]
    for b in grb_pixel:
        await reg_write(dut, TILE3 + 0x01, b)

    async def decode_ws2812b(num_bytes):
        bits = []
        high_widths = []
        for _ in range(num_bytes * 8):
            # Wait for rising edge
            for _ in range(500):
                if ((int(dut.uo_out.value) >> 5) & 1) == 1:
                    break
                await ClockCycles(dut.clk, 1)
            else:
                raise AssertionError(f"Timed out waiting for WS2812B bit {len(bits)}")
            # Measure high pulse width in system clocks
            w = 0
            while ((int(dut.uo_out.value) >> 5) & 1) == 1:
                w += 1
                await ClockCycles(dut.clk, 1)
            high_widths.append(w)
            bits.append(1 if w >= 37 else 0)

        out = []
        for i in range(num_bytes):
            val = 0
            for b in range(8):
                val = (val << 1) | bits[i * 8 + b]
            out.append(val)
        return out, high_widths

    rx_task = cocotb.start_soon(decode_ws2812b(len(grb_pixel)))
    await reg_write(dut, 0x02, 0x08)  # Enable Tile 3
    decoded, widths = await rx_task

    dut._log.info(f"WS2812B Decoded GRB: {[hex(x) for x in decoded]} (min/max high clks: {min(widths)}/{max(widths)})")
    assert decoded == grb_pixel, f"Expected {grb_pixel}, got {decoded}"
    assert 22 <= min(widths) <= 28 and 47 <= max(widths) <= 53, f"Pulse widths out of spec: {widths}"


@cocotb.test()
async def test_protohub_64imem_16fifo(dut):
    """Verify 64-word IMEM branching (PC >= 40) and full 16-byte TX/RX FIFOs."""
    dut._log.info("Starting ProtoHub 64-IMEM + 16-Byte FIFO Test")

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
    # 50-instruction program: jumps over 38 NOPs to PC 40, loops 16 bytes through uio[0]
    nop_pad = "\n".join(["    NOP 0"] * 38)
    prog_src = f"""
        SET_PIN oe0=1 out0=0
        JMP high_entry
    {nop_pad}
    high_entry:
        LOAD_CNT Y, 16
    byte_loop:
        FIFO_POP block
        LOAD_CNT X, 8
    bit_loop:
        SHIFT_OUT pin=0 msb adv=1 wait=1
        SHIFT_IN pin=0 msb
        DJNZ X, bit_loop
        FIFO_PUSH block
        DJNZ Y, byte_loop
        CTRL_OP irq
    done:
        JMP done
    """
    words = assemble(prog_src)
    assert len(words) == 50, f"Expected 50 instructions, got {len(words)}"

    await load_tile_imem(dut, TILE0, words)
    await reg_write(dut, TILE0 + 0x05, [4, 0])  # div_val=4 (> 2-FF sync latency)
    await reg_write(dut, 0x10, 0x10)            # uio[0] = push-pull, src=0 (Tile 0 out0)
    await reg_write(dut, 0x20, 0x00)            # tile_in[0] = uio_in[0]
    await reg_write(dut, 0x04, 0x01)            # Enable Tile 0 IRQ

    # Fill all 16 bytes of TX FIFO, then attempt a 17th write (must be ignored)
    payload = [0x10 + i for i in range(16)]
    for b in payload:
        await reg_write(dut, TILE0 + 0x01, b)
    await reg_write(dut, TILE0 + 0x01, 0xEE)

    _, status = await reg_read(dut, TILE0 + 0x00, count=1)
    _, fcnt = await reg_read(dut, TILE0 + 0x0E, count=1)
    assert (status[0] & 0x03) == 0x02, f"Expected tx_full=1, tx_empty=0; got STATUS=0x{status[0]:02X}"
    assert (fcnt[0] & 0x0F) == 0x0F, f"Expected saturated tx_count=0xF; got FIFO_CNT=0x{fcnt[0]:02X}"

    stop_lb = False

    async def pad_loopback():
        while not stop_lb:
            dut.uio_in.value = int(dut.uio_out.value) & 1
            await ClockCycles(dut.clk, 1)

    lb_task = cocotb.start_soon(pad_loopback())
    await reg_write(dut, 0x02, 0x01)  # Enable Tile 0

    # Wait for HOST_IRQ_N (uo_out[1]) low
    for _ in range(4000):
        if ((int(dut.uo_out.value) >> 1) & 1) == 0:
            break
        await ClockCycles(dut.clk, 1)
    else:
        stop_lb = True
        await lb_task
        raise AssertionError("Timed out waiting for 16-byte high-PC loopback completion")

    stop_lb = True
    await lb_task

    _, status = await reg_read(dut, TILE0 + 0x00, count=1)
    _, fcnt = await reg_read(dut, TILE0 + 0x0E, count=1)
    _, pc_mon = await reg_read(dut, TILE0 + 0x0D, count=1)
    assert (status[0] & 0x0D) == 0x09, f"Expected rx_full=1, rx_empty=0, tx_empty=1; got STATUS=0x{status[0]:02X}"
    assert fcnt[0] == 0xF0, f"Expected FIFO_CNT=0xF0 (rx=sat15, tx=0); got 0x{fcnt[0]:02X}"
    assert pc_mon[0] == 49, f"Expected PC_MON=49 (done loop above PC 32); got {pc_mon[0]}"

    rx_bytes = []
    for _ in range(16):
        _, d = await reg_read(dut, TILE0 + 0x01, count=1)
        rx_bytes.append(d[0])

    dut._log.info(f"64-IMEM / 16-FIFO Loopback Verified (PC={pc_mon[0]}): {[hex(x) for x in rx_bytes]}")
    assert rx_bytes == payload, f"Expected {payload}, got {rx_bytes}"


@cocotb.test()
async def test_protohub_ctrl_hotswap_and_spi(dut):
    """SPI CS_N abort, burst TX write, STATUS poll safety, soft_rst/clear_fifos, live hot-swap."""
    dut._log.info("Starting ProtoHub Control, Live Hot-Swap & SPI Test")

    clock = Clock(dut.clk, 16, "ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0b100
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    # 1. SPI mid-byte CS_N abort (3 SCLKs on a write to SCRATCH 0x05) must not write or desync SPI
    await reg_write(dut, 0x05, 0x33)
    dut.ui_in.value = 0b000  # CS_N=0
    await ClockCycles(dut.clk, 5)
    for _ in range(3):
        dut.ui_in.value = 0b011  # MOSI=1, SCLK=1
        await ClockCycles(dut.clk, 5)
        dut.ui_in.value = 0b010  # MOSI=1, SCLK=0
        await ClockCycles(dut.clk, 5)
    dut.ui_in.value = 0b100  # Abort: CS_N=1 mid-byte
    await ClockCycles(dut.clk, 5)
    _, d = await reg_read(dut, 0x05, count=1)
    assert d[0] == 0x33, f"SPI mid-byte abort corrupted SCRATCH: got 0x{d[0]:02X}"

    # 2. Burst TX write + clear_fifos + irq_clear + repeated STATUS poll safety on Tile 0
    TILE0, TILE1 = 0x30, 0x40
    await reg_write(dut, TILE0 + 0x01, [0xAA, 0xBB, 0xCC, 0xDD])  # Burst 4 bytes to TX_DATA
    _, fcnt = await reg_read(dut, TILE0 + 0x0E, count=1)
    assert (fcnt[0] & 0x0F) == 4, f"Expected 4 bytes from burst TX write, got {fcnt[0] & 0x0F}"

    await reg_write(dut, TILE0 + 0x00, 0x02)  # clear_fifos=1
    _, fcnt = await reg_read(dut, TILE0 + 0x0E, count=1)
    assert fcnt[0] == 0x00, f"clear_fifos failed: FIFO_CNT=0x{fcnt[0]:02X}"

    # 3. Live Hot-Swap: Tile 1 runs UART TX on uo_out[3] while Tile 0 is reprogrammed & soft-reset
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
    await load_tile_imem(dut, TILE1, uart_tx)
    await reg_write(dut, TILE1 + 0x05, [9, 0])
    await reg_write(dut, 0x19, 0x0A)  # tile_out[2] (Tile 1 out0) -> uo_out[3]

    # Tile 0 initial program: drive uo_out[2] = 0
    await load_tile_imem(dut, TILE0, assemble("SET_PIN oe0=1 out0=0\nh: JMP h"))
    await reg_write(dut, 0x18, 0x08)  # tile_out[0] -> uo_out[2]
    await reg_write(dut, 0x02, 0x03)  # Enable Tile 0 & Tile 1
    await ClockCycles(dut.clk, 10)
    assert ((int(dut.uo_out.value) >> 2) & 1) == 0

    async def cap_tile1_uart(bit_clks=12):
        prev = (int(dut.uo_out.value) >> 3) & 1
        for _ in range(3000):
            await ClockCycles(dut.clk, 1)
            cur = (int(dut.uo_out.value) >> 3) & 1
            if prev == 1 and cur == 0:
                break
            prev = cur
        else:
            raise AssertionError("Timed out waiting for Tile 1 UART during hot-swap")
        await ClockCycles(dut.clk, bit_clks // 2)
        val = 0
        for b in range(8):
            await ClockCycles(dut.clk, bit_clks)
            val |= (((int(dut.uo_out.value) >> 3) & 1) << b)
        await ClockCycles(dut.clk, bit_clks)
        assert ((int(dut.uo_out.value) >> 3) & 1) == 1
        return val

    # Trigger Tile 1 UART TX (0x6B), and while it is mid-flight, hot-swap Tile 0 to drive uo_out[2] = 1
    t1_task = cocotb.start_soon(cap_tile1_uart())
    await reg_write(dut, TILE1 + 0x01, 0x6B)
    await reg_write(dut, 0x02, 0x12)  # Tile 1 stays enabled, Tile 0 disabled + soft_rst=1
    await load_tile_imem(dut, TILE0, assemble("SET_PIN oe0=1 out0=1\nCTRL_OP irq\nh: JMP h"))
    await reg_write(dut, 0x04, 0x01)  # Enable Tile 0 IRQ
    await reg_write(dut, 0x02, 0x03)  # Release Tile 0 soft_rst & re-enable

    decoded_t1 = await t1_task
    await ClockCycles(dut.clk, 10)
    assert decoded_t1 == 0x6B, f"Hot-swap glitched Tile 1 UART: got 0x{decoded_t1:02X}"
    assert ((int(dut.uo_out.value) >> 2) & 1) == 1, "Tile 0 did not run hot-swapped program"
    assert ((int(dut.uo_out.value) >> 1) & 1) == 0, "Expected Tile 0 IRQ low"

    # Verify irq_clear (STATUS bit 0) releases HOST_IRQ_N
    await reg_write(dut, TILE0 + 0x00, 0x01)
    await ClockCycles(dut.clk, 5)
    assert ((int(dut.uo_out.value) >> 1) & 1) == 1, "irq_clear did not release HOST_IRQ_N"


@cocotb.test()
async def test_protohub_isa_and_backpressure(dut):
    """WAIT_PIN timeout, FIFO_POP lfsr_lo/hi, SHIFT_IN codec NRZI RX, Stream backpressure."""
    dut._log.info("Starting ProtoHub ISA & Stream Backpressure Test")

    clock = Clock(dut.clk, 16, "ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0b100
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    TILE0, TILE1 = 0x30, 0x40

    # 1. WAIT_PIN timeout + CTRL_OP lfsr_ones + FIFO_POP lfsr_lo -> shift out 0xFF onto uio[0]
    #    Meanwhile Tile 1 decodes NRZI with SHIFT_IN codec (LUT=0x99: 1 if cur==prev else 0)
    await load_tile_imem(dut, TILE0, assemble("""
        SET_PIN oe0=1 out0=0
        WAIT_PIN pin=0 mode=HIGH timeout=5
        JMP_COND TIMEOUT, timed_out
        JMP done
    timed_out:
        CTRL_OP rst_lfsr lfsr_ones
        FIFO_POP lfsr_lo
        LOAD_CNT X, 8
    tx_loop:
        SHIFT_OUT pin=0 msb adv=1 wait=1
        DJNZ X, tx_loop
        CTRL_OP irq
    done:
        JMP done
    """))
    await reg_write(dut, TILE0 + 0x05, [3, 0])
    await reg_write(dut, 0x20, 0xDD)  # tile_in[1:0] = const 0 (sel=13) -> forces WAIT_PIN timeout
    await reg_write(dut, 0x10, 0x10)  # uio[0] = Tile 0 out0
    await reg_write(dut, 0x04, 0x01)
    await reg_write(dut, 0x02, 0x01)

    for _ in range(1000):
        if ((int(dut.uo_out.value) >> 1) & 1) == 0:
            break
        await ClockCycles(dut.clk, 1)
    else:
        raise AssertionError("WAIT_PIN timeout or LFSR TX did not complete")

    _, st = await reg_read(dut, TILE0 + 0x00, count=1)
    assert ((st[0] >> 6) & 1) == 1, f"Expected flag_timeout=1 in STATUS=0x{st[0]:02X}"
    assert (int(dut.uio_out.value) & 1) == 1, "Expected FIFO_POP lfsr_lo (0xFF) to drive uio[0]=1"

    # 2. SHIFT_IN codec NRZI RX test on Tile 1: LUT=0xCC/0x99 -> 1 if cur==prev else 0 (0x99)
    #    Input sequence on ui_in[3]: 0 (initial), then 0,1,1,0,0,0,1,0 -> NRZI decoded MSB-first: 1,0,1,0,1,1,0,0 = 0xAC
    await reg_write(dut, 0x02, 0x00)
    await load_tile_imem(dut, TILE1, assemble("""
        LOAD_CNT X, 8
    rx_loop:
        WAIT_PIN pin=1 mode=RISE
        SHIFT_IN pin=0 codec msb
        WAIT_PIN pin=1 mode=FALL
        DJNZ X, rx_loop
        FIFO_PUSH block irq
    h:  JMP h
    """))
    await reg_write(dut, TILE1 + 0x07, 0xC3)  # NRZI decode: bit_lut[{cur, prev, 0}] = ~(cur ^ prev)
    await reg_write(dut, 0x21, (9 << 4) | 8)  # Tile 1 in0=ui_in[3] (data), in1=ui_in[4] (strobe)
    await reg_write(dut, 0x04, 0x02)
    await reg_write(dut, 0x02, 0x02)
    await ClockCycles(dut.clk, 5)

    nrzi_wire = [0, 1, 1, 0, 0, 0, 1, 0]
    for bit in nrzi_wire:
        dut.ui_in.value = (bit << 3) | (0 << 4) | 0b100
        await ClockCycles(dut.clk, 5)
        dut.ui_in.value = (bit << 3) | (1 << 4) | 0b100  # strobe RISE
        await ClockCycles(dut.clk, 5)
        dut.ui_in.value = (bit << 3) | (0 << 4) | 0b100  # strobe FALL
        await ClockCycles(dut.clk, 5)

    await ClockCycles(dut.clk, 10)
    # Poll STATUS twice before reading RX_DATA to double-check no speculative pop
    _, st1 = await reg_read(dut, TILE1 + 0x00, count=1)
    _, st2 = await reg_read(dut, TILE1 + 0x00, count=1)
    assert ((st1[0] >> 2) & 1) == 0 and ((st2[0] >> 2) & 1) == 0, "STATUS poll consumed RX FIFO!"
    _, rx_nrzi = await reg_read(dut, TILE1 + 0x01, count=1)
    dut._log.info(f"NRZI SHIFT_IN codec decoded: 0x{rx_nrzi[0]:02X}")
    assert rx_nrzi[0] == 0xAC, f"Expected NRZI decoded 0xAC, got 0x{rx_nrzi[0]:02X}"

    # 3. Stream Crossbar backpressure: Tile 1 TX FIFO pre-filled with 16 bytes; Tile 0 pushes 2 bytes to RX
    #    Tile 0 RX must hold until Tile 1 pops, then stream cleanly with zero lost bytes
    await reg_write(dut, 0x02, 0x30)  # Soft-reset Tile 0 & Tile 1
    await reg_write(dut, TILE0 + 0x00, 0x02)
    await reg_write(dut, TILE1 + 0x00, 0x02)
    await reg_write(dut, TILE1 + 0x01, list(range(1, 17)))  # Fill Tile 1 TX FIFO (16 bytes)
    await reg_write(dut, 0x25, 0x01)  # XBAR_STREAM[1] = 1 (Tile 0 RX -> Tile 1 TX)

    # Tile 0 pushes 2 bytes (0x00, 0xFF via const inputs) to RX FIFO; Tile 1 pops all 18 bytes
    await load_tile_imem(dut, TILE0, assemble("""
        SHIFT_IN pin=0 msb
        FIFO_PUSH block
        FIFO_PUSH block
    h:  JMP h
    """))
    await load_tile_imem(dut, TILE1, assemble("""
        LOAD_CNT X, 18
    p:  FIFO_POP block
        DJNZ X, p
        CTRL_OP irq
    h:  JMP h
    """))
    await reg_write(dut, 0x04, 0x02)
    await reg_write(dut, 0x02, 0x01)  # Enable Tile 0 only -> its RX FIFO holds 2 bytes (backpressured)
    await ClockCycles(dut.clk, 20)
    _, fcnt0 = await reg_read(dut, TILE0 + 0x0E, count=1)
    assert (fcnt0[0] >> 4) == 2, f"Expected Tile 0 RX to hold 2 bytes under backpressure, got {fcnt0[0] >> 4}"

    await reg_write(dut, 0x02, 0x03)  # Now enable Tile 1 -> must drain all 16 + 2 = 18 bytes
    for _ in range(500):
        if ((int(dut.uo_out.value) >> 1) & 1) == 0:
            break
        await ClockCycles(dut.clk, 1)
    else:
        raise AssertionError("Stream crossbar backpressure drain timed out")

