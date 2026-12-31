/*
 * Copyright (c) 2027 Tejas Patel
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_free95_protohub (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // Always 1 when design is selected
    input  wire       clk,      // 60 MHz system clock
    input  wire       rst_n     // Active-low synchronous reset
);

    // -------------------------------------------------------------------------
    // Host SPI Slave (Mode 0)
    // -------------------------------------------------------------------------
    wire host_sclk_raw = ui_in[0];
    wire host_mosi_raw = ui_in[1];
    wire host_cs_n_raw = ui_in[2];

    reg [2:0] sclk_sync;
    reg [2:0] cs_n_sync;
    reg [1:0] mosi_sync;

    reg [7:0] rx_shift;
    reg [7:0] tx_shift;
    reg [7:0] scratch_reg;
    reg [2:0] bit_cnt;

    wire cs_active = ~cs_n_sync[1];
    wire cs_fall   =  cs_n_sync[2] & ~cs_n_sync[1];
    wire sclk_rise = ~sclk_sync[2] &  sclk_sync[1];
    wire sclk_fall =  sclk_sync[2] & ~sclk_sync[1];

    always @(posedge clk) begin
        if (!rst_n) begin
            sclk_sync   <= 3'b000;
            cs_n_sync   <= 3'b111;
            mosi_sync   <= 2'b00;
            rx_shift    <= 8'h00;
            tx_shift    <= 8'h46; // Chip ID 'F'
            scratch_reg <= 8'h00;
            bit_cnt     <= 3'd0;
        end else begin
            // Synchronize external SPI pins to 60 MHz domain
            sclk_sync <= {sclk_sync[1:0], host_sclk_raw};
            cs_n_sync <= {cs_n_sync[1:0], host_cs_n_raw};
            mosi_sync <= {mosi_sync[0], host_mosi_raw};

            if (cs_fall) begin
                tx_shift <= 8'h46;
                bit_cnt  <= 3'd0;
            end else if (cs_active) begin
                if (sclk_rise) begin
                    rx_shift <= {rx_shift[6:0], mosi_sync[1]};
                    bit_cnt  <= bit_cnt + 3'd1;
                    if (bit_cnt == 3'd7) begin
                        scratch_reg <= {rx_shift[6:0], mosi_sync[1]};
                    end
                end else if (sclk_fall) begin
                    tx_shift <= {tx_shift[6:0], 1'b0};
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Outputs
    // -------------------------------------------------------------------------
    wire host_miso  = cs_active ? tx_shift[7] : 1'b0;
    wire host_irq_n = 1'b1; // No interrupt pending

    assign uo_out  = {scratch_reg[5:0], host_irq_n, host_miso};
    assign uio_out = 8'h00;
    assign uio_oe  = 8'h00; // All bidirectional pins start safely as inputs

    // Prevent unused-signal lint warnings
    wire _unused = &{ena, ui_in[7:3], uio_in, scratch_reg[7:6], 1'b0};

endmodule
