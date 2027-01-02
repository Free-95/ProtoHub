`default_nettype none

module proto_tile #(
    parameter IMEM_DEPTH = 64,
    parameter PC_W       = 6
) (
    input  wire clk,
    input  wire rst_n,
    input  wire tile_en,
    input  wire tile_soft_rst,

    // Register bus (16-byte window per tile)
    input  wire [3:0] reg_addr,
    input  wire [7:0] reg_wdata,
    input  wire       reg_we,
    input  wire       reg_re,
    output reg  [7:0] reg_rdata,

    // Crossbar pin interface
    input  wire [1:0] pin_in,
    output reg  [1:0] pin_out,
    output reg  [1:0] pin_oe,
    output reg        irq_out,
    
    // Tile-to-Tile Stream Crossbar interface
    output wire [7:0] stream_rx_data,
    output wire       stream_rx_valid,
    input  wire       stream_rx_ready,
    input  wire [7:0] stream_tx_data,
    input  wire       stream_tx_valid,
    output wire       stream_tx_ready
);

    // Opcodes
    localparam [3:0] OP_NOP       = 4'h0,
                     OP_SET_PIN   = 4'h1,
                     OP_WAIT_TICK = 4'h2,
                     OP_WAIT_PIN  = 4'h3,
                     OP_SHIFT_OUT = 4'h4,
                     OP_SHIFT_IN  = 4'h5,
                     OP_FIFO_POP  = 4'h6,
                     OP_FIFO_PUSH = 4'h7,
                     OP_LOAD_CNT  = 4'h8,
                     OP_DJNZ      = 4'h9,
                     OP_JMP_COND  = 4'hA,
                     OP_CTRL_OP   = 4'hB;

    // -------------------------------------------------------------------------
    // Instruction Memory (64 x 16-bit) & Loader
    // -------------------------------------------------------------------------
    reg [15:0]     imem [0:IMEM_DEPTH-1];
    reg [PC_W-1:0] imem_wr_addr;
    reg [7:0]      imem_lo_buf;

    // -------------------------------------------------------------------------
    // TX and RX FIFOs (16 bytes each)
    // -------------------------------------------------------------------------
    reg [7:0] tx_fifo [0:15];
    reg [4:0] tx_wr_ptr;
    reg [4:0] tx_rd_ptr;

    reg [7:0] rx_fifo [0:15];
    reg [4:0] rx_wr_ptr;
    reg [4:0] rx_rd_ptr;
    reg [7:0] rx_rdata_latch;

    wire [4:0] tx_count = tx_wr_ptr - tx_rd_ptr;
    wire [4:0] rx_count = rx_wr_ptr - rx_rd_ptr;
    wire [3:0] tx_count_sat = tx_count[4] ? 4'hF : tx_count[3:0];
    wire [3:0] rx_count_sat = rx_count[4] ? 4'hF : rx_count[3:0];
    wire       tx_empty = (tx_wr_ptr == tx_rd_ptr);
    wire       tx_full  = (tx_wr_ptr[4] != tx_rd_ptr[4]) && (tx_wr_ptr[3:0] == tx_rd_ptr[3:0]);
    wire       rx_empty = (rx_wr_ptr == rx_rd_ptr);
    wire       rx_full  = (rx_wr_ptr[4] != rx_rd_ptr[4]) && (rx_wr_ptr[3:0] == rx_rd_ptr[3:0]);

    wire host_tx_push = reg_we && (reg_addr == 4'h1);
    wire host_rx_pop  = reg_re && (reg_addr == 4'h1);

    assign stream_rx_data  = rx_empty ? 8'h00 : rx_fifo[rx_rd_ptr[3:0]];
    assign stream_rx_valid = ~rx_empty & ~host_rx_pop;
    assign stream_tx_ready = ~tx_full  & ~host_tx_push;

    // -------------------------------------------------------------------------
    // Configuration Registers
    // -------------------------------------------------------------------------
    reg [11:0] div_val;
    reg [7:0]  bit_lut;
    reg [3:0]  rl_thresh;
    reg [15:0] lfsr_poly;

    // -------------------------------------------------------------------------
    // Micro-Sequencer & Datapath State
    // -------------------------------------------------------------------------
    reg [PC_W-1:0] pc;
    reg [11:0]     div_cnt;
    reg [10:0]     wait_rem;
    reg            wait_sys_mode; // 1 = count sys clocks (NOP), 0 = count div ticks
    reg [7:0]      tx_shift;
    reg [7:0]      rx_shift;
    reg [7:0]      cnt_x;
    reg [7:0]      cnt_y;
    reg [15:0]     lfsr;
    reg [3:0]      rl_cnt;
    reg            rl_last_bit;
    reg [1:0]      pin_in_prev;
    reg            prev_in_bit;
    reg            prev_out_bit;
    reg            flag_rl_hit;
    reg            flag_arb_lost;
    reg            flag_timeout;
    reg [7:0]      timeout_cnt;

    // Active instruction (gated by tile_en to prevent X-propagation)
    wire [15:0] instr  = tile_en ? imem[pc] : 16'h0000;
    wire [3:0]  opcode = instr[15:12];
    wire [11:0] op     = instr[11:0];

    // Combinational helpers for SHIFT_OUT / SHIFT_IN / WAIT_PIN / JMP_COND
    wire tx_raw_bit = op[9] ? tx_shift[7] : tx_shift[0];
    wire tx_lut_bit = bit_lut[{tx_raw_bit, op[5], prev_out_bit}];
    wire tx_drv_bit = op[10] ? tx_lut_bit : tx_raw_bit;

    wire sel_in_bit  = op[11] ? pin_in[1] : pin_in[0];
    wire sel_in_prev = op[11] ? pin_in_prev[1] : pin_in_prev[0];
    wire rx_lut_bit  = bit_lut[{sel_in_bit, prev_in_bit, 1'b0}];
    wire rx_cap_bit  = op[10] ? rx_lut_bit : sel_in_bit;

    reg pin_cond_met;
    always @(*) begin
        case (op[10:8])
            3'd0:    pin_cond_met = ~sel_in_bit;
            3'd1:    pin_cond_met =  sel_in_bit;
            3'd2:    pin_cond_met = ~sel_in_prev &  sel_in_bit;
            3'd3:    pin_cond_met =  sel_in_prev & ~sel_in_bit;
            3'd4:    pin_cond_met =  sel_in_prev ^  sel_in_bit;
            default: pin_cond_met = 1'b1;
        endcase
    end

    reg jmp_taken;
    always @(*) begin
        case (op[11:8])
            4'd0:    jmp_taken = 1'b1;
            4'd1:    jmp_taken =  pin_in[0];
            4'd2:    jmp_taken = ~pin_in[0];
            4'd3:    jmp_taken =  pin_in[1];
            4'd4:    jmp_taken = ~pin_in[1];
            4'd5:    jmp_taken =  tx_empty;
            4'd6:    jmp_taken = ~tx_empty;
            4'd7:    jmp_taken =  flag_rl_hit;
            4'd8:    jmp_taken =  flag_arb_lost;
            4'd9:    jmp_taken =  flag_timeout;
            4'd10:   jmp_taken = (lfsr == 16'h0000);
            default: jmp_taken = 1'b0;
        endcase
    end

    // LFSR next-state helper
    wire lfsr_bit_in = (opcode == OP_SHIFT_OUT) ? tx_raw_bit : rx_cap_bit;
    wire lfsr_fb = lfsr[15] ^ lfsr_bit_in;
    wire [15:0] lfsr_next = {lfsr[14:0], 1'b0} ^ (lfsr_fb ? lfsr_poly : 16'h0000);

    // Run-length next-state helper
    wire rl_bit_in = (opcode == OP_SHIFT_OUT) ? tx_drv_bit : sel_in_bit;

    wire clear_fifos = reg_we && (reg_addr == 4'h0) && reg_wdata[1];
    wire reset_pc    = reg_we && (reg_addr == 4'h0) && reg_wdata[2];

    // -------------------------------------------------------------------------
    // Main Sequential Logic
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            imem_wr_addr   <= {PC_W{1'b0}};
            imem_lo_buf    <= 8'h00;
            tx_wr_ptr      <= 5'd0;
            tx_rd_ptr      <= 5'd0;
            rx_wr_ptr      <= 5'd0;
            rx_rd_ptr      <= 5'd0;
            rx_rdata_latch <= 8'h00;
            div_val        <= 12'd0;
            bit_lut        <= 8'b1111_0000; // Default NRZ
            rl_thresh      <= 4'd0;
            lfsr_poly      <= 16'h8005;
            pc             <= {PC_W{1'b0}};
            div_cnt        <= 12'd0;
            wait_rem       <= 11'd0;
            wait_sys_mode  <= 1'b0;
            tx_shift       <= 8'h00;
            rx_shift       <= 8'h00;
            cnt_x          <= 8'd0;
            cnt_y          <= 8'd0;
            lfsr           <= 16'h0000;
            rl_cnt         <= 4'd0;
            rl_last_bit    <= 1'b0;
            pin_in_prev    <= 2'b00;
            prev_in_bit    <= 1'b0;
            prev_out_bit   <= 1'b0;
            pin_out        <= 2'b00;
            pin_oe         <= 2'b00;
            irq_out        <= 1'b0;
            flag_rl_hit    <= 1'b0;
            flag_arb_lost  <= 1'b0;
            flag_timeout   <= 1'b0;
            timeout_cnt    <= 8'd0;
        end else begin
            pin_in_prev <= pin_in;

            // --- 1. Host Register Writes ---
            if (reg_we) begin
                case (reg_addr)
                    4'h0: begin
                        if (reg_wdata[0]) irq_out <= 1'b0;
                    end
                    4'h1: begin
                        if (!tx_full) begin
                            tx_fifo[tx_wr_ptr[3:0]] <= reg_wdata;
                            tx_wr_ptr               <= tx_wr_ptr + 5'd1;
                        end
                    end
                    4'h2: imem_wr_addr     <= reg_wdata[PC_W-1:0];
                    4'h3: imem_lo_buf      <= reg_wdata;
                    4'h4: begin
                        imem[imem_wr_addr] <= {reg_wdata, imem_lo_buf};
                        imem_wr_addr       <= imem_wr_addr + {{(PC_W-1){1'b0}}, 1'b1};
                    end
                    4'h5: div_val[7:0]     <= reg_wdata;
                    4'h6: div_val[11:8]    <= reg_wdata[3:0];
                    4'h7: bit_lut          <= reg_wdata;
                    4'h8: rl_thresh        <= reg_wdata[3:0];
                    4'h9: lfsr_poly[7:0]   <= reg_wdata;
                    4'hA: lfsr_poly[15:8]  <= reg_wdata;
                    default: ;
                endcase
            end

            // --- 2. Host RX FIFO Pop (registered before SPI falling edge) ---
            if (reg_re && (reg_addr == 4'h1)) begin
                if (!rx_empty) begin
                    rx_rdata_latch <= rx_fifo[rx_rd_ptr[3:0]];
                    rx_rd_ptr      <= rx_rd_ptr + 5'd1;
                end else begin
                    rx_rdata_latch <= 8'h00;
                end
            end
            
            // --- 2b. Tile-to-Tile Stream Crossbar Push / Pop ---
            if (!host_tx_push && stream_tx_valid && !tx_full) begin
                tx_fifo[tx_wr_ptr[3:0]] <= stream_tx_data;
                tx_wr_ptr <= tx_wr_ptr + 5'd1;
            end
            if (!host_rx_pop && stream_rx_ready && !rx_empty) begin
                rx_rd_ptr <= rx_rd_ptr + 5'd1;
            end

            // --- 3. Tile Soft Reset or Execution ---
            if (tile_soft_rst) begin
                pc            <= {PC_W{1'b0}};
                div_cnt       <= 12'd0;
                wait_rem      <= 11'd0;
                wait_sys_mode <= 1'b0;
                tx_shift      <= 8'h00;
                rx_shift      <= 8'h00;
                cnt_x         <= 8'd0;
                cnt_y         <= 8'd0;
                lfsr          <= 16'h0000;
                rl_cnt        <= 4'd0;
                rl_last_bit   <= 1'b0;
                prev_in_bit   <= 1'b0;
                prev_out_bit  <= 1'b0;
                pin_out       <= 2'b00;
                pin_oe        <= 2'b00;
                irq_out       <= 1'b0;
                flag_rl_hit   <= 1'b0;
                flag_arb_lost <= 1'b0;
                flag_timeout  <= 1'b0;
                timeout_cnt   <= 8'd0;
            end else if (reset_pc) begin
                pc       <= {PC_W{1'b0}};
                wait_rem <= 11'd0;
            end else if (tile_en) begin
                if (wait_rem != 11'd0) begin
                    // Active delay stall
                    if (wait_sys_mode) begin
                        wait_rem <= wait_rem - 11'd1;
                    end else if (div_cnt == 12'd0) begin
                        div_cnt  <= div_val;
                        wait_rem <= wait_rem - 11'd1;
                    end else begin
                        div_cnt  <= div_cnt - 12'd1;
                    end
                end else begin
                    // Execute current instruction
                    case (opcode)
                        OP_NOP: begin
                            if (op[7:0] != 8'd0) begin
                                wait_rem      <= {3'd0, op[7:0]};
                                wait_sys_mode <= 1'b1;
                            end
                            pc <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                        end

                        OP_SET_PIN: begin
                            if (op[10]) pin_oe[0]  <= op[8];
                            if (op[11]) pin_oe[1]  <= op[9];
                            if (op[6])  pin_out[0] <= op[4];
                            if (op[7])  pin_out[1] <= op[5];
                            if (op[3:0] != 4'd0) begin
                                wait_rem      <= {7'd0, op[3:0]};
                                wait_sys_mode <= 1'b0;
                                div_cnt       <= div_val;
                            end
                            pc <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                        end

                        OP_WAIT_TICK: begin
                            wait_rem      <= (op[10:0] == 11'd0) ? 11'd1 : op[10:0];
                            wait_sys_mode <= 1'b0;
                            div_cnt       <= op[11] ? {1'b0, div_val[11:1]} : div_val;
                            pc            <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                        end

                        OP_WAIT_PIN: begin
                            if (pin_cond_met) begin
                                timeout_cnt <= 8'd0;
                                pc          <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                            end else if (op[7:0] != 8'd0) begin
                                if (div_cnt == 12'd0) begin
                                    div_cnt <= div_val;
                                    if (timeout_cnt + 8'd1 >= op[7:0]) begin
                                        flag_timeout <= 1'b1;
                                        timeout_cnt  <= 8'd0;
                                        pc           <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                                    end else begin
                                        timeout_cnt <= timeout_cnt + 8'd1;
                                    end
                                end else begin
                                    div_cnt <= div_cnt - 12'd1;
                                end
                            end
                        end

                        OP_SHIFT_OUT: begin
                            if (op[11]) pin_out[1] <= tx_drv_bit;
                            else        pin_out[0] <= tx_drv_bit;
                            prev_out_bit <= tx_drv_bit;

                            if (op[4]) begin
                                if (op[9]) tx_shift <= {tx_shift[6:0], 1'b0};
                                else       tx_shift <= {1'b0, tx_shift[7:1]};
                            end
                            if (op[8]) lfsr <= lfsr_next;
                            if (op[7]) begin
                                if (rl_bit_in == rl_last_bit) begin
                                    if (rl_cnt != 4'hF) rl_cnt <= rl_cnt + 4'd1;
                                    if ((rl_thresh != 4'd0) && ((rl_cnt + 4'd1) >= rl_thresh))
                                        flag_rl_hit <= 1'b1;
                                end else begin
                                    rl_last_bit <= rl_bit_in;
                                    rl_cnt      <= 4'd1;
                                end
                            end
                            if (op[6] && (tx_drv_bit != sel_in_bit)) begin
                                flag_arb_lost <= 1'b1;
                            end
                            if (op[3:0] != 4'd0) begin
                                wait_rem      <= {7'd0, op[3:0]};
                                wait_sys_mode <= 1'b0;
                                div_cnt       <= div_val;
                            end
                            pc <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                        end

                        OP_SHIFT_IN: begin
                            prev_in_bit <= sel_in_bit;
                            if (op[9]) rx_shift <= {rx_shift[6:0], rx_cap_bit};
                            else       rx_shift <= {rx_cap_bit, rx_shift[7:1]};

                            if (op[8]) lfsr <= lfsr_next;
                            if (op[7]) begin
                                if (rl_bit_in == rl_last_bit) begin
                                    if (rl_cnt != 4'hF) rl_cnt <= rl_cnt + 4'd1;
                                    if ((rl_thresh != 4'd0) && ((rl_cnt + 4'd1) >= rl_thresh))
                                        flag_rl_hit <= 1'b1;
                                end else begin
                                    rl_last_bit <= rl_bit_in;
                                    rl_cnt      <= 4'd1;
                                end
                            end
                            if (op[3:0] != 4'd0) begin
                                wait_rem      <= {7'd0, op[3:0]};
                                wait_sys_mode <= 1'b0;
                                div_cnt       <= div_val;
                            end
                            pc <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                        end

                        OP_FIFO_POP: begin
                            if (op[10]) begin
                                tx_shift <= lfsr[7:0];
                                pc       <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                            end else if (op[9]) begin
                                tx_shift <= lfsr[15:8];
                                pc       <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                            end else if (!tx_empty) begin
                                tx_shift  <= tx_fifo[tx_rd_ptr[3:0]];
                                tx_rd_ptr <= tx_rd_ptr + 5'd1;
                                pc        <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                            end else if (!op[11]) begin
                                // Non-blocking pop when empty
                                pc <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                            end
                        end

                        OP_FIFO_PUSH: begin
                            if (!rx_full) begin
                                rx_fifo[rx_wr_ptr[3:0]] <= rx_shift;
                                rx_wr_ptr <= rx_wr_ptr + 5'd1;
                                if (op[10]) irq_out <= 1'b1;
                                pc <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                            end else if (!op[11]) begin
                                pc <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                            end
                        end

                        OP_LOAD_CNT: begin
                            if (op[11]) cnt_y <= op[7:0];
                            else        cnt_x <= op[7:0];
                            pc <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                        end

                        OP_DJNZ: begin
                            if (op[11]) begin
                                if (cnt_y > 8'd1) begin
                                    cnt_y <= cnt_y - 8'd1;
                                    pc    <= op[PC_W-1:0];
                                end else begin
                                    cnt_y <= 8'd0;
                                    pc    <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                                end
                            end else begin
                                if (cnt_x > 8'd1) begin
                                    cnt_x <= cnt_x - 8'd1;
                                    pc    <= op[PC_W-1:0];
                                end else begin
                                    cnt_x <= 8'd0;
                                    pc    <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                                end
                            end
                        end

                        OP_JMP_COND: begin
                            if (jmp_taken) pc <= op[PC_W-1:0];
                            else           pc <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                        end

                        OP_CTRL_OP: begin
                            if (op[0]) lfsr <= op[1] ? 16'hFFFF : 16'h0000;
                            if (op[2]) rl_cnt <= 4'd0;
                            if (op[3]) begin
                                flag_rl_hit   <= 1'b0;
                                flag_arb_lost <= 1'b0;
                                flag_timeout  <= 1'b0;
                            end
                            if (op[4]) irq_out <= 1'b1;
                            pc <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                        end

                        default: begin
                            pc <= pc + {{(PC_W-1){1'b0}}, 1'b1};
                        end
                    endcase
                end
            end
            if (clear_fifos) begin
                tx_wr_ptr <= 5'd0;
                tx_rd_ptr <= 5'd0;
                rx_wr_ptr <= 5'd0;
                rx_rd_ptr <= 5'd0;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Combinational Register Readback
    // -------------------------------------------------------------------------
    always @(*) begin
        case (reg_addr)
            4'h0: reg_rdata = {irq_out, flag_timeout, flag_arb_lost, flag_rl_hit,
                               rx_full, rx_empty, tx_full, tx_empty};
            4'h1: reg_rdata = rx_rdata_latch;
            4'h2: reg_rdata = {{(8-PC_W){1'b0}}, imem_wr_addr};
            4'h5: reg_rdata = div_val[7:0];
            4'h6: reg_rdata = {4'h0, div_val[11:8]};
            4'h7: reg_rdata = bit_lut;
            4'h8: reg_rdata = {4'h0, rl_thresh};
            4'h9: reg_rdata = lfsr_poly[7:0];
            4'hA: reg_rdata = lfsr_poly[15:8];
            4'hB: reg_rdata = lfsr[7:0];
            4'hC: reg_rdata = lfsr[15:8];
            4'hD: reg_rdata = {{(8-PC_W){1'b0}}, pc};
            4'hE: reg_rdata = {rx_count_sat, tx_count_sat};
            default: reg_rdata = 8'h00;
        endcase
    end

endmodule
