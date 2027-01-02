`default_nettype none

module host_spi #(
    parameter [7:0] CHIP_ID = 8'h46
) (
    input  wire  clk,
    input  wire  rst_n,

    // External SPI Mode 0 pins
    input  wire  sclk_raw,
    input  wire  mosi_raw,
    input  wire  cs_n_raw,
    output wire  miso,

    // Internal synchronous register bus
    output reg  [6:0] bus_addr,
    output reg  [7:0] bus_wdata,
    output reg        bus_we,
    output reg        bus_re,
    input  wire [7:0] bus_rdata
);

    localparam CMD  = 1'b0;
    localparam DATA = 1'b1;

    reg [2:0] sclk_sync;
    reg [2:0] cs_n_sync;
    reg [1:0] mosi_sync;

    reg       state;
    reg       is_write;
    reg       load_tx_pending;
    reg [2:0] bit_cnt;
    reg [6:0] rx_shift;
    reg [7:0] tx_shift;

    wire cs_active = ~cs_n_sync[1];
    wire cs_fall   =  cs_n_sync[2] & ~cs_n_sync[1];
    wire sclk_rise = ~sclk_sync[2] &  sclk_sync[1];
    wire sclk_fall =  sclk_sync[2] & ~sclk_sync[1];

    wire [7:0] rx_byte = {rx_shift, mosi_sync[1]};
    wire [6:0] next_addr = bus_addr + 7'd1;
    
    wire next_is_rxfifo = (next_addr[3:0] == 4'h1) &&
                          (next_addr[6:4] >= 3'b011) &&
                          (next_addr[6:4] <= 3'b110);
    wire curr_is_txfifo = (bus_addr[3:0] == 4'h1) &&
                          (bus_addr[6:4] >= 3'b011) &&
                          (bus_addr[6:4] <= 3'b110);

    always @(posedge clk) begin
        if (!rst_n) begin
            sclk_sync       <= 3'b000;
            cs_n_sync       <= 3'b111;
            mosi_sync       <= 2'b00;
            state           <= CMD;
            is_write        <= 1'b0;
            load_tx_pending <= 1'b0;
            bit_cnt         <= 3'd0;
            rx_shift        <= 7'h00;
            tx_shift        <= CHIP_ID;
            bus_addr        <= 7'h00;
            bus_wdata       <= 8'h00;
            bus_we          <= 1'b0;
            bus_re          <= 1'b0;
        end else begin
            // Synchronize external SPI pins to 60 MHz clock domain
            sclk_sync <= {sclk_sync[1:0], sclk_raw};
            cs_n_sync <= {cs_n_sync[1:0], cs_n_raw};
            mosi_sync <= {mosi_sync[0], mosi_raw};

            // Default single-cycle strobes low
            bus_we <= 1'b0;
            bus_re <= 1'b0;

            // Auto-increment address 1 cycle after a write strobe completes
            if (bus_we && !curr_is_txfifo) begin
                bus_addr <= bus_addr + 7'd1;
            end

            if (cs_fall) begin
                state           <= CMD;
                is_write        <= 1'b0;
                load_tx_pending <= 1'b0;
                bit_cnt         <= 3'd0;
                tx_shift        <= CHIP_ID;
            end else if (cs_active) begin
                if (sclk_rise) begin
                    rx_shift <= rx_byte[6:0];
                    bit_cnt  <= bit_cnt + 3'd1;

                    if (bit_cnt == 3'd7) begin
                        if (state == CMD) begin
                            is_write        <= rx_byte[7];
                            bus_addr        <= rx_byte[6:0];
                            state           <= DATA;
                            load_tx_pending <= ~rx_byte[7];
                            bus_re          <= ~rx_byte[7];
                        end else begin
                            if (is_write) begin
                                bus_wdata <= rx_byte;
                                bus_we    <= 1'b1;
                            end else begin
                                // Burst read: advance to next address before falling edge loads tx_shift.
                                // Never speculatively pop a tile's RX FIFO (0x31/0x41/0x51/0x61).
                                bus_addr        <= next_addr;
                                load_tx_pending <= 1'b1;
                                bus_re          <= ~next_is_rxfifo;
                            end
                        end
                    end
                end else if (sclk_fall) begin
                    if (load_tx_pending) begin
                        tx_shift        <= bus_rdata;
                        load_tx_pending <= 1'b0;
                    end else begin
                        tx_shift <= {tx_shift[6:0], 1'b0};
                    end
                end
            end
        end
    end

    assign miso = cs_active ? tx_shift[7] : 1'b0;

endmodule
