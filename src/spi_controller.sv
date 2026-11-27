
// spi_controller.sv
//
// Programmable SPI master/slave controller.
// Supports 1/2/4/8 data lanes, CPOL/CPHA, MSB/LSB first,
// variable-length transfers, and multiple master chip selects.
//
// IMPORTANT:
// - Instantiates the real IHP SG13G2 1024x32 single-port SRAM macro.
// - tx_data/rx_data remain one-word parallel SPI interfaces.
// - The sram_* ports expose the macro's single port directly; automatic
//   DMA/FIFO movement between SRAM and the SPI shift registers is not yet
//   implemented in this revision.
// - Suggested memory map: words 0..511 for TX and 512..1023 for RX.
// - SRAM reads have one-cycle latency. A_DLY is tied permanently high.
// - The slave uses system-clock oversampling of external SCLK, so clk must
//   be much faster than sclk_in; this path requires timing verification.
// - A top-level wrapper must map logical data buses to physical bidirectional
//   pads using data_oe. PDN/config must separately connect SRAM power nets.

module spi_controller #(
    parameter int DATA_WIDTH = 32,
    parameter int DATA_LANES = 8,
    parameter int CS_COUNT   = 4
) (
    input  logic clk,
    input  logic rst_n,
    input  logic ena,

    // Transaction configuration
    input  logic start,
    input  logic master_mode,
    input  logic clk_pol,
    input  logic clk_pha,
    input  logic lsb_first,
    input  logic [1:0] mode, // 00=1, 01=2, 10=4, 11=8 lanes
    input  logic [$clog2(DATA_WIDTH+1)-1:0] transfer_len,
    input  logic [15:0] clk_div,
    input  logic [$clog2(CS_COUNT)-1:0] cs_select,

    // SPI clock and chip select
    input  logic sclk_in,
    output logic sclk_out,
    input  logic CSb_in,
    output logic [CS_COUNT-1:0] CSb_OUT,

    // Peripheral-side parallel data interface
    input  logic [DATA_WIDTH-1:0] tx_data,
    output logic [DATA_WIDTH-1:0] rx_data,
    output logic rx_valid,

    // Logical SPI data interface
    input  logic [DATA_LANES-1:0] data_in,
    output logic [DATA_LANES-1:0] data_out,
    output logic [DATA_LANES-1:0] data_oe,

    // Direct access to the IHP 1024x32 single-port SRAM.
    // sram_bm[i]=1 writes bit i when sram_we=1.
    // SRAM address 0..511 is reserved by convention for TX;
    // SRAM address 512..1023 is reserved by convention for RX.
    input  logic        sram_en,
    input  logic        sram_we,
    input  logic [9:0]  sram_addr,
    input  logic [31:0] sram_din,
    input  logic [31:0] sram_bm,
    output wire  [31:0] sram_dout,

    // Status
    output logic busy,
    output logic done,
    output logic error
);

    // ------------------------------------------------------------------
    // IHP SG13G2 SRAM macro: 1024 words x 32 bits, single port.
    // The pin names and widths below match the official IHP Verilog view.
    // A_WEN/A_REN are active-high. A_BM[i]=1 enables writing bit i.
    // A_DOUT is synchronous and has one-cycle read latency.
    // BIST is disabled for normal controller operation.
    // ------------------------------------------------------------------
    RM_IHPSG13_1P_1024x32_c2_bm_bist u_spi_buffer_sram (
        .A_CLK       (clk),
        .A_MEN       (sram_en),
        .A_WEN       (sram_en && sram_we),
        .A_REN       (sram_en && !sram_we),
        .A_ADDR      (sram_addr),
        .A_DIN       (sram_din),
        .A_DLY       (1'b1),
        .A_DOUT      (sram_dout),
        .A_BM        (sram_bm),
        .A_BIST_CLK  (1'b0),
        .A_BIST_EN   (1'b0),
        .A_BIST_MEN  (1'b0),
        .A_BIST_WEN  (1'b0),
        .A_BIST_REN  (1'b0),
        .A_BIST_ADDR (10'b0),
        .A_BIST_DIN  (32'b0),
        .A_BIST_BM   (32'b0)
    );

    localparam int COUNT_W = $clog2(DATA_WIDTH + 1);

    typedef enum logic [2:0] {
        ST_IDLE,
        ST_WAIT_CS,
        ST_SETUP,
        ST_TRANSFER,
        ST_FINISH
    } state_t;

    state_t state;

    logic [DATA_WIDTH-1:0] tx_shift;
    logic [DATA_WIDTH-1:0] rx_shift;

    logic [COUNT_W-1:0] length_q;
    logic [COUNT_W-1:0] tx_pos;
    logic [COUNT_W-1:0] rx_pos;

    logic [1:0] mode_q;
    logic [3:0] lanes_q;
    logic pol_q, pha_q, lsb_q, master_q;

    logic [15:0] div_q;
    logic [15:0] div_count;

    logic [$clog2(CS_COUNT)-1:0] cs_q;

    // Slave input synchronizers
    (* ASYNC_REG = "TRUE" *) logic sclk_meta, sclk_sync;
    (* ASYNC_REG = "TRUE" *) logic cs_meta, cs_sync;

    logic sclk_prev;
    logic spi_clk_now;

    logic leading_edge;
    logic trailing_edge;
    logic sample_edge;
    logic shift_edge;

    logic final_sample_seen;
    logic first_shift_edge;

    logic [COUNT_W-1:0] next_rx_pos;
    logic [COUNT_W-1:0] next_tx_pos;

    integer k;

    // Decode lane mode.
    function automatic logic [3:0] decode_lanes(input logic [1:0] m);
        case (m)
            2'b00: decode_lanes = 4'd1;
            2'b01: decode_lanes = 4'd2;
            2'b10: decode_lanes = 4'd4;
            2'b11: decode_lanes = 4'd8;
            default: decode_lanes = 4'd1;
        endcase
    endfunction

    // Synchronize external slave signals into clk domain.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sclk_meta <= 1'b0;
            sclk_sync <= 1'b0;
            cs_meta   <= 1'b1;
            cs_sync   <= 1'b1;
        end else begin
            sclk_meta <= sclk_in;
            sclk_sync <= sclk_meta;
            cs_meta   <= CSb_in;
            cs_sync   <= cs_meta;
        end
    end

    // Select clock source and detect SPI edges.
    always_comb begin
        spi_clk_now = master_q ? sclk_out : sclk_sync;

        leading_edge =
            (sclk_prev == pol_q) && (spi_clk_now != pol_q);

        trailing_edge =
            (sclk_prev != pol_q) && (spi_clk_now == pol_q);

        sample_edge = pha_q ? trailing_edge : leading_edge;
        shift_edge  = pha_q ? leading_edge  : trailing_edge;
    end

    // Calculate next data positions.
    always_comb begin
        next_rx_pos = rx_pos + lanes_q;
        next_tx_pos = tx_pos + lanes_q;
    end

    // Present transmit data on active lanes.
    always_comb begin
        data_out = '0;
        data_oe  = '0;

        if (busy && (state == ST_TRANSFER)) begin
            for (int lane = 0; lane < DATA_LANES; lane++) begin
                if ((lane < lanes_q) &&
                    ((tx_pos + lane) < length_q)) begin

                    data_oe[lane] = 1'b1;

                    if (lsb_q)
                        data_out[lane] = tx_shift[tx_pos + lane];
                    else
                        data_out[lane] =
                            tx_shift[length_q - 1 - (tx_pos + lane)];
                end
            end
        end
    end

    // Master clock divider.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            div_count <= '0;
        end else if ((state != ST_TRANSFER) || !master_q) begin
            div_count <= '0;
        end else if (div_count >= ((div_q >> 1) - 1'b1)) begin
            div_count <= '0;
        end else begin
            div_count <= div_count + 1'b1;
        end
    end

    // Main controller FSM and datapath.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state             <= ST_IDLE;

            tx_shift          <= '0;
            rx_shift          <= '0;
            rx_data           <= '0;
            rx_valid          <= 1'b0;

            length_q          <= '0;
            tx_pos            <= '0;
            rx_pos            <= '0;

            mode_q            <= 2'b00;
            lanes_q           <= 4'd1;

            pol_q             <= 1'b0;
            pha_q             <= 1'b0;
            lsb_q             <= 1'b0;
            master_q          <= 1'b1;

            div_q             <= 16'd2;
            cs_q              <= '0;

            sclk_out          <= 1'b0;
            sclk_prev         <= 1'b0;

            CSb_OUT           <= '1;

            busy              <= 1'b0;
            done              <= 1'b0;
            error             <= 1'b0;

            final_sample_seen <= 1'b0;
            first_shift_edge  <= 1'b0;

        end else begin
            done     <= 1'b0;
            rx_valid <= 1'b0;

            sclk_prev <= spi_clk_now;

            case (state)

                ST_IDLE: begin
                    busy    <= 1'b0;
                    CSb_OUT <= '1;
                    sclk_out <= pol_q;

                    final_sample_seen <= 1'b0;

                    if (start && ena) begin
                        if ((transfer_len == 0) ||
                            (transfer_len > DATA_WIDTH) ||
                            (decode_lanes(mode) > DATA_LANES) ||
                            (master_mode && (cs_select >= CS_COUNT))) begin

                            error <= 1'b1;
                            state <= ST_IDLE;

                        end else begin
                            error      <= 1'b0;

                            tx_shift   <= tx_data;
                            rx_shift   <= '0;

                            length_q   <= transfer_len;
                            tx_pos     <= '0;
                            rx_pos     <= '0;

                            mode_q     <= mode;
                            lanes_q    <= decode_lanes(mode);

                            pol_q      <= clk_pol;
                            pha_q      <= clk_pha;
                            lsb_q      <= lsb_first;
                            master_q   <= master_mode;

                            div_q <= (clk_div < 2) ? 16'd2 : clk_div;

                            cs_q <= cs_select;
                            sclk_out <= clk_pol;

                            first_shift_edge <= 1'b0;
                            busy <= 1'b1;

                            if (master_mode)
                                state <= ST_SETUP;
                            else
                                state <= ST_WAIT_CS;
                        end
                    end
                end

                // Slave waits for active-low external chip select.
                ST_WAIT_CS: begin
                    busy <= 1'b1;
                    CSb_OUT <= '1;
                    sclk_out <= pol_q;

                    if (cs_sync == 1'b0) begin
                        rx_shift <= '0;
                        tx_pos <= '0;
                        rx_pos <= '0;

                        first_shift_edge <= 1'b0;
                        sclk_prev <= sclk_sync;

                        state <= ST_TRANSFER;
                    end
                end

                // Master asserts selected chip select.
                ST_SETUP: begin
                    busy <= 1'b1;
                    CSb_OUT <= '1;
                    CSb_OUT[cs_q] <= 1'b0;

                    sclk_out <= pol_q;
                    state <= ST_TRANSFER;
                end

                ST_TRANSFER: begin
                    busy <= 1'b1;

                    // Slave transaction ends when external CS rises.
                    if (!master_q && (cs_sync == 1'b1)) begin
                        error <= 1'b1;
                        state <= ST_FINISH;

                    end else begin

                        // Master SCLK generation.
                        if (master_q) begin
                            if (div_count >= ((div_q >> 1) - 1'b1))
                                sclk_out <= ~sclk_out;
                        end

                        // Capture incoming data on the sampling edge.
                        if (sample_edge) begin
                            for (k = 0; k < DATA_LANES; k = k + 1) begin
                                if ((k < lanes_q) &&
                                    ((rx_pos + k) < length_q)) begin

                                    if (lsb_q)
                                        rx_shift[rx_pos + k] <= data_in[k];
                                    else
                                        rx_shift[length_q - 1 -
                                                 (rx_pos + k)] <= data_in[k];
                                end
                            end

                            if (next_rx_pos >= length_q) begin
                                rx_pos <= length_q;
                                final_sample_seen <= 1'b1;

                                if (!master_q || pha_q)
                                    state <= ST_FINISH;

                            end else begin
                                rx_pos <= next_rx_pos;
                            end
                        end

                        // Advance transmit group on the shift edge.
                        if (shift_edge && (tx_pos < length_q)) begin

                            // CPHA=1 launches the first group on its
                            // first leading edge; don't skip that group.
                            if (pha_q && !first_shift_edge) begin
                                first_shift_edge <= 1'b1;

                            end else begin
                                if (next_tx_pos >= length_q)
                                    tx_pos <= length_q;
                                else
                                    tx_pos <= next_tx_pos;
                            end
                        end

                        // CPHA=0 master completes the final trailing edge.
                        if (master_q && final_sample_seen && trailing_edge)
                            state <= ST_FINISH;
                    end
                end

                ST_FINISH: begin
                    busy <= 1'b0;
                    CSb_OUT <= '1;
                    sclk_out <= pol_q;

                    rx_data <= rx_shift;
                    rx_valid <= 1'b1;
                    done <= 1'b1;

                    state <= ST_IDLE;
                end

                default: begin
                    state <= ST_IDLE;
                    busy <= 1'b0;
                    CSb_OUT <= '1;
                    sclk_out <= pol_q;
                    error <= 1'b1;
                end

            endcase
        end
    end

endmodule
