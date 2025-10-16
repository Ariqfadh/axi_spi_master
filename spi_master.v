`timescale 1ps/1ps

module spi_master #(
    parameter DEFAULT_CLK_DIV = 4
)(
    input  wire        clk,
    input  wire        reset,

    // Control interface
    input  wire        start,
    input  wire [7:0]  tx_data,
    input  wire [15:0] clk_div_in,
    input  wire        cpol,   // 0: idle low, 1: idle high
    input  wire        cpha,   // 0: sample on leading, 1: sample on trailing
    output reg  [7:0]  rx_data,
    output reg         ready,
    output reg         busy,
    output reg         done,
    output reg         irq,

    // SPI signals
    input  wire        miso,
    output reg         mosi,
    output reg         sclk,
    output reg         cs
);

    // Internal signals
    reg [7:0]  tx_shift;
    reg [7:0]  rx_shift;
    reg [3:0]  bit_cnt;
    reg [15:0] clk_cnt;
    reg [15:0] clk_div_reg;  // holds active divider
    reg        sclk_en;
    reg        sclk_rise_pulse;
    reg        sclk_fall_pulse;
    wire       leading_edge_is_posedge;
    wire       trailing_edge_is_posedge;
    wire       sample_on_posedge;
    wire       shift_on_posedge;

    // FSM states
    localparam READY    = 2'b00,
               IDLE     = 2'b01,
               TRANSFER = 2'b10,
               FINISH   = 2'b11;

    reg [1:0] state, next_state;

    // Edge mapping based on CPOL/CPHA
    assign leading_edge_is_posedge  = (cpol == 1'b0);   // if idle low, leading is rising
    assign trailing_edge_is_posedge = (cpol == 1'b1);   // if idle high, trailing is rising

    // For CPHA=0: sample on leading, shift on trailing
    // For CPHA=1: shift on leading, sample on trailing
    assign sample_on_posedge = (cpha == 1'b0) ? leading_edge_is_posedge  : ~leading_edge_is_posedge;
    assign shift_on_posedge  = (cpha == 1'b0) ? trailing_edge_is_posedge : leading_edge_is_posedge;

    // Clock Divider with explicit edge pulses
    always @(posedge clk or posedge reset) begin
        if (reset) begin
            clk_cnt          <= 0;
            sclk             <= cpol;
            sclk_rise_pulse  <= 1'b0;
            sclk_fall_pulse  <= 1'b0;
        end else if (sclk_en) begin
            if (clk_cnt == (clk_div_reg/2 - 1)) begin
                clk_cnt <= 0;
                // generate edge pulses based on current level before toggle
                if (sclk == 1'b0) begin
                    sclk_rise_pulse <= 1'b1;
                    sclk_fall_pulse <= 1'b0;
                end else begin
                    sclk_rise_pulse <= 1'b0;
                    sclk_fall_pulse <= 1'b1;
                end
                sclk <= ~sclk;
            end else begin
                clk_cnt <= clk_cnt + 1;
                sclk_rise_pulse <= 1'b0;
                sclk_fall_pulse <= 1'b0;
            end
        end else begin
            clk_cnt          <= 0;
            sclk             <= cpol; // idle level depends on CPOL
            sclk_rise_pulse  <= 1'b0;
            sclk_fall_pulse  <= 1'b0;
        end
    end

    // State machine
    always @(posedge clk or posedge reset) begin
        if (reset) begin
            state       <= READY;
            ready       <= 1;
            busy        <= 0;
            done        <= 0;
            irq         <= 0;
            cs          <= 1;
            mosi        <= 0;
            rx_data     <= 0;
            tx_shift    <= 0;
            rx_shift    <= 0;
            bit_cnt     <= 0;
            sclk_en     <= 0;
            clk_div_reg <= DEFAULT_CLK_DIV;
        end else begin
            state <= next_state;

            // Default: clear interrupt unless asserted in FINISH
            irq <= 0;

            case (state)
                READY: begin
                    ready <= 1;
                    busy  <= 0;
                    done  <= 0;
                    cs    <= 1;
                end

                IDLE: begin
                    ready <= 0;
                    busy  <= 0;
                    done  <= 0;
                    cs    <= 1;
                    sclk_en <= 0;
                    if (start) begin
                        busy        <= 1;
                        cs          <= 0;
                        tx_shift    <= tx_data;
                        rx_shift    <= 0;
                        bit_cnt     <= 8;
                        sclk_en     <= 1;
                        clk_div_reg <= (clk_div_in == 0) ? DEFAULT_CLK_DIV : clk_div_in; 
                        // For CPHA=0, present first MOSI bit before the first leading edge
                        if (cpha == 1'b0) begin
                            mosi     <= tx_data[7];
                        end
                        $display("[SPI_MASTER] Start received: TX=0x%02h, CLK_DIV=%d", tx_data, clk_div_in);
                    end
                end

                TRANSFER: begin
                    busy <= 1;
                    // Use explicit edge pulses to avoid ambiguity
                    if (sclk_rise_pulse) begin
                        if (shift_on_posedge) begin
                            mosi     <= tx_shift[7];
                            tx_shift <= {tx_shift[6:0], 1'b0};
                        end
                        if (sample_on_posedge) begin
                            rx_shift <= {rx_shift[6:0], miso};
                            if (bit_cnt > 0) bit_cnt <= bit_cnt - 1;
                        end
                    end
                    if (sclk_fall_pulse) begin
                        if (!shift_on_posedge) begin
                            mosi     <= tx_shift[7];
                            tx_shift <= {tx_shift[6:0], 1'b0};
                        end
                        if (!sample_on_posedge) begin
                            rx_shift <= {rx_shift[6:0], miso};
                            if (bit_cnt > 0) bit_cnt <= bit_cnt - 1;
                        end
                    end
                end

                FINISH: begin
                    busy    <= 0;
                    done    <= 1;
                    cs      <= 1;
                    sclk_en <= 0;
                    rx_data <= rx_shift;
                    irq     <= 1; 
                    $display("[SPI_MASTER] Transfer done: RX=0x%02h", rx_shift);
                end
            endcase
        end
    end

    // Next-state logic
    always @(*) begin
        next_state = state;
        case (state)
            READY:    next_state = IDLE;
            IDLE:     if (start) next_state = TRANSFER;
            TRANSFER: if (bit_cnt == 0 && sclk == cpol && clk_cnt == 0)
                        next_state = FINISH;
            FINISH:   next_state = READY;
        endcase
    end

endmodule