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
    input  wire        cpol,
    input  wire        cpha,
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
    // FSM states
    localparam READY = 3'b000,
               IDLE   = 3'b001,
               LEAD   = 3'b010,
               TRANSFER = 3'b011,
               FINISH  = 3'b100;
    reg [2:0] state, next_state;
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
    reg        miso_sync1;
    reg        miso_sync2;
    reg        sclk_int;


    always @(posedge clk or posedge reset) begin
        if (reset) begin
            miso_sync1 <= 1'b0;
            miso_sync2 <= 1'b0;
        end else begin
            miso_sync1 <= miso;
            miso_sync2 <= miso_sync1;
        end
    end
    // FSM states

    // Edge mapping based on CPOL/CPHA
    assign leading_edge_is_posedge  = (cpol == 1'b0);   // if idle low, leading is rising
    assign trailing_edge_is_posedge = (cpol == 1'b1);   // if idle high, trailing is rising

    // For CPHA=0: sample on leading, shift on trailing
    // For CPHA=1: shift on leading, sample on trailing
    assign sample_on_posedge = (cpha == 1'b0) ? leading_edge_is_posedge  : ~leading_edge_is_posedge;
    assign shift_on_posedge  = (cpha == 1'b0) ? trailing_edge_is_posedge : leading_edge_is_posedge;

    // Clock Divider with explicit edge pulses

    // Blok Divider kamu dengan sedikit penyesuaian
    always @(posedge clk or posedge reset) begin
        if (reset) begin
            clk_cnt <= 0;
            sclk_int <= cpol; // Gunakan internal reg
            {sclk_rise_pulse, sclk_fall_pulse} <= 2'b00;
        end else if (state == TRANSFER || state == LEAD) begin 
            if (clk_cnt >= (clk_div_reg/2 - 1)) begin 
                clk_cnt <= 0;
                sclk_rise_pulse <= (sclk_int == 1'b0);
                sclk_fall_pulse <= (sclk_int == 1'b1);
                sclk_int <= ~sclk_int;
            end else begin
                clk_cnt <= clk_cnt + 1;
                {sclk_rise_pulse, sclk_fall_pulse} <= 2'b00;
            end
        end else begin
            clk_cnt <= 0;
            sclk_int <= cpol;
            {sclk_rise_pulse, sclk_fall_pulse} <= 2'b00;
        end
    end

    always @(posedge clk) begin
        if (reset) sclk <= cpol;
        else       sclk <= sclk_int;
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
                        clk_div_reg <= (clk_div_in == 0) ? DEFAULT_CLK_DIV : clk_div_in; 
                        mosi        <= (cpha == 1'b0) ? tx_data[7] : 1'b0;
                        
                        // For CPHA=1, MOSI will be set on the first clock edge in TRANSFER state
                        
                        $display("[SPI_MASTER] Start received: TX=0x%02h, CLK_DIV=%d", tx_data, clk_div_in);
                    end
                end

                LEAD: begin
                    busy <= 1;
                    cs   <= 0;
                    
                    if (sclk_rise_pulse || sclk_fall_pulse) begin
                        sclk_en <= 1;
                        
                        // CPHA=1: shift first bit
                        if (cpha == 1'b1) begin
                            mosi     <= tx_shift[7];
                            tx_shift <= {tx_shift[6:0], 1'b0};
                        end
                        // CPHA=0: sample first bit (use sync1 to compensate for one less cycle)
                        else begin
                            rx_shift <= {rx_shift[6:0], miso_sync1};
                            bit_cnt  <= bit_cnt - 1;
                        end
                    end
                end

                TRANSFER: begin
                    if (sclk_rise_pulse) begin
                        if (sample_on_posedge) begin // Mode 0, 2
                            rx_shift <= {rx_shift[6:0], miso_sync2};
                            bit_cnt  <= bit_cnt - 1;
                        end
                        if (shift_on_posedge) begin // Mode 1, 3
                            mosi     <= tx_shift[7];
                            tx_shift <= {tx_shift[6:0], 1'b0};
                        end
                    end
                    if (sclk_fall_pulse) begin
                        if (!sample_on_posedge) begin // Mode 1, 3
                            rx_shift <= {rx_shift[6:0], miso_sync2};
                            bit_cnt  <= bit_cnt - 1;
                        end
                        if (!shift_on_posedge) begin // Mode 0, 2
                            if (bit_cnt > 0) begin // Jangan geser bit ke-9
                                mosi     <= tx_shift[7];
                                tx_shift <= {tx_shift[6:0], 1'b0};
                            end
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
            IDLE:     if (start) next_state = LEAD;
            LEAD:     if (sclk_rise_pulse || sclk_fall_pulse) next_state = TRANSFER;
            TRANSFER: begin
                    if (bit_cnt == 0 && (sclk_rise_pulse || sclk_fall_pulse)) 
                        next_state = FINISH;
                    else 
                        next_state = TRANSFER;
                end
            FINISH:   next_state = READY;
            default:  next_state = READY;
        endcase
    end

endmodule