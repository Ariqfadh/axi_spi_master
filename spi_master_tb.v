`timescale 1ns/1ps

module spi_master_tb;

    reg clk;
    reg reset;
    reg start;
    reg [7:0] tx_data;
    reg [15:0] clk_div_in;
    reg cpol;
    reg cpha;
    
    wire [7:0] rx_data;
    wire ready, busy, done, irq;
    wire mosi, sclk, cs;
    reg miso;

    // --- Proper SPI Slave Loopback Model ---
    reg [7:0] slave_shift_reg;
    reg sclk_prev;
    
    // FIX: Deklarasi wire harus di luar blok always
    wire sclk_rise = (sclk && !sclk_prev);
    wire sclk_fall = (!sclk && sclk_prev);
    
    always @(posedge clk or posedge reset) begin
        if (reset) begin
            miso <= 1'b0;
            slave_shift_reg <= 8'h00;
            sclk_prev <= 0; // Akan diupdate di initial
        end else begin
            sclk_prev <= sclk;
            
            if (!cs) begin
                if (cpha == 1'b0) begin
                    // Mode 0,2: Sample MOSI on leading edge
                    if ((cpol == 1'b0 && sclk_rise) || (cpol == 1'b1 && sclk_fall)) begin
                        slave_shift_reg <= {slave_shift_reg[6:0], mosi};
                    end
                    // Shift MISO on trailing edge
                    if ((cpol == 1'b0 && sclk_fall) || (cpol == 1'b1 && sclk_rise)) begin
                        miso <= slave_shift_reg[7];
                    end
                end else begin
                    // Mode 1,3: Shift MISO on leading edge
                    if ((cpol == 1'b0 && sclk_rise) || (cpol == 1'b1 && sclk_fall)) begin
                        miso <= slave_shift_reg[7];
                    end
                    // Sample MOSI on trailing edge
                    if ((cpol == 1'b0 && sclk_fall) || (cpol == 1'b1 && sclk_rise)) begin
                        slave_shift_reg <= {slave_shift_reg[6:0], mosi};
                    end
                end
            end else begin
                // CS high - Preload data loopback
                slave_shift_reg <= tx_data; 
                miso <= (cpha == 1'b0) ? tx_data[7] : 1'b0;
            end
        end
    end

    // DUT instantiation
    spi_master #(
        .DEFAULT_CLK_DIV(4)
    ) dut (
        .clk        (clk),
        .reset      (reset),
        .start      (start),
        .tx_data    (tx_data),
        .clk_div_in (clk_div_in),
        .cpol       (cpol),
        .cpha       (cpha),
        .rx_data    (rx_data),
        .ready      (ready),
        .busy       (busy),
        .done       (done),
        .irq        (irq),
        .miso       (miso),
        .mosi       (mosi),
        .sclk       (sclk),
        .cs         (cs)
    );

    // Clock generator: 100 MHz
    always #5 clk = ~clk;
    
    // Task for running test cases
    task run_test(input [7:0] data, input p_cpol, input p_cpha);
        begin
            cpol = p_cpol;
            cpha = p_cpha;
            tx_data = data;
            #20;
            @(posedge clk);
            start = 1;
            @(posedge clk);
            start = 0;
            
            wait(done);
            #20;
            $display("Mode [CPOL=%b, CPHA=%b] | Sent: 0x%h | Recv: 0x%h", p_cpol, p_cpha, data, rx_data);
            
            if (rx_data == data)
                $display(">>> Result: PASSED");
            else
                $display(">>> Result: FAILED");
            #100;
        end
    endtask

    initial begin
        $dumpfile("spi_master_tb.vcd");
        $dumpvars(0, spi_master_tb);

        clk         = 0;
        reset       = 1;
        start       = 0;
        tx_data     = 0;
        clk_div_in  = 16; // Disarankan 16 agar timing lebih aman
        cpol        = 0;
        cpha        = 0;

        #50 reset = 0;
        #50;

        $display("--- SPI All Mode Testing ---");

        run_test(8'hA5, 0, 0);
        run_test(8'h5A, 0, 1);
        run_test(8'h3C, 1, 0);
        run_test(8'hC3, 1, 1);

        $display("--- Test Finished ---");
        #200;
        $finish;
    end

endmodule