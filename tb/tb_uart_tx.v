// ============================================================================
// tb_uart_tx.v  -  PROVIDED self-checking testbench for uart_tx.v
//
// This is also the example of what "self-checking" means in this project:
// it compares the DUT against expected values and prints PASS or FAIL, so
// nobody has to read waveforms to know whether the module works.
//
// Checks:
//   1. tx idles high during and after reset.
//   2. Every byte arrives with a correct start bit, data (LSB first), and stop bit.
//   3. ready drops the cycle after a byte is accepted.
//   4. The bit period is exactly CLKS_PER_BIT clock cycles.
//   5. Bytes sent back to back are all received, in order.
//
// Run in Questa:  vlog uart_tx.v tb_uart_tx.v ; vsim -c tb_uart_tx -do "run -all"
// ============================================================================
`timescale 1ns/1ps
module tb_uart_tx;

    localparam integer CLK_HZ  = 50_000_000;
    localparam integer BAUD    = 115_200;
    localparam integer CPB     = (CLK_HZ + BAUD / 2) / BAUD;   // clocks per bit
    localparam real    TCLK_NS = 20.0;                          // 50 MHz
    localparam integer N       = 24;                            // bytes to send

    reg        clk   = 1'b0;
    reg        rst   = 1'b1;
    reg  [7:0] data  = 8'h00;
    reg        valid = 1'b0;
    wire       ready;
    wire       tx;

    always #(TCLK_NS / 2) clk = ~clk;

    uart_tx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) dut (
        .clk(clk), .rst(rst), .data(data), .valid(valid), .ready(ready), .tx(tx)
    );

    reg [7:0] msg [0:N-1];
    integer   errors = 0;
    integer   i, r, b;
    reg [7:0] rx;
    real      t0, t1;

    // ---------------- test vectors ----------------
    initial begin
        msg[0]  = 8'h00;  // first byte must be 0x00: the bit-period check below relies on it
        msg[1]  = 8'hFF;
        msg[2]  = 8'h55;
        msg[3]  = 8'hAA;
        msg[4]  = 8'h01;
        msg[5]  = 8'h80;
        msg[6]  = "B";  msg[7]  = "O";  msg[8]  = "D";  msg[9]  = "E";
        msg[10] = ",";  msg[11] = "1";  msg[12] = "0";  msg[13] = "0";
        msg[14] = "0";  msg[15] = 8'h0D; msg[16] = 8'h0A;
        for (i = 17; i < N; i = i + 1)
            msg[i] = $random;
    end

    // ---------------- sender ----------------
    initial begin
        repeat (5) @(posedge clk);
        if (tx !== 1'b1) begin
            $display("ERROR: tx is not idle-high during reset");
            errors = errors + 1;
        end
        @(negedge clk) rst = 1'b0;
        repeat (3) @(posedge clk);
        if (tx !== 1'b1 || ready !== 1'b1) begin
            $display("ERROR: after reset expected tx=1 ready=1, got tx=%b ready=%b", tx, ready);
            errors = errors + 1;
        end

        for (i = 0; i < N; i = i + 1) begin
            wait (ready === 1'b1);
            @(negedge clk);
            data  = msg[i];
            valid = 1'b1;
            @(posedge clk);          // accepted on this edge (ready was high)
            #1;
            valid = 1'b0;
            data  = 8'hXX;           // the DUT must already hold its own copy
            if (ready !== 1'b0) begin
                $display("ERROR: ready did not drop after byte %0d was accepted", i);
                errors = errors + 1;
            end
        end
    end

    // ---------------- receiver model ----------------
    initial begin
        @(negedge rst);
        for (r = 0; r < N; r = r + 1) begin
            @(negedge tx);                          // start of start bit
            repeat (CPB / 2) @(posedge clk);        // move to mid-bit
            if (tx !== 1'b0) begin
                $display("ERROR: byte %0d: start bit not low at mid-bit", r);
                errors = errors + 1;
            end
            for (b = 0; b < 8; b = b + 1) begin
                repeat (CPB) @(posedge clk);
                rx[b] = tx;
            end
            repeat (CPB) @(posedge clk);
            if (tx !== 1'b1) begin
                $display("ERROR: byte %0d: stop bit not high", r);
                errors = errors + 1;
            end
            if (rx !== msg[r]) begin
                $display("ERROR: byte %0d: expected 0x%02h, received 0x%02h", r, msg[r], rx);
                errors = errors + 1;
            end
        end

        if (errors == 0)
            $display("PASS: %0d bytes received correctly, %0d clocks per bit", N, CPB);
        else
            $display("FAIL: %0d error(s)", errors);
        $finish;
    end

    // ---------------- bit-period check ----------------
    // Byte 0 is 0x00, so tx stays low for the start bit plus 8 data bits.
    initial begin
        @(negedge rst);
        @(negedge tx); t0 = $realtime;
        @(posedge tx); t1 = $realtime;
        if (t1 - t0 != 9.0 * CPB * TCLK_NS) begin
            $display("ERROR: 9-bit low time was %0.1f ns, expected %0.1f ns",
                     t1 - t0, 9.0 * CPB * TCLK_NS);
            errors = errors + 1;
        end
    end

    // ---------------- watchdog ----------------
    initial begin
        #(20_000_000);  // 20 ms; the test needs about 2.1 ms
        $display("FAIL: timeout, transmission never completed");
        $finish;
    end

endmodule
