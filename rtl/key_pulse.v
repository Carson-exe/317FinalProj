// Synchronise, debounce (~21 ms) and edge-detect an active-low pushbutton.
// pulse is high for one clock when the button has been pressed.
module key_pulse (
    input  wire clk,
    input  wire key_n,
    output wire pulse
);
    reg        meta = 1'b0, sync = 1'b0, state = 1'b0;
    reg [20:0] cnt  = 21'd0;
    always @(posedge clk) begin
        meta <= ~key_n;
        sync <= meta;
        if (sync == state) cnt <= 21'd0;
        else begin
            cnt <= cnt + 21'd1;
            if (&cnt) state <= sync;
        end
    end
    assign pulse = sync && !state && (&cnt);
endmodule
