// Finds the -3 dB corners of a stored Bode magnitude response.
//   gmax = largest gain,  thr = gmax / sqrt(2)  (gmax * 46341 / 65536)
//   fl = first upward crossing of thr, fh = last downward crossing,
//   both linearly interpolated between the two neighbouring points.
//   fl = 0 means the response starts above thr (no low corner in the range),
//   fh = 0 means it never falls below thr (no high corner).
module corner_find (
    input  wire        clk,
    input  wire        rst,
    input  wire        start,            // pulse while busy is low
    input  wire [7:0]  n,                // number of stored points (>= 2)
    output reg  [7:0]  rd_i,             // read address, data valid in the same clock
    input  wire [15:0] rd_f,             // frequency at rd_i
    input  wire [31:0] rd_g,             // gain at rd_i
    output reg         busy,
    output reg         done,             // one clock
    output reg  [31:0] fl, fh, gmax
);
    localparam [3:0] IDLE = 0, MAX = 1, THR = 2, UP = 3, UP_PREV = 4, DIV_GO = 5,
                     DIV_WAIT = 6, DN_INIT = 7, DN = 8, DN_NEXT = 9, FIN = 10;
    reg [3:0]  state, after;
    reg [7:0]  i;
    reg [31:0] thr, g_prev, g_next;
    reg [15:0] f_prev, f_next;
    reg        up_found, dn_dir;          // dn_dir: 0 = interpolating the low corner
    reg        dv_start;
    reg [63:0] dv_num, dv_den;
    wire       dv_done, dv_busy;
    wire [63:0] dv_quot;
    reg        have_prev;

    udiv #(.W(64)) u_dv (.clk(clk), .rst(rst), .start(dv_start), .num(dv_num), .den(dv_den),
                         .busy(dv_busy), .done(dv_done), .quot(dv_quot));

    always @(posedge clk) begin
        dv_start <= 1'b0;
        done     <= 1'b0;
        if (rst) begin state <= IDLE; busy <= 1'b0; end
        else case (state)
            IDLE: if (start) begin
                busy <= 1'b1;  i <= 8'd0;  rd_i <= 8'd0;
                gmax <= 32'd0; fl <= 32'd0; fh <= 32'd0;
                state <= MAX;
            end
            MAX: begin                                   // rd_i = i this clock
                if (rd_g > gmax) gmax <= rd_g;
                if (i + 8'd1 >= n) state <= THR;
                else begin i <= i + 8'd1; rd_i <= i + 8'd1; end
            end
            THR: begin
                thr   <= (gmax * 17'd46341) >> 16;
                i     <= 8'd1;  rd_i <= 8'd0;            // read point 0 first
                state <= UP_PREV;
            end
            UP_PREV: begin                               // capture point 0
                g_prev <= rd_g;  f_prev <= rd_f;
                if (rd_g >= thr) state <= DN_INIT;       // already above: no low corner
                else begin rd_i <= 8'd1; state <= UP; end
            end
            UP: begin                                    // rd_i = i
                if (rd_g >= thr) begin                   // crossing between i-1 and i
                    g_next <= rd_g;  f_next <= rd_f;
                    dv_num <= (thr - g_prev) * (rd_f - f_prev);
                    dv_den <= rd_g - g_prev;
                    dv_start <= 1'b1;  dn_dir <= 1'b0;
                    state <= DIV_WAIT;
                end else if (i + 8'd1 >= n) state <= DN_INIT;
                else begin
                    g_prev <= rd_g;  f_prev <= rd_f;
                    i <= i + 8'd1;  rd_i <= i + 8'd1;
                end
            end
            DIV_WAIT: if (dv_done) begin
                if (!dn_dir) begin fl <= f_prev + dv_quot[31:0]; state <= DN_INIT; end
                else begin fh <= f_prev + dv_quot[31:0]; state <= FIN; end
            end
            DN_INIT: begin                               // look at the last point
                rd_i <= n - 8'd1;  i <= n - 8'd1;  state <= DN_NEXT;
            end
            DN_NEXT: begin                               // rd_i = i valid now
                g_next <= rd_g;  f_next <= rd_f;
                if (i == n - 8'd1 && rd_g >= thr) state <= FIN;      // never falls: fh = 0
                else if (i != n - 8'd1) state <= DN;
                else begin i <= i - 8'd1; rd_i <= i - 8'd1; state <= DN; end
            end
            DN: begin
                // rd_i = i. g_next/f_next hold point i+1 (below thr).
                if (rd_g >= thr) begin
                    f_prev <= rd_f;
                    dv_num <= (rd_g - thr) * (f_next - rd_f);
                    dv_den <= rd_g - g_next;
                    dv_start <= 1'b1;  dn_dir <= 1'b1;
                    state <= DIV_WAIT;
                end else if (i == 8'd0) state <= FIN;
                else begin
                    g_next <= rd_g;  f_next <= rd_f;
                    i <= i - 8'd1;  rd_i <= i - 8'd1;
                end
            end
            FIN: begin busy <= 1'b0; done <= 1'b1; state <= IDLE; end
            default: state <= IDLE;
        endcase
    end
endmodule
