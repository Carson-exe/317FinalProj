// Turns the DFT sums into gain and phase.
//   1. Remove the DC level:  I = SXC - SX*SC/N,  Q = SS*SX/N - SXS   (Z = I + jQ)
//   2. Scale all four numbers by the same power of two so they fit the CORDIC.
//   3. CORDIC both channels: magnitude and angle.
//   4. gain_x1000 = |Z1| / |Z0| * GAIN_CAL / 1000   (GAIN_CAL = 1000 if no attenuator
//      or level shifter has to be undone), phase_x10 = (angle1 - angle0) in 0.1 degree.
module bode_post #(
    parameter integer GAIN_CAL = 1000
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        start,               // pulse while busy is low
    input  wire signed [47:0] sxc0, sxs0, sxc1, sxs1,
    input  wire signed [31:0] sc0, ss0, sc1, ss1,
    input  wire        [31:0] sx0, sx1,
    input  wire        [15:0] n0, n1,
    output reg         busy,
    output reg         done,                // one clock
    output reg  signed [31:0] gain_x1000,
    output reg  signed [31:0] phase_x10,
    output reg         [47:0] mag1_full       // |Z1| in sum units (undoes the scaling)
);
    localparam [4:0] IDLE = 0, D_SET = 1, D_GO = 2, D_WAIT = 3, D_STORE = 4,
                     NORM = 5, C0_GO = 6, C0_WAIT = 7, C1_GO = 8, C1_WAIT = 9,
                     G_GO = 10, G_WAIT = 11, FIN = 12;
    reg [4:0] state;
    reg [5:0] sh;                         // right shifts applied in NORM
    reg [1:0] idx;
    reg signed [47:0] i0, q0, i1, q1;
    reg        dv_start, cd_start;
    reg [63:0] dv_num, dv_den;
    wire       dv_busy, dv_done;
    wire [63:0] dv_quot;
    reg  signed [33:0] cx, cy;
    wire       cd_busy, cd_done;
    wire [33:0] cd_mag;
    wire signed [31:0] cd_ang;
    reg [33:0] mag0, mag1;
    reg signed [31:0] ang0, ang1;
    reg        neg;
    reg signed [47:0] corr;

    udiv #(.W(64)) u_dv (.clk(clk), .rst(rst), .start(dv_start), .num(dv_num), .den(dv_den),
                         .busy(dv_busy), .done(dv_done), .quot(dv_quot));
    cordic_vec u_cd (.clk(clk), .rst(rst), .start(cd_start), .x_in(cx), .y_in(cy),
                     .busy(cd_busy), .done(cd_done), .mag(cd_mag), .ang(cd_ang));

    // select operands for division idx: 0 = sx*sc/n, 1 = sx*ss/n (channel 0), 2, 3 = channel 1
    wire signed [32:0] a_sx  = idx[1] ? {1'b0, sx1} : {1'b0, sx0};
    wire signed [31:0] b_sel = idx[1] ? (idx[0] ? ss1 : sc1) : (idx[0] ? ss0 : sc0);
    wire signed [64:0] prod  = a_sx * b_sel;
    wire        [15:0] n_sel = idx[1] ? n1 : n0;
    wire        [63:0] prod_abs = prod[64] ? -prod[63:0] : prod[63:0];

    // normalisation: shift all four values until the largest fits in 30 bits
    function [47:0] absv(input signed [47:0] v);
        absv = v[47] ? -v : v;
    endfunction
    wire [47:0] orv = absv(i0) | absv(q0) | absv(i1) | absv(q1);

    always @(posedge clk) begin
        dv_start <= 1'b0;
        cd_start <= 1'b0;
        done     <= 1'b0;
        if (rst) begin
            state <= IDLE;
            busy  <= 1'b0;
        end else case (state)
            IDLE: if (start) begin
                busy <= 1'b1;
                idx  <= 2'd0;
                sh   <= 6'd0;
                state <= D_SET;
            end
            D_SET: begin
                if (n_sel == 16'd0) begin           // no samples: report zeros
                    gain_x1000 <= 0;  phase_x10 <= 0;
                    state <= FIN;
                end else begin
                    neg      <= prod[64];
                    dv_num   <= prod_abs;
                    dv_den   <= {48'd0, n_sel};
                    dv_start <= 1'b1;
                    state    <= D_WAIT;
                end
            end
            D_WAIT: if (dv_done) begin
                corr  <= neg ? -$signed(dv_quot[47:0]) : $signed(dv_quot[47:0]);
                state <= D_STORE;
            end
            D_STORE: begin
                case (idx)
                    2'd0: i0 <= sxc0 - corr;
                    2'd1: q0 <= corr - sxs0;
                    2'd2: i1 <= sxc1 - corr;
                    2'd3: q1 <= corr - sxs1;
                endcase
                idx <= idx + 2'd1;
                state <= (idx == 2'd3) ? NORM : D_SET;
            end
            NORM: begin
                if (orv[47:30] != 0) begin
                    i0 <= i0 >>> 1;  q0 <= q0 >>> 1;
                    i1 <= i1 >>> 1;  q1 <= q1 >>> 1;
                    sh <= sh + 6'd1;
                end else begin
                    cx <= i0[33:0];  cy <= q0[33:0];
                    cd_start <= 1'b1;
                    state <= C0_GO;
                end
            end
            C0_GO: state <= C0_WAIT;
            C0_WAIT: if (cd_done) begin
                mag0 <= cd_mag;  ang0 <= cd_ang;
                cx <= i1[33:0];  cy <= q1[33:0];
                cd_start <= 1'b1;
                state <= C1_GO;
            end
            C1_GO: state <= C1_WAIT;
            C1_WAIT: if (cd_done) begin
                mag1 <= cd_mag;  ang1 <= cd_ang;
                mag1_full <= {14'd0, cd_mag} << sh;
                // gain = mag1 * GAIN_CAL / mag0, rounded
                dv_num   <= ({30'd0, cd_mag} * GAIN_CAL) + {31'd0, mag0[33:1]};
                dv_den   <= {30'd0, mag0};
                dv_start <= (mag0 != 0);
                state    <= (mag0 != 0) ? G_WAIT : FIN;
                if (mag0 == 0) begin gain_x1000 <= 0; phase_x10 <= 0; end
            end
            G_WAIT: if (dv_done) begin
                gain_x1000 <= dv_quot[31:0];
                // phase in 0.1 degree: dz/2^32 turns * 3600, rounded
                phase_x10  <= ((($signed(ang1 - ang0)) * 64'sd3600) + 64'sd2147483648) >>> 32;
                state <= FIN;
            end
            FIN: begin
                busy  <= 1'b0;
                done  <= 1'b1;
                state <= IDLE;
            end
            default: state <= IDLE;
        endcase
    end
endmodule
