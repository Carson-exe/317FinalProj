// Least-squares fit of sqrt(ID) against VGS:  sqrt(ID) = m*VGS + b
//   Vt = -b/m          Kn = 2*m^2      (ID = Kn/2 * (VGS - Vt)^2)
//
// Units: VGS in mV, ID in uA. y = sqrt(ID * 2^16) = 256 * sqrt(ID in uA),
// so the integer square root keeps 8 fractional bits.
//   M  = m * 2^16  (in y per mV)
//   Vt = (M*Sx - Sy*2^16) / (N*M)                         [mV]
//   Kn = 2 * (M/2^16/256)^2 * 1e6 = M^2 * 15625 / 2^41    [uA/V^2]
//
// Two passes over the stored points (read through a 1-clock memory port):
//   pass 0: points with ID >= imin and VDS >= VGS (certainly saturated)
//   pass 1: points with ID >= imin, VGS > Vt0 and VDS >= VGS - Vt0
// If pass 1 cannot run (fewer than 3 points), the pass 0 result is kept.
module iv_fit (
    input  wire               clk,
    input  wire               rst,
    input  wire               start,       // pulse while busy is low
    input  wire        [6:0]  n_pts,       // number of stored points
    input  wire        [19:0] imin,        // minimum fit current, uA
    output reg         [5:0]  rd_addr,
    input  wire signed [15:0] rd_vgs,      // mV, valid 2 clocks after rd_addr
    input  wire        [19:0] rd_id,       // uA
    input  wire signed [15:0] rd_vds,      // mV
    output reg                busy,
    output reg                done,        // one clock
    output reg                ok,          // result valid (read with done)
    output reg  signed [31:0] vt_mv,
    output reg         [31:0] kn           // uA per V^2
);
    localparam [4:0]
        IDLE = 0,  ADDR = 1,  WAIT = 2,  EVAL = 3,  SQ_GO = 4,  SQ_WAIT = 5,
        ACC = 6,   CALC1 = 7, CALC2 = 8, DIV1_GO = 9, DIV1_WAIT = 10,
        CALC3 = 11, CALC3B = 12, DIV2_GO = 13, DIV2_WAIT = 14,
        CALC4 = 15, CALC5 = 16, PASS_END = 17, FAIL = 18;

    reg [4:0]  state;
    reg        pass;
    reg [6:0]  idx;
    reg [7:0]  n;                       // points used in this pass
    reg [19:0] sx;
    reg [23:0] sy;
    reg [31:0] sxx;
    reg [39:0] sxy;
    reg [47:0] a_prod, b_prod;
    reg [43:0] dn_prod, sx2;
    reg [31:0] m;
    reg [63:0] v_abs;
    reg        v_neg;
    reg [39:0] nm;
    reg [63:0] mm;
    reg signed [31:0] vt_p0;
    reg        [31:0] kn_p0;
    reg        have_p0;
    reg        [15:0] y;

    // Which points are used in this pass
    wire signed [31:0] vgs32 = rd_vgs;
    wire signed [31:0] vds32 = rd_vds;
    wire signed [31:0] vov   = vgs32 - vt_p0;
    wire sel0 = (rd_id >= imin) && (vgs32 > 0) && (vds32 >= vgs32);
    wire sel1 = (rd_id >= imin) && (vgs32 > vt_p0) && (vgs32 > 0) && (vds32 >= vov);
    wire sel  = pass ? sel1 : sel0;

    wire [14:0] id_c = (rd_id > 20'd32767) ? 15'd32767 : rd_id[14:0];

    // helpers
    reg         sq_start, dv_start;
    reg  [63:0] dv_num, dv_den;
    wire        sq_busy, sq_done, dv_busy, dv_done;
    wire [15:0] sq_root;
    wire [63:0] dv_quot;

    isqrt32 u_sq (.clk(clk), .rst(rst), .start(sq_start), .x({1'b0, id_c, 16'd0}),
                  .busy(sq_busy), .done(sq_done), .root(sq_root));
    udiv #(.W(64)) u_dv (.clk(clk), .rst(rst), .start(dv_start), .num(dv_num), .den(dv_den),
                  .busy(dv_busy), .done(dv_done), .quot(dv_quot));

    wire [63:0] mx     = m * sx;                  // 32 x 20
    wire [63:0] sy16   = {24'd0, sy, 16'd0};
    wire        v_lt   = mx < sy16;

    always @(posedge clk) begin
        sq_start <= 1'b0;
        dv_start <= 1'b0;
        done     <= 1'b0;
        if (rst) begin
            state <= IDLE;
            busy  <= 1'b0;
            ok    <= 1'b0;
        end else case (state)
            IDLE: if (start) begin
                busy <= 1'b1;  ok <= 1'b0;
                pass <= 1'b0;  have_p0 <= 1'b0;
                idx  <= 7'd0;  n <= 8'd0;
                sx <= 0; sy <= 0; sxx <= 0; sxy <= 0;
                vt_p0 <= 32'sd0;  kn_p0 <= 32'd0;
                state <= (n_pts == 0) ? FAIL : ADDR;
            end
            ADDR: begin rd_addr <= idx[5:0]; state <= WAIT; end
            WAIT: state <= EVAL;
            EVAL: begin
                if (sel) begin
                    sq_start <= 1'b1;
                    state    <= SQ_GO;
                end else begin
                    idx   <= idx + 7'd1;
                    state <= (idx + 7'd1 >= n_pts) ? CALC1 : ADDR;
                end
            end
            SQ_GO: state <= SQ_WAIT;
            SQ_WAIT: if (sq_done) begin
                y     <= sq_root;
                state <= ACC;
            end
            ACC: begin
                n   <= n + 8'd1;
                sx  <= sx  + vgs32[19:0];
                sy  <= sy  + y;
                sxx <= sxx + vgs32[15:0] * vgs32[15:0];
                sxy <= sxy + vgs32[15:0] * y;
                idx   <= idx + 7'd1;
                state <= (idx + 7'd1 >= n_pts) ? CALC1 : ADDR;
            end
            CALC1: begin
                a_prod  <= n * sxy;
                b_prod  <= sx * sy;
                dn_prod <= n * sxx;
                sx2     <= sx * sx;
                state   <= CALC2;
            end
            CALC2: begin
                if (n < 8'd3 || a_prod <= b_prod || dn_prod <= sx2) begin
                    state <= PASS_END;
                    ok    <= 1'b0;
                end else begin
                    dv_num   <= {16'd0, a_prod - b_prod} << 16;
                    dv_den   <= {20'd0, dn_prod - sx2};
                    dv_start <= 1'b1;
                    state    <= DIV1_GO;
                end
            end
            DIV1_GO: state <= DIV1_WAIT;
            DIV1_WAIT: if (dv_done) begin
                m <= dv_quot[31:0];
                if (dv_quot[63:32] != 0 || dv_quot[31:0] == 0) begin
                    ok <= 1'b0;  state <= PASS_END;
                end else state <= CALC3;
            end
            CALC3: begin
                nm    <= n * m;
                v_neg <= v_lt;
                v_abs <= v_lt ? (sy16 - mx) : (mx - sy16);
                state <= CALC3B;
            end
            CALC3B: begin
                dv_num   <= v_abs + {25'd0, nm[39:1]};      // rounded
                dv_den   <= {24'd0, nm};
                dv_start <= 1'b1;
                state    <= DIV2_GO;
            end
            DIV2_GO: state <= DIV2_WAIT;
            DIV2_WAIT: if (dv_done) begin
                vt_mv <= v_neg ? -$signed(dv_quot[31:0]) : $signed(dv_quot[31:0]);
                state <= CALC4;
            end
            CALC4: begin mm <= m * m; state <= CALC5; end
            CALC5: begin
                kn    <= (mm * 64'd15625 + 64'h0000_0100_0000_0000) >> 41;
                ok    <= 1'b1;
                state <= PASS_END;
            end
            PASS_END: begin
                if (!pass) begin
                    if (ok) begin
                        have_p0 <= 1'b1;
                        vt_p0   <= vt_mv;
                        kn_p0   <= kn;
                        pass    <= 1'b1;
                        idx <= 7'd0;  n <= 8'd0;
                        sx <= 0; sy <= 0; sxx <= 0; sxy <= 0;
                        state <= ADDR;
                    end else state <= FAIL;
                end else begin
                    if (!ok) begin                  // keep the pass 0 answer
                        vt_mv <= vt_p0;
                        kn    <= kn_p0;
                        ok    <= 1'b1;
                    end
                    busy  <= 1'b0;
                    done  <= 1'b1;
                    state <= IDLE;
                end
            end
            FAIL: begin
                ok    <= 1'b0;
                vt_mv <= 32'sd0;
                kn    <= 32'd0;
                busy  <= 1'b0;
                done  <= 1'b1;
                state <= IDLE;
            end
            default: state <= IDLE;
        endcase
    end
endmodule
