// MOSFET curve tracer.
//   1. Step the gate PWM duty up from 0, wait for the RC filter to settle,
//      average 3 ADC channels (IN0 = VG, IN1 = VS, IN2 = drain divider).
//   2. VGS = VG - VS, ID = VS / Rsense, VDS = K_VD*VD_pin - VS, all fixed point.
//   3. Stop and drop the gate to 0 as soon as ID exceeds IMAX_UA.
//   4. Fit Vt and Kn (iv_fit), then print IV lines, a FIT line and DONE.
// Points are kept in memory so the saturation flag can use the fitted Vt.
module curve_tracer #(
    parameter integer STEPS        = 64,
    parameter integer DUTY_STEP    = 4,           // duty = step * DUTY_STEP (max 252)
    parameter integer SETTLE_CLKS  = 5_000_000,   // 100 ms at 50 MHz, see README
    parameter integer VREF_MV      = 3300,        // ADC reference, measure it
    parameter integer RSENSE_MOHM  = 22000,       // source resistor in milliohms
    parameter integer K_VD         = 2,           // drain divider ratio (VD = K_VD * pin)
    parameter integer IMAX_UA      = 20000,       // team I_max
    parameter integer IMIN_UA      = 200          // team minimum fit current
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        start,          // pulse
    input  wire        fast,           // 1 = settle time / 8 (fast sweep)
    output reg         busy,
    output reg  [7:0]  duty,
    // ADC averager
    output reg         adc_start,
    input  wire        adc_busy,
    input  wire        adc_done,
    input  wire [15:0] sum0, sum1, sum2,
    // formatter
    output reg         fmt_start,
    output reg  [2:0]  fmt_type,
    output reg  signed [31:0] fmt_v0, fmt_v1, fmt_v2,
    input  wire        fmt_busy
);
    localparam [4:0]
        IDLE = 0, SETTLE = 1, ADC_GO = 2, ADC_WAIT = 3, DIV_GO = 4, DIV_WAIT = 5,
        STORE = 6, FIT_GO = 7, FIT_WAIT = 8, P_ADDR = 9, P_W0 = 10, P_W1 = 11,
        P_IV = 12, P_SEND = 13, P_WAIT1 = 14, P_WAIT2 = 15, P_FIT = 16,
        P_DONE = 17, P_NEXT = 18;

    reg [4:0]  state, ret;                   // ret: where P_SEND goes next
    reg [6:0]  step;
    reg [6:0]  n_pts;
    reg [26:0] wait_cnt;
    reg        over;

    // ---- measurement arithmetic -------------------------------------------
    reg  [15:0] s0, s1, s2;
    localparam signed [20:0] VREF_S = VREF_MV;
    localparam signed [20:0] KVD_S  = K_VD;
    wire signed [20:0] s0s = {5'd0, s0};
    wire signed [20:0] s1s = {5'd0, s1};
    wire signed [20:0] s2s = {5'd0, s2};
    wire signed [20:0] d_gs  = s0s - s1s;                 // sum counts, 16x scale
    wire signed [41:0] p_gs  = d_gs * VREF_S;
    wire signed [41:0] r_gs  = (p_gs + 42'sd32768) >>> 16;   // mV
    wire signed [20:0] d_ds  = KVD_S * s2s - s1s;
    wire signed [41:0] p_ds  = d_ds * VREF_S;
    wire signed [41:0] r_ds  = (p_ds + 42'sd32768) >>> 16;   // mV

    localparam [47:0] DEN = RSENSE_MOHM * 1024;
    localparam [47:0] KID = VREF_MV * 15625;
    reg         dv_start;
    wire        dv_busy, dv_done;
    wire [47:0] dv_quot;
    reg  [47:0] dv_num;
    udiv #(.W(48)) u_dv (.clk(clk), .rst(rst), .start(dv_start), .num(dv_num),
                         .den(DEN), .busy(dv_busy), .done(dv_done), .quot(dv_quot));

    // ---- point memory (one synchronous read port) -------------------------
    reg [51:0] mem [0:63];
    reg [5:0]  p_addr;                       // printer's read address
    wire [5:0] fit_addr;
    wire       fit_busy;
    wire [5:0] rd_addr = fit_busy ? fit_addr : p_addr;
    reg [51:0] rd_q;
    always @(posedge clk) rd_q <= mem[rd_addr];

    wire signed [15:0] q_vgs = rd_q[51:36];
    wire        [19:0] q_id  = rd_q[35:16];
    wire signed [15:0] q_vds = rd_q[15:0];

    reg         fit_start;
    wire        fit_done, fit_ok;
    wire signed [31:0] fit_vt;
    wire        [31:0] fit_kn;
    reg         have_fit;
    reg  signed [31:0] vt_use;
    reg         [31:0] kn_use;

    iv_fit u_fit (
        .clk(clk), .rst(rst), .start(fit_start), .n_pts(n_pts), .imin(IMIN_UA[19:0]),
        .rd_addr(fit_addr), .rd_vgs(q_vgs), .rd_id(q_id), .rd_vds(q_vds),
        .busy(fit_busy), .done(fit_done), .ok(fit_ok), .vt_mv(fit_vt), .kn(fit_kn));

    // saturation flag for printing: VGS > Vt and VDS >= VGS - Vt
    wire signed [31:0] vov = $signed(q_vgs) - vt_use;
    wire sat = (vov > 0) && ($signed(q_vds) >= vov);

    wire [26:0] settle_len = fast ? (SETTLE_CLKS >> 3) : SETTLE_CLKS;

    always @(posedge clk) begin
        adc_start <= 1'b0;
        dv_start  <= 1'b0;
        fit_start <= 1'b0;
        fmt_start <= 1'b0;
        if (rst) begin
            state <= IDLE;
            busy  <= 1'b0;
            duty  <= 8'd0;
        end else case (state)
            IDLE: begin
                duty <= 8'd0;
                if (start) begin
                    busy <= 1'b1;  step <= 7'd0;  over <= 1'b0;
                    wait_cnt <= 0;  state <= SETTLE;
                end
            end
            SETTLE: begin                               // duty already set
                if (wait_cnt >= settle_len) begin
                    wait_cnt <= 0;
                    state    <= ADC_GO;
                end else wait_cnt <= wait_cnt + 27'd1;
            end
            ADC_GO: if (!adc_busy) begin
                adc_start <= 1'b1;
                state     <= ADC_WAIT;
            end
            ADC_WAIT: if (adc_done) begin
                s0 <= sum0;  s1 <= sum1;  s2 <= sum2;
                state <= DIV_GO;
            end
            DIV_GO: begin
                // ID_uA = sum1 * VREF_MV * 15625 / (RSENSE_MOHM * 1024), rounded
                dv_num   <= {32'd0, s1} * KID + (DEN >> 1);
                dv_start <= 1'b1;
                state    <= DIV_WAIT;
            end
            DIV_WAIT: if (dv_done) begin
                mem[step[5:0]] <= {r_gs[15:0],
                                   (dv_quot > 48'hFFFFF) ? 20'hFFFFF : dv_quot[19:0],
                                   r_ds[15:0]};
                if (dv_quot > IMAX_UA) over <= 1'b1;
                state <= STORE;
            end
            STORE: begin
                step <= step + 7'd1;
                if (over || step + 7'd1 >= STEPS) begin
                    duty  <= 8'd0;                      // protect the part
                    n_pts <= step + 7'd1;
                    state <= FIT_GO;
                end else begin
                    duty  <= (step + 7'd1) * DUTY_STEP;
                    state <= SETTLE;
                end
            end
            FIT_GO: begin fit_start <= 1'b1; state <= FIT_WAIT; end
            FIT_WAIT: if (fit_done) begin
                have_fit <= fit_ok;
                vt_use   <= fit_ok ? fit_vt : 32'sd0;
                kn_use   <= fit_ok ? fit_kn : 32'd0;
                step     <= 7'd0;
                state    <= P_ADDR;
            end
            // ---- print every point ----
            P_ADDR: begin p_addr <= step[5:0]; state <= P_W0; end
            P_W0: state <= P_W1;
            P_W1: state <= P_IV;
            P_IV: begin
                fmt_type <= 3'd0;
                fmt_v0   <= q_vgs;
                fmt_v1   <= $signed({12'd0, q_id});
                fmt_v2   <= sat ? 32'sd1 : 32'sd0;
                ret      <= P_NEXT;
                state    <= P_SEND;
            end
            P_NEXT: begin
                step <= step + 7'd1;
                state <= (step + 7'd1 >= n_pts) ? P_FIT : P_ADDR;
            end
            P_FIT: begin
                fmt_type <= 3'd1;
                fmt_v0   <= vt_use;
                fmt_v1   <= kn_use;
                fmt_v2   <= 32'sd0;
                ret      <= P_DONE;
                state    <= P_SEND;
            end
            P_DONE: begin
                fmt_type <= 3'd3;
                fmt_v0 <= 0; fmt_v1 <= 0; fmt_v2 <= 0;
                ret      <= IDLE;
                state    <= P_SEND;
            end
            P_SEND: if (!fmt_busy) begin
                fmt_start <= 1'b1;
                state     <= P_WAIT1;
            end
            P_WAIT1: state <= P_WAIT2;
            P_WAIT2: if (!fmt_busy) begin
                state <= ret;
                if (ret == IDLE) busy <= 1'b0;          // after DONE is out
            end
            default: state <= IDLE;
        endcase
    end
endmodule
