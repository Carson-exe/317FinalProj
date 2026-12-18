// Bode sweep: 10 Hz up to 20 kHz, log spaced, one BODE line per point, then a
// FC line with the -3 dB corners:  FC,<f_low_Hz>,<f_high_Hz>,<max_gain_x1000>
//   f(next) = f * 10^(1/points_per_decade), kept with 16 fractional bits.
// ppd_sel (SW[3:1]): 0 = 10 per decade (default), 1 = 5, 2 = 6, 3 = 8,
//                    4 = 12, 5 = 14, 6 = 16, 7 = 20
// Each point: set the DDS, wait for the amplifier to settle, measure
// k = f/100 + 1 whole cycles (at least 10 ms), print.
//
// Harmonic mode (harm_mode = SW[0] = 1 when KEY1 is pressed): no sweep. At H2_FREQ the
// output channel (IN1) is measured twice, at the fundamental and at twice the DDS phase
// (a second DFT bin), and one line is printed: HARM,<f_Hz>,<fund_uV>,<second_uV>
// (amplitudes at the ADC pin, in microvolts, using VREF_MV).
module bode_ctrl #(
    parameter integer SETTLE_CLKS = 2_000_000,    // 40 ms after each frequency change
    parameter integer GAIN_CAL    = 1000,         // see bode_post.v
    parameter integer F_START     = 10,
    parameter integer F_STOP      = 20000,
    parameter integer H2_FREQ     = 1000,         // harmonic mode test frequency
    parameter integer VREF_MV     = 3300
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        start,
    input  wire [2:0]  ppd_sel,
    input  wire        harm_mode,
    output reg         busy,
    output wire        dac_out,
    output wire        adc_cs_n, adc_sclk, adc_din,
    input  wire        adc_dout,
    output reg         fmt_start,
    output reg  [2:0]  fmt_type,
    output reg  signed [31:0] fmt_v0, fmt_v1, fmt_v2,
    input  wire        fmt_busy
);
    localparam [4:0] IDLE = 0, SET = 1, SETTLE = 2, ARM = 3, MEAS = 4, POST = 5,
                     POSTW = 6, PRINT = 7, SEND = 8, W1 = 9, W2 = 10,
                     HA = 11, HAW = 12, PRINT_H = 13, CF_GO = 14, CF_WAIT = 15,
                     PRINT_FC = 16, PRINT_DONE = 17;

    reg  [4:0]  state, ret;
    reg  [47:0] f_q;                     // frequency, 16 fractional bits
    reg  [15:0] f_hz;
    reg  [31:0] inc;
    reg         dds_en;
    reg  [15:0] k_cycles;
    reg  [21:0] wait_cnt;
    reg         arm, post_start;
    reg         hmode, harm2, pass;
    reg  [63:0] fund_uv;
    wire [31:0] phase;

    reg [16:0] ratio;                    // 10^(1/ppd) in Q16
    always @(*) case (ppd_sel)
        3'd0: ratio = 17'd82505;  3'd1: ratio = 17'd103868;
        3'd2: ratio = 17'd96194;  3'd3: ratio = 17'd87394;
        3'd4: ratio = 17'd79399;  3'd5: ratio = 17'd77252;
        3'd6: ratio = 17'd75680;  default: ratio = 17'd73533;
    endcase

    dds_dac u_dds (.clk(clk), .rst(rst), .en(dds_en), .inc(inc), .phase(phase), .dac_out(dac_out));

    wire d_busy, d_done, p_busy, p_done;
    wire signed [47:0] sxc0, sxs0, sxc1, sxs1;
    wire signed [31:0] sc0, ss0, sc1, ss1;
    wire        [31:0] sx0, sx1;
    wire        [15:0] n0, n1;
    wire signed [31:0] gain, phs;
    wire        [47:0] mag1_full;

    bode_dsp u_dsp (.clk(clk), .rst(rst), .arm(arm), .k_cycles(k_cycles), .harm2(harm2),
        .phase_acc(phase), .busy(d_busy), .done(d_done),
        .sxc0(sxc0), .sxs0(sxs0), .sxc1(sxc1), .sxs1(sxs1),
        .sc0(sc0), .ss0(ss0), .sc1(sc1), .ss1(ss1), .sx0(sx0), .sx1(sx1), .n0(n0), .n1(n1),
        .adc_cs_n(adc_cs_n), .adc_sclk(adc_sclk), .adc_din(adc_din), .adc_dout(adc_dout));

    bode_post #(.GAIN_CAL(GAIN_CAL)) u_post (.clk(clk), .rst(rst), .start(post_start),
        .sxc0(sxc0), .sxs0(sxs0), .sxc1(sxc1), .sxs1(sxs1),
        .sc0(sc0), .ss0(ss0), .sc1(sc1), .ss1(ss1), .sx0(sx0), .sx1(sx1), .n0(n0), .n1(n1),
        .busy(p_busy), .done(p_done), .gain_x1000(gain), .phase_x10(phs), .mag1_full(mag1_full));

    // inc = f * 2^32 / 50e6 = f * 90071993 / 2^20
    wire [63:0] inc_full = f_hz * 64'd90071993;

    // ---- stored response for the corner finder (up to 80 points) ----
    reg [15:0] fmem [0:79];
    reg [23:0] gmem [0:79];
    reg [7:0]  npts;
    wire [7:0] cf_i;
    wire [15:0] cf_f = fmem[cf_i];
    wire [31:0] cf_g = {8'd0, gmem[cf_i]};
    reg        cf_start;
    wire       cf_busy, cf_done;
    wire [31:0] cf_fl, cf_fh, cf_gmax;
    corner_find u_cf (.clk(clk), .rst(rst), .start(cf_start), .n(npts), .rd_i(cf_i),
                      .rd_f(cf_f), .rd_g(cf_g), .busy(cf_busy), .done(cf_done),
                      .fl(cf_fl), .fh(cf_fh), .gmax(cf_gmax));

    // ---- amplitude in microvolts: |Z| = A*N/2 * 32767 (sine table scale), A in ADC codes,
    // so uV = A * VREF_MV * 1000 / 4096 = |Z| * VREF_MV * 1000 / (2048 * 32767 * N) ----
    localparam [63:0] KUV = VREF_MV * 1000;
    reg         hd_start;
    wire        hd_busy, hd_done;
    wire [63:0] hd_quot;
    reg  [63:0] hd_num, hd_den;
    udiv #(.W(64)) u_hd (.clk(clk), .rst(rst), .start(hd_start), .num(hd_num), .den(hd_den),
                         .busy(hd_busy), .done(hd_done), .quot(hd_quot));

    always @(posedge clk) begin
        arm        <= 1'b0;
        post_start <= 1'b0;
        fmt_start  <= 1'b0;
        cf_start   <= 1'b0;
        hd_start   <= 1'b0;
        if (rst) begin
            state  <= IDLE;
            busy   <= 1'b0;
            dds_en <= 1'b0;
            inc    <= 32'd0;
            wait_cnt <= 22'd0;
            harm2  <= 1'b0;
        end else case (state)
            IDLE: if (start) begin
                busy  <= 1'b1;
                hmode <= harm_mode;
                pass  <= 1'b0;  harm2 <= 1'b0;  npts <= 8'd0;
                f_q   <= F_START << 16;
                state <= SET;
            end
            SET: begin
                if (hmode) begin
                    f_hz  <= H2_FREQ;
                    state <= SETTLE;
                end else begin
                    f_hz <= (f_q + 48'd32768) >> 16;
                    if (((f_q + 48'd32768) >> 16) > F_STOP) begin
                        dds_en <= 1'b0;
                        state  <= (npts >= 8'd2) ? CF_GO : PRINT_DONE;
                    end else state <= SETTLE;
                end
            end
            SETTLE: begin
                if (wait_cnt == 0) begin                   // first clock in this state
                    inc      <= inc_full[51:20];
                    k_cycles <= f_hz / 16'd100 + 16'd1;
                    dds_en   <= 1'b1;
                    wait_cnt <= 22'd1;
                end else if (wait_cnt >= SETTLE_CLKS) begin
                    wait_cnt <= 22'd0;
                    state    <= ARM;
                end else wait_cnt <= wait_cnt + 22'd1;
            end
            ARM: begin arm <= 1'b1; state <= MEAS; end
            MEAS: if (d_done) begin post_start <= 1'b1; state <= POST; end
            POST: state <= POSTW;
            POSTW: if (p_done) state <= hmode ? HA : PRINT;
            // ---- sweep point ----
            PRINT: begin
                fmt_type <= 3'd2;                         // BODE,f,gain,phase
                fmt_v0   <= f_hz;
                fmt_v1   <= gain;
                fmt_v2   <= phs;
                if (npts < 8'd80) begin
                    fmem[npts] <= f_hz;
                    gmem[npts] <= gain[23:0];
                    npts       <= npts + 8'd1;
                end
                f_q      <= (f_q * ratio) >> 16;
                ret      <= SET;
                state    <= SEND;
            end
            // ---- harmonic mode: amplitude of the bin just measured ----
            HA: begin
                if (n1 == 16'd0) begin
                    hd_num <= 64'd0;  hd_den <= 64'd1;
                end else begin
                    hd_num <= {16'd0, mag1_full} * KUV;
                    hd_den <= {48'd0, n1} * 64'd67106816;      // 2048 * 32767 * N
                end
                hd_start <= 1'b1;
                state    <= HAW;
            end
            HAW: if (hd_done) begin
                if (!pass) begin
                    fund_uv <= hd_quot;
                    pass    <= 1'b1;
                    harm2   <= 1'b1;
                    state   <= ARM;                       // same frequency, second bin
                end else begin
                    fmt_type <= 3'd5;                     // HARM,f,fund_uV,second_uV
                    fmt_v0   <= f_hz;
                    fmt_v1   <= fund_uv[31:0];
                    fmt_v2   <= hd_quot[31:0];
                    ret      <= PRINT_DONE;
                    state    <= SEND;
                end
            end
            // ---- corners ----
            CF_GO: begin cf_start <= 1'b1; state <= CF_WAIT; end
            CF_WAIT: if (cf_done) state <= PRINT_FC;
            PRINT_FC: begin
                fmt_type <= 3'd6;                         // FC,f_low,f_high,max_gain_x1000
                fmt_v0   <= cf_fl;
                fmt_v1   <= cf_fh;
                fmt_v2   <= cf_gmax;
                ret      <= PRINT_DONE;
                state    <= SEND;
            end
            PRINT_DONE: begin
                dds_en   <= 1'b0;
                harm2    <= 1'b0;
                fmt_type <= 3'd3;                         // DONE
                fmt_v0 <= 0; fmt_v1 <= 0; fmt_v2 <= 0;
                ret      <= IDLE;
                state    <= SEND;
            end
            SEND: if (!fmt_busy) begin fmt_start <= 1'b1; state <= W1; end
            W1: state <= W2;
            W2: if (!fmt_busy) begin
                state <= ret;
                if (ret == IDLE) busy <= 1'b0;
            end
            default: state <= IDLE;
        endcase
    end
endmodule
