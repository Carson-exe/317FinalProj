// Turns binary values into one ASCII record and feeds it to uart_tx.
//   rec_type: 0 = IV,a,b,c   1 = FIT,a,b   2 = BODE,a,b,c   3 = DONE
//             4 = ADC,a,b,c (bench check; the script just echoes it)
//             5 = HARM,a,b,c   6 = FC,a,b,c   (extra lines, the script echoes them)
// Pulse start while busy is low. The inputs are latched on that clock edge.
module ascii_formatter (
    input  wire               clk,
    input  wire               rst,
    input  wire               start,
    input  wire        [2:0]  rec_type,
    input  wire signed [31:0] val0,
    input  wire signed [31:0] val1,
    input  wire signed [31:0] val2,
    output wire               busy,
    output reg         [7:0]  data,      // to uart_tx
    output wire               valid,     // to uart_tx
    input  wire               ready      // from uart_tx
);
    localparam [2:0] IDLE = 3'd0, TAG  = 3'd1, NEXT  = 3'd2, COMMA = 3'd3,
                     CONV = 3'd4, SIGN = 3'd5, DIGIT = 3'd6, EOL   = 3'd7;

    reg [2:0]  state;
    reg [2:0]  rtype;
    reg [31:0] v0, v1, v2;
    reg [1:0]  field;       // number of values already printed
    reg [1:0]  tag_i;
    reg        neg;
    reg [31:0] bin;         // magnitude being converted
    reg [39:0] bcd;         // 10 decimal digits
    reg [5:0]  shifts;
    reg [3:0]  dig;         // digit being printed, 9 = leftmost

    // Tag text (first character in the top byte), its length, value count
    reg [31:0] tag;
    reg [1:0]  tag_last;
    reg [1:0]  nvals;
    always @(*) begin
        case (rtype)
            3'd0:    begin tag = {"IV", 16'h0000}; tag_last = 2'd1; nvals = 2'd3; end
            3'd1:    begin tag = {"FIT", 8'h00};   tag_last = 2'd2; nvals = 2'd2; end
            3'd2:    begin tag = "BODE";           tag_last = 2'd3; nvals = 2'd3; end
            3'd4:    begin tag = {"ADC", 8'h00};   tag_last = 2'd2; nvals = 2'd3; end
            3'd5:    begin tag = "HARM";           tag_last = 2'd3; nvals = 2'd3; end
            3'd6:    begin tag = {"FC", 16'h0000}; tag_last = 2'd1; nvals = 2'd3; end
            default: begin tag = "DONE";           tag_last = 2'd3; nvals = 2'd0; end
        endcase
    end

    wire [31:0] cur      = (field == 2'd0) ? v0 : (field == 2'd1) ? v1 : v2;
    wire [3:0]  cur_digit = bcd[4*dig +: 4];

    // Double dabble: add 3 to every BCD digit of 5 or more, then shift left
    reg [39:0] adj;
    integer i;
    always @(*) begin
        adj = bcd;
        for (i = 0; i < 10; i = i + 1)
            if (bcd[4*i +: 4] >= 4'd5)
                adj[4*i +: 4] = bcd[4*i +: 4] + 4'd3;
    end

    // Skip leading zeros, but always print the last digit
    reg  printed;
    wire skip = (state == DIGIT) && (cur_digit == 4'd0) && (dig != 4'd0)
                && !printed;

    assign busy  = (state != IDLE);
    assign valid = (state == TAG) || (state == COMMA) || (state == EOL) ||
                   (state == SIGN && neg) || (state == DIGIT && !skip);

    always @(*) begin
        case (state)
            TAG:     data = tag[8*(2'd3 - tag_i) +: 8];
            COMMA:   data = ",";
            SIGN:    data = "-";
            DIGIT:   data = {4'h3, cur_digit};   // 0x30 + digit
            default: data = 8'h0A;               // newline
        endcase
    end

    wire sent = valid && ready;

    always @(posedge clk) begin
        if (rst) begin
            state <= IDLE;
        end else begin
            case (state)
                IDLE: if (start) begin
                    rtype <= rec_type;
                    v0 <= val0;  v1 <= val1;  v2 <= val2;
                    field <= 2'd0;
                    tag_i <= 2'd0;
                    state <= TAG;
                end
                TAG: if (sent) begin
                    if (tag_i == tag_last) state <= NEXT;
                    else                   tag_i <= tag_i + 2'd1;
                end
                NEXT: state <= (field == nvals) ? EOL : COMMA;
                COMMA: if (sent) begin
                    neg    <= cur[31];
                    bin    <= cur[31] ? (~cur + 32'd1) : cur;
                    bcd    <= 40'd0;
                    shifts <= 6'd0;
                    state  <= CONV;
                end
                CONV: begin
                    {bcd, bin} <= {adj, bin} << 1;
                    shifts     <= shifts + 6'd1;
                    if (shifts == 6'd31) state <= SIGN;
                end
                SIGN: if (!neg || sent) begin
                    dig     <= 4'd9;
                    printed <= 1'b0;
                    state   <= DIGIT;
                end
                DIGIT: if (skip) begin
                    dig <= dig - 4'd1;
                end else if (sent) begin
                    printed <= 1'b1;
                    if (dig == 4'd0) begin
                        field <= field + 2'd1;
                        state <= NEXT;
                    end else begin
                        dig <= dig - 4'd1;
                    end
                end
                EOL: if (sent) state <= IDLE;
            endcase
        end
    end
endmodule
