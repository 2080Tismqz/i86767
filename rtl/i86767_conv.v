// SPDX-License-Identifier: AGPL-3.0-only
// i86767_conv.v - IEEE-754 80-bit Extended Precision Format Converter (rev 2.4 slim)
// Supports FP32, FP64, INT16/32/64, and 18-digit Packed BCD80 <-> FP80
// rev 2.4: all wide variable shifters / CLZ replaced by serial shift-by-1/8 loops,
//          single shared 64-bit negator, single shared rounding adder.
`timescale 1ns/1ps

module i86767_conv (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire [3:0]  op,
    input  wire [1:0]  rc,       // 00=RN, 01=-Inf, 10=+Inf, 11=RZ
    input  wire [79:0] in_data,
    output reg  [79:0] out_data,
    output reg         done,
    output reg         flag_ie,
    output reg         flag_oe,
    output reg         flag_ue,
    output reg         flag_pe
);

`include "i86767_pkg.vh"

localparam [3:0]
    CONV_FP32_TO_FP80  = 4'd0,
    CONV_FP64_TO_FP80  = 4'd1,
    CONV_INT16_TO_FP80 = 4'd2,
    CONV_INT32_TO_FP80 = 4'd3,
    CONV_INT64_TO_FP80 = 4'd4,
    CONV_BCD80_TO_FP80 = 4'd5,
    CONV_FP80_TO_FP32  = 4'd6,
    CONV_FP80_TO_FP64  = 4'd7,
    CONV_FP80_TO_INT16 = 4'd8,
    CONV_FP80_TO_INT32 = 4'd9,
    CONV_FP80_TO_INT64 = 4'd10,
    CONV_FP80_TO_BCD80 = 4'd11;

// IEEE rounding increment decision
function automatic round_inc(
    input       sign,
    input [1:0] round_mode,
    input       lsb,
    input       g,
    input       r,
    input       s
);
    reg inexact;
    begin
        inexact = g | r | s;
        case (round_mode)
            2'b00: round_inc = g & (r | s | lsb); // Round to nearest even
            2'b01: round_inc = sign & inexact;    // Toward -Inf
            2'b10: round_inc = (~sign) & inexact; // Toward +Inf
            2'b11: round_inc = 1'b0;              // Toward 0
        endcase
    end
endfunction

localparam [3:0]
    S_IDLE     = 4'd0,
    S_NORM64   = 4'd1,
    S_BCD_IN   = 4'd2,
    S_BCD_OUT  = 4'd3,
    S_INT_SHR  = 4'd4,
    S_INT_RND  = 4'd5,
    S_INT_FIN  = 4'd6,
    S_FP_NORM  = 4'd7,
    S_FP_SHR   = 4'd8,
    S_FP_OUT   = 4'd9;

reg [3:0]  state;
reg [3:0]  cur_op;
reg [1:0]  cur_rc;
reg        cur_sign;
reg [15:0] cur_exp;    // signed/extended exponent
reg [63:0] cur_mag;
reg [79:0] bcd_shift;
reg [71:0] bcd_digits; // 18 * 4 bits
reg [6:0]  cnt;
reg        cur_inexact;
reg        cur_g, cur_r, cur_s;

// Combinational helpers for FP80 unpacking
wire        in80_sign = in_data[79];
wire [14:0] in80_exp  = in_data[78:64];
wire [63:0] in80_sig  = in_data[63:0];

// Helper wires for FP32 unpacking
wire        f32_sign = in_data[31];
wire [7:0]  f32_exp  = in_data[30:23];
wire [22:0] f32_frac = in_data[22:0];

// Helper wires for FP64 unpacking
wire        f64_sign = in_data[63];
wire [10:0] f64_exp  = in_data[62:52];
wire [51:0] f64_frac = in_data[51:0];

// FP80 -> FP32/FP64 working registers
reg        fp_sign_r;
reg [15:0] fp_exp_r;
reg [63:0] fp_sig_r;
reg        fp_special_r;
reg [79:0] fp_special_val_r;
reg        fp_stk;
reg        fp_shr_done;

integer j;
reg [71:0] dd_next;

// ---------------------------------------------------------------------------
// Shared datapath primitives
// ---------------------------------------------------------------------------
// Shared 64-bit negator (INT->FP80 input magnitude and FP80->INT output two's complement)
wire [63:0] int_sel_val = (op == CONV_INT16_TO_FP80) ? {in_data[15:0], 48'd0} :
                          (op == CONV_INT32_TO_FP80) ? {in_data[31:0], 32'd0} :
                                                       in_data[63:0];
wire        neg_use_in  = (state == S_IDLE);
wire [63:0] neg_src     = neg_use_in ? int_sel_val : cur_mag;
wire [63:0] neg_val     = ~neg_src + 64'd1;

// Shared rounding adder for FP80 -> INT
wire        int_inc     = round_inc(cur_sign, cur_rc, cur_mag[0], cur_g, cur_r, cur_s);
wire [64:0] int_rounded = {1'b0, cur_mag} + {64'd0, int_inc};

// FP80 -> INT classification (start cycle)
wire signed [17:0] in_unb = (in80_exp == 15'd0) ? -18'sd16382 : ($signed({3'd0, in80_exp}) - 18'sd16383);

always @(posedge clk) begin
    if (!rst_n) begin
        state       <= S_IDLE;
        out_data    <= 80'd0;
        done        <= 1'b0;
        flag_ie     <= 1'b0;
        flag_oe     <= 1'b0;
        flag_ue     <= 1'b0;
        flag_pe     <= 1'b0;
        cur_op      <= 4'd0;
        cur_rc      <= 2'd0;
        cur_sign    <= 1'b0;
        cur_exp     <= 16'd0;
        cur_mag     <= 64'd0;
        bcd_shift   <= 80'd0;
        bcd_digits  <= 72'd0;
        cnt         <= 7'd0;
        cur_inexact <= 1'b0;
        cur_g       <= 1'b0;
        cur_r       <= 1'b0;
        cur_s       <= 1'b0;
        fp_sign_r   <= 1'b0;
        fp_exp_r    <= 16'd0;
        fp_sig_r    <= 64'd0;
        fp_special_r <= 1'b0;
        fp_special_val_r <= 80'd0;
        fp_stk      <= 1'b0;
        fp_shr_done <= 1'b0;
    end else begin
        done <= 1'b0;

        case (state)
        S_IDLE: begin
            if (start) begin
                flag_ie <= 1'b0;
                flag_oe <= 1'b0;
                flag_ue <= 1'b0;
                flag_pe <= 1'b0;
                cur_op  <= op;
                cur_rc  <= rc;
                cur_inexact <= 1'b0;
                fp_shr_done <= 1'b0;
                fp_stk      <= 1'b0;

                case (op)
                CONV_FP32_TO_FP80: begin
                    if (f32_exp == 8'hFF) begin
                        if (f32_frac == 23'd0) begin
                            out_data <= {f32_sign, 15'h7FFF, 64'h8000000000000000};
                        end else begin
                            out_data <= {f32_sign, 15'h7FFF, 2'b11, f32_frac[21:0], 40'd0};
                            if (!f32_frac[22]) flag_ie <= 1'b1;
                        end
                        done <= 1'b1;
                    end else if (f32_exp == 8'd0) begin
                        if (f32_frac == 23'd0) begin
                            out_data <= {f32_sign, 79'd0};
                            done <= 1'b1;
                        end else begin
                            cur_sign <= f32_sign;
                            cur_exp  <= 16'd16383 - 16'd126;
                            cur_mag  <= {1'b0, f32_frac, 40'd0};
                            state    <= S_NORM64;
                        end
                    end else begin
                        out_data <= {f32_sign, (15'd16383 - 15'd127 + {7'd0, f32_exp}), 1'b1, f32_frac, 40'd0};
                        done <= 1'b1;
                    end
                end

                CONV_FP64_TO_FP80: begin
                    if (f64_exp == 11'h7FF) begin
                        if (f64_frac == 52'd0) begin
                            out_data <= {f64_sign, 15'h7FFF, 64'h8000000000000000};
                        end else begin
                            out_data <= {f64_sign, 15'h7FFF, 2'b11, f64_frac[50:0], 11'd0};
                            if (!f64_frac[51]) flag_ie <= 1'b1;
                        end
                        done <= 1'b1;
                    end else if (f64_exp == 11'd0) begin
                        if (f64_frac == 52'd0) begin
                            out_data <= {f64_sign, 79'd0};
                            done <= 1'b1;
                        end else begin
                            cur_sign <= f64_sign;
                            cur_exp  <= 16'd16383 - 16'd1022;
                            cur_mag  <= {1'b0, f64_frac, 11'd0};
                            state    <= S_NORM64;
                        end
                    end else begin
                        out_data <= {f64_sign, (15'd16383 - 15'd1023 + {4'd0, f64_exp}), 1'b1, f64_frac, 11'd0};
                        done <= 1'b1;
                    end
                end

                CONV_INT16_TO_FP80,
                CONV_INT32_TO_FP80,
                CONV_INT64_TO_FP80: begin
                    if (int_sel_val == 64'd0) begin
                        out_data <= 80'd0;
                        done <= 1'b1;
                    end else begin
                        cur_sign <= int_sel_val[63];
                        cur_mag  <= int_sel_val[63] ? neg_val : int_sel_val;
                        cur_exp  <= (op == CONV_INT16_TO_FP80) ? (16'd16383 + 16'd15) :
                                    (op == CONV_INT32_TO_FP80) ? (16'd16383 + 16'd31) :
                                                                 (16'd16383 + 16'd63);
                        state    <= S_NORM64;
                    end
                end

                CONV_BCD80_TO_FP80: begin
                    cur_sign  <= in_data[79];
                    bcd_shift <= in_data;
                    cur_mag   <= 64'd0;
                    cnt       <= 7'd18;
                    state     <= S_BCD_IN;
                end

                CONV_FP80_TO_FP32,
                CONV_FP80_TO_FP64: begin
                    fp_sign_r <= in80_sign;
                    if (in80_exp == 15'h7FFF) begin
                        fp_special_r <= 1'b1;
                        if (in80_sig[62:0] == 63'd0) begin
                            fp_special_val_r <= (op == CONV_FP80_TO_FP32) ?
                                {48'd0, in80_sign, 8'hFF, 23'd0} :
                                {16'd0, in80_sign, 11'h7FF, 52'd0};
                        end else begin
                            if (!in80_sig[62]) flag_ie <= 1'b1;
                            fp_special_val_r <= (op == CONV_FP80_TO_FP32) ?
                                {48'd0, in80_sign, 8'hFF, 1'b1, in80_sig[61:40]} :
                                {16'd0, in80_sign, 11'h7FF, 1'b1, in80_sig[61:11]};
                        end
                        state <= S_FP_OUT;
                    end else if (in80_sig == 64'd0) begin
                        fp_special_r <= 1'b1;
                        fp_special_val_r <= (op == CONV_FP80_TO_FP32) ?
                            {48'd0, in80_sign, 31'd0} :
                            {16'd0, in80_sign, 63'd0};
                        state <= S_FP_OUT;
                    end else begin
                        fp_special_r <= 1'b0;
                        fp_sig_r     <= in80_sig;
                        fp_exp_r     <= {1'b0, in80_exp} + ((in80_exp == 15'd0) ? 16'd1 : 16'd0);
                        state        <= S_FP_NORM;
                    end
                end

                CONV_FP80_TO_INT16,
                CONV_FP80_TO_INT32,
                CONV_FP80_TO_INT64,
                CONV_FP80_TO_BCD80: begin
                    cur_sign <= in80_sign;
                    cur_g    <= 1'b0;
                    cur_r    <= 1'b0;
                    cur_s    <= 1'b0;
                    if (in80_exp == 15'h7FFF || (in80_exp != 15'd0 && !in80_sig[63])) begin
                        // NaN, Inf, or unsupported unnormal -> indefinite
                        flag_ie <= 1'b1;
                        case (op)
                            CONV_FP80_TO_INT16: out_data <= {64'd0, 16'h8000};
                            CONV_FP80_TO_INT32: out_data <= {48'd0, 32'h80000000};
                            CONV_FP80_TO_INT64: out_data <= {16'd0, 64'h8000000000000000};
                            default:            out_data <= FP80_QNAN_IND;
                        endcase
                        done <= 1'b1;
                    end else if (in80_sig == 64'd0) begin
                        cur_mag <= 64'd0;
                        state   <= S_INT_RND;
                    end else if (in_unb > 18'sd63) begin
                        flag_ie <= 1'b1;
                        case (op)
                            CONV_FP80_TO_INT16: out_data <= {64'd0, 16'h8000};
                            CONV_FP80_TO_INT32: out_data <= {48'd0, 32'h80000000};
                            CONV_FP80_TO_INT64: out_data <= {16'd0, 64'h8000000000000000};
                            default:            out_data <= FP80_QNAN_IND;
                        endcase
                        done <= 1'b1;
                    end else if (in_unb < -18'sd1) begin
                        cur_mag <= 64'd0;
                        cur_s   <= 1'b1;
                        state   <= S_INT_RND;
                    end else if (in_unb == -18'sd1) begin
                        cur_mag <= 64'd0;
                        cur_g   <= in80_sig[63];
                        cur_r   <= in80_sig[62];
                        cur_s   <= |in80_sig[61:0];
                        state   <= S_INT_RND;
                    end else begin
                        // serial right shift by (63 - unbiased_exp), 0..63 steps
                        cur_mag <= in80_sig;
                        cnt     <= 7'd63 - in_unb[6:0];
                        state   <= S_INT_SHR;
                    end
                end

                default: begin
                    done <= 1'b1;
                end
                endcase
            end
        end

        // Serial left-normalize cur_mag (shift by 8 when top byte is empty, else by 1)
        S_NORM64: begin
            if (cur_mag == 64'd0) begin
                out_data <= {cur_sign, 79'd0};
                done <= 1'b1;
                state <= S_IDLE;
            end else if (cur_mag[63]) begin
                out_data <= {cur_sign, cur_exp[14:0], cur_mag};
                done <= 1'b1;
                state <= S_IDLE;
            end else if (cur_mag[63:56] == 8'd0) begin
                cur_mag <= {cur_mag[55:0], 8'd0};
                cur_exp <= cur_exp - 16'd8;
            end else begin
                cur_mag <= {cur_mag[62:0], 1'b0};
                cur_exp <= cur_exp - 16'd1;
            end
        end

        S_BCD_IN: begin
            // Process 18 BCD digits MSB first: bcd_shift[71:68] down to [3:0]
            if (cnt == 7'd0) begin
                if (cur_mag == 64'd0) begin
                    out_data <= {cur_sign, 79'd0};
                    done <= 1'b1;
                    state <= S_IDLE;
                end else begin
                    cur_exp <= 16'd16383 + 16'd63;
                    state <= S_NORM64;
                end
            end else begin
                // acc = acc * 10 + next_digit
                cur_mag <= (cur_mag << 3) + (cur_mag << 1) + {60'd0, bcd_shift[71:68]};
                bcd_shift <= {bcd_shift[79:72], bcd_shift[67:0], 4'd0};
                cnt <= cnt - 7'd1;
            end
        end

        // Serial right shift with guard/round/sticky capture
        S_INT_SHR: begin
            if (cnt == 7'd0) begin
                state <= S_INT_RND;
            end else begin
                cur_mag <= {1'b0, cur_mag[63:1]};
                cur_g   <= cur_mag[0];
                cur_r   <= cur_g;
                cur_s   <= cur_s | cur_r;
                cnt     <= cnt - 7'd1;
            end
        end

        S_INT_RND: begin
            if (int_rounded[64]) begin
                flag_ie <= 1'b1;
                case (cur_op)
                    CONV_FP80_TO_INT16: out_data <= {64'd0, 16'h8000};
                    CONV_FP80_TO_INT32: out_data <= {48'd0, 32'h80000000};
                    CONV_FP80_TO_INT64: out_data <= {16'd0, 64'h8000000000000000};
                    default:            out_data <= FP80_QNAN_IND;
                endcase
                done  <= 1'b1;
                state <= S_IDLE;
            end else begin
                cur_mag     <= int_rounded[63:0];
                cur_inexact <= cur_g | cur_r | cur_s;
                state       <= S_INT_FIN;
            end
        end

        S_INT_FIN: begin
            case (cur_op)
            CONV_FP80_TO_INT16: begin
                if ((!cur_sign && cur_mag > 64'd32767) || (cur_sign && cur_mag > 64'd32768)) begin
                    flag_ie  <= 1'b1;
                    out_data <= {64'd0, 16'h8000};
                end else begin
                    flag_pe  <= cur_inexact;
                    out_data <= {64'd0, cur_sign ? neg_val[15:0] : cur_mag[15:0]};
                end
                done  <= 1'b1;
                state <= S_IDLE;
            end
            CONV_FP80_TO_INT32: begin
                if ((!cur_sign && cur_mag > 64'h7FFFFFFF) || (cur_sign && cur_mag > 64'h80000000)) begin
                    flag_ie  <= 1'b1;
                    out_data <= {48'd0, 32'h80000000};
                end else begin
                    flag_pe  <= cur_inexact;
                    out_data <= {48'd0, cur_sign ? neg_val[31:0] : cur_mag[31:0]};
                end
                done  <= 1'b1;
                state <= S_IDLE;
            end
            CONV_FP80_TO_INT64: begin
                if ((!cur_sign && cur_mag > 64'h7FFFFFFFFFFFFFFF) || (cur_sign && cur_mag > 64'h8000000000000000)) begin
                    flag_ie  <= 1'b1;
                    out_data <= {16'd0, 64'h8000000000000000};
                end else begin
                    flag_pe  <= cur_inexact;
                    out_data <= {16'd0, cur_sign ? neg_val : cur_mag};
                end
                done  <= 1'b1;
                state <= S_IDLE;
            end
            CONV_FP80_TO_BCD80: begin
                if (cur_mag > 64'd999999999999999999) begin
                    flag_ie  <= 1'b1;
                    out_data <= FP80_QNAN_IND;
                    done     <= 1'b1;
                    state    <= S_IDLE;
                end else begin
                    flag_pe    <= cur_inexact;
                    bcd_digits <= 72'd0;
                    cnt        <= 7'd64;
                    state      <= S_BCD_OUT;
                end
            end
            default: begin
                done  <= 1'b1;
                state <= S_IDLE;
            end
            endcase
        end

        S_BCD_OUT: begin
            // 64-bit Double Dabble to 18 BCD digits (serial)
            if (cnt == 7'd0) begin
                out_data <= {cur_sign, 7'd0, bcd_digits};
                done     <= 1'b1;
                state    <= S_IDLE;
            end else begin
                dd_next = bcd_digits;
                for (j = 0; j < 18; j = j + 1) begin
                    if (dd_next[j*4 +: 4] >= 4'd5)
                        dd_next[j*4 +: 4] = dd_next[j*4 +: 4] + 4'd3;
                end
                bcd_digits <= {dd_next[70:0], cur_mag[63]};
                cur_mag    <= {cur_mag[62:0], 1'b0};
                cnt        <= cnt - 7'd1;
            end
        end

        // Serial left-normalize FP80 significand for FP32/FP64 output
        S_FP_NORM: begin
            if (fp_sig_r[63]) begin
                state <= S_FP_OUT;
            end else if (fp_sig_r[63:56] == 8'd0) begin
                fp_sig_r <= {fp_sig_r[55:0], 8'd0};
                fp_exp_r <= fp_exp_r - 16'd8;
            end else begin
                fp_sig_r <= {fp_sig_r[62:0], 1'b0};
                fp_exp_r <= fp_exp_r - 16'd1;
            end
        end

        // Serial right shift (gradual underflow) with sticky
        S_FP_SHR: begin
            if (cnt == 7'd0) begin
                fp_shr_done <= 1'b1;
                state       <= S_FP_OUT;
            end else begin
                fp_sig_r <= {1'b0, fp_sig_r[63:1]};
                fp_stk   <= fp_stk | fp_sig_r[0];
                cnt      <= cnt - 7'd1;
            end
        end

        S_FP_OUT: begin
            if (fp_special_r) begin
                out_data <= fp_special_val_r;
                done     <= 1'b1;
                state    <= S_IDLE;
            end else if (cur_op == CONV_FP80_TO_FP32) begin : blk_fp32_out
                reg signed [16:0] exp32;
                reg [23:0] sig24;
                reg [24:0] sig24_rnd;
                reg        g, r, s, inc;
                reg [6:0]  sh;
                reg [39:0] rem40;
                exp32 = $signed({fp_exp_r[15], fp_exp_r}) - 17'sd16383 + 17'sd127;
                if (exp32 >= 255) begin
                    flag_oe <= 1'b1;
                    flag_pe <= 1'b1;
                    if (cur_rc == 2'b00 || (cur_rc == 2'b01 && fp_sign_r) || (cur_rc == 2'b10 && !fp_sign_r))
                        out_data <= {48'd0, fp_sign_r, 8'hFF, 23'd0};
                    else
                        out_data <= {48'd0, fp_sign_r, 8'hFE, 23'h7FFFFF};
                    done  <= 1'b1;
                    state <= S_IDLE;
                end else if (exp32 <= 0) begin
                    if (!fp_shr_done) begin
                        sh    = (1 - exp32 > 63) ? 7'd63 : (7'd1 - exp32[6:0]);
                        cnt   <= sh;
                        fp_stk <= 1'b0;
                        state <= S_FP_SHR;
                    end else begin
                        sig24 = fp_sig_r[63:40];
                        g = fp_sig_r[39];
                        r = fp_sig_r[38];
                        s = fp_stk | (|fp_sig_r[37:0]);
                        inc = round_inc(fp_sign_r, cur_rc, sig24[0], g, r, s);
                        sig24_rnd = {1'b0, sig24} + {24'd0, inc};
                        if (g | r | s) begin
                            flag_ue <= 1'b1;
                            flag_pe <= 1'b1;
                        end
                        if (sig24_rnd[23])
                            out_data <= {48'd0, fp_sign_r, 8'h01, sig24_rnd[22:0]};
                        else
                            out_data <= {48'd0, fp_sign_r, 8'h00, sig24_rnd[22:0]};
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end
                end else begin
                    sig24 = fp_sig_r[63:40];
                    g = fp_sig_r[39];
                    r = fp_sig_r[38];
                    rem40 = fp_sig_r[39:0];
                    s = |rem40[37:0];
                    inc = round_inc(fp_sign_r, cur_rc, sig24[0], g, r, s);
                    sig24_rnd = {1'b0, sig24} + {24'd0, inc};
                    flag_pe <= g | r | s;
                    if (sig24_rnd[24]) begin
                        if (exp32 + 1 >= 255) begin
                            flag_oe <= 1'b1;
                            flag_pe <= 1'b1;
                            out_data <= {48'd0, fp_sign_r, 8'hFF, 23'd0};
                        end else begin
                            out_data <= {48'd0, fp_sign_r, (exp32[7:0] + 8'd1), sig24_rnd[23:1]};
                        end
                    end else begin
                        out_data <= {48'd0, fp_sign_r, exp32[7:0], sig24_rnd[22:0]};
                    end
                    done  <= 1'b1;
                    state <= S_IDLE;
                end
            end else begin : blk_fp64_out
                reg signed [16:0] exp64;
                reg [52:0] sig53;
                reg [53:0] sig53_rnd;
                reg        g, r, s, inc;
                reg [6:0]  sh;
                exp64 = $signed({fp_exp_r[15], fp_exp_r}) - 17'sd16383 + 17'sd1023;
                if (exp64 >= 2047) begin
                    flag_oe <= 1'b1;
                    flag_pe <= 1'b1;
                    if (cur_rc == 2'b00 || (cur_rc == 2'b01 && fp_sign_r) || (cur_rc == 2'b10 && !fp_sign_r))
                        out_data <= {16'd0, fp_sign_r, 11'h7FF, 52'd0};
                    else
                        out_data <= {16'd0, fp_sign_r, 11'h7FE, 52'hFFFFFFFFFFFFF};
                    done  <= 1'b1;
                    state <= S_IDLE;
                end else if (exp64 <= 0) begin
                    if (!fp_shr_done) begin
                        sh    = (1 - exp64 > 63) ? 7'd63 : (7'd1 - exp64[6:0]);
                        cnt   <= sh;
                        fp_stk <= 1'b0;
                        state <= S_FP_SHR;
                    end else begin
                        sig53 = fp_sig_r[63:11];
                        g = fp_sig_r[10];
                        r = fp_sig_r[9];
                        s = fp_stk | (|fp_sig_r[8:0]);
                        inc = round_inc(fp_sign_r, cur_rc, sig53[0], g, r, s);
                        sig53_rnd = {1'b0, sig53} + {53'd0, inc};
                        if (g | r | s) begin
                            flag_ue <= 1'b1;
                            flag_pe <= 1'b1;
                        end
                        if (sig53_rnd[52])
                            out_data <= {16'd0, fp_sign_r, 11'h001, sig53_rnd[51:0]};
                        else
                            out_data <= {16'd0, fp_sign_r, 11'h000, sig53_rnd[51:0]};
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end
                end else begin
                    sig53 = fp_sig_r[63:11];
                    g = fp_sig_r[10];
                    r = fp_sig_r[9];
                    s = |fp_sig_r[8:0];
                    inc = round_inc(fp_sign_r, cur_rc, sig53[0], g, r, s);
                    sig53_rnd = {1'b0, sig53} + {53'd0, inc};
                    flag_pe <= g | r | s;
                    if (sig53_rnd[53]) begin
                        if (exp64 + 1 >= 2047) begin
                            flag_oe <= 1'b1;
                            flag_pe <= 1'b1;
                            out_data <= {16'd0, fp_sign_r, 11'h7FF, 52'd0};
                        end else begin
                            out_data <= {16'd0, fp_sign_r, (exp64[10:0] + 11'd1), sig53_rnd[52:1]};
                        end
                    end else begin
                        out_data <= {16'd0, fp_sign_r, exp64[10:0], sig53_rnd[51:0]};
                    end
                    done  <= 1'b1;
                    state <= S_IDLE;
                end
            end
        end

        default: state <= S_IDLE;
        endcase
    end
end

endmodule
