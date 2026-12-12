// SPDX-License-Identifier: AGPL-3.0-only
// i86767_trans.v - 80-bit Hardware Transcendental Engine for i86767
// Implements FPTAN, FPATAN, F2XM1, FYL2X, FYL2XP1 using 64-step CORDIC & BKM
`timescale 1ns/1ps

module i86767_trans (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire [2:0]  op,
    input  wire [1:0]  rc,
    input  wire [79:0] in_a,     // ST(0)
    input  wire [79:0] in_b,     // ST(1)
    output reg  [79:0] out_res,  // Primary result
    output reg  [79:0] out_aux,  // Secondary result (FPTAN: 1.0)
    output reg         done,
    output reg         flag_ie,
    output reg         flag_ze,
    output reg         flag_oe,
    output reg         flag_ue,
    output reg         flag_pe,
    output reg         flag_c2,
    // Shared 16-DSP pipelined 64x64 multiplier interface (3-cycle latency)
    output wire [63:0] mul_a64,
    output wire [63:0] mul_b64,
    input  wire [127:0] mul_p128
);

`include "i86767_pkg.vh"

localparam [2:0]
    TRANS_FPTAN   = 3'd0,
    TRANS_FPATAN  = 3'd1,
    TRANS_F2XM1   = 3'd2,
    TRANS_FYL2X   = 3'd3,
    TRANS_FYL2XP1 = 3'd4,
    TRANS_FSIN    = 3'd5,
    TRANS_FCOS    = 3'd6,
    TRANS_FSINCOS = 3'd7;

function automatic [6:0] clz64(input [63:0] val);
    integer k;
    reg found;
    begin
        clz64 = 7'd64;
        found = 1'b0;
        for (k = 63; k >= 0; k = k - 1) begin
            if (!found && val[k]) begin
                clz64 = 7'd63 - k[6:0];
                found = 1'b1;
            end
        end
    end
endfunction

function automatic [6:0] clz68(input [67:0] val);
    integer k;
    reg found;
    begin
        clz68 = 7'd68;
        found = 1'b0;
        for (k = 67; k >= 0; k = k - 1) begin
            if (!found && val[k]) begin
                clz68 = 7'd67 - k[6:0];
                found = 1'b1;
            end
        end
    end
endfunction

// Convert unsigned Q4.64 magnitude + sign to canonical FP80 (round-to-nearest-even)
function automatic [79:0] q64_round(input sign, input [67:0] norm, input [6:0] lz);
    reg [63:0] sig64;
    reg [64:0] rnd;
    reg        g, r, inc;
    reg signed [16:0] exp_v;
    begin
        if (norm == 68'd0) begin
            q64_round = {sign, 79'd0};
        end else begin
            exp_v = 17'sd16386 - $signed({10'd0, lz});
            sig64 = norm[67:4];
            g = norm[3];
            r = |norm[2:0];
            inc = g & (r | sig64[0]);
            rnd = {1'b0, sig64} + {64'd0, inc};
            if (rnd[64]) begin
                exp_v = exp_v + 17'sd1;
                sig64 = {1'b1, rnd[63:1]};
            end else begin
                sig64 = rnd[63:0];
            end
            q64_round = {sign, exp_v[14:0], sig64};
        end
    end
endfunction

// Convert FP80 with |val| < 16 into unsigned Q4.64
function automatic [67:0] fp80_to_q64(input [79:0] v);
    reg [14:0] e;
    reg [63:0] s;
    reg [67:0] wide;
    reg [14:0] sh15;
    reg [1:0]  shl;
    reg [6:0]  shr;
    begin
        e = v[78:64];
        s = v[63:0];
        if (e == 15'd0 || s == 64'd0) begin
            fp80_to_q64 = 68'd0;
        end else if (e > 15'd16386) begin
            fp80_to_q64 = 68'hFFFFFFFFFFFFFFFFF;
        end else begin
            // In Q4.64: s[63] represents 2^0 -> placed at bit 64 when e == 16383
            wide = {3'b000, s, 1'b0}; // bit 64 is s[63]
            if (e >= 15'd16383) begin
                sh15 = e - 15'd16383;
                shl  = sh15[1:0];                 // e <= 16386 -> shift 0..3
                fp80_to_q64 = wide << shl;
            end else begin
                sh15 = 15'd16383 - e;
                shr  = sh15[6:0];
                fp80_to_q64 = (sh15 >= 15'd68) ? 68'd0 : (wide >> shr);
            end
        end
    end
endfunction

localparam [4:0]
    T_IDLE       = 5'd0,
    T_TAN_RED    = 5'd1,
    T_TAN_CORDIC = 5'd2,
    T_DIV_LOOP   = 5'd3,
    T_ATAN_LOOP  = 5'd4,
    T_F2X_LOOP   = 5'd5,
    T_LOG_LOOP   = 5'd6,
    T_MUL_0      = 5'd11,
    T_MUL_1      = 5'd7,
    T_MUL_2      = 5'd8,
    T_MUL_3      = 5'd9,
    T_ATAN_FIN   = 5'd10,
    T_F2X_FIN    = 5'd12,
    T_LOG_FIN    = 5'd13,
    T_DIV_SETUP  = 5'd14,
    T_Q64_PACK   = 5'd15,
    T_DIV_NORM   = 5'd16,
    T_PK_NORM    = 5'd17,
    T_MUL_NORM   = 5'd18,
    T_LOG_NORM   = 5'd19,
    T_REDUCE     = 5'd20;

// Long reduction for 16 <= |x| < 2^63. Each step consumes one bit
// of the quotient, keeping only the quadrant and a Q2.128 remainder.
reg [129:0] angle;
localparam [129:0] HALF_PI = 130'h1921FB54442D18469898CC51701B839A2;
wire [130:0] trial_angle = {1'b0,angle} - {1'b0,HALF_PI};
wire [129:0] reduced = trial_angle[130] ? angle : trial_angle[129:0];

reg [4:0]  state;
reg [67:0] pk_m;
reg [6:0]  pk_lz;
reg        pk_busy;
reg [79:0] log_comb80;
reg signed [16:0] log_exp_r;
reg        log_sign_r;
reg [2:0]  cur_op;
reg [5:0]  idx;
reg [6:0]  cnt;

// Internal Q4.64 / Q8.64 registers (signed 72-bit for extra guard bits)
reg signed [71:0] cx, cy, cz;
reg [67:0] bkm_m, bkm_acc;
reg        res_sign;
reg        tan_invert;
reg [1:0]  trig_quad;
reg        cos_sign_r;
reg        q64_to_aux;
reg        q64_cos_next;
reg        atan_swap, atan_negx, atan_negy;
reg        sh_phase;
reg signed [71:0] sh_tmp;
reg        f2x_neg;
reg        fyl2xp1_small;
reg        q64_to_mul;
reg        q64_set_pe;

// Divider registers for FPTAN (sin/cos) & F2XM1 (neg)
reg [69:0] div_rem, div_den;
reg [67:0] div_quot;
reg signed [16:0] div_exp;

// Multiplier registers for FYL2X / FYL2XP1: res_fp80 = log_fp80 * in_b
reg [79:0] mul_a, mul_b;
reg        mul_sa, mul_sb;
reg signed [16:0] mul_ea, mul_eb;

wire        ua_sign = in_a[79];
wire [14:0] ua_exp  = in_a[78:64];
wire [63:0] ua_sig  = in_a[63:0];
wire        ua_zero = (ua_exp == 15'd0) && (ua_sig == 64'd0);
wire        ua_inf  = (ua_exp == 15'h7FFF) && (ua_sig[62:0] == 63'd0);
wire        ua_nan  = (ua_exp == 15'h7FFF) && (ua_sig[62:0] != 63'd0);

wire        ub_sign = in_b[79];
wire [14:0] ub_exp  = in_b[78:64];
wire [63:0] ub_sig  = in_b[63:0];
wire        ub_zero = (ub_exp == 15'd0) && (ub_sig == 64'd0);
wire        ub_inf  = (ub_exp == 15'h7FFF) && (ub_sig[62:0] == 63'd0);
wire        ub_nan  = (ub_exp == 15'h7FFF) && (ub_sig[62:0] != 63'd0);

// Shared normalization / Q4.64 conversion of the stable operands (single copy each)
wire [67:0] ua_q64 = fp80_to_q64(in_a);

// Synchronous 128x68-bit BRAM ROM for CORDIC atan (0..63) & BKM log2 (64..127)
(* rom_style = "block" *) reg [67:0] trans_lut_rom [0:127];
integer lut_init_i;
initial begin
    for (lut_init_i = 0; lut_init_i < 64; lut_init_i = lut_init_i + 1) begin
        trans_lut_rom[lut_init_i]      = cordic_atan_lut(lut_init_i[5:0]);
        trans_lut_rom[64 + lut_init_i] = bkm_log2_lut(lut_init_i[5:0]);
    end
end

reg [6:0]  lut_raddr;
reg [67:0] lut_q;
always @(*) begin
    case (state)
        T_IDLE:       lut_raddr = (op == TRANS_F2XM1 || op == TRANS_FYL2X || op == TRANS_FYL2XP1) ? 7'd64 : 7'd0;
        T_TAN_RED:    lut_raddr = 7'd0;
        T_PK_NORM:    lut_raddr = 7'd64; // FYL2XP1: keep log2 LUT[0] primed
        T_TAN_CORDIC: lut_raddr = {1'b0, sh_phase ? (idx + 6'd1) : idx};
        T_ATAN_LOOP:  lut_raddr = {1'b0, sh_phase ? (idx + 6'd1) : idx};
        T_F2X_LOOP:   lut_raddr = {1'b1, idx + 6'd1};
        T_LOG_LOOP:   lut_raddr = {1'b1, idx + 6'd1};
        default:      lut_raddr = 7'd0;
    endcase
end
always @(posedge clk) begin
    lut_q <= trans_lut_rom[lut_raddr];
end

wire [71:0] atan_lut72 = {4'd0, lut_q};
wire [67:0] log2_lut68 = lut_q;

// Single shared 72-bit barrel right-shifter (replaces 3 wide shifters: cx>>>idx, cy>>>idx, bkm_m>>(idx+1))
wire        sh_is_bkm = (state == T_F2X_LOOP) || (state == T_LOG_LOOP);
wire signed [71:0] sh_in = sh_is_bkm ? $signed({4'd0, bkm_m}) : (sh_phase ? cy : cx);
wire [6:0]  sh_amt    = sh_is_bkm ? ({1'b0, idx} + 7'd1) : {1'b0, idx};
wire signed [71:0] shared_sh_out = sh_in >>> sh_amt;
// Rotation and vectoring share the same three add/subtract lanes.
wire rotate_sub = state == T_ATAN_LOOP ? cy[71] : !cz[71];
(* use_dsp = "yes" *) wire signed [71:0] cordic_x;
(* use_dsp = "yes" *) wire signed [71:0] cordic_y;
(* use_dsp = "yes" *) wire signed [71:0] cordic_z;
assign cordic_x = rotate_sub ? cx - shared_sh_out : cx + shared_sh_out;
assign cordic_y = rotate_sub ? cy + sh_tmp : cy - sh_tmp;
assign cordic_z = rotate_sub ? cz - $signed(atan_lut72) : cz + $signed(atan_lut72);
wire        [67:0] bkm_m_sh      = shared_sh_out[67:0];

assign mul_a64 = mul_a[63:0];
assign mul_b64 = mul_b[63:0];

always @(posedge clk) begin
    if (!rst_n) begin
        state      <= T_IDLE;
        pk_m       <= 68'd0;
        pk_lz      <= 7'd0;
        pk_busy    <= 1'b0;
        log_comb80 <= 80'd0;
        log_exp_r  <= 17'sd0;
        log_sign_r <= 1'b0;
        out_res    <= 80'd0;
        out_aux    <= 80'd0;
        done       <= 1'b0;
        flag_ie    <= 1'b0;
        flag_ze    <= 1'b0;
        flag_oe    <= 1'b0;
        flag_ue    <= 1'b0;
        flag_pe    <= 1'b0;
        flag_c2    <= 1'b0;
        cur_op     <= 3'd0;
        idx        <= 6'd0;
        cnt        <= 7'd0;
        cx         <= 72'sd0;
        cy         <= 72'sd0;
        cz         <= 72'sd0;
        bkm_m      <= 68'd0;
        bkm_acc    <= 68'd0;
        res_sign   <= 1'b0;
        tan_invert <= 1'b0;
        trig_quad  <= 2'd0;
        cos_sign_r <= 1'b0;
        q64_to_aux <= 1'b0;
        q64_cos_next <= 1'b0;
        atan_swap  <= 1'b0;
        atan_negx  <= 1'b0;
        atan_negy     <= 1'b0;
        sh_phase      <= 1'b0;
        sh_tmp        <= 72'sd0;
        f2x_neg       <= 1'b0;
        fyl2xp1_small <= 1'b0;
        q64_to_mul    <= 1'b0;
        q64_set_pe    <= 1'b0;
        div_rem    <= 70'd0;
        div_den    <= 70'd0;
        div_quot   <= 68'd0;
        div_exp    <= 17'sd0;
        mul_a      <= 80'd0;
        mul_b      <= 80'd0;
        mul_sa     <= 1'b0;
        mul_sb     <= 1'b0;
        mul_ea     <= 17'sd0;
        mul_eb     <= 17'sd0;
    end else begin
        done <= 1'b0;

        case (state)
        T_IDLE: begin
            if (start) begin
                flag_ie <= 1'b0;
                flag_ze <= 1'b0;
                flag_oe <= 1'b0;
                flag_ue <= 1'b0;
                flag_pe <= 1'b0;
                flag_c2 <= 1'b0;
                cur_op  <= op;
                out_aux <= FP80_ONE;
                fyl2xp1_small <= 1'b0;
                q64_to_aux    <= 1'b0;
                q64_cos_next  <= 1'b0;
                sh_phase      <= 1'b0;

                case (op)
                TRANS_FPTAN,
                TRANS_FSIN,
                TRANS_FCOS,
                TRANS_FSINCOS: begin
                    if (ua_nan) begin
                        flag_ie <= !ua_sig[62];
                        out_res <= {ua_sign, 15'h7FFF, 1'b1, ua_sig[61:0]};
                        out_aux <= {ua_sign, 15'h7FFF, 1'b1, ua_sig[61:0]};
                        done    <= 1'b1;
                    end else if (ua_inf) begin
                        flag_ie <= 1'b1;
                        out_res <= FP80_QNAN_IND;
                        out_aux <= FP80_QNAN_IND;
                        done    <= 1'b1;
                    end else if (ua_exp >= 15'd16446) begin
                        // 387/P5 range check: |x| >= 2^63 -> set SW.C2=1, leave ST(0) unchanged
                        flag_c2 <= 1'b1;
                        out_res <= in_a;
                        done    <= 1'b1;
                    end else if (ua_zero) begin
                        out_res <= (op == TRANS_FCOS) ? FP80_ONE : {ua_sign, 79'd0};
                        out_aux <= FP80_ONE;
                        done    <= 1'b1;
                    end else if (ua_exp < 15'd16383 - 15'd32) begin
                        // Small angle: sin(x) = x, tan(x) = x, cos(x) = 1.0 to >64 bits
                        out_res <= (op == TRANS_FCOS) ? FP80_ONE : in_a;
                        out_aux <= FP80_ONE;
                        flag_pe <= (op == TRANS_FCOS);
                        done    <= 1'b1;
                    end else begin
                        res_sign   <= ua_sign;
                        tan_invert <= 1'b0;
                        trig_quad  <= 2'd0;
                        if (ua_exp > 15'd16386) begin
                            angle <= {1'b0,ua_sig,65'd0};
                            cnt <= ua_exp[6:0] + 7'd1; // unbiased exponent modulo 128
                            state <= T_REDUCE;
                        end else begin
                            cz <= $signed({4'd0,ua_q64});
                            state <= T_TAN_RED;
                        end
                    end
                end

                TRANS_FPATAN: begin
                    // in_a = ST(0) = x, in_b = ST(1) = y -> atan2(y, x)
                    if (ua_nan || ub_nan) begin
                        flag_ie <= (ua_nan && !ua_sig[62]) || (ub_nan && !ub_sig[62]);
                        out_res <= ua_nan ? {ua_sign, 15'h7FFF, 1'b1, ua_sig[61:0]}
                                          : {ub_sign, 15'h7FFF, 1'b1, ub_sig[61:0]};
                        done    <= 1'b1;
                    end else if (ub_zero) begin
                        // y == 0 -> 0 if x >= 0, pi if x < 0
                        if (ua_sign)
                            out_res <= {ub_sign, FP80_PI[78:0]};
                        else
                            out_res <= {ub_sign, 79'd0};
                        done <= 1'b1;
                    end else if (ua_zero) begin
                        // x == 0 -> +/- pi/2
                        out_res <= {ub_sign, FP80_PI_2[78:0]};
                        done    <= 1'b1;
                    end else if (ua_inf && ub_inf) begin
                        out_res <= {ub_sign, (ua_sign ? 15'h4000 : 15'h3FFF),
                                    (ua_sign ? 64'h96CBE3F9990E91A8 : FP80_PI_4[63:0])}; // 3pi/4 or pi/4
                        done    <= 1'b1;
                    end else if (ub_inf) begin
                        out_res <= {ub_sign, FP80_PI_2[78:0]};
                        done    <= 1'b1;
                    end else if (ua_inf) begin
                        out_res <= ua_sign ? {ub_sign, FP80_PI[78:0]} : {ub_sign, 79'd0};
                        done    <= 1'b1;
                    end else begin : blk_atan_init
                        reg [6:0] lz_a, lz_b;
                        reg [63:0] ma, mb;
                        reg signed [16:0] ea, eb, ediff;
                        lz_a = clz64(ua_sig);
                        lz_b = clz64(ub_sig);
                        ma = ua_sig << lz_a;
                        mb = ub_sig << lz_b;
                        ea = (ua_exp == 15'd0) ? (17'sd1 - $signed({10'd0, lz_a})) : ($signed({2'b0, ua_exp}) - $signed({10'd0, lz_a}));
                        eb = (ub_exp == 15'd0) ? (17'sd1 - $signed({10'd0, lz_b})) : ($signed({2'b0, ub_exp}) - $signed({10'd0, lz_b}));
                        atan_negx <= ua_sign;
                        atan_negy <= ub_sign;
                        if (ea > eb || (ea == eb && ma >= mb)) begin
                            atan_swap <= 1'b0; // |x| >= |y|
                            ediff = ea - eb;
                            cx <= $signed({7'd0, ma, 1'b0}); // [64] = 1
                            cy <= (ediff >= 17'sd65) ? 72'sd0 : $signed({7'd0, mb, 1'b0} >> ediff[6:0]);
                        end else begin
                            atan_swap <= 1'b1; // |y| > |x|
                            ediff = eb - ea;
                            cx <= $signed({7'd0, mb, 1'b0});
                            cy <= (ediff >= 17'sd65) ? 72'sd0 : $signed({7'd0, ma, 1'b0} >> ediff[6:0]);
                        end
                        cz    <= 72'sd0;
                        idx   <= 6'd0;
                        state <= T_ATAN_LOOP;
                    end
                end

                TRANS_F2XM1: begin
                    if (ua_nan) begin
                        flag_ie <= !ua_sig[62];
                        out_res <= {ua_sign, 15'h7FFF, 1'b1, ua_sig[61:0]};
                        done    <= 1'b1;
                    end else if (ua_zero) begin
                        out_res <= {ua_sign, 79'd0};
                        done    <= 1'b1;
                    end else if (ua_exp >= 15'd16383) begin
                        // x == +/- 1.0 (or |x| > 1 clamped/handled)
                        if (ua_sign)
                            out_res <= {1'b1, 15'h3FFE, 64'h8000000000000000}; // -0.5
                        else
                            out_res <= FP80_ONE; // +1.0
                        done <= 1'b1;
                    end else if (ua_exp < 15'd16383 - 15'd64) begin
                        // Very small x: 2^x - 1 ~~?x * ln(2)
                        mul_a <= in_a;
                        mul_b <= FP80_LN2;
                        mul_sa <= ua_sign;
                        mul_sb <= 1'b0;
                        mul_ea <= {2'b00, ua_exp};
                        mul_eb <= 17'sd16382;
                        state  <= T_MUL_0;
                    end else begin
                        f2x_neg <= ua_sign;
                        bkm_acc <= ua_q64; // |x| in Q4.64
                        bkm_m   <= 68'h1_00000000_00000000; // 1.0 in Q4.64
                        idx     <= 6'd0;
                        state   <= T_F2X_LOOP;
                    end
                end

                TRANS_FYL2X: begin
                    // ST(1) * log2(ST(0))
                    if (ua_nan || ub_nan) begin
                        flag_ie <= (ua_nan && !ua_sig[62]) || (ub_nan && !ub_sig[62]);
                        out_res <= ua_nan ? {ua_sign, 15'h7FFF, 1'b1, ua_sig[61:0]}
                                          : {ub_sign, 15'h7FFF, 1'b1, ub_sig[61:0]};
                        done    <= 1'b1;
                    end else if (ua_sign && !ua_zero) begin
                        flag_ie <= 1'b1;
                        out_res <= FP80_QNAN_IND;
                        done    <= 1'b1;
                    end else if (ua_zero) begin
                        if (ub_zero) begin
                            flag_ie <= 1'b1;
                            out_res <= FP80_QNAN_IND;
                        end else begin
                            flag_ze <= 1'b1;
                            out_res <= {~ub_sign, 15'h7FFF, 64'h8000000000000000};
                        end
                        done <= 1'b1;
                    end else if (ua_inf) begin
                        if (ub_zero) begin
                            flag_ie <= 1'b1;
                            out_res <= FP80_QNAN_IND;
                        end else begin
                            out_res <= {ub_sign, 15'h7FFF, 64'h8000000000000000};
                        end
                        done <= 1'b1;
                    end else if (ua_exp == 15'd16383 && ua_sig == 64'h8000000000000000) begin
                        // log2(1.0) = +0 -> +/- 0
                        out_res <= {ub_sign, 79'd0};
                        done    <= 1'b1;
                    end else if (ub_zero) begin
                        out_res <= {ub_sign, 79'd0};
                        done    <= 1'b1;
                    end else begin : blk_log_init
                        div_exp <= ((ua_exp == 15'd0) ? 17'sd1 : {2'b00, ua_exp}) - 17'sd16383;
                        bkm_m   <= {3'b000, ua_sig, 1'b0};
                        bkm_acc <= 68'd0;
                        idx     <= 6'd0;
                        state   <= ua_sig[63] ? T_LOG_LOOP : T_PK_NORM;
                    end
                end

                TRANS_FYL2XP1: begin
                    // ST(1) * log2(ST(0) + 1)
                    if (ua_nan || ub_nan) begin
                        flag_ie <= (ua_nan && !ua_sig[62]) || (ub_nan && !ub_sig[62]);
                        out_res <= ua_nan ? {ua_sign, 15'h7FFF, 1'b1, ua_sig[61:0]}
                                          : {ub_sign, 15'h7FFF, 1'b1, ub_sig[61:0]};
                        done    <= 1'b1;
                    end else if (ua_zero || ub_zero) begin
                        out_res <= {ua_sign ^ ub_sign, 79'd0};
                        done    <= 1'b1;
                    end else if (ua_exp < 15'd16383 - 15'd64) begin : blk_logp1_tiny
                        fyl2xp1_small <= 1'b1;
                        mul_a  <= in_a;
                        mul_b  <= FP80_L2E;
                        mul_sa <= ua_sign;
                        mul_sb <= 1'b0;
                        mul_ea <= (ua_exp == 15'd0) ? 17'sd1 : {2'b00, ua_exp};
                        mul_eb <= {2'b00, FP80_L2E[78:64]};
                        state  <= T_MUL_NORM;
                    end else begin : blk_logp1_init
                        reg [67:0] xq;
                        reg [67:0] xp1;
                        reg [6:0]  lzp;
                        xq = ua_q64;
                        xp1 = ua_sign ? (68'h1_00000000_00000000 - xq) : (68'h1_00000000_00000000 + xq);
                        if (xp1 == 68'd0) begin
                            flag_ze <= 1'b1;
                            out_res <= {~ub_sign, 15'h7FFF, 64'h8000000000000000};
                            done    <= 1'b1;
                        end else begin
                            // serial normalize in T_PK_NORM (bit 67 is 2^3, bit 64 is 2^0 -> exp = 3 - lz)
                            div_exp <= 17'sd3;
                            bkm_m   <= xp1;
                            bkm_acc <= 68'd0;
                            idx     <= 6'd0;
                            state   <= T_PK_NORM;
                        end
                    end
                end

                default: done <= 1'b1;
                endcase
            end
        end

        T_REDUCE: begin
            trig_quad <= {trig_quad[0],~trial_angle[130]};
            if (cnt == 0) begin
                cz <= {6'd0,reduced[129:64]} + reduced[63];
                state <= T_TAN_RED;
            end else begin
                angle <= {reduced[128:0],1'b0};
                cnt <= cnt - 1'b1;
            end
        end

        T_TAN_RED: begin
            // Reduce cz into [0, pi/4] while tracking quadrant trig_quad[1:0]
            if (cz > $signed({4'd0, PI2_Q64})) begin
                cz        <= cz - $signed({4'd0, PI2_Q64});
                trig_quad <= trig_quad + 2'd1;
            end else if (cz > $signed({4'd0, PI2_Q64 >> 1})) begin
                cz         <= $signed({4'd0, PI2_Q64}) - cz;
                tan_invert <= ~tan_invert;
                cx         <= $signed({4'd0, CORDIC_K_Q64});
                cy         <= 72'sd0;
                idx        <= 6'd0;
                state      <= T_TAN_CORDIC;
            end else begin
                cx    <= $signed({4'd0, CORDIC_K_Q64});
                cy    <= 72'sd0;
                idx   <= 6'd0;
                state <= T_TAN_CORDIC;
            end
        end

        T_TAN_CORDIC: begin
            if (!sh_phase) begin
                sh_tmp   <= shared_sh_out; // cx >>> idx
                sh_phase <= 1'b1;
            end else begin
                sh_phase <= 1'b0;
                cx <= cordic_x;
                cy <= cordic_y;
                cz <= cordic_z;
                if (idx == 6'd63) begin : blk_tan_div_setup
                    reg [67:0] abs_sin, abs_cos, sin_mag, cos_mag;
                    reg        swap_sc, sin_sgn, cos_sgn;
                    abs_sin = (cy < 0) ? (-cy[67:0]) : cy[67:0];
                    abs_cos = (cx < 0) ? (-cx[67:0]) : cx[67:0];
                    swap_sc = tan_invert ^ trig_quad[0];
                    sin_mag = swap_sc ? abs_cos : abs_sin;
                    cos_mag = swap_sc ? abs_sin : abs_cos;
                    sin_sgn = res_sign ^ trig_quad[1];
                    cos_sgn = trig_quad[1] ^ trig_quad[0];
                    if (cur_op == TRANS_FPTAN) begin
                        res_sign <= sin_sgn ^ cos_sgn;
                        bkm_m    <= sin_mag; // num
                        bkm_acc  <= cos_mag; // den
                        state    <= T_DIV_SETUP;
                    end else if (cur_op == TRANS_FSIN) begin
                        bkm_m        <= sin_mag;
                        res_sign     <= sin_sgn;
                        q64_to_mul   <= 1'b0;
                        q64_to_aux   <= 1'b0;
                        q64_cos_next <= 1'b0;
                        q64_set_pe   <= 1'b1;
                        state        <= T_Q64_PACK;
                    end else if (cur_op == TRANS_FCOS) begin
                        bkm_m        <= cos_mag;
                        res_sign     <= cos_sgn;
                        q64_to_mul   <= 1'b0;
                        q64_to_aux   <= 1'b0;
                        q64_cos_next <= 1'b0;
                        q64_set_pe   <= 1'b1;
                        state        <= T_Q64_PACK;
                    end else begin // TRANS_FSINCOS: pack sin -> out_res, then cos -> out_aux
                        bkm_m        <= sin_mag;
                        bkm_acc      <= cos_mag;
                        res_sign     <= sin_sgn;
                        cos_sign_r   <= cos_sgn;
                        q64_to_mul   <= 1'b0;
                        q64_to_aux   <= 1'b0;
                        q64_cos_next <= 1'b1;
                        q64_set_pe   <= 1'b1;
                        state        <= T_Q64_PACK;
                    end
                end else begin
                    idx <= idx + 6'd1;
                end
            end
        end

        T_DIV_SETUP: begin : blk_shared_div_setup
            if (bkm_acc == 68'd0) begin
                flag_ze <= 1'b1;
                out_res <= {res_sign, 15'h7FFF, 64'h8000000000000000};
                out_aux <= FP80_ONE;
                done    <= 1'b1;
                state   <= T_IDLE;
            end else begin
                div_rem  <= {2'b00, bkm_m};
                div_den  <= {2'b00, bkm_acc};
                div_exp  <= 17'sd16383;
                div_quot <= 68'd0;
                cnt      <= 7'd67;
                state    <= T_DIV_NORM;
            end
        end

        T_PK_NORM: begin
            // Serial normalize into [1.0, 2.0) in Q4.64 (bit 64=1, bits 67:65=0)
            if (cur_op == TRANS_FYL2X) begin
                if (!bkm_m[64]) begin
                    bkm_m   <= {bkm_m[66:0], 1'b0};
                    div_exp <= div_exp - 17'sd1;
                end else begin
                    state <= T_LOG_LOOP;
                end
            end else begin
                if (!bkm_m[67]) begin
                    if (bkm_m[67:60] == 8'd0) begin
                        bkm_m   <= {bkm_m[59:0], 8'd0};
                        div_exp <= div_exp - 17'sd8;
                    end else begin
                        bkm_m   <= {bkm_m[66:0], 1'b0};
                        div_exp <= div_exp - 17'sd1;
                    end
                end else begin
                    bkm_m <= bkm_m >> 3;
                    state <= T_LOG_LOOP;
                end
            end
        end

        T_DIV_NORM: begin
            // Serial normalization of numerator / denominator (shift by 8 or 1)
            if (div_rem[67:0] != 68'd0 && !div_rem[67]) begin
                if (div_rem[67:60] == 8'd0) begin
                    div_rem <= {div_rem[61:0], 8'd0};
                    div_exp <= div_exp - 17'sd8;
                end else begin
                    div_rem <= {div_rem[68:0], 1'b0};
                    div_exp <= div_exp - 17'sd1;
                end
            end else if (!div_den[67]) begin
                if (div_den[67:60] == 8'd0) begin
                    div_den <= {div_den[61:0], 8'd0};
                    div_exp <= div_exp + 17'sd8;
                end else begin
                    div_den <= {div_den[68:0], 1'b0};
                    div_exp <= div_exp + 17'sd1;
                end
            end else begin
                state <= T_DIV_LOOP;
            end
        end

        T_DIV_LOOP: begin
            if (cnt == 7'd0) begin : blk_div_fin
                reg [63:0] sig64;
                reg [64:0] rnd;
                reg        g, r, s, inc;
                reg signed [16:0] e_out;
                if (div_quot[66]) begin
                    sig64 = div_quot[66:3];
                    g     = div_quot[2];
                    r     = div_quot[1];
                    s     = div_quot[0] | (div_rem != 70'd0);
                    e_out = div_exp;
                end else begin
                    sig64 = div_quot[65:2];
                    g     = div_quot[1];
                    r     = div_quot[0];
                    s     = (div_rem != 70'd0);
                    e_out = div_exp - 17'sd1;
                end
                inc = g & (r | s | sig64[0]);
                rnd = {1'b0, sig64} + {64'd0, inc};
                if (rnd[64]) begin
                    e_out = e_out + 17'sd1;
                    sig64 = {1'b1, rnd[63:1]};
                end else begin
                    sig64 = rnd[63:0];
                end
                out_res <= {res_sign, e_out[14:0], sig64};
                out_aux <= FP80_ONE;
                flag_pe <= g | r | s;
                done    <= 1'b1;
                state   <= T_IDLE;
            end else begin : blk_tdiv_step
                reg [69:0] rem_sub;
                reg        qb;
                if (div_rem >= div_den) begin
                    rem_sub = div_rem - div_den;
                    qb      = 1'b1;
                end else begin
                    rem_sub = div_rem;
                    qb      = 1'b0;
                end
                div_quot <= {div_quot[66:0], qb};
                div_rem  <= {rem_sub[68:0], 1'b0};
                cnt      <= cnt - 7'd1;
            end
        end

        T_ATAN_LOOP: begin
            if (!sh_phase) begin
                sh_tmp   <= shared_sh_out; // cx >>> idx
                sh_phase <= 1'b1;
            end else begin
                sh_phase <= 1'b0;
                cx <= cordic_x;
                cy <= cordic_y;
                cz <= cordic_z;
                if (idx == 6'd63) begin
                    state <= T_ATAN_FIN;
                end else begin
                    idx <= idx + 6'd1;
                end
            end
        end

        T_ATAN_FIN: begin : blk_atan_fin
            reg [67:0] ang;
            ang = cz[71] ? 68'd0 : cz[67:0];
            if (atan_swap) ang = PI2_Q64 - ang;
            if (atan_negx) ang = PI_Q64 - ang;
            bkm_m      <= ang;
            res_sign   <= atan_negy;
            q64_to_mul <= 1'b0;
            q64_set_pe <= 1'b1;
            state      <= T_Q64_PACK;
        end

        T_F2X_LOOP: begin
            if (bkm_acc >= log2_lut68) begin
                bkm_acc <= bkm_acc - log2_lut68;
                bkm_m   <= bkm_m + bkm_m_sh;
            end
            if (idx == 6'd63) begin
                state <= T_F2X_FIN;
            end else begin
                idx <= idx + 6'd1;
            end
        end

        T_F2X_FIN: begin : blk_f2x_fin
            reg [67:0] diff_m;
            diff_m = bkm_m - 68'h1_00000000_00000000;
            if (!f2x_neg) begin
                bkm_m      <= diff_m;
                res_sign   <= 1'b0;
                q64_to_mul <= 1'b0;
                q64_set_pe <= (diff_m != 68'd0);
                state      <= T_Q64_PACK;
            end else begin
                // -(2^|x| - 1) / 2^|x| via shared T_DIV_SETUP
                res_sign <= 1'b1;
                bkm_acc  <= bkm_m;  // den = 2^|x|
                bkm_m    <= diff_m; // num = 2^|x| - 1
                state    <= T_DIV_SETUP;
            end
        end

        T_LOG_LOOP: begin : blk_log_step
            reg [67:0] m_try;
            m_try = bkm_m + bkm_m_sh;
            if (m_try <= 68'h2_00000000_00000000) begin
                bkm_m   <= m_try;
                bkm_acc <= bkm_acc + log2_lut68;
            end
            if (idx == 6'd63) begin
                state <= T_LOG_FIN;
            end else begin
                idx <= idx + 6'd1;
            end
        end

        T_LOG_FIN: begin : blk_log_fin
            // log2(x) = div_exp + (1.0 - bkm_acc)
            reg [67:0] frac_pos;
            reg [79:0] log2_fp;
            reg        lsign;
            reg signed [16:0] e_int;
            reg [6:0]  lz_l;
            reg [63:0] sig_l;
            reg [79:0] comb80;
            reg signed [16:0] exp_l;
            frac_pos = 68'h1_00000000_00000000 - bkm_acc;
            if (div_exp == 17'sd0) begin
                bkm_m      <= frac_pos;
                res_sign   <= 1'b0;
                q64_to_mul <= 1'b1;
                q64_set_pe <= 1'b0;
                state      <= T_Q64_PACK;
            end else if (div_exp < 17'sd0 && ((-div_exp) == 17'sd1)) begin
                bkm_m      <= bkm_acc;
                res_sign   <= 1'b1;
                q64_to_mul <= 1'b1;
                q64_set_pe <= 1'b0;
                state      <= T_Q64_PACK;
            end else begin
                lsign  = (div_exp < 17'sd0);
                e_int  = lsign ? ((-div_exp) - 17'sd1) : div_exp;
                if (ub_inf) begin
                    out_res <= {lsign ^ ub_sign, 15'h7FFF, 64'h8000000000000000};
                    done    <= 1'b1;
                    state   <= T_IDLE;
                end else begin
                    log_sign_r <= lsign;
                    log_exp_r  <= 17'sd16383 + 17'sd15;
                    log_comb80 <= {e_int[15:0], (lsign ? bkm_acc[63:0] : frac_pos[63:0])};
                    state      <= T_LOG_NORM;
                end
            end
        end

        T_Q64_PACK: begin : blk_shared_q64_pack
            reg [79:0] fp_p;
            reg [6:0]  lz_b;
            fp_p = q64_round(res_sign, pk_m, pk_lz);
            pk_busy <= 1'b0;
            if (!pk_busy) begin
                pk_m    <= bkm_m;
                pk_lz   <= 7'd0;
                pk_busy <= 1'b1;
            end else if (pk_m != 68'd0 && !pk_m[67]) begin
                if (pk_m[67:60] == 8'd0) begin
                    pk_m  <= {pk_m[59:0], 8'd0};
                    pk_lz <= pk_lz + 7'd8;
                end else begin
                    pk_m  <= {pk_m[66:0], 1'b0};
                    pk_lz <= pk_lz + 7'd1;
                end
                pk_busy <= 1'b1;
            end else if (q64_to_aux) begin
                out_aux    <= fp_p;
                q64_to_aux <= 1'b0;
                flag_pe    <= q64_set_pe;
                done       <= 1'b1;
                state      <= T_IDLE;
            end else if (!q64_to_mul) begin
                out_res <= fp_p;
                if (q64_cos_next) begin
                    bkm_m        <= bkm_acc;
                    res_sign     <= cos_sign_r;
                    q64_cos_next <= 1'b0;
                    q64_to_aux   <= 1'b1;
                end else begin
                    flag_pe <= q64_set_pe;
                    done    <= 1'b1;
                    state   <= T_IDLE;
                end
            end else if (fp_p[78:0] == 79'd0) begin
                out_res <= {res_sign ^ ub_sign, 79'd0};
                done    <= 1'b1;
                state   <= T_IDLE;
            end else if (ub_inf) begin
                out_res <= {res_sign ^ ub_sign, 15'h7FFF, 64'h8000000000000000};
                done    <= 1'b1;
                state   <= T_IDLE;
            end else begin
                mul_a  <= fp_p;
                mul_b  <= in_b;
                mul_sa <= res_sign;
                mul_sb <= ub_sign;
                mul_ea <= {2'b00, fp_p[78:64]};
                mul_eb <= (ub_exp == 15'd0) ? 17'sd1 : {2'b00, ub_exp};
                state  <= T_MUL_NORM;
            end
        end

        T_LOG_NORM: begin
            if (!log_comb80[79]) begin
                if (log_comb80[79:72] == 8'd0) begin
                    log_comb80 <= {log_comb80[71:0], 8'd0};
                    log_exp_r  <= log_exp_r - 17'sd8;
                end else begin
                    log_comb80 <= {log_comb80[78:0], 1'b0};
                    log_exp_r  <= log_exp_r - 17'sd1;
                end
            end else begin
                mul_a  <= {log_sign_r, log_exp_r[14:0], log_comb80[79:16]};
                mul_b  <= in_b;
                mul_sa <= log_sign_r;
                mul_sb <= ub_sign;
                mul_ea <= log_exp_r;
                mul_eb <= (ub_exp == 15'd0) ? 17'sd1 : {2'b00, ub_exp};
                state  <= T_MUL_NORM;
            end
        end

        T_MUL_NORM: begin
            if (!mul_a[63] && mul_a[63:0] != 64'd0) begin
                mul_a[63:0] <= {mul_a[62:0], 1'b0};
                mul_ea      <= mul_ea - 17'sd1;
            end else if (!mul_b[63] && mul_b[63:0] != 64'd0) begin
                mul_b[63:0] <= {mul_b[62:0], 1'b0};
                mul_eb      <= mul_eb - 17'sd1;
            end else begin
                state <= T_MUL_0;
            end
        end

        T_MUL_0: begin
            state <= T_MUL_1;
        end
        T_MUL_1: begin
            state <= T_MUL_2;
        end
        T_MUL_2: begin
            state <= T_MUL_3;
        end
        T_MUL_3: begin : blk_tmul_fin
            reg [63:0]  sig64;
            reg [64:0]  rnd;
            reg         g, r, s, inc;
            reg signed [16:0] exp_m;
            if (mul_p128[127]) begin
                exp_m = mul_ea + mul_eb - 17'sd16383 + 17'sd1;
                sig64 = mul_p128[127:64];
                g     = mul_p128[63];
                r     = mul_p128[62];
                s     = |mul_p128[61:0];
            end else begin
                exp_m = mul_ea + mul_eb - 17'sd16383;
                sig64 = mul_p128[126:63];
                g     = mul_p128[62];
                r     = mul_p128[61];
                s     = |mul_p128[60:0];
            end
            inc = g & (r | s | sig64[0]);
            rnd = {1'b0, sig64} + {64'd0, inc};
            if (rnd[64]) begin
                exp_m = exp_m + 17'sd1;
                sig64 = {1'b1, rnd[63:1]};
            end else begin
                sig64 = rnd[63:0];
            end
            if (fyl2xp1_small) begin : blk_small_p2
                reg [79:0] p_fp;
                reg [6:0]  lz_b;
                fyl2xp1_small <= 1'b0;
                if (exp_m >= 17'sd32767) begin
                    flag_oe <= 1'b1;
                    out_res <= {mul_sa ^ mul_sb, 15'h7FFF, 64'h8000000000000000};
                    done    <= 1'b1;
                    state   <= T_IDLE;
                end else if (exp_m <= 17'sd0) begin
                    flag_ue <= 1'b1;
                    out_res <= {mul_sa ^ mul_sb, 79'd0};
                    done    <= 1'b1;
                    state   <= T_IDLE;
                end else begin
                    p_fp = {mul_sa ^ mul_sb, exp_m[14:0], sig64};
                    mul_a  <= p_fp;
                    mul_b  <= in_b;
                    mul_sa <= p_fp[79];
                    mul_sb <= ub_sign;
                    mul_ea <= {2'b00, p_fp[78:64]};
                    mul_eb <= (ub_exp == 15'd0) ? 17'sd1 : {2'b00, ub_exp};
                    state  <= T_MUL_NORM;
                end
            end else begin
                if (exp_m >= 17'sd32767) begin
                    flag_oe <= 1'b1;
                    out_res <= {mul_sa ^ mul_sb, 15'h7FFF, 64'h8000000000000000};
                end else if (exp_m <= 17'sd0) begin
                    flag_ue <= 1'b1;
                    out_res <= {mul_sa ^ mul_sb, 79'd0};
                end else begin
                    out_res <= {mul_sa ^ mul_sb, exp_m[14:0], sig64};
                end
                flag_pe <= g | r | s;
                done    <= 1'b1;
                state   <= T_IDLE;
            end
        end

        default: state <= T_IDLE;
        endcase
    end
end

endmodule
