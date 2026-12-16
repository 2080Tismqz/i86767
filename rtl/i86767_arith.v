// SPDX-License-Identifier: Apache-2.0
// i86767_arith.v - IEEE-754 80-bit Extended Precision Arithmetic Engine
// Operations: ADD, SUB, MUL, DIV, SQRT, CMP, RNDINT, SCALE, XTRACT, FPREM
`timescale 1ns/1ps

module i86767_arith (
    input  wire        clk,
    input  wire        rst_n,
    input wire ratio_req, ratio_sign,
    input wire [67:0] ratio_num, ratio_den,
    input wire signed [16:0] ratio_exp,
    input  wire        start,
    input  wire [3:0]  op,
    input  wire [1:0]  rc,       // Rounding Control: 00=RN, 01=-Inf, 10=+Inf, 11=RZ
    input  wire [1:0]  pc,       // Precision Control: 00=24b, 10=53b, 11=64b
    input  wire [79:0] in_a,
    input  wire [79:0] in_b,
    output reg  [79:0] out_res,
    output reg  [79:0] out_aux,  // For XTRACT (exponent as fp80)
    output reg         done,
    output reg         cc_c0,
    output reg         cc_c1,
    output reg         cc_c2,
    output reg         cc_c3,
    output reg         flag_ie,
    output reg         flag_ze,
    output reg         flag_oe,
    output reg         flag_ue,
    output reg         flag_pe,
    // Shared 16-DSP pipelined 64x64 multiplier interface (3-cycle latency)
    output wire [63:0] mul_a64,
    output wire [63:0] mul_b64,
    input  wire [127:0] mul_p128
);

`include "i86767_pkg.vh"

localparam [3:0]
    ARITH_ADD    = 4'd0,
    ARITH_SUB    = 4'd1,
    ARITH_MUL    = 4'd2,
    ARITH_DIV    = 4'd3,
    ARITH_SQRT   = 4'd4,
    ARITH_CMP    = 4'd5,
    ARITH_RNDINT = 4'd6,
    ARITH_SCALE  = 4'd7,
    ARITH_XTRACT = 4'd8,
    ARITH_PREM   = 4'd9,
    ARITH_PREM1  = 4'd10,
    ARITH_UCMP   = 4'd11;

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
            2'b00: round_inc = g & (r | s | lsb);
            2'b01: round_inc = sign & inexact;
            2'b10: round_inc = (~sign) & inexact;
            2'b11: round_inc = 1'b0;
        endcase
    end
endfunction

localparam [3:0]
    S_IDLE     = 4'd0,
    S_ADD_EXEC = 4'd1,
    S_MUL_0    = 4'd10,
    S_MUL_1    = 4'd2,
    S_MUL_2    = 4'd3,
    S_MUL_3    = 4'd4,
    S_RND_OUT  = 4'd5,
    S_DIV_LOOP = 4'd6,
    S_SQRT_LOOP= 4'd7,
    S_PREM_LOOP= 4'd8,
    S_NORM_RND = 4'd9,
    S_UNPACK   = 4'd11,
    S_RINT     = 4'd12;

reg [3:0]  state;
reg [3:0]  cur_op;
reg [1:0]  cur_rc;
reg [1:0]  cur_pc;

// Unpacked operands
reg        sa, sb;
reg signed [16:0] ea, eb;
reg [63:0] ma, mb;
reg        a_zero, a_inf, a_nan, a_snan;
reg        b_zero, b_inf, b_nan, b_snan;

// Shared result registers before normalization & rounding
reg        res_sign;
reg signed [16:0] res_exp;
reg [67:0] res_sig; // [67]=overflow bit, [66]=int bit, [65:3]=frac, [2]=G, [1]=R, [0]=S

// Normalization pipeline registers (breaks 34.8 ns S_NORM_RND path for 40 MHz)
reg underflow_pending;
reg [66:0]        norm67_r;
reg signed [16:0] exp_n_r;

// DIV datapath
reg [68:0] div_rem;
reg [67:0] div_den;
reg [66:0] div_quot;
reg [6:0]  cnt;

// SQRT datapath
reg [68:0]  sqrt_rem;
reg [66:0]  sqrt_root;
reg [131:0] sqrt_rad;

// PREM datapath
reg [64:0] prem_rem;
reg [64:0] prem_den;
reg signed [16:0] prem_exp;
reg [2:0]  prem_qlow;
reg [6:0]  prem_steps;
reg        is_prem1;

// Combinational unpacking wires for start cycle
wire        ua_sign = in_a[79];
wire [14:0] ua_exp  = in_a[78:64];
wire [63:0] ua_sig  = in_a[63:0];
wire        ua_zero = (ua_exp == 15'd0) && (ua_sig == 64'd0);
wire        ua_inf  = (ua_exp == 15'h7FFF) && (ua_sig[62:0] == 63'd0);
wire        ua_nan  = (ua_exp == 15'h7FFF) && (ua_sig[62:0] != 63'd0);
wire        ua_snan = ua_nan && !ua_sig[62];

wire        ub_sign = in_b[79];
wire [14:0] ub_exp  = in_b[78:64];
wire [63:0] ub_sig  = in_b[63:0];
wire        ub_zero = (ub_exp == 15'd0) && (ub_sig == 64'd0);
wire        ub_inf  = (ub_exp == 15'h7FFF) && (ub_sig[62:0] == 63'd0);
wire        ub_nan  = (ub_exp == 15'h7FFF) && (ub_sig[62:0] != 63'd0);
wire        ub_snan = ub_nan && !ub_sig[62];

// The FPU keeps in_a, in_b, op and CW stable until done. Normal values
// dispatch immediately. Only an unnormal significand takes the slow path.
wire norm_a = !ua_sig[63] && |ua_sig && !ua_nan && !ua_inf;
wire norm_b = !ub_sig[63] && |ub_sig && !ub_nan && !ub_inf;
wire [63:0] ua_mnorm = state == S_UNPACK ? ma : ua_sig;
wire [63:0] ub_mnorm = state == S_UNPACK ? mb : ub_sig;
wire signed [16:0] ua_enorm = state == S_UNPACK ? ea : ua_exp == 0 ? 17'sd1 : {2'b00,ua_exp};
wire signed [16:0] ub_enorm = state == S_UNPACK ? eb : ub_exp == 0 ? 17'sd1 : {2'b00,ub_exp};

// FRNDINT uses a fixed-point mask instead of a right/round/left barrel chain.
// The ROM output is registered and is only consumed in S_RINT.
(* rom_style = "block" *) reg [63:0] int_masks [0:63];
reg [63:0] int_mask;
integer mask_i;
initial for (mask_i=0; mask_i<64; mask_i=mask_i+1)
    int_masks[mask_i] = 64'hffffffffffffffff << (63-mask_i);
wire [5:0] mask_index = ua_enorm[5:0] + 6'd1;
always @(posedge clk) int_mask <= int_masks[mask_index];

// Shared 32x32 multiplier operand mux (4-cycle sequential 64x64)
assign mul_a64 = ma;
assign mul_b64 = mb;

// Helper for SNaN/QNaN selection (quietize SNaN)
function automatic [79:0] pick_nan(
    input a_n, input a_s, input [79:0] a_v,
    input b_n, input b_s, input [79:0] b_v
);
    begin
        if (a_n && !b_n)
            pick_nan = {a_v[79:63], 1'b1, a_v[61:0]};
        else if (!a_n && b_n)
            pick_nan = {b_v[79:63], 1'b1, b_v[61:0]};
        else if (a_n && b_n)
            // Prefer larger payload or quietized A
            pick_nan = (a_v[61:0] >= b_v[61:0]) ? {a_v[79:63], 1'b1, a_v[61:0]}
                                                : {b_v[79:63], 1'b1, b_v[61:0]};
        else
            pick_nan = FP80_QNAN_IND;
    end
endfunction

always @(posedge clk) begin
    if (!rst_n) begin
        state      <= S_IDLE;
        out_res    <= 80'd0;
        out_aux    <= 80'd0;
        done       <= 1'b0;
        cc_c0      <= 1'b0;
        cc_c1      <= 1'b0;
        cc_c2      <= 1'b0;
        cc_c3      <= 1'b0;
        flag_ie    <= 1'b0;
        flag_ze    <= 1'b0;
        flag_oe    <= 1'b0;
        flag_ue    <= 1'b0;
        flag_pe    <= 1'b0;
        cur_op     <= 4'd0;
        cur_rc     <= 2'd0;
        cur_pc     <= 2'd3;
        sa         <= 1'b0;
        sb         <= 1'b0;
        ea         <= 17'sd0;
        eb         <= 17'sd0;
        ma         <= 64'd0;
        mb         <= 64'd0;
        a_zero     <= 1'b0;
        a_inf      <= 1'b0;
        a_nan      <= 1'b0;
        a_snan     <= 1'b0;
        b_zero     <= 1'b0;
        b_inf      <= 1'b0;
        b_nan      <= 1'b0;
        b_snan     <= 1'b0;
        res_sign   <= 1'b0;
        res_exp    <= 17'sd0;
        res_sig    <= 68'd0;
        norm67_r   <= 67'd0;
        exp_n_r    <= 17'sd0;
        div_rem    <= 68'd0;
        div_den    <= 68'd0;
        div_quot   <= 67'd0;
        cnt        <= 7'd0;
        sqrt_rem   <= 69'd0;
        sqrt_root  <= 67'd0;
        sqrt_rad   <= 132'd0;
        prem_rem   <= 65'd0;
        prem_den   <= 65'd0;
        prem_exp   <= 17'sd0;
        prem_qlow  <= 3'd0;
        prem_steps <= 7'd0;
        is_prem1   <= 1'b0;
    end else begin
        done <= 1'b0;

        case (state)
        S_IDLE, S_UNPACK: begin
            if (state == S_IDLE && ratio_req) begin
                cur_pc <= 2'b11;
                cur_rc <= 2'b00;
                flag_pe <= 0;
                res_exp <= ratio_exp;
                res_sign <= ratio_sign;
                div_rem <= {1'b0,ratio_num};
                div_den <= ratio_den;
                div_quot <= 0;
                cnt <= 67;
                state <= S_DIV_LOOP;
            end else if (state == S_IDLE && start && (norm_a || norm_b)) begin
                ma <= ua_sig; mb <= ub_sig;
                ea <= ua_enorm; eb <= ub_enorm;
                state <= S_UNPACK;
            end else if (state == S_UNPACK && ((norm_a && !ma[63]) || (norm_b && !mb[63]))) begin
                if (norm_a && !ma[63]) begin ma <= {ma[62:0],1'b0}; ea <= ea-17'sd1; end
                if (norm_b && !mb[63]) begin mb <= {mb[62:0],1'b0}; eb <= eb-17'sd1; end
            end else if (start || state == S_UNPACK) begin
                state <= S_IDLE;
                flag_ie <= 1'b0;
                flag_ze <= 1'b0;
                flag_oe <= 1'b0;
                flag_ue <= 1'b0;
                flag_pe <= 1'b0;
                cur_op  <= op;
                cur_rc  <= rc;
                cur_pc  <= pc;

                sa <= ua_sign; ea <= ua_enorm; ma <= ua_mnorm;
                a_zero <= ua_zero; a_inf <= ua_inf; a_nan <= ua_nan; a_snan <= ua_snan;

                // For SUB, flip sign of B before add path
                sb <= (op == ARITH_SUB) ? ~ub_sign : ub_sign;
                eb <= ub_enorm; mb <= ub_mnorm;
                b_zero <= ub_zero; b_inf <= ub_inf; b_nan <= ub_nan; b_snan <= ub_snan;

                case (op)
                ARITH_ADD,
                ARITH_SUB: begin : blk_add_pre
                    reg eff_sb;
                    eff_sb = (op == ARITH_SUB) ? ~ub_sign : ub_sign;
                    if (ua_nan || ub_nan) begin
                        flag_ie <= ua_snan | ub_snan;
                        out_res <= pick_nan(ua_nan, ua_snan, in_a, ub_nan, ub_snan, in_b);
                        done    <= 1'b1;
                    end else if (ua_inf && ub_inf) begin
                        if (ua_sign != eff_sb) begin
                            flag_ie <= 1'b1;
                            out_res <= FP80_QNAN_IND;
                        end else begin
                            out_res <= {ua_sign, 15'h7FFF, 64'h8000000000000000};
                        end
                        done <= 1'b1;
                    end else if (ua_inf) begin
                        out_res <= {ua_sign, 15'h7FFF, 64'h8000000000000000};
                        done    <= 1'b1;
                    end else if (ub_inf) begin
                        out_res <= {eff_sb, 15'h7FFF, 64'h8000000000000000};
                        done    <= 1'b1;
                    end else if (ua_zero && ub_zero) begin
                        out_res <= {((ua_sign == eff_sb) ? ua_sign : (rc == 2'b01)), 79'd0};
                        done    <= 1'b1;
                    end else if (ua_zero) begin
                        out_res <= {eff_sb, in_b[78:0]};
                        done    <= 1'b1;
                    end else if (ub_zero) begin
                        out_res <= in_a;
                        done    <= 1'b1;
                    end else begin
                        state <= S_ADD_EXEC;
                    end
                end

                ARITH_MUL: begin
                    if (ua_nan || ub_nan) begin
                        flag_ie <= ua_snan | ub_snan;
                        out_res <= pick_nan(ua_nan, ua_snan, in_a, ub_nan, ub_snan, in_b);
                        done    <= 1'b1;
                    end else if ((ua_inf && ub_zero) || (ua_zero && ub_inf)) begin
                        flag_ie <= 1'b1;
                        out_res <= FP80_QNAN_IND;
                        done    <= 1'b1;
                    end else if (ua_inf || ub_inf) begin
                        out_res <= {(ua_sign ^ ub_sign), 15'h7FFF, 64'h8000000000000000};
                        done    <= 1'b1;
                    end else if (ua_zero || ub_zero) begin
                        out_res <= {(ua_sign ^ ub_sign), 79'd0};
                        done    <= 1'b1;
                    end else begin
                        state  <= S_MUL_0;
                    end
                end

                ARITH_DIV: begin
                    if (ua_nan || ub_nan) begin
                        flag_ie <= ua_snan | ub_snan;
                        out_res <= pick_nan(ua_nan, ua_snan, in_a, ub_nan, ub_snan, in_b);
                        done    <= 1'b1;
                    end else if ((ua_inf && ub_inf) || (ua_zero && ub_zero)) begin
                        flag_ie <= 1'b1;
                        out_res <= FP80_QNAN_IND;
                        done    <= 1'b1;
                    end else if (ub_zero) begin
                        flag_ze <= 1'b1;
                        out_res <= {(ua_sign ^ ub_sign), 15'h7FFF, 64'h8000000000000000};
                        done    <= 1'b1;
                    end else if (ua_inf) begin
                        out_res <= {(ua_sign ^ ub_sign), 15'h7FFF, 64'h8000000000000000};
                        done    <= 1'b1;
                    end else if (ua_zero || ub_inf) begin
                        out_res <= {(ua_sign ^ ub_sign), 79'd0};
                        done    <= 1'b1;
                    end else begin
                        res_sign <= ua_sign ^ ub_sign;
                        res_exp  <= ua_enorm - ub_enorm + 17'sd16383;
                        div_rem  <= {4'd0, ua_mnorm};
                        div_den  <= {4'd0, ub_mnorm};
                        div_quot <= 67'd0;
                        // P5 dynamic CW.PC early-stop: 24b=27b (14 cyc), 53b=56b (28 cyc), 64b=67b (34 cyc)
                        cnt      <= (pc == 2'b00) ? 7'd27 : (pc == 2'b10) ? 7'd56 : 7'd67;
                        state    <= S_DIV_LOOP;
                    end
                end

                ARITH_SQRT: begin
                    if (ua_nan) begin
                        flag_ie <= ua_snan;
                        out_res <= {ua_sign, 15'h7FFF, 1'b1, ua_sig[61:0]};
                        done    <= 1'b1;
                    end else if (ua_zero) begin
                        out_res <= {ua_sign, 79'd0}; // sqrt(-0) = -0 per IEEE
                        done    <= 1'b1;
                    end else if (ua_sign) begin
                        flag_ie <= 1'b1;
                        out_res <= FP80_QNAN_IND;
                        done    <= 1'b1;
                    end else if (ua_inf) begin
                        out_res <= FP80_PINF;
                        done    <= 1'b1;
                    end else begin : blk_sqrt_init
                        reg signed [16:0] eu;
                        eu = ua_enorm - 17'sd16383;
                        res_sign <= 1'b0;
                        if (eu[0]) begin
                            // Odd unbiased exponent: 2 * sig * 2^(eu-1)
                            res_exp  <= ((eu - 17'sd1) >>> 1) + 17'sd16383;
                            sqrt_rad <= {ua_mnorm, 68'd0}; // top 2 bits at [131:130] = 2'b10 or 2'b11
                        end else begin
                            res_exp  <= (eu >>> 1) + 17'sd16383;
                            sqrt_rad <= {1'b0, ua_mnorm, 67'd0}; // top 2 bits at [131:130] = 2'b01
                        end
                        sqrt_rem  <= 69'd0;
                        sqrt_root <= 67'd0;
                        // P5 dynamic CW.PC early-stop: 24b=26b (13 cyc), 53b=56b (28 cyc), 64b=66b (33 cyc)
                        cnt       <= (pc == 2'b00) ? 7'd26 : (pc == 2'b10) ? 7'd56 : 7'd66;
                        state     <= S_SQRT_LOOP;
                    end
                end

                ARITH_CMP,
                ARITH_UCMP: begin
                    if (ua_nan || ub_nan) begin
                        // FUCOM* (ARITH_UCMP): only SNaN raises IE; QNaN is quiet
                        flag_ie <= (op == ARITH_UCMP) ? (ua_snan | ub_snan) : 1'b1;
                        cc_c3 <= 1'b1; cc_c2 <= 1'b1; cc_c0 <= 1'b1;
                    end else if (ua_zero && ub_zero) begin
                        cc_c3 <= 1'b1; cc_c2 <= 1'b0; cc_c0 <= 1'b0;
                    end else if (ua_inf && ub_inf) begin
                        if (ua_sign == ub_sign) begin
                            cc_c3 <= 1'b1; cc_c2 <= 1'b0; cc_c0 <= 1'b0;
                        end else if (ua_sign) begin
                            cc_c3 <= 1'b0; cc_c2 <= 1'b0; cc_c0 <= 1'b1; // A < B
                        end else begin
                            cc_c3 <= 1'b0; cc_c2 <= 1'b0; cc_c0 <= 1'b0; // A > B
                        end
                    end else if (ua_inf) begin
                        cc_c3 <= 1'b0; cc_c2 <= 1'b0; cc_c0 <= ua_sign;
                    end else if (ub_inf) begin
                        cc_c3 <= 1'b0; cc_c2 <= 1'b0; cc_c0 <= ~ub_sign;
                    end else if (ua_zero) begin
                        cc_c3 <= 1'b0; cc_c2 <= 1'b0; cc_c0 <= ~ub_sign;
                    end else if (ub_zero) begin
                        cc_c3 <= 1'b0; cc_c2 <= 1'b0; cc_c0 <= ua_sign;
                    end else if (ua_sign != ub_sign) begin
                        cc_c3 <= 1'b0; cc_c2 <= 1'b0; cc_c0 <= ua_sign;
                    end else if (ua_enorm == ub_enorm && ua_mnorm == ub_mnorm) begin
                        cc_c3 <= 1'b1; cc_c2 <= 1'b0; cc_c0 <= 1'b0;
                    end else begin : blk_cmp_mag
                        reg a_gt_b_mag;
                        a_gt_b_mag = (ua_enorm > ub_enorm) || ((ua_enorm == ub_enorm) && (ua_mnorm > ub_mnorm));
                        cc_c3 <= 1'b0; cc_c2 <= 1'b0;
                        cc_c0 <= ua_sign ? a_gt_b_mag : ~a_gt_b_mag;
                    end
                    cc_c1 <= 1'b0;
                    done  <= 1'b1;
                end

                ARITH_RNDINT: begin
                    if (ua_nan) begin
                        flag_ie <= ua_snan;
                        out_res <= {ua_sign, 15'h7FFF, 1'b1, ua_sig[61:0]};
                        done    <= 1'b1;
                    end else if (ua_inf || ua_zero) begin
                        out_res <= in_a;
                        done    <= 1'b1;
                    end else begin : blk_rndint
                        integer eu;
                        reg g, r, s, inc;
                        eu = ua_enorm - 16383;
                        if (eu >= 63) begin
                            out_res <= {ua_sign, ua_enorm[14:0], ua_mnorm};
                            done    <= 1'b1;
                        end else if (eu < 0) begin
                            if (eu == -1) begin
                                g = ua_mnorm[63];
                                r = ua_mnorm[62];
                                s = |ua_mnorm[61:0];
                            end else begin
                                g = 1'b0; r = 1'b0; s = 1'b1;
                            end
                            inc = round_inc(ua_sign, rc, 1'b0, g, r, s);
                            flag_pe <= 1'b1;
                            out_res <= inc ? {ua_sign, 15'h3FFF, 64'h8000000000000000} : {ua_sign, 79'd0};
                            done <= 1'b1;
                        end else begin
                            state <= S_RINT;
                        end
                    end
                end

                ARITH_SCALE: begin
                    // ST(0) = in_a, ST(1) = in_b -> ST(0) * 2^trunc(ST(1))
                    if (ua_nan || ub_nan) begin
                        flag_ie <= ua_snan | ub_snan;
                        out_res <= pick_nan(ua_nan, ua_snan, in_a, ub_nan, ub_snan, in_b);
                        done    <= 1'b1;
                    end else if (ub_inf) begin
                        if (ub_sign && ua_inf) begin
                            flag_ie <= 1'b1; out_res <= FP80_QNAN_IND;
                        end else if (!ub_sign && ua_zero) begin
                            flag_ie <= 1'b1; out_res <= FP80_QNAN_IND;
                        end else if (ub_sign) begin
                            out_res <= {ua_sign, 79'd0};
                        end else begin
                            out_res <= {ua_sign, 15'h7FFF, 64'h8000000000000000};
                        end
                        done <= 1'b1;
                    end else if (ua_zero || ua_inf) begin
                        out_res <= in_a;
                        done    <= 1'b1;
                    end else begin : blk_scale
                        integer eb_unb, sh_b;
                        reg signed [31:0] scale_val;
                        reg signed [31:0] new_exp;
                        eb_unb = ub_enorm - 16383;
                        if (ub_zero || eb_unb < 0) begin
                            scale_val = 0;
                        end else if (eb_unb >= 16) begin
                            scale_val = ub_sign ? -32'sd100000 : 32'sd100000;
                        end else begin
                            sh_b = 15 - eb_unb;
                            scale_val = $signed({16'd0, (ub_mnorm[63:48] >> sh_b[3:0])});
                            if (ub_sign) scale_val = -scale_val;
                        end
                        new_exp = $signed({{15{ua_enorm[16]}}, ua_enorm}) + scale_val;
                        res_sign <= ua_sign;
                        if (new_exp > 32'sd32767)
                            res_exp <= 17'sd32767;
                        else if (new_exp < -32'sd100)
                            res_exp <= -17'sd100;
                        else
                            res_exp <= new_exp[16:0];
                        res_sig  <= {1'b0, ua_mnorm, 3'b000};
                        state    <= S_NORM_RND;
                    end
                end

                ARITH_XTRACT: begin
                    // out_aux = exponent as fp80, out_res = significand in [1,2)
                    if (ua_nan) begin
                        flag_ie <= ua_snan;
                        out_res <= {ua_sign, 15'h7FFF, 1'b1, ua_sig[61:0]};
                        out_aux <= {ua_sign, 15'h7FFF, 1'b1, ua_sig[61:0]};
                        done    <= 1'b1;
                    end else if (ua_inf) begin
                        out_res <= in_a;
                        out_aux <= FP80_PINF;
                        done    <= 1'b1;
                    end else if (ua_zero) begin
                        flag_ze <= 1'b1;
                        out_res <= in_a;
                        out_aux <= FP80_NINF;
                        done    <= 1'b1;
                    end else begin : blk_xtract
                        reg signed [16:0] eu;
                        reg [15:0] e_abs;
                        reg [6:0]  lz_e;
                        eu = ua_enorm - 17'sd16383;
                        out_res <= {ua_sign, 15'h3FFF, ua_mnorm};
                        if (eu == 0) begin
                            out_aux <= FP80_ZERO;
                        end else begin
                            e_abs = eu[16] ? (~eu[15:0] + 16'd1) : eu[15:0];
                            lz_e  = clz64({e_abs, 48'd0});
                            out_aux <= {eu[16], (15'd16383 + 15'd15 - {8'd0, lz_e}), ({e_abs, 48'd0} << lz_e)};
                        end
                        done <= 1'b1;
                    end
                end

                ARITH_PREM,
                ARITH_PREM1: begin
                    is_prem1 <= (op == ARITH_PREM1);
                    if (ua_nan || ub_nan) begin
                        flag_ie <= ua_snan | ub_snan;
                        out_res <= pick_nan(ua_nan, ua_snan, in_a, ub_nan, ub_snan, in_b);
                        cc_c2   <= 1'b0;
                        done    <= 1'b1;
                    end else if (ua_inf || ub_zero) begin
                        flag_ie <= 1'b1;
                        out_res <= FP80_QNAN_IND;
                        cc_c2   <= 1'b0;
                        done    <= 1'b1;
                    end else if (ua_zero || ub_inf) begin
                        out_res <= in_a;
                        cc_c0   <= 1'b0; cc_c1 <= 1'b0; cc_c2 <= 1'b0; cc_c3 <= 1'b0;
                        done    <= 1'b1;
                    end else if (ua_enorm < ub_enorm) begin
                        if ((op == ARITH_PREM1) && (ua_enorm == ub_enorm - 17'sd1) && (ua_mnorm > ub_mnorm)) begin
                            // |a| > |b|/2 -> nearest integer quotient is 1, rem = -(|b| - |a|)
                            res_sign <= ~ua_sign;
                            res_exp  <= ub_enorm - 17'sd1;
                            res_sig  <= {1'b0, ({ub_mnorm, 1'b0} - {1'b0, ua_mnorm}), 2'b00};
                            cc_c0    <= 1'b0; cc_c3 <= 1'b0; cc_c1 <= 1'b1; cc_c2 <= 1'b0;
                            state    <= S_NORM_RND;
                        end else begin
                            out_res <= in_a;
                            cc_c0   <= 1'b0; cc_c1 <= 1'b0; cc_c2 <= 1'b0; cc_c3 <= 1'b0;
                            done    <= 1'b1;
                        end
                    end else begin
                        res_sign   <= ua_sign;
                        prem_rem   <= {1'b0, ua_mnorm};
                        prem_den   <= {1'b0, ub_mnorm};
                        prem_exp   <= ua_enorm;
                        prem_qlow  <= 3'd0;
                        // Do up to 64 steps per FPREM/FPREM1 invocation
                        if ((ua_enorm - ub_enorm) >= 17'sd64) begin
                            prem_steps <= 7'd64;
                            cc_c2      <= 1'b1; // incomplete
                        end else begin
                            prem_steps <= (ua_enorm[6:0] - ub_enorm[6:0]) + 7'd1;
                            cc_c2      <= 1'b0;
                        end
                        state <= S_PREM_LOOP;
                    end
                end

                default: done <= 1'b1;
                endcase
            end
        end

        S_RINT: begin : blk_rint
            reg [63:0] unit_bit;
            reg [64:0] rounded;
            reg guard_bit, sticky_bit, inc;
            unit_bit = int_mask & ~(int_mask << 1);
            guard_bit = |(ma & (unit_bit >> 1));
            sticky_bit = |(ma & ~{1'b1,int_mask[63:1]});
            inc = round_inc(sa, cur_rc, |(ma & unit_bit), guard_bit, 1'b0, sticky_bit);
            rounded = {1'b0, ma & int_mask} + (inc ? {1'b0,unit_bit} : 65'd0);
            out_res <= rounded[64] ? {sa, ea[14:0]+15'd1, 64'h8000000000000000}
                                   : {sa, ea[14:0], rounded[63:0]};
            flag_pe <= guard_bit | sticky_bit;
            done <= 1'b1;
            state <= S_IDLE;
        end

        S_ADD_EXEC: begin : blk_add_exec
            reg        eff_sa, eff_sb;
            reg signed [16:0] exp_hi;
            reg [66:0] sig_hi, sig_lo_raw, sig_lo_shifted;
            reg [67:0] sum_68;
            reg [6:0]  diff_exp;
            reg [66:0] rem_mask;
            reg        sticky;
            if (ea > eb || (ea == eb && ma >= mb)) begin
                exp_hi     = ea;
                diff_exp   = ((ea - eb) > 17'sd66) ? 7'd66 : (ea[6:0] - eb[6:0]);
                eff_sa     = sa;
                eff_sb     = sb;
                sig_hi     = {ma, 3'b000};
                sig_lo_raw = {mb, 3'b000};
            end else begin
                exp_hi     = eb;
                diff_exp   = ((eb - ea) > 17'sd66) ? 7'd66 : (eb[6:0] - ea[6:0]);
                eff_sa     = sb;
                eff_sb     = sa;
                sig_hi     = {mb, 3'b000};
                sig_lo_raw = {ma, 3'b000};
            end
            sig_lo_shifted = sig_lo_raw >> diff_exp;
            if (diff_exp == 7'd0) begin
                sticky = 1'b0;
            end else if (diff_exp >= 7'd66) begin
                sticky = |sig_lo_raw;
            end else begin
                rem_mask = (67'd1 << diff_exp) - 67'd1;
                sticky   = |(sig_lo_raw & rem_mask);
            end
            sig_lo_shifted[0] = sig_lo_shifted[0] | sticky;

            if (eff_sa == eff_sb) begin
                sum_68   = {1'b0, sig_hi} + {1'b0, sig_lo_shifted};
                res_sign <= eff_sa;
                res_exp  <= exp_hi;
                res_sig  <= sum_68;
                state    <= S_NORM_RND;
            end else begin
                sum_68 = {1'b0, sig_hi} - {1'b0, sig_lo_shifted};
                if (sum_68 == 68'd0) begin
                    // Exact cancellation -> +0 (or -0 in round toward -Inf)
                    out_res <= {(cur_rc == 2'b01), 79'd0};
                    done    <= 1'b1;
                    state   <= S_IDLE;
                end else begin
                    res_sign <= eff_sa;
                    res_exp  <= exp_hi;
                    res_sig  <= sum_68;
                    state    <= S_NORM_RND;
                end
            end
        end

        S_MUL_0: begin
            state <= S_MUL_1;
        end
        S_MUL_1: begin
            state <= S_MUL_2;
        end
        S_MUL_2: begin
            state <= S_MUL_3;
        end
        S_MUL_3: begin
            res_sign <= sa ^ sb;
            if (mul_p128[127]) begin
                res_exp <= ea + eb - 17'sd16383 + 17'sd1;
                res_sig <= {1'b0, mul_p128[127:62], |mul_p128[61:0]};
            end else begin
                res_exp <= ea + eb - 17'sd16383;
                res_sig <= {1'b0, mul_p128[126:61], |mul_p128[60:0]};
            end
            state <= S_NORM_RND;
        end

        S_DIV_LOOP: begin
            if (cnt == 7'd0) begin
                if (cur_pc == 2'b00) begin
                    if (div_quot[26]) begin
                        res_sig <= {1'b0, div_quot[26:0], 39'd0, (div_rem != 68'd0)};
                    end else begin
                        res_exp <= res_exp - 17'sd1;
                        res_sig <= {1'b0, div_quot[25:0], 40'd0, (div_rem != 68'd0)};
                    end
                end else if (cur_pc == 2'b10) begin
                    if (div_quot[55]) begin
                        res_sig <= {1'b0, div_quot[55:0], 10'd0, (div_rem != 68'd0)};
                    end else begin
                        res_exp <= res_exp - 17'sd1;
                        res_sig <= {1'b0, div_quot[54:0], 11'd0, (div_rem != 68'd0)};
                    end
                end else begin
                    if (div_quot[66]) begin
                        res_sig <= {1'b0, div_quot[66:1], div_quot[0] | (div_rem != 68'd0)};
                    end else begin
                        res_exp <= res_exp - 17'sd1;
                        res_sig <= {1'b0, div_quot[65:0], (div_rem != 68'd0)};
                    end
                end
                state <= S_NORM_RND;
            end else begin : blk_div_step
                // Use the borrow bit for each restoring step. A Q4.64
                // divisor needs 68 bits plus one for the shifted remainder.
                reg [69:0] d1, d2;
                reg [68:0] r1, r2;
                d1 = {1'b0,div_rem} - {2'b0,div_den};
                r1 = {d1[69] ? div_rem[67:0] : d1[67:0],1'b0};
                d2 = {1'b0,r1} - {2'b0,div_den};
                r2 = {d2[69] ? r1[67:0] : d2[67:0],1'b0};
                div_rem <= cnt == 1 ? r1 : r2;
                div_quot <= cnt == 1 ? {div_quot[65:0],~d1[69]} :
                                       {div_quot[64:0],~d1[69],~d2[69]};
                cnt <= cnt == 1 ? 0 : cnt - 7'd2;
            end
        end

        S_SQRT_LOOP: begin
            if (cnt == 7'd0) begin
                if (cur_pc == 2'b00) begin
                    res_sig <= {1'b0, sqrt_root[25:0], 40'd0, (sqrt_rem != 69'd0)};
                end else if (cur_pc == 2'b10) begin
                    res_sig <= {1'b0, sqrt_root[55:0], 10'd0, (sqrt_rem != 69'd0)};
                end else begin
                    // sqrt_root[65:2] = 64-bit significand, [1]=G, [0]=R, (sqrt_rem!=0)=S
                    res_sig <= {1'b0, sqrt_root[65:0], (sqrt_rem != 69'd0)};
                end
                state   <= S_NORM_RND;
            end else begin : blk_sqrt_step2
                // Exact Radix-4 (2-bit/cycle restoring square root, 33 cycles total)
                reg [68:0] rem1, tr1, r1, rem2, tr2, r2;
                reg [66:0] rt1, rt2;
                rem1 = {sqrt_rem[66:0], sqrt_rad[131:130]};
                tr1  = {sqrt_root, 2'b01};
                if (rem1 >= tr1) begin
                    r1  = rem1 - tr1;
                    rt1 = {sqrt_root[65:0], 1'b1};
                end else begin
                    r1  = rem1;
                    rt1 = {sqrt_root[65:0], 1'b0};
                end
                rem2 = {r1[66:0], sqrt_rad[129:128]};
                tr2  = {rt1, 2'b01};
                if (rem2 >= tr2) begin
                    r2  = rem2 - tr2;
                    rt2 = {rt1[65:0], 1'b1};
                end else begin
                    r2  = rem2;
                    rt2 = {rt1[65:0], 1'b0};
                end
                sqrt_rem  <= r2;
                sqrt_root <= rt2;
                sqrt_rad  <= {sqrt_rad[127:0], 4'b0000};
                cnt       <= cnt - 7'd2;
            end
        end

        S_PREM_LOOP: begin
            if (prem_steps == 7'd0) begin
                if (prem_rem == 65'd0) begin
                    out_res <= {res_sign, 79'd0};
                    cc_c0   <= prem_qlow[2];
                    cc_c3   <= prem_qlow[1];
                    cc_c1   <= prem_qlow[0];
                    done    <= 1'b1;
                    state   <= S_IDLE;
                end else if (is_prem1 && !cc_c2 && (({prem_rem[63:0], 1'b0} > prem_den) || (({prem_rem[63:0], 1'b0} == prem_den) && prem_qlow[0]))) begin : blk_prem1_adj
                    reg [64:0] r_adj;
                    reg [2:0]  q_adj;
                    r_adj = prem_den - prem_rem;
                    q_adj = prem_qlow + 3'd1;
                    res_sign <= ~res_sign;
                    cc_c0    <= q_adj[2];
                    cc_c3    <= q_adj[1];
                    cc_c1    <= q_adj[0];
                    res_exp  <= prem_exp;
                    res_sig  <= {1'b0, r_adj[63:0], 3'b000};
                    state    <= S_NORM_RND;
                end else begin
                    cc_c0   <= prem_qlow[2];
                    cc_c3   <= prem_qlow[1];
                    cc_c1   <= prem_qlow[0];
                    res_exp <= prem_exp;
                    res_sig <= {1'b0, prem_rem[63:0], 3'b000};
                    // Note: prem_rem[64] is 0 after last subtract against normalized prem_den
                    if (prem_rem[64]) begin
                        res_exp <= prem_exp + 17'sd1;
                        res_sig <= {1'b0, prem_rem[64:1], prem_rem[0], 2'b00};
                    end
                    state <= S_NORM_RND;
                end
            end else begin : blk_prem_step
                reg [64:0] r_sub;
                reg        q_bit;
                if (prem_rem >= prem_den) begin
                    r_sub = prem_rem - prem_den;
                    q_bit = 1'b1;
                end else begin
                    r_sub = prem_rem;
                    q_bit = 1'b0;
                end
                prem_qlow <= {prem_qlow[1:0], q_bit};
                if (prem_steps == 7'd1) begin
                    prem_rem <= r_sub;
                end else begin
                    prem_rem <= {r_sub[63:0], 1'b0};
                    prem_exp <= prem_exp - 17'sd1;
                end
                prem_steps <= prem_steps - 7'd1;
            end
        end

        S_NORM_RND: begin : blk_norm_stage1
            underflow_pending <= 0;
            // Stage 1: Normalize res_sig[67:0] -> norm67_r[66] == 1
            if (res_sig[67]) begin
                norm67_r <= {res_sig[67:2], res_sig[1] | res_sig[0]};
                exp_n_r  <= res_exp + 17'sd1;
                state    <= S_RND_OUT;
            end else if (res_sig[66:0] == 67'd0) begin
                out_res  <= {res_sign, 79'd0};
                done     <= 1'b1;
                state    <= S_IDLE;
            end else begin
                if (res_sig[66]) begin
                    norm67_r <= res_sig[66:0];
                    exp_n_r <= res_exp;
                    state <= S_RND_OUT;
                end else if (res_sig[66:59] == 0) begin
                    res_sig <= {1'b0,res_sig[58:0],8'd0};
                    res_exp <= res_exp - 17'sd8;
                end else begin
                    res_sig <= {1'b0,res_sig[65:0],1'b0};
                    res_exp <= res_exp - 17'sd1;
                end
            end
        end

        S_RND_OUT: begin : blk_rnd_stage2
            reg [63:0] sig64;
            reg        g, r, s, lsb, inc;
            reg [64:0] rounded;
            reg signed [16:0] exp_f;
            reg [66:0] sub67;

            // Shift only on underflow, retaining a sticky LSB at each step.
            if (exp_n_r <= 17'sd0 && exp_n_r > -17'sd66) begin
                if (exp_n_r <= -17'sd7) begin
                    norm67_r <= {8'd0,norm67_r[66:9],|norm67_r[8:0]};
                    exp_n_r <= exp_n_r + 17'sd8;
                end else begin
                    norm67_r <= {1'b0,norm67_r[66:2],|norm67_r[1:0]};
                    exp_n_r <= exp_n_r + 17'sd1;
                end
                underflow_pending <= 1'b1;
            end else begin
            sub67 = exp_n_r <= -17'sd66 ? 67'd1 : norm67_r;
            exp_f = (underflow_pending || exp_n_r <= 0) ? 17'sd0 : exp_n_r;
            if (cur_pc == 2'b00) begin
                sig64   = {sub67[66:43], 40'd0};
                lsb     = sub67[43];
                g       = sub67[42];
                r       = sub67[41];
                s       = |sub67[40:0];
                inc     = round_inc(res_sign, cur_rc, lsb, g, r, s);
            end else if (cur_pc == 2'b10) begin
                sig64   = {sub67[66:14], 11'd0};
                lsb     = sub67[14];
                g       = sub67[13];
                r       = sub67[12];
                s       = |sub67[11:0];
                inc     = round_inc(res_sign, cur_rc, lsb, g, r, s);
            end else begin
                sig64   = sub67[66:3];
                lsb     = sub67[3];
                g       = sub67[2];
                r       = sub67[1];
                s       = sub67[0];
                inc     = round_inc(res_sign, cur_rc, lsb, g, r, s);
            end

            rounded = {1'b0,sig64} + (inc ? (cur_pc == 2'b00 ? 65'd1 << 40 :
                cur_pc == 2'b10 ? 65'd1 << 11 : 65'd1) : 65'd0);
            flag_pe <= g | r | s;
            if (exp_f == 0 && (g | r | s))
                flag_ue <= 1'b1;

            if (rounded[64]) begin
                exp_f = exp_f + 17'sd1;
                sig64 = {1'b1, rounded[63:1]};
            end else begin
                sig64 = rounded[63:0];
                if (exp_f == 17'sd0 && sig64[63])
                    exp_f = 17'sd1;
            end

            if (exp_f >= 17'sd32767) begin
                flag_oe <= 1'b1;
                flag_pe <= 1'b1;
                if (cur_rc == 2'b00 || (cur_rc == 2'b01 && res_sign) || (cur_rc == 2'b10 && !res_sign))
                    out_res <= {res_sign, 15'h7FFF, 64'h8000000000000000};
                else
                    out_res <= {res_sign, 15'h7FFE, 64'hFFFFFFFFFFFFFFFF};
            end else if (sig64 == 64'd0) begin
                out_res <= {res_sign, 79'd0};
            end else begin
                out_res <= {res_sign, exp_f[14:0], sig64};
            end
            done  <= 1'b1;
            state <= S_IDLE;
        end

        end
        default: state <= S_IDLE;
        endcase
    end
end

endmodule
