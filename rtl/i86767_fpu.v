// SPDX-License-Identifier: Apache-2.0
// i86767_fpu.v - Intel 8087 Math Coprocessor Top-Level RTL
// 8x80-bit Register Stack, Full D8..DF Decoder, 16-bit Bus Master
`timescale 1ns/1ps

module i86767_fpu #(
    parameter ADDR_W = 20
) (
    input  wire        clk,
    input  wire        rst_n,

    // Coprocessor command interface from CPU
    input  wire        cmd_valid,
    input  wire [2:0]  cmd_opcode,   // 0..7 => D8..DF
    input  wire [7:0]  cmd_modrm,
    input  wire [ADDR_W-1:0] cmd_ea,
    input  wire        cmd_has_mem,
    output wire        fpu_busy,
    output wire        fpu_mem_active,
    output wire        fpu_int,

    // Memory master bus (shared with CPU via SoC arbiter)
    output reg         mem_req,
    output reg         mem_we,
    output reg  [ADDR_W-1:0] mem_addr,
    output reg  [15:0] mem_wdata,
    output reg         mem_word,
    input  wire [15:0] mem_rdata,
    input  wire        mem_ready,

    // Debug outputs
    output wire [15:0] dbg_cw,
    output wire [15:0] dbg_sw,
    output wire [15:0] dbg_tw,
    output wire [79:0] dbg_st0
);

`include "i86767_pkg.vh"

// Tag helper: 00=Valid, 01=Zero, 10=Special (Inf/NaN/Denorm), 11=Empty
function automatic [1:0] calc_tag(input [79:0] v);
    begin
        if (v[78:64] == 15'd0 && v[63:0] == 64'd0)
            calc_tag = 2'b01; // Zero
        else if (v[78:64] == 15'h7FFF || v[78:64] == 15'd0 || !v[63])
            calc_tag = 2'b10; // Special
        else
            calc_tag = 2'b00; // Valid normal
    end
endfunction

// Architectural Registers
// One physical write per cycle. The valid bits preserve the reset
// value without resetting RAM contents or exposing old data.
(* ram_style = "distributed" *) reg [79:0] st_reg [0:7];
reg [7:0] st_valid;
reg st_we;
reg [2:0] st_addr, second_addr;
reg [79:0] st_data, second_data;
reg second_write;
reg [2:0]  top;
reg [15:0] cw;    // Control Word (reset 037Fh)
reg [15:0] sw;    // Status Word (reset 0000h)
reg [15:0] tw;    // Tag Word (reset FFFFh)
reg [19:0] fip;   // Instruction pointer (debug/env)
reg [19:0] fdp;   // Data pointer
reg [10:0] fop;   // Last opcode

wire [79:0] stack_top = st_valid[top] ? st_reg[top] : 80'b0;
assign dbg_cw  = cw;
assign dbg_sw  = {fpu_busy, sw[14], top, sw[10:0]};
assign dbg_tw  = tw;
assign dbg_st0 = stack_top;
assign fpu_int = |(sw[5:0] & ~cw[5:0]); // ES/IR bit when unmasked exception

// Submodules
reg        conv_start;
reg [3:0]  conv_op;
reg [79:0] conv_in;
wire [79:0] conv_out;
wire       conv_done, conv_ie, conv_oe, conv_ue, conv_pe;

i86767_conv u_conv (
    .clk     (clk),
    .rst_n   (rst_n),
    .start   (conv_start),
    .op      (conv_op),
    .rc      (cw[11:10]),
    .in_data (conv_in),
    .out_data(conv_out),
    .done    (conv_done),
    .flag_ie (conv_ie),
    .flag_oe (conv_oe),
    .flag_ue (conv_ue),
    .flag_pe (conv_pe)
);

reg        arith_start;
reg [3:0]  arith_op;
reg [79:0] arith_a, arith_b;
wire [79:0] arith_res, arith_aux;
wire       arith_done;
wire       arith_c0, arith_c1, arith_c2, arith_c3;
wire       arith_ie, arith_ze, arith_oe, arith_ue, arith_pe;

wire [63:0] arith_mul_a64, arith_mul_b64;
wire [79:0] trans_mul_a, trans_mul_b;
wire product_req;
wire trans_active;
wire [63:0] shared_mul_a64;
wire [63:0] shared_mul_b64;
reg  [63:0] smul_a_r, smul_b_r;
(* use_dsp = "yes" *) reg [127:0] smul_p1;
reg [127:0] smul_p2;
always @(posedge clk) begin
    smul_a_r <= shared_mul_a64;
    smul_b_r <= shared_mul_b64;
    smul_p1  <= smul_a_r * smul_b_r;
    smul_p2  <= smul_p1;
end
wire [127:0] shared_mul_p128 = smul_p2;

wire ratio_req, ratio_sign;
wire [67:0] ratio_num, ratio_den;
wire [16:0] ratio_exp;
i86767_arith u_arith (
    .ratio_req(ratio_req), .ratio_sign(ratio_sign),
    .ratio_num(ratio_num), .ratio_den(ratio_den), .ratio_exp(ratio_exp),
    .clk     (clk),
    .rst_n   (rst_n),
    .start   (arith_start || product_req),
    .op      (trans_active ? 4'd2 : arith_op),
    .rc      (trans_active ? 2'b00 : cw[11:10]),
    .pc      (trans_active ? 2'b11 : cw[9:8]),
    .in_a    (trans_active ? trans_mul_a : arith_a),
    .in_b    (trans_active ? trans_mul_b : arith_b),
    .out_res (arith_res),
    .out_aux (arith_aux),
    .done    (arith_done),
    .cc_c0   (arith_c0),
    .cc_c1   (arith_c1),
    .cc_c2   (arith_c2),
    .cc_c3   (arith_c3),
    .flag_ie (arith_ie),
    .flag_ze (arith_ze),
    .flag_oe (arith_oe),
    .flag_ue (arith_ue),
    .flag_pe (arith_pe),
    .mul_a64 (arith_mul_a64),
    .mul_b64 (arith_mul_b64),
    .mul_p128(shared_mul_p128)
);

reg        trans_start;
reg [2:0]  trans_op;
reg [79:0] trans_a, trans_b;
wire [79:0] trans_res, trans_aux;
wire       trans_done;
wire       trans_ie, trans_ze, trans_oe, trans_ue, trans_pe, trans_c2;

i86767_trans u_trans (
    .ratio_req(ratio_req), .ratio_sign(ratio_sign),
    .ratio_num(ratio_num), .ratio_den(ratio_den), .ratio_exp(ratio_exp),
    .ratio_done(arith_done), .ratio_result(arith_res), .ratio_pe(arith_pe),
    .clk     (clk),
    .rst_n   (rst_n),
    .start   (trans_start),
    .op      (trans_op),
    .rc      (cw[11:10]),
    .in_a    (trans_a),
    .in_b    (trans_b),
    .out_res (trans_res),
    .out_aux (trans_aux),
    .done    (trans_done),
    .flag_ie (trans_ie),
    .flag_ze (trans_ze),
    .flag_oe (trans_oe),
    .flag_ue (trans_ue),
    .flag_pe (trans_pe),
    .flag_c2 (trans_c2),
    .mul_overflow(arith_oe), .mul_underflow(arith_ue),
    .product_req(product_req), .mul_a(trans_mul_a), .mul_b(trans_mul_b)
);

// FSM States
localparam [3:0]
    F_IDLE       = 4'd0,
    F_MEM_RD     = 4'd1,
    F_MEM_RD_W   = 4'd2,
    F_CONV_IN    = 4'd3,
    F_EXEC       = 4'd4,
    F_TRANS      = 4'd5,
    F_CONV_OUT   = 4'd6,
    F_MEM_WR     = 4'd7,
    F_MEM_WR_W   = 4'd8,
    F_SAVE_NEXT  = 4'd9,
    F_RSTOR_NEXT = 4'd10;

reg [3:0]  state;
reg [3:0]  mem_ret_state;
reg        busy;
reg        mem_active;

assign fpu_busy       = busy || second_write;
assign fpu_mem_active = mem_active;
assign trans_active = state == F_TRANS;
assign shared_mul_a64 = arith_mul_a64;
assign shared_mul_b64 = arith_mul_b64;

// Decoded instruction context
reg [2:0]  cur_esc;
reg [7:0]  cur_modrm;
reg [ADDR_W-1:0] cur_ea;
reg        cur_has_mem;

wire [2:0] m_reg = cur_modrm[5:3];
wire [2:0] m_rm  = cur_modrm[2:0];

// Action categories after load/before store
localparam [4:0]
    ACT_NONE      = 5'd0,
    ACT_PUSH      = 5'd1,
    ACT_STORE     = 5'd2,
    ACT_ARITH_ST0 = 5'd3,  // ST(0) = op(ST(0), operand)
    ACT_ARITH_STI = 5'd4,  // ST(i) = op(ST(i), ST(0)) or rev
    ACT_CMP       = 5'd5,  // Compare ST(0) vs operand
    ACT_SQRT      = 5'd6,
    ACT_RNDINT    = 5'd7,
    ACT_SCALE     = 5'd8,
    ACT_XTRACT    = 5'd9,
    ACT_PREM      = 5'd10,
    ACT_FPTAN     = 5'd11,
    ACT_FPATAN    = 5'd12,
    ACT_F2XM1     = 5'd13,
    ACT_FYL2X     = 5'd14,
    ACT_FYL2XP1   = 5'd15,
    ACT_FLDENV    = 5'd16,
    ACT_FRSTOR    = 5'd17,
    ACT_FLDCW     = 5'd18,
    ACT_FSIN      = 5'd19,
    ACT_FCOS      = 5'd20,
    ACT_FSINCOS   = 5'd21;

reg [4:0]  cur_act;
reg [3:0]  cur_arith_op;
reg [3:0]  cur_conv_out_op;
reg [2:0]  cur_trans_op;
reg [1:0]  cur_pop_cnt; // 0, 1, 2
reg        cur_rev;     // reverse A/B in arith (FSUBR/FDIVR)
reg [2:0]  cur_dest_i;  // ST(i) destination index
reg        cur_mem_is_write;
reg        cur_fsave_init;

// 14-byte / 10-byte staging buffer
reg [7:0]  mbuf [0:15];
reg [6:0]  m_idx;
reg [6:0]  m_len;
reg [ADDR_W-1:0] m_ptr;
wire [2:0] next_slot = top + 3'd1;
reg [2:0]  save_reg_idx; // 0..7 for FSAVE/FRSTOR
wire [2:0] save_slot = top + save_reg_idx;
wire [2:0] next_save_slot = save_slot + 3'd1;
wire [2:0] stack_read_i = (state == F_IDLE) ? top + cmd_modrm[2:0] :
                          (state == F_SAVE_NEXT) ? next_save_slot : save_slot;
wire [79:0] stack_i = st_valid[stack_read_i] ? st_reg[stack_read_i] : 80'b0;
wire [79:0] stack_next = st_valid[next_slot] ? st_reg[next_slot] : 80'b0;
reg [79:0] op_val;       // Loaded/converted FP80 operand

// Helper task to set stack register & tag
task automatic set_st(input [2:0] idx, input [79:0] val);
    begin
        st_we = 1'b1;
        st_addr = idx;
        st_data = val;
        tw[idx*2 +: 2] <= calc_tag(val);
    end
endtask

// FXCH, FXTRACT and paired trig results have two destinations.
task automatic set_second(input [2:0] idx, input [79:0] val);
    begin
        second_addr <= idx;
        second_data <= val;
        second_write <= 1'b1;
    end
endtask

// Helper task to pop stack k times
task automatic pop_stack(input [1:0] cnt);
    reg [2:0] p0, p1;
    begin
        p0 = top;
        p1 = top + 3'd1;
        if (cnt == 2'd1) begin
            tw[p0*2 +: 2] <= 2'b11;
            top <= top + 3'd1;
        end else if (cnt == 2'd2) begin
            tw[p0*2 +: 2] <= 2'b11;
            tw[p1*2 +: 2] <= 2'b11;
            top <= top + 3'd2;
        end
    end
endtask

// Helper: start memory read of n bytes from ea
task automatic start_mem_read(input [ADDR_W-1:0] addr_base, input [6:0] nbytes);
    begin
        m_ptr <= addr_base;
        m_len <= nbytes;
        m_idx <= 7'd0;
        mem_active <= 1'b1;
        state <= F_MEM_RD;
    end
endtask

// Helper: start memory write of n bytes to ea
task automatic start_mem_write(input [ADDR_W-1:0] addr_base, input [6:0] nbytes);
    begin
        m_ptr <= addr_base;
        m_len <= nbytes;
        m_idx <= 7'd0;
        mem_active <= 1'b1;
        state <= F_MEM_WR;
    end
endtask

// Helper: pack 14-byte real-mode x87 environment into mbuf[0..13]
task automatic pack_env14;
    reg [15:0] sw_cur;
    begin
        sw_cur = {busy, sw[14], top, sw[10:0]};
        mbuf[0]  <= cw[7:0];     mbuf[1]  <= cw[15:8];
        mbuf[2]  <= sw_cur[7:0]; mbuf[3]  <= sw_cur[15:8];
        mbuf[4]  <= tw[7:0];     mbuf[5]  <= tw[15:8];
        mbuf[6]  <= fip[7:0];    mbuf[7]  <= fip[15:8];
        mbuf[8]  <= fop[7:0];    mbuf[9]  <= {fip[19:16], 1'b0, fop[10:8]};
        mbuf[10] <= fdp[7:0];    mbuf[11] <= fdp[15:8];
        mbuf[12] <= 8'd0;        mbuf[13] <= {fdp[19:16], 4'd0};
    end
endtask

// Helper: pack 80-bit value into mbuf[0..9]
task automatic pack_fp80_mbuf(input [79:0] v);
    integer k;
    begin
        for (k = 0; k < 10; k = k + 1)
            mbuf[k] <= v[k*8 +: 8];
    end
endtask

wire [79:0] mbuf80 = {mbuf[9], mbuf[8], mbuf[7], mbuf[6], mbuf[5],
                      mbuf[4], mbuf[3], mbuf[2], mbuf[1], mbuf[0]};

integer i;

always @(posedge clk) begin
    st_we = 0;
    st_data = 0;
    st_addr = 0;
    if (!rst_n) begin
        second_write <= 1'b0;
        st_valid <= 8'b0;
        for (i = 0; i < 16; i = i + 1) mbuf[i] <= 8'd0;
        top        <= 3'd0;
        cw         <= 16'h037F;
        sw         <= 16'h0000;
        tw         <= 16'hFFFF;
        fip        <= 20'd0;
        fdp        <= 20'd0;
        fop        <= 11'd0;
        state      <= F_IDLE;
        mem_ret_state <= F_IDLE;
        busy       <= 1'b0;
        mem_active <= 1'b0;
        mem_req    <= 1'b0;
        mem_we     <= 1'b0;
        mem_addr   <= 20'd0;
        mem_wdata  <= 16'd0;
        mem_word   <= 1'b0;
        conv_start  <= 1'b0;
        conv_op     <= 4'd0;
        conv_in     <= 80'd0;
        arith_start <= 1'b0;
        arith_op    <= 4'd0;
        arith_a     <= 80'd0;
        arith_b     <= 80'd0;
        trans_start <= 1'b0;
        trans_op    <= 3'd0;
        trans_a     <= 80'd0;
        trans_b     <= 80'd0;
        cur_esc     <= 3'd0;
        cur_modrm   <= 8'd0;
        cur_ea      <= 20'd0;
        cur_has_mem <= 1'b0;
        cur_act     <= ACT_NONE;
        cur_arith_op    <= 4'd0;
        cur_conv_out_op <= 4'd0;
        cur_trans_op    <= 3'd0;
        cur_pop_cnt     <= 2'd0;
        cur_rev         <= 1'b0;
        cur_dest_i      <= 3'd0;
        cur_mem_is_write<= 1'b0;
        cur_fsave_init  <= 1'b0;
        m_idx       <= 7'd0;
        m_len       <= 7'd0;
        m_ptr       <= 20'd0;
        save_reg_idx<= 3'd0;
        op_val      <= 80'd0;
    end else begin
        conv_start  <= 1'b0;
        arith_start <= 1'b0;
        trans_start <= 1'b0;

        case (state)
        F_IDLE: begin
            busy       <= 1'b0;
            mem_active <= 1'b0;
            mem_req    <= 1'b0;

            if (second_write) begin
                set_st(second_addr,second_data);
                second_write <= 1'b0;
            end else if (cmd_valid) begin
                cur_esc     <= cmd_opcode;
                cur_modrm   <= cmd_modrm;
                cur_ea      <= cmd_ea;
                cur_has_mem <= cmd_has_mem;
                fop         <= {cmd_opcode, cmd_modrm};
                if (cmd_has_mem) fdp <= cmd_ea;

                // Defaults
                cur_act          <= ACT_NONE;
                cur_pop_cnt      <= 2'd0;
                cur_rev          <= 1'b0;
                cur_dest_i       <= 3'd0;
                cur_mem_is_write <= 1'b0;
                cur_fsave_init   <= 1'b0;
                busy             <= 1'b1;

                if (cmd_has_mem) begin
                    // =====================================================
                    // MEMORY OPERAND INSTRUCTIONS (mod != 11)
                    // =====================================================
                    case (cmd_opcode)
                    3'd0: begin // D8: m32fp arith (FADD/FMUL/FCOM/FCOMP/FSUB/FSUBR/FDIV/FDIVR)
                        conv_op <= 4'd0; // FP32 -> FP80
                        case (cmd_modrm[5:3])
                            3'd0: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd0; end // FADD
                            3'd1: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd2; end // FMUL
                            3'd2: begin cur_act <= ACT_CMP;       cur_pop_cnt <= 2'd0; end // FCOM
                            3'd3: begin cur_act <= ACT_CMP;       cur_pop_cnt <= 2'd1; end // FCOMP
                            3'd4: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd1; cur_rev <= 1'b0; end // FSUB
                            3'd5: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd1; cur_rev <= 1'b1; end // FSUBR
                            3'd6: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd3; cur_rev <= 1'b0; end // FDIV
                            3'd7: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd3; cur_rev <= 1'b1; end // FDIVR
                        endcase
                        start_mem_read(cmd_ea, 7'd4);
                    end

                    3'd1: begin // D9: FLD/FST/FSTP m32fp, FLDENV, FLDCW, FSTENV, FSTCW
                        case (cmd_modrm[5:3])
                            3'd0: begin // FLD m32fp
                                conv_op <= 4'd0;
                                cur_act <= ACT_PUSH;
                                start_mem_read(cmd_ea, 7'd4);
                            end
                            3'd2, 3'd3: begin // FST / FSTP m32fp
                                cur_conv_out_op  <= 4'd6; // FP80 -> FP32
                                cur_pop_cnt      <= (cmd_modrm[5:3] == 3'd3) ? 2'd1 : 2'd0;
                                cur_mem_is_write <= 1'b1;
                                m_ptr      <= cmd_ea;
                                m_len      <= 7'd4;
                                mem_active <= 1'b1;
                                conv_op    <= 4'd6;
                                conv_in    <= stack_top;
                                conv_start <= 1'b1;
                                state      <= F_CONV_OUT;
                            end
                            3'd4: begin // FLDENV m14byte
                                cur_act <= ACT_FLDENV;
                                start_mem_read(cmd_ea, 7'd14);
                            end
                            3'd5: begin // FLDCW m16
                                cur_act <= ACT_FLDCW;
                                start_mem_read(cmd_ea, 7'd2);
                            end
                            3'd6: begin // FSTENV m14byte
                                pack_env14();
                                cw[5:0] <= 6'b111111; // Mask all exceptions per x87 FSTENV
                                start_mem_write(cmd_ea, 7'd14);
                            end
                            3'd7: begin // FSTCW m16
                                mbuf[0] <= cw[7:0];
                                mbuf[1] <= cw[15:8];
                                start_mem_write(cmd_ea, 7'd2);
                            end
                            default: begin busy <= 1'b0; end
                        endcase
                    end

                    3'd2: begin // DA: m32int arith
                        conv_op <= 4'd3; // INT32 -> FP80
                        case (cmd_modrm[5:3])
                            3'd0: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd0; end
                            3'd1: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd2; end
                            3'd2: begin cur_act <= ACT_CMP;       cur_pop_cnt <= 2'd0; end
                            3'd3: begin cur_act <= ACT_CMP;       cur_pop_cnt <= 2'd1; end
                            3'd4: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd1; cur_rev <= 1'b0; end
                            3'd5: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd1; cur_rev <= 1'b1; end
                            3'd6: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd3; cur_rev <= 1'b0; end
                            3'd7: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd3; cur_rev <= 1'b1; end
                        endcase
                        start_mem_read(cmd_ea, 7'd4);
                    end

                    3'd3: begin // DB: FILD/FIST/FISTP m32int, FLD/FSTP m80fp
                        case (cmd_modrm[5:3])
                            3'd0: begin // FILD m32int
                                conv_op <= 4'd3;
                                cur_act <= ACT_PUSH;
                                start_mem_read(cmd_ea, 7'd4);
                            end
                            3'd2, 3'd3: begin // FIST / FISTP m32int
                                cur_pop_cnt      <= (cmd_modrm[5:3] == 3'd3) ? 2'd1 : 2'd0;
                                cur_mem_is_write <= 1'b1;
                                m_ptr      <= cmd_ea;
                                m_len      <= 7'd4;
                                mem_active <= 1'b1;
                                conv_op    <= 4'd9; // FP80 -> INT32
                                conv_in    <= stack_top;
                                conv_start <= 1'b1;
                                state      <= F_CONV_OUT;
                            end
                            3'd5: begin // FLD m80fp (no conversion!)
                                cur_act <= ACT_PUSH;
                                start_mem_read(cmd_ea, 7'd10);
                            end
                            3'd7: begin // FSTP m80fp
                                pack_fp80_mbuf(stack_top);
                                pop_stack(2'd1);
                                start_mem_write(cmd_ea, 7'd10);
                            end
                            default: begin busy <= 1'b0; end
                        endcase
                    end

                    3'd4: begin // DC: m64fp arith
                        conv_op <= 4'd1; // FP64 -> FP80
                        case (cmd_modrm[5:3])
                            3'd0: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd0; end
                            3'd1: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd2; end
                            3'd2: begin cur_act <= ACT_CMP;       cur_pop_cnt <= 2'd0; end
                            3'd3: begin cur_act <= ACT_CMP;       cur_pop_cnt <= 2'd1; end
                            3'd4: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd1; cur_rev <= 1'b0; end
                            3'd5: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd1; cur_rev <= 1'b1; end
                            3'd6: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd3; cur_rev <= 1'b0; end
                            3'd7: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd3; cur_rev <= 1'b1; end
                        endcase
                        start_mem_read(cmd_ea, 7'd8);
                    end

                    3'd5: begin // DD: FLD/FST/FSTP m64fp, FRSTOR, FSAVE, FSTSW
                        case (cmd_modrm[5:3])
                            3'd0: begin // FLD m64fp
                                conv_op <= 4'd1;
                                cur_act <= ACT_PUSH;
                                start_mem_read(cmd_ea, 7'd8);
                            end
                            3'd2, 3'd3: begin // FST / FSTP m64fp
                                cur_pop_cnt      <= (cmd_modrm[5:3] == 3'd3) ? 2'd1 : 2'd0;
                                cur_mem_is_write <= 1'b1;
                                m_ptr      <= cmd_ea;
                                m_len      <= 7'd8;
                                mem_active <= 1'b1;
                                conv_op    <= 4'd7; // FP80 -> FP64
                                conv_in    <= stack_top;
                                conv_start <= 1'b1;
                                state      <= F_CONV_OUT;
                            end
                            3'd4: begin // FRSTOR m94byte (14B env + 8*10B stack)
                                cur_act      <= ACT_FRSTOR;
                                save_reg_idx <= 3'd0;
                                start_mem_read(cmd_ea, 7'd14);
                            end
                            3'd6: begin // FSAVE m94byte
                                pack_env14();
                                cur_fsave_init <= 1'b1;
                                save_reg_idx   <= 3'd0;
                                start_mem_write(cmd_ea, 7'd14);
                            end
                            3'd7: begin // FSTSW m16
                                mbuf[0] <= sw[7:0];
                                mbuf[1] <= {1'b0, sw[14], top, sw[10:8]}; // B=0 when idle
                                start_mem_write(cmd_ea, 7'd2);
                            end
                            default: begin busy <= 1'b0; end
                        endcase
                    end

                    3'd6: begin // DE: m16int arith
                        conv_op <= 4'd2; // INT16 -> FP80
                        case (cmd_modrm[5:3])
                            3'd0: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd0; end
                            3'd1: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd2; end
                            3'd2: begin cur_act <= ACT_CMP;       cur_pop_cnt <= 2'd0; end
                            3'd3: begin cur_act <= ACT_CMP;       cur_pop_cnt <= 2'd1; end
                            3'd4: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd1; cur_rev <= 1'b0; end
                            3'd5: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd1; cur_rev <= 1'b1; end
                            3'd6: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd3; cur_rev <= 1'b0; end
                            3'd7: begin cur_act <= ACT_ARITH_ST0; cur_arith_op <= 4'd3; cur_rev <= 1'b1; end
                        endcase
                        start_mem_read(cmd_ea, 7'd2);
                    end

                    3'd7: begin // DF: FILD/FIST/FISTP m16, FBLD/FBSTP m80bcd, FILD/FISTP m64int
                        case (cmd_modrm[5:3])
                            3'd0: begin // FILD m16int
                                conv_op <= 4'd2;
                                cur_act <= ACT_PUSH;
                                start_mem_read(cmd_ea, 7'd2);
                            end
                            3'd2, 3'd3: begin // FIST / FISTP m16int
                                cur_pop_cnt      <= (cmd_modrm[5:3] == 3'd3) ? 2'd1 : 2'd0;
                                cur_mem_is_write <= 1'b1;
                                m_ptr      <= cmd_ea;
                                m_len      <= 7'd2;
                                mem_active <= 1'b1;
                                conv_op    <= 4'd8; // FP80 -> INT16
                                conv_in    <= stack_top;
                                conv_start <= 1'b1;
                                state      <= F_CONV_OUT;
                            end
                            3'd4: begin // FBLD m80bcd
                                conv_op <= 4'd5; // BCD80 -> FP80
                                cur_act <= ACT_PUSH;
                                start_mem_read(cmd_ea, 7'd10);
                            end
                            3'd5: begin // FILD m64int
                                conv_op <= 4'd4; // INT64 -> FP80
                                cur_act <= ACT_PUSH;
                                start_mem_read(cmd_ea, 7'd8);
                            end
                            3'd6: begin // FBSTP m80bcd
                                cur_pop_cnt      <= 2'd1;
                                cur_mem_is_write <= 1'b1;
                                m_ptr      <= cmd_ea;
                                m_len      <= 7'd10;
                                mem_active <= 1'b1;
                                conv_op    <= 4'd11; // FP80 -> BCD80
                                conv_in    <= stack_top;
                                conv_start <= 1'b1;
                                state      <= F_CONV_OUT;
                            end
                            3'd7: begin // FISTP m64int
                                cur_pop_cnt      <= 2'd1;
                                cur_mem_is_write <= 1'b1;
                                m_ptr      <= cmd_ea;
                                m_len      <= 7'd8;
                                mem_active <= 1'b1;
                                conv_op    <= 4'd10; // FP80 -> INT64
                                conv_in    <= stack_top;
                                conv_start <= 1'b1;
                                state      <= F_CONV_OUT;
                            end
                            default: begin busy <= 1'b0; end
                        endcase
                    end
                    endcase
                end else begin
                    // =====================================================
                    // REGISTER-ONLY INSTRUCTIONS (mod == 11)
                    // =====================================================
                    begin : blk_reg_ops
                        reg [2:0] sti;
                        sti = top + cmd_modrm[2:0];
                        case (cmd_opcode)
                        3'd0: begin // D8: op ST(0), ST(i)
                            arith_a <= stack_top;
                            arith_b <= stack_i;
                            case (cmd_modrm[5:3])
                                3'd0: begin cur_act <= ACT_ARITH_ST0; arith_op <= 4'd0; arith_start <= 1'b1; state <= F_EXEC; end
                                3'd1: begin cur_act <= ACT_ARITH_ST0; arith_op <= 4'd2; arith_start <= 1'b1; state <= F_EXEC; end
                                3'd2: begin cur_act <= ACT_CMP; cur_pop_cnt <= 2'd0; arith_op <= 4'd5; arith_start <= 1'b1; state <= F_EXEC; end
                                3'd3: begin cur_act <= ACT_CMP; cur_pop_cnt <= 2'd1; arith_op <= 4'd5; arith_start <= 1'b1; state <= F_EXEC; end
                                3'd4: begin cur_act <= ACT_ARITH_ST0; arith_op <= 4'd1; arith_start <= 1'b1; state <= F_EXEC; end
                                3'd5: begin cur_act <= ACT_ARITH_ST0; arith_op <= 4'd1; arith_a <= stack_i; arith_b <= stack_top; arith_start <= 1'b1; state <= F_EXEC; end
                                3'd6: begin cur_act <= ACT_ARITH_ST0; arith_op <= 4'd3; arith_start <= 1'b1; state <= F_EXEC; end
                                3'd7: begin cur_act <= ACT_ARITH_ST0; arith_op <= 4'd3; arith_a <= stack_i; arith_b <= stack_top; arith_start <= 1'b1; state <= F_EXEC; end
                            endcase
                        end

                        3'd1: begin // D9: FLD ST(i), FXCH, FNOP, FCHS, FABS, constants, transcendentals
                            case (cmd_modrm[5:3])
                            3'd0: begin // FLD ST(i)
                                top <= top - 3'd1;
                                set_st(top - 3'd1, stack_i);
                                sw[14] <= 1'b0;
                                busy <= 1'b0;
                            end
                            3'd1: begin // FXCH ST(i)
                                set_st(top, stack_i);
                                set_second(sti, stack_top);
                                sw[14] <= 1'b0;
                                busy <= 1'b0;
                            end
                            3'd2: begin // FNOP (D0)
                                busy <= 1'b0;
                            end
                            3'd4: begin // E0..E7
                                case (cmd_modrm[2:0])
                                3'd0: begin // FCHS
                                    set_st(top, {~stack_top[79], stack_top[78:0]});
                                    sw[14] <= 1'b0; busy <= 1'b0;
                                end
                                3'd1: begin // FABS
                                    set_st(top, {1'b0, stack_top[78:0]});
                                    sw[14] <= 1'b0; busy <= 1'b0;
                                end
                                3'd4: begin // FTST
                                    cur_act <= ACT_CMP;
                                    arith_op <= 4'd5;
                                    arith_a <= stack_top;
                                    arith_b <= FP80_ZERO;
                                    arith_start <= 1'b1;
                                    state <= F_EXEC;
                                end
                                3'd5: begin // FXAM
                                    sw[9] <= stack_top[79]; // C1 = sign
                                    if (tw[top*2 +: 2] == 2'b11) begin
                                        {sw[14], sw[10], sw[8]} <= 3'b101; // Empty
                                    end else if (stack_top[78:64] == 15'h7FFF) begin
                                        if (stack_top[62:0] == 63'd0)
                                            {sw[14], sw[10], sw[8]} <= 3'b011; // Infinity
                                        else
                                            {sw[14], sw[10], sw[8]} <= 3'b001; // NaN
                                    end else if (stack_top[78:64] == 15'd0) begin
                                        if (stack_top[63:0] == 64'd0)
                                            {sw[14], sw[10], sw[8]} <= 3'b100; // Zero
                                        else
                                            {sw[14], sw[10], sw[8]} <= 3'b110; // Denormal
                                    end else begin
                                        {sw[14], sw[10], sw[8]} <= 3'b010; // Normal
                                    end
                                    busy <= 1'b0;
                                end
                                default: busy <= 1'b0;
                                endcase
                            end
                            3'd5: begin // E8..EE: Constants
                                top <= top - 3'd1;
                                case (cmd_modrm[2:0])
                                    3'd0: set_st(top - 3'd1, FP80_ONE);
                                    3'd1: set_st(top - 3'd1, FP80_L2T);
                                    3'd2: set_st(top - 3'd1, FP80_L2E);
                                    3'd3: set_st(top - 3'd1, FP80_PI);
                                    3'd4: set_st(top - 3'd1, FP80_LG2);
                                    3'd5: set_st(top - 3'd1, FP80_LN2);
                                    default: set_st(top - 3'd1, FP80_ZERO);
                                endcase
                                sw[14] <= 1'b0;
                                busy <= 1'b0;
                            end
                            3'd6, 3'd7: begin // F0..FF: Transcendentals & unary math
                                case (cmd_modrm[3:0])
                                4'h0: begin // F2XM1
                                    cur_act <= ACT_F2XM1;
                                    trans_op <= 3'd2; trans_a <= stack_top; trans_b <= FP80_ZERO;
                                    trans_start <= 1'b1; state <= F_TRANS;
                                end
                                4'h1: begin // FYL2X
                                    cur_act <= ACT_FYL2X;
                                    trans_op <= 3'd3; trans_a <= stack_top; trans_b <= stack_next;
                                    trans_start <= 1'b1; state <= F_TRANS;
                                end
                                4'h2: begin // FPTAN
                                    cur_act <= ACT_FPTAN;
                                    trans_op <= 3'd0; trans_a <= stack_top; trans_b <= FP80_ZERO;
                                    trans_start <= 1'b1; state <= F_TRANS;
                                end
                                4'h3: begin // FPATAN
                                    cur_act <= ACT_FPATAN;
                                    trans_op <= 3'd1; trans_a <= stack_top; trans_b <= stack_next;
                                    trans_start <= 1'b1; state <= F_TRANS;
                                end
                                4'h4: begin // FXTRACT
                                    cur_act <= ACT_XTRACT;
                                    arith_op <= 4'd8; arith_a <= stack_top; arith_b <= FP80_ZERO;
                                    arith_start <= 1'b1; state <= F_EXEC;
                                end
                                4'h6: begin // FDECSTP
                                    top <= top - 3'd1; sw[14] <= 1'b0; busy <= 1'b0;
                                end
                                4'h7: begin // FINCSTP
                                    top <= top + 3'd1; sw[14] <= 1'b0; busy <= 1'b0;
                                end
                                4'h5: begin // FPREM1 (IEEE round-to-nearest-even remainder)
                                    cur_act <= ACT_PREM;
                                    arith_op <= 4'd10; arith_a <= stack_top; arith_b <= stack_next;
                                    arith_start <= 1'b1; state <= F_EXEC;
                                end
                                4'h8: begin // FPREM (truncate toward zero remainder)
                                    cur_act <= ACT_PREM;
                                    arith_op <= 4'd9; arith_a <= stack_top; arith_b <= stack_next;
                                    arith_start <= 1'b1; state <= F_EXEC;
                                end
                                4'h9: begin // FYL2XP1
                                    cur_act <= ACT_FYL2XP1;
                                    trans_op <= 3'd4; trans_a <= stack_top; trans_b <= stack_next;
                                    trans_start <= 1'b1; state <= F_TRANS;
                                end
                                4'hA: begin // FSQRT
                                    cur_act <= ACT_SQRT;
                                    arith_op <= 4'd4; arith_a <= stack_top; arith_b <= FP80_ZERO;
                                    arith_start <= 1'b1; state <= F_EXEC;
                                end
                                4'hB: begin // FSINCOS (D9 FB): ST(0)=sin, then push cos
                                    cur_act <= ACT_FSINCOS;
                                    trans_op <= 3'd7; trans_a <= stack_top; trans_b <= FP80_ZERO;
                                    trans_start <= 1'b1; state <= F_TRANS;
                                end
                                4'hC: begin // FRNDINT
                                    cur_act <= ACT_RNDINT;
                                    arith_op <= 4'd6; arith_a <= stack_top; arith_b <= FP80_ZERO;
                                    arith_start <= 1'b1; state <= F_EXEC;
                                end
                                4'hD: begin // FSCALE
                                    cur_act <= ACT_SCALE;
                                    arith_op <= 4'd7; arith_a <= stack_top; arith_b <= stack_next;
                                    arith_start <= 1'b1; state <= F_EXEC;
                                end
                                4'hE: begin // FSIN (D9 FE)
                                    cur_act <= ACT_FSIN;
                                    trans_op <= 3'd5; trans_a <= stack_top; trans_b <= FP80_ZERO;
                                    trans_start <= 1'b1; state <= F_TRANS;
                                end
                                4'hF: begin // FCOS (D9 FF)
                                    cur_act <= ACT_FCOS;
                                    trans_op <= 3'd6; trans_a <= stack_top; trans_b <= FP80_ZERO;
                                    trans_start <= 1'b1; state <= F_TRANS;
                                end
                                default: busy <= 1'b0;
                                endcase
                            end
                            default: busy <= 1'b0;
                            endcase
                        end

                        3'd2: begin // DA: FUCOMPP (E9)
                            if (cmd_modrm == 8'hE9) begin
                                cur_act <= ACT_CMP; cur_pop_cnt <= 2'd2;
                                arith_op <= 4'd11; arith_a <= stack_top; arith_b <= stack_next;
                                arith_start <= 1'b1; state <= F_EXEC;
                            end else begin
                                busy <= 1'b0;
                            end
                        end

                        3'd3: begin // DB: FENI(E0)/FDISI(E1)/FSETPM(E4)=387/P5 NOP, FCLEX(E2), FINIT(E3)
                            case (cmd_modrm)
                                8'hE0, 8'hE1, 8'hE4: ; // 387/P5 architectural NOPs
                                8'hE2: sw[7:0] <= 8'h00; // FNCLEX (also clear B)
                                8'hE3: begin // FNINIT
                                    cw  <= 16'h037F;
                                    sw  <= 16'h0000;
                                    tw  <= 16'hFFFF;
                                    top <= 3'd0;
                                end
                                default: ;
                            endcase
                            busy <= 1'b0;
                        end

                        3'd4: begin // DC: op ST(i), ST(0) (NOTE bit-3 swap on FSUB/FDIV!)
                            cur_act <= ACT_ARITH_STI;
                            cur_dest_i <= sti;
                            cur_pop_cnt <= 2'd0;
                            case (cmd_modrm[5:3])
                                3'd0: begin arith_op <= 4'd0; arith_a <= stack_i; arith_b <= stack_top; arith_start <= 1'b1; state <= F_EXEC; end // FADD
                                3'd1: begin arith_op <= 4'd2; arith_a <= stack_i; arith_b <= stack_top; arith_start <= 1'b1; state <= F_EXEC; end // FMUL
                                3'd4: begin arith_op <= 4'd1; arith_a <= stack_top; arith_b <= stack_i; arith_start <= 1'b1; state <= F_EXEC; end // FSUBR: ST(0)-ST(i)
                                3'd5: begin arith_op <= 4'd1; arith_a <= stack_i; arith_b <= stack_top; arith_start <= 1'b1; state <= F_EXEC; end // FSUB:  ST(i)-ST(0)
                                3'd6: begin arith_op <= 4'd3; arith_a <= stack_top; arith_b <= stack_i; arith_start <= 1'b1; state <= F_EXEC; end // FDIVR: ST(0)/ST(i)
                                3'd7: begin arith_op <= 4'd3; arith_a <= stack_i; arith_b <= stack_top; arith_start <= 1'b1; state <= F_EXEC; end // FDIV:  ST(i)/ST(0)
                                default: busy <= 1'b0;
                            endcase
                        end

                        3'd5: begin // DD: FFREE, FST, FSTP, FUCOM, FUCOMP
                            case (cmd_modrm[5:3])
                                3'd0: begin tw[sti*2 +: 2] <= 2'b11; busy <= 1'b0; end // FFREE
                                3'd2: begin set_st(sti, stack_top); sw[14] <= 1'b0; busy <= 1'b0; end // FST ST(i)
                                3'd3: begin // FSTP ST(i)
                                    set_st(sti, stack_top);
                                    tw[top*2 +: 2] <= 2'b11;
                                    top <= top + 3'd1;
                                    sw[14] <= 1'b0;
                                    busy <= 1'b0;
                                end
                                3'd4: begin cur_act <= ACT_CMP; cur_pop_cnt <= 2'd0; arith_op <= 4'd11; arith_a <= stack_top; arith_b <= stack_i; arith_start <= 1'b1; state <= F_EXEC; end
                                3'd5: begin cur_act <= ACT_CMP; cur_pop_cnt <= 2'd1; arith_op <= 4'd11; arith_a <= stack_top; arith_b <= stack_i; arith_start <= 1'b1; state <= F_EXEC; end
                                default: busy <= 1'b0;
                            endcase
                        end

                        3'd6: begin // DE: FADDP/FMULP/FCOMPP/FSUBRP/FSUBP/FDIVRP/FDIVP
                            if (cmd_modrm == 8'hD9) begin
                                cur_act <= ACT_CMP; cur_pop_cnt <= 2'd2;
                                arith_op <= 4'd5; arith_a <= stack_top; arith_b <= stack_next;
                                arith_start <= 1'b1; state <= F_EXEC;
                            end else begin
                                cur_act <= ACT_ARITH_STI;
                                cur_dest_i <= sti;
                                cur_pop_cnt <= 2'd1;
                                case (cmd_modrm[5:3])
                                    3'd0: begin arith_op <= 4'd0; arith_a <= stack_i; arith_b <= stack_top; arith_start <= 1'b1; state <= F_EXEC; end // FADDP
                                    3'd1: begin arith_op <= 4'd2; arith_a <= stack_i; arith_b <= stack_top; arith_start <= 1'b1; state <= F_EXEC; end // FMULP
                                    3'd4: begin arith_op <= 4'd1; arith_a <= stack_top; arith_b <= stack_i; arith_start <= 1'b1; state <= F_EXEC; end // FSUBRP
                                    3'd5: begin arith_op <= 4'd1; arith_a <= stack_i; arith_b <= stack_top; arith_start <= 1'b1; state <= F_EXEC; end // FSUBP
                                    3'd6: begin arith_op <= 4'd3; arith_a <= stack_top; arith_b <= stack_i; arith_start <= 1'b1; state <= F_EXEC; end // FDIVRP
                                    3'd7: begin arith_op <= 4'd3; arith_a <= stack_i; arith_b <= stack_top; arith_start <= 1'b1; state <= F_EXEC; end // FDIVP
                                    default: busy <= 1'b0;
                                endcase
                            end
                        end

                        default: busy <= 1'b0; // DF E0 etc.
                        endcase
                    end
                end
            end
        end

        // =================================================================
        // MEMORY READ LOOP (m_len bytes from m_ptr -> mbuf[0..m_len-1])
        // =================================================================
        F_MEM_RD: begin
            if (m_idx >= m_len) begin
                mem_req <= 1'b0;
                if (cur_act == ACT_FLDCW) begin
                    cw <= {mbuf[1], mbuf[0]};
                    mem_active <= 1'b0;
                    busy       <= 1'b0;
                    state      <= F_IDLE;
                end else if (cur_act == ACT_FLDENV) begin
                    cw  <= {mbuf[1], mbuf[0]};
                    sw  <= {mbuf[3], mbuf[2]};
                    tw  <= {mbuf[5], mbuf[4]};
                    top <= mbuf[3][5:3];
                    mem_active <= 1'b0;
                    busy       <= 1'b0;
                    state      <= F_IDLE;
                end else if (cur_act == ACT_FRSTOR) begin
                    cw  <= {mbuf[1], mbuf[0]};
                    sw  <= {mbuf[3], mbuf[2]};
                    tw  <= {mbuf[5], mbuf[4]};
                    top <= mbuf[3][5:3];
                    save_reg_idx <= 3'd0;
                    m_len <= 7'd10;
                    m_idx <= 7'd0;
                    state <= F_RSTOR_NEXT;
                end else if (cur_esc == 3'd3 && m_reg == 3'd5) begin
                    // FLD m80fp: direct push, no conversion!
                    top <= top - 3'd1;
                    set_st(top - 3'd1, mbuf80);
                    sw[14]     <= 1'b0;
                    mem_active <= 1'b0;
                    busy       <= 1'b0;
                    state      <= F_IDLE;
                end else begin
                    // Feed loaded bytes into i86767_conv -> FP80
                    mem_active <= 1'b0;
                    conv_in    <= mbuf80;
                    conv_start <= 1'b1;
                    state      <= F_CONV_IN;
                end
            end else begin
                mem_req       <= 1'b1;
                mem_we        <= 1'b0;
                mem_addr      <= m_ptr;
                mem_word      <= (!m_ptr[0] && (m_len - m_idx) >= 7'd2);
                mem_ret_state <= F_MEM_RD;
                state         <= F_MEM_RD_W;
            end
        end

        F_MEM_RD_W: begin
            if (mem_ready) begin
                mem_req <= 1'b0;
                if (mem_word) begin
                    mbuf[m_idx]     <= mem_rdata[7:0];
                    mbuf[m_idx + 1] <= mem_rdata[15:8];
                    m_idx           <= m_idx + 7'd2;
                    m_ptr           <= m_ptr + 20'd2;
                end else begin
                    mbuf[m_idx]     <= mem_rdata[7:0];
                    m_idx           <= m_idx + 7'd1;
                    m_ptr           <= m_ptr + 20'd1;
                end
                state <= mem_ret_state;
            end
        end

        F_RSTOR_NEXT: begin
            if (m_idx >= 7'd10) begin
                set_st(top + save_reg_idx, mbuf80);
                if (save_reg_idx == 3'd7) begin
                    mem_active <= 1'b0;
                    busy       <= 1'b0;
                    state      <= F_IDLE;
                end else begin
                    save_reg_idx <= save_reg_idx + 3'd1;
                    m_idx <= 7'd0;
                    state <= F_RSTOR_NEXT;
                end
            end else begin
                mem_req       <= 1'b1;
                mem_we        <= 1'b0;
                mem_addr      <= m_ptr;
                mem_word      <= (!m_ptr[0] && (7'd10 - m_idx) >= 7'd2);
                mem_ret_state <= F_RSTOR_NEXT;
                state         <= F_MEM_RD_W;
            end
        end

        // =================================================================
        // INPUT CONVERSION COMPLETE -> DISPATCH TO STACK OR ARITH
        // =================================================================
        F_CONV_IN: begin
            if (conv_done) begin
                sw[0] <= sw[0] | conv_ie;
                sw[5] <= sw[5] | conv_pe;
                op_val <= conv_out;

                case (cur_act)
                ACT_PUSH: begin
                    top <= top - 3'd1;
                    set_st(top - 3'd1, conv_out);
                    sw[14] <= 1'b0;
                    busy   <= 1'b0;
                    state  <= F_IDLE;
                end
                ACT_ARITH_ST0: begin
                    arith_op <= cur_arith_op;
                    if (cur_rev) begin
                        arith_a <= conv_out;
                        arith_b <= stack_top;
                    end else begin
                        arith_a <= stack_top;
                        arith_b <= conv_out;
                    end
                    arith_start <= 1'b1;
                    state       <= F_EXEC;
                end
                ACT_CMP: begin
                    arith_op    <= 4'd5;
                    arith_a     <= stack_top;
                    arith_b     <= conv_out;
                    arith_start <= 1'b1;
                    state       <= F_EXEC;
                end
                default: begin
                    busy  <= 1'b0;
                    state <= F_IDLE;
                end
                endcase
            end
        end

        // =================================================================
        // ARITHMETIC EXECUTION COMPLETE
        // =================================================================
        F_EXEC: begin
            if (arith_done) begin
                sw[0] <= sw[0] | arith_ie;
                sw[2] <= sw[2] | arith_ze;
                sw[3] <= sw[3] | arith_oe;
                sw[4] <= sw[4] | arith_ue;
                sw[5] <= sw[5] | arith_pe;

                case (cur_act)
                ACT_ARITH_ST0,
                ACT_SQRT,
                ACT_RNDINT: begin
                    set_st(top, arith_res);
                    sw[14] <= 1'b0;
                end
                ACT_SCALE: begin
                    set_st(top, arith_res);
                    sw[14] <= 1'b0;
                end
                ACT_XTRACT: begin
                    set_st(top, arith_aux);
                    top <= top - 3'd1;
                    set_second(top - 3'd1, arith_res);
                    sw[14] <= 1'b0;
                end
                ACT_PREM: begin
                    set_st(top, arith_res);
                    sw[8]  <= arith_c0;
                    sw[9]  <= arith_c1;
                    sw[10] <= arith_c2;
                    sw[14] <= arith_c3;
                end
                ACT_ARITH_STI: begin
                    set_st(cur_dest_i, arith_res);
                    if (cur_pop_cnt != 2'd0)
                        pop_stack(cur_pop_cnt);
                    sw[14] <= 1'b0;
                end
                ACT_CMP: begin
                    sw[8]  <= arith_c0;
                    sw[9]  <= arith_c1;
                    sw[10] <= arith_c2;
                    sw[14] <= arith_c3;
                    if (cur_pop_cnt != 2'd0)
                        pop_stack(cur_pop_cnt);
                end
                default: ;
                endcase
                busy  <= 1'b0;
                state <= F_IDLE;
            end
        end

        // =================================================================
        // TRANSCENDENTAL EXECUTION COMPLETE
        // =================================================================
        F_TRANS: begin
            if (trans_done) begin
                sw[0] <= sw[0] | trans_ie;
                sw[2] <= sw[2] | trans_ze;
                sw[3] <= sw[3] | trans_oe;
                sw[4] <= sw[4] | trans_ue;
                sw[5] <= sw[5] | trans_pe;

                case (cur_act)
                ACT_FPTAN,
                ACT_FSINCOS: begin
                    if (trans_c2) begin
                        // Out-of-range |x| >= 2^63: set C2=1, leave ST(0) and stack unchanged
                        sw[10] <= 1'b1;
                    end else begin
                        set_st(top, trans_res);
                        top <= top - 3'd1;
                        set_second(top - 3'd1, trans_aux); // 1.0 (FPTAN) or cos(x) (FSINCOS)
                        sw[10] <= 1'b0; // C2 = 0 (valid)
                        sw[14] <= 1'b0;
                    end
                end
                ACT_FSIN,
                ACT_FCOS: begin
                    if (trans_c2) begin
                        sw[10] <= 1'b1;
                    end else begin
                        set_st(top, trans_res);
                        sw[10] <= 1'b0;
                        sw[14] <= 1'b0;
                    end
                end
                ACT_FPATAN,
                ACT_FYL2X,
                ACT_FYL2XP1: begin
                    set_st(top + 3'd1, trans_res);
                    pop_stack(2'd1);
                    sw[14] <= 1'b0;
                end
                ACT_F2XM1: begin
                    set_st(top, trans_res);
                    sw[14] <= 1'b0;
                end
                default: ;
                endcase
                busy  <= 1'b0;
                state <= F_IDLE;
            end
        end

        // =================================================================
        // OUTPUT CONVERSION -> MEMORY WRITE
        // =================================================================
        F_CONV_OUT: begin
            if (conv_done) begin
                sw[0] <= sw[0] | conv_ie;
                sw[3] <= sw[3] | conv_oe;
                sw[4] <= sw[4] | conv_ue;
                sw[5] <= sw[5] | conv_pe;
                pack_fp80_mbuf(conv_out);
                if (cur_pop_cnt != 2'd0)
                    pop_stack(cur_pop_cnt);
                m_idx <= 7'd0;
                state <= F_MEM_WR;
            end
        end

        F_MEM_WR: begin
            if (m_idx >= m_len) begin
                mem_req <= 1'b0;
                if (cur_fsave_init) begin
                    // Streaming 8x10B stack registers for FSAVE
                    cur_fsave_init <= 1'b0;
                    pack_fp80_mbuf(stack_i);
                    m_idx <= 7'd0;
                    m_len <= 7'd10;
                    state <= F_SAVE_NEXT;
                end else begin
                    mem_active <= 1'b0;
                    busy       <= 1'b0;
                    state      <= F_IDLE;
                end
            end else begin
                mem_req       <= 1'b1;
                mem_we        <= 1'b1;
                mem_addr      <= m_ptr;
                mem_ret_state <= F_MEM_WR;
                if (!m_ptr[0] && (m_len - m_idx) >= 7'd2) begin
                    mem_word  <= 1'b1;
                    mem_wdata <= {mbuf[m_idx + 1], mbuf[m_idx]};
                end else begin
                    mem_word  <= 1'b0;
                    mem_wdata <= {8'd0, mbuf[m_idx]};
                end
                state <= F_MEM_WR_W;
            end
        end

        F_MEM_WR_W: begin
            if (mem_ready) begin
                mem_req <= 1'b0;
                mem_we  <= 1'b0;
                if (mem_word) begin
                    m_idx <= m_idx + 7'd2;
                    m_ptr <= m_ptr + 20'd2;
                end else begin
                    m_idx <= m_idx + 7'd1;
                    m_ptr <= m_ptr + 20'd1;
                end
                state <= mem_ret_state;
            end
        end

        F_SAVE_NEXT: begin
            if (save_reg_idx == 3'd7 && m_idx >= 7'd10) begin
                // After writing ST(7), FSAVE performs FNINIT
                cw  <= 16'h037F;
                sw  <= 16'h0000;
                tw  <= 16'hFFFF;
                top <= 3'd0;
                mem_active <= 1'b0;
                busy       <= 1'b0;
                state      <= F_IDLE;
            end else if (m_idx >= 7'd10) begin
                save_reg_idx <= save_reg_idx + 3'd1;
                pack_fp80_mbuf(stack_i);
                m_idx <= 7'd0;
            end else begin
                mem_req       <= 1'b1;
                mem_we        <= 1'b1;
                mem_addr      <= m_ptr;
                mem_ret_state <= F_SAVE_NEXT;
                if (!m_ptr[0] && (7'd10 - m_idx) >= 7'd2) begin
                    mem_word  <= 1'b1;
                    mem_wdata <= {mbuf[m_idx + 1], mbuf[m_idx]};
                end else begin
                    mem_word  <= 1'b0;
                    mem_wdata <= {8'd0, mbuf[m_idx]};
                end
                state <= F_MEM_WR_W;
            end
        end

        default: state <= F_IDLE;
        endcase
    end
    if (st_we) begin
        st_reg[st_addr] <= st_data;
        st_valid[st_addr] <= 1'b1;
    end
end

endmodule
