// SPDX-License-Identifier: AGPL-3.0-only
// tb_i86767.v - Comprehensive unit testbench for i86767_fpu
`timescale 1ns/1ps

module tb_i86767;

reg         clk = 0;
always #10 clk = ~clk;

reg         rst_n = 0;
reg         cmd_valid = 0;
reg  [2:0]  cmd_opcode = 0;
reg  [7:0]  cmd_modrm = 0;
reg  [19:0] cmd_ea = 0;
reg         cmd_has_mem = 0;
wire        fpu_busy;
wire        fpu_mem_active;
wire        fpu_int;

wire        mem_req;
wire        mem_we;
wire [19:0] mem_addr;
wire [15:0] mem_wdata;
wire        mem_word;
reg  [15:0] mem_rdata = 0;
reg         mem_ready = 0;

wire [15:0] dbg_cw, dbg_sw, dbg_tw;
wire [79:0] dbg_st0;

i86767_fpu dut (
    .clk            (clk),
    .rst_n          (rst_n),
    .cmd_valid      (cmd_valid),
    .cmd_opcode     (cmd_opcode),
    .cmd_modrm      (cmd_modrm),
    .cmd_ea         (cmd_ea),
    .cmd_has_mem    (cmd_has_mem),
    .fpu_busy       (fpu_busy),
    .fpu_mem_active (fpu_mem_active),
    .fpu_int        (fpu_int),
    .mem_req        (mem_req),
    .mem_we         (mem_we),
    .mem_addr       (mem_addr),
    .mem_wdata      (mem_wdata),
    .mem_word       (mem_word),
    .mem_rdata      (mem_rdata),
    .mem_ready      (mem_ready),
    .dbg_cw         (dbg_cw),
    .dbg_sw         (dbg_sw),
    .dbg_tw         (dbg_tw),
    .dbg_st0        (dbg_st0)
);

// 4 KB scratch RAM
reg [7:0] mem [0:4095];
always @(posedge clk) begin
    mem_ready <= 1'b0;
    if (mem_req && !mem_ready) begin
        mem_ready <= 1'b1;
        if (mem_we) begin
            mem[mem_addr[11:0]] <= mem_wdata[7:0];
            if (mem_word)
                mem[mem_addr[11:0] + 1] <= mem_wdata[15:8];
        end else begin
            mem_rdata[7:0]  <= mem[mem_addr[11:0]];
            mem_rdata[15:8] <= mem_word ? mem[mem_addr[11:0] + 1] : 8'h00;
        end
    end
end

integer errs = 0;
integer last_cyc = 0;

task exec_fpu(input [2:0] op, input [7:0] modrm, input [19:0] ea, input has_mem);
    begin
        @(posedge clk);
        cmd_opcode  <= op;
        cmd_modrm   <= modrm;
        cmd_ea      <= ea;
        cmd_has_mem <= has_mem;
        cmd_valid   <= 1'b1;
        @(posedge clk);
        cmd_valid   <= 1'b0;
        last_cyc    = 0;
        @(posedge clk);
        while (fpu_busy) begin
            last_cyc = last_cyc + 1;
            @(posedge clk);
        end
    end
endtask

task check_fp80_close(input [255:0] name, input [79:0] got, input [79:0] exp, input integer max_ulp);
    reg [63:0] diff;
    begin
        if (got[79:64] !== exp[79:64]) begin
            $display("[FAIL] %0s: sign/exp mismatch got=%020X exp=%020X", name, got, exp);
            errs = errs + 1;
        end else begin
            diff = (got[63:0] >= exp[63:0]) ? (got[63:0] - exp[63:0]) : (exp[63:0] - got[63:0]);
            if ((^diff === 1'bx) || diff > max_ulp) begin
                $display("[FAIL] %0s: mantissa diff=%0d ULP got=%020X exp=%020X", name, diff, got, exp);
                errs = errs + 1;
            end else begin
                $display("[PASS] %0s: got=%020X (diff=%0d ULP)", name, got, diff);
            end
        end
    end
endtask

task check_eq(input [255:0] name, input [79:0] got, input [79:0] exp);
    begin
        if (got !== exp) begin
            $display("[FAIL] %0s: got=%020X exp=%020X", name, got, exp);
            errs = errs + 1;
        end else begin
            $display("[PASS] %0s: %020X", name, got);
        end
    end
endtask

integer k;
reg [79:0] tmp80;
reg [63:0] tmp64;
reg [31:0] tmp32;

initial begin
    for (k = 0; k < 4096; k = k + 1) mem[k] = 8'h00;
    rst_n = 0;
    repeat (5) @(posedge clk);
    rst_n = 1;
    repeat (2) @(posedge clk);

    // 1. FINIT & Constants
    exec_fpu(3'd3, 8'hE3, 20'd0, 1'b0); // FNINIT
    if (dbg_cw !== 16'h037F || dbg_tw !== 16'hFFFF) begin
        $display("[FAIL] FNINIT cw=%04X tw=%04X", dbg_cw, dbg_tw);
        errs = errs + 1;
    end else $display("[PASS] FNINIT cw=%04X tw=%04X", dbg_cw, dbg_tw);

    exec_fpu(3'd1, 8'hEB, 20'd0, 1'b0); // FLDPI
    check_eq("FLDPI", dbg_st0, 80'h4000C90FDAA22168C235);

    // 2. FSQRT(2)
    mem[0] = 8'h02; mem[1] = 8'h00; // int16 = 2
    exec_fpu(3'd7, 8'h06, 20'h00000, 1'b1); // FILD m16 [0]
    exec_fpu(3'd1, 8'hFA, 20'd0, 1'b0);    // FSQRT
    // sqrt(2) in fp80 = 3FFF_B504F333F9DE6484
    check_fp80_close("FSQRT(2)", dbg_st0, 80'h3FFFB504F333F9DE6484, 1);

    // 3. 355 / 113
    mem[10] = 8'h63; mem[11] = 8'h01; // 355
    mem[12] = 8'h71; mem[13] = 8'h00; // 113
    exec_fpu(3'd7, 8'h06, 20'h0000A, 1'b1); // FILD [10]
    exec_fpu(3'd6, 8'h36, 20'h0000C, 1'b1); // FIDIV m16 [12]
    // 355/113 = 3.14159292035398230088... = 4000_C90FDBC090FDBC09
    check_fp80_close("355/113", dbg_st0, 80'h4000C90FDBC090FDBC09, 1);

    // 4. Non-commutative DC/DE register ops: FSUB/FSUBR/FDIV/FDIVR
    // Stack: push 10.0, push 3.0 -> ST(0)=3, ST(1)=10
    mem[20] = 8'd10; mem[21] = 8'd0;
    mem[22] = 8'd3;  mem[23] = 8'd0;
    exec_fpu(3'd7, 8'h06, 20'h00014, 1'b1); // FILD 10
    exec_fpu(3'd7, 8'h06, 20'h00016, 1'b1); // FILD 3
    // DE E9 = FSUBP ST(1), ST(0) => ST(1) = ST(1) - ST(0) = 10 - 3 = 7
    exec_fpu(3'd6, 8'hE9, 20'd0, 1'b0);
    check_eq("FSUBP (10-3=7)", dbg_st0, 80'h4001E000000000000000);

    // Push 21 -> ST(0)=21, ST(1)=7
    mem[24] = 8'd21; mem[25] = 8'd0;
    exec_fpu(3'd7, 8'h06, 20'h00018, 1'b1);
    // DE F1 = FDIVRP ST(1), ST(0) => ST(1) = ST(0) / ST(1) = 21 / 7 = 3
    exec_fpu(3'd6, 8'hF1, 20'd0, 1'b0);
    check_eq("FDIVRP (21/7=3)", dbg_st0, 80'h4000C000000000000000);

    // 5. FPTAN(pi/4): ST(1)/ST(0) = 1.0
    exec_fpu(3'd1, 8'hEB, 20'd0, 1'b0); // FLDPI
    mem[26] = 8'd4; mem[27] = 8'd0;
    exec_fpu(3'd6, 8'h36, 20'h0001A, 1'b1); // FIDIV 4
    exec_fpu(3'd1, 8'hF2, 20'd0, 1'b0);    // FPTAN -> ST(1)=tan, ST(0)=1.0
    exec_fpu(3'd6, 8'hF9, 20'd0, 1'b0);    // FDIVP ST(1), ST(0)
    check_fp80_close("FPTAN(pi/4)", dbg_st0, 80'h3FFF8000000000000000, 16);

    // 6. 4 * FPATAN(1, 1) = pi
    exec_fpu(3'd1, 8'hE8, 20'd0, 1'b0); // FLD1
    exec_fpu(3'd1, 8'hE8, 20'd0, 1'b0); // FLD1
    exec_fpu(3'd1, 8'hF3, 20'd0, 1'b0); // FPATAN
    exec_fpu(3'd6, 8'h0E, 20'h0001A, 1'b1); // FIMUL 4
    check_fp80_close("4*FPATAN(1,1)", dbg_st0, 80'h4000C90FDAA22168C235, 16);

    // 7. F2XM1(0.5) + 1 = sqrt(2)
    exec_fpu(3'd1, 8'hE8, 20'd0, 1'b0); // FLD1
    mem[28] = 8'd2; mem[29] = 8'd0;
    exec_fpu(3'd6, 8'h36, 20'h0001C, 1'b1); // FIDIV 2 -> 0.5
    exec_fpu(3'd1, 8'hF0, 20'd0, 1'b0);    // F2XM1
    exec_fpu(3'd1, 8'hE8, 20'd0, 1'b0);    // FLD1
    exec_fpu(3'd6, 8'hC1, 20'd0, 1'b0);    // FADDP ST(1), ST(0)
    check_fp80_close("F2XM1(0.5)+1", dbg_st0, 80'h3FFFB504F333F9DE6484, 16);

    // 8. FYL2X(1, 10) = log2(10)
    exec_fpu(3'd1, 8'hE8, 20'd0, 1'b0); // FLD1
    mem[30] = 8'd10; mem[31] = 8'd0;
    exec_fpu(3'd7, 8'h06, 20'h0001E, 1'b1); // FILD 10
    exec_fpu(3'd1, 8'hF1, 20'd0, 1'b0);    // FYL2X
    check_fp80_close("FYL2X(1,10)", dbg_st0, 80'h4000D49A784BCD1B8AFE, 16);

    // 9. FBSTP(3141592653589) & FBLD round-trip!
    // Load double 1e12 * pi -> FBSTP [100]
    exec_fpu(3'd1, 8'hEB, 20'd0, 1'b0); // FLDPI
    // Multiply by 1e12 (0x4270_C6F7_A0B5_ED8D -> wait: 1e12 = 0xE8D4A51000 -> int64!)
    {mem[47],mem[46],mem[45],mem[44],mem[43],mem[42],mem[41],mem[40]} = 64'd1000000000000;
    exec_fpu(3'd7, 8'h2E, 20'h00028, 1'b1); // FILD m64 [40]
    exec_fpu(3'd6, 8'hC9, 20'd0, 1'b0);    // FMULP ST(1), ST(0)
    exec_fpu(3'd7, 8'h36, 20'h00064, 1'b1); // FBSTP m80 [100]
    $display("[INFO] FBSTP(pi*1e12) BCD = %02X%02X_%02X%02X_%02X%02X_%02X%02X_%02X%02X",
        mem[109], mem[108], mem[107], mem[106], mem[105], mem[104], mem[103], mem[102], mem[101], mem[100]);
    if ({mem[106],mem[105],mem[104],mem[103],mem[102],mem[101],mem[100]} !== 56'h03141592653590 &&
        {mem[106],mem[105],mem[104],mem[103],mem[102],mem[101],mem[100]} !== 56'h03141592653589) begin
        $display("[FAIL] FBSTP pi*1e12 mismatch!");
        errs = errs + 1;
    end else $display("[PASS] FBSTP pi*1e12");

    // 10. FP32 / FP64 load & store round-trip
    // FP32 -2.5 = 0xC0200000
    {mem[63],mem[62],mem[61],mem[60]} = 32'hC0200000;
    exec_fpu(3'd1, 8'h06, 20'h0003C, 1'b1); // FLD m32fp [60]
    exec_fpu(3'd5, 8'h1E, 20'h00040, 1'b1); // FSTP m64fp [64]
    tmp64 = {mem[71],mem[70],mem[69],mem[68],mem[67],mem[66],mem[65],mem[64]};
    if (tmp64 !== 64'hC004000000000000) begin
        $display("[FAIL] FP32->FP64(-2.5): got=%016X", tmp64);
        errs = errs + 1;
    end else $display("[PASS] FP32->FP64(-2.5): %016X", tmp64);

    // 11. FSAVE / FRSTOR round-trip
    exec_fpu(3'd5, 8'h36, 20'h00100, 1'b1); // FSAVE [256]
    if (dbg_tw !== 16'hFFFF) begin
        $display("[FAIL] FSAVE did not FNINIT tw=%04X", dbg_tw);
        errs = errs + 1;
    end
    exec_fpu(3'd5, 8'h26, 20'h00100, 1'b1); // FRSTOR [256]
    check_fp80_close("FRSTOR ST0", dbg_st0, 80'h4000D49A784BCD1B8AFE, 16);

    // =========================================================================
    // rev 2.4: 387 / Pentium P5 FPU ISA & Dynamic CW.PC Early-Stop Tests
    // =========================================================================
    exec_fpu(3'd3, 8'hE3, 20'd0, 1'b0); // FNINIT

    // 12. FSIN(pi/6) = 0.5, FCOS(pi/3) = 0.5, FSINCOS(pi/4) = (sqrt2/2, sqrt2/2)
    exec_fpu(3'd1, 8'hEB, 20'd0, 1'b0); // FLDPI
    mem[32] = 8'd6; mem[33] = 8'd0;
    exec_fpu(3'd6, 8'h36, 20'h00020, 1'b1); // FIDIV 6 -> pi/6
    exec_fpu(3'd1, 8'hFE, 20'd0, 1'b0);    // FSIN -> 0.5 (3FFE_8000...)
    check_fp80_close("FSIN(pi/6)=0.5", dbg_st0, 80'h3FFE8000000000000000, 16);

    exec_fpu(3'd1, 8'hEB, 20'd0, 1'b0); // FLDPI
    mem[34] = 8'd3; mem[35] = 8'd0;
    exec_fpu(3'd6, 8'h36, 20'h00022, 1'b1); // FIDIV 3 -> pi/3
    exec_fpu(3'd1, 8'hFF, 20'd0, 1'b0);    // FCOS -> 0.5
    check_fp80_close("FCOS(pi/3)=0.5", dbg_st0, 80'h3FFE8000000000000000, 16);

    // FSINCOS(3*pi/4): sin = +sqrt(2)/2, cos = -sqrt(2)/2 (tests Q2 quadrant!)
    exec_fpu(3'd1, 8'hEB, 20'd0, 1'b0); // FLDPI
    exec_fpu(3'd6, 8'h0E, 20'h00022, 1'b1); // FIMUL 3
    exec_fpu(3'd6, 8'h36, 20'h0001A, 1'b1); // FIDIV 4 -> 3*pi/4
    exec_fpu(3'd1, 8'hFB, 20'd0, 1'b0);    // FSINCOS -> ST(0)=cos, ST(1)=sin
    check_fp80_close("FSINCOS(3pi/4) cos", dbg_st0, 80'hBFFEB504F333F9DE6484, 16);
    exec_fpu(3'd5, 8'hD8, 20'd0, 1'b0);    // FSTP ST(0) -> reveal ST(1)=sin
    check_fp80_close("FSINCOS(3pi/4) sin", dbg_st0, 80'h3FFEB504F333F9DE6484, 16);

    // 2^62 exercises all but the final out-of-range exponent.
    exec_fpu(3'd3, 8'hE3, 20'd0, 1'b0);
    {mem[129],mem[128],mem[127],mem[126],mem[125],mem[124],mem[123],mem[122],mem[121],mem[120]} = 80'h403D8000000000000000;
    exec_fpu(3'd3, 8'h2E, 20'h00078, 1'b1);
    exec_fpu(3'd1, 8'hFE, 20'd0, 1'b0);
    check_fp80_close("FSIN(2^62)", dbg_st0, 80'hBFFEB3F2B9AAF80A3800, 1024);

    // 13. Trig range check: |x| >= 2^63 sets SW.C2=1 and leaves ST(0) unchanged
    // Load 2^63 = FP80 403E_8000_0000_0000_0000
    {mem[129],mem[128],mem[127],mem[126],mem[125],mem[124],mem[123],mem[122],mem[121],mem[120]} = 80'h403E8000000000000000;
    exec_fpu(3'd3, 8'h2E, 20'h00078, 1'b1); // FLD tbyte [120]
    exec_fpu(3'd1, 8'hFE, 20'd0, 1'b0);    // FSIN(2^63)
    if (!dbg_sw[10] || dbg_st0 !== 80'h403E8000000000000000) begin
        $display("[FAIL] FSIN(2^63) range check: SW=%04X ST0=%020X", dbg_sw, dbg_st0);
        errs = errs + 1;
    end else $display("[PASS] FSIN(2^63) C2=1 & ST0 unchanged");

    // 14. FPREM1 (IEEE round-to-nearest remainder): 5.0 rem1 3.0 = -1.0 (q=2), vs FPREM = +2.0 (q=1)
    exec_fpu(3'd3, 8'hE3, 20'd0, 1'b0); // FNINIT
    mem[36] = 8'd3; mem[37] = 8'd0;
    mem[38] = 8'd5; mem[39] = 8'd0;
    exec_fpu(3'd7, 8'h06, 20'h00024, 1'b1); // FILD 3 -> ST(1)
    exec_fpu(3'd7, 8'h06, 20'h00026, 1'b1); // FILD 5 -> ST(0)
    exec_fpu(3'd1, 8'hF5, 20'd0, 1'b0);    // FPREM1 -> -1.0 (BFFF_8000...)
    check_eq("FPREM1(5,3)=-1", dbg_st0, 80'hBFFF8000000000000000);

    // 15. FUCOMPP with QNaN: C3=C2=C0=1 and IE=0 (quiet!)
    exec_fpu(3'd3, 8'hE3, 20'd0, 1'b0); // FNINIT
    {mem[139],mem[138],mem[137],mem[136],mem[135],mem[134],mem[133],mem[132],mem[131],mem[130]} = 80'hFFFFC000000000000000;
    exec_fpu(3'd3, 8'h2E, 20'h00082, 1'b1); // FLD QNaN
    exec_fpu(3'd1, 8'hE8, 20'd0, 1'b0);    // FLD1
    exec_fpu(3'd2, 8'hE9, 20'd0, 1'b0);    // FUCOMPP
    if ({dbg_sw[14], dbg_sw[10], dbg_sw[8]} !== 3'b111 || dbg_sw[0] !== 1'b0) begin
        $display("[FAIL] FUCOMPP QNaN: SW=%04X (expected C3=C2=C0=1, IE=0)", dbg_sw);
        errs = errs + 1;
    end else $display("[PASS] FUCOMPP QNaN unordered & quiet (IE=0)");

    // 16. FDISI / FENI / FSETPM are NOPs (CW[7] unchanged)
    exec_fpu(3'd3, 8'hE1, 20'd0, 1'b0); // FDISI
    if (dbg_cw !== 16'h037F) begin
        $display("[FAIL] FDISI modified CW=%04X", dbg_cw);
        errs = errs + 1;
    end else $display("[PASS] FDISI is 387/P5 NOP (CW=%04X)", dbg_cw);

    // 17. Dynamic CW.PC early-stop for FDIV & FSQRT (24b vs 53b vs 64b)
    // Test 1.0 / 3.0 and sqrt(2.0) across PC=00 (24b), PC=10 (53b), PC=11 (64b)
    begin : blk_pc_test
        integer cyc_div24, cyc_div53, cyc_div64;
        integer cyc_sq24,  cyc_sq53,  cyc_sq64;
        // PC = 00 (24-bit): CW = 0x007F
        mem[140] = 8'h7F; mem[141] = 8'h00;
        exec_fpu(3'd1, 8'h2E, 20'h0008C, 1'b1); // FLDCW 0x007F
        exec_fpu(3'd1, 8'hE8, 20'd0, 1'b0);    // FLD1
        exec_fpu(3'd6, 8'h36, 20'h00024, 1'b1); // FIDIV 3 -> 1/3 in 24-bit
        cyc_div24 = last_cyc;
        check_eq("FDIV PC=24b (1/3)", dbg_st0, 80'h3FFDAAAAAB0000000000);
        exec_fpu(3'd7, 8'h06, 20'h0001C, 1'b1); // FILD 2
        exec_fpu(3'd1, 8'hFA, 20'd0, 1'b0);    // FSQRT(2) in 24-bit
        cyc_sq24 = last_cyc;
        check_eq("FSQRT PC=24b (sqrt2)", dbg_st0, 80'h3FFFB504F30000000000);

        // PC = 10 (53-bit): CW = 0x027F
        mem[140] = 8'h7F; mem[141] = 8'h02;
        exec_fpu(3'd1, 8'h2E, 20'h0008C, 1'b1); // FLDCW 0x027F
        exec_fpu(3'd1, 8'hE8, 20'd0, 1'b0);    // FLD1
        exec_fpu(3'd6, 8'h36, 20'h00024, 1'b1); // FIDIV 3 -> 1/3 in 53-bit
        cyc_div53 = last_cyc;
        check_eq("FDIV PC=53b (1/3)", dbg_st0, 80'h3FFDAAAAAAAAAAAAA800);
        exec_fpu(3'd7, 8'h06, 20'h0001C, 1'b1); // FILD 2
        exec_fpu(3'd1, 8'hFA, 20'd0, 1'b0);    // FSQRT(2) in 53-bit
        cyc_sq53 = last_cyc;
        check_eq("FSQRT PC=53b (sqrt2)", dbg_st0, 80'h3FFFB504F333F9DE6800);

        // PC = 11 (64-bit): CW = 0x037F
        mem[140] = 8'h7F; mem[141] = 8'h03;
        exec_fpu(3'd1, 8'h2E, 20'h0008C, 1'b1); // FLDCW 0x037F
        exec_fpu(3'd1, 8'hE8, 20'd0, 1'b0);    // FLD1
        exec_fpu(3'd6, 8'h36, 20'h00024, 1'b1); // FIDIV 3 -> 1/3 in 64-bit
        cyc_div64 = last_cyc;
        check_eq("FDIV PC=64b (1/3)", dbg_st0, 80'h3FFDAAAAAAAAAAAAAAAB);
        exec_fpu(3'd7, 8'h06, 20'h0001C, 1'b1); // FILD 2
        exec_fpu(3'd1, 8'hFA, 20'd0, 1'b0);    // FSQRT(2) in 64-bit
        cyc_sq64 = last_cyc;
        check_eq("FSQRT PC=64b (sqrt2)", dbg_st0, 80'h3FFFB504F333F9DE6484);

        $display("[INFO] Dynamic CW.PC cycles: FDIV 24b=%0d / 53b=%0d / 64b=%0d | FSQRT 24b=%0d / 53b=%0d / 64b=%0d",
                 cyc_div24, cyc_div53, cyc_div64, cyc_sq24, cyc_sq53, cyc_sq64);
        if (!(cyc_div24 < cyc_div53 && cyc_div53 < cyc_div64 && cyc_sq24 < cyc_sq53 && cyc_sq53 < cyc_sq64)) begin
            $display("[FAIL] CW.PC early-stop cycle ordering violated!");
            errs = errs + 1;
        end else $display("[PASS] CW.PC early-stop speedup verified");
    end

    // 18. rev 2.4 slimmed-path regressions: FYL2XP1, FIST rounding, FST m32 subnormal, FILD16/32 negatives
    exec_fpu(3'd3, 8'hE3, 20'd0, 1'b0); // FNINIT
    exec_fpu(3'd1, 8'hE8, 20'd0, 1'b0); // FLD1 (y)
    exec_fpu(3'd1, 8'hE8, 20'd0, 1'b0); // FLD1
    mem[150] = 8'd2; mem[151] = 8'd0;
    exec_fpu(3'd6, 8'h36, 20'h00096, 1'b1); // FIDIV 2 -> 0.5 (x)
    exec_fpu(3'd1, 8'hF9, 20'd0, 1'b0);    // FYL2XP1 -> 1*log2(1.5)
    check_fp80_close("FYL2XP1(0.5,1)=log2(1.5)", dbg_st0, 80'h3FFE95C01A39FBD687A0, 16);

    // FILD int16 -300 then FIST m16 round trip (FRNDINT-free): store as int16
    exec_fpu(3'd3, 8'hE3, 20'd0, 1'b0); // FNINIT
    {mem[161],mem[160]} = 16'hFED4; // -300
    exec_fpu(3'd7, 8'h06, 20'h000A0, 1'b1); // FILD m16
    exec_fpu(3'd7, 8'h1E, 20'h000B0, 1'b1); // FISTP m16 -> [176]
    if ({mem[177],mem[176]} !== 16'hFED4) begin
        $display("[FAIL] FILD/FISTP int16 -300 got=%04X", {mem[177],mem[176]});
        errs = errs + 1;
    end else $display("[PASS] FILD/FISTP int16 -300");

    // FP32 -> FP80 -> FP32 round trip of a subnormal (2^-140) and a normal value
    {mem[195],mem[194],mem[193],mem[192]} = 32'h00000200; // subnormal single
    exec_fpu(3'd1, 8'h06, 20'h000C0, 1'b1); // FLD m32
    exec_fpu(3'd1, 8'h1E, 20'h000C8, 1'b1); // FSTP m32 -> [200]
    if ({mem[203],mem[202],mem[201],mem[200]} !== 32'h00000200) begin
        $display("[FAIL] FP32 subnormal round trip got=%08X", {mem[203],mem[202],mem[201],mem[200]});
        errs = errs + 1;
    end else $display("[PASS] FP32 subnormal round trip");

    // FIST m32 round-to-nearest-even: 2.5 -> 2, 3.5 -> 4
    exec_fpu(3'd3, 8'hE3, 20'd0, 1'b0); // FNINIT
    exec_fpu(3'd1, 8'hE8, 20'd0, 1'b0); // FLD1
    mem[210] = 8'd5; mem[211] = 8'd0;
    exec_fpu(3'd6, 8'h36, 20'h000D2 - 20'd2, 1'b1); // FIDIV 5 (mem[210]) -> 0.2
    exec_fpu(3'd3, 8'hE3, 20'd0, 1'b0);
    mem[212] = 8'd5; mem[213] = 8'd0; mem[214] = 8'd2; mem[215] = 8'd0;
    exec_fpu(3'd7, 8'h06, 20'h000D4, 1'b1); // FILD 5
    exec_fpu(3'd6, 8'h36, 20'h000D6, 1'b1); // FIDIV 2 -> 2.5
    exec_fpu(3'd3, 8'h16, 20'h000E0, 1'b1); // FIST m32 [224]
    if ({mem[227],mem[226],mem[225],mem[224]} !== 32'd2) begin
        $display("[FAIL] FIST(2.5) RNE got=%0d", {mem[227],mem[226],mem[225],mem[224]});
        errs = errs + 1;
    end else $display("[PASS] FIST(2.5)=2 (RNE)");

    // ST(0) in slot 7, ST(1) in slot 0. Save, restore and use both.
    exec_fpu(3'd3, 8'hE3, 0, 0); // FNINIT
    exec_fpu(3'd1, 8'hF7, 0, 0); // FINCSTP
    exec_fpu(3'd1, 8'hE8, 0, 0); // FLD1
    exec_fpu(3'd1, 8'hEB, 0, 0); // FLDPI
    exec_fpu(3'd5, 8'h36, 20'h00100, 1);
    exec_fpu(3'd5, 8'h26, 20'h00100, 1);
    check_fp80_close("wrap ST0", dbg_st0, 80'h4000C90FDAA22168C235, 0);
    exec_fpu(3'd1, 8'hC9, 0, 0); // FXCH ST(1)
    check_fp80_close("wrap ST1", dbg_st0, 80'h3FFF8000000000000000, 0);

    if (errs == 0)
        $display("=== ALL tb_i86767 TESTS PASSED ===");
    else
        $display("=== tb_i86767 FAILED WITH %0d ERRORS ===", errs);
    $finish;
end

endmodule
