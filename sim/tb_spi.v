// SPDX-License-Identifier: AGPL-3.0-only
`timescale 1ns/1ps
module tb_spi;
reg clk=0, rst_n=0, cs_n=1, sclk=0, mosi=0;
always #5 clk=~clk;
wire miso,busy,irq;
parameter W=32;
i86767_spi #(.ADDR_W(W)) dut(clk,rst_n,cs_n,sclk,mosi,miso,busy,irq);
reg [63:0] r;
localparam [W-1:0] A = 32'hABC12340;
localparam [31:0] BASE = A;
task transfer(input [63:0] frame, input integer bits);
    integer i;
    begin
        cs_n=0; #80;
        for(i=63;i>=64-bits;i=i-1) begin
            mosi=frame[i]; #50; sclk=1;
            r[i]=miso; #50; sclk=0;
        end
        #80; cs_n=1; #100;
        if(bits==64 && r[7:0] !== 8'h87) $fatal(1,"framing");
    end
endtask
task poll;
    begin transfer(0,64); end
endtask
initial begin
    #100; rst_n=1; #100;
    transfer(64'h01D9E80000000000,63);
    poll;
    if(r[57] !== 1) $fatal(1,"short frame accepted");
    transfer(64'h01DBE30000000000,64); // FNINIT
    transfer(64'h01DF0600ABC12340,64); // FILD m16
    poll;
    if(r[62:58] !== 5'b10101 || r[55:24] !== BASE) $fatal(1,"read %h",r);
    transfer({16'h0200,BASE+32'd1,16'h0001},64);
    poll;
    if(r[57] !== 1 || r[60] !== 1) $fatal(1,"stale ack");
    transfer({16'h0200,BASE,16'd21},64);
    transfer(64'h01D8C00000000000,64); // FADD ST0, ST0
    transfer(64'h01DF1E00ABC12342,64); // FISTP m16
    poll;
    if (!r[60]) poll;
    if(r[62:58] !== 5'b10111 || r[55:24] !== BASE+2 || r[23:8] !== 42)
        $fatal(1,"write %h",r);
    transfer({16'h0280,BASE+32'd2,16'd0},64);
    poll;
    if(r[62:60] !== 0 || r[57] !== 0 || r[21:19] !== 0) $fatal(1,"status %h",r);
    $display("=== ALL SPI TESTS PASSED === width=%0d",W);
    $finish;
end
endmodule

module spi20; tb_spi #(.W(20)) test(); endmodule
module spi24; tb_spi #(.W(24)) test(); endmodule
module spi32; tb_spi #(.W(32)) test(); endmodule
