// SPDX-License-Identifier: AGPL-3.0-only
`timescale 1ns/1ps
// Mode 0, MSB first. All state lives in clk. The host services memory.
// CS delimits exactly 64 bits. Snapshot at select, commit on deselect.
module i86767_spi #(parameter ADDR_W=32) (
    input wire clk, rst_n, cs_n, sclk, mosi,
    output wire miso, busy, irq
);
(* ASYNC_REG="TRUE" *) reg [1:0] cs_sync, ck_sync, di_sync;
reg cs_d, ck_d;
reg [63:0] rx, tx;
reg [6:0] count;
reg issue, ack, rejected;
wire req, we, word_access;
wire [ADDR_W-1:0] addr;
wire [31:0] full_addr = addr;
wire [15:0] data, sw;
wire [7:0] flags = {1'b1, busy, irq, req, we, word_access, rejected, 1'b0};
assign miso = cs_n ? 1'bz : tx[63];
always @(posedge clk) begin
    if (!rst_n) begin
        cs_sync <= 3; ck_sync <= 0; di_sync <= 0;
        cs_d <= 1; ck_d <= 0;
        count <= 0; issue <= 0; ack <= 0; rejected <= 0;
        rx <= 0; tx <= 0;
    end else begin
        cs_sync <= {cs_sync[0],cs_n};
        ck_sync <= {ck_sync[0],sclk};
        di_sync <= {di_sync[0],mosi};
        cs_d <= cs_sync[1];
        ck_d <= ck_sync[1];
        issue <= 0;
        ack <= 0;
        if (cs_d && !cs_sync[1]) begin
            count <= 0;
            tx <= {flags,full_addr,req ? data : sw,8'h87};
        end else if (!cs_sync[1]) begin
            if (!ck_d && ck_sync[1]) begin
                rx <= {rx[62:0],di_sync[1]};
                if (count < 65) count <= count + 1'b1;
            end
            if (ck_d && !ck_sync[1]) tx <= {tx[62:0],1'b0};
        end else if (!cs_d) begin
            rejected <= 1;
            if (count == 64) begin
                case (rx[63:56])
                    8'h00: rejected <= 0;
                    8'h01: if (!busy && rx[55:51] == 5'b11011) begin
                        issue <= 1;
                        rejected <= 0;
                    end
                    8'h02: if (req && rx[47:16] == full_addr && rx[55] == we) begin
                        ack <= 1;
                        rejected <= 0;
                    end
                    default: rejected <= 1;
                endcase
            end
        end
    end
end

i86767_fpu #(.ADDR_W(ADDR_W)) core (
    .clk(clk), .rst_n(rst_n), .cmd_valid(issue),
    .cmd_opcode(rx[50:48]), .cmd_modrm(rx[47:40]),
    .cmd_has_mem(rx[47:46] != 2'b11), .cmd_ea(rx[ADDR_W-1:0]),
    .fpu_busy(busy), .fpu_mem_active(), .fpu_int(irq),
    .mem_req(req), .mem_we(we), .mem_addr(addr), .mem_word(word_access),
    .mem_wdata(data), .mem_ready(ack), .mem_rdata(rx[15:0]),
    .dbg_cw(), .dbg_sw(sw), .dbg_tw(), .dbg_st0()
);
endmodule
