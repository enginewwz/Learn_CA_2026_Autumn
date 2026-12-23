//==============================================================================
// cache_ram_sim.v
//
//   Behavioural stand-ins for the cache / branch predictor RAM IPs, so that
//   icache.v / dcache.v / bp.v can be simulated with iverilog (no Vivado on
//   this machine).
//
//   *** SIMULATION ONLY *** -- do NOT add this file to the Vivado project.
//   There the real IPs are used, and they have exactly the same module names
//   and ports:
//       inst_ram  :  64 x 512,       single port,     WRITE_FIRST  (64B icache line)
//       tagvd64   :  64 x  22,       single port,     NO_CHANGE    (icache tag + valid + dirty)
//       data_ram  : 256 x  32, pseudo dual port,      NO_CHANGE    (16B dcache data bank)
//       tagvd     : 256 x  22, pseudo dual port,      NO_CHANGE    (dcache tag + valid + dirty)
//       btb_tgt   : 512 x  30, pseudo dual port,     NO_CHANGE    (BTB target pc[31:2])
//       btb_tag   : 512 x  22, pseudo dual port,     NO_CHANGE    (BTB {va[31:12], type[1:0]})
//       bht       : 2048 x  2, pseudo dual port,     NO_CHANGE    (BHT 2bit counter)
//   These .xci live inside the generated project/ tree, which
//   create_project.tcl deletes at the top, so run_vivado/create_project.tcl
//   now regenerates the cache RAM IPs with make_cache_ram (blk_mem_gen 8.4) when
//   they are not checked into ../rtl/xilinx_ip/<name>/.
//
//   single port (inst_ram / tagvd64), read latency 1:
//       clka, ena, wea[0:0], addra[A-1:0], dina[W-1:0], douta[W-1:0]
//   pseudo dual port (data_ram / tagvd / btb_tgt / btb_tag / bht), read latency 1:
//       clka, ena, wea[0:0], addra[A-1:0], dina[W-1:0],     <- write port A
//       clkb, enb, addrb[A-1:0], doutb[W-1:0]               <- read port B
//
//   ena semantics (same as blk_mem_gen's EN pin):
//       ena = 1, wea = 0 : read,  douta <- mem[addra] one cycle later
//       ena = 1, wea = 1 : write, mem[addra] <- dina at this edge
//                          WRITE_FIRST: douta also becomes dina
//                          NO_CHANGE  : douta keeps its previous value
//       ena = 0          : port disabled, no read and no write, douta holds
//   The pseudo dual port RAMs are write port A / read port B (no douta), the
//   read port is enabled by enb and holds doutb while enb = 0.  A read of an
//   address that port A writes in the same cycle returns the OLD contents --
//   there is no write-first path to port B.
//
//   NOTE ena/enb must be driven.  Left unconnected they are z in simulation and
//   the model below then neither reads nor writes -- the RAM looks dead, which
//   is usually exactly what happens on the board as well.
//==============================================================================

//------------------------------------------------- 64 x 512, WRITE_FIRST ---
module cache_ram(
    input  wire         clka,
    input  wire         ena,
    input  wire [  0:0] wea,
    input  wire [  5:0] addra,
    input  wire [511:0] dina,
    output reg  [511:0] douta
);
    reg [511:0] mem [0:63];
    integer i;
    initial begin
        for (i = 0; i < 64; i = i + 1) mem[i] = 512'b0;
        douta = 512'b0;
    end
    always @(posedge clka) begin
        if (ena) begin
            if (wea[0]) begin
                mem[addra] <= dina;
                douta      <= dina;
            end
            else
                douta <= mem[addra];
        end
    end
endmodule

//---------------------------------------------------- 64 x 22, NO_CHANGE ---
// tag RAM: 64 sets / 64B line, used by both caches
module tagvd64(
    input  wire        clka,
    input  wire        ena,
    input  wire [ 0:0] wea,
    input  wire [ 5:0] addra,
    input  wire [21:0] dina,
    output reg  [21:0] douta
);
    reg [21:0] mem [0:63];
    integer i;
    initial begin
        for (i = 0; i < 64; i = i + 1) mem[i] = 22'b0;
        douta = 22'b0;
    end
    always @(posedge clka) begin
        if (ena) begin
            if (wea[0])
                mem[addra] <= dina;
            else
                douta <= mem[addra];
        end
    end
endmodule


//------------------------------------------------- 64 x 512, WRITE_FIRST ---
// 2-way icache line RAM (main branch); same shape as cache_ram.
module inst_ram(
    input  wire         clka,
    input  wire         ena,
    input  wire [  0:0] wea,
    input  wire [  5:0] addra,
    input  wire [511:0] dina,
    output reg  [511:0] douta
);
    reg [511:0] mem [0:63];
    integer i;
    initial begin
        for (i = 0; i < 64; i = i + 1) mem[i] = 512'b0;
        douta = 512'b0;
    end
    always @(posedge clka) begin
        if (ena) begin
            if (wea[0]) begin
                mem[addra] <= dina;
                douta      <= dina;
            end
            else
                douta <= mem[addra];
        end
    end
endmodule

//---------------------------------- 256 x 22, SDP, NO_CHANGE ---
// 2-way dcache tag RAM (16B line): write port A, read port B
module tagvd(
    input  wire        clka,
    input  wire        ena,
    input  wire [ 0:0] wea,
    input  wire [ 7:0] addra,
    input  wire [21:0] dina,
    input  wire        clkb,
    input  wire        enb,
    input  wire [ 7:0] addrb,
    output reg  [21:0] doutb
);
    reg [21:0] mem [0:255];
    integer i;
    initial begin
        for (i = 0; i < 256; i = i + 1) mem[i] = 22'b0;
        doutb = 22'b0;
    end
    always @(posedge clka) begin
        if (ena && wea[0]) mem[addra] <= dina;
    end
    always @(posedge clkb) begin
        if (enb) doutb <= mem[addrb];
    end
endmodule

//---------------------------------- 256 x 32, SDP, NO_CHANGE ---
// 2-way dcache line RAM (16B line, one bank per word)
module data_ram(
    input  wire        clka,
    input  wire        ena,
    input  wire [ 0:0] wea,
    input  wire [ 7:0] addra,
    input  wire [31:0] dina,
    input  wire        clkb,
    input  wire        enb,
    input  wire [ 7:0] addrb,
    output reg  [31:0] doutb
);
    reg [31:0] mem [0:255];
    integer i;
    initial begin
        for (i = 0; i < 256; i = i + 1) mem[i] = 32'b0;
        doutb = 32'b0;
    end
    always @(posedge clka) begin
        if (ena && wea[0]) mem[addra] <= dina;
    end
    always @(posedge clkb) begin
        if (enb) doutb <= mem[addrb];
    end
endmodule

//------------------------------------ 512 x 30, pseudo dual port, NO_CHANGE ---
// BTB target pc[31:2]
module btb_tgt(
    input  wire        clka,
    input  wire        ena,            // write port A enable
    input  wire [  0:0] wea,
    input  wire [  8:0] addra,
    input  wire [ 29:0] dina,
    input  wire        clkb,
    input  wire        enb,            // read port B enable
    input  wire [  8:0] addrb,
    output reg  [ 29:0] doutb
);
    reg [29:0] mem [0:511];
    integer i;
    initial begin
        for (i = 0; i < 512; i = i + 1) mem[i] = 30'b0;
        doutb = 30'b0;
    end
    always @(posedge clka) begin
        if (ena && wea[0])
            mem[addra] <= dina;
    end
    always @(posedge clkb) begin
        if (enb)
            doutb <= mem[addrb];        // same-address write: still the old data
    end
endmodule

//------------------------------------ 512 x 22, pseudo dual port, NO_CHANGE ---
// BTB {va[31:12], type[1:0]}: 00 uncond, 01 cond, 10 call, 11 return
module btb_tag(
    input  wire        clka,
    input  wire        ena,            // write port A enable
    input  wire [  0:0] wea,
    input  wire [  8:0] addra,
    input  wire [ 21:0] dina,
    input  wire        clkb,
    input  wire        enb,            // read port B enable
    input  wire [  8:0] addrb,
    output reg  [ 21:0] doutb
);
    reg [21:0] mem [0:511];
    integer i;
    initial begin
        for (i = 0; i < 512; i = i + 1) mem[i] = 22'b0;
        doutb = 22'b0;
    end
    always @(posedge clka) begin
        if (ena && wea[0])
            mem[addra] <= dina;
    end
    always @(posedge clkb) begin
        if (enb)
            doutb <= mem[addrb];
    end
endmodule

//------------------------------------ 2048 x 2, pseudo dual port, NO_CHANGE ---
// BHT 2bit counter, one table per pc[2] (even / odd)
module bht(
    input  wire        clka,
    input  wire        ena,            // write port A enable
    input  wire [  0:0] wea,
    input  wire [ 10:0] addra,
    input  wire [  1:0] dina,
    input  wire        clkb,
    input  wire        enb,            // read port B enable
    input  wire [ 10:0] addrb,
    output reg  [  1:0] doutb
);
    reg [1:0] mem [0:2047];
    integer i;
    initial begin
        for (i = 0; i < 2048; i = i + 1) mem[i] = 2'b0;
        doutb = 2'b0;
    end
    always @(posedge clka) begin
        if (ena && wea[0])
            mem[addra] <= dina;
    end
    always @(posedge clkb) begin
        if (enb)
            doutb <= mem[addrb];
    end
endmodule
