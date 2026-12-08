// 8-way set-associative replacement state: one 3bit age per way per set.
//
//   0 = most recently used, 7 = least recently used
//
// Same policy as cache_lru4.v (the 4-way dcache): the used way becomes 0 and
// every other way ages by one (saturating at 7); the oldest way is the victim,
// ties go to the lower way number.  Kept as eight separate age arrays (not a
// flat array with a loop) so synthesis sees eight independent 64x3 tables, the
// same shape as the 4-way table.
//
// The table has no reset on the FPGA; `initial` only defines it for 4-state
// simulation.
module cache_lru8 #(
    parameter SETS  = 64,
    parameter IDX_W = 6
)(
    input  wire             clk,

    input  wire             hit_upd,
    input  wire [     2:0]  hit_way,

    input  wire             fill_upd,
    input  wire [     2:0]  fill_way,

    input  wire [IDX_W-1:0] index,
    output wire [     2:0]  lru_way
);

reg [2:0] age0 [0:SETS-1];
reg [2:0] age1 [0:SETS-1];
reg [2:0] age2 [0:SETS-1];
reg [2:0] age3 [0:SETS-1];
reg [2:0] age4 [0:SETS-1];
reg [2:0] age5 [0:SETS-1];
reg [2:0] age6 [0:SETS-1];
reg [2:0] age7 [0:SETS-1];

wire [2:0] a0 = age0[index];
wire [2:0] a1 = age1[index];
wire [2:0] a2 = age2[index];
wire [2:0] a3 = age3[index];
wire [2:0] a4 = age4[index];
wire [2:0] a5 = age5[index];
wire [2:0] a6 = age6[index];
wire [2:0] a7 = age7[index];

// one step older, saturating at 7
function [2:0] age_inc;
    input [2:0] a;
    begin
        age_inc = (a == 3'd7) ? 3'd7 : (a + 3'd1);
    end
endfunction

// max age wins; ties go to the lower way
assign lru_way =
    (a0 >= a1 && a0 >= a2 && a0 >= a3 && a0 >= a4 && a0 >= a5 && a0 >= a6 && a0 >= a7) ? 3'd0 :
    (a1 >= a2 && a1 >= a3 && a1 >= a4 && a1 >= a5 && a1 >= a6 && a1 >= a7)             ? 3'd1 :
    (a2 >= a3 && a2 >= a4 && a2 >= a5 && a2 >= a6 && a2 >= a7)                         ? 3'd2 :
    (a3 >= a4 && a3 >= a5 && a3 >= a6 && a3 >= a7)                                     ? 3'd3 :
    (a4 >= a5 && a4 >= a6 && a4 >= a7)                                                 ? 3'd4 :
    (a5 >= a6 && a5 >= a7)                                                             ? 3'd5 :
    (a6 >= a7)                                                                         ? 3'd6 : 3'd7;

always @(posedge clk) begin
    if (hit_upd) begin
        age0[index] <= (hit_way == 3'd0) ? 3'd0 : age_inc(a0);
        age1[index] <= (hit_way == 3'd1) ? 3'd0 : age_inc(a1);
        age2[index] <= (hit_way == 3'd2) ? 3'd0 : age_inc(a2);
        age3[index] <= (hit_way == 3'd3) ? 3'd0 : age_inc(a3);
        age4[index] <= (hit_way == 3'd4) ? 3'd0 : age_inc(a4);
        age5[index] <= (hit_way == 3'd5) ? 3'd0 : age_inc(a5);
        age6[index] <= (hit_way == 3'd6) ? 3'd0 : age_inc(a6);
        age7[index] <= (hit_way == 3'd7) ? 3'd0 : age_inc(a7);
    end
    else if (fill_upd) begin
        age0[index] <= (fill_way == 3'd0) ? 3'd0 : age_inc(a0);
        age1[index] <= (fill_way == 3'd1) ? 3'd0 : age_inc(a1);
        age2[index] <= (fill_way == 3'd2) ? 3'd0 : age_inc(a2);
        age3[index] <= (fill_way == 3'd3) ? 3'd0 : age_inc(a3);
        age4[index] <= (fill_way == 3'd4) ? 3'd0 : age_inc(a4);
        age5[index] <= (fill_way == 3'd5) ? 3'd0 : age_inc(a5);
        age6[index] <= (fill_way == 3'd6) ? 3'd0 : age_inc(a6);
        age7[index] <= (fill_way == 3'd7) ? 3'd0 : age_inc(a7);
    end
end

integer i;
initial begin
    for (i = 0; i < SETS; i = i + 1) begin
        age0[i] = 3'd0;
        age1[i] = 3'd0;
        age2[i] = 3'd0;
        age3[i] = 3'd0;
        age4[i] = 3'd0;
        age5[i] = 3'd0;
        age6[i] = 3'd0;
        age7[i] = 3'd0;
    end
end

endmodule
