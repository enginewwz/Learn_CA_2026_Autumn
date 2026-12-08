// Set-associative age-based LRU, parameterized for 4/8/16 ways.
//
//   age = 0 (MRU) .. (1<<AGE_W)-1 (LRU)
//
// The used way becomes 0 and all others age by one (saturating).  The oldest
// way is the victim; ties go to the lower way number, so a cold table fills
// way 0, 1, 2, ... in order.
//
// The table has no reset (FPGA configuration bits define the power-up value);
// `initial` only makes 4-state simulation deterministic.
module cache_lru #(
    parameter SETS  = 64,
    parameter IDX_W = 6,
    parameter WAYS  = 4,
    parameter WAY_W = 2,
    parameter AGE_W = 2
)(
    input  wire             clk,

    input  wire             hit_upd,
    input  wire [WAY_W-1:0] hit_way,

    input  wire             fill_upd,
    input  wire [WAY_W-1:0] fill_way,

    input  wire [IDX_W-1:0] index,
    output wire [WAY_W-1:0] lru_way
);

reg [AGE_W-1:0] age [0:WAYS*SETS-1];

reg [WAY_W-1:0] lru_way_r;
reg [AGE_W-1:0] a;
reg [AGE_W-1:0] max_age;
integer w;

function [AGE_W-1:0] age_inc;
    input [AGE_W-1:0] x;
    begin
        age_inc = (x == {AGE_W{1'b1}}) ? x : (x + 1'b1);
    end
endfunction

// combinational victim: oldest way, lowest index on a tie
always @(*) begin
    lru_way_r = {WAY_W{1'b0}};
    max_age   = {AGE_W{1'b0}};
    for (w = 0; w < WAYS; w = w + 1) begin
        a = age[w*SETS + index];
        if (a > max_age) begin
            max_age   = a;
            lru_way_r = w[WAY_W-1:0];
        end
    end
end
assign lru_way = lru_way_r;

always @(posedge clk) begin
    if (hit_upd) begin
        for (w = 0; w < WAYS; w = w + 1)
            age[w*SETS + index] <= (hit_way == w[WAY_W-1:0])
                                 ? {AGE_W{1'b0}} : age_inc(age[w*SETS + index]);
    end
    else if (fill_upd) begin
        for (w = 0; w < WAYS; w = w + 1)
            age[w*SETS + index] <= (fill_way == w[WAY_W-1:0])
                                 ? {AGE_W{1'b0}} : age_inc(age[w*SETS + index]);
    end
end

integer i;
initial begin
    for (i = 0; i < WAYS*SETS; i = i + 1)
        age[i] = {AGE_W{1'b0}};
end

endmodule
