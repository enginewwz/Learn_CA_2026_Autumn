// 4-way set-associative replacement state: one 2bit age per way per set.
//
//   0 = most recently used, 3 = least recently used
//
// On a hit (or a refill of a way) the used way becomes 0 and every other way
// ages by one (saturating at 3).  The oldest way is the next victim; a tie goes
// to the lower way number, so a cold table (every age 0) fills way 0, 1, 2, 3
// in order instead of hammering one way.
//
// The caches combine this with the tag valid bits: an invalid way is picked
// before the LRU way (see the `fill_way` mux in icache.v / dcache.v).
//
// Only the accessed set is written; both the write index and the read index are
// supplied by the cache (the read index is the set whose turn is being
// answered).  The table itself has no reset, like the old 1bit lru: on the FPGA
// it powers up from the configuration bit, and `initial` only defines it for
// 4-state simulation.
module cache_lru4 #(
    parameter SETS  = 64,
    parameter IDX_W = 6
)(
    input  wire             clk,

    // an access hit way in set `index`
    input  wire             hit_upd,
    input  wire [     1:0]  hit_way,

    // a refill wrote way `fill_way` of set `index`
    input  wire             fill_upd,
    input  wire [     1:0]  fill_way,

    input  wire [IDX_W-1:0] index,      // set to update
    output wire [     1:0]  lru_way     // oldest way of set `index`
);

reg [1:0] age0 [0:SETS-1];
reg [1:0] age1 [0:SETS-1];
reg [1:0] age2 [0:SETS-1];
reg [1:0] age3 [0:SETS-1];

wire [1:0] a0 = age0[index];
wire [1:0] a1 = age1[index];
wire [1:0] a2 = age2[index];
wire [1:0] a3 = age3[index];

// one step older, saturating at 3
function [1:0] age_inc;
    input [1:0] a;
    begin
        age_inc = (a == 2'd3) ? 2'd3 : (a + 2'd1);
    end
endfunction

// max age wins; ties go to the lower way
assign lru_way = (a0 >= a1 && a0 >= a2 && a0 >= a3) ? 2'd0 :
                 (a1 >= a2 && a1 >= a3)             ? 2'd1 :
                 (a2 >= a3)                         ? 2'd2 : 2'd3;

always @(posedge clk) begin
    if (hit_upd) begin
        age0[index] <= (hit_way == 2'd0) ? 2'd0 : age_inc(a0);
        age1[index] <= (hit_way == 2'd1) ? 2'd0 : age_inc(a1);
        age2[index] <= (hit_way == 2'd2) ? 2'd0 : age_inc(a2);
        age3[index] <= (hit_way == 2'd3) ? 2'd0 : age_inc(a3);
    end
    else if (fill_upd) begin
        age0[index] <= (fill_way == 2'd0) ? 2'd0 : age_inc(a0);
        age1[index] <= (fill_way == 2'd1) ? 2'd0 : age_inc(a1);
        age2[index] <= (fill_way == 2'd2) ? 2'd0 : age_inc(a2);
        age3[index] <= (fill_way == 2'd3) ? 2'd0 : age_inc(a3);
    end
end

// FPGA: no reset, the power-up value is the configuration bit instead.  It must
// still be defined for 4-state simulation.
integer i;
initial begin
    for (i = 0; i < SETS; i = i + 1) begin
        age0[i] = 2'd0;
        age1[i] = 2'd0;
        age2[i] = 2'd0;
        age3[i] = 2'd0;
    end
end

endmodule
