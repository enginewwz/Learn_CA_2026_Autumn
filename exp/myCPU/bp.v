// branch predictor: BTB + BHT, looked up one cycle ahead of IF (like the caches)
//
// BTB: 2 x 512 entries, split odd/even by va[2] (the two words of an 8B block)
//      so the pair (va, va + 4) comes out of the two tables in one cycle.
//      Entry: 30bit target va[31:2] in one pseudo dual port IP,
//             {va[31:12], type} in a second one, valid in flip-flops.
//      Even table reads the even-aligned word of the pair, odd table the odd
//      one: va + 4 is formed first (its index wraps = self loop, no crossing
//      case here; the top level gates the second slot with its own valid).
//      index = va[11:3], tag = va[31:12], type = 1 for a conditional branch.
// BHT: 4096 x 2bit, split into 2 x 2048 x 2bit tables for the same reason,
//      index = va[13:3] per table (va[2] selects the table, va[1:0] = 0).
//
// read : preif_va (and allow) in, prediction of preif_va / preif_va + 4 in IF,
//        one cycle later.  va[31:12] is registered with the lookup to compare
//        it against the tag coming out of the RAM.  Both slots are always
//        returned: the top level drops the second one when the pair crosses
//        the icache line.
// write: one entry per cycle.  `wr_is_br` is the entry's new valid bit: a
//        resolved branch writes valid=1 plus target/type (and a conditional
//        branch steps the 2bit counter); a *prediction miss on a non-branch*
//        writes only valid=0, clearing the stale entry.  A read of the entry
//        written in the same cycle sees the old entry: no write -> read bypass.
module bp(
    input  wire        clk,
    input  wire        reset,       // clears the valid bits

    // read: preif va -> next cycle
    input  wire [31:0] preif_va,
    input  wire        allow,       // the fetch this lookup is for enters IF
    output wire [ 1:0] pred,        // [0] preif_va, [1] preif_va + 4 taken
    output wire [ 1:0] bht_0,       // 2bit counters of the two entries
    output wire [ 1:0] bht_1,
    output wire [31:0] tgt_0,       // 0: no entry
    output wire [31:0] tgt_1,       // 0: no entry

    // write: one instruction per cycle
    input  wire        wr_en,
    input  wire [31:0] wr_pc,
    input  wire        wr_is_br,    // 1: branch -> valid=1, 0: clear the entry
    input  wire        wr_type,     // 1: conditional branch
    input  wire [31:0] wr_target,
    input  wire [ 1:0] wr_bht       // the new counter of wr_pc
);

localparam TAG_W = 20;              // va[31:12]
localparam TT_W  = TAG_W + 1;       // {va[31:12], type}

wire [ 8:0] btb_idx_even, btb_idx_odd;
wire [10:0] bht_idx_even, bht_idx_odd;
wire [13:0] va_4, va_even, va_odd;
wire [19:0] rd_va_hi;
wire        rd_sel;
wire [29:0] tgt_even, tgt_odd;      // read port outputs
wire [20:0] tt_even, tt_odd;
wire [ 1:0] bht_even, bht_odd;
wire [29:0] tgt_pc, tgt_pc4;
wire [20:0] tt_pc, tt_pc4;
wire        hit_pc, hit_pc4, wr_even, wr_odd;

// va + 4 on the bits the two indexes need; the carry above bit 13 is dropped,
// so the index wraps around (self loop).  A pair crossing the icache line is
// the top level's problem, both slots are returned here.
assign va_4     = {preif_va[13:12], preif_va[11:0] + 12'd4};
assign va_even  = preif_va[2] ? va_4 : preif_va[13:0];   // even word of the pair
assign va_odd   = preif_va[2] ? preif_va[13:0] : va_4;   // odd word of the pair

assign btb_idx_even = va_even[11:3];
assign btb_idx_odd  = va_odd [11:3];
assign bht_idx_even = va_even[13:3];
assign bht_idx_odd  = va_odd [13:3];
assign rd_va_hi   = preif_va[31:12];
assign rd_sel     = preif_va[2];            // which table holds preif_va

// valid bits: plain flip-flops; reset clears them, and every predictor write
// sets the addressed entry to wr_is_br (1 = branch, 0 = not a branch)
reg [511:0] valid_even, valid_odd;

// the lookup result, one cycle later in IF.  The valid bits are read in the
// lookup cycle, like the RAM addresses, so a read of the entry written in the
// same cycle returns the old entry as well.
reg  [19:0] rd_va_hi_r;
reg         rd_sel_r, allow_r;
reg         v_pc_r, v_pc4_r;

always @(posedge clk) begin
    if (reset) begin
        rd_va_hi_r <= 20'b0;
        rd_sel_r   <= 1'b0;
        allow_r    <= 1'b0;
        v_pc_r     <= 1'b0;
        v_pc4_r    <= 1'b0;
    end
    else begin
        rd_va_hi_r <= rd_va_hi;
        rd_sel_r   <= rd_sel;
        allow_r    <= allow;
        v_pc_r     <= rd_sel ? valid_odd [btb_idx_odd]   : valid_even[btb_idx_even];
        v_pc4_r    <= rd_sel ? valid_even[btb_idx_even]  : valid_odd [btb_idx_odd];
    end
end

assign wr_even = wr_en & ~ wr_pc[2];
assign wr_odd  = wr_en &   wr_pc[2];

always @(posedge clk) begin
    if (reset) begin
        valid_even <= 512'b0;
        valid_odd  <= 512'b0;
    end
    else begin
        if (wr_even) valid_even[wr_pc[11:3]] <= wr_is_br;
        if (wr_odd ) valid_odd [wr_pc[11:3]] <= wr_is_br;
    end
end

// entry / counter selects: va[2] picks which table holds preif_va
assign tgt_pc   = rd_sel_r ? tgt_odd  : tgt_even;
assign tgt_pc4  = rd_sel_r ? tgt_even : tgt_odd;
assign tt_pc    = rd_sel_r ? tt_odd   : tt_even;
assign tt_pc4   = rd_sel_r ? tt_even  : tt_odd;

assign hit_pc  = v_pc_r  & (tt_pc [TT_W-1:1] == rd_va_hi_r);
assign hit_pc4 = v_pc4_r & (tt_pc4[TT_W-1:1] == rd_va_hi_r);

// the target is the entry's field, hit / allow are not gated into it: the
// caller only uses it when pred says taken (and pred is allow gated)
assign tgt_0 = {tgt_pc,  2'b00};
assign tgt_1 = {tgt_pc4, 2'b00};
assign bht_0 = allow_r ? (rd_sel_r ? bht_odd  : bht_even) : 2'b0;
assign bht_1 = allow_r ? (rd_sel_r ? bht_even : bht_odd)  : 2'b0;

// conditional branch: the counter MSB is the direction, unconditional: taken
assign pred[0] = allow_r & hit_pc  & (tt_pc [0] ? bht_0[1] : 1'b1);
assign pred[1] = allow_r & hit_pc4 & (tt_pc4[0] ? bht_1[1] : 1'b1);

// BTB/BHT tables
btb_tgt u_tgt_even(
    .clka  (clk                       ),
    .ena   (1'b1                      ),
    .wea   (wr_even & wr_is_br        ),
    .addra (wr_pc[11:3]               ),
    .dina  (wr_target[31:2]           ),
    .clkb  (clk                       ),
    .enb   (1'b1                      ),
    .addrb (btb_idx_even              ),
    .doutb (tgt_even                  )
);

btb_tgt u_tgt_odd(
    .clka  (clk                       ),
    .ena   (1'b1                      ),
    .wea   (wr_odd & wr_is_br         ),
    .addra (wr_pc[11:3]               ),
    .dina  (wr_target[31:2]           ),
    .clkb  (clk                       ),
    .enb   (1'b1                      ),
    .addrb (btb_idx_odd               ),
    .doutb (tgt_odd                   )
);

btb_tag u_tag_even(
    .clka  (clk                       ),
    .ena   (1'b1                      ),
    .wea   (wr_even & wr_is_br        ),
    .addra (wr_pc[11:3]               ),
    .dina  ({wr_pc[31:12], wr_type}   ),
    .clkb  (clk                       ),
    .enb   (1'b1                      ),
    .addrb (btb_idx_even              ),
    .doutb (tt_even                   )
);

btb_tag u_tag_odd(
    .clka  (clk                       ),
    .ena   (1'b1                      ),
    .wea   (wr_odd & wr_is_br         ),
    .addra (wr_pc[11:3]               ),
    .dina  ({wr_pc[31:12], wr_type}   ),
    .clkb  (clk                       ),
    .enb   (1'b1                      ),
    .addrb (btb_idx_odd               ),
    .doutb (tt_odd                    )
);

bht u_bht_even(
    .clka  (clk                       ),
    .ena   (1'b1                      ),
    .wea   (wr_even & wr_type & wr_is_br),
    .addra (wr_pc[13:3]               ),
    .dina  (wr_bht                    ),
    .clkb  (clk                       ),
    .enb   (1'b1                      ),
    .addrb (bht_idx_even              ),
    .doutb (bht_even                  )
);

bht u_bht_odd(
    .clka  (clk                       ),
    .ena   (1'b1                      ),
    .wea   (wr_odd & wr_type & wr_is_br ),
    .addra (wr_pc[13:3]               ),
    .dina  (wr_bht                    ),
    .clkb  (clk                       ),
    .enb   (1'b1                      ),
    .addrb (bht_idx_odd               ),
    .doutb (bht_odd                   )
);

endmodule
