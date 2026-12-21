// branch predictor: BTB + gshare BHT, looked up one cycle ahead of IF (like
// the caches)
//
// BTB: 2 x 512 entries, split odd/even by va[2] (the two words of an 8B block)
//      so the pair (va, va + 4) comes out of the two tables in one cycle.
//      Entry: 30bit target va[31:2] in one pseudo dual port IP,
//             {va[31:12], type[1:0]} in a second one, valid in flip-flops.
//      Even table reads the even-aligned word of the pair, odd table the odd
//      one: va + 4 is formed first (its index wraps = self loop, no crossing
//      case here; the top level gates the second slot with its own valid).
//      index = va[11:3], tag = va[31:12], type = 00 unconditional,
//      01 conditional, 10 call, 11 return.  A return's predicted target comes
//      from the return-address stack (RAS) instead of the BTB target.
//
// BHT / gshare: 4096 x 2bit counters, split into 2 x 2048 x 2bit banks:
//      gshare index = ghr[11:0] ^ va[13:2]   (12 bits)
//      bank         = index[0]               (index[11:0] LSB)
//      table address= index[11:1]
//      The pair va and va + 4 have opposite va[2] (and so opposite index[0]),
//      hence the two lookups always go to different banks: one read per bank
//      still returns both counters in one cycle.  The GHR is a 12-bit
//      speculative history register: fetched conditional branches shift in the
//      predicted direction; a misprediction restores the committed history.
//
// read : preif_va (and allow) in, prediction of preif_va / preif_va + 4 in IF,
//        one cycle later.  va[31:12] and va_even/va_odd are registered with the
//        lookup.  The BTB/BHT RAMs return the entry as it was in the lookup
//        cycle; valid bits are indexed in IF from the registered va, so the
//        valid lookup is off the preif_va -> +4 -> mux chain.  A same-index
//        write at the lookup edge is therefore visible to valid but not to the
//        tag/target read; that one-cycle mismatch is accepted (a same-index
//        redirect cannot be resolved by the predictor anyway).  bht_idx_0/1 are
//        the gshare indices of the two words, registered with the counters so
//        the caller can carry them to ID and update exactly the counter that
//        was read.  Both slots are always returned: the top level drops the
//        second one when the pair crosses the icache line.
// write: one entry per cycle.  `wr_is_br` is the entry's new valid bit: a
//        resolved branch writes valid=1 plus target/type (and, for a
//        conditional branch, the BHT counter at wr_bht_idx and the real GHR
//        shift); a *prediction miss on a non-branch* writes only valid=0,
//        clearing the stale entry.  BTB tag/target and BHT are read before the
//        write edge (no write -> read bypass), while the IF-stage valid lookup
//        sees the write; this same-index mismatch is accepted.  There is no
//        global flush: valid is repaired entry by entry, and reset clears the
//        valid bits / GHR / RAS but not the BTB/BHT contents.  Fetched calls /
//        returns update the speculative 8-entry RAS (push pc+4 / pop); a
//        committed copy at resolution and wr_miss restore it after a miss.
module bp(
    input  wire        clk,
    input  wire        reset,       // clears the valid bits, GHR and RAS

    // read: preif va -> next cycle
    input  wire [31:0] preif_va,
    input  wire        allow,       // the fetch this lookup is for enters IF
    input  wire        fetch_pair,  // the second word of the pair is fetched
    output wire [ 1:0] pred,        // [0] preif_va, [1] preif_va + 4 taken
    output wire [ 1:0] bht_0,       // 2bit counters of the two entries
    output wire [ 1:0] bht_1,
    output wire [11:0] bht_idx_0,   // gshare indices of the two entries
    output wire [11:0] bht_idx_1,
    output wire [31:0] tgt_0,       // 0: no entry
    output wire [31:0] tgt_1,       // 0: no entry

    // write: one entry per cycle
    input  wire        wr_en,
    input  wire [31:0] wr_pc,
    input  wire        wr_is_br,    // 1: branch -> valid=1, 0: clear the entry
    input  wire [ 1:0] wr_type,     // 00 uncond, 01 cond, 10 call, 11 return
    input  wire [31:0] wr_target,
    input  wire [ 1:0] wr_bht,      // the new counter of wr_pc
    input  wire [11:0] wr_bht_idx,  // the gshare index that was read at fetch
    input  wire        wr_taken,    // real direction of the conditional branch
    input  wire        wr_miss      // this resolution is a prediction miss
);

localparam TAG_W = 20;              // va[31:12]
localparam TT_W  = TAG_W + 2;       // {va[31:12], type[1:0]}
localparam [1:0] TYPE_UNC  = 2'b00;
localparam [1:0] TYPE_COND = 2'b01;
localparam [1:0] TYPE_CALL = 2'b10;
localparam [1:0] TYPE_RET  = 2'b11;
localparam RAS_DEPTH = 8;

wire [ 8:0] btb_idx_even, btb_idx_odd;
wire [10:0] bht_addr_bank0, bht_addr_bank1;
wire [11:0] bht_idx_pc, bht_idx_pc4;
wire [13:0] va_4, va_even, va_odd;
wire [19:0] rd_va_hi;
wire        rd_sel;
wire [29:0] tgt_even, tgt_odd;      // read port outputs
wire [21:0] tt_even, tt_odd;
wire [ 1:0] bht_bank0, bht_bank1;
wire [29:0] tgt_pc, tgt_pc4;
wire [21:0] tt_pc, tt_pc4;
wire        hit_pc, hit_pc4, wr_even, wr_odd;
wire        bht_sel;
wire        bht_ghr_en;
wire        wr_bht_bank0, wr_bht_bank1;

// va + 4 on the bits the two indexes need; the carry above bit 13 is dropped,
// so the index wraps around (self loop).  A pair crossing the icache line is
// the top level's problem, both slots are returned here.
assign va_4     = {preif_va[13:12], preif_va[11:0] + 12'd4};
assign va_even  = preif_va[2] ? va_4 : preif_va[13:0];   // even word of the pair
assign va_odd   = preif_va[2] ? preif_va[13:0] : va_4;   // odd word of the pair

assign btb_idx_even = va_even[11:3];
assign btb_idx_odd  = va_odd [11:3];
assign rd_va_hi   = preif_va[31:12];
assign rd_sel     = preif_va[2];            // which table holds preif_va

// 12-bit speculative GHR (used for the BHT index) plus the committed copy
// kept for misprediction recovery.  Fetched conditional branches shift the
// speculative copy by their predicted direction; a resolution shifts the
// committed copy by the real direction.
reg [11:0] ghr;
reg [11:0] ghr_arch;

assign bht_ghr_en = wr_en & wr_is_br & (wr_type == TYPE_COND);

// gshare indices of the two words.  va and va + 4 have opposite bit 2, so
// their index LSBs differ and the two lookups land in different banks even
// though both use the same GHR.
assign bht_idx_pc  = preif_va[13:2] ^ ghr;
assign bht_idx_pc4 = va_4   [13:2] ^ ghr;

// bank 0 owns the word whose index LSB is 0.  bht_sel tells which bank holds
// preif_va, so the response can select the two counters back into slot order.
assign bht_sel = bht_idx_pc[0];
assign bht_addr_bank0 = bht_sel ? bht_idx_pc4[11:1] : bht_idx_pc [11:1];
assign bht_addr_bank1 = bht_sel ? bht_idx_pc [11:1] : bht_idx_pc4[11:1];

// valid bits: plain flip-flops; reset clears them, and every predictor write
// sets the addressed entry to wr_is_br (1 = branch, 0 = not a branch)
reg [511:0] valid_even, valid_odd;

// the lookup result, one cycle later in IF.  The tag/target/BHT RAMs still
// return the entry as it was in the lookup cycle.  The valid bits are read in
// IF, from the registered va_even/va_odd, so this lookup path starts at flops
// instead of the preif_va carry/mux chain.  A write at the lookup edge can
// therefore be seen by valid while tag/target are still old; same-index
// redirects are an accepted corner case.
reg  [19:0] rd_va_hi_r;
reg  [31:0] preif_va_r;
reg         rd_sel_r, allow_r;
reg  [ 8:0] v_index_even, v_index_odd;
reg         bht_sel_r;
reg  [11:0] bht_idx_0_r, bht_idx_1_r;
wire        v_pc, v_pc4;

always @(posedge clk) begin
    if (reset) begin
        rd_va_hi_r      <= 20'b0;
        preif_va_r      <= 32'b0;
        rd_sel_r        <= 1'b0;
        allow_r         <= 1'b0;
        v_index_even    <= 9'b0;
        v_index_odd     <= 9'b0;
        bht_sel_r       <= 1'b0;
        bht_idx_0_r     <= 12'b0;
        bht_idx_1_r     <= 12'b0;
    end
    else begin
        rd_va_hi_r      <= rd_va_hi;
        preif_va_r      <= preif_va;
        rd_sel_r        <= rd_sel;
        allow_r         <= allow;
        v_index_even    <= va_even[11:3];
        v_index_odd     <= va_odd[11:3];
        bht_sel_r       <= bht_sel;
        bht_idx_0_r     <= bht_idx_pc;
        bht_idx_1_r     <= bht_idx_pc4;
    end
end

assign v_pc  = rd_sel_r ? valid_odd [v_index_odd]  : valid_even[v_index_even];
assign v_pc4 = rd_sel_r ? valid_even[v_index_even] : valid_odd [v_index_odd];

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

assign hit_pc  = v_pc  & (tt_pc [TT_W-1:2] == rd_va_hi_r);
assign hit_pc4 = v_pc4 & (tt_pc4[TT_W-1:2] == rd_va_hi_r);

// return-address stack (RAS), 8 entries.  The speculative stack is pushed /
// popped by fetched calls / returns (using the BTB type).  The committed stack
// is updated when a call / return resolves and is copied into the speculative
// stack on a misprediction recovery.  A push when full overwrites the oldest
// entry (circular stack); a pop when empty is ignored.
reg [29:0] ras [0:RAS_DEPTH-1];
reg [ 2:0] ras_sp;
reg [ 3:0] ras_count;
reg [29:0] ras_arch [0:RAS_DEPTH-1];
reg [ 2:0] ras_arch_sp;
reg [ 3:0] ras_arch_count;
wire        ras_arch_push = wr_en & wr_is_br & (wr_type == TYPE_CALL);
wire        ras_arch_pop  = wr_en & wr_is_br & (wr_type == TYPE_RET);
wire [29:0] ras_top  = ras[ras_sp - 3'd1];
wire        ras_valid = (ras_count != 4'd0);

// the target is the entry's field, hit / allow are not gated into it: the
// caller only uses it when pred says taken (and pred is allow gated).  A
// return entry uses the RAS top; if the RAS is empty it falls back to the
// last target stored in the BTB.
assign tgt_0 = ((tt_pc [1:0] == TYPE_RET) & ras_valid) ? {ras_top, 2'b00}
                                                        : {tgt_pc,  2'b00};
assign tgt_1 = ((tt_pc4[1:0] == TYPE_RET) & ras_valid) ? {ras_top, 2'b00}
                                                        : {tgt_pc4, 2'b00};
assign bht_0 = allow_r ? (bht_sel_r ? bht_bank1 : bht_bank0) : 2'b0;
assign bht_1 = allow_r ? (bht_sel_r ? bht_bank0 : bht_bank1) : 2'b0;
// The indices are metadata, not a prediction: keep them even when allow
// gated the counter / prediction, so a branch that still enters ID (e.g. the
// sequential refill path) can update the counter at its lookup index.
assign bht_idx_0 = bht_idx_0_r;
assign bht_idx_1 = bht_idx_1_r;

// conditional branch: the counter MSB is the direction; unconditional,
// call and return are always taken
assign pred[0] = allow_r & hit_pc  & ((tt_pc [1:0] == TYPE_COND) ? bht_0[1] : 1'b1);
assign pred[1] = allow_r & hit_pc4 & ((tt_pc4[1:0] == TYPE_COND) ? bht_1[1] : 1'b1);

// speculative update from the fetched pair.  Slot 1 is only fetched when the
// top level really fetched a pair and slot 0 was not predicted taken.
wire fetch1_en  = fetch_pair & ~ pred[0];
wire fetch_call0 = allow_r & hit_pc  & (tt_pc [1:0] == TYPE_CALL);
wire fetch_ret0  = allow_r & hit_pc  & (tt_pc [1:0] == TYPE_RET );
wire fetch_call1 = allow_r & hit_pc4 & (tt_pc4[1:0] == TYPE_CALL) & fetch1_en;
wire fetch_ret1  = allow_r & hit_pc4 & (tt_pc4[1:0] == TYPE_RET ) & fetch1_en;
wire fetch_cond0 = allow_r & hit_pc  & (tt_pc [1:0] == TYPE_COND);
wire fetch_cond1 = allow_r & hit_pc4 & (tt_pc4[1:0] == TYPE_COND) & fetch1_en;
wire [29:0] fetch_call_pc = fetch_call0 ? (preif_va_r[31:2] + 30'd1)
                                        : (preif_va_r[31:2] + 30'd2);
wire [11:0] ghr_after0 = fetch_cond0 ? {ghr[10:0], bht_0[1]} : ghr;
wire [11:0] ghr_after1 = fetch_cond1 ? {ghr_after0[10:0], bht_1[1]} : ghr_after0;
wire [11:0] ghr_recover = (wr_is_br & (wr_type == TYPE_COND))
                        ? {ghr_arch[10:0], wr_taken} : ghr_arch;

integer k;
always @(posedge clk) begin
    if (reset) begin
        ghr          <= 12'b0;
        ghr_arch     <= 12'b0;
        ras_sp       <= 3'b0;
        ras_count    <= 4'b0;
        ras_arch_sp  <= 3'b0;
        ras_arch_count <= 4'b0;
    end
    else begin
        // committed history: real direction of a resolved conditional branch
        if (bht_ghr_en) ghr_arch <= {ghr_arch[10:0], wr_taken};

        // speculative history: fetched predictions, or restore on a miss
        if (wr_en & wr_miss) ghr <= ghr_recover;
        else                 ghr <= ghr_after1;

        // committed RAS: real call/return at resolution
        if (ras_arch_push) begin
            ras_arch[ras_arch_sp] <= wr_pc[31:2] + 30'd1;
            ras_arch_sp  <= ras_arch_sp + 3'd1;
            if (ras_arch_count != 4'd8)
                ras_arch_count <= ras_arch_count + 4'd1;
        end
        else if (ras_arch_pop) begin
            if (ras_arch_count != 4'd0) begin
                ras_arch_sp  <= ras_arch_sp - 3'd1;
                ras_arch_count <= ras_arch_count - 4'd1;
            end
        end

        // speculative RAS: fetched call/return, or copy the committed stack
        // on a prediction miss (including the resolving branch's own effect)
        if (wr_en & wr_miss) begin
            for (k = 0; k < RAS_DEPTH; k = k + 1) begin
                if (ras_arch_push && (ras_arch_sp == k))
                    ras[k] <= wr_pc[31:2] + 30'd1;
                else
                    ras[k] <= ras_arch[k];
            end
            if (ras_arch_push) begin
                ras_sp    <= ras_arch_sp + 3'd1;
                ras_count <= (ras_arch_count == 4'd8) ? 4'd8
                                                      : (ras_arch_count + 4'd1);
            end
            else if (ras_arch_pop && (ras_arch_count != 4'd0)) begin
                ras_sp    <= ras_arch_sp - 3'd1;
                ras_count <= ras_arch_count - 4'd1;
            end
            else begin
                ras_sp    <= ras_arch_sp;
                ras_count <= ras_arch_count;
            end
        end
        else if (fetch_call0 | fetch_call1) begin
            ras[ras_sp] <= fetch_call_pc;
            ras_sp      <= ras_sp + 3'd1;
            if (ras_count != 4'd8) ras_count <= ras_count + 4'd1;
        end
        else if (fetch_ret0 | fetch_ret1) begin
            if (ras_count != 4'd0) begin
                ras_sp    <= ras_sp - 3'd1;
                ras_count <= ras_count - 4'd1;
            end
        end
    end
end

// BHT write: use the saved index of the fetch, because the GHR may have
// advanced since then.  Bank is the index LSB, address is index[11:1].
// bht_ghr_en already requires wr_is_br: a non-branch clear does not touch BHT.
assign wr_bht_bank0 = bht_ghr_en & ~ wr_bht_idx[0];
assign wr_bht_bank1 = bht_ghr_en &   wr_bht_idx[0];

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

bht u_bht_bank0(
    .clka  (clk                       ),
    .ena   (1'b1                      ),
    .wea   (wr_bht_bank0              ),
    .addra (wr_bht_idx[11:1]          ),
    .dina  (wr_bht                    ),
    .clkb  (clk                       ),
    .enb   (1'b1                      ),
    .addrb (bht_addr_bank0            ),
    .doutb (bht_bank0                 )
);

bht u_bht_bank1(
    .clka  (clk                       ),
    .ena   (1'b1                      ),
    .wea   (wr_bht_bank1              ),
    .addra (wr_bht_idx[11:1]          ),
    .dina  (wr_bht                    ),
    .clkb  (clk                       ),
    .enb   (1'b1                      ),
    .addrb (bht_addr_bank1            ),
    .doutb (bht_bank1                 )
);

endmodule
