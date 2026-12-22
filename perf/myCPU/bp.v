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
//      non-speculative history register, updated with the real direction when
//      a conditional branch resolves.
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
//        valid bits / GHR / RAS but not the BTB/BHT contents.  A call or
//        return also updates the 8-entry RAS (push pc+4 / pop) at resolution.
module bp(
    input  wire        clk,
    input  wire        reset,       // clears the valid bits, GHR and RAS

    // read: preif va -> next cycle
    input  wire [31:0] preif_va,
    input  wire        allow,       // the fetch this lookup is for enters IF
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
    input  wire        lp_upd_en,   // conditional branch resolved in ID (early LPT update)
    input  wire [31:0] lp_upd_pc,
    input  wire [31:0] lp_upd_target,
    input  wire        lp_upd_taken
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

// 12-bit non-speculative GHR.  Reset clears it; a conditional branch
// resolution shifts in its real direction.  There is no flush: the top level
// only writes BHT/GHR for a real branch resolution.
reg [11:0] ghr;

assign bht_ghr_en = wr_en & wr_is_br & (wr_type == TYPE_COND);

always @(posedge clk) begin
    if (reset)           ghr <= 12'b0;
    else if (bht_ghr_en) ghr <= {ghr[10:0], wr_taken};
end

// ---------------------------------------------------------------------------
// Loop-exit predictor for backward conditional branches.
//
// A small fully tagged table is indexed by PC.  For each backward conditional
// branch it remembers how many consecutive taken executions have been seen
// (cnt) and the learned loop trip count (trip).  Once a trip count is known,
// the loop predictor supplies the direction (taken while cnt+1 < trip,
// not-taken when cnt+1 reaches trip); before that, or for branches that are
// not backward conditional, gshare still decides.  The table is updated from
// the actual resolution outcome; no pipeline metadata is needed.
//
// Entry: {unused-valid, tag[4:0], cnt[3:0], trip[3:0]}
//   valid lives in the separate lpt_valid vector (reset to 0)
//   index = (pc[11:2] ^ pc[15:12]) for 1024 entries, tag = pc[15:12]
// ---------------------------------------------------------------------------
reg [13:0] lpt [0:1023];
// Valid bits are separate so reset does not have to clear the whole data array.
reg [1023:0] lpt_valid;
wire [31:0] preif_va4_full = preif_va + 32'd4;
reg  [13:0] lpt_ent0_r, lpt_ent1_r;
reg  [11:0] lpt_lo0_r, lpt_lo1_r;
wire [ 4:0] lpt_wtag = {1'b0, lp_upd_pc[15:12]};
// Hash the 4 KB page bits into the index: a plain PC[11:2] index makes
// branches at the same 4 KB offset in different pages evict each other.
wire [ 9:0] lpt_widx = lp_upd_pc[11:2] ^ {6'b0, lp_upd_pc[15:12]};
wire [ 9:0] lpt_idx0 = preif_va     [11:2] ^ {6'b0, preif_va     [15:12]};
wire [ 9:0] lpt_idx1 = preif_va4_full[11:2] ^ {6'b0, preif_va4_full[15:12]};
wire [13:0] lpt_old  = lpt[lpt_widx];
wire        lpt_old_v = lpt_valid[lpt_widx];
wire        lpt_wr_en = lp_upd_en & (lp_upd_target < lp_upd_pc);
reg         lpt_v0_r, lpt_v1_r;

always @(posedge clk) begin
    if (reset) lpt_valid <= 1024'b0;
    else if (lpt_wr_en) lpt_valid[lpt_widx] <= 1'b1;
end

always @(posedge clk) begin
    if (reset) begin
        lpt_ent0_r <= 14'b0;
        lpt_ent1_r <= 14'b0;
        lpt_lo0_r  <= 12'b0;
        lpt_lo1_r  <= 12'b0;
        lpt_v0_r   <= 1'b0;
        lpt_v1_r   <= 1'b0;
    end
    else begin
        lpt_ent0_r <= lpt[lpt_idx0];
        lpt_ent1_r <= lpt[lpt_idx1];
        lpt_lo0_r  <= preif_va     [11:0];
        lpt_lo1_r  <= preif_va4_full[11:0];
        lpt_v0_r   <= lpt_valid[lpt_idx0];
        lpt_v1_r   <= lpt_valid[lpt_idx1];
    end
end

always @(posedge clk) begin
    if (lpt_wr_en) begin
        if (lpt_old_v && (lpt_old[12:8] == lpt_wtag)) begin
            if (lp_upd_taken) begin
                if ((lpt_old[3:0] != 4'd0) && (lpt_old[7:4] + 4'd1 >= lpt_old[3:0]))
                    lpt[lpt_widx] <= {1'b1, lpt_wtag, lpt_old[7:4] + 4'd1, 4'd0};
                else
                    lpt[lpt_widx] <= {1'b1, lpt_wtag,
                                        (lpt_old[7:4] == 4'hf) ? 4'hf : lpt_old[7:4] + 4'd1,
                                        lpt_old[3:0]};
            end else begin
                lpt[lpt_widx] <= {1'b1, lpt_wtag, 4'd0,
                                    (lpt_old[7:4] == 4'hf) ? 4'hf : lpt_old[7:4] + 4'd1};
            end
        end else begin
            lpt[lpt_widx] <= {1'b1, lpt_wtag,
                                (lp_upd_taken ? 4'd1 : 4'd0),
                                (lp_upd_taken ? 4'd0 : 4'd1)};
        end
    end
end

wire [4:0] lpt_tag0 = {1'b0, rd_va_hi_r[3:0]};
wire [4:0] lpt_tag1 = {1'b0, rd_va_hi_r[3:0]};
wire [31:0] lpt_pc0 = {rd_va_hi_r, lpt_lo0_r};
wire [31:0] lpt_pc1 = {rd_va_hi_r, lpt_lo1_r};
wire lpt_back0 = (tgt_0 < lpt_pc0);
wire lpt_back1 = (tgt_1 < lpt_pc1);
wire lpt_use0 = allow_r & hit_pc  & (tt_pc [1:0] == TYPE_COND)
              & lpt_v0_r & (lpt_ent0_r[12:8] == lpt_tag0) & lpt_back0
              & (lpt_ent0_r[3:0] != 4'd0);
wire lpt_use1 = allow_r & hit_pc4 & (tt_pc4[1:0] == TYPE_COND)
              & lpt_v1_r & (lpt_ent1_r[12:8] == lpt_tag1) & lpt_back1
              & (lpt_ent1_r[3:0] != 4'd0);
wire lpt_exit0 = lpt_use0 & ({1'b0, lpt_ent0_r[7:4]} + 5'd1 >= {1'b0, lpt_ent0_r[3:0]});
wire lpt_exit1 = lpt_use1 & ({1'b0, lpt_ent1_r[7:4]} + 5'd1 >= {1'b0, lpt_ent1_r[3:0]});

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
reg         rd_sel_r, allow_r;
reg  [ 8:0] v_index_even, v_index_odd;
reg         bht_sel_r;
reg  [11:0] bht_idx_0_r, bht_idx_1_r;
wire        v_pc, v_pc4;

always @(posedge clk) begin
    if (reset) begin
        rd_va_hi_r      <= 20'b0;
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

// return-address stack (RAS), 8 entries.  Push/pop is non-speculative and
// happens when a call/return resolves (the same write port as the BTB).  A
// push when full overwrites the oldest entry (circular stack); a pop when
// empty is ignored.  Fetch reads the top without popping.
reg [29:0] ras [0:RAS_DEPTH-1];
reg [ 2:0] ras_sp;
reg [ 3:0] ras_count;
wire        ras_push = wr_en & wr_is_br & (wr_type == TYPE_CALL);
wire        ras_pop  = wr_en & wr_is_br & (wr_type == TYPE_RET);
wire [29:0] ras_top  = ras[ras_sp - 3'd1];
wire        ras_valid = (ras_count != 4'd0);

always @(posedge clk) begin
    if (reset) begin
        ras_sp    <= 3'b0;
        ras_count <= 4'b0;
    end
    else if (ras_push) begin
        ras[ras_sp] <= wr_pc[31:2] + 30'd1;     // return address = pc + 4
        ras_sp      <= ras_sp + 3'd1;
        if (ras_count != 4'd8) ras_count <= ras_count + 4'd1;
    end
    else if (ras_pop) begin
        if (ras_valid) begin
            ras_sp    <= ras_sp - 3'd1;
            ras_count <= ras_count - 4'd1;
        end
    end
end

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
// The indices are metadata, not a prediction: keep them available even when
// allow gated the counter / prediction, because the normal fetch path still
// carries the index that was read for that pair.  (The sequential-refill path
// in mycpu_top deliberately zeroes these fields: its PC is advanced by the
// streamer and the lookup address is not guaranteed to be aligned with the
// word being delivered.)
assign bht_idx_0 = bht_idx_0_r;
assign bht_idx_1 = bht_idx_1_r;

// conditional branch: the counter MSB is the direction; unconditional,
// call and return are always taken
assign pred[0] = allow_r & hit_pc  & ((tt_pc [1:0] == TYPE_COND)
                                        ? (lpt_use0 ? ~lpt_exit0 : bht_0[1]) : 1'b1);
assign pred[1] = allow_r & hit_pc4 & ((tt_pc4[1:0] == TYPE_COND)
                                        ? (lpt_use1 ? ~lpt_exit1 : bht_1[1]) : 1'b1);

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
