module dcache(
    input  wire         clk,
    input  wire         reset,

    input  wire [11:0]  va,             // {index, offset}
    input  wire [19:0]  pt,             // physical tag, valid in the response cycle

    // read
    input  wire         read_req,       // issue a lookup, result is valid one cycle later
    input  wire         read_use,       // this cycle consumes the previous lookup's result
    output wire         read_hit,
    output wire [31:0]  read_data,

    // miss / cacop view: the one line this access would evict / invalidate.
    // lookup_d is valid on the response cycle, lookup_pa / lookup_line while
    // `lookup` has read the line out; the way itself is chosen inside the cache
    input  wire         lookup,         // 1: also read the other banks -> full line
    output wire         lookup_d,       // d bit of that line
    output wire [31:0]  lookup_pa,      // {tag, index, 4'b0}
    output wire [127:0] lookup_line,    // {w12, w8, w4, w0}

    // write
    input  wire         write_req,
    input  wire [11:0]  write_va,
    input  wire [31:0]  write_data,     // byte-merged by the mmu

    // cacop
    input  wire         cacop_en,
    input  wire         cacop_hit_mode,      // 1 = hit invalidate, 0 = direct index

    // refill
    input  wire         refill_we,
    input  wire         refill_dirty,   // d bit stored with the line
    input  wire [127:0] refill_data
);

wire [ 7:0] index;
wire [ 7:0] write_index;
wire [ 1:0] write_bank;
wire hit_way [1:0];
wire tag_we_way [1:0];

wire [127:0] rdata_way_line [1:0];
wire [31:0]  rdata_way_word [1:0];
wire [21:0]  rtagvd_way [1:0];
wire [19:0]  rtagvd_tag [1:0];
wire         rtagvd_v [1:0];
wire         rtagvd_d [1:0];

wire cacop_we_way [1:0];
wire cacop_way [1:0];
wire [21:0] cacop_tagvd_data;

wire refill_we_way [1:0];
wire [21:0] refill_tagvd_data;
wire [21:0] write_tagvd_data;

wire [21:0] wtagvd_data;

wire [ 7:0] last_index;
reg [255:0] lru_table;
// FPGA: no reset on the table; the power-up value is the configuration bit
// instead.  It must still be defined for 4-state simulation.
initial lru_table = 256'b0;

reg  [11:0] last_va;
reg  [19:0] lookup_tag;  // tag of the line the lookup read out
reg         lru_r;      // lru_table[index] of the lookup in flight

// read / write of the same entry in the same cycle case
wire        rw_same_index, rw_same_bank, bypass_rw_same_index;
wire        bypass_way [1:0], bypass_word [1:0];
reg         bypass_way_reg [1:0], bypass_word_reg [1:0];
reg  [31:0] bypass_data_reg;

// read port enables, write port enables
wire        need_d_we, tag_read;
wire [ 3:0] rd_bank, rd_en;
wire        wr_way [1:0], wr_tag_way [1:0];
wire [ 3:0] wr_bank_way [1:0];
wire [ 3:0] bank_we [1:0];
wire [127:0] bank_din;

wire [ 1:0] rword_offset;

wire        lookup_sel_wire;
reg         lookup_sel_reg;

assign index       = va[11:4];
assign write_index = write_va[11:4];
assign write_bank  = write_va[3:2];
assign last_index  = last_va[11:4];

assign rw_same_index = (index == write_index);
assign rw_same_bank  = (va[3:2] == write_bank);
assign need_d_we  = ~ rtagvd_d[hit_way[1]];

// A store hit and the next access's lookup are in the same cycle (the lookup
// is issued one cycle early) and may hit the same entry.  Compare the read /
// write address once, in the write cycle.  A store only sets d, so tag / valid
// keep going straight to the hit compare and only the d bit is patched.
assign bypass_rw_same_index  = read_req & write_req & rw_same_index;
assign bypass_way[0]  = bypass_rw_same_index & wr_tag_way[0];
assign bypass_way[1]  = bypass_rw_same_index & wr_tag_way[1];
assign bypass_word[0] = bypass_rw_same_index & rw_same_bank & wr_way[0];
assign bypass_word[1] = bypass_rw_same_index & rw_same_bank & wr_way[1];

// bank select.  A line lives in exactly one way: a lookup hits at most one way
// and a refill only writes the LRU way of a miss.  A store is written on the
// response cycle of its own lookup, so the way is simply the hit way held by
// the tag compare (hit_way[1]); read_data may key off hit_way[0].
assign rd_bank        = 4'b0001 << va[3:2];
assign wr_way[0]      = write_req & ~ hit_way[1];
assign wr_way[1]      = write_req &   hit_way[1];
assign wr_tag_way[0]  = wr_way[0] & need_d_we;  // d already set -> no tag write
assign wr_tag_way[1]  = wr_way[1] & need_d_we;
assign wr_bank_way[0] = {4{wr_way[0]}} & (4'b0001 << write_bank);
assign wr_bank_way[1] = {4{wr_way[1]}} & (4'b0001 << write_bank);

// port B (read): the lookup of the next access, or the full line a miss /
// cacop needs for its write-back
assign rd_en  = lookup ? 4'b1111 : (read_req ? rd_bank : 4'b0000);
assign tag_read = read_req | lookup;

// port A (write): the store hit, a refill (whole line) or a cacop invalidate
assign bank_we[0] = refill_we_way[0] ? 4'b1111 : wr_bank_way[0];
assign bank_we[1] = refill_we_way[1] ? 4'b1111 : wr_bank_way[1];

assign bank_din = write_req ? {4{write_data}} : refill_data;

// word select: only the read bank is fresh, pick it with last_va[3:2]
assign rword_offset = last_va[3:2];
assign rdata_way_word[0] = bypass_word_reg[0] ? bypass_data_reg
                                              : rdata_way_line[0][rword_offset * 32 +: 32];
assign rdata_way_word[1] = bypass_word_reg[1] ? bypass_data_reg
                                              : rdata_way_line[1][rword_offset * 32 +: 32];

assign {rtagvd_tag[0], rtagvd_v[0], rtagvd_d[0]} = rtagvd_way[0] | {21'b0, bypass_way_reg[0]};
assign {rtagvd_tag[1], rtagvd_v[1], rtagvd_d[1]} = rtagvd_way[1] | {21'b0, bypass_way_reg[1]};

assign hit_way[0] = (rtagvd_tag[0] == pt) & rtagvd_v[0];
assign hit_way[1] = (rtagvd_tag[1] == pt) & rtagvd_v[1];

assign read_hit  = hit_way[0] | hit_way[1];
assign read_data = hit_way[0] ? rdata_way_word[0] : rdata_way_word [1];

// direct index addressing: way = VA[Way-1:0], i.e. VA[0] for the two ways;
// hit invalidate instead picks the way whose tag matches
assign cacop_way[0] = ~ va[0];
assign cacop_way[1] =   va[0];

assign cacop_we_way [0] = cacop_en & (cacop_hit_mode ? hit_way[0] : cacop_way[0]);
assign cacop_we_way [1] = cacop_en & (cacop_hit_mode ? hit_way[1] : cacop_way[1]);

assign cacop_tagvd_data  = 22'b0;                           // invalidate: clear tag/v/d
assign refill_tagvd_data = {pt, 1'b1, refill_dirty};         // {tag, v=1, d}
assign write_tagvd_data  = {rtagvd_tag[hit_way[1]], 2'b11}; // {tag, v=1, d=1}

assign wtagvd_data = refill_we ? refill_tagvd_data
                   : write_req ? write_tagvd_data
                   :             cacop_tagvd_data;

// lru_table[i] is a 256:1 mux; the refill way uses the copy registered with the
// lookup (below), so the way/RAM enable does not wait for that mux
assign refill_we_way[0] = refill_we & ~ lru_r;
assign refill_we_way[1] = refill_we &   lru_r;

assign tag_we_way[0] = cacop_we_way[0] | refill_we_way[0] | wr_tag_way[0];
assign tag_we_way[1] = cacop_we_way[1] | refill_we_way[1] | wr_tag_way[1];

// the lookup address / offset of the access whose response is consumed this cycle
always @(posedge clk) begin
    if (read_req) last_va <= va;
end

// read the LRU bit together with the tag / data RAMs: hit way / lookup way, the
// store way, the refill way and every RAM address/enable then come from a flop
// instead of from the 256:1 LRU mux inside the response cycle.  If the response
// this cycle updates the LRU of the set being looked up, take the new value.
always @(posedge clk) begin
    if (reset)         lru_r <= 1'b0;
    else if (read_req) lru_r <= (read_use & read_hit & (last_index == index))
                              ? hit_way[0] : lru_table[index];
end

// LRU: only the access that consumes its lookup result may touch it
always @(posedge clk) begin
    if (read_use & read_hit)            lru_table[last_index] <= hit_way[0];
    else if (refill_we)                 lru_table[index] <= ~ lru_table[index];
end

// the entries the same-cycle lookup read before the write got there
always @(posedge clk) begin
    bypass_way_reg[0]  <= bypass_way[0];
    bypass_way_reg[1]  <= bypass_way[1];
    bypass_word_reg[0] <= bypass_word[0];
    bypass_word_reg[1] <= bypass_word[1];
    bypass_data_reg    <= write_data;
end

// way select: hit -> hit way, miss -> LRU way, and for a cacop the way it
// addresses (VA[Way-1:0] = VA[0] for store tag / index invalidate, the hit way
// for hit invalidate).  Held after the response cycle so the write-back
// sequence keeps using the way that was chosen when the line was read out.
assign lookup_sel_wire = cacop_en ? (cacop_hit_mode ? hit_way[1] : va[0])
                    : lru_r;    // read / write hit case should not need to look up

always @(posedge clk) begin
    if (reset)         lookup_sel_reg <= 1'b0;
    else if (read_use) lookup_sel_reg <= lookup_sel_wire;
end

// view for the mmu: only the lookup line.  lookup_d is read while the result is
// consumed (read_use, i.e. the cacop act / a miss), lookup_pa and lookup_line
// only one cycle later in cache_lookup, where lookup_sel_reg still holds the way.
// va is the line of interest in both, so it gives the index.
assign lookup_d    = lookup_sel_wire ? rtagvd_d[1] : rtagvd_d[0];
// The write-back address needs the line's tag, but a dcache cacop invalidates
// that very entry in the cycle it is read out (the invalidate is in the same
// TLB_ACC cycle as the full-line read), and a pseudo dual port RAM has no
// read/write bypass: a same-address read while writing is undefined.  Latch
// the tag with the read, i.e. before the invalidate lands.
always @(posedge clk) begin
    if (lookup) lookup_tag <= lookup_sel_wire ? rtagvd_tag[1] : rtagvd_tag[0];
end

assign lookup_pa   = {lookup_tag, last_index, 4'b0};
assign lookup_line = lookup_sel_reg ? rdata_way_line[1] : rdata_way_line[0];

// RAM instances: pseudo dual port, clka/ena/wea/addra/dina write, clkb = clk
// with enb/addrb/doutb read
tagvd u_tagvd_way0(
    .clka  (clk                       ),
    .ena   (1'b1                      ),
    .wea   (tag_we_way[0]             ),
    .addra (write_index               ),
    .dina  (wtagvd_data               ),
    .clkb  (clk                       ),
    .enb   (tag_read                  ),
    .addrb (index                     ),
    .doutb (rtagvd_way[0]             )
);

data_ram u_way0_w0 (
    .clka (clk                        ),
    .ena  (1'b1                       ),
    .wea  (bank_we[0][0]              ),
    .addra(write_index                ),
    .dina (bank_din[ 31:  0]          ),
    .clkb (clk                        ),
    .enb  (rd_en[0]                   ),
    .addrb(index                      ),
    .doutb(rdata_way_line[0][ 31:  0] )
);
data_ram u_way0_w4 (
    .clka (clk                        ),
    .ena  (1'b1                       ),
    .wea  (bank_we[0][1]              ),
    .addra(write_index                ),
    .dina (bank_din[ 63: 32]          ),
    .clkb (clk                        ),
    .enb  (rd_en[1]                   ),
    .addrb(index                      ),
    .doutb(rdata_way_line[0][ 63: 32] )
);
data_ram u_way0_w8 (
    .clka (clk                        ),
    .ena  (1'b1                       ),
    .wea  (bank_we[0][2]              ),
    .addra(write_index                ),
    .dina (bank_din[ 95: 64]          ),
    .clkb (clk                        ),
    .enb  (rd_en[2]                   ),
    .addrb(index                      ),
    .doutb(rdata_way_line[0][ 95: 64] )
);
data_ram u_way0_w12(
    .clka (clk                        ),
    .ena  (1'b1                       ),
    .wea  (bank_we[0][3]              ),
    .addra(write_index                ),
    .dina (bank_din[127: 96]          ),
    .clkb (clk                        ),
    .enb  (rd_en[3]                   ),
    .addrb(index                      ),
    .doutb(rdata_way_line[0][127: 96] )
);

tagvd u_tagvd_way1(
    .clka  (clk                       ),
    .ena   (1'b1                      ),
    .wea   (tag_we_way[1]             ),
    .addra (write_index               ),
    .dina  (wtagvd_data               ),
    .clkb  (clk                       ),
    .enb   (tag_read                  ),
    .addrb (index                     ),
    .doutb (rtagvd_way[1]             )
);

data_ram u_way1_w0 (
    .clka (clk                        ),
    .ena  (1'b1                       ),
    .wea  (bank_we[1][0]              ),
    .addra(write_index                ),
    .dina (bank_din[ 31:  0]          ),
    .clkb (clk                        ),
    .enb  (rd_en[0]                   ),
    .addrb(index                      ),
    .doutb(rdata_way_line[1][ 31:  0] )
);
data_ram u_way1_w4 (
    .clka (clk                        ),
    .ena  (1'b1                       ),
    .wea  (bank_we[1][1]              ),
    .addra(write_index                ),
    .dina (bank_din[ 63: 32]          ),
    .clkb (clk                        ),
    .enb  (rd_en[1]                   ),
    .addrb(index                      ),
    .doutb(rdata_way_line[1][ 63: 32] )
);
data_ram u_way1_w8 (
    .clka (clk                        ),
    .ena  (1'b1                       ),
    .wea  (bank_we[1][2]              ),
    .addra(write_index                ),
    .dina (bank_din[ 95: 64]          ),
    .clkb (clk                        ),
    .enb  (rd_en[2]                   ),
    .addrb(index                      ),
    .doutb(rdata_way_line[1][ 95: 64] )
);
data_ram u_way1_w12(
    .clka (clk                        ),
    .ena  (1'b1                       ),
    .wea  (bank_we[1][3]              ),
    .addra(write_index                ),
    .dina  (bank_din[127: 96]         ),
    .clkb (clk                        ),
    .enb  (rd_en[3]                   ),
    .addrb(index                      ),
    .doutb(rdata_way_line[1][127: 96] )
);

endmodule
