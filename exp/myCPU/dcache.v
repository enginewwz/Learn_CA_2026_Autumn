// 4-way / 64 set / 64B line data cache (16 KB), single port.
//
// Same storage shape as the icache: one single port 64 x 512 line RAM and one
// single port 64 x 22 tag RAM per way.  Every lookup reads the whole 64B line
// of all four ways; a store hit writes the whole line back with its 32bit word
// replaced (the mmu has already byte-merged the store data into write_data).
//
// Single port consequence: a store hit writes its line in the same cycle the
// *next* access's lookup would read the array.  read_write_conflict tells the
// mmu to drop that lookup and hold the access one cycle; the store still
// completes (the access itself is not stalled, only the next lookup is
// re-issued).
module dcache(
    input  wire         clk,
    input  wire         reset,

    input  wire [11:0]  va,             // {index[11:6], word[5:2], byte[1:0]}
    input  wire [19:0]  pt,             // physical tag, valid in the response cycle

    // read
    input  wire         read_req,       // issue a lookup, result is valid one cycle later
    input  wire         read_use,       // this cycle consumes the previous lookup's result
    output wire         read_hit,
    output wire [31:0]  read_data,

    // miss / cacop view: the one line this access would evict / invalidate.
    // lookup_d is valid on the response cycle, lookup_pa / lookup_line while
    // `lookup` has read the line out; the way is the one held in lookup_sel_reg
    input  wire         lookup,         // 1: capture the line for a write-back
    output wire         lookup_d,       // d bit of that line
    output wire [31:0]  lookup_pa,      // {tag, index, 6'b0}
    output wire [511:0] lookup_line,    // the 64B line

    // write
    input  wire         write_req,
    input  wire [11:0]  write_va,
    input  wire [31:0]  write_data,     // byte-merged by the mmu
    output wire         read_write_conflict,

    // cacop
    input  wire         cacop_en,
    input  wire         cacop_hit_mode,      // 1 = hit invalidate, 0 = direct index

    // refill
    input  wire         refill_we,
    input  wire         refill_dirty,   // d bit stored with the line
    input  wire [511:0] refill_data
);

// geometry
localparam LINE_W = 512;        // 64 B line
localparam IDX_W  = 6;          // 64 sets
localparam WAYS   = 4;          // 4 ways
localparam WAY_W  = 2;

wire [IDX_W-1:0]  index;
wire [IDX_W-1:0]  write_index;
wire [IDX_W-1:0]  last_index;
wire [   3:0]     write_word;        // word offset inside the 64B line

wire [WAYS-1:0]   hit_way;
wire [WAY_W-1:0]  hit_idx;
wire [WAYS-1:0]   tag_we_way;
wire [WAYS-1:0]   cacop_we_way;
wire [WAYS-1:0]   refill_we_way;
wire [WAYS-1:0]   wr_way;
wire [WAYS-1:0]   wr_tag_way;

wire [LINE_W-1:0] rdata_way_line [0:WAYS-1];
wire [   31:0]    rdata_way_word [0:WAYS-1];
wire [   21:0]    rtagvd_way     [0:WAYS-1];
wire [   19:0]    rtagvd_tag     [0:WAYS-1];
wire [WAYS-1:0]   rtagvd_v;
wire [WAYS-1:0]   rtagvd_d;

wire              need_d_we;
wire [   21:0]    cacop_tagvd_data;
wire [   21:0]    refill_tagvd_data;
wire [   21:0]    write_tagvd_data;
wire [   21:0]    wtagvd_data;

wire [WAY_W-1:0]  cacop_way;
wire [WAY_W-1:0]  lookup_sel_wire;
wire [WAY_W-1:0]  fill_way;
wire [WAY_W-1:0]  lru_way;

reg  [WAY_W-1:0]  lookup_sel_reg;
reg  [   19:0]    lookup_tag;
reg  [   11:0]    last_va;

// read / write of the same array in the same cycle: the store wins, the lookup
// is dropped and the mmu re-issues it one cycle later
wire              read_go;

// the store's line with its word replaced; the mmu has merged the bytes already
reg  [LINE_W-1:0] store_line;

genvar g;

assign index       = va[11:6];
assign write_index = write_va[11:6];
assign write_word  = write_va[5:2];
assign last_index  = last_va[11:6];

// word select: only the addressed word is used, but the whole line is on the
// RAM output anyway
assign rdata_way_word[0] = rdata_way_line[0][last_va[5:2] * 32 +: 32];
assign rdata_way_word[1] = rdata_way_line[1][last_va[5:2] * 32 +: 32];
assign rdata_way_word[2] = rdata_way_line[2][last_va[5:2] * 32 +: 32];
assign rdata_way_word[3] = rdata_way_line[3][last_va[5:2] * 32 +: 32];

assign read_hit  = | hit_way;

// hit_way is one-hot by construction (see icache.v): a tag lives in exactly
// one way, a refill only runs on a miss, and a cacop only invalidates.
// hit_sel makes it explicit for the mask-and-or read mux and keeps the lowest
// matched way, so it behaves exactly like the old priority mux even if a
// duplicate tag ever appeared.
wire [WAYS-1:0] hit_sel = hit_way & (~ hit_way + 4'd1);
assign read_data = ({32{hit_sel[0]}} & rdata_way_word[0])
                 | ({32{hit_sel[1]}} & rdata_way_word[1])
                 | ({32{hit_sel[2]}} & rdata_way_word[2])
                 | ({32{hit_sel[3]}} & rdata_way_word[3]);

// a single port array cannot be read and written in the same cycle.  A store
// hit always writes the line this cycle, and the lookup of the access behind
// it is issued this very cycle (the lookup runs one cycle early), so it has to
// wait one cycle.  Refill / cacop writes never overlap a lookup: the MEM stage
// is held while they happen and no lookup is issued.
assign read_write_conflict = read_req & write_req;
assign read_go             = read_req & ~ read_write_conflict;

assign need_d_we = ~ rtagvd_d[hit_idx];

assign cacop_way = va[1:0];

assign cacop_tagvd_data  = 22'b0;                           // invalidate: clear tag/v/d
assign refill_tagvd_data = {pt, 1'b1, refill_dirty};         // {tag, v=1, d}
assign write_tagvd_data  = {rtagvd_tag[hit_idx], 2'b11};     // {tag, v=1, d=1}

assign wtagvd_data = refill_we ? refill_tagvd_data
                   : write_req ? write_tagvd_data
                   :             cacop_tagvd_data;

assign hit_idx = hit_way[0] ? 2'd0 :
                 hit_way[1] ? 2'd1 :
                 hit_way[2] ? 2'd2 : 2'd3;

// victim for a miss: lowest invalid way, else the LRU way.  For a cacop the way
// is the one the instruction addresses (VA[1:0]) or the hit way.
assign fill_way = ~ rtagvd_v[0] ? 2'd0 :
                  ~ rtagvd_v[1] ? 2'd1 :
                  ~ rtagvd_v[2] ? 2'd2 :
                  ~ rtagvd_v[3] ? 2'd3 : lru_way;

assign lookup_sel_wire = cacop_en ? (cacop_hit_mode ? hit_idx : va[1:0])
                                  : fill_way;

assign lookup_d = rtagvd_d[lookup_sel_wire];

// the way chosen when the line was read out is kept for the whole write-back /
// refill sequence (the tag may already have been invalidated by a cacop)
always @(posedge clk) begin
    if (reset)        lookup_sel_reg <= 2'b0;
    else if (read_use) lookup_sel_reg <= lookup_sel_wire;
end

// write-back address tag: latch it with the line read, before a cacop's
// invalidate lands in the tag RAM (single port NO_CHANGE keeps the old output,
// but the tag must not come from the new, zeroed contents)
always @(posedge clk) begin
    if (lookup) lookup_tag <= rtagvd_tag[lookup_sel_wire];
end

assign lookup_pa   = {lookup_tag, last_index, 6'b0};
assign lookup_line = rdata_way_line[lookup_sel_reg];

// the lookup address of the access whose response is consumed this cycle
always @(posedge clk) begin
    if (read_go) last_va <= va;
end

// store line: take the hit way's line, put the merged word in its place
always @(*) begin
    store_line = rdata_way_line[hit_idx];
    store_line[{write_word, 5'b0} +: 32] = write_data;
end

cache_lru4 #(.SETS(1 << IDX_W), .IDX_W(IDX_W)) u_lru(
    .clk      (clk                       ),
    .hit_upd  (read_use & read_hit       ),
    .hit_way  (hit_idx                   ),
    .fill_upd (refill_we                 ),
    .fill_way (lookup_sel_reg            ),
    .index    (last_index                ),
    .lru_way  (lru_way                   )
);

generate
    for (g = 0; g < WAYS; g = g + 1) begin : g_way
        assign {rtagvd_tag[g], rtagvd_v[g], rtagvd_d[g]} = rtagvd_way[g];

        assign hit_way[g] = (rtagvd_tag[g] == pt) & rtagvd_v[g];

        assign wr_way[g]      = write_req & hit_way[g];
        assign wr_tag_way[g]  = wr_way[g] & need_d_we;

        assign cacop_we_way [g] = cacop_en & (cacop_hit_mode ? hit_way[g]
                                                             : (cacop_way == g));
        assign refill_we_way[g] = refill_we & (lookup_sel_reg == g);

        assign tag_we_way[g] = cacop_we_way[g] | refill_we_way[g] | wr_tag_way[g];
    end
endgenerate

// RAM instances: single port, read latency 1.
//   read  : read_go (a normal lookup; the whole line comes out)
//   write : the store hit (whole line), a refill (whole line) or a cacop (tag
//           only)
// A cacop does not write data, so the line read out by its own lookup stays on
// the data RAM outputs for the write-back.
tagvd64 u_tagvd_way0(
    .clka  (clk                                                          ),
    .ena   (read_go | tag_we_way[0]        ),
    .wea   (tag_we_way[0]                  ),
    .addra (tag_we_way[0] ? write_index : index),
    .dina  (wtagvd_data                                                  ),
    .douta (rtagvd_way[0]                                                )
);

cache_ram u_line_way0(
    .clka  (clk                                                          ),
    .ena   (read_go | refill_we_way[0] | wr_way[0]                       ),
    .wea   (refill_we_way[0] | wr_way[0]                                 ),
    .addra ((refill_we_way[0] | wr_way[0]) ? write_index : index         ),
    .dina  (refill_we_way[0] ? refill_data : store_line                  ),
    .douta (rdata_way_line[0]                                            )
);

tagvd64 u_tagvd_way1(
    .clka  (clk                                                          ),
    .ena   (read_go | tag_we_way[1]        ),
    .wea   (tag_we_way[1]                  ),
    .addra (tag_we_way[1] ? write_index : index),
    .dina  (wtagvd_data                                                  ),
    .douta (rtagvd_way[1]                                                )
);

cache_ram u_line_way1(
    .clka  (clk                                                          ),
    .ena   (read_go | refill_we_way[1] | wr_way[1]                       ),
    .wea   (refill_we_way[1] | wr_way[1]                                 ),
    .addra ((refill_we_way[1] | wr_way[1]) ? write_index : index         ),
    .dina  (refill_we_way[1] ? refill_data : store_line                  ),
    .douta (rdata_way_line[1]                                            )
);

tagvd64 u_tagvd_way2(
    .clka  (clk                                                          ),
    .ena   (read_go | tag_we_way[2]        ),
    .wea   (tag_we_way[2]                  ),
    .addra (tag_we_way[2] ? write_index : index),
    .dina  (wtagvd_data                                                  ),
    .douta (rtagvd_way[2]                                                )
);

cache_ram u_line_way2(
    .clka  (clk                                                          ),
    .ena   (read_go | refill_we_way[2] | wr_way[2]                       ),
    .wea   (refill_we_way[2] | wr_way[2]                                 ),
    .addra ((refill_we_way[2] | wr_way[2]) ? write_index : index         ),
    .dina  (refill_we_way[2] ? refill_data : store_line                  ),
    .douta (rdata_way_line[2]                                            )
);

tagvd64 u_tagvd_way3(
    .clka  (clk                                                          ),
    .ena   (read_go | tag_we_way[3]        ),
    .wea   (tag_we_way[3]                  ),
    .addra (tag_we_way[3] ? write_index : index),
    .dina  (wtagvd_data                                                  ),
    .douta (rtagvd_way[3]                                                )
);

cache_ram u_line_way3(
    .clka  (clk                                                          ),
    .ena   (read_go | refill_we_way[3] | wr_way[3]                       ),
    .wea   (refill_we_way[3] | wr_way[3]                                 ),
    .addra ((refill_we_way[3] | wr_way[3]) ? write_index : index         ),
    .dina  (refill_we_way[3] ? refill_data : store_line                  ),
    .douta (rdata_way_line[3]                                            )
);

endmodule
