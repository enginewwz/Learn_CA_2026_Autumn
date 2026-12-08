// 4-way / 64 set / 64B line instruction cache (16 KB).
//
// VIPT: the index is va[11:6], which is inside the 4 KB page, so the index can
// be sent one cycle before the TLB has produced the physical tag.  The tag
// compare uses the 4 KB page number (pa[31:12]).
//
// Each way is one single port 64 x 512 line RAM plus one single port 64 x 22
// tag RAM; the line is written as a whole on a refill, which is exactly the
// icache shape the dcache uses too (no 32bit banks).
module icache(
    input  wire         clk,
    input  wire         reset,

    input  wire [11:0]  va,     // {index[11:6], word[5:2], byte[1:0]}
    input  wire [19:0]  pt,     // 4 KB page number; expand for larger pages

    // read
    input  wire         read_req,   // issue a lookup, data is valid one cycle later
    input  wire         read_use,   // this cycle consumes the previous lookup's result
    output wire         read_hit,
    output wire [31:0]  read_data_0,    // word at last_va[5:2]       (fetched pc)
    output wire [31:0]  read_data_1,    // word at last_va[5:2] + 1   (pc + 4 of a pair)

    // cacop
    input  wire         cacop_lookup,   // issue the tag read of the cacop (phase 1)
    input  wire         cacop_en,
    input  wire         cacop_hit_mode,      // 1 = hit invalidate, 0 = direct index

    // refill
    input  wire         refill_we,
    input  wire [511:0] refill_data
);

// geometry
localparam LINE_W = 512;        // 64 B line
localparam IDX_W  = 6;          // 64 sets
localparam WORD_W = 4;          // 16 words per line
localparam WAYS   = 4;          // 4 ways
localparam WAY_W  = 2;

wire [IDX_W-1:0]  index;
wire [IDX_W-1:0]  last_index;
wire [WAYS-1:0]   hit_way;
wire [WAY_W-1:0]  hit_idx;
wire              en;
wire [WAYS-1:0]   tag_we_way;
wire [WAYS-1:0]   cacop_we_way;
wire [WAYS-1:0]   refill_we_way;

wire [LINE_W-1:0] rdata_way_line [0:WAYS-1];
wire [   21:0]    rtagvd_way     [0:WAYS-1];
wire [   19:0]    rtagvd_tag     [0:WAYS-1];
wire [WAYS-1:0]   rtagvd_v;
wire              rtagvd_d_unused [0:WAYS-1];

wire [   21:0]    cacop_tagvd_data;
wire [   21:0]    refill_tagvd_data;
wire [   21:0]    wtagvd_data;

wire [WAY_W-1:0]  cacop_way;
wire [WAY_W-1:0]  lru_way;
wire [WAY_W-1:0]  fill_way;         // victim for the miss being answered
reg  [WAY_W-1:0]  refill_way_r;     // ... held until the refill write

reg  [   11:0]    last_va;

// word select inside the line: the fetched instruction, and the second one of a
// pair (wraps to 0 at the line end; the caller gates that case out)
wire [WORD_W-1:0] rword_offset_0;
wire [WORD_W-1:0] rword_offset_1;
wire [31:0]       rdata_way_word_0 [0:WAYS-1];
wire [31:0]       rdata_way_word_1 [0:WAYS-1];

genvar g;

assign en = read_req | cacop_lookup | cacop_en | refill_we;

assign index      = va[11:6];
assign last_index = last_va[11:6];

assign rword_offset_0 = last_va[5:2];
assign rword_offset_1 = last_va[5:2] + 1'b1;    // will wrap around

assign read_hit  = | hit_way;

// hit_way is one-hot by construction: a line lives in exactly one way, and a
// refill only runs on a miss (so it cannot write a tag another way already
// holds), while a cacop only invalidates.  hit_sel makes that explicit for the
// mask-and-or read mux: it keeps the lowest matched way, so the result is
// identical to the old priority-mux even if a duplicate tag ever appeared.
wire [WAYS-1:0] hit_sel = hit_way & (~ hit_way + 4'd1);
assign read_data_0 = ({32{hit_sel[0]}} & rdata_way_word_0[0])
                   | ({32{hit_sel[1]}} & rdata_way_word_0[1])
                   | ({32{hit_sel[2]}} & rdata_way_word_0[2])
                   | ({32{hit_sel[3]}} & rdata_way_word_0[3]);
assign read_data_1 = ({32{hit_sel[0]}} & rdata_way_word_1[0])
                   | ({32{hit_sel[1]}} & rdata_way_word_1[1])
                   | ({32{hit_sel[2]}} & rdata_way_word_1[2])
                   | ({32{hit_sel[3]}} & rdata_way_word_1[3]);

// direct index addressing (LoongArch CACOP store-tag / index invalidate):
//   way   = VA[Way-1:0]                    = VA[1:0]
//   index = VA[Index+Offset-1:Offset]      = VA[11:6]
// hit invalidate instead picks the way whose tag matches
assign cacop_way = va[1:0];

assign cacop_tagvd_data  = 22'b0;            // invalidate: clear tag/v/d
assign refill_tagvd_data = {pt, 2'b10};      // {tag, v=1, d=0}

assign wtagvd_data = refill_we ? refill_tagvd_data : cacop_tagvd_data;

// The victim is the lowest invalid way, else the LRU way.  `fill_way` is
// evaluated in the response cycle (the tags of the looked-up set are on the
// RAM outputs there) and held in refill_way_r until the refill write, so a
// later tag read cannot change which way the refill targets.
assign fill_way = ~ rtagvd_v[0] ? 2'd0 :
                  ~ rtagvd_v[1] ? 2'd1 :
                  ~ rtagvd_v[2] ? 2'd2 :
                  ~ rtagvd_v[3] ? 2'd3 : lru_way;

assign hit_idx = hit_way[0] ? 2'd0 :
                 hit_way[1] ? 2'd1 :
                 hit_way[2] ? 2'd2 : 2'd3;

always @(posedge clk) begin
    if (read_req) last_va <= va;
end

always @(posedge clk) begin
    if (reset)                       refill_way_r <= 2'b0;
    else if (read_use & ~ read_hit)  refill_way_r <= fill_way;
end

cache_lru4 #(.SETS(1 << IDX_W), .IDX_W(IDX_W)) u_lru(
    .clk      (clk                       ),
    .hit_upd  (read_use & read_hit       ),
    .hit_way  (hit_idx                   ),
    .fill_upd (refill_we                 ),
    .fill_way (refill_way_r              ),
    .index    (last_index                ),
    .lru_way  (lru_way                   )
);

generate
    for (g = 0; g < WAYS; g = g + 1) begin : g_way
        assign rdata_way_word_0[g] = rdata_way_line[g][rword_offset_0 * 32 +: 32];
        assign rdata_way_word_1[g] = rdata_way_line[g][rword_offset_1 * 32 +: 32];

        assign {rtagvd_tag[g], rtagvd_v[g], rtagvd_d_unused[g]} = rtagvd_way[g];

        assign hit_way[g] = (rtagvd_tag[g] == pt) & rtagvd_v[g];

        assign cacop_we_way [g] = cacop_en & (cacop_hit_mode ? hit_way[g]
                                                             : (cacop_way == g));
        assign refill_we_way[g] = refill_we & (refill_way_r == g);

        assign tag_we_way[g] = cacop_we_way[g] | refill_we_way[g];
    end
endgenerate

// tagvd64 / cache_ram are single port: one address, read or write, latency 1.
tagvd64 u_tagvd_way0(
    .clka  (clk                 ),
    .ena   (en                  ),
    .wea   (tag_we_way[0]       ),
    .addra (index               ),
    .dina  (wtagvd_data         ),
    .douta (rtagvd_way[0]       )
);

cache_ram u_line_way0(
    .clka  (clk                 ),
    .ena   (en                  ),
    .wea   (refill_we_way[0]    ),
    .addra (index               ),
    .dina  (refill_data         ),
    .douta (rdata_way_line[0]   )
);

tagvd64 u_tagvd_way1(
    .clka  (clk                 ),
    .ena   (en                  ),
    .wea   (tag_we_way[1]       ),
    .addra (index               ),
    .dina  (wtagvd_data         ),
    .douta (rtagvd_way[1]       )
);

cache_ram u_line_way1(
    .clka  (clk                 ),
    .ena   (en                  ),
    .wea   (refill_we_way[1]    ),
    .addra (index               ),
    .dina  (refill_data         ),
    .douta (rdata_way_line[1]   )
);

tagvd64 u_tagvd_way2(
    .clka  (clk                 ),
    .ena   (en                  ),
    .wea   (tag_we_way[2]       ),
    .addra (index               ),
    .dina  (wtagvd_data         ),
    .douta (rtagvd_way[2]       )
);

cache_ram u_line_way2(
    .clka  (clk                 ),
    .ena   (en                  ),
    .wea   (refill_we_way[2]    ),
    .addra (index               ),
    .dina  (refill_data         ),
    .douta (rdata_way_line[2]   )
);

tagvd64 u_tagvd_way3(
    .clka  (clk                 ),
    .ena   (en                  ),
    .wea   (tag_we_way[3]       ),
    .addra (index               ),
    .dina  (wtagvd_data         ),
    .douta (rtagvd_way[3]       )
);

cache_ram u_line_way3(
    .clka  (clk                 ),
    .ena   (en                  ),
    .wea   (refill_we_way[3]    ),
    .addra (index               ),
    .dina  (refill_data         ),
    .douta (rdata_way_line[3]   )
);

endmodule
