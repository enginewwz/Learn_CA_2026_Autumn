// 4/8/16-way, 64 set, 64B line instruction cache (16/32/64 KB).
//
// VIPT: the index is va[11:6], which is inside the 4 KB page, so the index can
// be sent one cycle before the TLB has produced the physical tag.  The tag
// compare uses the 4 KB page number (pa[31:12]).
//
// Each way is one single port 64 x 512 line RAM plus one single port 64 x 22
// tag RAM; the line is written as a whole on a refill.
module icache #(
    parameter WAYS = 4
)(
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
localparam WAY_W  = $clog2(WAYS);
localparam AGE_W  = $clog2(WAYS);

wire [IDX_W-1:0]  index;
wire [IDX_W-1:0]  last_index;
wire [WAYS-1:0]   hit_way;
wire [WAYS-1:0]   hit_sel;
reg  [WAY_W-1:0]  hit_idx;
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
reg  [WAY_W-1:0]  fill_way;         // victim for the miss being answered
reg  [WAY_W-1:0]  refill_way_r;     // ... held until the refill write

reg  [   11:0]    last_va;

// word select inside the line
wire [WORD_W-1:0] rword_offset_0;
wire [WORD_W-1:0] rword_offset_1;
wire [31:0]       rdata_way_word_0 [0:WAYS-1];
wire [31:0]       rdata_way_word_1 [0:WAYS-1];

reg  [31:0]       read_data_0_r, read_data_1_r;
integer           rw, hw, fw;

genvar g;

assign en = read_req | cacop_lookup | cacop_en | refill_we;

assign index      = va[11:6];
assign last_index = last_va[11:6];

assign rword_offset_0 = last_va[5:2];
assign rword_offset_1 = last_va[5:2] + 1'b1;    // will wrap around

assign read_hit  = | hit_way;

// hit_way is one-hot by construction (a tag lives in one way); hit_sel makes
// it explicit for the mask-and-or read mux and keeps the lowest matched way.
assign hit_sel = hit_way & (~ hit_way + 1'b1);

always @(*) begin
    read_data_0_r = 32'b0;
    read_data_1_r = 32'b0;
    for (rw = 0; rw < WAYS; rw = rw + 1) begin
        read_data_0_r = read_data_0_r | ({32{hit_sel[rw]}} & rdata_way_word_0[rw]);
        read_data_1_r = read_data_1_r | ({32{hit_sel[rw]}} & rdata_way_word_1[rw]);
    end
end
assign read_data_0 = read_data_0_r;
assign read_data_1 = read_data_1_r;

// direct index addressing (LoongArch CACOP store-tag / index invalidate):
//   way   = VA[Way-1:0]
//   index = VA[Index+Offset-1:Offset] = VA[11:6]
assign cacop_way = va[WAY_W-1:0];

assign cacop_tagvd_data  = 22'b0;            // invalidate: clear tag/v/d
assign refill_tagvd_data = {pt, 2'b10};      // {tag, v=1, d=0}

assign wtagvd_data = refill_we ? refill_tagvd_data : cacop_tagvd_data;

always @(*) begin
    hit_idx = {WAY_W{1'b0}};
    for (hw = 0; hw < WAYS; hw = hw + 1)
        if (hit_way[hw]) hit_idx = hw[WAY_W-1:0];
end

// victim: lowest invalid way, else the LRU way
always @(*) begin
    fill_way = lru_way;
    for (fw = WAYS-1; fw >= 0; fw = fw - 1)
        if (! rtagvd_v[fw]) fill_way = fw[WAY_W-1:0];
end

always @(posedge clk) begin
    if (read_req) last_va <= va;
end

always @(posedge clk) begin
    if (reset)                       refill_way_r <= {WAY_W{1'b0}};
    else if (read_use & ~ read_hit)  refill_way_r <= fill_way;
end

cache_lru #(
    .SETS  (1 << IDX_W),
    .IDX_W (IDX_W     ),
    .WAYS  (WAYS      ),
    .WAY_W (WAY_W     ),
    .AGE_W (AGE_W     )
) u_lru(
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

        tagvd64 u_tagvd(
            .clka  (clk                 ),
            .ena   (en                  ),
            .wea   (tag_we_way[g]       ),
            .addra (index               ),
            .dina  (wtagvd_data         ),
            .douta (rtagvd_way[g]       )
        );

        cache_ram u_line(
            .clka  (clk                 ),
            .ena   (en                  ),
            .wea   (refill_we_way[g]    ),
            .addra (index               ),
            .dina  (refill_data         ),
            .douta (rdata_way_line[g]   )
        );
    end
endgenerate

endmodule
