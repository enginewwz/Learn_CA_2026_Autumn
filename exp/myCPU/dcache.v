// 4/8/16-way, 64 set, 64B line data cache (16/32/64 KB), single port.
//
// Same storage shape as the icache: one single port 64 x 512 line RAM and one
// single port 64 x 22 tag RAM per way.  Every lookup reads the whole 64B line
// of all ways; a store hit writes the whole line back with its 32bit word
// replaced (the mmu has already byte-merged the store data).
//
// read_write_conflict tells the mmu that a store hit wrote the array in the
// same cycle the next access's lookup would read it; the lookup is dropped and
// re-issued one cycle later.
module dcache #(
    parameter WAYS = 4
)(
    input  wire         clk,
    input  wire         reset,

    input  wire [11:0]  va,             // {index[11:6], word[5:2], byte[1:0]}
    input  wire [19:0]  pt,             // physical tag, valid in the response cycle

    // read
    input  wire         read_req,       // issue a lookup, result is valid one cycle later
    input  wire         read_use,       // this cycle consumes the previous lookup's result
    output wire         read_hit,
    output wire [31:0]  read_data,

    // miss / cacop view: the one line this access would evict / invalidate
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
localparam WAY_W  = $clog2(WAYS);
localparam AGE_W  = $clog2(WAYS);

wire [IDX_W-1:0]  index;
wire [IDX_W-1:0]  write_index;
wire [IDX_W-1:0]  last_index;
wire [   3:0]     write_word;

wire [WAYS-1:0]   hit_way;
wire [WAYS-1:0]   hit_sel;
reg  [WAY_W-1:0]  hit_idx;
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
reg  [WAY_W-1:0]  fill_way;
wire [WAY_W-1:0]  lru_way;

reg  [WAY_W-1:0]  lookup_sel_reg;
reg  [   19:0]    lookup_tag;
reg  [   11:0]    last_va;

wire              read_go;
reg  [LINE_W-1:0] store_line;

reg  [   31:0]    read_data_r;
integer           rw, hw, fw;

genvar g;

assign index       = va[11:6];
assign write_index = write_va[11:6];
assign write_word  = write_va[5:2];
assign last_index  = last_va[11:6];

generate
    for (g = 0; g < WAYS; g = g + 1) begin : g_word
        assign rdata_way_word[g] = rdata_way_line[g][last_va[5:2] * 32 +: 32];
    end
endgenerate

assign read_hit  = | hit_way;
assign hit_sel   = hit_way & (~ hit_way + 1'b1);

always @(*) begin
    read_data_r = 32'b0;
    for (rw = 0; rw < WAYS; rw = rw + 1)
        read_data_r = read_data_r | ({32{hit_sel[rw]}} & rdata_way_word[rw]);
end
assign read_data = read_data_r;

assign read_write_conflict = read_req & write_req;
assign read_go             = read_req & ~ read_write_conflict;

always @(*) begin
    hit_idx = {WAY_W{1'b0}};
    for (hw = 0; hw < WAYS; hw = hw + 1)
        if (hit_way[hw]) hit_idx = hw[WAY_W-1:0];
end

assign need_d_we = ~ rtagvd_d[hit_idx];

assign cacop_way = va[WAY_W-1:0];

assign cacop_tagvd_data  = 22'b0;
assign refill_tagvd_data = {pt, 1'b1, refill_dirty};
assign write_tagvd_data  = {rtagvd_tag[hit_idx], 2'b11};

assign wtagvd_data = refill_we ? refill_tagvd_data
                   : write_req ? write_tagvd_data
                   :             cacop_tagvd_data;

assign lookup_sel_wire = cacop_en ? (cacop_hit_mode ? hit_idx : cacop_way)
                                  : fill_way;

assign lookup_d = rtagvd_d[lookup_sel_wire];

always @(*) begin
    fill_way = lru_way;
    for (fw = WAYS-1; fw >= 0; fw = fw - 1)
        if (! rtagvd_v[fw]) fill_way = fw[WAY_W-1:0];
end

always @(posedge clk) begin
    if (reset)        lookup_sel_reg <= {WAY_W{1'b0}};
    else if (read_use) lookup_sel_reg <= lookup_sel_wire;
end

always @(posedge clk) begin
    if (lookup) lookup_tag <= rtagvd_tag[lookup_sel_wire];
end

assign lookup_pa   = {lookup_tag, last_index, 6'b0};
assign lookup_line = rdata_way_line[lookup_sel_reg];

always @(posedge clk) begin
    if (read_go) last_va <= va;
end

always @(*) begin
    store_line = rdata_way_line[hit_idx];
    store_line[{write_word, 5'b0} +: 32] = write_data;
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

        tagvd64 u_tagvd(
            .clka  (clk                                                          ),
            .ena   (read_go | tag_we_way[g]                                      ),
            .wea   (tag_we_way[g]                                                ),
            .addra (tag_we_way[g] ? write_index : index                           ),
            .dina  (wtagvd_data                                                  ),
            .douta (rtagvd_way[g]                                                )
        );

        cache_ram u_line(
            .clka  (clk                                                          ),
            .ena   (read_go | refill_we_way[g] | wr_way[g]                       ),
            .wea   (refill_we_way[g] | wr_way[g]                                 ),
            .addra ((refill_we_way[g] | wr_way[g]) ? write_index : index         ),
            .dina  (refill_we_way[g] ? refill_data : store_line                  ),
            .douta (rdata_way_line[g]                                            )
        );
    end
endgenerate

endmodule
