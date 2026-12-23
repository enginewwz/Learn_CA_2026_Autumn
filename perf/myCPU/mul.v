module mul(
    input  wire        clk,
    input  wire        allow,
    input  wire [31:0] src1,
    input  wire [31:0] src2,
    input  wire [ 6:0] md_op,
    output wire [31:0] result
);

// md_op bit positions, same encoding as the top
localparam MUL_W   = 0;
localparam MULH_W  = 1;
localparam MULH_WU = 2;

// 32x32 split into four 17x17 signed pieces.  Each piece maps to one
// DSP48E1 25x18 multiplier on Artix-7; the registered DSP outputs are the
// stage-1 boundary (ID -> MEM), and the cross/outer sum is combinational in
// MEM before the existing WB register.  Latency is unchanged from the old
// Booth/Wallace multiplier.
wire signed [16:0] al = {1'b0, src1[15:0]};
wire signed [16:0] bl = {1'b0, src2[15:0]};
wire               signed_op = md_op[MULH_W];
wire signed [16:0] ah = {signed_op & src1[31], src1[31:16]};
wire signed [16:0] bh = {signed_op & src2[31], src2[31:16]};
// mul.w wins over the high-word selects, matching the previous behavior even
// for the multi-hot md_op encodings covered by the differential testbench.
wire               hi_sel  = ~ md_op[MUL_W] & (md_op[MULH_W] | md_op[MULH_WU]);

(* use_dsp = "yes" *) reg signed [33:0] ll;
(* use_dsp = "yes" *) reg signed [33:0] lh;
(* use_dsp = "yes" *) reg signed [33:0] hl;
(* use_dsp = "yes" *) reg signed [33:0] hh;
reg hi_sel_m1;

always @(posedge clk) begin
    if (allow) begin
        ll      <= al * bl;
        lh      <= al * bh;
        hl      <= ah * bl;
        hh      <= ah * bh;
        hi_sel_m1 <= hi_sel;
    end
end

// The cross sum and outer terms are aligned as in a 16-bit split:
//   product = {hh, ll} + ({lh + hl} << 16)
// Only the bits that can affect bits 63:0 are retained.
wire signed [33:0] cross_sum = lh + hl;
wire        [63:0] outer_terms = {hh[31:0], ll[31:0]};
wire        [47:0] upper = outer_terms[63:16] + {{14{cross_sum[33]}}, cross_sum};
wire        [63:0] product = {upper, outer_terms[15:0]};

assign result = hi_sel_m1 ? product[63:32] : product[31:0];

endmodule
