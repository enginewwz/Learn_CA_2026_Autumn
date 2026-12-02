// slot 0 ALU: computes the result and the load-store address.  The add / sub
// are split into a 12bit and a 20bit adder so the low half (the dcache index /
// offset of the address, used one cycle early) is ready before the carry into
// the high half.
module alu_slot0(
  input  wire [11:0] alu_op,
  input  wire [31:0] src1,
  input  wire [31:0] src2,
  output wire [31:0] alu_result,
  // the low 12 bits alone, out of a 12bit adder: the slot-0 address is needed
  // one cycle early for the dcache index, and it must not wait for the 20bit
  // half (the carry into it) nor for the 32bit result mux
  output wire [11:0] alu_result_lo
);

// control code decomposition: one bit per operation
wire op_add;   //add operation
wire op_sub;   //sub operation
wire op_slt;   //signed compared and set less than
wire op_sltu;  //unsigned compared and set less than
wire op_and;   //bitwise and
wire op_nor;   //bitwise nor
wire op_or;    //bitwise or
wire op_xor;   //bitwise xor
wire op_sll;   //logic left shift
wire op_srl;   //logic right shift
wire op_sra;   //arithmetic right shift
wire op_lui;   //Load Upper Immediate

assign op_add  = alu_op[ 0];
assign op_sub  = alu_op[ 1];
assign op_slt  = alu_op[ 2];
assign op_sltu = alu_op[ 3];
assign op_and  = alu_op[ 4];
assign op_nor  = alu_op[ 5];
assign op_or   = alu_op[ 6];
assign op_xor  = alu_op[ 7];
assign op_sll  = alu_op[ 8];
assign op_srl  = alu_op[ 9];
assign op_sra  = alu_op[10];
assign op_lui  = alu_op[11];

wire [31:0] and_result;
wire [31:0] nor_result;
wire [31:0] or_result;
wire [31:0] xor_result;
wire [31:0] lui_result;
wire [31:0] sll_result;
wire [63:0] sr64_result;   //only [31:0] is used below
wire [31:0] sr_result;

assign and_result = src1 & src2;
assign or_result  = src1 | src2;
assign nor_result = ~or_result;
assign xor_result = src1 ^ src2;
assign lui_result = src2;

// SLL result
assign sll_result = src1 << src2[4:0];

// SRL, SRA result
assign sr64_result = {{32{op_sra & src1[31]}}, src1[31:0]} >> src2[4:0];
assign sr_result   = sr64_result[31:0];

// alu_op is one-hot by construction, so each candidate is simply masked by its
// own op bit and OR-ed; no mutual-exclusion guard is needed.
wire [31:0] early_result;

assign early_result = ({32{op_and         }} & and_result)
                    | ({32{op_nor         }} & nor_result)
                    | ({32{op_or          }} & or_result)
                    | ({32{op_xor         }} & xor_result)
                    | ({32{op_lui         }} & lui_result)
                    | ({32{op_sll         }} & sll_result)
                    | ({32{op_srl | op_sra}} & sr_result);

// add / sub / compare: split into a low 12bit and a high 20bit adder so the
// low half (the cache index / offset of a load-store address) is ready early;
// the high half only has to wait for the low carry, and that carry is what the
// next cycle's tag compare needs anyway.
//    sum_add         = a + b
//    {ltu32,sum_sub} = {1'b0,a} - {1'b0,b}      (bit 32 = borrow = a <u b)
wire [12:0] add_lo, sub_lo;     // [12] = carry / borrow out of the low half
wire [20:0] add_hi, sub_hi;     // [20] = carry / borrow out of bit 31
wire [31:0] sum_add;
wire [31:0] sum_sub;
wire        ltu32;      //a <u b, = the borrow out of a - b

assign add_lo = {1'b0, src1[11:0]} + {1'b0, src2[11:0]};
assign add_hi = {1'b0, src1[31:12]} + {1'b0, src2[31:12]} + {20'b0, add_lo[12]};
assign sub_lo = {1'b0, src1[11:0]} - {1'b0, src2[11:0]};
assign sub_hi = {1'b0, src1[31:12]} - {1'b0, src2[31:12]} - {20'b0, sub_lo[12]};

assign sum_add = {add_hi[19:0], add_lo[11:0]};
assign sum_sub = {sub_hi[19:0], sub_lo[11:0]};
assign ltu32   = sub_hi[20];

wire cmp_bit;

assign cmp_bit = (op_slt  & ((src1[31] & ~src2[31])
                          | ((src1[31] ~^ src2[31]) & ltu32)))
               | (op_sltu & ltu32);

// one-hot op: add/sub/compare/logic each drive their own masked candidate
assign alu_result = ({32{op_add}} & sum_add)
                  | ({32{op_sub}} & sum_sub)
                  | {31'b0, cmp_bit}
                  | early_result;

// the same value, but only the 12 low bits of each candidate: no 20bit adder
// and no 32bit mux on this path
assign alu_result_lo = ({12{op_add}} & add_lo[11:0])
                     | ({12{op_sub}} & sub_lo[11:0])
                     | {11'b0, cmp_bit}
                     | early_result[11:0];

endmodule
