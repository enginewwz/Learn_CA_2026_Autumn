module id_alu_mul_decoder(
    input  wire [31:0] inst,
    input  wire        pred_taken,   // the branch predictor marked it taken
    output wire        legal,        // alu / mul / branch: slot 1 may issue it
    output wire        is_mem,       // load / store: a swap-pair candidate
    output wire        is_load,
    output wire        is_store,
    output wire [ 2:0] mem_size,     // one-hot access size, same encoding as slot 0
    output wire        mem_zext,

    // branch class: slot 1 can resolve a branch of its own (the top decides
    // whether it is allowed to, see slot1_br_ok there)
    output wire        is_br,
    output wire [ 6:0] br_op,        // same one-hot layout as the top's slot 0
    output wire        br_base_is_rj,// jirl: base = rj, otherwise base = pc
    output wire [31:0] br_offs,

    output wire [11:0] alu_op,
    output wire [ 6:0] md_op,        // only the MUL_* bits are ever set

    output wire [ 4:0] dest,
    output wire [ 4:0] rf_raddr1,
    output wire [ 4:0] rf_raddr2,
    output wire        src1_used,
    output wire        src2_used,
    output wire        src1_is_pc,
    output wire        src2_is_imm,
    output wire [31:0] imm,
    output wire        gr_we,        // b / bcc write nothing, alu / mul / link do
    output wire        is_call,      // bl, or jirl with a non-zero rd
    output wire        is_ret        // jirl rd=0, rj=1, offs=0
);

// md_op bit positions (same as the top / mul)
localparam MUL_W    = 0;
localparam MULH_W   = 1;
localparam MULH_WU  = 2;
localparam SIZE_BYTE = 0;
localparam SIZE_HALF = 1;
localparam SIZE_WORD = 2;

wire [ 5:0] op_31_26;
wire [ 3:0] op_25_22;
wire [ 1:0] op_21_20;
wire [ 4:0] op_19_15;

wire [63:0] op_31_26_d;
wire [15:0] op_25_22_d;
wire [ 3:0] op_21_20_d;
wire [31:0] op_19_15_d;

assign op_31_26 = inst[31:26];
assign op_25_22 = inst[25:22];
assign op_21_20 = inst[21:20];
assign op_19_15 = inst[19:15];

decoder_6_64 u_dec0(.in(op_31_26), .out(op_31_26_d));
decoder_4_16 u_dec1(.in(op_25_22), .out(op_25_22_d));
decoder_2_4  u_dec2(.in(op_21_20), .out(op_21_20_d));
decoder_5_32 u_dec3(.in(op_19_15), .out(op_19_15_d));

// ---------------------------------------------------------------- ALU group
wire inst_add_w, inst_sub_w, inst_slt, inst_sltu, inst_nor, inst_and, inst_or, inst_xor;
wire inst_slli_w, inst_srli_w, inst_srai_w, inst_addi_w;
wire inst_slti, inst_sltui, inst_andi, inst_ori, inst_xori;
wire inst_sll_w, inst_srl_w, inst_sra_w, inst_lu12i_w, inst_pcaddu12i;

assign inst_add_w  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h00];
assign inst_sub_w  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h02];
assign inst_slt    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h04];
assign inst_sltu   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h05];
assign inst_nor    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h08];
assign inst_and    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h09];
assign inst_or     = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0a];
assign inst_xor    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0b];
assign inst_sll_w  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0e];
assign inst_srl_w  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0f];
assign inst_sra_w  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h10];

assign inst_slli_w = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h01];
assign inst_srli_w = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h09];
assign inst_srai_w = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h11];

assign inst_addi_w = op_31_26_d[6'h00] & op_25_22_d[4'ha];
assign inst_slti   = op_31_26_d[6'h00] & op_25_22_d[4'h8];
assign inst_sltui  = op_31_26_d[6'h00] & op_25_22_d[4'h9];
assign inst_andi   = op_31_26_d[6'h00] & op_25_22_d[4'hd];
assign inst_ori    = op_31_26_d[6'h00] & op_25_22_d[4'he];
assign inst_xori   = op_31_26_d[6'h00] & op_25_22_d[4'hf];

assign inst_lu12i_w   = op_31_26_d[6'h05] & ~ inst[25];
assign inst_pcaddu12i = op_31_26_d[6'h07];

// ---------------------------------------------------------------- MEM group
// Same opcode map as slot 0.  A load/store in slot 1 is only issued when the
// pair is steered through the swap path in the top.
wire inst_ld_w, inst_ld_h, inst_ld_b, inst_ld_bu, inst_ld_hu;
wire inst_st_w, inst_st_h, inst_st_b;

assign inst_ld_w  = op_31_26_d[6'h0a] & op_25_22_d[4'h2];
assign inst_ld_h  = op_31_26_d[6'h0a] & op_25_22_d[4'h1];
assign inst_ld_b  = op_31_26_d[6'h0a] & op_25_22_d[4'h0];
assign inst_ld_bu = op_31_26_d[6'h0a] & op_25_22_d[4'h8];
assign inst_ld_hu = op_31_26_d[6'h0a] & op_25_22_d[4'h9];
assign inst_st_w  = op_31_26_d[6'h0a] & op_25_22_d[4'h6];
assign inst_st_h  = op_31_26_d[6'h0a] & op_25_22_d[4'h5];
assign inst_st_b  = op_31_26_d[6'h0a] & op_25_22_d[4'h4];

assign is_load  = inst_ld_w | inst_ld_h | inst_ld_b | inst_ld_bu | inst_ld_hu;
assign is_store = inst_st_w | inst_st_h | inst_st_b;
assign is_mem   = is_load | is_store;
assign mem_size[SIZE_BYTE] = inst_ld_b | inst_ld_bu | inst_st_b;
assign mem_size[SIZE_HALF] = inst_ld_h | inst_ld_hu | inst_st_h;
assign mem_size[SIZE_WORD] = inst_ld_w | inst_st_w;
assign mem_zext = inst_ld_bu | inst_ld_hu;

// ---------------------------------------------------------------- MUL group
wire inst_mul_w, inst_mulh_w, inst_mulh_wu;

assign inst_mul_w   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h18];
assign inst_mulh_w  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h19];
assign inst_mulh_wu = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h1a];

// ---------------------------------------------------------------- branch class
wire inst_jirl, inst_b, inst_bl, inst_beq, inst_bne, inst_blt, inst_bge, inst_bltu, inst_bgeu;

assign inst_jirl = op_31_26_d[6'h13];
assign inst_b    = op_31_26_d[6'h14];
assign inst_bl   = op_31_26_d[6'h15];
assign inst_beq  = op_31_26_d[6'h16];
assign inst_bne  = op_31_26_d[6'h17];
assign inst_blt  = op_31_26_d[6'h18];
assign inst_bge  = op_31_26_d[6'h19];
assign inst_bltu = op_31_26_d[6'h1a];
assign inst_bgeu = op_31_26_d[6'h1b];

wire bcc;        // any conditional branch: compares rj / rd

assign bcc = inst_beq | inst_bne | inst_blt | inst_bge | inst_bltu | inst_bgeu;

assign is_br = inst_jirl | inst_b | inst_bl | bcc;
assign br_op = {inst_jirl | inst_b | inst_bl, inst_bgeu, inst_bltu, inst_bge,
                inst_blt, inst_bne, inst_beq};
assign br_base_is_rj = inst_jirl;

// LoongArch branch immediates are *not* contiguous in the word:
//   b / bl     : offs[15:0] = inst[25:10], offs[25:16] = inst[9:0]
//   bcc / jirl : offs[15:0] = inst[25:10], inst[9:5] = rj, inst[4:0] = rd
// (same fields the slot-0 path uses in the top, sv i16 / i26 there).  Taking
// inst[25:0] / inst[15:0] instead folds rj / rd into the offset: a `jirl r0,r1,0`
// (0x4c000020) then gets offs = 0x20 << 2 and jumps 0x80 too far.
wire [25:0] i26;
wire [15:0] i16;
assign i26 = {inst[9:0], inst[25:10]};
assign i16 = inst[25:10];

assign is_call = inst_bl   | (inst_jirl & (inst[4:0] != 5'd0));
assign is_ret  = inst_jirl & (inst[ 4:0] == 5'd0)
                            & (inst[ 9:5] == 5'd1)
                            & (i16        == 16'd0);
assign br_offs = (inst_b | inst_bl) ? {{ 4{i26[25]}}, i26[25:0], 2'b0}
                                    : {{14{i16[15]}}, i16[15:0], 2'b0};

// ---------------------------------------------------------------- outputs
wire alu_rr;     // R-type ALU: both sources are registers

assign alu_rr = inst_add_w | inst_sub_w | inst_slt | inst_sltu | inst_nor | inst_and
              | inst_or | inst_xor | inst_sll_w | inst_srl_w | inst_sra_w;

assign legal = ((alu_rr
             | inst_slli_w | inst_srli_w | inst_srai_w | inst_addi_w
             | inst_slti | inst_sltui | inst_andi | inst_ori | inst_xori
             | inst_lu12i_w | inst_pcaddu12i
             | inst_mul_w | inst_mulh_w | inst_mulh_wu) & ~ pred_taken)
             | is_br | (is_mem & ~ pred_taken);

// slot 1 can also be a branch now; a stale "predicted taken" mark only keeps
// the alu / mul classes out (their prediction would be meaningless)

assign alu_op[ 0] = inst_add_w | inst_addi_w | inst_pcaddu12i | inst_bl | inst_jirl
                  | is_mem;
assign alu_op[ 1] = inst_sub_w;
assign alu_op[ 2] = inst_slt | inst_slti;
assign alu_op[ 3] = inst_sltu | inst_sltui;
assign alu_op[ 4] = inst_and | inst_andi;
assign alu_op[ 5] = inst_nor;
assign alu_op[ 6] = inst_or | inst_ori;
assign alu_op[ 7] = inst_xor | inst_xori;
assign alu_op[ 8] = inst_slli_w | inst_sll_w;
assign alu_op[ 9] = inst_srli_w | inst_srl_w;
assign alu_op[10] = inst_srai_w | inst_sra_w;
assign alu_op[11] = inst_lu12i_w;

assign md_op[MUL_W]   = inst_mul_w;
assign md_op[MULH_W]  = inst_mulh_w;
assign md_op[MULH_WU] = inst_mulh_wu;
assign md_op[6:3]     = 4'b0;

// bl has no rd field: bits [4:0] are part of its i26 offset, and the link goes
// to r1 implicitly (slot 0 does the same in the top)
assign dest      = inst_bl ? 5'd1 : inst[4:0];
assign rf_raddr1 = inst[9:5];
// a bcc compares rj against rd, and rd is the *5 bit low* field (inst[4:0]),
// not rk (inst[14:10]: that is the alu / mul second source)
// A store's data is also in the low rd field, like bcc's second compare.
assign rf_raddr2 = (bcc | is_store) ? inst[4:0] : inst[14:10];

// lu12i takes only the immediate, pcaddu12i only pc + immediate.
// A link branch computes rd = pc + 4 out of the alu; its compare operands (rj
// for jirl, rj + rd for a bcc) still have to be forwarded, which is what
// src1_used / src2_used express (they drive the operand-pending stall).
// Memory: rj is always the base; a store's data is used as source 2 and the
// address offset is still an immediate (the top forwards the store data
// separately, just like slot 0).
assign src1_used    = is_mem ? 1'b1
                            : is_br ? (bcc | inst_jirl)
                            : legal & ~ (inst_lu12i_w | inst_pcaddu12i);
assign src2_used    = is_mem ? is_store
                            : is_br ? bcc
                            : alu_rr | inst_mul_w | inst_mulh_w | inst_mulh_wu;
assign src1_is_pc   = is_mem ? 1'b0 : (inst_pcaddu12i | inst_bl | inst_jirl);
assign src2_is_imm  = is_mem ? 1'b1
                            : is_br ? (inst_bl | inst_jirl) : legal & ~ src2_used;

wire [11:0] i12;
wire [19:0] i20;
wire        need_ui12;
wire        need_si20;

assign i12 = inst[21:10];
assign i20 = inst[24: 5];
assign need_ui12 = inst_andi | inst_ori | inst_xori;
assign need_si20 = inst_lu12i_w | inst_pcaddu12i;

assign imm = (inst_bl | inst_jirl) ? 32'd4         :   // link: pc + 4
             need_si20 ? {i20[19:0], 12'b0}        :
             need_ui12 ? {20'b0, i12[11:0]}        :
                         {{20{i12[11]}}, i12[11:0]};

// b / bcc write no register; a store writes no register either
assign gr_we = is_mem ? is_load : (~ is_br | inst_bl | inst_jirl);

endmodule
