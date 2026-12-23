// Full dual-slot decoder.  This is the complete slot-0 decode that used to be
// inlined in mycpu_top, packaged as a module so both ID queue slots can share
// it.  It produces the static control bundle; the operand data (RF read and
// forwarding) is attached one stage later, in IS.
module decode_full(
    input  wire [31:0] inst,

    output wire [11:0] alu_op,
    output wire [ 6:0] md_op,
    output wire        src1_used,
    output wire        src2_used,
    output wire        src1_is_pc,
    output wire        src2_is_imm,
    output wire        csr_mask_ones,
    output wire [31:0] imm,
    output wire [ 4:0] rf_raddr1,
    output wire [ 4:0] rf_raddr2,
    output wire        gr_we,
    output wire [ 4:0] dest,

    output wire        res_from_mem,
    output wire        mem_we,
    output wire        mem_en,
    output wire        mem_zext,
    output wire [ 2:0] mem_size,
    output wire [13:0] csr_num,
    output wire [ 9:0] csr_ctl,        // static bits only (CSR_EXCP = 0)
    output wire [ 4:0] tlb_op,
    output wire [ 4:0] invtlb_op,
    output wire        cacop,
    output wire [ 4:0] cacop_code,
    output wire [12:0] excp_decode,

    output wire        br_is,
    output wire        br_cond,
    output wire        br_base_is_rj,
    output wire        br_call,
    output wire        br_ret,
    output wire [ 6:0] br_op,
    output wire [31:0] br_offs,

    output wire        alu_only,       // ALU-only slot 0, safe to inject
    output wire        slot1_legal,    // ALU / mul / branch: slot 1 may issue it
    output wire        alu_mul         // pred_taken gates these out of slot 1
);

localparam MUL_W = 0;
localparam MULH_W = 1;
localparam MULH_WU = 2;
localparam DIV_W = 3;
localparam MOD_W = 4;
localparam DIV_WU = 5;
localparam MOD_WU = 6;

localparam SIZE_BYTE = 0;
localparam SIZE_HALF = 1;
localparam SIZE_WORD = 2;

localparam CSR_RD = 0;
localparam CSR_WE = 1;
localparam CSR_ERTN = 2;
localparam CSR_EXCP = 3;
localparam CSR_RDCNTVL = 4;
localparam CSR_RDCNTVH = 5;
localparam CSR_RDCNTID = 6;
localparam CSR_WB = 7;
localparam CSR_PRIV = 8;
localparam CSR_SER = 9;

localparam EXCP_SYS = 0;
localparam EXCP_BRK = 1;
localparam EXCP_INE = 2;

wire [ 5:0] op_31_26;
wire [ 3:0] op_25_22;
wire [ 1:0] op_21_20;
wire [ 4:0] op_19_15;
wire [ 4:0] rd, rj, rk;
wire [11:0] i12;
wire [19:0] i20;
wire [15:0] i16;
wire [25:0] i26;

wire [63:0] op_31_26_d;
wire [15:0] op_25_22_d;
wire [ 3:0] op_21_20_d;
wire [31:0] op_19_15_d;

decoder_6_64 u_dec0(.in(op_31_26 ), .out(op_31_26_d ));
decoder_4_16 u_dec1(.in(op_25_22 ), .out(op_25_22_d ));
decoder_2_4  u_dec2(.in(op_21_20 ), .out(op_21_20_d ));
decoder_5_32 u_dec3(.in(op_19_15 ), .out(op_19_15_d ));

wire inst_add_w, inst_sub_w, inst_slt, inst_sltu, inst_nor, inst_and, inst_or, inst_xor;
wire inst_slli_w, inst_srli_w, inst_srai_w, inst_addi_w, inst_ld_w, inst_st_w;
wire inst_jirl, inst_b, inst_bl, inst_beq, inst_bne, inst_lu12i_w;
wire inst_slti, inst_sltui, inst_andi, inst_ori, inst_xori;
wire inst_sll_w, inst_srl_w, inst_sra_w, inst_pcaddu12i;
wire inst_mul_w, inst_mulh_w, inst_mulh_wu, inst_div_w, inst_div_wu, inst_mod_w, inst_mod_wu;
wire inst_blt, inst_bge, inst_bltu, inst_bgeu;
wire inst_ld_b, inst_ld_h, inst_ld_bu, inst_ld_hu, inst_st_b, inst_st_h;
wire inst_csr_any, inst_csrrd, inst_csrwr, inst_csrxchg, inst_ertn;
wire inst_syscall, inst_break, inst_idle;
wire inst_rdcntvl_w, inst_rdcntvh_w, inst_rdcntid, inst_ine;
wire inst_tlbsrch, inst_tlbrd, inst_tlbwr, inst_tlbfill, inst_invtlb, inst_tlb_any;
wire inst_cacop;
wire need_ui12, need_si20, src2_is_4;
wire src_reg_is_rd;

assign op_31_26 = inst[31:26];
assign op_25_22 = inst[25:22];
assign op_21_20 = inst[21:20];
assign op_19_15 = inst[19:15];

assign rd  = inst_rdcntid ? inst[9:5] : inst[4:0];
assign rj  = inst[ 9: 5];
assign rk  = inst[14:10];
assign i12 = inst[21:10];
assign i20 = inst[24: 5];
assign i16 = inst[25:10];
assign i26 = {inst[ 9: 0], inst[25:10]};

assign inst_add_w  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h00];
assign inst_sub_w  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h02];
assign inst_slt    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h04];
assign inst_sltu   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h05];
assign inst_nor    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h08];
assign inst_and    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h09];
assign inst_or     = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0a];
assign inst_xor    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0b];
assign inst_slli_w = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h01];
assign inst_srli_w = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h09];
assign inst_srai_w = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h11];
assign inst_addi_w = op_31_26_d[6'h00] & op_25_22_d[4'ha];
assign inst_ld_w   = op_31_26_d[6'h0a] & op_25_22_d[4'h2];
assign inst_st_w   = op_31_26_d[6'h0a] & op_25_22_d[4'h6];
assign inst_jirl   = op_31_26_d[6'h13];
assign inst_b      = op_31_26_d[6'h14];
assign inst_bl     = op_31_26_d[6'h15];
assign inst_beq    = op_31_26_d[6'h16];
assign inst_bne    = op_31_26_d[6'h17];
assign inst_lu12i_w= op_31_26_d[6'h05] & ~ inst[25];
assign inst_slti     = op_31_26_d[6'h00] & op_25_22_d[4'h8];
assign inst_sltui    = op_31_26_d[6'h00] & op_25_22_d[4'h9];
assign inst_andi     = op_31_26_d[6'h00] & op_25_22_d[4'hd];
assign inst_ori      = op_31_26_d[6'h00] & op_25_22_d[4'he];
assign inst_xori     = op_31_26_d[6'h00] & op_25_22_d[4'hf];
assign inst_sll_w    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0e];
assign inst_srl_w    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0f];
assign inst_sra_w    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h10];
assign inst_pcaddu12i= op_31_26_d[6'h07];
assign inst_mul_w    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h18];
assign inst_mulh_w   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h19];
assign inst_mulh_wu  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h1a];
assign inst_div_w    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h2] & op_19_15_d[5'h00];
assign inst_mod_w    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h2] & op_19_15_d[5'h01];
assign inst_div_wu   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h2] & op_19_15_d[5'h02];
assign inst_mod_wu   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h2] & op_19_15_d[5'h03];
assign inst_blt   = op_31_26_d[6'h18];
assign inst_bge   = op_31_26_d[6'h19];
assign inst_bltu  = op_31_26_d[6'h1a];
assign inst_bgeu  = op_31_26_d[6'h1b];
assign inst_ld_b  = op_31_26_d[6'h0a] & op_25_22_d[4'h0];
assign inst_ld_h  = op_31_26_d[6'h0a] & op_25_22_d[4'h1];
assign inst_st_b  = op_31_26_d[6'h0a] & op_25_22_d[4'h4];
assign inst_st_h  = op_31_26_d[6'h0a] & op_25_22_d[4'h5];
assign inst_ld_bu = op_31_26_d[6'h0a] & op_25_22_d[4'h8];
assign inst_ld_hu = op_31_26_d[6'h0a] & op_25_22_d[4'h9];
assign inst_csr_any = op_31_26_d[6'h01] & ~ inst[25] & ~ inst[24];
assign inst_csrrd   = inst_csr_any & (inst[9:5] == 5'd0);
assign inst_csrwr   = inst_csr_any & (inst[9:5] == 5'd1);
assign inst_csrxchg = inst_csr_any & ~ inst_csrrd & ~ inst_csrwr;
assign inst_ertn    = op_31_26_d[6'h01] & inst[25] & ~ inst[24] & op_19_15_d[5'h10]
                    & (inst[14:10] == 5'b01110);
assign inst_idle    = op_31_26_d[6'h01] & inst[25] & ~ inst[24] & op_19_15_d[5'h11];
assign inst_tlbsrch = op_31_26_d[6'h01] & inst[25] & ~ inst[24] & op_19_15_d[5'h10]
                    & (inst[14:10] == 5'b01010);
assign inst_tlbrd   = op_31_26_d[6'h01] & inst[25] & ~ inst[24] & op_19_15_d[5'h10]
                    & (inst[14:10] == 5'b01011);
assign inst_tlbwr   = op_31_26_d[6'h01] & inst[25] & ~ inst[24] & op_19_15_d[5'h10]
                    & (inst[14:10] == 5'b01100);
assign inst_tlbfill = op_31_26_d[6'h01] & inst[25] & ~ inst[24] & op_19_15_d[5'h10]
                    & (inst[14:10] == 5'b01101);
assign inst_invtlb  = op_31_26_d[6'h01] & inst[25] & ~ inst[24] & op_19_15_d[5'h13];
assign inst_tlb_any = inst_tlbsrch | inst_tlbrd | inst_tlbwr | inst_tlbfill | inst_invtlb;

// cacop: opcode 0000 0110 00; code[2:0]: 0 icache / 1 dcache,
// code[4:3]: 0 store tag / 1 index invalidate / 2 hit invalidate
assign inst_cacop    = op_31_26_d[6'h01] & op_25_22_d[4'h8];
assign cacop         = inst_cacop;
assign cacop_code    = inst[4:0];

assign inst_syscall = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h2] & op_19_15_d[5'h16];
assign inst_break   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h2] & op_19_15_d[5'h14];
assign inst_rdcntvl_w = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h0] & op_19_15_d[5'h00]
                      & (inst[14:10] == 5'b11000) & (inst[9:5] == 5'd0);
assign inst_rdcntvh_w = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h0] & op_19_15_d[5'h00]
                      & (inst[14:10] == 5'b11001) & (inst[9:5] == 5'd0);
assign inst_rdcntid   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h0] & op_19_15_d[5'h00]
                      & (inst[14:10] == 5'b11000) & (inst[4:0] == 5'd0) & ~ inst_rdcntvl_w;

assign inst_ine = ~ (inst_lu12i_w | inst_add_w | inst_sub_w | inst_slt | inst_sltu
                   | inst_nor | inst_and | inst_or | inst_xor
                   | inst_slli_w | inst_srli_w | inst_srai_w
                   | inst_addi_w | inst_ld_w | inst_st_w | inst_jirl | inst_b | inst_bl
                   | inst_beq | inst_bne
                   | inst_slti | inst_sltui | inst_andi | inst_ori | inst_xori
                   | inst_sll_w | inst_srl_w | inst_sra_w | inst_pcaddu12i
                   | inst_mul_w | inst_mulh_w | inst_mulh_wu
                   | inst_div_w | inst_mod_w | inst_div_wu | inst_mod_wu
                   | inst_blt | inst_bge | inst_bltu | inst_bgeu
                   | inst_ld_b | inst_ld_h | inst_ld_bu | inst_ld_hu
                   | inst_st_b | inst_st_h
                   | inst_csr_any | inst_ertn | inst_syscall | inst_break | inst_idle
                   | inst_tlb_any | inst_cacop
                   | inst_rdcntvl_w | inst_rdcntvh_w | inst_rdcntid);

assign src1_used = inst_add_w | inst_sub_w | inst_slt | inst_sltu
                  | inst_and | inst_or | inst_nor | inst_xor
                  | inst_slli_w | inst_srli_w | inst_srai_w | inst_addi_w
                  | inst_ld_w | inst_st_w | inst_beq | inst_bne | inst_jirl
                  | inst_slti | inst_sltui | inst_andi | inst_ori | inst_xori
                  | inst_sll_w | inst_srl_w | inst_sra_w
                  | inst_mul_w | inst_mulh_w | inst_mulh_wu
                  | inst_div_w | inst_mod_w | inst_div_wu | inst_mod_wu
                  | inst_blt | inst_bge | inst_bltu | inst_bgeu
                  | inst_ld_b | inst_ld_h | inst_ld_bu | inst_ld_hu
                  | inst_st_b | inst_st_h
                  | inst_csrxchg
                  | inst_invtlb | inst_cacop;

assign src2_used = inst_add_w | inst_sub_w | inst_slt | inst_sltu
                  | inst_and | inst_or | inst_nor | inst_xor
                  | inst_st_w | inst_beq | inst_bne
                  | inst_sll_w | inst_srl_w | inst_sra_w
                  | inst_mul_w | inst_mulh_w | inst_mulh_wu
                  | inst_div_w | inst_mod_w | inst_div_wu | inst_mod_wu
                  | inst_blt | inst_bge | inst_bltu | inst_bgeu
                  | inst_st_b | inst_st_h
                  | inst_csrwr | inst_csrxchg
                  | inst_invtlb;

assign alu_op[ 0] = inst_add_w | inst_addi_w | inst_ld_w | inst_st_w
                  | inst_jirl | inst_bl | inst_pcaddu12i
                  | inst_ld_b | inst_ld_h | inst_ld_bu | inst_ld_hu
                  | inst_st_b | inst_st_h
                  | inst_cacop;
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
assign md_op[DIV_W]   = inst_div_w;
assign md_op[MOD_W]   = inst_mod_w;
assign md_op[DIV_WU]  = inst_div_wu;
assign md_op[MOD_WU]  = inst_mod_wu;

assign res_from_mem = inst_ld_w | inst_ld_b | inst_ld_h | inst_ld_bu | inst_ld_hu;
assign mem_we       = inst_st_w | inst_st_b | inst_st_h;
assign mem_en       = mem_we | res_from_mem;
assign mem_size[SIZE_BYTE] = inst_ld_b | inst_ld_bu | inst_st_b;
assign mem_size[SIZE_HALF] = inst_ld_h | inst_ld_hu | inst_st_h;
assign mem_size[SIZE_WORD] = inst_ld_w | inst_st_w;
assign mem_zext     = inst_ld_bu | inst_ld_hu;

assign csr_num = inst_rdcntid ? 14'h040 : inst[23:10];
assign csr_ctl[CSR_PRIV] = inst_csr_any | inst_ertn | inst_idle | inst_tlb_any
                         | (inst_cacop & ~ (inst[4] & ~ inst[3]));
assign tlb_op = {inst_invtlb, inst_tlbfill, inst_tlbwr, inst_tlbrd, inst_tlbsrch};
assign csr_ctl[CSR_RD] = inst_csrrd | inst_csrwr | inst_csrxchg;
assign csr_ctl[CSR_WE] = inst_csrwr | inst_csrxchg;
assign csr_ctl[CSR_ERTN] = inst_ertn;
assign csr_ctl[CSR_RDCNTVL] = inst_rdcntvl_w;
assign csr_ctl[CSR_RDCNTVH] = inst_rdcntvh_w;
assign csr_ctl[CSR_RDCNTID] = inst_rdcntid;
assign csr_ctl[CSR_WB] = inst_csrrd | inst_csrwr | inst_csrxchg
                       | inst_rdcntvl_w | inst_rdcntvh_w | inst_rdcntid;
assign csr_ctl[CSR_EXCP] = 1'b0;
assign csr_ctl[CSR_SER] = inst_csr_any | inst_ertn | inst_idle | inst_tlb_any | inst_cacop
                        | inst_rdcntvl_w | inst_rdcntvh_w | inst_rdcntid;
assign invtlb_op = inst[4:0];
assign csr_mask_ones = inst_csrwr;

assign excp_decode[12:3] = 10'b0;
assign excp_decode[EXCP_SYS] = inst_syscall;
assign excp_decode[EXCP_BRK] = inst_break;
assign excp_decode[EXCP_INE] = inst_ine | (inst_invtlb & (inst[4:0] > 5'd6));

assign gr_we = ~inst_st_w & ~inst_beq & ~inst_bne & ~inst_b
             & ~inst_st_b & ~inst_st_h
             & ~inst_blt & ~inst_bge & ~inst_bltu & ~inst_bgeu
             & ~inst_ertn & ~inst_syscall & ~inst_break & ~inst_idle
             & ~inst_tlb_any & ~inst_cacop;
assign dest = inst_bl ? 5'd1 : rd;

assign need_ui12 = inst_andi | inst_ori | inst_xori;
assign need_si20 = inst_lu12i_w | inst_pcaddu12i;
assign src2_is_4 = inst_jirl | inst_bl;

assign imm = src2_is_4 ? 32'h4                      :
             need_si20 ? {i20[19:0], 12'b0}        :
             need_ui12 ? {20'b0, i12[11:0]}        :
                         {{20{i12[11]}}, i12[11:0]};

assign br_offs = (inst_b | inst_bl) ? {{ 4{i26[25]}}, i26[25:0], 2'b0}
                                    : {{14{i16[15]}}, i16[15:0], 2'b0};

assign src_reg_is_rd = inst_beq | inst_bne | inst_st_w | inst_st_b | inst_st_h
                     | inst_blt | inst_bge | inst_bltu | inst_bgeu
                     | inst_csrwr | inst_csrxchg;

assign src1_is_pc = inst_jirl | inst_bl | inst_pcaddu12i;
assign src2_is_imm = inst_slli_w | inst_srli_w | inst_srai_w
                   | inst_addi_w | inst_slti | inst_sltui
                   | inst_andi | inst_ori | inst_xori
                   | inst_ld_w | inst_st_w
                   | inst_ld_b | inst_ld_h | inst_ld_bu | inst_ld_hu
                   | inst_st_b | inst_st_h
                   | inst_lu12i_w | inst_pcaddu12i
                   | inst_jirl | inst_bl | inst_cacop;

assign rf_raddr1 = rj;
assign rf_raddr2 = src_reg_is_rd ? rd : rk;

assign br_is = inst_b | inst_bl | inst_jirl
             | inst_beq | inst_bne | inst_blt | inst_bge | inst_bltu | inst_bgeu;
assign br_cond = inst_beq | inst_bne | inst_blt | inst_bge | inst_bltu | inst_bgeu;
assign br_base_is_rj = inst_jirl;
assign br_op = {inst_jirl | inst_b | inst_bl, inst_bgeu, inst_bltu, inst_bge,
                inst_blt, inst_bne, inst_beq};
assign br_call = inst_bl | (inst_jirl & (rd != 5'd0));
assign br_ret  = inst_jirl & (rd == 5'd0) & (rj == 5'd1) & (i16 == 16'd0);

assign alu_only = (|alu_op) & ~br_is & ~csr_ctl[CSR_SER]
                & ~mem_en & ~(|md_op) & ~(|excp_decode);

assign alu_mul = (inst_add_w | inst_sub_w | inst_slt | inst_sltu
                | inst_nor | inst_and | inst_or | inst_xor
                | inst_sll_w | inst_srl_w | inst_sra_w
                | inst_slli_w | inst_srli_w | inst_srai_w | inst_addi_w
                | inst_slti | inst_sltui | inst_andi | inst_ori | inst_xori
                | inst_lu12i_w | inst_pcaddu12i
                | inst_mul_w | inst_mulh_w | inst_mulh_wu);
assign slot1_legal = alu_mul | br_is;

endmodule
