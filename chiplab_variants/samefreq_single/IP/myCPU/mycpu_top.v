module mycpu_top(
    input  wire        aclk,
    input  wire        aresetn,      // low active

    // AXI read address channel
    output wire [ 3:0] arid,
    output wire [31:0] araddr,
    output wire [ 7:0] arlen,
    output wire [ 2:0] arsize,
    output wire [ 1:0] arburst,
    output wire [ 1:0] arlock,
    output wire [ 3:0] arcache,
    output wire [ 2:0] arprot,
    output wire        arvalid,
    input  wire        arready,

    // AXI read data channel
    input  wire [ 3:0] rid,
    input  wire [31:0] rdata,
    input  wire [ 1:0] rresp,
    input  wire        rlast,
    input  wire        rvalid,
    output wire        rready,

    // AXI write address channel
    output wire [ 3:0] awid,
    output wire [31:0] awaddr,
    output wire [ 7:0] awlen,
    output wire [ 2:0] awsize,
    output wire [ 1:0] awburst,
    output wire [ 1:0] awlock,
    output wire [ 3:0] awcache,
    output wire [ 2:0] awprot,
    output wire        awvalid,
    input  wire        awready,

    // AXI write data channel
    output wire [ 3:0] wid,
    output wire [31:0] wdata,
    output wire [ 3:0] wstrb,
    output wire        wlast,
    output wire        wvalid,
    input  wire        wready,

    // AXI write response channel
    input  wire [ 3:0] bid,
    input  wire [ 1:0] bresp,
    input  wire        bvalid,
    output wire        bready,

    // trace debug interface: slot 0 (the older instruction of the pair)
    output wire [31:0] debug_wb_pc,
    output wire [ 3:0] debug_wb_rf_we,
    output wire [ 4:0] debug_wb_rf_wnum,
    output wire [31:0] debug_wb_rf_wdata,
    output wire        debug_wb_valid,      // chiplab: an instruction retires in WB
    // trace debug interface: slot 1 (the younger one, never valid alone)
    output wire [31:0] debug_wb_pc_1,
    output wire [ 3:0] debug_wb_rf_we_1,
    output wire [ 4:0] debug_wb_rf_wnum_1,
    output wire [31:0] debug_wb_rf_wdata_1,
    output wire        debug_wb_valid_1
);

wire clk;
wire resetn;

assign clk    = aclk;
assign resetn = aresetn;

localparam DUAL_EN = 1'b1;      // 0: slot 1 never issues (single-issue bring-up)

reg         reset;
always @(posedge clk) reset <= ~resetn;

localparam IF                = 0;
localparam ID                = 1;
localparam IS                = 2;
localparam MEM               = 3;
localparam WB                = 4;
localparam TOTAL_STAGE_WIDTH = 5;

// ---------------------------------------------------------------------------
// ID queue payload (raw fetch bundle: no decode, no operand data)
// ---------------------------------------------------------------------------
localparam IDP_W = 124;
localparam IDP_PTGT_L = 0;
localparam IDP_PTGT_H = 31;
localparam IDP_BHTIDX_L = 32;
localparam IDP_BHTIDX_H = 43;
localparam IDP_BHT_L = 44;
localparam IDP_BHT_H = 45;
localparam IDP_PRED_L = 46;
localparam IDP_PRED_H = 46;
localparam IDP_EXCP_L = 47;
localparam IDP_EXCP_H = 59;
localparam IDP_INST_L = 60;
localparam IDP_INST_H = 91;
localparam IDP_PC_L = 92;
localparam IDP_PC_H = 123;

// ---------------------------------------------------------------------------
// IS queue payload (decoded bundle + RF operand sample + sticky operands)
// ---------------------------------------------------------------------------
localparam ISP_W = 389;
localparam ISP_ST2_D_L = 0;
localparam ISP_ST2_D_H = 31;
localparam ISP_ST2_V_L = 32;
localparam ISP_ST2_V_H = 32;
localparam ISP_ST1_D_L = 33;
localparam ISP_ST1_D_H = 64;
localparam ISP_ST1_V_L = 65;
localparam ISP_ST1_V_H = 65;
localparam ISP_ALU_MUL_L = 66;
localparam ISP_ALU_MUL_H = 66;
localparam ISP_LEGAL1_L = 67;
localparam ISP_LEGAL1_H = 67;
localparam ISP_ALU_ONLY_L = 68;
localparam ISP_ALU_ONLY_H = 68;
localparam ISP_BR_OFFS_L = 69;
localparam ISP_BR_OFFS_H = 100;
localparam ISP_BR_OP_L = 101;
localparam ISP_BR_OP_H = 107;
localparam ISP_BR_RET_L = 108;
localparam ISP_BR_RET_H = 108;
localparam ISP_BR_CALL_L = 109;
localparam ISP_BR_CALL_H = 109;
localparam ISP_BR_BASE_RJ_L = 110;
localparam ISP_BR_BASE_RJ_H = 110;
localparam ISP_BR_COND_L = 111;
localparam ISP_BR_COND_H = 111;
localparam ISP_BR_IS_L = 112;
localparam ISP_BR_IS_H = 112;
localparam ISP_CACOP_CODE_L = 113;
localparam ISP_CACOP_CODE_H = 117;
localparam ISP_CACOP_L = 118;
localparam ISP_CACOP_H = 118;
localparam ISP_INVTLB_OP_L = 119;
localparam ISP_INVTLB_OP_H = 123;
localparam ISP_TLB_OP_L = 124;
localparam ISP_TLB_OP_H = 128;
localparam ISP_CSR_CTL_L = 129;
localparam ISP_CSR_CTL_H = 138;
localparam ISP_CSR_NUM_L = 139;
localparam ISP_CSR_NUM_H = 152;
localparam ISP_MEM_SIZE_L = 153;
localparam ISP_MEM_SIZE_H = 155;
localparam ISP_MEM_ZEXT_L = 156;
localparam ISP_MEM_ZEXT_H = 156;
localparam ISP_MEM_EN_L = 157;
localparam ISP_MEM_EN_H = 157;
localparam ISP_MEM_WE_L = 158;
localparam ISP_MEM_WE_H = 158;
localparam ISP_RES_MEM_L = 159;
localparam ISP_RES_MEM_H = 159;
localparam ISP_DEST_L = 160;
localparam ISP_DEST_H = 164;
localparam ISP_GR_WE_L = 165;
localparam ISP_GR_WE_H = 165;
localparam ISP_RDATA2_L = 166;
localparam ISP_RDATA2_H = 197;
localparam ISP_RDATA1_L = 198;
localparam ISP_RDATA1_H = 229;
localparam ISP_RADDR2_L = 230;
localparam ISP_RADDR2_H = 234;
localparam ISP_RADDR1_L = 235;
localparam ISP_RADDR1_H = 239;
localparam ISP_IMM_L = 240;
localparam ISP_IMM_H = 271;
localparam ISP_MASK_ONES_L = 272;
localparam ISP_MASK_ONES_H = 272;
localparam ISP_S2_IMM_L = 273;
localparam ISP_S2_IMM_H = 273;
localparam ISP_S1_PC_L = 274;
localparam ISP_S1_PC_H = 274;
localparam ISP_S2_USED_L = 275;
localparam ISP_S2_USED_H = 275;
localparam ISP_S1_USED_L = 276;
localparam ISP_S1_USED_H = 276;
localparam ISP_MD_OP_L = 277;
localparam ISP_MD_OP_H = 283;
localparam ISP_ALU_OP_L = 284;
localparam ISP_ALU_OP_H = 295;
localparam ISP_PTGT_L = 296;
localparam ISP_PTGT_H = 327;
localparam ISP_BHTIDX_L = 328;
localparam ISP_BHTIDX_H = 339;
localparam ISP_BHT_L = 340;
localparam ISP_BHT_H = 341;
localparam ISP_PRED_L = 342;
localparam ISP_PRED_H = 342;
localparam ISP_EXCP_L = 343;
localparam ISP_EXCP_H = 355;
localparam ISP_PC_L = 356;
localparam ISP_PC_H = 387;
localparam ISP_BR_SENT_L = 388;
localparam ISP_BR_SENT_H = 388;

// md_op bit positions: one-hot mul/div operation select
localparam MUL_W             = 0;
localparam MULH_W            = 1;
localparam MULH_WU           = 2;
localparam DIV_W             = 3;
localparam MOD_W             = 4;
localparam DIV_WU            = 5;
localparam MOD_WU            = 6;

// mem_size bit positions: one-hot access size
localparam SIZE_BYTE         = 0;
localparam SIZE_HALF         = 1;
localparam SIZE_WORD         = 2;

// csr_ctl bit positions
localparam CSR_RD            = 0;
localparam CSR_WE            = 1;
localparam CSR_ERTN          = 2;
localparam CSR_EXCP          = 3;
localparam CSR_RDCNTVL       = 4;
localparam CSR_RDCNTVH       = 5;
localparam CSR_RDCNTID       = 6;
localparam CSR_WB            = 7;
localparam CSR_PRIV          = 8;
localparam CSR_SER           = 9;   // CSR-class instruction: serialize the next issue until WB

// excp_cause bit positions
localparam EXCP_SYS          = 0;
localparam EXCP_BRK          = 1;
localparam EXCP_INE          = 2;
localparam EXCP_ADEF         = 3;
localparam EXCP_ALE          = 4;
localparam EXCP_INT          = 5;
localparam EXCP_IPE          = 6;
localparam EXCP_TLBR         = 7;
localparam EXCP_PIF          = 8;
localparam EXCP_PIL          = 9;
localparam EXCP_PIS          = 10;
localparam EXCP_PME          = 11;
localparam EXCP_PPI          = 12;

localparam [13:0] CSR_CRMD   = 14'h000;
localparam [13:0] CSR_DMW0   = 14'h180;
localparam [13:0] CSR_DMW1   = 14'h181;
localparam [13:0] CSR_ASID   = 14'h018;

// TLB instruction select, one hot per slot
localparam TLB_SRCH = 0;
localparam TLB_RD   = 1;
localparam TLB_WR   = 2;
localparam TLB_FILL = 3;
localparam TLB_INV  = 4;

// branch predictor BTB type field
localparam [1:0] BP_UNC  = 2'b00;
localparam [1:0] BP_COND = 2'b01;
localparam [1:0] BP_CALL = 2'b10;
localparam [1:0] BP_RET  = 2'b11;

// declarations

// mmu: the fetch / memory-access stage controller.
wire        preif_req;         // a fetch enters IF
wire [31:0] inst_rdata_0;      // first word, returns after an arbitrary latency
wire [31:0] inst_rdata_1;      // second word of the pair (nextpc + 4)
wire        premem_req;        // a load / store in ID that enters MEM at this edge
wire [31:0] mem_va;            // its virtual address (= slot 0 alu_result_mem)
wire        mem_abort;         // this access has been found illegal
wire [ 3:0] mem_wstrb;         // byte strobes; 4'b0 means read
wire [31:0] mem_stdata;        // store data, already spread over the byte lanes
wire [31:0] mem_rdata;
wire        if_pending;        // from the mmu: this fetch should wait
wire        mem_pending;       // from the mmu: this access should wait

// unit position: the instruction born in ID carries its mul / div flag into
// MEM, where the product / quotient appears.
reg         mul_pos_0, mul_pos_1, div_pos_0;
wire        cur_mul_pos_0, cur_mul_pos_1, cur_div_pos_0;
wire        div_stall;               // the divider is holding MEM this cycle
wire        next_mul_pos_0, next_mul_pos_1, next_div_pos_0;

// pc per slot, indexed by stage: pc_0[IF] is the fetch address.  The ID and
// IS queue payloads carry their own pc; pc_0[IS] / pc_0[ID] are not used.
reg  [31:0] pc_0 [WB:IF] /* verilator split_var */;
reg  [31:0] pc_1 [WB:ID] /* verilator split_var */;

// fetch / redirect
wire [31:0] nextpc, seq_pc;
wire        preif_adef, if_fetch_single, if_excp, if_abort;
// sequential fetch: while a line is refilling the mmu hands its words out one
// (or two) per cycle.  IF itself stays parked (if_pending is exactly as before,
// so the VIPT/stall machinery is untouched); the words go straight into the ID
// queue and pc_0[IF] follows the consumption.
wire        if_seq_mode, if_seq_get, if_seq_pair;
wire [12:0] if_excp_cause, if_fetch_cause;
reg         adef_if;  // store preif adef
wire        br_taken_id_0;
wire [31:0] br_target_id_0;
wire        br_miss_id_0;
wire [31:0] br_redir_pc_id_0;
wire        pc_redirect;
reg         pc_redirected;
reg  [31:0] redirected_pc_reg;
wire        sel_wb_redir, sel_br, sel_cur_br, sel_seq;

// branch predictor: the address that enters IF is looked up one cycle early, so
// its prediction / counters / targets arrive together with the fetch in IF
wire        if_pred_0, if_pred_1;   // the pair's two words are predicted taken
wire [ 1:0] if_bht_0,  if_bht_1;    // their 2bit counters, read at the fetch
wire [11:0] if_bht_idx_0, if_bht_idx_1; // gshare indices used for those reads
wire [31:0] if_tgt_0,  if_tgt_1;    // their predicted targets
// The predictor lookup is for nextpc, so it describes the *next* fetch.  When
// IF cannot advance, the predictor output keeps moving while the instruction
// held in IF still needs its own prediction.  Keep the last valid prediction in
// hold registers and use it while IF is stalled.
reg         allow_if_d;
reg         if_pred_0_hold, if_pred_1_hold;
reg [ 1:0]  if_bht_0_hold, if_bht_1_hold;
reg [11:0]  if_bht_idx_0_hold, if_bht_idx_1_hold;
reg [31:0]  if_tgt_0_hold, if_tgt_1_hold;
wire        if_pred_0_eff, if_pred_1_eff;
wire [ 1:0] if_bht_0_eff, if_bht_1_eff;
wire [11:0] if_bht_idx_0_eff, if_bht_idx_1_eff;
wire [31:0] if_tgt_0_eff, if_tgt_1_eff;
wire        if_pair;                // this fetch really returns two words
wire [31:0] if_pred_nextpc;         // fetch address the prediction asks for
// resolved branch (slot 0) vs the prediction: redirect + kill if they differ
wire        id_br_is_0, id_br_cond_0, id_br_resolve_0;
wire        id_br_call_0, id_br_ret_0;
wire [ 1:0] id_br_type_0, id_br_type_1;
wire [ 1:0] id_bht_new_0;

// ---------------------------------------------------------------------------
// ID queue (2 slots, decode + RF read only) and IS queue (3 slots, forwarding
// + execute).  The ID queue carries the raw fetch bundle; its payload is not
// decoded until the two decoder instances below.  The IS queue carries the
// decoded bundle plus the RF operand sample and the sticky operand registers.
// ---------------------------------------------------------------------------
reg  [IDP_W-1:0] idq_pl_0, idq_pl_1;
wire [31:0] idq_pc_0   = idq_pl_0[IDP_PC_H:IDP_PC_L];
wire [31:0] idq_pc_1   = idq_pl_1[IDP_PC_H:IDP_PC_L];
wire [31:0] idq_inst_0 = idq_pl_0[IDP_INST_H:IDP_INST_L];
wire [31:0] idq_inst_1 = idq_pl_1[IDP_INST_H:IDP_INST_L];
wire [12:0] idq_excp_0 = idq_pl_0[IDP_EXCP_H:IDP_EXCP_L];
wire [12:0] idq_excp_1 = idq_pl_1[IDP_EXCP_H:IDP_EXCP_L];
wire        idq_pred_0 = idq_pl_0[IDP_PRED_H:IDP_PRED_L];
wire        idq_pred_1 = idq_pl_1[IDP_PRED_H:IDP_PRED_L];
wire [ 1:0] idq_bht_0  = idq_pl_0[IDP_BHT_H:IDP_BHT_L];
wire [ 1:0] idq_bht_1  = idq_pl_1[IDP_BHT_H:IDP_BHT_L];
wire [11:0] idq_bht_idx_0 = idq_pl_0[IDP_BHTIDX_H:IDP_BHTIDX_L];
wire [11:0] idq_bht_idx_1 = idq_pl_1[IDP_BHTIDX_H:IDP_BHTIDX_L];
wire [31:0] idq_ptgt_0 = idq_pl_0[IDP_PTGT_H:IDP_PTGT_L];
wire [31:0] idq_ptgt_1 = idq_pl_1[IDP_PTGT_H:IDP_PTGT_L];

wire [ 1:0] idq_deq, idq_occ, idq_tail;
wire        idq_room_pair, idq_fill, idq_fill_0, idq_fill_1;
wire        idq_fill_norm, idq_fill_seq, idq_fill_seq_pair;
wire        idq_next_valid_0, idq_next_valid_1;
wire [IDP_W-1:0] idq_shift_pl_0, idq_shift_pl_1;
wire [IDP_W-1:0] idq_fill_pl_0,  idq_fill_pl_1;
wire [IDP_W-1:0] idq_next_pl_0,  idq_next_pl_1;

reg  [ISP_W-1:0] is_pl_0, is_pl_1, is_pl_2;
wire [ISP_W-1:0] is_pl_0_upd, is_pl_1_upd, is_pl_2_upd;
wire [ISP_W-1:0] is_shift_pl_0, is_shift_pl_1, is_shift_pl_2;
wire [ISP_W-1:0] is_fill_pl_0,  is_fill_pl_1;
wire [ 1:0] is_deq, is_occ, is_tail, is_free;
wire        is_fill;
wire        is_next_valid_0, is_next_valid_1, is_next_valid_2;
wire [ 2:0] is_shift_valid;

wire        id_issue_0, id_issue_1, id_issue_1_ok;
wire        id_inject;                 // IS slot 0 ALU-only into MEM lane 1
wire        id_alu_only_0;
wire        id_cacop_0;

// ID-stage decoder outputs (slot 0 / slot 1)
wire [11:0] idq_d0_alu_op, idq_d1_alu_op;
wire [ 6:0] idq_d0_md_op,  idq_d1_md_op;
wire        idq_d0_src1_used, idq_d0_src2_used, idq_d1_src1_used, idq_d1_src2_used;
wire        idq_d0_src1_is_pc, idq_d0_src2_is_imm, idq_d1_src1_is_pc, idq_d1_src2_is_imm;
wire        idq_d0_csr_mask_ones, idq_d1_csr_mask_ones;
wire [31:0] idq_d0_imm, idq_d1_imm;
wire [ 4:0] idq_d0_raddr1, idq_d0_raddr2, idq_d1_raddr1, idq_d1_raddr2;
wire        idq_d0_gr_we, idq_d1_gr_we;
wire [ 4:0] idq_d0_dest, idq_d1_dest;
wire        idq_d0_res_mem, idq_d0_mem_we, idq_d0_mem_en, idq_d0_mem_zext;
wire        idq_d1_res_mem, idq_d1_mem_we, idq_d1_mem_en, idq_d1_mem_zext;
wire [ 2:0] idq_d0_mem_size, idq_d1_mem_size;
wire [13:0] idq_d0_csr_num, idq_d1_csr_num;
wire [ 9:0] idq_d0_csr_ctl, idq_d1_csr_ctl;
wire [ 4:0] idq_d0_tlb_op, idq_d0_invtlb_op, idq_d1_tlb_op, idq_d1_invtlb_op;
wire        idq_d0_cacop, idq_d1_cacop;
wire [ 4:0] idq_d0_cacop_code, idq_d1_cacop_code;
wire [12:0] idq_d0_excp, idq_d1_excp;
wire        idq_d0_br_is, idq_d0_br_cond, idq_d0_br_base_rj, idq_d0_br_call, idq_d0_br_ret;
wire        idq_d1_br_is, idq_d1_br_cond, idq_d1_br_base_rj, idq_d1_br_call, idq_d1_br_ret;
wire [ 6:0] idq_d0_br_op, idq_d1_br_op;
wire [31:0] idq_d0_br_offs, idq_d1_br_offs;
wire        idq_d0_alu_only, idq_d1_alu_only;
wire        idq_d0_slot1_legal, idq_d1_slot1_legal;
wire        idq_d0_alu_mul, idq_d1_alu_mul;

// ID-stage RF read data
wire [31:0] idq_rdata1_0, idq_rdata2_0, idq_rdata1_1, idq_rdata2_1;

// ID decode, slot 0
wire [11:0] id_alu_op_0;
wire [MOD_WU:0] id_md_op_0;
wire        id_src1_used_0, id_src2_used_0, id_res_from_mem_0;
wire        id_mem_we_0, id_mem_en_0, id_mem_zext_0, id_gr_we_0;
wire [ 2:0] id_mem_size_0;
wire [ 4:0] id_dest_0, id_tlb_op_0, id_invtlb_op_0, id_cacop_code_0;
wire [13:0] id_csr_num_0;
wire [ 9:0] id_csr_ctl_0;
wire [12:0] id_excp_decode_0, id_excp_cause_0;
wire        id_src1_is_pc_0, id_src2_is_imm_0, id_csr_mask_ones_0;
wire [ 4:0] id_rf_raddr1_0, id_rf_raddr2_0;
wire [31:0] id_imm_0, id_src1_0, id_src2_0, alu_result_id_0;
wire [11:0] alu_result_adder_lo_id_0;     // slot 0 low half, for the dcache index

wire        id_legal_1;
// slot 1 can resolve a branch of its own
wire        id_is_br_1, id_br_base_is_rj_1, id_gr_we_1;
wire [ 6:0] id_br_op_1;
wire [31:0] id_br_offs_1, id_br_base_1;
wire        id_br_valid_1;

wire        br_taken_id_1;
wire [31:0] br_target_id_1;
wire        br_miss_id_1;
wire [31:0] br_redir_pc_id_1;
wire        slot1_br_ok;
wire        slot0_mem_mem, mem_waw_pair, slot1_mem_early, slot1_advance;
wire        waw_pair_advance;
reg         waw_kill_0_mem, waw_kill_0_wb;
// slot-1 branch update (resolved in ID, predictor write captured now and
// applied one cycle later)
wire        id_br_cond_1, id_br_resolve_1;
wire        id_br_call_1, id_br_ret_1;
wire [ 1:0] id_bht_new_1;
// predictor write port: one writer, slot 0 wins.  The *_id view is captured
// in the resolution cycle; the *_reg copy actually drives bp one cycle later.
wire        bp_wr_en_id, bp_wr_is_br_id;
wire [ 1:0] bp_wr_type_id;
wire [31:0] bp_wr_pc_id, bp_wr_tgt_id;
wire [ 1:0] bp_wr_bht_id;
wire [11:0] bp_wr_bht_idx_id;
wire        bp_wr_taken_id;
wire        bp_wr_s0, bp_wr_s1, bp_wr_s2;
// one shared branch redirect, per-slot source flags
wire        br_miss_id;
wire [11:0] id_alu_op_1;
wire [MOD_WU:0] id_md_op_1;
wire [ 4:0] id_dest_1, id_rf_raddr1_1, id_rf_raddr2_1;
wire        id_src1_used_1, id_src2_used_1, id_src1_is_pc_1, id_src2_is_imm_1;
wire [31:0] id_imm_1, id_src1_1, id_src2_1, alu_result_id_1;

// ID issue helpers
wire        id_csr_block_0;

// MEM stage registers
reg  [31:0] alu_result_mem_0, alu_result_mem_1;
reg  [MOD_WU:0] md_op_mem_0;
reg  [31:0] div_src1_mem, div_src2_mem;
reg         res_from_mem_0, mem_we_0, mem_en_0, mem_zext_0, cacop_0;
reg  [ 2:0] mem_size_0;
reg  [31:0] mem_wdata_mem_0;
reg  [ 4:0] cacop_code_0;

reg  [ 4:0] dest_0 [WB:MEM] /* verilator split_var */;
reg  [ 4:0] dest_1 [WB:MEM] /* verilator split_var */;
reg         gr_we_0 [WB:MEM] /* verilator split_var */;
reg         gr_we_1 [WB:MEM] /* verilator split_var */;
reg  [13:0] csr_num_0 [WB:MEM] /* verilator split_var */;
reg  [ 9:0] csr_ctl_0 [WB:MEM] /* verilator split_var */;
reg  [ 4:0] tlb_op_0 [WB:MEM] /* verilator split_var */;
reg  [ 4:0] invtlb_op_0 [WB:MEM] /* verilator split_var */;
reg  [31:0] csr_wdata_0 [WB:MEM] /* verilator split_var */;
reg  [31:0] csr_mask_0 [WB:MEM] /* verilator split_var */;
reg  [12:0] excp_cause_0 [WB:MEM] /* verilator split_var */;

// ID -> MEM combinational
wire        premem_ale_0, premem_int_take, premem_excp_0;
wire [ 9:0] premem_csr_ctl_0;
wire [12:0] premem_excp_cause_0;

// MEM
wire        mem_byte, mem_half, mem_word;
wire [ 3:0] st_we_byte, st_we_half, st_we_word, st_we;
wire [ 7:0] ld_byte;
wire [15:0] ld_half;
wire [31:0] ld_byte_ext, ld_half_ext, mem_result;
wire        mem_excp_0, mem_ipe_0;
wire [ 9:0] mem_csr_ctl_v;
wire [12:0] mem_excp_cause_0;
wire        mem_tlb, mem_cacop, mem_cacop_ic;
wire [ 4:0] mem_cacop_code;
wire        mem_tlb_chk, mem_map_wr, mem_crmd_tlb_cacop;
wire [12:0] mem_tlb_cause;
wire [31:0] mem_redirect_tgt;

// WB
wire [31:0] result_mem_0, result_mem_1;
reg  [31:0] result_wb_0, result_wb_1;
wire        rf_we_0_arch, rf_we_0, rf_we_1, rf_we_csr;
wire [ 4:0] rf_waddr_0, rf_waddr_1;
wire [31:0] rf_wdata_0, rf_wdata_1, rf_wdata_csr;
reg         wb_excp_ertn, wb_excp, wb_ertn, wb_crmd_tlb_cacop;
reg  [31:0] wb_excp_badv;
wire [ 5:0] excp_ecode;
wire        excp_badv_en, excp_tlb;
reg  [31:0] wb_redirect_tgt;

// div / mul
wire [31:0] mul_result_0, mul_result_1;
wire [31:0] div_result, div_quot, div_rem;
wire        div_busy, div_is_signed, div_is_mod, div_start, div_reset;
reg         div_started;

// ---------------------------------------------------------------------------
// commit queue (metadata-only retirement queue)
// ---------------------------------------------------------------------------
// RF writes stay in the WB stage and may happen out of program order.  This
// queue is allocated in program order at issue and drained in program order to
// the debug interface.  It is deliberately NOT part of any forwarding path:
// consumers still read the RF / MEM / WB forwarding network.
localparam CQ_DEPTH = 8;
localparam CQ_AW    = 3;
reg [31:0] cq_pc    [0:CQ_DEPTH-1];
reg [ 4:0] cq_dest  [0:CQ_DEPTH-1];
reg        cq_we    [0:CQ_DEPTH-1];
reg [31:0] cq_wdata [0:CQ_DEPTH-1];
reg        cq_done  [0:CQ_DEPTH-1];
reg [CQ_AW-1:0] cq_head, cq_tail;
reg [CQ_AW:0]   cq_count;
reg [CQ_AW-1:0] cq_idx_0_mem, cq_idx_0_wb;
reg [CQ_AW-1:0] cq_idx_1_mem, cq_idx_1_wb;
wire cq_room1, cq_room2;
wire [CQ_AW-1:0] cq_head1, cq_trunc_idx, cq_trunc_tail, cq_trunc_diff;
wire [CQ_AW:0]   cq_trunc_count, cq_enq_count;
wire [CQ_AW:0]   cq_retire_count, cq_used_after_retire;
wire             cq_head_done, cq_head1_done;
wire             cq_trunc, cq_retire0, cq_retire1;
integer          cq_i;

// forwarding
reg         fw_valid_id_0;
reg  [31:0] fw_data_id_0;
wire        fw_valid_mem_0, fw_valid_mem_1;
wire [31:0] fw_data_mem_0, fw_data_mem_1;
wire [31:0] id_fw1_data_0, id_fw2_data_0, id_fw1_data_1, id_fw2_data_1;
wire        id_fw1_pend_0, id_fw2_pend_0, id_fw1_pend_1, id_fw2_pend_1;
wire        id_fw_pending_0, id_fw_pending_1;
wire        id_fw1_hit_mem_slot1_0, id_fw1_hit_mem_slot0_0, id_fw2_hit_mem_slot1_0, id_fw2_hit_mem_slot0_0;
wire        id_fw1_sel_mem_slot1_0, id_fw1_sel_mem_slot0_0, id_fw2_sel_mem_slot1_0, id_fw2_sel_mem_slot0_0;
wire        id_fw1_sel_rf_0, id_fw2_sel_rf_0; 
wire        id_fw1_hit_id_slot0_1, id_fw2_hit_id_slot0_1;  
wire        id_fw1_hit_mem_slot1_1, id_fw1_hit_mem_slot0_1, id_fw2_hit_mem_slot1_1, id_fw2_hit_mem_slot0_1;
wire        id_fw1_sel_id_slot0_1, id_fw2_sel_id_slot0_1;  
wire        id_fw1_sel_mem_slot1_1, id_fw1_sel_mem_slot0_1, id_fw2_sel_mem_slot1_1, id_fw2_sel_mem_slot0_1;
wire        id_fw1_sel_rf_1, id_fw2_sel_rf_1;
wire [31:0] id_rf_rdata1_0, id_rf_rdata2_0, id_rf_rdata1_1, id_rf_rdata2_1;
reg         csr_ser_busy;   // a CSR-class instruction is in MEM/WB

// branch
wire [ 6:0] id_br_op_0;
wire [31:0] id_br_base_0, id_br_offs_0;
wire        id_br_valid_0;

// CSR file
wire [31:0] csr_rdata, eentry_o, era_o;
wire [31:0] csr_rdata_mem;
reg  [31:0] csr_rdata_wb;
wire [63:0] timer_o;
wire        csr_we, int_o;
wire [13:0] csr_raddr, csr_waddr;
wire [31:0] csr_wdata_w;
wire [ 1:0] crmd_plv_o;

// translation
wire        map_mode, if_xlat, mem_xlat;
wire        if_dmw_hit, mem_dmw_hit;
wire [31:0] if_dmw_pa, mem_dmw_pa;
wire        dmw0_hit_if, dmw1_hit_if, dmw0_hit_mem, dmw1_hit_mem;
wire [31:0] dmw0_o, dmw1_o;
wire [ 1:0] if_mat, mem_mat, tlb_s0_mat, tlb_s1_mat;
wire        tlb_s0_found, tlb_s1_found;
wire [ 3:0] tlb_s1_index;
reg         tlb_srch_found_wb;
reg  [ 3:0] tlb_srch_index_wb;
wire [19:0] tlb_s0_ppn, tlb_s1_ppn;
wire [ 5:0] tlb_s0_ps, tlb_s1_ps;
wire        tlb_s0_v, tlb_s1_v, tlb_s1_d;
wire [ 1:0] tlb_s0_plv, tlb_s1_plv;
wire        tlb_s0_va_bit12, tlb_s1_va_bit12;
wire [18:0] tlb_s0_vppn, tlb_s1_vppn;
wire        tlb_r_e, tlb_r_g, tlb_r_d0, tlb_r_d1, tlb_r_v0, tlb_r_v1;
wire [18:0] tlb_r_vppn;
wire [ 5:0] tlb_r_ps;
wire [ 9:0] tlb_r_asid;
wire [19:0] tlb_r_ppn0, tlb_r_ppn1;
wire [ 1:0] tlb_r_plv0, tlb_r_plv1, tlb_r_mat0, tlb_r_mat1;
wire [31:0] tlb_rd_lo0, tlb_rd_lo1;
wire [ 1:0] tlb_csr_sel;
wire        wb_tlb_commit, wb_tlb_wr, wb_tlb_inv;
wire [ 3:0] tlb_w_index;
wire        tlb_w_e, tlb_w_g, tlb_w_d0, tlb_w_d1, tlb_w_v0, tlb_w_v1;
wire [18:0] tlb_w_vppn;
wire [ 9:0] tlb_w_asid;
wire [19:0] tlb_w_ppn0, tlb_w_ppn1;
wire [ 1:0] tlb_w_plv0, tlb_w_plv1, tlb_w_mat0, tlb_w_mat1;
wire [ 3:0] tlbidx_index_o;
wire [ 5:0] tlbidx_ps_o;
wire        tlbidx_ne_o;
wire [18:0] tlbehi_vppn_o;
wire [31:0] tlbelo0_o, tlbelo1_o;
wire [ 9:0] asid_o;
wire [31:0] tlbrentry_o;
wire [ 5:0] estat_ecode_o;
wire        crmd_da_o, crmd_pg_o;
wire [ 1:0] crmd_datf_o, crmd_datm_o;

// ID decode helpers (slot 0)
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

wire        inst_add_w, inst_sub_w, inst_slt, inst_sltu, inst_nor, inst_and, inst_or, inst_xor;
wire        inst_slli_w, inst_srli_w, inst_srai_w, inst_addi_w, inst_ld_w, inst_st_w;
wire        inst_jirl, inst_b, inst_bl, inst_beq, inst_bne, inst_lu12i_w;
wire        inst_slti, inst_sltui, inst_andi, inst_ori, inst_xori;
wire        inst_sll_w, inst_srl_w, inst_sra_w, inst_pcaddu12i;
wire        inst_mul_w, inst_mulh_w, inst_mulh_wu, inst_div_w, inst_div_wu, inst_mod_w, inst_mod_wu;
wire        inst_blt, inst_bge, inst_bltu, inst_bgeu;
wire        inst_ld_b, inst_ld_h, inst_ld_bu, inst_ld_hu, inst_st_b, inst_st_h;
wire        inst_csr_any, inst_csrrd, inst_csrwr, inst_csrxchg, inst_ertn;
wire        inst_syscall, inst_break, inst_idle;
wire        inst_rdcntvl_w, inst_rdcntvh_w, inst_rdcntid, inst_ine;
wire        inst_tlbsrch, inst_tlbrd, inst_tlbwr, inst_tlbfill, inst_invtlb, inst_tlb_any;
wire        need_ui12, need_si20, src2_is_4;
wire [31:0] br_offs_i26, br_offs_i16;
wire        src_reg_is_rd;

// ===========================================================================
// pipeline control
// ---------------------------------------------------------------------------
//   valid_0 / valid_1 : lane 0 (slot 0) and lane 1 (slot 1) of a pair
//   valid_2           : the ID-only storage slot (slot 2)
//   stall / allow / flush : one stage vector each
//   cur_valid_k = valid_k & ~flush_k        next_valid_k = the stage shift
// ===========================================================================

reg  [TOTAL_STAGE_WIDTH-1:0] valid_0;    // [WB:IF]  slot 0 (always present)
reg  [TOTAL_STAGE_WIDTH-1:0] valid_1;    // [WB:IF]  slot 1 (IF bit never set)
reg  [TOTAL_STAGE_WIDTH-1:0] valid_2;    // [WB:IF]  slot 2 (ID bit used only)

wire        wb_flush;                   // slot 0 in WB redirects (see MEM / WB below)

// allow[IF] consumes allow[ID] only, while stall[IF] consumes the ID dequeue
// (which in turn uses allow[ID] / stall[ID] / stall[MEM])
wire [TOTAL_STAGE_WIDTH-1:0] stall /* verilator split_var */;
wire [TOTAL_STAGE_WIDTH-1:0] allow /* verilator split_var */;
wire [TOTAL_STAGE_WIDTH-1:0] flush, flush_slot_1, flush_slot_2;
wire [TOTAL_STAGE_WIDTH-1:0] cur_valid_0, cur_valid_1, cur_valid_2;
wire [TOTAL_STAGE_WIDTH-1:0] next_valid_0, next_valid_1, next_valid_2;

// ---- flush: only slot 0 can raise one -------------------------------------
//   wb_flush : slot 0 in WB reports an exception / ertn / tlb / cacop
//   br_miss  : a branch resolved in IS *this* cycle and asks for a redirect
// The branch redirect is no longer registered: the same cycle that resolves the
// branch also flushes IF/ID (and the younger IS lanes), writes the predictor and
// drives the fetch redirect.  This is what the extra IS stage buys.
wire [31:0] br_redir_pc;
assign br_miss_id = br_miss_id_0 | br_miss_id_1 | br_miss_id_2;
assign br_redir_pc = br_miss_id_0 ? br_redir_pc_id_0 :
                     br_miss_id_1 ? br_redir_pc_id_1 : br_redir_pc_id_2;

// Branch redirects always kill IF and ID (both are younger than IS).  The IS
// branch itself stays in its slot until it issues; the younger IS lanes are
// killed with the per-lane masks below.
assign flush   = wb_flush   ? 5'b01111 :
                 br_miss_id ? 5'b00011 : 5'b00000;

assign flush_slot_1 = flush
                    | (wb_flush ? 5'b10000 : 5'b00000)                 // WB is slot0 only
                    | ({5{br_miss_id_0 & ~ wb_flush}} & 5'b00100);      // IS lane1 behind slot0 branch
assign flush_slot_2 = flush
                    | ({5{br_miss_id_0 | br_miss_id_1}} & 5'b00100);     // slot2 behind an older branch; slot2's own branch stays

assign cur_valid_0 = valid_0 & ~ flush;
assign cur_valid_1 = valid_1 & ~ flush_slot_1;
assign cur_valid_2 = valid_2 & ~ flush_slot_2;

// ---- stall: this stage cannot advance -------------------------------------
//   IF  : the fetch has not come back / the ID queue cannot take a whole pair
//   ID/MEM : only slot 0 can hold the pipeline
assign stall[IF]  = if_pending | ~ idq_room_pair;
assign stall[ID]  = 1'b0;                    // ID is a pure decode/RF queue
assign stall[IS]  = cur_valid_0[IS] & (id_fw_pending_0 | csr_ser_busy);
assign div_stall   = cur_div_pos_0 & (div_busy | ~ div_started);
assign stall[MEM] = mem_pending | div_stall;
assign stall[WB]  = 1'b0;

// ---- allow ----------------------------------------------------------------
assign allow[WB]  = 1'b1;
assign allow[MEM] = ~ stall[MEM] & allow[WB];
assign allow[IS]  = 1'b1;
assign allow[ID]  = idq_room_pair;
assign allow[IF]  = ~ stall[IF]  & allow[ID];

// When IF stalls the predictor is still looking up nextpc (the fetch after
// the held one).  The held instruction's prediction must not be overwritten or
// cleared by the predictor's allow gate.  Latch the prediction on the first
// stall cycle and select it while IF stays stalled.
assign if_pred_0_eff = allow_if_d ? if_pred_0 : if_pred_0_hold;
assign if_pred_1_eff = allow_if_d ? if_pred_1 : if_pred_1_hold;
assign if_bht_0_eff  = allow_if_d ? if_bht_0  : if_bht_0_hold;
assign if_bht_1_eff  = allow_if_d ? if_bht_1  : if_bht_1_hold;
assign if_bht_idx_0_eff = allow_if_d ? if_bht_idx_0 : if_bht_idx_0_hold;
assign if_bht_idx_1_eff = allow_if_d ? if_bht_idx_1 : if_bht_idx_1_hold;
assign if_tgt_0_eff  = allow_if_d ? if_tgt_0  : if_tgt_0_hold;
assign if_tgt_1_eff  = allow_if_d ? if_tgt_1  : if_tgt_1_hold;

always @(posedge clk) begin
    if (reset) begin
        allow_if_d <= 1'b1;
        if_pred_0_hold <= 1'b0;
        if_pred_1_hold <= 1'b0;
        if_bht_0_hold <= 2'b0;
        if_bht_1_hold <= 2'b0;
        if_bht_idx_0_hold <= 12'b0;
        if_bht_idx_1_hold <= 12'b0;
        if_tgt_0_hold <= 32'b0;
        if_tgt_1_hold <= 32'b0;
    end
    else begin
        allow_if_d <= allow[IF];
        if (idq_fill_seq) begin
            // The refill streamer advances pc_0[IF] through the fill buffer
            // and does not redirect on a BP target; allow[IF] is low and the
            // BP lookup port is already following nextpc.  There is no valid
            // prediction for these words.  Clear the hold as well so a
            // prediction from before the miss cannot leak into the branch
            // metadata or into nextpc/if_fetch_single after the stream.
            if_pred_0_hold <= 1'b0;
            if_pred_1_hold <= 1'b0;
            if_bht_0_hold <= 2'b0;
            if_bht_1_hold <= 2'b0;
            if_bht_idx_0_hold <= 12'b0;
            if_bht_idx_1_hold <= 12'b0;
            if_tgt_0_hold <= 32'b0;
            if_tgt_1_hold <= 32'b0;
        end
        else if (!allow[IF] && allow_if_d) begin
            if_pred_0_hold <= if_pred_0;
            if_pred_1_hold <= if_pred_1;
            if_bht_0_hold  <= if_bht_0;
            if_bht_1_hold  <= if_bht_1;
            if_bht_idx_0_hold <= if_bht_idx_0;
            if_bht_idx_1_hold <= if_bht_idx_1;
            if_tgt_0_hold <= if_tgt_0;
            if_tgt_1_hold <= if_tgt_1;
        end
    end
end

// ---- issue = dequeue from the ID queue ------------------------------------
// Slot 0 leaves ID when neither ID (its operands) nor MEM blocks; slot 1 also
// needs its own qualification.
assign cq_room1 = (cq_used_after_retire < CQ_DEPTH);
assign cq_room2 = (cq_used_after_retire < (CQ_DEPTH - 1));
assign id_issue_0 = cur_valid_0[IS] & ~ id_fw_pending_0 & ~ stall[MEM] & ~ csr_ser_busy
                  & cq_room1;
assign id_issue_1 = cur_valid_1[IS] & ~ id_fw_pending_0 & ~ stall[MEM] & id_issue_1_ok
                  & ~ csr_ser_busy & cq_room2 & id_issue_0
                  & ~ (br_miss_id_0 & ~ wb_flush);

// ---- controlled out-of-order lane 1 --------------------------------------
// Only when the MEM slot 0 is a load/store may lane 1 run ahead: either the
// paired slot 1 is drained to WB while slot 0 is still waiting in MEM, or an
// independent ALU-only ID slot 0 is injected into the free lane 1.  An older
// exception and any redirect flush stop it; a WAW with the waiting load is
// allowed and sets the kill bit that suppresses the older RF write.
assign slot0_mem_mem = cur_valid_0[MEM] & mem_en_0;
assign mem_waw_pair  = gr_we_0[MEM] & gr_we_1[MEM]
                     & (dest_0[MEM] != 5'd0) & (dest_0[MEM] == dest_1[MEM]);
assign slot1_mem_early = DUAL_EN & slot0_mem_mem & ~ mem_excp_0
                       & ~ flush[MEM] & ~ wb_flush;
assign slot1_advance = cur_valid_1[MEM] & (allow[MEM] | slot1_mem_early);

// A younger WAW is allowed to pass the waiting slot-0 memory instruction.  Once
// it leaves MEM (either alone as an early advance, or together with the memory
// instruction when allow[MEM] is set), the older memory instruction's physical
// RF write must be suppressed.  The old value is still reported through the CQ
// so difftest/trace keeps the architectural write order.
assign waw_pair_advance = slot0_mem_mem & mem_waw_pair & slot1_advance
                        & ~ mem_excp_0;

always @(posedge clk) begin
    if (reset | flush[MEM])
        waw_kill_0_mem <= 1'b0;
    else if (allow[MEM])
        waw_kill_0_mem <= 1'b0;
    else if (waw_pair_advance)
        waw_kill_0_mem <= 1'b1;
end

always @(posedge clk) begin
    if (reset)
        waw_kill_0_wb <= 1'b0;
    else
        waw_kill_0_wb <= (waw_kill_0_mem
                          | (waw_pair_advance & allow[MEM]))
                         & ~ flush[MEM];
end

// An ALU-only slot 0 may bypass a stalled MEM load/store through the free
// lane 1.  It must not be exceptional (including interrupts) and must not
// depend on the waiting load.  A WAW against the waiting load reaches MEM lane
// 1 and then kills the older load's RF write when it passes it.
assign id_inject = cur_valid_0[IS] & ~ id_fw_pending_0 & ~ csr_ser_busy
                 & ~ allow[MEM] & cur_valid_0[MEM] & mem_en_0
                 & ~ mem_excp_0 & ~ premem_excp_0
                 & id_alu_only_0 & cq_room1
                 & (~ cur_valid_1[MEM] | slot1_advance);

// ---- next_valid -----------------------------------------------------------
// The source of the ID bit is the ID queue fill (id_next_valid_k) instead of
// cur_valid & stall
assign next_valid_0 = {cur_valid_0[MEM] & allow[MEM],                  // -> WB
                       allow[MEM] ? id_issue_0 : cur_valid_0[MEM],      // -> MEM
                       is_next_valid_0,                                // -> IS
                       idq_next_valid_0,                               // -> ID
                       allow[IF] ? 1'b1 : cur_valid_0[IF]};            // -> IF

// lane 1: independent advance/refill path.  When slot 0 is a stalled memory
// instruction, lane 1 can go to WB (slot1_advance) and an ALU-only IS slot 0
// can be injected into its place in the same cycle.
assign next_valid_1 = {slot1_advance,                                   // -> WB
                       id_issue_1 | id_inject
                         | (cur_valid_1[MEM] & ~ slot1_advance),        // -> MEM
                       is_next_valid_1,                                // -> IS
                       idq_next_valid_1,                               // -> ID
                       1'b0};

// slot 2 is storage only: it never leaves IS
assign next_valid_2 = {2'b0, is_next_valid_2, 1'b0, 1'b0};

always @(posedge clk) begin
    if (reset) begin
        valid_0 <= 5'b0;
        valid_1 <= 5'b0;
        valid_2 <= 5'b0;
    end
    else begin
        valid_0 <= next_valid_0;
        valid_1 <= next_valid_1;
        valid_2 <= next_valid_2;
    end
end

// fetch: preif / IF / redirect
assign preif_adef = | nextpc[1:0];
assign preif_req  = ~ preif_adef;

// can the fetch in flight return two words?  It must not cross the 64B icache
// line (word 15 is the last one) and it must be cacheable (an uncached fetch is
// one bridge beat, so it can never return the second word)
assign if_pair = ~ ((& pc_0[IF][5:2]) | ~ (if_mat == 2'b01) | if_excp);

// the first word is a predicted taken branch: only it goes to ID (the pc + 4
// slot is a bubble) and the next fetch is the predicted target
assign if_fetch_single = ~ if_pair | if_pred_0_eff;

assign seq_pc = pc_0[IF] + (if_fetch_single ? 32'h4 : 32'h8);

// predicted next fetch: the second word of the pair may be the taken branch
assign if_pred_nextpc = if_pred_0_eff            ? if_tgt_0_eff :
                        (if_pair & if_pred_1_eff) ? if_tgt_1_eff : seq_pc;

assign sel_wb_redir = wb_excp_ertn | wb_crmd_tlb_cacop;
assign sel_br       = ~ sel_wb_redir & pc_redirected;
assign sel_cur_br   = ~ sel_wb_redir & ~ pc_redirected & br_miss_id;
assign sel_seq      = ~ (sel_wb_redir | pc_redirected | br_miss_id);

assign nextpc       = ({32{sel_wb_redir}} & wb_redirect_tgt      ) |
                      ({32{sel_br     }} & redirected_pc_reg    ) |
                      ({32{sel_cur_br }} & br_redir_pc          ) |
                      ({32{sel_seq    }} & if_pred_nextpc       );

assign pc_redirect = br_miss_id | wb_excp_ertn | wb_crmd_tlb_cacop;

always @(posedge clk) begin
    if (reset) begin
        pc_redirected     <= 1'b0;
        redirected_pc_reg <= 32'b0;
    end
    else begin
        if (allow[IF]) begin
            pc_redirected     <= 1'b0;
            redirected_pc_reg <= 32'b0;
        end
        else if (pc_redirect && ~ allow[IF]) begin
            pc_redirected     <= 1'b1;
            redirected_pc_reg <= nextpc;
        end
    end
end

always @(posedge clk) begin
    if (reset) begin
        pc_0[IF]    <= 32'h1bfffffc; // trick: first fetched pc is 0x1c000000 --> use single fetch route
        adef_if     <= 1'b0;
    end
    else begin
        if (allow[IF]) begin
            pc_0[IF]    <= nextpc;
            adef_if     <= preif_adef;
        end
        else if (idq_fill_seq) begin
            // a word of the refilling line was just handed to ID: walk pc along
            pc_0[IF]    <= pc_0[IF] + (idq_fill_seq_pair ? 32'h8 : 32'h4);
            adef_if     <= 1'b0;
        end
    end
end

// a fetch that carries an exception (ADEF or a TLB class one) drops the whole
// pair: only one nop carrying the exception enters the queue
assign if_excp_cause = ({12'b0, adef_if} << EXCP_ADEF) | if_fetch_cause;
assign if_excp       = | if_excp_cause;
assign if_abort      = if_excp | flush[IF];

// ===========================================================================
// ID queue (2 slots): pure decode + RF read
// ---------------------------------------------------------------------------
// IF hands ID a pair; ID decodes both heads combinationally and reads the RF.
// The decoded bundle + the RF sample are handed to the IS queue.  ID never
// executes anything and never waits on forwarding.
// ===========================================================================
assign idq_occ  = {1'b0, cur_valid_0[ID]} + {1'b0, cur_valid_1[ID]};
assign idq_tail = idq_occ - idq_deq;

assign idq_room_pair = (idq_tail == 2'd0);   // room for a whole IF pair

assign idq_fill_norm    = allow[IF] & cur_valid_0[IF];
assign idq_fill_seq     = if_seq_mode & if_seq_get & allow[ID] & cur_valid_0[IF];
assign idq_fill_seq_pair= idq_fill_seq & if_seq_pair;
assign idq_fill         = idq_fill_norm | idq_fill_seq;
assign idq_fill_0       = idq_fill;
assign idq_fill_1       = (idq_fill_norm & ~ if_fetch_single) | idq_fill_seq_pair;

wire [31:0] idq_fill_pc_0, idq_fill_pc_1;
wire [31:0] idq_fill_inst_0, idq_fill_inst_1;
wire [12:0] idq_fill_excp_0, idq_fill_excp_1;
wire        idq_fill_pred_0, idq_fill_pred_1;
wire [ 1:0] idq_fill_bht_0, idq_fill_bht_1;
wire [11:0] idq_fill_bht_idx_0, idq_fill_bht_idx_1;
wire [31:0] idq_fill_ptgt_0, idq_fill_ptgt_1;
wire        idq_shift_v0, idq_shift_v1;

assign idq_fill_pc_0   = pc_0[IF];
assign idq_fill_inst_0 = adef_if ? 32'h0340_0000 : inst_rdata_0;
assign idq_fill_excp_0 = if_excp_cause;
assign idq_fill_pc_1   = {pc_0[IF][31:6], pc_0[IF][5:0] + 6'h4};
assign idq_fill_inst_1 = inst_rdata_1;
assign idq_fill_excp_1 = 13'h0;
// A refill-streamed word is sequential; dropping its prediction metadata keeps
// the branch unit from redirecting on a stale prediction and keeps BHT/GHR
// training on the correct fetch-time index.
assign idq_fill_pred_0 = idq_fill_seq ? 1'b0 : if_pred_0_eff;
assign idq_fill_pred_1 = idq_fill_seq ? 1'b0 : if_pred_1_eff;
assign idq_fill_bht_0  = idq_fill_seq ? 2'b0 : if_bht_0_eff;
assign idq_fill_bht_1  = idq_fill_seq ? 2'b0 : if_bht_1_eff;
assign idq_fill_bht_idx_0 = idq_fill_seq ? 12'b0 : if_bht_idx_0_eff;
assign idq_fill_bht_idx_1 = idq_fill_seq ? 12'b0 : if_bht_idx_1_eff;
assign idq_fill_ptgt_0 = idq_fill_seq ? 32'b0 : if_tgt_0_eff;
assign idq_fill_ptgt_1 = idq_fill_seq ? 32'b0 : if_tgt_1_eff;

assign idq_fill_pl_0 = {idq_fill_pc_0, idq_fill_inst_0, idq_fill_excp_0,
                        idq_fill_pred_0, idq_fill_bht_0, idq_fill_bht_idx_0,
                        idq_fill_ptgt_0};
assign idq_fill_pl_1 = {idq_fill_pc_1, idq_fill_inst_1, idq_fill_excp_1,
                        idq_fill_pred_1, idq_fill_bht_1, idq_fill_bht_idx_1,
                        idq_fill_ptgt_1};

assign idq_shift_pl_0 = (idq_deq == 2'd0) ? idq_pl_0 :
                        (idq_deq == 2'd1) ? idq_pl_1 : {IDP_W{1'b0}};
assign idq_shift_pl_1 = (idq_deq == 2'd0) ? idq_pl_1 : {IDP_W{1'b0}};
assign idq_shift_v0   = (idq_deq == 2'd0) ? cur_valid_0[ID] :
                        (idq_deq == 2'd1) ? cur_valid_1[ID] : 1'b0;
assign idq_shift_v1   = (idq_deq == 2'd0) ? cur_valid_1[ID] : 1'b0;

assign idq_next_valid_0 = (idq_tail == 2'd0) ? idq_fill_0 : idq_shift_v0;
assign idq_next_valid_1 = (idq_tail == 2'd0) ? idq_fill_1 : idq_shift_v1;

always @(posedge clk) begin
    if (reset) begin
        idq_pl_0 <= {IDP_W{1'b0}};
        idq_pl_1 <= {IDP_W{1'b0}};
    end
    else begin
        idq_pl_0 <= idq_fill_0 ? idq_fill_pl_0 : idq_shift_pl_0;
        idq_pl_1 <= idq_fill_1 ? idq_fill_pl_1 : idq_shift_pl_1;
    end
end

// ===========================================================================
// IS queue (3 slots): forwarding + execute + issue
// ---------------------------------------------------------------------------
// Occupancy is always compacted (lane0, then lane1, then the storage slot).
// is_deq is the number of instructions that leave to MEM this cycle; the ID
// side may refill the freed tail with 0/1/2 decoded bundles.
// ===========================================================================
assign is_occ = {1'b0, cur_valid_0[IS]} + {1'b0, cur_valid_1[IS]}
              + {1'b0, cur_valid_2[IS]};
assign is_deq = {1'b0, id_issue_0} + {1'b0, id_issue_1} + {1'b0, id_inject};
assign is_tail = is_occ - is_deq;
assign is_free = 2'd3 - is_tail;
// the IS queue can take at most the whole ID occupancy (1 or 2)
assign idq_deq = (idq_occ == 2'd0 || is_free == 2'd0) ? 2'd0 :
                 (idq_occ == 2'd2 && is_free >= 2'd2) ? 2'd2 : 2'd1;

assign is_fill = (idq_deq != 2'd0);

// decoded bundle + RF operand sample handed over from ID
wire [ISP_W-1:0] idq_ispl_0, idq_ispl_1;
assign idq_ispl_0 = {1'b0, idq_pc_0, (idq_excp_0 | idq_d0_excp), idq_pred_0,
                     idq_bht_0, idq_bht_idx_0, idq_ptgt_0,
                     idq_d0_alu_op, idq_d0_md_op, idq_d0_src1_used, idq_d0_src2_used,
                     idq_d0_src1_is_pc, idq_d0_src2_is_imm, idq_d0_csr_mask_ones,
                     idq_d0_imm, idq_d0_raddr1, idq_d0_raddr2,
                     idq_rdata1_0, idq_rdata2_0, idq_d0_gr_we, idq_d0_dest,
                     idq_d0_res_mem, idq_d0_mem_we, idq_d0_mem_en, idq_d0_mem_zext,
                     idq_d0_mem_size, idq_d0_csr_num, idq_d0_csr_ctl,
                     idq_d0_tlb_op, idq_d0_invtlb_op, idq_d0_cacop, idq_d0_cacop_code,
                     idq_d0_br_is, idq_d0_br_cond, idq_d0_br_base_rj, idq_d0_br_call,
                     idq_d0_br_ret, idq_d0_br_op, idq_d0_br_offs,
                     idq_d0_alu_only, idq_d0_slot1_legal, idq_d0_alu_mul,
                     1'b0, 32'b0, 1'b0, 32'b0};
assign idq_ispl_1 = {1'b0, idq_pc_1, (idq_excp_1 | idq_d1_excp), idq_pred_1,
                     idq_bht_1, idq_bht_idx_1, idq_ptgt_1,
                     idq_d1_alu_op, idq_d1_md_op, idq_d1_src1_used, idq_d1_src2_used,
                     idq_d1_src1_is_pc, idq_d1_src2_is_imm, idq_d1_csr_mask_ones,
                     idq_d1_imm, idq_d1_raddr1, idq_d1_raddr2,
                     idq_rdata1_1, idq_rdata2_1, idq_d1_gr_we, idq_d1_dest,
                     idq_d1_res_mem, idq_d1_mem_we, idq_d1_mem_en, idq_d1_mem_zext,
                     idq_d1_mem_size, idq_d1_csr_num, idq_d1_csr_ctl,
                     idq_d1_tlb_op, idq_d1_invtlb_op, idq_d1_cacop, idq_d1_cacop_code,
                     idq_d1_br_is, idq_d1_br_cond, idq_d1_br_base_rj, idq_d1_br_call,
                     idq_d1_br_ret, idq_d1_br_op, idq_d1_br_offs,
                     idq_d1_alu_only, idq_d1_slot1_legal, idq_d1_alu_mul,
                     1'b0, 32'b0, 1'b0, 32'b0};
assign is_fill_pl_0 = idq_ispl_0;
assign is_fill_pl_1 = idq_ispl_1;

assign is_shift_pl_0 = (is_deq == 2'd0) ? is_pl_0_upd :
                       (is_deq == 2'd1) ? is_pl_1_upd : is_pl_2_upd;
assign is_shift_pl_1 = (is_deq == 2'd0) ? is_pl_1_upd :
                       (is_deq == 2'd1) ? is_pl_2_upd : {ISP_W{1'b0}};
assign is_shift_pl_2 = (is_deq == 2'd0) ? is_pl_2_upd : {ISP_W{1'b0}};
assign is_shift_valid = {cur_valid_2[IS], cur_valid_1[IS], cur_valid_0[IS]} >> is_deq;
wire is_shift_v0 = is_shift_valid[0];
wire is_shift_v1 = is_shift_valid[1];
wire is_shift_v2 = is_shift_valid[2];

assign is_next_valid_0 = (is_tail == 2'd0) ? (idq_deq != 2'd0) : is_shift_v0;
assign is_next_valid_1 = (is_tail == 2'd0) ? (idq_deq == 2'd2) :
                         (is_tail == 2'd1) ? (idq_deq != 2'd0) : is_shift_v1;
assign is_next_valid_2 = (is_tail == 2'd0) ? 1'b0 :
                         (is_tail == 2'd1) ? (idq_deq == 2'd2) :
                         (is_tail == 2'd2) ? (idq_deq == 2'd1) : is_shift_v2;

always @(posedge clk) begin
    if (reset) begin
        is_pl_0 <= {ISP_W{1'b0}};
        is_pl_1 <= {ISP_W{1'b0}};
        is_pl_2 <= {ISP_W{1'b0}};
    end
    else begin
        case (is_tail)
            2'd0: begin
                is_pl_0 <= (idq_deq != 2'd0) ? is_fill_pl_0 : is_shift_pl_0;
                is_pl_1 <= (idq_deq == 2'd2) ? is_fill_pl_1 : is_shift_pl_1;
                is_pl_2 <= is_shift_pl_2;
            end
            2'd1: begin
                is_pl_0 <= is_shift_pl_0;
                is_pl_1 <= (idq_deq != 2'd0) ? is_fill_pl_0 : is_shift_pl_1;
                is_pl_2 <= (idq_deq == 2'd2) ? is_fill_pl_1 : is_shift_pl_2;
            end
            2'd2: begin
                is_pl_0 <= is_shift_pl_0;
                is_pl_1 <= is_shift_pl_1;
                is_pl_2 <= (idq_deq == 2'd1) ? is_fill_pl_0 : is_shift_pl_2;
            end
            default: begin
                is_pl_0 <= is_shift_pl_0;
                is_pl_1 <= is_shift_pl_1;
                is_pl_2 <= is_shift_pl_2;
            end
        endcase
    end
end

// ===========================================================================
// mul/div unit position flags: born in ID, used in MEM
// ===========================================================================

assign cur_mul_pos_0 = mul_pos_0 & ~ flush[MEM];
assign cur_mul_pos_1 = mul_pos_1 & ~ flush[MEM];
assign cur_div_pos_0 = div_pos_0 & ~ flush[MEM];

assign next_mul_pos_0 = (id_issue_0 & (| id_md_op_0[2:0])) | (~allow[MEM] & cur_mul_pos_0);
assign next_mul_pos_1 = (id_issue_1 & (| id_md_op_1[2:0]))
                      | (~allow[MEM] & cur_valid_1[MEM] & cur_mul_pos_1 & ~ slot1_mem_early);
assign next_div_pos_0 = (id_issue_0 & (| id_md_op_0[6:3])) | (~allow[MEM] & cur_div_pos_0);

always @(posedge clk) begin
    if (reset) begin
        mul_pos_0 <= 1'b0;
        mul_pos_1 <= 1'b0;
        div_pos_0 <= 1'b0;
    end
    else begin
        mul_pos_0 <= next_mul_pos_0;
        mul_pos_1 <= next_mul_pos_1;
        div_pos_0 <= next_div_pos_0;
    end
end

// ===========================================================================
// ID: two full decoders (slot 0 / slot 1) + RF read addresses
// ===========================================================================
decode_full u_dec_id0(
    .inst          (idq_inst_0),
    .alu_op        (idq_d0_alu_op),
    .md_op         (idq_d0_md_op),
    .src1_used     (idq_d0_src1_used),
    .src2_used     (idq_d0_src2_used),
    .src1_is_pc    (idq_d0_src1_is_pc),
    .src2_is_imm   (idq_d0_src2_is_imm),
    .csr_mask_ones (idq_d0_csr_mask_ones),
    .imm           (idq_d0_imm),
    .rf_raddr1     (idq_d0_raddr1),
    .rf_raddr2     (idq_d0_raddr2),
    .gr_we         (idq_d0_gr_we),
    .dest          (idq_d0_dest),
    .res_from_mem  (idq_d0_res_mem),
    .mem_we        (idq_d0_mem_we),
    .mem_en        (idq_d0_mem_en),
    .mem_zext      (idq_d0_mem_zext),
    .mem_size      (idq_d0_mem_size),
    .csr_num       (idq_d0_csr_num),
    .csr_ctl       (idq_d0_csr_ctl),
    .tlb_op        (idq_d0_tlb_op),
    .invtlb_op     (idq_d0_invtlb_op),
    .cacop         (idq_d0_cacop),
    .cacop_code    (idq_d0_cacop_code),
    .excp_decode   (idq_d0_excp),
    .br_is         (idq_d0_br_is),
    .br_cond       (idq_d0_br_cond),
    .br_base_is_rj (idq_d0_br_base_rj),
    .br_call       (idq_d0_br_call),
    .br_ret        (idq_d0_br_ret),
    .br_op         (idq_d0_br_op),
    .br_offs       (idq_d0_br_offs),
    .alu_only      (idq_d0_alu_only),
    .slot1_legal   (idq_d0_slot1_legal),
    .alu_mul       (idq_d0_alu_mul)
);

decode_full u_dec_id1(
    .inst          (idq_inst_1),
    .alu_op        (idq_d1_alu_op),
    .md_op         (idq_d1_md_op),
    .src1_used     (idq_d1_src1_used),
    .src2_used     (idq_d1_src2_used),
    .src1_is_pc    (idq_d1_src1_is_pc),
    .src2_is_imm   (idq_d1_src2_is_imm),
    .csr_mask_ones (idq_d1_csr_mask_ones),
    .imm           (idq_d1_imm),
    .rf_raddr1     (idq_d1_raddr1),
    .rf_raddr2     (idq_d1_raddr2),
    .gr_we         (idq_d1_gr_we),
    .dest          (idq_d1_dest),
    .res_from_mem  (idq_d1_res_mem),
    .mem_we        (idq_d1_mem_we),
    .mem_en        (idq_d1_mem_en),
    .mem_zext      (idq_d1_mem_zext),
    .mem_size      (idq_d1_mem_size),
    .csr_num       (idq_d1_csr_num),
    .csr_ctl       (idq_d1_csr_ctl),
    .tlb_op        (idq_d1_tlb_op),
    .invtlb_op     (idq_d1_invtlb_op),
    .cacop         (idq_d1_cacop),
    .cacop_code    (idq_d1_cacop_code),
    .excp_decode   (idq_d1_excp),
    .br_is         (idq_d1_br_is),
    .br_cond       (idq_d1_br_cond),
    .br_base_is_rj (idq_d1_br_base_rj),
    .br_call       (idq_d1_br_call),
    .br_ret        (idq_d1_br_ret),
    .br_op         (idq_d1_br_op),
    .br_offs       (idq_d1_br_offs),
    .alu_only      (idq_d1_alu_only),
    .slot1_legal   (idq_d1_slot1_legal),
    .alu_mul       (idq_d1_alu_mul)
);

// ===========================================================================
// IS: unpack the two executing slots and derive the old id_* names
// ===========================================================================
wire [31:0] is_pc_0, is_pc_1;
wire [12:0] is_excp_0, is_excp_1;
wire        pred_id_0, pred_id_1;
wire [ 1:0] bht_id_0, bht_id_1;
wire [12:0] id_excp_cause_1 = is_excp_1;
// compatibility alias used by the local co-issue testbench
wire [12:0] excp_id_1 = is_excp_1;
wire [11:0] bht_idx_id_0, bht_idx_id_1;
wire [31:0] pred_tgt_id_0, pred_tgt_id_1;

assign is_pc_0 = is_pl_0[ISP_PC_H:ISP_PC_L];
assign is_pc_1 = is_pl_1[ISP_PC_H:ISP_PC_L];
assign is_excp_0 = is_pl_0[ISP_EXCP_H:ISP_EXCP_L];
assign is_excp_1 = is_pl_1[ISP_EXCP_H:ISP_EXCP_L];
assign pred_id_0 = is_pl_0[ISP_PRED_H:ISP_PRED_L];
assign pred_id_1 = is_pl_1[ISP_PRED_H:ISP_PRED_L];
assign bht_id_0  = is_pl_0[ISP_BHT_H:ISP_BHT_L];
assign bht_id_1  = is_pl_1[ISP_BHT_H:ISP_BHT_L];
assign bht_idx_id_0 = is_pl_0[ISP_BHTIDX_H:ISP_BHTIDX_L];
assign bht_idx_id_1 = is_pl_1[ISP_BHTIDX_H:ISP_BHTIDX_L];
assign pred_tgt_id_0 = is_pl_0[ISP_PTGT_H:ISP_PTGT_L];
assign pred_tgt_id_1 = is_pl_1[ISP_PTGT_H:ISP_PTGT_L];

assign id_alu_op_0 = is_pl_0[ISP_ALU_OP_H:ISP_ALU_OP_L];
assign id_md_op_0  = is_pl_0[ISP_MD_OP_H:ISP_MD_OP_L];
assign id_src1_used_0 = is_pl_0[ISP_S1_USED_H:ISP_S1_USED_L];
assign id_src2_used_0 = is_pl_0[ISP_S2_USED_H:ISP_S2_USED_L];
assign id_src1_is_pc_0  = is_pl_0[ISP_S1_PC_H:ISP_S1_PC_L];
assign id_src2_is_imm_0 = is_pl_0[ISP_S2_IMM_H:ISP_S2_IMM_L];
assign id_csr_mask_ones_0 = is_pl_0[ISP_MASK_ONES_H:ISP_MASK_ONES_L];
assign id_imm_0 = is_pl_0[ISP_IMM_H:ISP_IMM_L];
assign id_rf_raddr1_0 = is_pl_0[ISP_RADDR1_H:ISP_RADDR1_L];
assign id_rf_raddr2_0 = is_pl_0[ISP_RADDR2_H:ISP_RADDR2_L];
assign id_rf_rdata1_0 = is_pl_0[ISP_RDATA1_H:ISP_RDATA1_L];
assign id_rf_rdata2_0 = is_pl_0[ISP_RDATA2_H:ISP_RDATA2_L];
assign id_gr_we_0 = is_pl_0[ISP_GR_WE_H:ISP_GR_WE_L];
assign id_dest_0  = is_pl_0[ISP_DEST_H:ISP_DEST_L];
assign id_res_from_mem_0 = is_pl_0[ISP_RES_MEM_H:ISP_RES_MEM_L];
assign id_mem_we_0   = is_pl_0[ISP_MEM_WE_H:ISP_MEM_WE_L];
assign id_mem_en_0   = is_pl_0[ISP_MEM_EN_H:ISP_MEM_EN_L];
assign id_mem_zext_0 = is_pl_0[ISP_MEM_ZEXT_H:ISP_MEM_ZEXT_L];
assign id_mem_size_0 = is_pl_0[ISP_MEM_SIZE_H:ISP_MEM_SIZE_L];
assign id_csr_num_0  = is_pl_0[ISP_CSR_NUM_H:ISP_CSR_NUM_L];
assign id_tlb_op_0   = is_pl_0[ISP_TLB_OP_H:ISP_TLB_OP_L];
assign id_invtlb_op_0= is_pl_0[ISP_INVTLB_OP_H:ISP_INVTLB_OP_L];
assign id_cacop_0    = is_pl_0[ISP_CACOP_H:ISP_CACOP_L];
assign id_cacop_code_0 = is_pl_0[ISP_CACOP_CODE_H:ISP_CACOP_CODE_L];
assign id_excp_cause_0 = is_excp_0;
assign id_csr_ctl_0 = is_pl_0[ISP_CSR_CTL_H:ISP_CSR_CTL_L]
                    | ((| id_excp_cause_0) ? (10'h1 << CSR_EXCP) : 10'h0);
assign id_csr_block_0 = id_csr_ctl_0[CSR_SER];
assign id_alu_only_0 = is_pl_0[ISP_ALU_ONLY_H:ISP_ALU_ONLY_L] & ~ (| id_excp_cause_0);
assign id_br_is_0   = is_pl_0[ISP_BR_IS_H:ISP_BR_IS_L];
assign id_br_cond_0 = is_pl_0[ISP_BR_COND_H:ISP_BR_COND_L];
assign id_br_call_0 = is_pl_0[ISP_BR_CALL_H:ISP_BR_CALL_L];
assign id_br_ret_0  = is_pl_0[ISP_BR_RET_H:ISP_BR_RET_L];
assign id_br_op_0   = is_pl_0[ISP_BR_OP_H:ISP_BR_OP_L];
assign id_br_offs_0 = is_pl_0[ISP_BR_OFFS_H:ISP_BR_OFFS_L];
assign id_br_type_0 = id_br_call_0 ? BP_CALL :
                      id_br_ret_0  ? BP_RET  :
                      id_br_cond_0 ? BP_COND : BP_UNC;

assign id_alu_op_1 = is_pl_1[ISP_ALU_OP_H:ISP_ALU_OP_L];
assign id_md_op_1  = is_pl_1[ISP_MD_OP_H:ISP_MD_OP_L];
assign id_src1_used_1 = is_pl_1[ISP_S1_USED_H:ISP_S1_USED_L];
assign id_src2_used_1 = is_pl_1[ISP_S2_USED_H:ISP_S2_USED_L];
assign id_src1_is_pc_1  = is_pl_1[ISP_S1_PC_H:ISP_S1_PC_L];
assign id_src2_is_imm_1 = is_pl_1[ISP_S2_IMM_H:ISP_S2_IMM_L];
assign id_imm_1 = is_pl_1[ISP_IMM_H:ISP_IMM_L];
assign id_rf_raddr1_1 = is_pl_1[ISP_RADDR1_H:ISP_RADDR1_L];
assign id_rf_raddr2_1 = is_pl_1[ISP_RADDR2_H:ISP_RADDR2_L];
assign id_rf_rdata1_1 = is_pl_1[ISP_RDATA1_H:ISP_RDATA1_L];
assign id_rf_rdata2_1 = is_pl_1[ISP_RDATA2_H:ISP_RDATA2_L];
assign id_gr_we_1 = is_pl_1[ISP_GR_WE_H:ISP_GR_WE_L];
assign id_dest_1  = is_pl_1[ISP_DEST_H:ISP_DEST_L];
assign id_is_br_1 = is_pl_1[ISP_BR_IS_H:ISP_BR_IS_L];
assign id_br_cond_1 = is_pl_1[ISP_BR_COND_H:ISP_BR_COND_L];
assign id_br_call_1 = is_pl_1[ISP_BR_CALL_H:ISP_BR_CALL_L];
assign id_br_ret_1  = is_pl_1[ISP_BR_RET_H:ISP_BR_RET_L];
assign id_br_op_1   = is_pl_1[ISP_BR_OP_H:ISP_BR_OP_L];
assign id_br_offs_1 = is_pl_1[ISP_BR_OFFS_H:ISP_BR_OFFS_L];
assign id_br_type_1 = id_br_call_1 ? BP_CALL :
                      id_br_ret_1  ? BP_RET  :
                      id_br_cond_1 ? BP_COND : BP_UNC;
assign id_legal_1 = is_pl_1[ISP_LEGAL1_H:ISP_LEGAL1_L]
                  & ~ (is_pl_1[ISP_ALU_MUL_H:ISP_ALU_MUL_L] & pred_id_1);

// slot-1 co-issue qualification
assign slot1_br_ok = ~ (id_br_is_0 | pred_id_0);
assign id_issue_1_ok = DUAL_EN
                     & id_legal_1
                     & ~ (id_is_br_1 & ~ slot1_br_ok)
                     & ~ id_fw_pending_1
                     & ~ premem_excp_0
                     & ~ id_csr_block_0;


// ===========================================================================
// ID: branch units (slot 0 / slot 1)
// ===========================================================================
// b / bl / jirl are unconditional: they use the br unit's JIRL (taken) bit,
// so the target is built by the same base+offs adder as the conditional
// branches.  b/bl use pc + i26<<2; jirl uses rj + i16<<2.
assign id_br_base_0  = is_pl_0[ISP_BR_BASE_RJ_H:ISP_BR_BASE_RJ_L] ? id_fw1_data_0 : is_pc_0;
// raw valid: using cur_valid here would make br_miss -> flush -> cur_valid a
// combinational loop.  The only registered redirect that can kill the branch is
// wb_flush, so gate on that.
wire id_br_sent_0, id_br_sent_1, id_br_sent_2;
assign id_br_sent_0 = is_pl_0[ISP_BR_SENT_H:ISP_BR_SENT_L];
assign id_br_sent_1 = is_pl_1[ISP_BR_SENT_H:ISP_BR_SENT_L];
assign id_br_sent_2 = is_pl_2[ISP_BR_SENT_H:ISP_BR_SENT_L];
assign id_br_valid_0   = valid_0[IS] & ~ id_br_sent_0 & ~ id_fw_pending_0
                       & ~ csr_ser_busy & ~ wb_flush;

// slot 1 branch unit: same resolution as slot 0, one slot over.  Resolve as
// early as the operands allow (even when the pair cannot issue yet) so the
// wrong-path fetch is killed as soon as possible; br_pend_took/br_pend_shift
// keep the redirect from eating a branch that is still sitting in ID.
assign id_br_base_1  = is_pl_1[ISP_BR_BASE_RJ_H:ISP_BR_BASE_RJ_L] ? id_fw1_data_1 : is_pc_1;
assign id_br_valid_1 = valid_1[IS] & ~ id_br_sent_1 & ~ id_fw_pending_1 & slot1_br_ok
                     & ~ csr_ser_busy & ~ wb_flush & ~ br_miss_id_0;

// slot 2 branch unit: the storage slot may hold a branch/jump too.  It only
// runs when neither older IS slot carries a branch/jump marker (and no older
// redirect is being produced this cycle), so there is only ever one redirect.
wire [31:0] is_pc_2;
wire        pred_id_2;
wire [ 1:0] bht_id_2;
wire [11:0] bht_idx_id_2;
wire [31:0] pred_tgt_id_2;
wire        id_br_is_2, id_br_cond_2, id_br_call_2, id_br_ret_2;
wire        id_br_base_is_rj_2;
wire [ 6:0] id_br_op_2;
wire [31:0] id_br_offs_2, id_br_base_2;
wire [ 1:0] id_br_type_2;
wire        id_br_valid_2, id_br_resolve_2;
wire [ 1:0] id_bht_new_2;
wire        br_taken_id_2, br_miss_id_2;
wire [31:0] br_target_id_2, br_redir_pc_id_2;

assign is_pc_2    = is_pl_2[ISP_PC_H:ISP_PC_L];
assign pred_id_2  = is_pl_2[ISP_PRED_H:ISP_PRED_L];
assign bht_id_2   = is_pl_2[ISP_BHT_H:ISP_BHT_L];
assign bht_idx_id_2 = is_pl_2[ISP_BHTIDX_H:ISP_BHTIDX_L];
assign pred_tgt_id_2 = is_pl_2[ISP_PTGT_H:ISP_PTGT_L];
assign id_br_is_2   = is_pl_2[ISP_BR_IS_H:ISP_BR_IS_L];
assign id_br_cond_2 = is_pl_2[ISP_BR_COND_H:ISP_BR_COND_L];
assign id_br_call_2 = is_pl_2[ISP_BR_CALL_H:ISP_BR_CALL_L];
assign id_br_ret_2  = is_pl_2[ISP_BR_RET_H:ISP_BR_RET_L];
assign id_br_op_2   = is_pl_2[ISP_BR_OP_H:ISP_BR_OP_L];
assign id_br_offs_2 = is_pl_2[ISP_BR_OFFS_H:ISP_BR_OFFS_L];
assign id_br_base_2 = is_pl_2[ISP_BR_BASE_RJ_H:ISP_BR_BASE_RJ_L]
                    ? is2_data1 : is_pc_2;
assign id_br_type_2 = id_br_call_2 ? BP_CALL :
                      id_br_ret_2  ? BP_RET  :
                      id_br_cond_2 ? BP_COND : BP_UNC;

wire slot2_br_ok;
assign slot2_br_ok = ~ (id_br_is_0 | id_is_br_1 | br_miss_id_0 | br_miss_id_1
                      | csr_ser_busy | wb_flush);
assign id_br_valid_2 = valid_2[IS] & ~ id_br_sent_2 & ~ is2_pend1 & ~ is2_pend2
                     & slot2_br_ok;
assign id_br_resolve_2 = id_br_valid_2 & id_br_is_2;
assign id_bht_new_2 = br_taken_id_2
                    ? ((bht_id_2 == 2'b11) ? 2'b11 : bht_id_2 + 2'b01)
                    : ((bht_id_2 == 2'b00) ? 2'b00 : bht_id_2 - 2'b01);

br u_br_2(
    .src1       (is2_data1      ),
    .src2       (is2_data2      ),
    .base       (id_br_base_2   ),
    .offs       (id_br_offs_2   ),
    .br_op      (id_br_op_2     ),
    .valid      (id_br_valid_2  ),
    .pred       (pred_id_2      ),
    .pred_tgt   (pred_tgt_id_2  ),
    .taken      (br_taken_id_2  ),
    .target     (br_target_id_2 ),
    .miss       (br_miss_id_2   ),
    .redir_pc   (br_redir_pc_id_2)
);

br u_br_0(
    .src1       (id_fw1_data_0  ),
    .src2       (id_fw2_data_0  ),
    .base       (id_br_base_0   ),
    .offs       (id_br_offs_0   ),
    .br_op      (id_br_op_0     ),
    .valid      (id_br_valid_0  ),
    .pred       (pred_id_0      ),
    .pred_tgt   (pred_tgt_id_0  ),
    .taken      (br_taken_id_0  ),
    .target     (br_target_id_0 ),
    .miss       (br_miss_id_0   ),
    .redir_pc   (br_redir_pc_id_0)
);

br u_br_1(
    .src1       (id_fw1_data_1  ),
    .src2       (id_fw2_data_1  ),
    .base       (id_br_base_1   ),
    .offs       (id_br_offs_1   ),
    .br_op      (id_br_op_1     ),
    .valid      (id_br_valid_1  ),
    .pred       (pred_id_1      ),
    .pred_tgt   (pred_tgt_id_1  ),
    .taken      (br_taken_id_1  ),
    .target     (br_target_id_1 ),
    .miss       (br_miss_id_1   ),
    .redir_pc   (br_redir_pc_id_1)
);

// ===========================================================================
// ID: branch predictor update
// ---------------------------------------------------------------------------
//   The BTB/BHT is written when the branch really resolves: the entry learns
//   the target / type, the counter at the saved gshare index steps by the real
//   direction, and a conditional branch shifts its real direction into the
//   GHR.  A prediction miss on a non-branch writes valid=0 for that entry.
//   The prediction that was made at the branch's own fetch is carried along in
//   the ID slot; a disagreement kills the wrong-path fetch and redirects
//   (taken -> target, not taken -> pc + 4).
// ===========================================================================
assign id_br_resolve_0 = id_br_valid_0 & id_br_is_0;
assign id_bht_new_0    = br_taken_id_0
                       ? ((bht_id_0 == 2'b11) ? 2'b11 : bht_id_0 + 2'b01)
                       : ((bht_id_0 == 2'b00) ? 2'b00 : bht_id_0 - 2'b01);

assign id_br_resolve_1 = id_br_valid_1 & id_is_br_1;
assign id_bht_new_1    = br_taken_id_1
                       ? ((bht_id_1 == 2'b11) ? 2'b11 : bht_id_1 + 2'b01)
                       : ((bht_id_1 == 2'b00) ? 2'b00 : bht_id_1 - 2'b01);

// one writer per cycle: slot 0 wins.  A resolved branch writes its entry
// (valid=1, target/type, and for a conditional branch BHT+GHR).  A prediction
// miss on a *non-branch* writes the same index with wr_is_br=0, which only
// clears that entry's valid bit.  This replaces the global flush: a stale BTB
// line is repaired when the instruction behind that VA is fetched and the
// prediction turns out to be wrong, regardless of page-table changes.
assign bp_wr_s0    = id_br_resolve_0 | (br_miss_id_0 & ~ id_br_is_0);
assign bp_wr_s1    = id_br_resolve_1 | (br_miss_id_1 & ~ id_is_br_1);
assign bp_wr_s2    = id_br_resolve_2 | (br_miss_id_2 & ~ id_br_is_2);
assign bp_wr_en_id    = bp_wr_s0 | bp_wr_s1 | bp_wr_s2;
assign bp_wr_is_br_id = bp_wr_s0 ? id_br_resolve_0 :
                        bp_wr_s1 ? id_br_resolve_1 : id_br_resolve_2;
assign bp_wr_pc_id    = bp_wr_s0 ? is_pc_0 :
                        bp_wr_s1 ? is_pc_1 : is_pc_2;
assign bp_wr_type_id  = bp_wr_s0 ? (id_br_resolve_0 ? id_br_type_0 : BP_UNC)
                      : bp_wr_s1 ? (id_br_resolve_1 ? id_br_type_1 : BP_UNC)
                      :             (id_br_resolve_2 ? id_br_type_2 : BP_UNC);
assign bp_wr_tgt_id   = bp_wr_s0 ? br_target_id_0 :
                        bp_wr_s1 ? br_target_id_1 : br_target_id_2;
assign bp_wr_bht_id   = bp_wr_s0 ? id_bht_new_0 :
                        bp_wr_s1 ? id_bht_new_1 : id_bht_new_2;
// gshare: write the counter at the index saved when this branch was fetched.
// BHT and GHR only update for wr_is_br=1 (real conditional branch); a
// non-branch clear has wr_type=0, so it never touches them.  The update enable
// is computed inside bp from wr_en & wr_type & wr_is_br.
assign bp_wr_bht_idx_id = bp_wr_s0 ? bht_idx_id_0 :
                          bp_wr_s1 ? bht_idx_id_1 : bht_idx_id_2;
assign bp_wr_taken_id   = bp_wr_s0 ? br_taken_id_0 :
                          bp_wr_s1 ? br_taken_id_1 : br_taken_id_2;


bp u_bp(
    .clk       (clk                     ),
    .reset     (reset                   ),
    .preif_va  (nextpc                  ),
    .allow     (allow[IF]               ),
    .pred      ({if_pred_1, if_pred_0}  ),
    .bht_0     (if_bht_0                ),
    .bht_1     (if_bht_1                ),
    .bht_idx_0 (if_bht_idx_0            ),
    .bht_idx_1 (if_bht_idx_1            ),
    .tgt_0     (if_tgt_0                ),
    .tgt_1     (if_tgt_1                ),
    .wr_en     (bp_wr_en_id             ),
    .wr_pc     (bp_wr_pc_id             ),
    .wr_is_br  (bp_wr_is_br_id          ),
    .wr_type   (bp_wr_type_id           ),
    .wr_target (bp_wr_tgt_id            ),
    .wr_bht    (bp_wr_bht_id            ),
    .wr_bht_idx(bp_wr_bht_idx_id        ),
    .wr_taken  (bp_wr_taken_id          )
);


// ===========================================================================
// IS: forwarding (MEM / WB -> IS) + sticky operands
// ---------------------------------------------------------------------------
// The ID stage sampled the RF.  By the time the instruction is in IS its
// producer may be in MEM, in WB, or already gone.  IS therefore has two
// forwarding sources, MEM and WB (the WB source also carries the CSR write).
// If IS is held (MEM stall, CSR serialization, waiting for a load), the value
// would disappear when the producer leaves WB, so every IS slot freezes a
// resolved operand in a sticky register the first cycle it is available.
// ===========================================================================
// fw_valid_mem_*: this MEM slot holds a result ready to hand to IS.  Only a
// plain ALU result qualifies; load / mul / div / CSR wait for WB.
assign fw_valid_mem_0 = ~ mem_en_0 & ~ csr_ctl_0[MEM][CSR_WB] & ~ mul_pos_0 & ~ div_pos_0;
assign fw_data_mem_0  = alu_result_mem_0;
assign fw_valid_mem_1 = ~ mul_pos_1;            // slot 1 is ALU/branch or mul
assign fw_data_mem_1  = alu_result_mem_1;

// CSR serialization state: set when the CSR instruction enters MEM, cleared
// when it leaves WB (or is flushed out of MEM).  Issue is blocked while it is
// set; the WB forwarding source captures the CSR value into the consumer's
// sticky operand before the CSR instruction has left WB.
always @(posedge clk) begin
    if (reset | flush[MEM])                             csr_ser_busy <= 1'b0;
    else if (id_issue_0 & id_csr_ctl_0[CSR_SER])        csr_ser_busy <= 1'b1;
    else if (valid_0[WB] & csr_ctl_0[WB][CSR_SER])      csr_ser_busy <= 1'b0;
end

// sticky operand fields currently held by the two executing slots
wire        id_st1_v_0 = is_pl_0[ISP_ST1_V_H:ISP_ST1_V_L];
wire [31:0] id_st1_d_0 = is_pl_0[ISP_ST1_D_H:ISP_ST1_D_L];
wire        id_st2_v_0 = is_pl_0[ISP_ST2_V_H:ISP_ST2_V_L];
wire [31:0] id_st2_d_0 = is_pl_0[ISP_ST2_D_H:ISP_ST2_D_L];
wire        id_st1_v_1 = is_pl_1[ISP_ST1_V_H:ISP_ST1_V_L];
wire [31:0] id_st1_d_1 = is_pl_1[ISP_ST1_D_H:ISP_ST1_D_L];
wire        id_st2_v_1 = is_pl_1[ISP_ST2_V_H:ISP_ST2_V_L];
wire [31:0] id_st2_d_1 = is_pl_1[ISP_ST2_D_H:ISP_ST2_D_L];

// WB forwarding hits (slot1 is the younger write of a pair; CSR is slot 0)
wire id_fw1_hit_wb_slot1_0, id_fw1_hit_wb_slot0_0, id_fw1_hit_wb_csr_0;
wire id_fw2_hit_wb_slot1_0, id_fw2_hit_wb_slot0_0, id_fw2_hit_wb_csr_0;
wire id_fw1_hit_wb_slot1_1, id_fw1_hit_wb_slot0_1, id_fw1_hit_wb_csr_1;
wire id_fw2_hit_wb_slot1_1, id_fw2_hit_wb_slot0_1, id_fw2_hit_wb_csr_1;
wire id_fw1_sel_wb_slot1_0, id_fw1_sel_wb_slot0_0, id_fw1_sel_wb_csr_0;
wire id_fw2_sel_wb_slot1_0, id_fw2_sel_wb_slot0_0, id_fw2_sel_wb_csr_0;
wire id_fw1_sel_wb_slot1_1, id_fw1_sel_wb_slot0_1, id_fw1_sel_wb_csr_1;
wire id_fw2_sel_wb_slot1_1, id_fw2_sel_wb_slot0_1, id_fw2_sel_wb_csr_1;
wire [31:0] fw_data_wb_s1, fw_data_wb_s0, fw_data_wb_csr;
assign fw_data_wb_s1  = rf_wdata_1;
assign fw_data_wb_s0  = rf_wdata_0;
assign fw_data_wb_csr = rf_wdata_csr;

// ------------------------------------------------------------------ slot 0
// source 1
assign id_fw1_hit_mem_slot1_0 = valid_1[MEM] & gr_we_1[MEM] & id_src1_used_0
                       & (id_rf_raddr1_0 != 5'd0) & (id_rf_raddr1_0 == dest_1[MEM]);
assign id_fw1_hit_mem_slot0_0 = valid_0[MEM] & gr_we_0[MEM] & id_src1_used_0
                       & (id_rf_raddr1_0 != 5'd0) & (id_rf_raddr1_0 == dest_0[MEM])
                       & ~ waw_kill_0_mem;
assign id_fw1_hit_wb_slot1_0  = rf_we_1 & id_src1_used_0
                       & (id_rf_raddr1_0 != 5'd0) & (id_rf_raddr1_0 == rf_waddr_1);
assign id_fw1_hit_wb_slot0_0  = rf_we_0 & id_src1_used_0
                       & (id_rf_raddr1_0 != 5'd0) & (id_rf_raddr1_0 == rf_waddr_0);
assign id_fw1_hit_wb_csr_0    = rf_we_csr & id_src1_used_0
                       & (id_rf_raddr1_0 != 5'd0) & (id_rf_raddr1_0 == rf_waddr_0);

assign id_fw1_sel_mem_slot1_0 = id_fw1_hit_mem_slot1_0;
assign id_fw1_sel_mem_slot0_0 = ~ id_fw1_hit_mem_slot1_0 & id_fw1_hit_mem_slot0_0;
assign id_fw1_sel_wb_slot1_0  = ~ id_fw1_hit_mem_slot1_0 & ~ id_fw1_hit_mem_slot0_0
                              & id_fw1_hit_wb_slot1_0;
assign id_fw1_sel_wb_slot0_0  = ~ id_fw1_hit_mem_slot1_0 & ~ id_fw1_hit_mem_slot0_0
                              & ~ id_fw1_hit_wb_slot1_0 & id_fw1_hit_wb_slot0_0;
assign id_fw1_sel_wb_csr_0    = ~ id_fw1_hit_mem_slot1_0 & ~ id_fw1_hit_mem_slot0_0
                              & ~ id_fw1_hit_wb_slot1_0 & ~ id_fw1_hit_wb_slot0_0
                              & id_fw1_hit_wb_csr_0;
assign id_fw1_sel_rf_0        = ~ id_fw1_hit_mem_slot1_0 & ~ id_fw1_hit_mem_slot0_0
                              & ~ id_fw1_hit_wb_slot1_0 & ~ id_fw1_hit_wb_slot0_0
                              & ~ id_fw1_hit_wb_csr_0;

assign id_fw1_pend_0   = ~ id_st1_v_0 &
                       ( (id_fw1_sel_mem_slot1_0 & ~ fw_valid_mem_1)
                       | (id_fw1_sel_mem_slot0_0 & ~ fw_valid_mem_0) );
assign id_fw1_data_0   = id_st1_v_0 ? id_st1_d_0 :
                         ({32{id_fw1_sel_mem_slot1_0}} & fw_data_mem_1) |
                         ({32{id_fw1_sel_mem_slot0_0}} & fw_data_mem_0) |
                         ({32{id_fw1_sel_wb_slot1_0}}  & fw_data_wb_s1) |
                         ({32{id_fw1_sel_wb_slot0_0}}  & fw_data_wb_s0) |
                         ({32{id_fw1_sel_wb_csr_0}}    & fw_data_wb_csr) |
                         ({32{id_fw1_sel_rf_0}}        & id_rf_rdata1_0);

// slot 0, source 2
assign id_fw2_hit_mem_slot1_0 = valid_1[MEM] & gr_we_1[MEM] & id_src2_used_0
                       & (id_rf_raddr2_0 != 5'd0) & (id_rf_raddr2_0 == dest_1[MEM]);
assign id_fw2_hit_mem_slot0_0 = valid_0[MEM] & gr_we_0[MEM] & id_src2_used_0
                       & (id_rf_raddr2_0 != 5'd0) & (id_rf_raddr2_0 == dest_0[MEM])
                       & ~ waw_kill_0_mem;
assign id_fw2_hit_wb_slot1_0  = rf_we_1 & id_src2_used_0
                       & (id_rf_raddr2_0 != 5'd0) & (id_rf_raddr2_0 == rf_waddr_1);
assign id_fw2_hit_wb_slot0_0  = rf_we_0 & id_src2_used_0
                       & (id_rf_raddr2_0 != 5'd0) & (id_rf_raddr2_0 == rf_waddr_0);
assign id_fw2_hit_wb_csr_0    = rf_we_csr & id_src2_used_0
                       & (id_rf_raddr2_0 != 5'd0) & (id_rf_raddr2_0 == rf_waddr_0);

assign id_fw2_sel_mem_slot1_0 = id_fw2_hit_mem_slot1_0;
assign id_fw2_sel_mem_slot0_0 = ~ id_fw2_hit_mem_slot1_0 & id_fw2_hit_mem_slot0_0;
assign id_fw2_sel_wb_slot1_0  = ~ id_fw2_hit_mem_slot1_0 & ~ id_fw2_hit_mem_slot0_0
                              & id_fw2_hit_wb_slot1_0;
assign id_fw2_sel_wb_slot0_0  = ~ id_fw2_hit_mem_slot1_0 & ~ id_fw2_hit_mem_slot0_0
                              & ~ id_fw2_hit_wb_slot1_0 & id_fw2_hit_wb_slot0_0;
assign id_fw2_sel_wb_csr_0    = ~ id_fw2_hit_mem_slot1_0 & ~ id_fw2_hit_mem_slot0_0
                              & ~ id_fw2_hit_wb_slot1_0 & ~ id_fw2_hit_wb_slot0_0
                              & id_fw2_hit_wb_csr_0;
assign id_fw2_sel_rf_0        = ~ id_fw2_hit_mem_slot1_0 & ~ id_fw2_hit_mem_slot0_0
                              & ~ id_fw2_hit_wb_slot1_0 & ~ id_fw2_hit_wb_slot0_0
                              & ~ id_fw2_hit_wb_csr_0;

assign id_fw2_pend_0   = ~ id_st2_v_0 &
                       ( (id_fw2_sel_mem_slot1_0 & ~ fw_valid_mem_1)
                       | (id_fw2_sel_mem_slot0_0 & ~ fw_valid_mem_0) );
assign id_fw2_data_0   = id_st2_v_0 ? id_st2_d_0 :
                         ({32{id_fw2_sel_mem_slot1_0}} & fw_data_mem_1) |
                         ({32{id_fw2_sel_mem_slot0_0}} & fw_data_mem_0) |
                         ({32{id_fw2_sel_wb_slot1_0}}  & fw_data_wb_s1) |
                         ({32{id_fw2_sel_wb_slot0_0}}  & fw_data_wb_s0) |
                         ({32{id_fw2_sel_wb_csr_0}}    & fw_data_wb_csr) |
                         ({32{id_fw2_sel_rf_0}}        & id_rf_rdata2_0);

assign id_fw_pending_0 = id_fw1_pend_0 | id_fw2_pend_0;

// ------------------------------------------------------------------ slot 1
// slot 1 additionally sees the older slot 0 of the same IS queue (registered
// ALU result: fw_valid_id_0/fw_data_id_0).
assign id_fw1_hit_id_slot0_1 = valid_0[IS] & id_gr_we_0 & id_src1_used_1
                            & (id_dest_0 != 5'd0) & (id_rf_raddr1_1 == id_dest_0);
assign id_fw1_hit_mem_slot1_1 = valid_1[MEM] & gr_we_1[MEM] & id_src1_used_1
                       & (id_rf_raddr1_1 != 5'd0) & (id_rf_raddr1_1 == dest_1[MEM]);
assign id_fw1_hit_mem_slot0_1 = valid_0[MEM] & gr_we_0[MEM] & id_src1_used_1
                       & (id_rf_raddr1_1 != 5'd0) & (id_rf_raddr1_1 == dest_0[MEM])
                       & ~ waw_kill_0_mem;
assign id_fw1_hit_wb_slot1_1  = rf_we_1 & id_src1_used_1
                       & (id_rf_raddr1_1 != 5'd0) & (id_rf_raddr1_1 == rf_waddr_1);
assign id_fw1_hit_wb_slot0_1  = rf_we_0 & id_src1_used_1
                       & (id_rf_raddr1_1 != 5'd0) & (id_rf_raddr1_1 == rf_waddr_0);
assign id_fw1_hit_wb_csr_1    = rf_we_csr & id_src1_used_1
                       & (id_rf_raddr1_1 != 5'd0) & (id_rf_raddr1_1 == rf_waddr_0);

assign id_fw1_sel_id_slot0_1  = id_fw1_hit_id_slot0_1;
assign id_fw1_sel_mem_slot1_1 = ~ id_fw1_hit_id_slot0_1 & id_fw1_hit_mem_slot1_1;
assign id_fw1_sel_mem_slot0_1 = ~ id_fw1_hit_id_slot0_1 & ~ id_fw1_hit_mem_slot1_1
                              & id_fw1_hit_mem_slot0_1;
assign id_fw1_sel_wb_slot1_1  = ~ id_fw1_hit_id_slot0_1 & ~ id_fw1_hit_mem_slot1_1
                              & ~ id_fw1_hit_mem_slot0_1 & id_fw1_hit_wb_slot1_1;
assign id_fw1_sel_wb_slot0_1  = ~ id_fw1_hit_id_slot0_1 & ~ id_fw1_hit_mem_slot1_1
                              & ~ id_fw1_hit_mem_slot0_1 & ~ id_fw1_hit_wb_slot1_1
                              & id_fw1_hit_wb_slot0_1;
assign id_fw1_sel_wb_csr_1    = ~ id_fw1_hit_id_slot0_1 & ~ id_fw1_hit_mem_slot1_1
                              & ~ id_fw1_hit_mem_slot0_1 & ~ id_fw1_hit_wb_slot1_1
                              & ~ id_fw1_hit_wb_slot0_1 & id_fw1_hit_wb_csr_1;
assign id_fw1_sel_rf_1        = ~ id_fw1_hit_id_slot0_1 & ~ id_fw1_hit_mem_slot1_1
                              & ~ id_fw1_hit_mem_slot0_1 & ~ id_fw1_hit_wb_slot1_1
                              & ~ id_fw1_hit_wb_slot0_1 & ~ id_fw1_hit_wb_csr_1;

assign id_fw1_pend_1   = ~ id_st1_v_1 &
                       ( (id_fw1_sel_id_slot0_1  & ~ fw_valid_id_0)
                       | (id_fw1_sel_mem_slot1_1 & ~ fw_valid_mem_1)
                       | (id_fw1_sel_mem_slot0_1 & ~ fw_valid_mem_0) );
assign id_fw1_data_1   = id_st1_v_1 ? id_st1_d_1 :
                         ({32{id_fw1_sel_id_slot0_1 }} & fw_data_id_0 ) |
                         ({32{id_fw1_sel_mem_slot1_1}} & fw_data_mem_1) |
                         ({32{id_fw1_sel_mem_slot0_1}} & fw_data_mem_0) |
                         ({32{id_fw1_sel_wb_slot1_1}}  & fw_data_wb_s1) |
                         ({32{id_fw1_sel_wb_slot0_1}}  & fw_data_wb_s0) |
                         ({32{id_fw1_sel_wb_csr_1}}    & fw_data_wb_csr) |
                         ({32{id_fw1_sel_rf_1}}        & id_rf_rdata1_1);

// slot 1, source 2
assign id_fw2_hit_id_slot0_1 = valid_0[IS] & id_gr_we_0 & id_src2_used_1
                            & (id_dest_0 != 5'd0) & (id_rf_raddr2_1 == id_dest_0);
assign id_fw2_hit_mem_slot1_1 = valid_1[MEM] & gr_we_1[MEM] & id_src2_used_1
                       & (id_rf_raddr2_1 != 5'd0) & (id_rf_raddr2_1 == dest_1[MEM]);
assign id_fw2_hit_mem_slot0_1 = valid_0[MEM] & gr_we_0[MEM] & id_src2_used_1
                       & (id_rf_raddr2_1 != 5'd0) & (id_rf_raddr2_1 == dest_0[MEM])
                       & ~ waw_kill_0_mem;
assign id_fw2_hit_wb_slot1_1  = rf_we_1 & id_src2_used_1
                       & (id_rf_raddr2_1 != 5'd0) & (id_rf_raddr2_1 == rf_waddr_1);
assign id_fw2_hit_wb_slot0_1  = rf_we_0 & id_src2_used_1
                       & (id_rf_raddr2_1 != 5'd0) & (id_rf_raddr2_1 == rf_waddr_0);
assign id_fw2_hit_wb_csr_1    = rf_we_csr & id_src2_used_1
                       & (id_rf_raddr2_1 != 5'd0) & (id_rf_raddr2_1 == rf_waddr_0);

assign id_fw2_sel_id_slot0_1  = id_fw2_hit_id_slot0_1;
assign id_fw2_sel_mem_slot1_1 = ~ id_fw2_hit_id_slot0_1 & id_fw2_hit_mem_slot1_1;
assign id_fw2_sel_mem_slot0_1 = ~ id_fw2_hit_id_slot0_1 & ~ id_fw2_hit_mem_slot1_1
                              & id_fw2_hit_mem_slot0_1;
assign id_fw2_sel_wb_slot1_1  = ~ id_fw2_hit_id_slot0_1 & ~ id_fw2_hit_mem_slot1_1
                              & ~ id_fw2_hit_mem_slot0_1 & id_fw2_hit_wb_slot1_1;
assign id_fw2_sel_wb_slot0_1  = ~ id_fw2_hit_id_slot0_1 & ~ id_fw2_hit_mem_slot1_1
                              & ~ id_fw2_hit_mem_slot0_1 & ~ id_fw2_hit_wb_slot1_1
                              & id_fw2_hit_wb_slot0_1;
assign id_fw2_sel_wb_csr_1    = ~ id_fw2_hit_id_slot0_1 & ~ id_fw2_hit_mem_slot1_1
                              & ~ id_fw2_hit_mem_slot0_1 & ~ id_fw2_hit_wb_slot1_1
                              & ~ id_fw2_hit_wb_slot0_1 & id_fw2_hit_wb_csr_1;
assign id_fw2_sel_rf_1        = ~ id_fw2_hit_id_slot0_1 & ~ id_fw2_hit_mem_slot1_1
                              & ~ id_fw2_hit_mem_slot0_1 & ~ id_fw2_hit_wb_slot1_1
                              & ~ id_fw2_hit_wb_slot0_1 & ~ id_fw2_hit_wb_csr_1;

assign id_fw2_pend_1   = ~ id_st2_v_1 &
                       ( (id_fw2_sel_id_slot0_1  & ~ fw_valid_id_0)
                       | (id_fw2_sel_mem_slot1_1 & ~ fw_valid_mem_1)
                       | (id_fw2_sel_mem_slot0_1 & ~ fw_valid_mem_0) );
assign id_fw2_data_1   = id_st2_v_1 ? id_st2_d_1 :
                         ({32{id_fw2_sel_id_slot0_1 }} & fw_data_id_0 ) |
                         ({32{id_fw2_sel_mem_slot1_1}} & fw_data_mem_1) |
                         ({32{id_fw2_sel_mem_slot0_1}} & fw_data_mem_0) |
                         ({32{id_fw2_sel_wb_slot1_1}}  & fw_data_wb_s1) |
                         ({32{id_fw2_sel_wb_slot0_1}}  & fw_data_wb_s0) |
                         ({32{id_fw2_sel_wb_csr_1}}    & fw_data_wb_csr) |
                         ({32{id_fw2_sel_rf_1}}        & id_rf_rdata2_1);

assign id_fw_pending_1 = id_fw1_pend_1 | id_fw2_pend_1;

// slot 0 -> slot 1 registered ALU short-circuit.  Cleared when slot 0 leaves
// the IS queue; loaded once slot 0 has completely resolved and is staying.
always @(posedge clk) begin
    if (reset) fw_valid_id_0 <= 1'b0;
    else if (id_issue_0 | id_inject) fw_valid_id_0 <= 1'b0;
    else fw_valid_id_0 <= ~ id_fw_pending_0 & ~ id_mem_en_0
                        & ~ id_csr_ctl_0[CSR_WB] & ~ (| id_md_op_0) & valid_0[IS];
end

always @(posedge clk) begin
    fw_data_id_0 <= alu_result_id_0;
end

// New sticky values: freeze an operand once it is resolved and the slot stays.
wire        id_st1_v_new_0, id_st2_v_new_0, id_st1_v_new_1, id_st2_v_new_1;
wire [31:0] id_st1_d_new_0, id_st2_d_new_0, id_st1_d_new_1, id_st2_d_new_1;
assign id_st1_v_new_0 = id_st1_v_0 | (cur_valid_0[IS] & ~ id_fw1_pend_0);
assign id_st2_v_new_0 = id_st2_v_0 | (cur_valid_0[IS] & ~ id_fw2_pend_0);
assign id_st1_d_new_0 = id_st1_v_0 ? id_st1_d_0 : id_fw1_data_0;
assign id_st2_d_new_0 = id_st2_v_0 ? id_st2_d_0 : id_fw2_data_0;
assign id_st1_v_new_1 = id_st1_v_1 | (cur_valid_1[IS] & ~ id_fw1_pend_1);
assign id_st2_v_new_1 = id_st2_v_1 | (cur_valid_1[IS] & ~ id_fw2_pend_1);
assign id_st1_d_new_1 = id_st1_v_1 ? id_st1_d_1 : id_fw1_data_1;
assign id_st2_d_new_1 = id_st2_v_1 ? id_st2_d_1 : id_fw2_data_1;


// ------------------------------------------------------------------ slot 2
// The storage slot is not executed yet, but its RF sample can go stale while
// it waits behind slot 0/1.  It therefore resolves/freezes its operands too.
// While the producer is still in slot 0/1 we simply mark pending (the value
// will be forwarded from MEM/WB once the producer leaves IS).
wire        is2_s1_used, is2_s2_used;
wire [ 4:0] is2_raddr1, is2_raddr2;
wire        is2_st1_v, is2_st2_v;
wire [31:0] is2_st1_d, is2_st2_d;
assign is2_s1_used = is_pl_2[ISP_S1_USED_H:ISP_S1_USED_L];
assign is2_s2_used = is_pl_2[ISP_S2_USED_H:ISP_S2_USED_L];
assign is2_raddr1  = is_pl_2[ISP_RADDR1_H:ISP_RADDR1_L];
assign is2_raddr2  = is_pl_2[ISP_RADDR2_H:ISP_RADDR2_L];
assign is2_st1_v   = is_pl_2[ISP_ST1_V_H:ISP_ST1_V_L];
assign is2_st1_d   = is_pl_2[ISP_ST1_D_H:ISP_ST1_D_L];
assign is2_st2_v   = is_pl_2[ISP_ST2_V_H:ISP_ST2_V_L];
assign is2_st2_d   = is_pl_2[ISP_ST2_D_H:ISP_ST2_D_L];

// same-stage producers (still in IS): presence alone holds the value
wire is2_hit_is1_0, is2_hit_is0_0, is2_hit_mem1_0, is2_hit_mem0_0;
wire is2_hit_wb1_0, is2_hit_wb0_0, is2_hit_csr_0;
wire is2_hit_is1_1, is2_hit_is0_1, is2_hit_mem1_1, is2_hit_mem0_1;
wire is2_hit_wb1_1, is2_hit_wb0_1, is2_hit_csr_1;
assign is2_hit_is1_0 = valid_1[IS] & id_gr_we_1 & is2_s1_used
                     & (is2_raddr1 != 5'd0) & (is2_raddr1 == id_dest_1);
assign is2_hit_is0_0 = valid_0[IS] & id_gr_we_0 & is2_s1_used
                     & (is2_raddr1 != 5'd0) & (is2_raddr1 == id_dest_0);
assign is2_hit_mem1_0 = valid_1[MEM] & gr_we_1[MEM] & is2_s1_used
                     & (is2_raddr1 != 5'd0) & (is2_raddr1 == dest_1[MEM]);
assign is2_hit_mem0_0 = valid_0[MEM] & gr_we_0[MEM] & is2_s1_used
                     & (is2_raddr1 != 5'd0) & (is2_raddr1 == dest_0[MEM]) & ~ waw_kill_0_mem;
assign is2_hit_wb1_0 = rf_we_1 & is2_s1_used
                     & (is2_raddr1 != 5'd0) & (is2_raddr1 == rf_waddr_1);
assign is2_hit_wb0_0 = rf_we_0 & is2_s1_used
                     & (is2_raddr1 != 5'd0) & (is2_raddr1 == rf_waddr_0);
assign is2_hit_csr_0 = rf_we_csr & is2_s1_used
                     & (is2_raddr1 != 5'd0) & (is2_raddr1 == rf_waddr_0);

assign is2_hit_is1_1 = valid_1[IS] & id_gr_we_1 & is2_s2_used
                     & (is2_raddr2 != 5'd0) & (is2_raddr2 == id_dest_1);
assign is2_hit_is0_1 = valid_0[IS] & id_gr_we_0 & is2_s2_used
                     & (is2_raddr2 != 5'd0) & (is2_raddr2 == id_dest_0);
assign is2_hit_mem1_1 = valid_1[MEM] & gr_we_1[MEM] & is2_s2_used
                     & (is2_raddr2 != 5'd0) & (is2_raddr2 == dest_1[MEM]);
assign is2_hit_mem0_1 = valid_0[MEM] & gr_we_0[MEM] & is2_s2_used
                     & (is2_raddr2 != 5'd0) & (is2_raddr2 == dest_0[MEM]) & ~ waw_kill_0_mem;
assign is2_hit_wb1_1 = rf_we_1 & is2_s2_used
                     & (is2_raddr2 != 5'd0) & (is2_raddr2 == rf_waddr_1);
assign is2_hit_wb0_1 = rf_we_0 & is2_s2_used
                     & (is2_raddr2 != 5'd0) & (is2_raddr2 == rf_waddr_0);
assign is2_hit_csr_1 = rf_we_csr & is2_s2_used
                     & (is2_raddr2 != 5'd0) & (is2_raddr2 == rf_waddr_0);

wire        is2_pend1, is2_pend2;
wire [31:0] is2_data1, is2_data2;
// a MEM/WB hit supplies data; a same-stage hit only holds
wire is2_sel_mem1_0 = is2_hit_mem1_0;
wire is2_sel_mem0_0 = ~ is2_hit_mem1_0 & is2_hit_mem0_0;
wire is2_sel_wb1_0  = ~ is2_hit_mem1_0 & ~ is2_hit_mem0_0 & is2_hit_wb1_0;
wire is2_sel_wb0_0  = ~ is2_hit_mem1_0 & ~ is2_hit_mem0_0 & ~ is2_hit_wb1_0 & is2_hit_wb0_0;
wire is2_sel_csr_0  = ~ is2_hit_mem1_0 & ~ is2_hit_mem0_0 & ~ is2_hit_wb1_0 & ~ is2_hit_wb0_0 & is2_hit_csr_0;
wire is2_sel_rf_0   = ~ (is2_hit_mem1_0 | is2_hit_mem0_0 | is2_hit_wb1_0 | is2_hit_wb0_0 | is2_hit_csr_0);
wire is2_sel_mem1_1 = is2_hit_mem1_1;
wire is2_sel_mem0_1 = ~ is2_hit_mem1_1 & is2_hit_mem0_1;
wire is2_sel_wb1_1  = ~ is2_hit_mem1_1 & ~ is2_hit_mem0_1 & is2_hit_wb1_1;
wire is2_sel_wb0_1  = ~ is2_hit_mem1_1 & ~ is2_hit_mem0_1 & ~ is2_hit_wb1_1 & is2_hit_wb0_1;
wire is2_sel_csr_1  = ~ is2_hit_mem1_1 & ~ is2_hit_mem0_1 & ~ is2_hit_wb1_1 & ~ is2_hit_wb0_1 & is2_hit_csr_1;
wire is2_sel_rf_1   = ~ (is2_hit_mem1_1 | is2_hit_mem0_1 | is2_hit_wb1_1 | is2_hit_wb0_1 | is2_hit_csr_1);

wire is2_hold1 = is2_hit_is0_0 | is2_hit_is1_0;
wire is2_hold2 = is2_hit_is0_1 | is2_hit_is1_1;
assign is2_pend1 = ~ is2_st1_v &
                 ( is2_hold1
                 | (is2_sel_mem1_0 & ~ fw_valid_mem_1)
                 | (is2_sel_mem0_0 & ~ fw_valid_mem_0) );
assign is2_pend2 = ~ is2_st2_v &
                 ( is2_hold2
                 | (is2_sel_mem1_1 & ~ fw_valid_mem_1)
                 | (is2_sel_mem0_1 & ~ fw_valid_mem_0) );
assign is2_data1 = is2_st1_v ? is2_st1_d :
                   ({32{is2_sel_mem1_0}} & fw_data_mem_1) |
                   ({32{is2_sel_mem0_0}} & fw_data_mem_0) |
                   ({32{is2_sel_wb1_0}}  & fw_data_wb_s1) |
                   ({32{is2_sel_wb0_0}}  & fw_data_wb_s0) |
                   ({32{is2_sel_csr_0}}  & fw_data_wb_csr) |
                   ({32{is2_sel_rf_0}}   & is_pl_2[ISP_RDATA1_H:ISP_RDATA1_L]);
assign is2_data2 = is2_st2_v ? is2_st2_d :
                   ({32{is2_sel_mem1_1}} & fw_data_mem_1) |
                   ({32{is2_sel_mem0_1}} & fw_data_mem_0) |
                   ({32{is2_sel_wb1_1}}  & fw_data_wb_s1) |
                   ({32{is2_sel_wb0_1}}  & fw_data_wb_s0) |
                   ({32{is2_sel_csr_1}}  & fw_data_wb_csr) |
                   ({32{is2_sel_rf_1}}   & is_pl_2[ISP_RDATA2_H:ISP_RDATA2_L]);
wire is2_st1_v_new = is2_st1_v | (cur_valid_2[IS] & ~ is2_pend1);
wire is2_st2_v_new = is2_st2_v | (cur_valid_2[IS] & ~ is2_pend2);
wire [31:0] is2_st1_d_new = is2_st1_v ? is2_st1_d : is2_data1;
wire [31:0] is2_st2_d_new = is2_st2_v ? is2_st2_d : is2_data2;

// replace only the four sticky fields; everything else shifts unchanged
wire id_br_sent_new_0 = id_br_sent_0 | id_br_valid_0;
wire id_br_sent_new_1 = id_br_sent_1 | id_br_valid_1;
wire id_br_sent_new_2 = id_br_sent_2 | id_br_valid_2;
assign is_pl_0_upd = {id_br_sent_new_0, is_pl_0[ISP_W-2:ISP_ST1_V_H+1],
                      id_st1_v_new_0, id_st1_d_new_0,
                      id_st2_v_new_0, id_st2_d_new_0};
assign is_pl_1_upd = {id_br_sent_new_1, is_pl_1[ISP_W-2:ISP_ST1_V_H+1],
                      id_st1_v_new_1, id_st1_d_new_1,
                      id_st2_v_new_1, id_st2_d_new_1};
assign is_pl_2_upd = {id_br_sent_new_2, is_pl_2[ISP_W-2:ISP_ST1_V_H+1],
                      is2_st1_v_new, is2_st1_d_new,
                      is2_st2_v_new, is2_st2_d_new};

// ID datapath: the operands are already resolved by the ID forwarding network
assign id_src1_0 = id_src1_is_pc_0  ? is_pc_0 : id_fw1_data_0;
assign id_src2_0 = id_src2_is_imm_0 ? id_imm_0 : id_fw2_data_0;
assign id_src1_1 = id_src1_is_pc_1  ? is_pc_1 : id_fw1_data_1;
assign id_src2_1 = id_src2_is_imm_1 ? id_imm_1 : id_fw2_data_1;

// ID units: the ALU computes the result / the load-store address here, and the
// multiplier's Booth + Wallace tree collapses the product to (ws, wc) here.
// Both results are registered into MEM at the ID/MEM edge.
alu_slot0 u_alu_0(
    .alu_op                 (id_alu_op_0                ),
    .src1                   (id_src1_0                  ),
    .src2                   (id_src2_0                  ),
    .alu_result             (alu_result_id_0            ),
    .alu_result_adder_lo    (alu_result_adder_lo_id_0   )
);

alu_slot1 u_alu_1(
    .alu_op     (id_alu_op_1   ),
    .src1       (id_src1_1     ),
    .src2       (id_src2_1     ),
    .alu_result (alu_result_id_1)
);

mul u_mul_0(
    .clk    (clk            ),
    .allow  (id_issue_0     ),
    .src1   (id_src1_0      ),
    .src2   (id_src2_0      ),
    .md_op  (id_md_op_0     ),
    .result (mul_result_0   )
);

mul u_mul_1(
    .clk    (clk            ),
    .allow  (id_issue_1     ),
    .src1   (id_src1_1      ),
    .src2   (id_src2_1      ),
    .md_op  (id_md_op_1     ),
    .result (mul_result_1   )
);

// ===========================================================================
// ID -> MEM
// ===========================================================================
assign premem_ale_0   = id_mem_en_0 & ((id_mem_size_0[SIZE_HALF] &    alu_result_id_0[0]   |
                                        id_mem_size_0[SIZE_WORD] & (| alu_result_id_0[1:0])));
assign premem_int_take = int_o;
assign premem_excp_0   = premem_ale_0 | premem_int_take | id_csr_ctl_0[CSR_EXCP];
assign premem_csr_ctl_0 = id_csr_ctl_0 | (premem_excp_0 ? (10'h1 << CSR_EXCP) : 10'h0);
assign premem_excp_cause_0 = id_excp_cause_0
                           | (premem_ale_0 ? (13'h1 << EXCP_ALE) : 13'h0)
                           | (premem_int_take ? (13'h1 << EXCP_INT) : 13'h0);
// mem_pre is "the access that will enter MEM next cycle", and the mmu uses it
// to keep its state machine running even while MEM is held.
// mem_pre must mean "this access enters MEM at the next edge", exactly like the
// ID -> MEM register update (allow[MEM] = ~stall[MEM]).  The divider holds MEM
// with the mmu FSM still idle: without ~div_stall the FSM would start (and the
// dcache would be looked up / refilled) for an access that is still waiting in
// ID, using the stale mem_va of the divider (0) -- a bogus cache access that
// evicts / refills a real line with garbage.
assign premem_req   = cur_valid_0[IS] & ~ id_fw_pending_0
                    & (id_mem_en_0 | id_cacop_0) & ~ premem_excp_0
                    & ~ div_stall & ~ csr_ser_busy;

always @(posedge clk) begin
    if (allow[MEM]) begin
        pc_0[MEM]          <= is_pc_0;
        alu_result_mem_0  <= alu_result_id_0;
        md_op_mem_0       <= id_md_op_0;
        div_src1_mem      <= id_src1_0;
        div_src2_mem      <= id_src2_0;
        res_from_mem_0    <= id_res_from_mem_0;
        mem_we_0          <= id_mem_we_0;
        mem_en_0          <= id_mem_en_0;
        mem_wdata_mem_0   <= id_fw2_data_0;
        mem_size_0        <= id_mem_size_0;
        mem_zext_0        <= id_mem_zext_0;
        gr_we_0[MEM]      <= id_gr_we_0;
        dest_0[MEM]       <= id_dest_0;
        csr_num_0[MEM]    <= id_csr_num_0;
        csr_ctl_0[MEM]    <= premem_csr_ctl_0;
        tlb_op_0[MEM]     <= id_tlb_op_0;
        invtlb_op_0[MEM]  <= id_invtlb_op_0;
        cacop_0           <= id_cacop_0;
        cacop_code_0      <= id_cacop_code_0;
        excp_cause_0[MEM] <= premem_excp_cause_0;
        csr_wdata_0[MEM]  <= id_fw2_data_0;
        csr_mask_0[MEM]   <= id_csr_mask_ones_0 ? 32'hffffffff : id_fw1_data_0;
    end
    if (allow[MEM]) begin
        pc_1[MEM]         <= is_pc_1;
        alu_result_mem_1 <= alu_result_id_1;
        gr_we_1[MEM]     <= id_gr_we_1;        // b / bcc write nothing
        dest_1[MEM]      <= id_dest_1;
        cq_idx_1_mem     <= id_issue_1 ? (cq_tail + 3'd1) : 3'd0;
    end
    else if (id_inject) begin
        pc_1[MEM]         <= is_pc_0;
        alu_result_mem_1 <= alu_result_id_0;
        gr_we_1[MEM]     <= id_gr_we_0;
        dest_1[MEM]      <= id_dest_0;
        cq_idx_1_mem     <= cq_tail;
    end
    if (allow[MEM]) begin
        cq_idx_0_mem <= cq_tail;
    end
end

// ===========================================================================
// MEM
// ===========================================================================
// the address / byte lanes / store data were all computed in ID (slot 0)
assign mem_va         = alu_result_mem_0;
assign mem_cacop      = cacop_0 & valid_0[MEM] & ~ mem_excp_0;
assign mem_cacop_code = cacop_code_0;
assign mem_abort      = mem_excp_0 | flush[MEM];

assign mem_byte = mem_size_0[SIZE_BYTE];
assign mem_half = mem_size_0[SIZE_HALF];
assign mem_word = mem_size_0[SIZE_WORD];

assign st_we_byte = 4'b0001 << alu_result_mem_0[1:0];
assign st_we_half = alu_result_mem_0[1] ? 4'b1100 : 4'b0011;
assign st_we_word = 4'b1111;

assign st_we = ({4{mem_byte}} & st_we_byte) | ({4{mem_half}} & st_we_half) | ({4{mem_word}} & st_we_word);

assign mem_wstrb  = {4{mem_we_0 && valid_0[MEM] && ~ mem_excp_0}} & st_we;
assign mem_stdata = ({32{mem_byte}} & {4{mem_wdata_mem_0[ 7: 0]}}) |
                    ({32{mem_half}} & {2{mem_wdata_mem_0[15: 0]}}) |
                    ({32{mem_word}} &    mem_wdata_mem_0);

assign ld_byte = (alu_result_mem_0[1:0] == 2'd0) ? mem_rdata[ 7: 0] :
                 (alu_result_mem_0[1:0] == 2'd1) ? mem_rdata[15: 8] :
                 (alu_result_mem_0[1:0] == 2'd2) ? mem_rdata[23:16] :
                                                   mem_rdata[31:24];
assign ld_half = alu_result_mem_0[1] ? mem_rdata[31:16] : mem_rdata[15:0];

assign ld_byte_ext = mem_zext_0 ? {24'b0, ld_byte} : {{24{ld_byte[7]}}, ld_byte};
assign ld_half_ext = mem_zext_0 ? {16'b0, ld_half} : {{16{ld_half[15]}}, ld_half};

assign mem_result = ({32{mem_byte}} & ld_byte_ext)  |
                    ({32{mem_half}} & ld_half_ext)  |
                    ({32{mem_word}} & mem_rdata);

assign mem_ipe_0  = csr_ctl_0[MEM][CSR_PRIV] & (crmd_plv_o != 2'b0);
assign mem_excp_0 = (csr_ctl_0[MEM][CSR_EXCP] | mem_ipe_0 | (| mem_tlb_cause));

assign mem_csr_ctl_v    = csr_ctl_0[MEM] | ((mem_ipe_0 | (| mem_tlb_cause)) ? (10'h1 << CSR_EXCP) : 10'h0);
assign mem_excp_cause_0 = excp_cause_0[MEM]
                        | (mem_ipe_0 ? (13'h1 << EXCP_IPE) : 13'h0)
                        | mem_tlb_cause;

assign mem_tlb = (| tlb_op_0[MEM]) & ~ tlb_op_0[MEM][TLB_SRCH];

assign mem_map_wr   = csr_ctl_0[MEM][CSR_WE] & (csr_num_0[MEM] == CSR_CRMD
                                              | csr_num_0[MEM] == CSR_DMW0
                                              | csr_num_0[MEM] == CSR_DMW1
                                              | csr_num_0[MEM] == CSR_ASID);

assign mem_cacop_ic = mem_cacop & (cacop_code_0[2:0] == 3'd0) & allow[MEM];

// the mapping changed (CSR / TLB) or the icache was invalidated: the predictor
// is flushed by this, every one of them can change the code behind a va
assign mem_crmd_tlb_cacop = mem_map_wr | mem_tlb | mem_cacop_ic;

// WB redirect target, generated one stage early in MEM and registered together
// with wb_excp / wb_ertn / wb_crmd_tlb_cacop.  The IF nextpc mux therefore only
// sees registered data for every non-branch redirect source.
assign mem_redirect_tgt =
    (csr_ctl_0[MEM][CSR_ERTN] & ~ mem_excp_0) ? era_o :
    mem_excp_0 ? (mem_excp_cause_0[EXCP_TLBR] ? tlbrentry_o : eentry_o) :
    pc_0[MEM] + 32'h4;

always @(posedge clk) begin
    if (reset) begin
        wb_crmd_tlb_cacop <= 1'b0;
        wb_excp           <= 1'b0;
        wb_ertn           <= 1'b0;
        wb_excp_ertn      <= 1'b0;
        wb_redirect_tgt   <= 32'b0;
    end
    else begin
        wb_crmd_tlb_cacop <= mem_crmd_tlb_cacop & cur_valid_0[MEM];
        wb_excp           <= mem_excp_0 & cur_valid_0[MEM];
        wb_ertn           <= csr_ctl_0[MEM][CSR_ERTN] & ~ mem_excp_0 & cur_valid_0[MEM];
        wb_excp_ertn      <= (csr_ctl_0[MEM][CSR_ERTN] | mem_excp_0) & cur_valid_0[MEM];
        wb_redirect_tgt   <= mem_redirect_tgt;
    end
end

// ===========================================================================
// WB
// ===========================================================================
assign wb_flush = wb_excp_ertn | wb_crmd_tlb_cacop;

// div handshake: entirely in MEM.  The operands were latched from ID, start is
// asserted for the first MEM cycle, and MEM waits until the divider drops busy.
assign div_is_signed = md_op_mem_0[DIV_W] | md_op_mem_0[MOD_W];
assign div_is_mod    = md_op_mem_0[MOD_W] | md_op_mem_0[MOD_WU];
assign div_result    = div_is_mod ? div_rem : div_quot;
assign div_start     = cur_div_pos_0 & ~ div_started & ~ div_busy;
assign div_reset     = reset | flush[MEM];

always @(posedge clk) begin
    if (div_reset)                     div_started <= 1'b0;
    else if (div_start & ~ allow[MEM]) div_started <= 1'b1;
    else if (allow[MEM])               div_started <= 1'b0;
end

div u_div(
    .clk       (clk            ),
    .reset     (div_reset      ),
    .start     (div_start      ),
    .is_signed (div_is_signed  ),
    .src1      (div_src1_mem   ),
    .src2      (div_src2_mem   ),
    .busy      (div_busy       ),
    .done      (               ),
    .quot      (div_quot       ),
    .rem       (div_rem        )
);

// WB result mux: the ID ALU result latched at the ID/MEM edge, the mul result
// (the CPA finishes here), the div result (ready when busy drops) or the load
// data (slot 0 only).  The ALU / load values are also forwarded from MEM, while
// mul / div are only forwarded from WB (see fw_valid_mem_*).
assign result_mem_0 = ({32{cur_mul_pos_0}} & mul_result_0) |
                      ({32{cur_div_pos_0}} & div_result) |
                      ({32{~ cur_mul_pos_0 & ~ cur_div_pos_0}} &
                       (res_from_mem_0 ? mem_result : alu_result_mem_0));

assign result_mem_1 = ({32{cur_mul_pos_1}} & mul_result_1) |
                      ({32{~ cur_mul_pos_1}} & alu_result_mem_1);

// The WB payload always mirrors MEM (allow[WB] is always 1); valid_wb_* is the
// shadow of valid_mem_* (see next_valid_wb_*), so an instruction that has to
// wait in MEM is written back exactly once.
always @(posedge clk) begin
    pc_0[WB]          <= pc_0[MEM];
    pc_1[WB]          <= pc_1[MEM];
    result_wb_0      <= result_mem_0;
    result_wb_1      <= result_mem_1;
    gr_we_0[WB]      <= gr_we_0[MEM];
    gr_we_1[WB]      <= gr_we_1[MEM];
    dest_0[WB]       <= dest_0[MEM];
    dest_1[WB]       <= dest_1[MEM];
    csr_num_0[WB]    <= csr_num_0[MEM];
    csr_ctl_0[WB]    <= mem_csr_ctl_v;
    tlb_op_0[WB]     <= tlb_op_0[MEM];
    invtlb_op_0[WB]  <= invtlb_op_0[MEM];
    excp_cause_0[WB] <= mem_excp_cause_0;
    csr_wdata_0[WB]  <= csr_wdata_0[MEM];
    csr_mask_0[WB]   <= csr_mask_0[MEM];
    cq_idx_0_wb      <= cq_idx_0_mem;
    cq_idx_1_wb      <= cq_idx_1_mem;
    wb_excp_badv     <= (excp_cause_0[MEM][EXCP_ALE] | (| mem_tlb_cause))
                        ? alu_result_mem_0 : pc_0[MEM];
end

// TLBSRCH result: searched in MEM, registered into the WB cycle where the
// csr file writes TLBIDX (Index / NE).
always @(posedge clk) begin
    if (reset) begin
        tlb_srch_found_wb <= 1'b0;
        tlb_srch_index_wb <= 4'b0;
    end
    else begin
        tlb_srch_found_wb <= tlb_s1_found;
        tlb_srch_index_wb <= tlb_s1_index;
    end
end

// The write enables use the raw valid_*[WB] plus the registered wb_flush, not
// cur_valid_*[WB] / flush_slot_1_2[WB]: the RF write-first bypass is combinational into
// the ID branch compare, so rf_we must not depend on the flush vector (the
// single-issue core keeps rf_we register-only for the same reason).  The values
// are identical: cur_valid_1[WB] == valid_1[WB] & ~wb_flush.
assign rf_we_0_arch = gr_we_0[WB] && valid_0[WB] && ~ csr_ctl_0[WB][CSR_EXCP]
                    && ~ csr_ctl_0[WB][CSR_WB];
// Physical RF write: a younger WAW has already replaced the result.
assign rf_we_0    = rf_we_0_arch && ~ waw_kill_0_wb;
assign rf_waddr_0 = dest_0[WB];
assign rf_wdata_0 = result_wb_0;

// slot 1 is ALU / mul / branch.  wb_flush is raised by slot 0 of this very pair, so
// slot 1 must not commit (the WB bit of flush_slot_1_2 says the same thing).
assign rf_we_1    = gr_we_1[WB] && valid_1[WB] && ~ wb_flush;
assign rf_waddr_1 = dest_1[WB];
assign rf_wdata_1 = result_wb_1;

// CSR GPR write: same address port as the pipeline write (the address is the
// registered dest[WB]), separate data port, no write-first read bypass.  The
// forwarding networks mark it pending and never forward csr_rdata.
assign rf_we_csr    = gr_we_0[WB] && valid_0[WB] && ~ csr_ctl_0[WB][CSR_EXCP]
                    && csr_ctl_0[WB][CSR_WB];
// the CSR read value (and a timer sample) is taken in MEM and registered once
// on the way to WB, so the CSR read mux is no longer on the WB write path
assign csr_rdata_mem = csr_ctl_0[MEM][CSR_RDCNTVL] ? timer_o[31: 0] :
                       csr_ctl_0[MEM][CSR_RDCNTVH] ? timer_o[63:32] :
                                                     csr_rdata;

always @(posedge clk) begin
    csr_rdata_wb <= csr_rdata_mem;
end

assign rf_wdata_csr = csr_rdata_wb;

assign excp_ecode    = excp_cause_0[WB][EXCP_INT]  ? 6'h0 :
                       excp_cause_0[WB][EXCP_ALE]  ? 6'h9 :
                       excp_cause_0[WB][EXCP_ADEF] ? 6'h8 :
                       excp_cause_0[WB][EXCP_TLBR] ? 6'h3f :
                       excp_cause_0[WB][EXCP_PIF]  ? 6'h3 :
                       excp_cause_0[WB][EXCP_PIL]  ? 6'h1 :
                       excp_cause_0[WB][EXCP_PIS]  ? 6'h2 :
                       excp_cause_0[WB][EXCP_PPI]  ? 6'h7 :
                       excp_cause_0[WB][EXCP_PME]  ? 6'h4 :
                       excp_cause_0[WB][EXCP_IPE]  ? 6'he :
                       excp_cause_0[WB][EXCP_INE]  ? 6'hd :
                       excp_cause_0[WB][EXCP_BRK]  ? 6'hc :
                                                   6'hb;

assign excp_tlb      = excp_cause_0[WB][EXCP_TLBR] | excp_cause_0[WB][EXCP_PIF]
                     | excp_cause_0[WB][EXCP_PIL]  | excp_cause_0[WB][EXCP_PIS]
                     | excp_cause_0[WB][EXCP_PPI]  | excp_cause_0[WB][EXCP_PME];

assign excp_badv_en  = wb_excp & ~ excp_cause_0[WB][EXCP_INT]
                                & (excp_cause_0[WB][EXCP_ALE] | excp_cause_0[WB][EXCP_ADEF] | excp_tlb);

assign csr_we      = valid_0[WB] & csr_ctl_0[WB][CSR_WE] & ~ csr_ctl_0[WB][CSR_EXCP];
assign csr_raddr   = csr_num_0[MEM];
assign csr_waddr   = csr_num_0[WB];
assign csr_wdata_w = csr_wdata_0[WB];

// ===========================================================================
// va --> pa translation
// ===========================================================================
assign tlb_s0_vppn     = pc_0[IF][31:13];
assign tlb_s0_va_bit12 = pc_0[IF][12];
// TLBSRCH uses the s1 port in its MEM cycle (it has no memory access of its
// own), so the dedicated s2 search port is gone.  The search result is
// registered and written to TLBIDX in WB.
assign tlb_s1_vppn     = tlb_op_0[MEM][TLB_SRCH] ? tlbehi_vppn_o
                                                 : alu_result_mem_0[31:13];
assign tlb_s1_va_bit12 = tlb_op_0[MEM][TLB_SRCH] ? 1'b0
                                                 : alu_result_mem_0[12];

assign tlb_rd_lo0 = {4'b0, tlb_r_ppn0, 1'b0, tlb_r_g, tlb_r_mat0, tlb_r_plv0, tlb_r_d0, tlb_r_v0};
assign tlb_rd_lo1 = {4'b0, tlb_r_ppn1, 1'b0, tlb_r_g, tlb_r_mat1, tlb_r_plv1, tlb_r_d1, tlb_r_v1};

assign tlb_csr_sel = tlb_op_0[WB][TLB_SRCH] ? 2'd1 :
                     tlb_op_0[WB][TLB_RD]   ? 2'd2 : 2'd0;

assign map_mode = crmd_pg_o & ~ crmd_da_o;

assign dmw0_hit_if  = map_mode & ((crmd_plv_o == 2'd0) ? dmw0_o[0] : dmw0_o[3]) & (pc_0[IF][31:29] == dmw0_o[31:29]);
assign dmw1_hit_if  = map_mode & ((crmd_plv_o == 2'd0) ? dmw1_o[0] : dmw1_o[3]) & (pc_0[IF][31:29] == dmw1_o[31:29]);
assign dmw0_hit_mem = map_mode & ((crmd_plv_o == 2'd0) ? dmw0_o[0] : dmw0_o[3]) & (alu_result_mem_0[31:29] == dmw0_o[31:29]);
assign dmw1_hit_mem = map_mode & ((crmd_plv_o == 2'd0) ? dmw1_o[0] : dmw1_o[3]) & (alu_result_mem_0[31:29] == dmw1_o[31:29]);

// MAT of the access: the dmw window wins, then the tlb entry, and when nothing
// is translated (PG=0 or DA=1: the va *is* the pa) the CRMD DATF / DATM field
// decides.  That last case is the one the func tests run in (CRMD=0x28:
// DA=1, DATF=01 cached fetch, DATM=00 uncached data), and it is what makes the
// confreg / UART window uncached -- without it those writes sit in the dcache.
assign if_mat  = if_dmw_hit  ? (dmw0_hit_if  ? dmw0_o[5:4] : dmw1_o[5:4])
                             : (if_xlat  ? tlb_s0_mat
                                         : (map_mode ? 2'b01 : crmd_datf_o));
assign mem_mat = mem_dmw_hit ? (dmw0_hit_mem ? dmw0_o[5:4] : dmw1_o[5:4])
                             : (mem_xlat ? tlb_s1_mat
                                         : (map_mode ? 2'b01 : crmd_datm_o));

assign if_dmw_hit  = dmw0_hit_if  | dmw1_hit_if;
assign mem_dmw_hit = dmw0_hit_mem | dmw1_hit_mem;
assign if_dmw_pa   = {(dmw0_hit_if  ? dmw0_o[27:25] : dmw1_o[27:25]), pc_0[IF][28:0]};
assign mem_dmw_pa  = {(dmw0_hit_mem ? dmw0_o[27:25] : dmw1_o[27:25]), alu_result_mem_0[28:0]};

assign if_xlat  = tlb_s0_found & map_mode;
assign mem_xlat = tlb_s1_found & map_mode;

assign if_fetch_cause = (if_xlat | (~ if_dmw_hit & map_mode)) ?
                        ((map_mode & ~ if_dmw_hit & ~ tlb_s0_found)            ? (13'h1 << EXCP_TLBR) :
                         (map_mode & ~ if_dmw_hit & ~ tlb_s0_v)                ? (13'h1 << EXCP_PIF ) :
                         (map_mode & ~ if_dmw_hit & (crmd_plv_o > tlb_s0_plv)) ? (13'h1 << EXCP_PPI ) : 13'h0)
                        : 13'h0;

// a hit-class cacop (code[4:3]=2) is translated like a load, so it may raise
// the tlb exceptions; store-tag / index invalidate use the va as it is
assign mem_tlb_chk = valid_0[MEM] & (mem_en_0 | (cacop_0 & cacop_code_0[4]))
                   & ~ csr_ctl_0[MEM][CSR_EXCP];
assign mem_tlb_cause = ({13{mem_tlb_chk}} &
                        ((map_mode & ~ mem_dmw_hit & ~ tlb_s1_found)            ? (13'h1 << EXCP_TLBR) :
                        (map_mode & ~ mem_dmw_hit & ~ tlb_s1_v)                 ? (13'h1 << (mem_we_0 ? EXCP_PIS : EXCP_PIL)) :
                        (map_mode & ~ mem_dmw_hit & (crmd_plv_o > tlb_s1_plv))  ? (13'h1 << EXCP_PPI ) :
                        (map_mode & ~ mem_dmw_hit & mem_we_0 & ~ tlb_s1_d)      ? (13'h1 << EXCP_PME ) :
                                                                                   13'h0));

// ===========================================================================
// instances
// ===========================================================================
regfile u_regfile(
    .clk      (clk             ),
    .raddr1_0 (idq_d0_raddr1   ),
    .rdata1_0 (idq_rdata1_0    ),
    .raddr2_0 (idq_d0_raddr2   ),
    .rdata2_0 (idq_rdata2_0    ),
    .raddr1_1 (idq_d1_raddr1   ),
    .rdata1_1 (idq_rdata1_1    ),
    .raddr2_1 (idq_d1_raddr2   ),
    .rdata2_1 (idq_rdata2_1    ),
    .we_0     (rf_we_0       ),
    .waddr_0  (rf_waddr_0    ),
    .wdata_0  (rf_wdata_0    ),
    .we_1     (rf_we_1       ),
    .waddr_1  (rf_waddr_1    ),
    .wdata_1  (rf_wdata_1    ),
    .we_csr   (rf_we_csr     ),
    .wdata_csr(rf_wdata_csr  )
);

tlb u_tlb(
    .clk          (clk            ),
    .reset        (reset          ),

    .s0_vppn      (tlb_s0_vppn    ),
    .s0_va_bit12  (tlb_s0_va_bit12),
    .s0_asid      (asid_o         ),
    .s0_found     (tlb_s0_found   ),
    .s0_index     (               ),
    .s0_ppn       (tlb_s0_ppn     ),
    .s0_ps        (tlb_s0_ps      ),
    .s0_plv       (tlb_s0_plv     ),
    .s0_mat       (tlb_s0_mat     ),
    .s0_d         (               ),
    .s0_v         (tlb_s0_v       ),

    .s1_vppn      (tlb_s1_vppn    ),
    .s1_va_bit12  (tlb_s1_va_bit12),
    .s1_asid      (asid_o         ),
    .s1_found     (tlb_s1_found   ),
    .s1_index     (tlb_s1_index   ),
    .s1_ppn       (tlb_s1_ppn     ),
    .s1_ps        (tlb_s1_ps      ),
    .s1_plv       (tlb_s1_plv     ),
    .s1_mat       (tlb_s1_mat     ),
    .s1_d         (tlb_s1_d       ),
    .s1_v         (tlb_s1_v       ),

    .invtlb_valid (wb_tlb_inv     ),
    .invtlb_op    (invtlb_op_0[WB]),

    .we           (wb_tlb_wr      ),
    .w_index      (tlb_w_index    ),
    .w_e          (tlb_w_e        ),
    .w_vppn       (tlb_w_vppn     ),
    .w_ps         (tlbidx_ps_o    ),
    .w_asid       (tlb_w_asid     ),
    .w_g          (tlb_w_g        ),
    .w_ppn0       (tlb_w_ppn0     ),
    .w_plv0       (tlb_w_plv0     ),
    .w_mat0       (tlb_w_mat0     ),
    .w_d0         (tlb_w_d0       ),
    .w_v0         (tlb_w_v0       ),
    .w_ppn1       (tlb_w_ppn1     ),
    .w_plv1       (tlb_w_plv1     ),
    .w_mat1       (tlb_w_mat1     ),
    .w_d1         (tlb_w_d1       ),
    .w_v1         (tlb_w_v1       ),

    .r_index      (tlbidx_index_o ),
    .r_e          (tlb_r_e        ),
    .r_vppn       (tlb_r_vppn     ),
    .r_ps         (tlb_r_ps       ),
    .r_asid       (tlb_r_asid     ),
    .r_g          (tlb_r_g        ),
    .r_ppn0       (tlb_r_ppn0     ),
    .r_plv0       (tlb_r_plv0     ),
    .r_mat0       (tlb_r_mat0     ),
    .r_d0         (tlb_r_d0       ),
    .r_v0         (tlb_r_v0       ),
    .r_ppn1       (tlb_r_ppn1     ),
    .r_plv1       (tlb_r_plv1     ),
    .r_mat1       (tlb_r_mat1     ),
    .r_d1         (tlb_r_d1       ),
    .r_v1         (tlb_r_v1       )
);

csr u_csr(
    .clk             (clk               ),
    .reset           (reset             ),
    .raddr_i         (csr_raddr         ),
    .rdata_o         (csr_rdata         ),
    .we_i            (csr_we            ),
    .waddr_i         (csr_waddr         ),
    .wdata_i         (csr_wdata_w       ),
    .wmask_i         (csr_mask_0[WB]    ),
    .excp_i          (wb_excp           ),
    .excp_pc_i       (pc_0[WB]          ),
    .excp_ecode_i    (excp_ecode        ),
    .excp_esubcode_i (9'h0              ),
    .excp_badv_en_i  (excp_badv_en      ),
    .excp_badv_i     (wb_excp_badv      ),
    .excp_tlb_i      (wb_excp & excp_tlb),
    .ertn_i          (wb_ertn           ),
    .hwi_i           (8'h0              ),
    .ipi_i           (1'b0              ),
    .tlb_we_i        (wb_tlb_commit     ),
    .tlb_sel_i       (tlb_csr_sel       ),
    .tlb_srch_hit_i  (tlb_srch_found_wb ),
    .tlb_srch_index_i(tlb_srch_index_wb ),
    .tlb_rd_e_i      (tlb_r_e           ),
    .tlb_rd_vppn_i   (tlb_r_vppn        ),
    .tlb_rd_ps_i     (tlb_r_ps          ),
    .tlb_rd_asid_i   (tlb_r_asid        ),
    .tlb_rd_lo0_i    (tlb_rd_lo0        ),
    .tlb_rd_lo1_i    (tlb_rd_lo1        ),

    .tlbidx_index_o  (tlbidx_index_o),
    .tlbidx_ps_o     (tlbidx_ps_o   ),
    .tlbidx_ne_o     (tlbidx_ne_o   ),
    .tlbehi_vppn_o   (tlbehi_vppn_o ),
    .tlbelo0_o       (tlbelo0_o     ),
    .tlbelo1_o       (tlbelo1_o     ),
    .asid_o          (asid_o        ),
    .tlbrentry_o     (tlbrentry_o   ),
    .estat_ecode_o   (estat_ecode_o ),
    .crmd_da_o       (crmd_da_o     ),
    .crmd_datf_o     (crmd_datf_o   ),
    .crmd_datm_o     (crmd_datm_o   ),
    .crmd_pg_o       (crmd_pg_o     ),

    .crmd_plv_o      (crmd_plv_o   ),
    .dmw0_o          (dmw0_o       ),
    .dmw1_o          (dmw1_o       ),
    .crmd_ie_o       (             ),
    .eentry_o        (eentry_o     ),
    .era_o           (era_o        ),
    .int_o           (int_o        ),
    .timer_o         (timer_o      )
);

assign wb_tlb_commit = valid_0[WB] & (| tlb_op_0[WB]) & ~ csr_ctl_0[WB][CSR_EXCP];
assign wb_tlb_wr     = wb_tlb_commit & (tlb_op_0[WB][TLB_WR] | tlb_op_0[WB][TLB_FILL]);
assign wb_tlb_inv    = wb_tlb_commit & tlb_op_0[WB][TLB_INV];

assign tlb_w_index = tlb_op_0[WB][TLB_FILL] ? timer_o[3:0] : tlbidx_index_o;
assign tlb_w_e     = (estat_ecode_o == 6'h3f) ? 1'b1 : ~ tlbidx_ne_o;
assign tlb_w_vppn  = wb_tlb_inv ? csr_wdata_0[WB][31:13] : tlbehi_vppn_o;
assign tlb_w_asid  = wb_tlb_inv ? csr_mask_0[WB][9:0]    : asid_o;
assign tlb_w_g     = tlbelo0_o[6] & tlbelo1_o[6];
assign tlb_w_ppn0  = tlbelo0_o[27:8];
assign tlb_w_plv0  = tlbelo0_o[3:2];
assign tlb_w_mat0  = tlbelo0_o[5:4];
assign tlb_w_d0    = tlbelo0_o[1];
assign tlb_w_v0    = tlbelo0_o[0];
assign tlb_w_ppn1  = tlbelo1_o[27:8];
assign tlb_w_plv1  = tlbelo1_o[3:2];
assign tlb_w_mat1  = tlbelo1_o[5:4];
assign tlb_w_d1    = tlbelo1_o[1];
assign tlb_w_v1    = tlbelo1_o[0];

mmu u_mmu(
    .clk            (clk            ),
    .reset          (reset          ),

    .if_pre         (preif_req      ),
    .if_va          (pc_0[IF]       ),
    .if_allow       (allow[IF]      ),
    .if_pending     (if_pending     ),
    .if_seq_mode    (if_seq_mode    ),
    .if_seq_get     (if_seq_get     ),
    .if_seq_pair    (if_seq_pair    ),
    .if_rdata_0     (inst_rdata_0   ),
    .if_rdata_1     (inst_rdata_1   ),

    .mem_pre        (premem_req     ),
    .mem_va         (mem_va         ),
    .mem_wstrb      (mem_wstrb      ),
    .mem_stdata     (mem_stdata     ),
    .mem_abort      (mem_abort      ),
    .mem_allow      (allow[MEM]     ),
    .mem_pending    (mem_pending    ),
    .mem_rdata      (mem_rdata      ),

    .crmd_plv       (crmd_plv_o     ),

    .if_xlat        (if_xlat        ),
    .if_ppn         (tlb_s0_ppn     ),
    .if_ps          (tlb_s0_ps      ),
    .if_dmw_hit     (if_dmw_hit     ),
    .if_dmw_pa      (if_dmw_pa      ),
    .if_abort       (if_abort       ),
    .mem_xlat       (mem_xlat       ),
    .mem_ppn        (tlb_s1_ppn     ),
    .mem_ps         (tlb_s1_ps      ),
    .mem_dmw_hit    (mem_dmw_hit    ),
    .mem_dmw_pa     (mem_dmw_pa     ),

    .if_pre_addr        (nextpc             ),   // VIPT index, one cycle early
    // only the low half
    .mem_pre_va         (alu_result_adder_lo_id_0   ),
    .mem_cacop          (mem_cacop                  ),
    .mem_cacop_code     (mem_cacop_code             ),
    .if_mat             (if_mat                     ),
    .mem_mat            (mem_mat                    ),

    .arid           (arid           ),
    .araddr         (araddr         ),
    .arlen          (arlen          ),
    .arsize         (arsize         ),
    .arburst        (arburst        ),
    .arlock         (arlock         ),
    .arcache        (arcache        ),
    .arprot         (arprot         ),
    .arvalid        (arvalid        ),
    .arready        (arready        ),

    .rid            (rid            ),
    .rdata          (rdata          ),
    .rresp          (rresp          ),
    .rlast          (rlast          ),
    .rvalid         (rvalid         ),
    .rready         (rready         ),

    .awid           (awid           ),
    .awaddr         (awaddr         ),
    .awlen          (awlen          ),
    .awsize         (awsize         ),
    .awburst        (awburst        ),
    .awlock         (awlock         ),
    .awcache        (awcache        ),
    .awprot         (awprot         ),
    .awvalid        (awvalid        ),
    .awready        (awready        ),

    .wid            (wid            ),
    .wdata          (wdata          ),
    .wstrb          (wstrb          ),
    .wlast          (wlast          ),
    .wvalid         (wvalid         ),
    .wready         (wready         ),

    .bid            (bid            ),
    .bresp          (bresp          ),
    .bvalid         (bvalid         ),
    .bready         (bready         )
);

// ===========================================================================
// debug / trace
// ===========================================================================

// ===========================================================================
// commit queue: allocate in program order at issue, complete at WB, and
// retire in program order to the debug interface.  It stores only retirement
// metadata; it is not read by the forwarding network.
// ===========================================================================
assign cq_enq_count = {3'b0, id_issue_0} + {3'b0, id_issue_1}
                    + {3'b0, id_inject};

assign cq_head1     = cq_head + 3'd1;
assign cq_head_done = (cq_count != 0) & cq_done[cq_head];
assign cq_head1_done= (cq_count > 1) & cq_done[cq_head1];

// A WB redirect (exception / ertn / TLB / cacop) discards everything younger
// than the trigger in WB.  Branch redirects now happen in the same cycle and
// already gate the younger slot-1 issue, so they need no CQ truncation: no
// younger entry has been allocated yet.
assign cq_trunc     = wb_flush;
assign cq_trunc_idx = cq_idx_0_wb;
assign cq_trunc_tail= cq_trunc_idx + 3'd1;
assign cq_trunc_diff= cq_trunc_idx - cq_head;
assign cq_trunc_count = {1'b0, cq_trunc_diff} + 4'd1;

assign cq_retire0 = ~ cq_trunc & cq_head_done;
assign cq_retire1 = ~ cq_trunc & cq_head_done & cq_head1_done;
assign cq_retire_count = cq_retire1 ? 4'd2 :
                         cq_retire0 ? 4'd1 : 4'd0;
assign cq_used_after_retire = cq_count - cq_retire_count;

always @(posedge clk) begin
    if (reset) begin
        cq_head  <= 3'd0;
        cq_tail  <= 3'd0;
        cq_count <= 4'd0;
        for (cq_i = 0; cq_i < CQ_DEPTH; cq_i = cq_i + 1) begin
            cq_pc[cq_i]    <= 32'b0;
            cq_dest[cq_i]  <= 5'b0;
            cq_we[cq_i]    <= 1'b0;
            cq_wdata[cq_i] <= 32'b0;
            cq_done[cq_i]  <= 1'b0;
        end
    end
    else begin
        if (cq_trunc) begin
            cq_tail  <= cq_trunc_tail;
            cq_count <= cq_trunc_count;
        end
        else begin
            cq_tail  <= cq_tail + cq_enq_count[2:0];
            cq_head  <= cq_head + (cq_retire1 ? 3'd2 :
                                   cq_retire0 ? 3'd1 : 3'd0);
            cq_count <= cq_count + cq_enq_count
                      - (cq_retire1 ? 4'd2 :
                         cq_retire0 ? 4'd1 : 4'd0);
        end

        // allocation (program order: slot 0, then slot 1 / injection)
        if (id_issue_0 & ~ cq_trunc) begin
            cq_pc[cq_tail]    <= is_pc_0;
            cq_dest[cq_tail]  <= id_dest_0;
            cq_we[cq_tail]    <= 1'b0;
            cq_wdata[cq_tail] <= 32'b0;
            cq_done[cq_tail]  <= 1'b0;
        end
        if (id_issue_1 & ~ cq_trunc) begin
            cq_pc[cq_tail + 3'd1]    <= is_pc_1;
            cq_dest[cq_tail + 3'd1]  <= id_dest_1;
            cq_we[cq_tail + 3'd1]    <= 1'b0;
            cq_wdata[cq_tail + 3'd1] <= 32'b0;
            cq_done[cq_tail + 3'd1]  <= 1'b0;
        end
        if (id_inject & ~ cq_trunc) begin
            cq_pc[cq_tail]    <= is_pc_0;
            cq_dest[cq_tail]  <= id_dest_0;
            cq_we[cq_tail]    <= 1'b0;
            cq_wdata[cq_tail] <= 32'b0;
            cq_done[cq_tail]  <= 1'b0;
        end

        // completion at WB, in any order
        if (cur_valid_0[WB]) begin
            cq_done[cq_idx_0_wb]  <= 1'b1;
            // Keep the architectural write for trace/difftest even when the
            // physical RF write was suppressed by a younger WAW.
            cq_we[cq_idx_0_wb]    <= rf_we_0_arch | rf_we_csr;
            cq_wdata[cq_idx_0_wb] <= rf_we_csr ? rf_wdata_csr : rf_wdata_0;
        end
        if (cur_valid_1[WB]) begin
            cq_done[cq_idx_1_wb]  <= 1'b1;
            cq_we[cq_idx_1_wb]    <= rf_we_1;
            cq_wdata[cq_idx_1_wb] <= rf_wdata_1;
        end
    end
end

assign debug_wb_pc       = cq_retire0 ? cq_pc[cq_head] : 32'b0;
assign debug_wb_rf_we    = {4{cq_retire0 & cq_we[cq_head]}};
assign debug_wb_rf_wnum  = cq_retire0 ? cq_dest[cq_head] : 5'b0;
assign debug_wb_rf_wdata = cq_retire0 ? cq_wdata[cq_head] : 32'b0;

assign debug_wb_pc_1       = cq_retire1 ? cq_pc[cq_head1] : 32'b0;
assign debug_wb_rf_we_1    = {4{cq_retire1 & cq_we[cq_head1]}};
assign debug_wb_rf_wnum_1  = cq_retire1 ? cq_dest[cq_head1] : 5'b0;
assign debug_wb_rf_wdata_1 = cq_retire1 ? cq_wdata[cq_head1] : 32'b0;

// commit-valid (chiplab difftest / end-PC detection): the in-order retirement
// queue head, not raw WB, because slot 1 may complete ahead of slot 0.
assign debug_wb_valid      = debug_retire_valid_0;
assign debug_wb_valid_1    = debug_retire_valid_1;

// chiplab's sync_from_exp.sh patches these two internal names into the extra
// commit-valid debug ports it adds to the copied wrapper.
wire debug_retire_valid_0 = cq_retire0;
wire debug_retire_valid_1 = cq_retire1;

endmodule
