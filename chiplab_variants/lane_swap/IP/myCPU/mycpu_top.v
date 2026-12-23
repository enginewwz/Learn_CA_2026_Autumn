module mycpu_top(
    input  wire        aclk,
    input  wire        mclk,         // memory / AXI clock, 2x aclk: drives the bridge only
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
localparam MEM               = 2;
localparam WB                = 3;
localparam TOTAL_STAGE_WIDTH = 4;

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

// pc per slot, indexed by stage: pc_0[IF] is the fetch address; slot 2 only exists in ID.
reg  [31:0] pc_0 [WB:IF] /* verilator split_var */;
reg  [31:0] pc_1 [WB:ID] /* verilator split_var */;
reg  [31:0] pc_2;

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

// ID queue
reg  [31:0] inst_id_0, inst_id_1, inst_id_2;
reg  [12:0] excp_id_0, excp_id_1, excp_id_2;
// the prediction made when this instruction was fetched, carried with it
reg         pred_id_0, pred_id_1, pred_id_2;
reg  [ 1:0] bht_id_0,  bht_id_1,  bht_id_2;
reg  [11:0] bht_idx_id_0, bht_idx_id_1, bht_idx_id_2;
reg  [31:0] pred_tgt_id_0, pred_tgt_id_1, pred_tgt_id_2;
wire [ 1:0] id_deq, id_occ, id_tail;
wire        id_fill, id_fill_0, id_fill_1, id_room;
wire        id_fill_norm, id_fill_seq, id_fill_seq_pair;
wire        id_next_valid_0, id_next_valid_1, id_next_valid_2;
wire [ 2:0] id_shift_valid;
wire [31:0] id_shift_pc_0,   id_shift_pc_1,   id_shift_pc_2;
wire [31:0] id_shift_inst_0, id_shift_inst_1, id_shift_inst_2;
wire [12:0] id_shift_excp_0, id_shift_excp_1, id_shift_excp_2;
wire [31:0] id_fill_pc_0,    id_fill_pc_1;
wire [31:0] id_fill_inst_0,  id_fill_inst_1;
wire [12:0] id_fill_excp_0,  id_fill_excp_1;
wire        id_fill_pred_0,  id_fill_pred_1;
wire [ 1:0] id_fill_bht_0,   id_fill_bht_1;
wire [11:0] id_fill_bht_idx_0, id_fill_bht_idx_1;
wire [31:0] id_fill_ptgt_0,  id_fill_ptgt_1;
wire        id_shift_pred_0, id_shift_pred_1, id_shift_pred_2;
wire [ 1:0] id_shift_bht_0,  id_shift_bht_1,  id_shift_bht_2;
wire [11:0] id_shift_bht_idx_0, id_shift_bht_idx_1, id_shift_bht_idx_2;
wire [31:0] id_shift_ptgt_0, id_shift_ptgt_1, id_shift_ptgt_2;
wire        id_issue_0, id_issue_1, id_issue_1_ok;
wire        id_inject;                 // ID slot 0 ALU/MUL/branch into MEM lane 1
wire        id_inject_mul_ok, id_inject_br_ok;
wire        id_inject_mul, id_inject_br;
wire        id_alu_only_0;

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
wire        inst_cacop_0;

// ID decode, slot 1 (ALU / mul / branch) --> id_alu_mul_decoder module
wire        id_legal_1;
wire        id_is_mem_1, id_is_load_1, id_is_store_1;
wire        id_res_from_mem_1, id_mem_we_1, id_mem_en_1, id_mem_zext_1;
wire [ 2:0] id_mem_size_1;
// slot 1 can resolve a branch of its own
wire        id_is_br_1, id_br_base_is_rj_1, id_gr_we_1;
wire [ 6:0] id_br_op_1;
wire [31:0] id_br_offs_1, id_br_base_1;
wire        id_br_valid_1;
reg         id_br_sent_1;          // the slot-1 instruction already resolved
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
reg         bp_wr_en_reg, bp_wr_is_br_reg;
reg  [ 1:0] bp_wr_type_reg;
reg  [31:0] bp_wr_pc_reg, bp_wr_tgt_reg;
reg  [ 1:0] bp_wr_bht_reg;
reg  [11:0] bp_wr_bht_idx_reg;
reg         bp_wr_taken_reg;
wire        bp_wr_s0, bp_wr_s1;
// one shared branch redirect, per-slot source flags
wire        br_miss_id;
wire [11:0] id_alu_op_1;
wire [MOD_WU:0] id_md_op_1;
wire [ 4:0] id_dest_1, id_rf_raddr1_1, id_rf_raddr2_1;
wire        id_src1_used_1, id_src2_used_1, id_src1_is_pc_1, id_src2_is_imm_1;
wire [31:0] id_imm_1, id_src1_1, id_src2_1, alu_result_id_1;

// ID issue helpers
wire        id_csr_block_0;
// Lane swap: an older ALU/mul/branch may be paired with a younger load/store by
// giving the load/store the normal slot-0 memory path and moving the older
// instruction into slot 1.  The commit queue keeps program order through its
// indices; no second memory port is added.
wire        id_slot0_swap_ok;
wire        id_pair_swap_ok;
wire        id_swap_do;
wire        id_swap_mul;
reg         mem_swap, wb_swap, mem_inject_mul;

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
wire        premem_ale_1, premem_excp_1;
wire [ 9:0] premem_csr_ctl_1;
wire [12:0] premem_excp_cause_1;
wire [11:0] premem_va_lo;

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
reg         id_br_sent_0;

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
wire [TOTAL_STAGE_WIDTH-1:0] flush, flush_slot_0, flush_slot_1, flush_slot_2;
wire [TOTAL_STAGE_WIDTH-1:0] cur_valid_0, cur_valid_1, cur_valid_2;
wire [TOTAL_STAGE_WIDTH-1:0] next_valid_0, next_valid_1, next_valid_2;

// ---- flush: only slot 0 can raise one -------------------------------------
//   wb_flush      : slot 0 in WB reports an exception / ertn / tlb / cacop
//   br_pend       : a branch resolved in ID last cycle and asked for a redirect
// The branch's redirect is registered: ID no longer drives the fetch pc / the
// flush combinationally (that was the long path), it lands one cycle later.
// The BTB/BHT update is captured in the resolution cycle and written one
// cycle later as well.
reg         br_pend;                    // the redirect asked for last cycle
reg  [31:0] br_pend_tgt;                // ... and where to
reg         br_pend_took;               // the branch left ID on that cycle
reg         br_pend_1;                  // ... or from slot 1 (mutually exclusive)
reg         br_pend_shift;              // the queue shifted >= 1: slot-1 ID lane must go
reg         br_pend_inj;                // ... branch was injected into physical slot 1

// A swapped pair puts the older slot-0 branch in physical slot 1 and the
// younger slot-0 memory op in physical slot 0.  On a branch miss, kill the
// younger memory lane (physical slot 0), not the branch lane.
wire swap_branch_redirect = ~ wb_flush & br_pend & br_pend_took
                          & ~ br_pend_1 & mem_swap;
// A branch injected from ID slot 0 into physical slot 1 is also the branch
// itself, so its redirect must keep physical slot 1 and kill only younger
// instructions; the older slot-0 memory survives.
wire inject_branch_redirect = ~ wb_flush & br_pend & br_pend_took
                            & ~ br_pend_1 & br_pend_inj;
wire branch_lane1_redirect = swap_branch_redirect | inject_branch_redirect;

assign br_miss_id = br_miss_id_0 | br_miss_id_1;

always @(posedge clk) begin
    if (br_miss_id) begin
        br_pend_tgt   <= br_miss_id_1 ? br_redir_pc_id_1 : br_redir_pc_id_0;
        br_pend_1     <= br_miss_id_1;
        br_pend_took  <= br_miss_id_1 ? id_issue_1 : (id_issue_0 | id_inject_br);
        br_pend_shift <= br_miss_id_1 ? (id_issue_0 | id_inject) : 1'b1;
    end
end

always @(posedge clk) begin
    if (reset) br_pend_inj <= 1'b0;
    else       br_pend_inj <= br_miss_id & ~ br_miss_id_1 & id_inject_br;
end

always @(posedge clk) begin
    // one redirect in flight at a time; a WB redirect wins and drops it
    if (reset) br_pend <= 1'b0;
    else       br_pend <= br_miss_id & ~ wb_flush;
end

assign flush   = wb_flush ? 4'b0111 :                    // IF / ID / MEM die, WB keeps going
                 br_pend  ? (br_pend_took ? 4'b0011 :    // pair issued: IF + ID
                                            4'b0001)     // held: IF, slot 2 dies via flush_slot_2
                          : 4'b0000;

// slot 1: a slot-0 miss makes the whole lane go (it is younger than slot 0); a
// slot-1 miss keeps its own lane (the branch) and slot 2 is always behind, so
// any pending kills it.
assign flush_slot_0 = flush | {1'b0, swap_branch_redirect, 2'b00};
assign flush_slot_1 = flush | {wb_flush,
                               br_pend_took & br_pend & ~ br_pend_1
                                 & ~ branch_lane1_redirect,              // MEM
                               br_pend & (br_pend_1 ? br_pend_shift : 1'b1), // ID
                               1'b0};
assign flush_slot_2 = flush | {2'b0, br_pend, 1'b0};

assign cur_valid_0 = valid_0 & ~ flush_slot_0;
assign cur_valid_1 = valid_1 & ~ flush_slot_1;
assign cur_valid_2 = valid_2 & ~ flush_slot_2;

// ---- stall: this stage cannot advance -------------------------------------
//   IF  : the fetch has not come back / the ID queue cannot take a whole pair
//   ID/MEM : only slot 0 can hold the pipeline
assign stall[IF]  = if_pending | ~ id_room;
assign stall[ID]  = cur_valid_0[ID] & (id_fw_pending_0 | csr_ser_busy);
assign div_stall   = cur_div_pos_0 & (div_busy | ~ div_started);
assign stall[MEM] = mem_pending | div_stall;
assign stall[WB]  = 1'b0;

// ---- allow ----------------------------------------------------------------
assign allow[WB]  = 1'b1;
assign allow[MEM] = ~ stall[MEM] & allow[WB];
assign allow[ID]  = id_room;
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
        if (id_fill_seq) begin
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
assign id_issue_0 = cur_valid_0[ID] & ~ id_fw_pending_0 & ~ stall[MEM] & ~ csr_ser_busy
                  & cq_room1;
assign id_issue_1 = cur_valid_1[ID] & ~ id_fw_pending_0 & ~ stall[MEM] & id_issue_1_ok
                  & ~ csr_ser_busy & cq_room2 & id_issue_0;

// ---- controlled out-of-order lane 1 --------------------------------------
// Only when the MEM slot 0 is a load/store may lane 1 run ahead: either the
// paired slot 1 is drained to WB while slot 0 is still waiting in MEM, or an
// independent ALU/MUL/branch ID slot 0 is injected into the free lane 1.  This also
// applies to a swapped pair: its older instruction is in slot 1, advances and
// carries wb_swap, after which mem_swap clears and the remaining slot 0 is
// older than newly injected slot 1 instructions.  An older exception and any
// redirect flush stop it; for a non-swapped pair a WAW with the waiting load
// sets the kill bit that suppresses the older RF write.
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
// so difftest/trace keeps the architectural write order.  While the swap marker
// is set, slot 1 is the older instruction, so the kill is suppressed until the
// older slot-1 instruction advances and mem_swap clears.
assign waw_pair_advance = slot0_mem_mem & mem_waw_pair & slot1_advance
                        & ~ mem_excp_0 & ~ mem_swap;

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
// lane 1 (MUL and branch are handled by the injection tests below).  It must not be exceptional (including interrupts) and must not
// depend on the waiting load.  A WAW against the waiting load reaches MEM lane
// 1 and then kills the older load's RF write when it passes it.
assign id_alu_only_0 = (| id_alu_op_0) & ~ id_br_is_0 & ~ id_csr_block_0
                     & ~ id_mem_en_0 & ~ (| id_md_op_0) & ~ id_excp_cause_0;

// MUL injection includes mul.w/mulh.w/mulh.wu but not DIV/MOD.
assign id_inject_mul_ok = (| id_md_op_0[2:0])
                        & ~ (| id_md_op_0[6:3])
                        & ~ id_br_is_0
                        & ~ id_csr_block_0
                        & ~ id_mem_en_0
                        & ~ id_excp_cause_0;

// Branch injection is allowed even on a mispredict; the redirect is kept
// separate from the normal slot-0 branch by br_pend_inj below.  A branch that
// has already resolved is also allowed: it has no pending prediction update.
assign id_inject_br_ok = id_br_is_0
                       & ~ br_pend
                       & ~ id_csr_block_0
                       & ~ id_mem_en_0
                       & ~ (| id_md_op_0)
                       & ~ id_excp_cause_0;

assign id_inject = cur_valid_0[ID] & ~ id_fw_pending_0 & ~ csr_ser_busy
                 & ~ allow[MEM] & cur_valid_0[MEM] & mem_en_0
                 & ~ mem_excp_0 & ~ premem_excp_0
                 & (id_alu_only_0 | id_inject_mul_ok | id_inject_br_ok)
                 & cq_room1
                 & (~ cur_valid_1[MEM] | slot1_advance);
assign id_inject_mul = id_inject & id_inject_mul_ok;
assign id_inject_br  = id_inject & id_inject_br_ok;

// ---- next_valid -----------------------------------------------------------
// The source of the ID bit is the ID queue fill (id_next_valid_k) instead of
// cur_valid & stall
assign next_valid_0 = {cur_valid_0[MEM] & allow[MEM],                  // -> WB
                       allow[MEM] ? id_issue_0 : cur_valid_0[MEM],      // -> MEM
                       id_next_valid_0,                        // -> ID
                       allow[IF] ? 1'b1 : cur_valid_0[IF]};    // -> IF

// lane 1: independent advance/refill path.  When slot 0 is a stalled memory
// instruction, lane 1 can go to WB (slot1_advance) and an ALU/MUL/branch ID
// slot 0 can be injected into its place in the same cycle.
assign next_valid_1 = {slot1_advance,                                   // -> WB
                       id_issue_1 | id_inject
                         | (cur_valid_1[MEM] & ~ slot1_advance),        // -> MEM
                       id_next_valid_1,                                 // -> ID
                       1'b0};

// slot 2 is storage only: it never leaves ID
assign next_valid_2 = {2'b0, id_next_valid_2, 1'b0};

always @(posedge clk) begin
    if (reset) begin
        valid_0 <= 4'b0;
        valid_1 <= 4'b0;
        valid_2 <= 4'b0;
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
assign sel_cur_br   = ~ sel_wb_redir & ~ pc_redirected & br_pend;
assign sel_seq      = ~ (sel_wb_redir | pc_redirected | br_pend);

assign nextpc       = ({32{sel_wb_redir}} & wb_redirect_tgt      ) |
                      ({32{sel_br     }} & redirected_pc_reg    ) |
                      ({32{sel_cur_br }} & br_pend_tgt          ) |
                      ({32{sel_seq    }} & if_pred_nextpc       );

assign pc_redirect = br_pend | wb_excp_ertn | wb_crmd_tlb_cacop;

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
        else if (id_fill_seq) begin
            // a word of the refilling line was just handed to ID: walk pc along
            pc_0[IF]    <= pc_0[IF] + (id_fill_seq_pair ? 32'h8 : 32'h4);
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
// ID: 3-slot compacting queue
// ---------------------------------------------------------------------------
// The three slots only hold {pc, inst, excp} and they are always compacted
// (the occupancy can only be 000 / 001 / 011 / 111).  Every cycle the head
// dequeues id_deq instructions (0/1/2), the rest slides down by id_deq, and
// then the newly fetched instruction(s) are written from the tail id_tail:
//   slot 0 empty                     -> fill slot 0 / slot 1
//   slot 0 occupied, slot 1 empty    -> fill slot 1 / slot 2
//   otherwise                        -> stall[IF] = 1, IF is blocked
// ===========================================================================

assign id_deq  = {1'b0, id_issue_0} + {1'b0, id_issue_1} + {1'b0, id_inject};
assign id_occ  = {1'b0, cur_valid_0[ID]} + {1'b0, cur_valid_1[ID]} + {1'b0, cur_valid_2[ID]};
assign id_tail = id_occ - id_deq;              // enqueue base = occupancy after the dequeue

// IF always hands ID a pair (two slots).  The second slot carries a bubble
// (valid = 0) when the fetch really returned one word only: an exception, an
// uncached fetch or a fetch that would cross the 16B line.  ID needs room for
// the whole pair, so slot 1 being occupied already blocks IF.
assign id_room          = ~ id_tail[1]; // id_tail + 2 <= 3

// normal fill: IF advanced, so its pair goes in.
// sequential fill (if_seq_mode): IF is parked and the mmu pushes the words of
// the refilling line instead.
assign id_fill_norm    = allow[IF] & cur_valid_0[IF];
// the streamed word goes in whenever the queue has room for the pair
// (allow[ID] is id_room now) and IF still holds a valid fetch: a flushed IF
// stage must not push its word, it has to stay a bubble
assign id_fill_seq     = if_seq_mode & if_seq_get & allow[ID] & cur_valid_0[IF];
assign id_fill_seq_pair= id_fill_seq & if_seq_pair;

assign id_fill          = id_fill_norm | id_fill_seq;       // do fill
assign id_fill_0        = id_fill;                          // slot t   : always real
assign id_fill_1        = (id_fill_norm & ~ if_fetch_single) // slot t+1 : real or bubble
                        | id_fill_seq_pair;

// shift: slot k takes slot k + id_deq
assign id_shift_pc_0   = (id_deq == 2'd0) ? pc_0[ID]  : (id_deq == 2'd1) ? pc_1[ID]  : pc_2;
assign id_shift_pc_1   = (id_deq == 2'd0) ? pc_1[ID]  : (id_deq == 2'd1) ? pc_2      : 32'b0;
assign id_shift_pc_2   = (id_deq == 2'd0) ? pc_2      : 32'b0;
assign id_shift_inst_0 = (id_deq == 2'd0) ? inst_id_0 : (id_deq == 2'd1) ? inst_id_1 : inst_id_2;
assign id_shift_inst_1 = (id_deq == 2'd0) ? inst_id_1 : (id_deq == 2'd1) ? inst_id_2 : 32'b0;
assign id_shift_inst_2 = (id_deq == 2'd0) ? inst_id_2 : 32'b0;
assign id_shift_excp_0 = (id_deq == 2'd0) ? excp_id_0 : (id_deq == 2'd1) ? excp_id_1 : excp_id_2;
assign id_shift_excp_1 = (id_deq == 2'd0) ? excp_id_1 : (id_deq == 2'd1) ? excp_id_2 : 13'b0;
assign id_shift_excp_2 = (id_deq == 2'd0) ? excp_id_2 : 13'b0;
assign id_shift_pred_0 = (id_deq == 2'd0) ? pred_id_0 : (id_deq == 2'd1) ? pred_id_1 : pred_id_2;
assign id_shift_pred_1 = (id_deq == 2'd0) ? pred_id_1 : (id_deq == 2'd1) ? pred_id_2 : 1'b0;
assign id_shift_pred_2 = (id_deq == 2'd0) ? pred_id_2 : 1'b0;
assign id_shift_bht_0  = (id_deq == 2'd0) ? bht_id_0  : (id_deq == 2'd1) ? bht_id_1  : bht_id_2;
assign id_shift_bht_1  = (id_deq == 2'd0) ? bht_id_1  : (id_deq == 2'd1) ? bht_id_2  : 2'b0;
assign id_shift_bht_2  = (id_deq == 2'd0) ? bht_id_2  : 2'b0;
assign id_shift_bht_idx_0 = (id_deq == 2'd0) ? bht_idx_id_0 : (id_deq == 2'd1) ? bht_idx_id_1 : bht_idx_id_2;
assign id_shift_bht_idx_1 = (id_deq == 2'd0) ? bht_idx_id_1 : (id_deq == 2'd1) ? bht_idx_id_2 : 12'b0;
assign id_shift_bht_idx_2 = (id_deq == 2'd0) ? bht_idx_id_2 : 12'b0;
assign id_shift_ptgt_0 = (id_deq == 2'd0) ? pred_tgt_id_0 : (id_deq == 2'd1) ? pred_tgt_id_1 : pred_tgt_id_2;
assign id_shift_ptgt_1 = (id_deq == 2'd0) ? pred_tgt_id_1 : (id_deq == 2'd1) ? pred_tgt_id_2 : 32'b0;
assign id_shift_ptgt_2 = (id_deq == 2'd0) ? pred_tgt_id_2 : 32'b0;

assign id_shift_valid = {cur_valid_2[ID], cur_valid_1[ID], cur_valid_0[ID]} >> id_deq;

// the incoming pair (for an exception only one nop = andi $r0, $r0, 0)
assign id_fill_pc_0   = pc_0[IF];
assign id_fill_inst_0 = adef_if ? 32'h0340_0000 : inst_rdata_0; // only adef should overwrite inst
assign id_fill_excp_0 = if_excp_cause;
assign id_fill_pc_1   = {pc_0[IF][31:6], pc_0[IF][5:0] + 6'h4};
assign id_fill_inst_1 = inst_rdata_1;
assign id_fill_excp_1 = 13'h0;
// A refill-streamed word is fetched sequentially from the fill buffer, not
// through the pre-IF/BP fetch.  Its actual next fetch is the sequential word,
// so the prediction carried to the branch unit must be 0.  If we used a taken
// prediction here, a taken branch would resolve with miss=0 and the sequential
// fall-through words already streamed would commit.
//
// The BHT/target metadata is dropped as well.  While streaming, the BP lookup
// address is the speculative nextpc (and can be one word ahead during bubbles),
// so it is not guaranteed to belong to the word being delivered; carrying it
// could train the wrong BHT entry.  Normal fetches still carry their own
// fetch-time metadata.
assign id_fill_pred_0 = id_fill_seq ? 1'b0 : if_pred_0_eff;
assign id_fill_pred_1 = id_fill_seq ? 1'b0 : if_pred_1_eff;
assign id_fill_bht_0  = id_fill_seq ? 2'b0 : if_bht_0_eff;
assign id_fill_bht_1  = id_fill_seq ? 2'b0 : if_bht_1_eff;
assign id_fill_bht_idx_0 = id_fill_seq ? 12'b0 : if_bht_idx_0_eff;
assign id_fill_bht_idx_1 = id_fill_seq ? 12'b0 : if_bht_idx_1_eff;
assign id_fill_ptgt_0 = id_fill_seq ? 32'b0 : if_tgt_0_eff;
assign id_fill_ptgt_1 = id_fill_seq ? 32'b0 : if_tgt_1_eff;

// slot next_valid: everything from id_tail up is the freed tail, filled with
// the fetched pair (the second half may be the bubble)
assign id_next_valid_0 = (id_tail == 2'd0) ? id_fill_0 : id_shift_valid[0];
assign id_next_valid_1 = (id_tail == 2'd0) ? id_fill_1 :
                         (id_tail == 2'd1) ? id_fill_0 : id_shift_valid[1];
assign id_next_valid_2 = (id_tail == 2'd0) ? 1'b0 :
                         (id_tail == 2'd1) ? id_fill_1 : id_shift_valid[2];

always @(posedge clk) begin
    case (id_tail)
        2'd0: begin
            pc_0[ID]  <= id_fill_pc_0;
            inst_id_0 <= id_fill_inst_0;
            excp_id_0 <= id_fill_excp_0;

            pc_1[ID]  <= id_fill_pc_1;
            inst_id_1 <= id_fill_inst_1;
            excp_id_1 <= id_fill_excp_1;

            pc_2      <= 32'b0;
            inst_id_2 <= 32'h0340_0000; // nop
            excp_id_2 <= 13'b0;

            pred_id_0 <= id_fill_pred_0;
            pred_id_1 <= id_fill_pred_1;
            pred_id_2 <= 1'b0;
            bht_id_0  <= id_fill_bht_0;
            bht_id_1  <= id_fill_bht_1;
            bht_id_2  <= 2'b0;
            bht_idx_id_0 <= id_fill_bht_idx_0;
            bht_idx_id_1 <= id_fill_bht_idx_1;
            bht_idx_id_2 <= 12'b0;
            pred_tgt_id_0 <= id_fill_ptgt_0;
            pred_tgt_id_1 <= id_fill_ptgt_1;
            pred_tgt_id_2 <= 32'b0;
        end
        2'd1: begin
            pc_0[ID]  <= id_shift_pc_0;
            inst_id_0 <= id_shift_inst_0;
            excp_id_0 <= id_shift_excp_0;

            pc_1[ID]  <= id_fill_pc_0;
            inst_id_1 <= id_fill_inst_0;
            excp_id_1 <= id_fill_excp_0;

            pc_2      <= id_fill_pc_1;
            inst_id_2 <= id_fill_inst_1;
            excp_id_2 <= id_fill_excp_1;

            pred_id_0 <= id_shift_pred_0;
            pred_id_1 <= id_fill_pred_0;
            pred_id_2 <= id_fill_pred_1;
            bht_id_0  <= id_shift_bht_0;
            bht_id_1  <= id_fill_bht_0;
            bht_id_2  <= id_fill_bht_1;
            bht_idx_id_0 <= id_shift_bht_idx_0;
            bht_idx_id_1 <= id_fill_bht_idx_0;
            bht_idx_id_2 <= id_fill_bht_idx_1;
            pred_tgt_id_0 <= id_shift_ptgt_0;
            pred_tgt_id_1 <= id_fill_ptgt_0;
            pred_tgt_id_2 <= id_fill_ptgt_1;
        end
        default: begin  // 2'd2 or 2'd3
            pc_0[ID]  <= id_shift_pc_0;
            inst_id_0 <= id_shift_inst_0;
            excp_id_0 <= id_shift_excp_0;

            pc_1[ID]  <= id_shift_pc_1;
            inst_id_1 <= id_shift_inst_1;
            excp_id_1 <= id_shift_excp_1;

            pc_2      <= id_shift_pc_2;
            inst_id_2 <= id_shift_inst_2;
            excp_id_2 <= id_shift_excp_2;

            pred_id_0 <= id_shift_pred_0;
            pred_id_1 <= id_shift_pred_1;
            pred_id_2 <= id_shift_pred_2;
            bht_id_0  <= id_shift_bht_0;
            bht_id_1  <= id_shift_bht_1;
            bht_id_2  <= id_shift_bht_2;
            bht_idx_id_0 <= id_shift_bht_idx_0;
            bht_idx_id_1 <= id_shift_bht_idx_1;
            bht_idx_id_2 <= id_shift_bht_idx_2;
            pred_tgt_id_0 <= id_shift_ptgt_0;
            pred_tgt_id_1 <= id_shift_ptgt_1;
            pred_tgt_id_2 <= id_shift_ptgt_2;
        end
    endcase
end

// ===========================================================================
// mul/div unit position flags: born in ID, used in MEM
// ===========================================================================

assign cur_mul_pos_0 = mul_pos_0 & ~ flush[MEM];
assign cur_mul_pos_1 = mul_pos_1 & ~ flush[MEM];
assign cur_div_pos_0 = div_pos_0 & ~ flush[MEM];

assign next_mul_pos_0 = (id_issue_0 & ~ id_swap_mul & (| id_md_op_0[2:0]))
                      | (~allow[MEM] & cur_mul_pos_0);
assign next_mul_pos_1 = id_swap_mul
                      | id_inject_mul
                      | (id_issue_1 & (| id_md_op_1[2:0]))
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
// ID: slot 0, full decode
// ===========================================================================

assign id_excp_cause_0 = excp_id_0 | id_excp_decode_0;

assign op_31_26  = inst_id_0[31:26];
assign op_25_22  = inst_id_0[25:22];
assign op_21_20  = inst_id_0[21:20];
assign op_19_15  = inst_id_0[19:15];

assign rd   = inst_rdcntid ? inst_id_0[9:5] : inst_id_0[4:0];
assign rj   = inst_id_0[ 9: 5];
assign rk   = inst_id_0[14:10];

assign i12  = inst_id_0[21:10];
assign i20  = inst_id_0[24: 5];
assign i16  = inst_id_0[25:10];
assign i26  = {inst_id_0[ 9: 0], inst_id_0[25:10]};

decoder_6_64 u_dec0(.in(op_31_26 ), .out(op_31_26_d ));
decoder_4_16 u_dec1(.in(op_25_22 ), .out(op_25_22_d ));
decoder_2_4  u_dec2(.in(op_21_20 ), .out(op_21_20_d ));
decoder_5_32 u_dec3(.in(op_19_15 ), .out(op_19_15_d ));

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
assign inst_lu12i_w= op_31_26_d[6'h05] & ~ inst_id_0[25];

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

assign inst_csr_any = op_31_26_d[6'h01] & ~ inst_id_0[25] & ~ inst_id_0[24];
assign inst_csrrd   = inst_csr_any & (inst_id_0[9:5] == 5'd0);
assign inst_csrwr   = inst_csr_any & (inst_id_0[9:5] == 5'd1);
assign inst_csrxchg = inst_csr_any & ~ inst_csrrd & ~ inst_csrwr;
assign inst_ertn    = op_31_26_d[6'h01] & inst_id_0[25] & ~ inst_id_0[24] & op_19_15_d[5'h10]
                    & (inst_id_0[14:10] == 5'b01110);
assign inst_idle    = op_31_26_d[6'h01] & inst_id_0[25] & ~ inst_id_0[24] & op_19_15_d[5'h11];
assign inst_tlbsrch = op_31_26_d[6'h01] & inst_id_0[25] & ~ inst_id_0[24] & op_19_15_d[5'h10]
                    & (inst_id_0[14:10] == 5'b01010);
assign inst_tlbrd   = op_31_26_d[6'h01] & inst_id_0[25] & ~ inst_id_0[24] & op_19_15_d[5'h10]
                    & (inst_id_0[14:10] == 5'b01011);
assign inst_tlbwr   = op_31_26_d[6'h01] & inst_id_0[25] & ~ inst_id_0[24] & op_19_15_d[5'h10]
                    & (inst_id_0[14:10] == 5'b01100);
assign inst_tlbfill = op_31_26_d[6'h01] & inst_id_0[25] & ~ inst_id_0[24] & op_19_15_d[5'h10]
                    & (inst_id_0[14:10] == 5'b01101);
assign inst_invtlb  = op_31_26_d[6'h01] & inst_id_0[25] & ~ inst_id_0[24] & op_19_15_d[5'h13];
assign inst_tlb_any = inst_tlbsrch | inst_tlbrd | inst_tlbwr | inst_tlbfill | inst_invtlb;

// cacop code, rj, si12  (opcode 0000 0110 00; code[2:0]: 0 icache / 1 dcache,
// code[4:3]: 0 store tag / 1 index invalidate / 2 hit invalidate)
assign inst_cacop_0    = op_31_26_d[6'h01] & op_25_22_d[4'h8];
assign id_cacop_code_0 = inst_id_0[4:0];

assign inst_syscall = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h2] & op_19_15_d[5'h16];
assign inst_break   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h2] & op_19_15_d[5'h14];

assign inst_rdcntvl_w = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h0] & op_19_15_d[5'h00]
                      & (inst_id_0[14:10] == 5'b11000) & (inst_id_0[9:5] == 5'd0);
assign inst_rdcntvh_w = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h0] & op_19_15_d[5'h00]
                      & (inst_id_0[14:10] == 5'b11001) & (inst_id_0[9:5] == 5'd0);
assign inst_rdcntid   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h0] & op_19_15_d[5'h00]
                      & (inst_id_0[14:10] == 5'b11000) & (inst_id_0[4:0] == 5'd0) & ~ inst_rdcntvl_w;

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
                   | inst_tlb_any | inst_cacop_0
                   | inst_rdcntvl_w | inst_rdcntvh_w | inst_rdcntid);

assign id_src1_used_0 = inst_add_w | inst_sub_w | inst_slt | inst_sltu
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
                  | inst_invtlb | inst_cacop_0;
assign id_src2_used_0 = inst_add_w | inst_sub_w | inst_slt | inst_sltu
                  | inst_and | inst_or | inst_nor | inst_xor
                  | inst_st_w | inst_beq | inst_bne
                  | inst_sll_w | inst_srl_w | inst_sra_w
                  | inst_mul_w | inst_mulh_w | inst_mulh_wu
                  | inst_div_w | inst_mod_w | inst_div_wu | inst_mod_wu
                  | inst_blt | inst_bge | inst_bltu | inst_bgeu
                  | inst_st_b | inst_st_h
                  | inst_csrwr | inst_csrxchg
                  | inst_invtlb;

assign id_alu_op_0[ 0] = inst_add_w | inst_addi_w | inst_ld_w | inst_st_w
                  | inst_jirl | inst_bl | inst_pcaddu12i
                  | inst_ld_b | inst_ld_h | inst_ld_bu | inst_ld_hu
                  | inst_st_b | inst_st_h
                  | inst_cacop_0;                          // cacop address = rj + si12
assign id_alu_op_0[ 1] = inst_sub_w;
assign id_alu_op_0[ 2] = inst_slt | inst_slti;
assign id_alu_op_0[ 3] = inst_sltu | inst_sltui;
assign id_alu_op_0[ 4] = inst_and | inst_andi;
assign id_alu_op_0[ 5] = inst_nor;
assign id_alu_op_0[ 6] = inst_or | inst_ori;
assign id_alu_op_0[ 7] = inst_xor | inst_xori;
assign id_alu_op_0[ 8] = inst_slli_w | inst_sll_w;
assign id_alu_op_0[ 9] = inst_srli_w | inst_srl_w;
assign id_alu_op_0[10] = inst_srai_w | inst_sra_w;
assign id_alu_op_0[11] = inst_lu12i_w;

assign id_md_op_0[MUL_W]   = inst_mul_w;
assign id_md_op_0[MULH_W]  = inst_mulh_w;
assign id_md_op_0[MULH_WU] = inst_mulh_wu;
assign id_md_op_0[DIV_W]   = inst_div_w;
assign id_md_op_0[MOD_W]   = inst_mod_w;
assign id_md_op_0[DIV_WU]  = inst_div_wu;
assign id_md_op_0[MOD_WU]  = inst_mod_wu;

assign id_res_from_mem_0 = inst_ld_w | inst_ld_b | inst_ld_h | inst_ld_bu | inst_ld_hu;
assign id_mem_we_0       = inst_st_w | inst_st_b | inst_st_h;
assign id_mem_en_0       = id_mem_we_0 | id_res_from_mem_0;
assign id_mem_size_0[SIZE_BYTE] = inst_ld_b | inst_ld_bu | inst_st_b;
assign id_mem_size_0[SIZE_HALF] = inst_ld_h | inst_ld_hu | inst_st_h;
assign id_mem_size_0[SIZE_WORD] = inst_ld_w | inst_st_w;
assign id_mem_zext_0     = inst_ld_bu | inst_ld_hu;

assign id_csr_num_0 = inst_rdcntid ? 14'h040 : inst_id_0[23:10];
// hit-class cacop (code[4:3]=2, i.e. 0x10 / 0x11) is allowed at PLV3, every
// other cacop is privileged
assign id_csr_ctl_0[CSR_PRIV] = inst_csr_any | inst_ertn | inst_idle | inst_tlb_any
                              | (inst_cacop_0 & ~ (inst_id_0[4] & ~ inst_id_0[3]));
assign id_tlb_op_0 = {inst_invtlb, inst_tlbfill, inst_tlbwr, inst_tlbrd, inst_tlbsrch};
assign id_csr_ctl_0[CSR_RD] = inst_csrrd | inst_csrwr | inst_csrxchg;
assign id_csr_ctl_0[CSR_WE] = inst_csrwr | inst_csrxchg;
assign id_csr_ctl_0[CSR_ERTN] = inst_ertn;
assign id_csr_ctl_0[CSR_RDCNTVL] = inst_rdcntvl_w;
assign id_csr_ctl_0[CSR_RDCNTVH] = inst_rdcntvh_w;
assign id_csr_ctl_0[CSR_RDCNTID] = inst_rdcntid;
assign id_csr_ctl_0[CSR_WB] = inst_csrrd | inst_csrwr | inst_csrxchg
                            | inst_rdcntvl_w | inst_rdcntvh_w | inst_rdcntid;
assign id_csr_ctl_0[CSR_EXCP] = | id_excp_cause_0;
assign id_invtlb_op_0 = inst_id_0[4:0];
assign id_csr_mask_ones_0 = inst_csrwr;

assign id_excp_decode_0[EXCP_SYS]  = inst_syscall;
assign id_excp_decode_0[EXCP_BRK]  = inst_break;
assign id_excp_decode_0[EXCP_INE]  = inst_ine | (inst_invtlb & (inst_id_0[4:0] > 5'd6));
assign id_excp_decode_0[EXCP_ADEF] = 1'b0;
assign id_excp_decode_0[EXCP_ALE]  = 1'b0;
assign id_excp_decode_0[EXCP_INT]  = 1'b0;
assign id_excp_decode_0[EXCP_IPE]  = 1'b0;
assign id_excp_decode_0[EXCP_TLBR] = 1'b0;
assign id_excp_decode_0[EXCP_PIF]  = 1'b0;
assign id_excp_decode_0[EXCP_PIL]  = 1'b0;
assign id_excp_decode_0[EXCP_PIS]  = 1'b0;
assign id_excp_decode_0[EXCP_PME]  = 1'b0;
assign id_excp_decode_0[EXCP_PPI]  = 1'b0;

assign id_gr_we_0 = ~inst_st_w & ~inst_beq & ~inst_bne & ~inst_b
              & ~inst_st_b & ~inst_st_h
              & ~inst_blt & ~inst_bge & ~inst_bltu & ~inst_bgeu
              & ~inst_ertn & ~inst_syscall & ~inst_break & ~inst_idle
              & ~inst_tlb_any & ~inst_cacop_0;
assign id_dest_0 = inst_bl ? 5'd1 : rd;

assign need_ui12  = inst_andi | inst_ori | inst_xori;
assign need_si20  = inst_lu12i_w | inst_pcaddu12i;
assign src2_is_4  = inst_jirl | inst_bl;

assign id_imm_0 = src2_is_4 ? 32'h4                      :
                  need_si20 ? {i20[19:0], 12'b0}         :
                  need_ui12 ? {20'b0, i12[11:0]}         :
                              {{20{i12[11]}}, i12[11:0]} ;

assign br_offs_i26 = {{ 4{i26[25]}}, i26[25:0], 2'b0};
assign br_offs_i16 = {{14{i16[15]}}, i16[15:0], 2'b0};

assign src_reg_is_rd = inst_beq | inst_bne | inst_st_w | inst_st_b | inst_st_h
                     | inst_blt | inst_bge | inst_bltu | inst_bgeu
                     | inst_csrwr | inst_csrxchg;

assign id_src1_is_pc_0  = inst_jirl | inst_bl | inst_pcaddu12i;
assign id_src2_is_imm_0 = inst_slli_w | inst_srli_w | inst_srai_w
                        | inst_addi_w | inst_slti | inst_sltui
                        | inst_andi | inst_ori | inst_xori
                        | inst_ld_w | inst_st_w
                        | inst_ld_b | inst_ld_h | inst_ld_bu | inst_ld_hu
                        | inst_st_b | inst_st_h
                        | inst_lu12i_w | inst_pcaddu12i
                        | inst_jirl | inst_bl | inst_cacop_0;

assign id_rf_raddr1_0 = rj;
assign id_rf_raddr2_0 = src_reg_is_rd ? rd : rk;

// ===========================================================================
// ID: slot 1 decode (ALU / mul / branch)
// ===========================================================================

id_alu_mul_decoder u_decoder_slot1(
    .inst        (inst_id_1       ),
    .pred_taken  (pred_id_1       ),   // a predicted branch must go to slot 0
    .legal       (id_legal_1      ),
    .is_mem      (id_is_mem_1     ),
    .is_load     (id_is_load_1    ),
    .is_store    (id_is_store_1   ),
    .mem_size    (id_mem_size_1   ),
    .mem_zext    (id_mem_zext_1   ),
    .is_br       (id_is_br_1      ),
    .br_op       (id_br_op_1      ),
    .br_base_is_rj (id_br_base_is_rj_1),
    .br_offs     (id_br_offs_1    ),
    .gr_we       (id_gr_we_1      ),
    .alu_op      (id_alu_op_1     ),
    .md_op       (id_md_op_1      ),
    .dest        (id_dest_1       ),
    .rf_raddr1   (id_rf_raddr1_1  ),
    .rf_raddr2   (id_rf_raddr2_1  ),
    .src1_used   (id_src1_used_1  ),
    .src2_used   (id_src2_used_1  ),
    .src1_is_pc  (id_src1_is_pc_1 ),
    .src2_is_imm (id_src2_is_imm_1),
    .imm         (id_imm_1        ),
    .is_call     (id_br_call_1    ),
    .is_ret      (id_br_ret_1     )
);

assign id_res_from_mem_1 = id_is_load_1;
assign id_mem_we_1       = id_is_store_1;
assign id_mem_en_1       = id_is_mem_1;

// ===========================================================================
// ID: is slot 1 co-issue ok signal generate
// ===========================================================================

// a CSR-class instruction is never executed in parallel with anything else
assign id_csr_block_0 = inst_csr_any | inst_ertn | inst_idle | inst_tlb_any | inst_cacop_0
                      | inst_rdcntvl_w | inst_rdcntvh_w | inst_rdcntid;
// every CSR-class instruction serializes the instruction behind it until its
// WB cycle is done (the CSR read itself now happens in MEM)
assign id_csr_ctl_0[CSR_SER] = id_csr_block_0;

// A slot-1 branch may only issue when slot 0 is not a branch and does not
// carry a predicted-taken mark; everything else in slot 1 still co-issues.
assign slot1_br_ok = ~ (id_br_is_0 | pred_id_0);

// Lane swap: slot 0 is ALU, MUL, or a branch; slot 1 is a load/store.  The
// load/store takes the normal slot-0 memory path in MEM and the older slot-0
// instruction moves to slot 1.  Branch+memory pairs even on a mispredict; the
// swap-aware redirect kills the younger memory lane and keeps the older branch.
// CSR/privileged, DIV and memory+memory pairs stay on the old paths.
wire id_slot0_mul = | id_md_op_0[2:0];
// A branch may pair with a following load/store even on a mispredict.  The
// branch miss is handled one cycle later by the swap-aware redirect logic
// (kill the younger physical slot 0 memory op, keep the older slot 1 branch).
wire id_slot0_branch_ok = id_br_is_0 & id_br_valid_0;
assign id_slot0_swap_ok = (id_slot0_mul
                           | ((| id_alu_op_0) & ~ id_br_is_0)
                           | id_slot0_branch_ok)
                        & ~ id_csr_block_0
                        & ~ id_mem_en_0
                        & ~ (| id_md_op_0[6:3])
                        & ~ id_excp_cause_0;
assign id_pair_swap_ok = DUAL_EN
                       & id_slot0_swap_ok
                       & id_legal_1
                       & id_mem_en_1
                       & ~ (| excp_id_1);
assign id_swap_do  = id_issue_0 & id_issue_1 & id_pair_swap_ok;
assign id_swap_mul = id_swap_do & id_slot0_mul;

assign id_issue_1_ok = DUAL_EN
                     & id_legal_1
                     & ~ (id_is_br_1 & ~ slot1_br_ok)
                     & ~ id_fw_pending_1        // its own operands are not ready
                     & ~ (| excp_id_1)          // carries an exception: handle it in slot 0
                     & ~ premem_excp_0          // slot 0 raises an exception / takes the interrupt
                     & ~ id_csr_block_0        // CSR class never pairs
                     & ~ (id_mem_en_1 & ~ id_pair_swap_ok);

// ===========================================================================
// ID: branch units (slot 0 / slot 1)
// ===========================================================================
// b / bl / jirl are unconditional: they use the br unit's JIRL (taken) bit,
// so the target is built by the same base+offs adder as the conditional
// branches.  b/bl use pc + i26<<2; jirl uses rj + i16<<2.
assign id_br_op_0    = {inst_jirl | inst_b | inst_bl, inst_bgeu, inst_bltu, inst_bge, inst_blt, inst_bne, inst_beq};
assign id_br_base_0  = inst_jirl ? id_fw1_data_0 : pc_0[ID];
assign id_br_offs_0  = (inst_b | inst_bl) ? br_offs_i26 : br_offs_i16;
assign id_br_valid_0   = valid_0[ID] & ~ id_br_sent_0 & ~ id_fw_pending_0 & ~ br_pend
                       & ~ csr_ser_busy;   // raw valid: no flush loop

// "already resolved" flag of the instruction in slot 0.  It follows the
// instruction through the compacting shift:
//   slot 0 <- fetch      -> 0                     (id_fill at id_tail 0)
//   slot 0 <- slot 1     -> inherit slot 1's flag (a branch that resolved early
//                           in slot 1 and was then pushed down must not resolve
//                           and redirect a second time)
//   slot 0 <- slot 2     -> 0                     (slot 2 never resolves)
//   nothing moved        -> hold, or set on this cycle's resolution
always @(posedge clk) begin
    if (reset | flush[ID])                id_br_sent_0 <= 1'b0;
    else if (id_fill & (id_tail == 2'd0)) id_br_sent_0 <= 1'b0;
    else if (id_deq == 2'd1)              id_br_sent_0 <= id_br_sent_1 | id_br_valid_1;
    else if (id_deq == 2'd2)              id_br_sent_0 <= 1'b0;
    else                                  id_br_sent_0 <= id_br_sent_0 | id_br_valid_0;
end

// slot 1 branch unit: same resolution as slot 0, one slot over.  Resolve as
// early as the operands allow (even when the pair cannot issue yet) so the
// wrong-path fetch is killed as soon as possible; br_pend_took/br_pend_shift
// keep the redirect from eating a branch that is still sitting in ID.
assign id_br_base_1  = id_br_base_is_rj_1 ? id_fw1_data_1 : pc_1[ID];
assign id_br_valid_1 = cur_valid_1[ID] & ~ id_br_sent_1 & ~ id_fw_pending_1 & slot1_br_ok
                     & ~ br_pend & ~ csr_ser_busy;

// "already resolved" flag of the instruction in slot 1: cleared whenever its
// lane gets new content (slot 1 <- slot 2 / bubble / fetch), otherwise set by a
// resolution and held while the branch waits to issue.
always @(posedge clk) begin
    if (reset | flush[ID])             id_br_sent_1 <= 1'b0;
    else if (id_deq != 2'd0 | id_fill) id_br_sent_1 <= 1'b0;
    else                               id_br_sent_1 <= id_br_sent_1 | id_br_valid_1;
end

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
assign id_br_is_0      = inst_b | inst_bl | inst_jirl
                       | inst_beq | inst_bne | inst_blt | inst_bge | inst_bltu | inst_bgeu;
assign id_br_cond_0    = inst_beq | inst_bne | inst_blt | inst_bge | inst_bltu | inst_bgeu;
assign id_br_resolve_0 = id_br_valid_0 & id_br_is_0;
assign id_bht_new_0    = br_taken_id_0
                       ? ((bht_id_0 == 2'b11) ? 2'b11 : bht_id_0 + 2'b01)
                       : ((bht_id_0 == 2'b00) ? 2'b00 : bht_id_0 - 2'b01);

assign id_br_cond_1    = | id_br_op_1[5:0];
assign id_br_resolve_1 = id_br_valid_1 & id_is_br_1;
assign id_bht_new_1    = br_taken_id_1
                       ? ((bht_id_1 == 2'b11) ? 2'b11 : bht_id_1 + 2'b01)
                       : ((bht_id_1 == 2'b00) ? 2'b00 : bht_id_1 - 2'b01);

// function call / return classification for the BTB type field
assign id_br_call_0 = inst_bl | (inst_jirl & (rd != 5'd0));
assign id_br_ret_0  = inst_jirl & (rd == 5'd0) & (rj == 5'd1) & (i16 == 16'd0);
assign id_br_type_0 = id_br_call_0 ? BP_CALL :
                      id_br_ret_0  ? BP_RET  :
                      id_br_cond_0 ? BP_COND : BP_UNC;
assign id_br_type_1 = id_br_call_1 ? BP_CALL :
                      id_br_ret_1  ? BP_RET  :
                      id_br_cond_1 ? BP_COND : BP_UNC;

// one writer per cycle: slot 0 wins.  A resolved branch writes its entry
// (valid=1, target/type, and for a conditional branch BHT+GHR).  A prediction
// miss on a *non-branch* writes the same index with wr_is_br=0, which only
// clears that entry's valid bit.  This replaces the global flush: a stale BTB
// line is repaired when the instruction behind that VA is fetched and the
// prediction turns out to be wrong, regardless of page-table changes.
assign bp_wr_s0    = id_br_resolve_0 | (br_miss_id_0 & ~ id_br_is_0);
assign bp_wr_s1    = id_br_resolve_1 | (br_miss_id_1 & ~ id_is_br_1);
assign bp_wr_en_id    = bp_wr_s0 | bp_wr_s1;
assign bp_wr_is_br_id = bp_wr_s0 ? id_br_resolve_0 : id_br_resolve_1;
assign bp_wr_pc_id    = bp_wr_s0 ? pc_0[ID]       : pc_1[ID];
assign bp_wr_type_id  = bp_wr_s0 ? (id_br_resolve_0 ? id_br_type_0 : BP_UNC)
                                 : (id_br_resolve_1 ? id_br_type_1 : BP_UNC);
assign bp_wr_tgt_id   = bp_wr_s0 ? br_target_id_0 : br_target_id_1;
assign bp_wr_bht_id   = bp_wr_s0 ? id_bht_new_0   : id_bht_new_1;
// gshare: write the counter at the index saved when this branch was fetched.
// BHT and GHR only update for wr_is_br=1 (real conditional branch); a
// non-branch clear has wr_type=0, so it never touches them.  The update enable
// is computed inside bp from wr_en & wr_type & wr_is_br.
assign bp_wr_bht_idx_id = bp_wr_s0 ? bht_idx_id_0 : bht_idx_id_1;
assign bp_wr_taken_id   = bp_wr_s0 ? br_taken_id_0 : br_taken_id_1;

// Delay the predictor write by one cycle.  The fields are captured here in
// the resolution cycle; the next cycle they drive bp's write port.  A new
// branch can resolve in that next cycle, but it is only captured at the same
// edge, so the single write port never sees two updates at once.
always @(posedge clk) begin
    if (reset) begin
        bp_wr_en_reg <= 1'b0;
    end
    else begin
        bp_wr_en_reg      <= bp_wr_en_id;
        bp_wr_is_br_reg   <= bp_wr_is_br_id;
        bp_wr_type_reg    <= bp_wr_type_id;
        bp_wr_pc_reg      <= bp_wr_pc_id;
        bp_wr_tgt_reg     <= bp_wr_tgt_id;
        bp_wr_bht_reg     <= bp_wr_bht_id;
        bp_wr_bht_idx_reg <= bp_wr_bht_idx_id;
        bp_wr_taken_reg   <= bp_wr_taken_id;
    end
end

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
    .wr_en     (bp_wr_en_reg            ),
    .wr_pc     (bp_wr_pc_reg            ),
    .wr_is_br  (bp_wr_is_br_reg         ),
    .wr_type   (bp_wr_type_reg          ),
    .wr_target (bp_wr_tgt_reg           ),
    .wr_bht    (bp_wr_bht_reg           ),
    .wr_bht_idx(bp_wr_bht_idx_reg       ),
    .wr_taken  (bp_wr_taken_reg         )
);


// ===========================================================================
// ID: forwarding (MEM slot 0 / slot 1 -> ID)
// ===========================================================================
// fw_valid_mem_*: this MEM slot holds a result that is ready to be handed to
// ID.  Only a plain ALU result qualifies: a load needs its data, mul/div
// results are only selected at the MEM/WB edge, and a CSR write goes through
// the dedicated RF port (the CSR instruction serializes issue).
assign fw_valid_mem_0 = ~ mem_en_0 & ~ csr_ctl_0[MEM][CSR_WB] & ~ mul_pos_0 & ~ div_pos_0;
assign fw_data_mem_0  = alu_result_mem_0;
assign fw_valid_mem_1 = ~ mul_pos_1;            // slot 1 is ALU/branch or mul
assign fw_data_mem_1  = alu_result_mem_1;

// CSR serialization state: set when the CSR instruction enters MEM, cleared
// when it leaves WB (or is flushed out of MEM).  Issue looks at this register
// directly, so the next instruction -- CSR or not -- only issues after the
// CSR instruction has drained WB.  This is needed because the CSR read is in
// MEM now: two CSR instructions must not overlap in MEM and WB.
always @(posedge clk) begin
    if (reset | flush[MEM])                             csr_ser_busy <= 1'b0;
    else if (id_issue_0 & id_csr_ctl_0[CSR_SER])        csr_ser_busy <= 1'b1;
    else if (valid_0[WB] & csr_ctl_0[WB][CSR_SER])      csr_ser_busy <= 1'b0;
end

// slot 0, source 1
assign id_fw1_hit_mem_slot1_0 = valid_1[MEM] & gr_we_1[MEM] & id_src1_used_0
                       & (id_rf_raddr1_0 != 5'd0) & (id_rf_raddr1_0 == dest_1[MEM]);
assign id_fw1_hit_mem_slot0_0 = valid_0[MEM] & gr_we_0[MEM] & id_src1_used_0
                       & (id_rf_raddr1_0 != 5'd0) & (id_rf_raddr1_0 == dest_0[MEM])
                       & ~ waw_kill_0_mem;

// Age-aware MEM bypass: in a swapped pair physical slot 0 is the younger
// load/store, so it wins over the older ALU/MUL in physical slot 1.
assign id_fw1_sel_mem_slot1_0 = mem_swap ? (id_fw1_hit_mem_slot1_0 & ~ id_fw1_hit_mem_slot0_0)
                                         : id_fw1_hit_mem_slot1_0;
assign id_fw1_sel_mem_slot0_0 = mem_swap ? id_fw1_hit_mem_slot0_0
                                         : (~ id_fw1_hit_mem_slot1_0 & id_fw1_hit_mem_slot0_0);
assign id_fw1_sel_rf_0        = ~ id_fw1_hit_mem_slot1_0 & ~ id_fw1_hit_mem_slot0_0;

assign id_fw1_pend_0   = (id_fw1_sel_mem_slot1_0 & ~ fw_valid_mem_1)
                       | (id_fw1_sel_mem_slot0_0 & ~ fw_valid_mem_0);
assign id_fw1_data_0   = ({32{id_fw1_sel_mem_slot1_0}} & fw_data_mem_1) |
                         ({32{id_fw1_sel_mem_slot0_0}} & fw_data_mem_0) |
                         ({32{id_fw1_sel_rf_0       }} & id_rf_rdata1_0);

// slot 0, source 2
assign id_fw2_hit_mem_slot1_0 = valid_1[MEM] & gr_we_1[MEM] & id_src2_used_0
                       & (id_rf_raddr2_0 != 5'd0) & (id_rf_raddr2_0 == dest_1[MEM]);
assign id_fw2_hit_mem_slot0_0 = valid_0[MEM] & gr_we_0[MEM] & id_src2_used_0
                       & (id_rf_raddr2_0 != 5'd0) & (id_rf_raddr2_0 == dest_0[MEM])
                       & ~ waw_kill_0_mem;

assign id_fw2_sel_mem_slot1_0 = mem_swap ? (id_fw2_hit_mem_slot1_0 & ~ id_fw2_hit_mem_slot0_0)
                                         : id_fw2_hit_mem_slot1_0;
assign id_fw2_sel_mem_slot0_0 = mem_swap ? id_fw2_hit_mem_slot0_0
                                         : (~ id_fw2_hit_mem_slot1_0 & id_fw2_hit_mem_slot0_0);
assign id_fw2_sel_rf_0        = ~ id_fw2_hit_mem_slot1_0 & ~ id_fw2_hit_mem_slot0_0;

assign id_fw2_pend_0   = (id_fw2_sel_mem_slot1_0 & ~ fw_valid_mem_1)
                       | (id_fw2_sel_mem_slot0_0 & ~ fw_valid_mem_0);
assign id_fw2_data_0   = ({32{id_fw2_sel_mem_slot1_0}} & fw_data_mem_1) |
                         ({32{id_fw2_sel_mem_slot0_0}} & fw_data_mem_0) |
                         ({32{id_fw2_sel_rf_0       }} & id_rf_rdata2_0);

assign id_fw_pending_0 = id_fw1_pend_0 | id_fw2_pend_0;

// slot 1, source 1
assign id_fw1_hit_id_slot0_1 = valid_0[ID] & id_gr_we_0 & id_src1_used_1 
                            & (id_dest_0 != 5'd0) & (id_rf_raddr1_1 == id_dest_0);  // RAW
assign id_fw1_hit_mem_slot1_1 = valid_1[MEM] & gr_we_1[MEM] & id_src1_used_1
                       & (id_rf_raddr1_1 != 5'd0) & (id_rf_raddr1_1 == dest_1[MEM]);
assign id_fw1_hit_mem_slot0_1 = valid_0[MEM] & gr_we_0[MEM] & id_src1_used_1
                       & (id_rf_raddr1_1 != 5'd0) & (id_rf_raddr1_1 == dest_0[MEM])
                       & ~ waw_kill_0_mem;

assign id_fw1_sel_id_slot0_1  = id_fw1_hit_id_slot0_1;
assign id_fw1_sel_mem_slot1_1 = ~ id_fw1_hit_id_slot0_1 &
    (mem_swap ? (id_fw1_hit_mem_slot1_1 & ~ id_fw1_hit_mem_slot0_1)
              : id_fw1_hit_mem_slot1_1);
assign id_fw1_sel_mem_slot0_1 = ~ id_fw1_hit_id_slot0_1 &
    (mem_swap ? id_fw1_hit_mem_slot0_1
              : (~ id_fw1_hit_mem_slot1_1 & id_fw1_hit_mem_slot0_1));
assign id_fw1_sel_rf_1        = ~ id_fw1_hit_id_slot0_1  & ~ id_fw1_hit_mem_slot1_1 & ~ id_fw1_hit_mem_slot0_1;

assign id_fw1_pend_1   = (id_fw1_sel_id_slot0_1  & ~ fw_valid_id_0)
                       | (id_fw1_sel_mem_slot1_1 & ~ fw_valid_mem_1)
                       | (id_fw1_sel_mem_slot0_1 & ~ fw_valid_mem_0);
assign id_fw1_data_1   = ({32{id_fw1_sel_id_slot0_1 }} & fw_data_id_0 ) |
                         ({32{id_fw1_sel_mem_slot1_1}} & fw_data_mem_1) |
                         ({32{id_fw1_sel_mem_slot0_1}} & fw_data_mem_0) |
                         ({32{id_fw1_sel_rf_1       }} & id_rf_rdata1_1);

// slot 1, source 2
assign id_fw2_hit_id_slot0_1 = valid_0[ID] & id_gr_we_0 & id_src2_used_1 
                            & (id_dest_0 != 5'd0) & (id_rf_raddr2_1 == id_dest_0);  // RAW
assign id_fw2_hit_mem_slot1_1 = valid_1[MEM] & gr_we_1[MEM] & id_src2_used_1
                       & (id_rf_raddr2_1 != 5'd0) & (id_rf_raddr2_1 == dest_1[MEM]);
assign id_fw2_hit_mem_slot0_1 = valid_0[MEM] & gr_we_0[MEM] & id_src2_used_1
                       & (id_rf_raddr2_1 != 5'd0) & (id_rf_raddr2_1 == dest_0[MEM])
                       & ~ waw_kill_0_mem;

assign id_fw2_sel_id_slot0_1  = id_fw2_hit_id_slot0_1;
assign id_fw2_sel_mem_slot1_1 = ~ id_fw2_hit_id_slot0_1 &
    (mem_swap ? (id_fw2_hit_mem_slot1_1 & ~ id_fw2_hit_mem_slot0_1)
              : id_fw2_hit_mem_slot1_1);
assign id_fw2_sel_mem_slot0_1 = ~ id_fw2_hit_id_slot0_1 &
    (mem_swap ? id_fw2_hit_mem_slot0_1
              : (~ id_fw2_hit_mem_slot1_1 & id_fw2_hit_mem_slot0_1));
assign id_fw2_sel_rf_1        = ~ id_fw2_hit_id_slot0_1  & ~ id_fw2_hit_mem_slot1_1 & ~ id_fw2_hit_mem_slot0_1;

assign id_fw2_pend_1   = (id_fw2_sel_id_slot0_1  & ~ fw_valid_id_0)
                       | (id_fw2_sel_mem_slot1_1 & ~ fw_valid_mem_1)
                       | (id_fw2_sel_mem_slot0_1 & ~ fw_valid_mem_0);
assign id_fw2_data_1   = ({32{id_fw2_sel_id_slot0_1 }} & fw_data_id_0 ) |
                         ({32{id_fw2_sel_mem_slot1_1}} & fw_data_mem_1) |
                         ({32{id_fw2_sel_mem_slot0_1}} & fw_data_mem_0) |
                         ({32{id_fw2_sel_rf_1       }} & id_rf_rdata2_1);

assign id_fw_pending_1 = id_fw1_pend_1 | id_fw2_pend_1;

always @(posedge clk) begin
    if (reset) fw_valid_id_0 <= 1'b0;
    else if (allow[MEM] | id_inject) fw_valid_id_0 <= 1'b0;
    else fw_valid_id_0 <= ~ id_fw_pending_0 & ~ id_mem_en_0 & ~ id_csr_ctl_0[CSR_WB] & ~|id_md_op_0 & valid_0[ID];
end

always @(posedge clk) begin
    fw_data_id_0 <= alu_result_id_0;
end

// ID datapath: the operands are already resolved by the ID forwarding network
assign id_src1_0 = id_src1_is_pc_0  ? pc_0[ID] : id_fw1_data_0;
assign id_src2_0 = id_src2_is_imm_0 ? id_imm_0 : id_fw2_data_0;
assign id_src1_1 = id_src1_is_pc_1  ? pc_1[ID] : id_fw1_data_1;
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

// A swapped MUL stays with its operand-owning slot-0 multiplier.  Only the
// completed product is moved to lane 1; do not route the operands through a
// mux into the slot-1 multiplier.
mul u_mul_0(
    .clk    (clk            ),
    .allow  (id_issue_0 | id_inject_mul),
    .src1   (id_src1_0      ),
    .src2   (id_src2_0      ),
    .md_op  (id_md_op_0     ),
    .result (mul_result_0   )
);

mul u_mul_1(
    .clk    (clk            ),
    .allow  (id_issue_1 & ~ id_swap_do),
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
assign premem_ale_1   = id_mem_en_1 & ((id_mem_size_1[SIZE_HALF] &    alu_result_id_1[0]   |
                                        id_mem_size_1[SIZE_WORD] & (| alu_result_id_1[1:0])));
assign premem_int_take = int_o;
assign premem_excp_0   = premem_ale_0 | premem_int_take | id_csr_ctl_0[CSR_EXCP];
assign premem_csr_ctl_0 = id_csr_ctl_0 | (premem_excp_0 ? (10'h1 << CSR_EXCP) : 10'h0);
assign premem_excp_cause_0 = id_excp_cause_0
                           | (premem_ale_0 ? (13'h1 << EXCP_ALE) : 13'h0)
                           | (premem_int_take ? (13'h1 << EXCP_INT) : 13'h0);
assign premem_excp_1   = premem_ale_1;
assign premem_csr_ctl_1 = premem_ale_1 ? (10'h1 << CSR_EXCP) : 10'h0;
assign premem_excp_cause_1 = premem_ale_1 ? (13'h1 << EXCP_ALE) : 13'h0;
assign premem_va_lo = id_swap_do ? alu_result_id_1[11:0]
                                 : alu_result_adder_lo_id_0;
// mem_pre is "the access that will enter MEM next cycle", and the mmu uses it
// to keep its state machine running even while MEM is held.
// mem_pre must mean "this access enters MEM at the next edge", exactly like the
// ID -> MEM register update (allow[MEM] = ~stall[MEM]).  The divider holds MEM
// with the mmu FSM still idle: without ~div_stall the FSM would start (and the
// dcache would be looked up / refilled) for an access that is still waiting in
// ID, using the stale mem_va of the divider (0) -- a bogus cache access that
// evicts / refills a real line with garbage.
assign premem_req   = cur_valid_0[ID] & ~ id_fw_pending_0
                    & (id_swap_do ? id_mem_en_1 : (id_mem_en_0 | inst_cacop_0))
                    & ~ (id_swap_do ? premem_excp_1 : premem_excp_0)
                    & ~ div_stall & ~ csr_ser_busy
                    // A mispredicted branch in a swapped pair makes its
                    // following memory op wrong-path.  It will be killed in
                    // MEM next cycle; do not start a cache/TLB request now.
                    & ~ (id_swap_do & id_br_is_0 & br_miss_id_0);

always @(posedge clk) begin
    if (allow[MEM]) begin
        pc_0[MEM]          <= id_swap_do ? pc_1[ID] : pc_0[ID];
        alu_result_mem_0  <= id_swap_do ? alu_result_id_1 : alu_result_id_0;
        md_op_mem_0       <= id_swap_do ? 7'b0 : id_md_op_0;
        div_src1_mem      <= id_swap_do ? 32'b0 : id_src1_0;
        div_src2_mem      <= id_swap_do ? 32'b0 : id_src2_0;
        res_from_mem_0    <= id_swap_do ? id_res_from_mem_1 : id_res_from_mem_0;
        mem_we_0          <= id_swap_do ? id_mem_we_1 : id_mem_we_0;
        mem_en_0          <= id_swap_do ? id_mem_en_1 : id_mem_en_0;
        mem_wdata_mem_0   <= id_swap_do ? id_fw2_data_1 : id_fw2_data_0;
        mem_size_0        <= id_swap_do ? id_mem_size_1 : id_mem_size_0;
        mem_zext_0        <= id_swap_do ? id_mem_zext_1 : id_mem_zext_0;
        gr_we_0[MEM]      <= id_swap_do ? id_gr_we_1 : id_gr_we_0;
        dest_0[MEM]       <= id_swap_do ? id_dest_1 : id_dest_0;
        csr_num_0[MEM]    <= id_swap_do ? 14'b0 : id_csr_num_0;
        csr_ctl_0[MEM]    <= id_swap_do ? premem_csr_ctl_1 : premem_csr_ctl_0;
        tlb_op_0[MEM]     <= id_swap_do ? 5'b0 : id_tlb_op_0;
        invtlb_op_0[MEM]  <= id_swap_do ? 5'b0 : id_invtlb_op_0;
        cacop_0           <= id_swap_do ? 1'b0 : inst_cacop_0;
        cacop_code_0      <= id_swap_do ? 5'b0 : id_cacop_code_0;
        excp_cause_0[MEM] <= id_swap_do ? premem_excp_cause_1 : premem_excp_cause_0;
        csr_wdata_0[MEM]  <= id_swap_do ? 32'b0 : id_fw2_data_0;
        csr_mask_0[MEM]   <= id_swap_do ? 32'b0
                                        : (id_csr_mask_ones_0 ? 32'hffffffff : id_fw1_data_0);
    end
    if (allow[MEM]) begin
        pc_1[MEM]         <= id_swap_do ? pc_0[ID] : pc_1[ID];
        alu_result_mem_1 <= id_swap_do ? alu_result_id_0 : alu_result_id_1;
        gr_we_1[MEM]     <= id_swap_do ? id_gr_we_0 : id_gr_we_1;
        dest_1[MEM]      <= id_swap_do ? id_dest_0 : id_dest_1;
        cq_idx_1_mem     <= id_swap_do ? cq_tail
                                      : (id_issue_1 ? (cq_tail + 3'd1) : 3'd0);
    end
    else if (id_inject) begin
        pc_1[MEM]         <= pc_0[ID];
        alu_result_mem_1 <= alu_result_id_0;
        gr_we_1[MEM]     <= id_gr_we_0;
        dest_1[MEM]      <= id_dest_0;
        cq_idx_1_mem     <= cq_tail;
    end
    if (allow[MEM]) begin
        cq_idx_0_mem <= id_swap_do ? (cq_tail + 3'd1) : cq_tail;
    end
end

always @(posedge clk) begin
    if (reset) begin
        mem_swap <= 1'b0;
        wb_swap  <= 1'b0;
    end
    else begin
        if (allow[MEM]) mem_swap <= id_swap_do;
        // In a swapped pair slot 1 is the older instruction.  Once it either
        // advances to WB or is replaced by an injected (younger) ID
        // instruction, slot 0 is the older lane again; clear the pair swap
        // marker so the normal WAW kill logic applies to slot 0 vs the new
        // slot 1.  wb_swap still captures the old marker for the older
        // instruction that leaves this cycle.
        else if (slot1_advance | id_inject) mem_swap <= 1'b0;
        wb_swap <= mem_swap;
    end
end

// An injected MUL is computed by the slot-0 multiplier (the older memory in
// slot 0 leaves that multiplier idle) and its product is moved to MEM lane 1.
// This is the same result-swap trick as mem_swap, but for an injected
// instruction rather than a paired A/B swap.
always @(posedge clk) begin
    if (reset | flush_slot_1[MEM]) mem_inject_mul <= 1'b0;
    else if (allow[MEM])       mem_inject_mul <= 1'b0;
    else if (id_inject_mul)    mem_inject_mul <= 1'b1;
    else if (slot1_advance | id_inject) mem_inject_mul <= 1'b0;
end

// ===========================================================================
// MEM
// ===========================================================================
// the address / byte lanes / store data were all computed in ID (slot 0)
assign mem_va         = alu_result_mem_0;
assign mem_cacop      = cacop_0 & valid_0[MEM] & ~ mem_excp_0;
assign mem_cacop_code = cacop_code_0;
assign mem_abort      = mem_excp_0 | flush[MEM] | swap_branch_redirect;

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

// A swapped MUL computes in u_mul_0 but its product belongs to physical lane
// 1; the slot-1 multiplier is used only by non-swapped slot-1 MULs.
assign result_mem_1 = ({32{cur_mul_pos_1 & ~ mem_swap & ~ mem_inject_mul}} & mul_result_1) |
                      ({32{cur_mul_pos_1 & (mem_swap | mem_inject_mul)}} & mul_result_0) |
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
// In a swapped pair slot 1 is the older ALU/MUL; if the younger slot-0
// load/store takes an exception it must still write before the exception is
// taken.  wb_swap is only true for that swapped pair.
assign rf_we_1    = gr_we_1[WB] && valid_1[WB] && (~ wb_flush | wb_swap);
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
assign mem_tlb_chk = valid_0[MEM] & ~ swap_branch_redirect
                   & (mem_en_0 | (cacop_0 & cacop_code_0[4]))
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
// WB write-order for a swapped pair: physical slot 0 is the younger
// load/store and slot 1 is the older ALU/MUL/branch.  Feed the older write on
// port 0 and the younger on port 1 so the existing write-first bypass and the
// RF write priority both let the program-order-younger instruction win.
wire        rf_we_p0   = wb_swap ? rf_we_1   : rf_we_0;
wire [ 4:0] rf_waddr_p0 = wb_swap ? rf_waddr_1 : rf_waddr_0;
wire [31:0] rf_wdata_p0 = wb_swap ? rf_wdata_1 : rf_wdata_0;
wire        rf_we_p1   = wb_swap ? rf_we_0   : rf_we_1;
wire [ 4:0] rf_waddr_p1 = wb_swap ? rf_waddr_0 : rf_waddr_1;
wire [31:0] rf_wdata_p1 = wb_swap ? rf_wdata_0 : rf_wdata_1;

regfile u_regfile(
    .clk      (clk           ),
    .raddr1_0 (id_rf_raddr1_0),
    .rdata1_0 (id_rf_rdata1_0),
    .raddr2_0 (id_rf_raddr2_0),
    .rdata2_0 (id_rf_rdata2_0),
    .raddr1_1 (id_rf_raddr1_1),
    .rdata1_1 (id_rf_rdata1_1),
    .raddr2_1 (id_rf_raddr2_1),
    .rdata2_1 (id_rf_rdata2_1),
    .we_0     (rf_we_p0      ),
    .waddr_0  (rf_waddr_p0   ),
    .wdata_0  (rf_wdata_p0   ),
    .we_1     (rf_we_p1      ),
    .waddr_1  (rf_waddr_p1   ),
    .wdata_1  (rf_wdata_p1   ),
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
    .mclk           (mclk           ),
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
    .mem_pre_va         (premem_va_lo               ),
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
// than the trigger in WB.  A slot-0 branch redirect discards the paired slot 1
// that was issued in the same cycle; its branch entry stays at the tail.
assign cq_trunc     = wb_flush
                    | (br_pend & br_pend_took & ~ br_pend_1);
assign cq_trunc_idx = wb_flush ? cq_idx_0_wb
                    : (branch_lane1_redirect ? cq_idx_1_mem : cq_idx_0_mem);
assign cq_trunc_diff= cq_trunc_idx - cq_head;
wire   cq_swap_exc  = wb_flush & wb_swap;
assign cq_trunc_tail = cq_swap_exc ? cq_idx_0_wb : (cq_trunc_idx + 3'd1);
assign cq_trunc_count = cq_swap_exc ? {1'b0, cq_trunc_diff}
                                    : ({1'b0, cq_trunc_diff} + 4'd1);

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
            // A swapped pair may take an exception from its younger slot-0
            // load/store.  Slot 1 is the older ALU/MUL and must still complete
            // and be reported to the trace; slot 0 (the faulting memory op)
            // and everything younger are dropped.
            if (cq_swap_exc && valid_1[WB]) begin
                cq_done[cq_idx_1_wb]  <= 1'b1;
                cq_we[cq_idx_1_wb]    <= rf_we_1;
                cq_wdata[cq_idx_1_wb] <= rf_wdata_1;
            end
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
            cq_pc[cq_tail]    <= pc_0[ID];
            cq_dest[cq_tail]  <= id_dest_0;
            cq_we[cq_tail]    <= 1'b0;
            cq_wdata[cq_tail] <= 32'b0;
            cq_done[cq_tail]  <= 1'b0;
        end
        if (id_issue_1 & ~ cq_trunc) begin
            cq_pc[cq_tail + 3'd1]    <= pc_1[ID];
            cq_dest[cq_tail + 3'd1]  <= id_dest_1;
            cq_we[cq_tail + 3'd1]    <= 1'b0;
            cq_wdata[cq_tail + 3'd1] <= 32'b0;
            cq_done[cq_tail + 3'd1]  <= 1'b0;
        end
        if (id_inject & ~ cq_trunc) begin
            cq_pc[cq_tail]    <= pc_0[ID];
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
