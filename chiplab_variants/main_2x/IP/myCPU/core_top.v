// ===========================================================================
// core_top -- chiplab glue around exp/myCPU/mycpu_top
//
//   * renames what the SoC expects (break_point / infor_flag / reg_num /
//     ws_valid / rf_rdata) and ties the unused ones off
//   * 32-bit AXI: the SoC's arlen / awlen are 4 bits, the core drives 8
//     (the bridge never uses more than 15 beats, so the upper bits are 0)
//   * 4-bit debug_wb_rf_we -> 1-bit wen for the difftest commit
//   * one DifftestInstrCommit per slot (CPU_2CMT)
// ===========================================================================
module core_top(
    input  wire        aclk,
    input  wire        mclk,
    input  wire        aresetn,

    input  wire [ 7:0] intrpt,          // unused: the core has no hw interrupt

    // AXI read address
    output wire [ 3:0] arid,
    output wire [31:0] araddr,
    output wire [ 3:0] arlen,
    output wire [ 2:0] arsize,
    output wire [ 1:0] arburst,
    output wire [ 1:0] arlock,
    output wire [ 3:0] arcache,
    output wire [ 2:0] arprot,
    output wire        arvalid,
    input  wire        arready,

    // AXI read data
    input  wire [ 3:0] rid,
    input  wire [31:0] rdata,
    input  wire [ 1:0] rresp,
    input  wire        rlast,
    input  wire        rvalid,
    output wire        rready,

    // AXI write address
    output wire [ 3:0] awid,
    output wire [31:0] awaddr,
    output wire [ 3:0] awlen,
    output wire [ 2:0] awsize,
    output wire [ 1:0] awburst,
    output wire [ 1:0] awlock,
    output wire [ 3:0] awcache,
    output wire [ 2:0] awprot,
    output wire        awvalid,
    input  wire        awready,

    // AXI write data
    output wire [ 3:0] wid,
    output wire [31:0] wdata,
    output wire [ 3:0] wstrb,
    output wire        wlast,
    output wire        wvalid,
    input  wire        wready,

    // AXI write response
    input  wire [ 3:0] bid,
    input  wire [ 1:0] bresp,
    input  wire        bvalid,
    output wire        bready,

    // SoC debug / trace hooks the core does not implement
    input  wire        break_point,
    input  wire        infor_flag,
    input  wire [ 4:0] reg_num,
    output wire        ws_valid,
    output wire [31:0] rf_rdata,

    // trace debug interface: slot 0
    output wire [31:0] debug0_wb_pc,
    output wire        debug0_wb_rf_wen,
    output wire [ 4:0] debug0_wb_rf_wnum,
    output wire [31:0] debug0_wb_rf_wdata,
    `ifdef CPU_2CMT
    // trace debug interface: slot 1
    output wire [31:0] debug1_wb_pc,
    output wire        debug1_wb_rf_wen,
    output wire [ 4:0] debug1_wb_rf_wnum,
    output wire [31:0] debug1_wb_rf_wdata,
    `endif
);

wire [ 7:0] arlen_i, awlen_i;
wire [ 3:0] wb_rf_we_0, wb_rf_we_1;
wire        wb_valid_0, wb_valid_1;

assign arlen = arlen_i[3:0];
assign awlen = awlen_i[3:0];

assign debug0_wb_rf_wen = wb_rf_we_0[0];

assign ws_valid = 1'b0;
assign rf_rdata = 32'b0;

mycpu_top u_cpu(
    .aclk     (aclk     ),
    .mclk     (mclk     ),
    .aresetn  (aresetn  ),

    .arid     (arid     ),
    .araddr   (araddr   ),
    .arlen    (arlen_i  ),
    .arsize   (arsize   ),
    .arburst  (arburst  ),
    .arlock   (arlock   ),
    .arcache  (arcache  ),
    .arprot   (arprot   ),
    .arvalid  (arvalid  ),
    .arready  (arready  ),

    .rid      (rid      ),
    .rdata    (rdata    ),
    .rresp    (rresp    ),
    .rlast    (rlast    ),
    .rvalid   (rvalid   ),
    .rready   (rready   ),

    .awid     (awid     ),
    .awaddr   (awaddr   ),
    .awlen    (awlen_i  ),
    .awsize   (awsize   ),
    .awburst  (awburst  ),
    .awlock   (awlock   ),
    .awcache  (awcache  ),
    .awprot   (awprot   ),
    .awvalid  (awvalid  ),
    .awready  (awready  ),

    .wid      (wid      ),
    .wdata    (wdata    ),
    .wstrb    (wstrb    ),
    .wlast    (wlast    ),
    .wvalid   (wvalid   ),
    .wready   (wready   ),

    .bid      (bid      ),
    .bresp    (bresp    ),
    .bvalid   (bvalid   ),
    .bready   (bready   ),

    .debug_wb_pc       (debug0_wb_pc      ),
    .debug_wb_rf_we    (wb_rf_we_0        ),
    .debug_wb_rf_wnum  (debug0_wb_rf_wnum ),
    .debug_wb_rf_wdata (debug0_wb_rf_wdata),
    .debug_wb_valid    (wb_valid_0        ),

    .debug_wb_pc_1       (debug1_wb_pc      ),
    .debug_wb_rf_we_1    (wb_rf_we_1        ),
    .debug_wb_rf_wnum_1  (debug1_wb_rf_wnum ),
    .debug_wb_rf_wdata_1 (debug1_wb_rf_wdata),
    .debug_wb_valid_1    (wb_valid_1        )
);

`ifdef CPU_2CMT
assign debug1_wb_rf_wen = wb_rf_we_1[0];
`else
wire [31:0] debug1_wb_pc;
wire [ 4:0] debug1_wb_rf_wnum;
wire [31:0] debug1_wb_rf_wdata;
`endif

DifftestInstrCommit commit0(
    .clock         (aclk                  ),
    .coreid        (8'd0                  ),
    .index         (8'd0                  ),
    .valid         (wb_valid_0            ),
    .pc            ({32'b0, debug0_wb_pc} ),
    .instr         (32'd0                 ),
    .skip          (1'b0                  ),
    .is_TLBFILL    (1'b0                  ),
    .TLBFILL_index (5'd0                  ),
    .is_CNTinst    (1'b0                  ),
    .timer_64_value(64'd0                 ),
    .wen           (debug0_wb_rf_wen      ),
    .wdest         ({3'b0, debug0_wb_rf_wnum}),
    .wdata         ({32'b0, debug0_wb_rf_wdata}),
    .csr_rstat     (1'b0                  ),
    .csr_data      (32'd0                 )
);

`ifdef CPU_2CMT
DifftestInstrCommit commit1(
    .clock         (aclk                  ),
    .coreid        (8'd0                  ),
    .index         (8'd1                  ),
    .valid         (wb_valid_1            ),
    .pc            ({32'b0, debug1_wb_pc} ),
    .instr         (32'd0                 ),
    .skip          (1'b0                  ),
    .is_TLBFILL    (1'b0                  ),
    .TLBFILL_index (5'd0                  ),
    .is_CNTinst    (1'b0                  ),
    .timer_64_value(64'd0                 ),
    .wen           (debug1_wb_rf_wen      ),
    .wdest         ({3'b0, debug1_wb_rf_wnum}),
    .wdata         ({32'b0, debug1_wb_rf_wdata}),
    .csr_rstat     (1'b0                  ),
    .csr_data      (32'd0                 )
);
`endif

endmodule
