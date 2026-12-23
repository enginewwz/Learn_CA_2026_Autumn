module simu_top
#(
    `ifdef AXI128
        parameter   DATA_WIDTH = 128, 
    `elsif AXI64
        parameter   DATA_WIDTH = 64, 
    `else
        parameter   DATA_WIDTH = 32, 
    `endif


    `ifdef ADDR64
        parameter   BUS_WIDTH  = 64,
        parameter   CPU_WIDTH  = 64
    `else
        parameter   BUS_WIDTH  = 32,
        parameter   CPU_WIDTH  = 32
    `endif


)(
    input                       aclk,
    input                       cpu_clk,       // mirrors aclk (kept for perf probe)
    input                       aresetn, 

    //input  [  7             :0] intrpt,
    input                       enable_delay,
    input  [  22            :0] random_seed,
    // ram 
    output                      ram_ren  ,
    output [BUS_WIDTH-1     :0] ram_raddr,
    input  [DATA_WIDTH-1    :0] ram_rdata,
    output [DATA_WIDTH/8-1  :0] ram_wen  ,
    output [BUS_WIDTH-1     :0] ram_waddr,
    output [DATA_WIDTH-1    :0] ram_wdata
    // debug
    
    ,
    output [CPU_WIDTH-1     :0] debug0_wb_pc      ,
    output                      debug0_wb_rf_wen  ,
    output [  4             :0] debug0_wb_rf_wnum ,
    output [CPU_WIDTH-1     :0] debug0_wb_rf_wdata
    
    `ifdef CPU_2CMT
    ,
    output [CPU_WIDTH-1     :0] debug1_wb_pc      ,
    output                      debug1_wb_rf_wen  ,
    output [  4             :0] debug1_wb_rf_wnum ,
    output [CPU_WIDTH-1     :0] debug1_wb_rf_wdata
    `endif
    
    ,

    output [31:0] num_data,
    output        open_trace,
    output        num_monitor,       
    output [ 7:0] confreg_uart_data,
    output        write_uart_valid,

	output	   [127:0] uart_ctr_bus,

    inout             uart_rx,
    inout             uart_tx,

    output     [15:0] led,          
    output     [1 :0] led_rg0,      
    output     [1 :0] led_rg1,      
    output     [7 :0] num_csn,      
    output     [6 :0] num_a_g,      
    input      [7 :0] switch,       
    output     [3 :0] btn_key_col,  
    input      [3 :0] btn_key_row,  
    input      [1 :0] btn_step      


);

`ifndef RAND_TEST
assign num_data          = soc.confreg.num_data         ; 
assign open_trace        = soc.confreg.open_trace       ; 
assign num_monitor       = soc.confreg.num_monitor      ;
assign confreg_uart_data = soc.confreg.confreg_uart_data;
assign write_uart_valid  = soc.confreg.write_uart_valid ;
`endif

soc_top #(
    .BUS_WIDTH(BUS_WIDTH),
    .DATA_WIDTH(DATA_WIDTH), 
    .CPU_WIDTH(CPU_WIDTH)
)
    soc(
    .aclk        (aclk        ),
    .cpu_clk     (cpu_clk     ),
    .aresetn     (aresetn     ), 

    //.intrpt      (intrpt      ),
    .enable_delay(enable_delay),
    .random_seed (random_seed ),
    
    // ram
    .sram_ren  (ram_ren  ),
    .sram_raddr(ram_raddr),
    .sram_rdata(ram_rdata),
    .sram_wen  (ram_wen  ),
    .sram_waddr(ram_waddr),
    .sram_wdata(ram_wdata)

    ,
    .debug0_wb_pc      (debug0_wb_pc      ),// O, 64 
    .debug0_wb_rf_wen  (debug0_wb_rf_wen  ),// O, 4  
    .debug0_wb_rf_wnum (debug0_wb_rf_wnum ),// O, 5  
    .debug0_wb_rf_wdata(debug0_wb_rf_wdata) // O, 64 

    `ifdef CPU_2CMT
    ,
    .debug1_wb_pc      (debug1_wb_pc      ),// O, 64 
    .debug1_wb_rf_wen  (debug1_wb_rf_wen  ),// O, 4  
    .debug1_wb_rf_wnum (debug1_wb_rf_wnum ),// O, 5  
    .debug1_wb_rf_wdata(debug1_wb_rf_wdata) // O, 64 
    `endif
    ,
    .UART_RX             (uart_rx         ),
    .UART_TX             (uart_tx         ),

    // For confreg
    .led                 (led           ),
    .led_rg0             (led_rg0       ),
    .led_rg1             (led_rg1       ),
    .num_csn             (num_csn       ),
    .num_a_g             (num_a_g       ),
    .switch              (switch        ),
    .btn_key_col         (btn_key_col   ),
    .btn_key_row         (btn_key_row   ),
    .btn_step            (btn_step      )

);

//use for simulation
assign uart_ctr_bus = {
					   	simu_top.soc.APB_DEV.uart0.PWDATA			  ,
					   	{28'b0, simu_top.soc.APB_DEV.uart0.PADDR[3:0]},
					   	{31'b0, simu_top.soc.APB_DEV.uart0.PWRITE 	 },
						{31'b0, simu_top.soc.APB_DEV.uart0.PENABLE	 }
					   };



// ---------------------------------------------------------------------------
// perf_probe: testbench-only counters for the perf-firmware run.
//   sampled while OPEN_TRACE is high (the firmware times the same window with
//   rdcntv); prints at the closing edge.  Counters live in the testbench, not
//   in exp/myCPU.
// ---------------------------------------------------------------------------
reg         perf_probe_on = 1'b0;
integer     perf_probe_window = 0;
reg [63:0]  pp_cycles, pp_inst, pp_no_ret, pp_dual;
reg [63:0]  pp_if_stall, pp_if_wait, pp_if_qfull, pp_if_memread, pp_if_refill, pp_if_tlb, pp_if_other;
reg [63:0]  pp_id_stall, pp_mem_stall, pp_mem_wait, pp_div;
reg [63:0]  pp_mem_memread, pp_mem_refill, pp_mem_tlb, pp_mem_wb;
reg [63:0]  pp_br, pp_bp_miss, pp_cond, pp_cond_miss, pp_dir_miss, pp_tgt_miss, pp_false_pred;
reg [63:0]  pp_ic_use, pp_ic_hit, pp_ic_refill, pp_dc_use, pp_dc_hit, pp_dc_refill;
reg [63:0]  pp_dc_ld_miss, pp_dc_st_miss;
reg [63:0]  pp_issue0, pp_issue1, pp_inject, pp_early;
reg [63:0]  pp_id_fw, pp_id_csr, pp_br_pend;

task perf_probe_clear;
    begin
        pp_cycles<=0; pp_inst<=0; pp_no_ret<=0; pp_dual<=0;
        pp_if_stall<=0; pp_if_wait<=0; pp_if_qfull<=0;
        pp_if_memread<=0; pp_if_refill<=0; pp_if_tlb<=0; pp_if_other<=0;
        pp_id_stall<=0; pp_mem_stall<=0; pp_mem_wait<=0; pp_div<=0;
        pp_mem_memread<=0; pp_mem_refill<=0; pp_mem_tlb<=0; pp_mem_wb<=0;
        pp_br<=0; pp_bp_miss<=0; pp_cond<=0; pp_cond_miss<=0;
        pp_dir_miss<=0; pp_tgt_miss<=0; pp_false_pred<=0;
        pp_ic_use<=0; pp_ic_hit<=0; pp_ic_refill<=0;
        pp_dc_use<=0; pp_dc_hit<=0; pp_dc_refill<=0;
        pp_dc_ld_miss<=0; pp_dc_st_miss<=0;
        pp_issue0<=0; pp_issue1<=0; pp_inject<=0; pp_early<=0;
        pp_id_fw<=0; pp_id_csr<=0; pp_br_pend<=0;
    end
endtask

task perf_probe_print;
    input integer id;
    input [31:0] phase;
    real ipc, bp_rate, cond_rate, ic_rate, dc_rate;
    begin
        ipc = (pp_cycles != 0) ? (pp_inst * 1.0 / pp_cycles) : 0.0;
        bp_rate = (pp_br != 0) ? (pp_bp_miss * 100.0 / pp_br) : 0.0;
        cond_rate = (pp_cond != 0) ? (pp_cond_miss * 100.0 / pp_cond) : 0.0;
        ic_rate = (pp_ic_use != 0) ? (pp_ic_use - pp_ic_hit) * 100.0 / pp_ic_use : 0.0;
        dc_rate = (pp_dc_use != 0) ? (pp_dc_use - pp_dc_hit) * 100.0 / pp_dc_use : 0.0;
        $display("=== PERF_PROBE window %0d phase=%0d ===", id, phase);
        $display("  cycles=%0d instructions=%0d IPC=%.3f no_retire=%0d dual=%0d issue0=%0d issue1=%0d inject=%0d early=%0d",
                 pp_cycles, pp_inst, ipc, pp_no_ret, pp_dual, pp_issue0, pp_issue1, pp_inject, pp_early);
        $display("  IF_stall=%0d (%.1f%%) if_pending=%0d (%.1f%%) queue_full=%0d if_memread=%0d if_refill=%0d if_tlb=%0d if_other=%0d",
                 pp_if_stall, pp_if_stall*100.0/pp_cycles,
                 pp_if_wait, pp_if_wait*100.0/pp_cycles, pp_if_qfull,
                 pp_if_memread, pp_if_refill, pp_if_tlb, pp_if_other);
        $display("  ID_stall=%0d (fw=%0d csr=%0d) MEM_stall=%0d (%.1f%%) mem_wait=%0d mem_memread=%0d mem_refill=%0d mem_tlb=%0d mem_wb=%0d div=%0d br_pend=%0d",
                 pp_id_stall, pp_id_fw, pp_id_csr, pp_mem_stall, pp_mem_stall*100.0/pp_cycles, pp_mem_wait,
                 pp_mem_memread, pp_mem_refill, pp_mem_tlb, pp_mem_wb, pp_div, pp_br_pend);
        $display("  branches=%0d cond=%0d bp_miss=%0d (all %.2f%% cond %.2f%%) dir_miss=%0d tgt_miss=%0d false_pred=%0d",
                 pp_br, pp_cond, pp_bp_miss, bp_rate, cond_rate,
                 pp_dir_miss, pp_tgt_miss, pp_false_pred);
        $display("  icache_use=%0d hit=%0d miss=%.2f%% refills=%0d", pp_ic_use, pp_ic_hit, ic_rate, pp_ic_refill);
        $display("  dcache_use=%0d hit=%0d miss=%.2f%% refills=%0d load_miss=%0d store_miss=%0d",
                 pp_dc_use, pp_dc_hit, dc_rate, pp_dc_refill, pp_dc_ld_miss, pp_dc_st_miss);
    end
endtask

always @(posedge cpu_clk) begin
    if (!aresetn) begin
        perf_probe_on <= 1'b0;
        perf_probe_window <= 0;
        perf_probe_clear;
    end else begin
        if (!perf_probe_on && open_trace) begin
            perf_probe_on <= 1'b1;
            perf_probe_clear;
        end else if (perf_probe_on && open_trace) begin
            pp_cycles <= pp_cycles + 1;
            pp_inst   <= pp_inst + soc.cpu.u_cpu.cq_retire_count;
            if (soc.cpu.u_cpu.cq_retire_count == 0) pp_no_ret <= pp_no_ret + 1;
            if (soc.cpu.u_cpu.cq_retire_count == 2) pp_dual <= pp_dual + 1;
            pp_issue0 <= pp_issue0 + soc.cpu.u_cpu.id_issue_0;
            pp_issue1 <= pp_issue1 + soc.cpu.u_cpu.id_issue_1;
            pp_inject <= pp_inject + soc.cpu.u_cpu.id_inject;
            pp_early  <= pp_early + (soc.cpu.u_cpu.slot1_advance & ~soc.cpu.u_cpu.allow[2]);

            pp_if_stall <= pp_if_stall + soc.cpu.u_cpu.stall[0];
            if (soc.cpu.u_cpu.stall[0]) begin
                if (soc.cpu.u_cpu.if_pending) begin
                    pp_if_wait <= pp_if_wait + 1;
                    if (soc.cpu.u_cpu.u_mmu.if_state[4])      pp_if_memread <= pp_if_memread + 1;
                    else if (soc.cpu.u_cpu.u_mmu.if_state[5]) pp_if_refill <= pp_if_refill + 1;
                    else if (soc.cpu.u_cpu.u_mmu.if_state[1]) pp_if_tlb <= pp_if_tlb + 1;
                    else                                       pp_if_other <= pp_if_other + 1;
                end else
                    pp_if_qfull <= pp_if_qfull + 1;
            end
            pp_id_stall  <= pp_id_stall + soc.cpu.u_cpu.stall[1];
            if (soc.cpu.u_cpu.stall[1]) begin
                if (soc.cpu.u_cpu.id_fw_pending_0) pp_id_fw <= pp_id_fw + 1;
                if (soc.cpu.u_cpu.csr_ser_busy)    pp_id_csr <= pp_id_csr + 1;
            end
            if (soc.cpu.u_cpu.br_miss_id) pp_br_pend <= pp_br_pend + 1;
            pp_mem_stall <= pp_mem_stall + soc.cpu.u_cpu.stall[2];
            if (soc.cpu.u_cpu.stall[2]) begin
                if (soc.cpu.u_cpu.mem_pending) pp_mem_wait <= pp_mem_wait + 1;
                if (soc.cpu.u_cpu.div_stall)   pp_div <= pp_div + 1;
                if (soc.cpu.u_cpu.u_mmu.mem_state[4]) pp_mem_memread <= pp_mem_memread + 1;
                if (soc.cpu.u_cpu.u_mmu.mem_state[5]) pp_mem_refill <= pp_mem_refill + 1;
                if (soc.cpu.u_cpu.u_mmu.mem_state[1]) pp_mem_tlb <= pp_mem_tlb + 1;
                if (soc.cpu.u_cpu.u_mmu.mem_state[3]) pp_mem_wb <= pp_mem_wb + 1;
            end

            if (soc.cpu.u_cpu.id_br_resolve_0) begin
                pp_br <= pp_br + 1;
                if (soc.cpu.u_cpu.id_br_cond_0) pp_cond <= pp_cond + 1;
                if (soc.cpu.u_cpu.br_miss_id_0) begin
                    pp_bp_miss <= pp_bp_miss + 1;
                    if (soc.cpu.u_cpu.id_br_cond_0) pp_cond_miss <= pp_cond_miss + 1;
                    if (soc.cpu.u_cpu.pred_id_0 != soc.cpu.u_cpu.br_taken_id_0)
                        pp_dir_miss <= pp_dir_miss + 1;
                    else pp_tgt_miss <= pp_tgt_miss + 1;
                end
            end
            if (soc.cpu.u_cpu.id_br_resolve_1) begin
                pp_br <= pp_br + 1;
                if (soc.cpu.u_cpu.id_br_cond_1) pp_cond <= pp_cond + 1;
                if (soc.cpu.u_cpu.br_miss_id_1) begin
                    pp_bp_miss <= pp_bp_miss + 1;
                    if (soc.cpu.u_cpu.id_br_cond_1) pp_cond_miss <= pp_cond_miss + 1;
                    if (soc.cpu.u_cpu.pred_id_1 != soc.cpu.u_cpu.br_taken_id_1)
                        pp_dir_miss <= pp_dir_miss + 1;
                    else pp_tgt_miss <= pp_tgt_miss + 1;
                end
            end
            if ((soc.cpu.u_cpu.br_miss_id_0 && !soc.cpu.u_cpu.id_br_is_0) ||
                (soc.cpu.u_cpu.br_miss_id_1 && !soc.cpu.u_cpu.id_is_br_1))
                pp_false_pred <= pp_false_pred + 1;

            if (soc.cpu.u_cpu.u_mmu.ic_read_use) begin
                pp_ic_use <= pp_ic_use + 1;
                if (soc.cpu.u_cpu.u_mmu.ic_read_hit) pp_ic_hit <= pp_ic_hit + 1;
            end
            if (soc.cpu.u_cpu.u_mmu.ic_refill_we) pp_ic_refill <= pp_ic_refill + 1;
            if (soc.cpu.u_cpu.u_mmu.dc_read_use) begin
                pp_dc_use <= pp_dc_use + 1;
                if (soc.cpu.u_cpu.u_mmu.dc_read_hit) pp_dc_hit <= pp_dc_hit + 1;
                else if (soc.cpu.u_cpu.mem_we_0) pp_dc_st_miss <= pp_dc_st_miss + 1;
                else pp_dc_ld_miss <= pp_dc_ld_miss + 1;
            end
            if (soc.cpu.u_cpu.u_mmu.dc_refill_we) pp_dc_refill <= pp_dc_refill + 1;
        end else if (perf_probe_on && !open_trace) begin
            perf_probe_on <= 1'b0;
            perf_probe_window <= perf_probe_window + 1;
            perf_probe_print(perf_probe_window, soc.confreg.cr0);
        end
    end
end

endmodule
