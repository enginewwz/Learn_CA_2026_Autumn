# Resolve everything relative to this script, so the flow also works when
# Vivado is launched from another directory.
set ScriptDir  [file normalize [file dirname [info script]]]
set ProjectDir [file normalize $ScriptDir/project]

if {[file exists $ProjectDir]} {
    file delete -force $ProjectDir
    puts "Folder deleted: $ProjectDir"
}

create_project -force loongson $ProjectDir -part xc7a200tfbg676-1

# Add conventional sources
add_files -scan_for_includes [glob -nocomplain $ScriptDir/../rtl/*.v]
add_files -scan_for_includes $ScriptDir/../rtl/axi_wrap
add_files -scan_for_includes $ScriptDir/../rtl/CONFREG
add_files -scan_for_includes $ScriptDir/../rtl/ram_wrap

# Add the checked-in IPs: axi_ram / clk_pll / axi_crossbar_1x2.
#
# UG835: "IP and Block Design sources are not added through the add_files
# command. These are compound files that are supported by separate commands
# such as import_ip, read_bd, and read_ip."
# The previous `add_files -quiet [glob .../*.xci]` therefore added nothing
# (and -quiet hid it), leaving get_ips empty -- that is why Vivado could not
# find these three IPs even though the .xci files are on disk.
set IpXciList [lsort [glob -nocomplain $ScriptDir/../rtl/xilinx_ip/*/*.xci]]
if {[llength $IpXciList] == 0} {
    error "no .xci found under $ScriptDir/../rtl/xilinx_ip"
}
puts "checked-in IP .xci: $IpXciList"
foreach xci $IpXciList {
    puts "read_ip $xci"
    read_ip $xci
}

# --- clocking: 18 ns CPU / 9 ns memory --------------------------------------
# This is the 55.556 MHz / 111.111 MHz PLL pair that has been validated on
# board.  clk_out1 (cpu_clk) = 55.556 MHz -> 18 ns, clk_out2 (timer_clk, also
# mem_clk) = 111.111 MHz -> 9 ns.  The 100 MHz input and the 2:1 ratio are
# unchanged; the PLL takes VCO=1000 MHz and divides by 18 / 9.
# Set the requested frequencies on the IP after read_ip, so the checked-in
# .xci can stay generic and this script is the single source of truth for the
# project clocking.
set ClkPll [get_ips -quiet clk_pll]
if {[llength $ClkPll]} {
    set_property -dict [list \
        CONFIG.CLKOUT1_REQUESTED_OUT_FREQ {55.556} \
        CONFIG.CLKOUT2_REQUESTED_OUT_FREQ {111.111} \
    ] $ClkPll
    puts "clk_pll: clk_out1 (cpu_clk) = 55.556 MHz / 18 ns"
    puts "clk_pll: clk_out2 (timer_clk = mem_clk) = 111.111 MHz / 9 ns"
} else {
    puts "WARNING: clk_pll IP not found; 18 ns / 9 ns clocking was not applied"
}

# --- the four cache RAM IPs --------------------------------------------------
# icache.v / dcache.v instantiate FOUR MORE RAMs that are not in
# rtl/xilinx_ip; they used to live only in the git-ignored project/ tree that
# this script deletes at the top.  Regenerate them as blk_mem_gen 8.4:
#   inst_ram :  64 x 512, single port,      WRITE_FIRST (64B icache line)
#   tagvd64  :  64 x  22, single port,      NO_CHANGE   (icache tag + valid + dirty)
#   data_ram :  64 x 512, pseudo dual port, NO_CHANGE   (64B dcache line,
#              byte-write enable so a store updates only its 4-byte word)
#   tagvd    :  64 x  22, pseudo dual port, NO_CHANGE   (dcache tag + valid + dirty)
#
# The two dcache RAMs are *pseudo dual port* (= Vivado's Simple_Dual_Port_RAM):
# a write port A plus a read port B, so dcache.v can write a store hit in the
# same cycle it issues the next access's lookup.  A read of the address that
# port A writes in that cycle returns the OLD contents -- blk_mem_gen has no
# write-first path to port B and dcache.v bypasses the store data itself, so do
# NOT enable any write-through option here.
#   single port : clka, ena, wea[0:0], addra[A-1:0], dina[W-1:0], douta[W-1:0]
#   pseudo dual : clka, ena, wea[B-1:0] (byte enables for data_ram),
#                 addra[A-1:0], dina[W-1:0],
#                 clkb, enb, addrb[A-1:0], doutb[W-1:0]
# (addra/addrb are 6 bits for both caches -- 64 sets -- and clkb is tied to clk
# in dcache.v, the two ports are not independent)
# local_testbench/cache_ram_sim.v is the iverilog stand-in for the same
# contract.
#
# bp.v (branch predictor, not wired into the core yet) adds three more pseudo
# dual port RAMs, same contract:
#   btb_tgt  : 512 x 30  (BTB target va[31:2])
#   btb_tag  : 512 x 22  (BTB {va[31:12], type[1:0]})
#   bht      : 2048 x  2 (BHT 2bit counter, one table per pc[2])
proc make_cache_ram {name width depth mode ports} {
    global ScriptDir
    if {[file exists $ScriptDir/../rtl/xilinx_ip/$name/$name.xci]} {
        puts "cache RAM IP $name: using checked-in ../rtl/xilinx_ip/$name/$name.xci"
        return
    }
    create_ip -name blk_mem_gen -vendor xilinx.com -library ip -version 8.4 \
              -module_name $name
    set ByteWE false
    set ByteSize 9
    if {$name eq "data_ram"} {
        set ByteWE true
        set ByteSize 8
    }
    set Common [list \
        CONFIG.PRIM_type_to_Implement {BRAM} \
        CONFIG.Byte_Size $ByteSize \
        CONFIG.Write_Width_A $width \
        CONFIG.Write_Depth_A $depth \
        CONFIG.Enable_A {Use_ENA_Pin} \
        CONFIG.Use_Byte_Write_Enable $ByteWE \
        CONFIG.Enable_32bit_Address {false} \
        CONFIG.Load_Init_File {false} \
    ]
    if {$ports eq "sdp"} {
        set Cfg [concat $Common [list \
            CONFIG.Memory_Type {Simple_Dual_Port_RAM} \
            CONFIG.Read_Width_A $width \
            CONFIG.Read_Width_B $width \
            CONFIG.Write_Width_B $width \
            CONFIG.Operating_Mode_A {NO_CHANGE} \
            CONFIG.Enable_B {Use_ENB_Pin} \
            CONFIG.Register_PortB_Output_of_Memory_Primitives {false} \
            CONFIG.Use_RSTB_Pin {false} \
        ]]
    } else {
        set Cfg [concat $Common [list \
            CONFIG.Memory_Type {Single_Port_RAM} \
            CONFIG.Read_Width_A $width \
            CONFIG.Operating_Mode_A $mode \
            CONFIG.Register_PortA_Output_of_Memory_Primitives {false} \
            CONFIG.Use_RSTA_Pin {false} \
        ]]
    }
    set_property -dict $Cfg [get_ips $name]
    generate_target {instantiation_template synthesis simulation} [get_ips $name]
    puts "cache RAM IP $name: generated ($depth x $width, $mode, $ports)"
}

make_cache_ram inst_ram 512  64 WRITE_FIRST sp
make_cache_ram tagvd64   22  64 NO_CHANGE   sp
make_cache_ram data_ram 512  64 NO_CHANGE   sdp
make_cache_ram tagvd     22  64 NO_CHANGE   sdp
make_cache_ram btb_tgt   30 512 NO_CHANGE   sdp
make_cache_ram btb_tag   22 512 NO_CHANGE   sdp
make_cache_ram bht        2 2048 NO_CHANGE  sdp

# Fail loudly if any IP did not make it into the project, instead of letting
# synthesis/simulation report "module not found" much later.
foreach ip {axi_ram clk_pll axi_crossbar_1x2 inst_ram data_ram tagvd tagvd64 \
            btb_tgt btb_tag bht} {
    if {[llength [get_ips -quiet $ip]] == 0} {
        error "IP '$ip' is missing from the project (see the messages above)"
    }
}

# The AXI RAM's program image.  Its xci points at
#   ../../../../../func/obj/inst_ram.coe      (relative to the IP directory)
# and Vivado writes <ip>/axi_ram.mif from it together with the output products.
# A *.mif left over from an older build is a DIFFERENT program (EXP=19 vs the
# current EXP=23) and the sim would silently run off into that old code (the
# classic symptom: pc never gets past 1c000008).  Drop it, then let
# generate_target rebuild it from the COE.
set AxiRamDir  [file normalize $ScriptDir/../rtl/xilinx_ip/axi_ram]
set AxiRamMif  [file join $AxiRamDir axi_ram.mif]
set AxiRamCoe  [file normalize $AxiRamDir/../../../../../func/obj/inst_ram.coe]
if {[file exists $AxiRamMif]} {
    puts "removing stale generated file $AxiRamMif"
    file delete -force $AxiRamMif
}
if {![file exists $AxiRamCoe]} {
    error "program image missing: $AxiRamCoe  (run 'make EXP=23' in exp/func first)"
}
puts "axi_ram program image (COE) = $AxiRamCoe"

# Generate every IP's output products now.  In project mode Vivado would do
# this lazily, but doing it here makes the project immediately usable in a
# batch run as well.
set AllIps [get_ips]
puts "IPs in project: $AllIps"
if {[catch {generate_target all $AllIps} err]} {
    puts "WARNING: generate_target all failed: $err"
}

if {![file exists $AxiRamMif]} {
    puts "WARNING: $AxiRamMif was NOT regenerated -- check that the axi_ram COE\
          path above resolves, otherwise the sim loads the wrong/no program"
} else {
    puts "axi_ram.mif regenerated: [file size $AxiRamMif] bytes"
}

# Add simulation files
add_files -fileset sim_1 $ScriptDir/../testbench

# Add myCPU
add_files -scan_for_includes $ScriptDir/../../../myCPU

# Add constraints
add_files -fileset constrs_1 -quiet $ScriptDir/constraints

set_property -name "top" -value "tb_top" -objects  [get_filesets sim_1]
set_property -name "xsim.simulate.log_all_signals" -value "1" -objects [get_filesets sim_1]
