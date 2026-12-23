# Constraints for placement, clock-tree synthesis and timing repair of chip C' (PNR_SDC_FILE).
# Sign-off timing does NOT use this file: it keeps the flow's default constraints.
# This file is the default (base.sdc) plus two statements about the latch storage.
if { [info exists ::env(FALLBACK_SDC)] } { source $::env(FALLBACK_SDC) } else { source $::env(SCRIPTS_DIR)/base.sdc }

set _latd [list]
foreach _c [get_cells *] {
    if { [get_property $_c ref_name] eq "sg13cmos5l_dlhrq_1" } { lappend _latd {*}[get_pins "[get_full_name $_c]/D"] }
}
puts "pnr_latch.sdc: [llength $_latd] latch data pins"
if { [llength $_latd] } {
    # 1. A latch that is written from a flip-flop clocked by the same edge that opens it always borrows time,
    #    so the setup check AT its D pin shows slack 0 and can never show more. With the flow's 3 ns repair
    #    margin the timing repair then works on every latch for ever (first trial: 2,809 endpoints, no
    #    progress). The check at D is dropped here; paths THROUGH the open latch to the next register are
    #    still timed.
    set_false_path -setup -to $_latd
    # 2. Host-written configuration: bus_wdata changes only in the clock in which bus_we is high and the
    #    latches open in the next clock (the write contract), so a path from bus_wdata through a
    #    configuration latch has two clocks.
    set _bw [get_nets {bus_wdata[*]}]
    if { [llength $_bw] && 0 } {
        set_multicycle_path -setup 2 -through $_bw -through $_latd
        set_multicycle_path -hold 1 -through $_bw -through $_latd
    }
}
