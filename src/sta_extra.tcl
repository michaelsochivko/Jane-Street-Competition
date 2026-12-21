# Extra per-corner timing reports for a design with SRAM macros. LibreLane's sta/corner.tcl sources this
# file in every STA step through STA_EXTRA_CORNER_TCL_FILE ($corner_name is set by the caller); the
# lines between %OL_CREATE_REPORT and %OL_END_REPORT become <step>/<corner>/sram.rpt.
# Reported: worst setup path out of each SRAM (clock-to-DOUT + logic), into its address pins, into its
# other inputs, the same for hold, the worst flop-to-flop path that does not touch an SRAM, and the
# number of registers clocked on the falling edge (half-cycle paths).
puts "%OL_CREATE_REPORT sram.rpt"
puts "======================= $corner_name Corner: SRAM and flop-to-flop paths ======================="
set _flops [list]
set _mems [list]
foreach _c [all_registers -cells] {
    if { [string match "RM_IHPSG13*" [get_property $_c ref_name]] } { lappend _mems $_c } else { lappend _flops $_c }
}
puts "registers: [llength $_flops] flip-flops, [llength $_mems] SRAM macros"
puts "registers clocked on the falling edge: [llength [all_registers -cells -fall_clock [all_clocks]]]"
set _f {slew cap fanout}
foreach _m $_mems {
    set _n [get_full_name $_m]
    puts "\n############ $_n : SETUP, SRAM data out -> flops (worst 2) ############"
    report_checks -path_delay max -from [get_pins $_n/A_CLK] -fields $_f -format full_clock_expanded -group_path_count 2
    puts "\n############ $_n : SETUP, flops -> SRAM address (worst 2) ############"
    report_checks -path_delay max -to [get_pins $_n/A_ADDR*] -fields $_f -format full_clock_expanded -group_path_count 2
    puts "\n############ $_n : SETUP, flops -> SRAM data in, bit mask, enables (worst 1) ############"
    report_checks -path_delay max -to [get_pins [list $_n/A_DIN* $_n/A_BM* $_n/A_WEN $_n/A_REN $_n/A_MEN]] -fields $_f -format full_clock_expanded -group_path_count 1
    puts "\n############ $_n : HOLD, at the SRAM inputs (worst 1) ############"
    report_checks -path_delay min -to [get_pins [list $_n/A_ADDR* $_n/A_DIN* $_n/A_BM* $_n/A_WEN $_n/A_REN $_n/A_MEN]] -fields $_f -format full_clock_expanded -group_path_count 1
    puts "\n############ $_n : HOLD, SRAM data out -> flops (worst 1) ############"
    report_checks -path_delay min -from [get_pins $_n/A_CLK] -fields $_f -format full_clock_expanded -group_path_count 1
}
puts "\n############ SETUP, flip-flop -> flip-flop, no SRAM, no port (worst 1) ############"
report_checks -path_delay max -from $_flops -to $_flops -fields $_f -format full_clock_expanded -group_path_count 1
puts "\n############ SETUP, input port -> anything (worst 1) ############"
report_checks -path_delay max -from [all_inputs] -fields $_f -group_path_count 1
puts "\n############ SETUP, anything -> output port (worst 1) ############"
report_checks -path_delay max -to [all_outputs] -fields $_f -group_path_count 1
puts "%OL_END_REPORT"
