# Sign-off constraints (SIGNOFF_SDC_FILE): exactly the flow's default constraints, nothing added.
# LibreLane's STAPostPNR would otherwise fall back to PNR_SDC_FILE (pnr_latch.sdc), which adds two latch
# exceptions that are meant for placement and timing repair only. Sourcing base.sdc keeps sign-off
# unweakened and portable (no absolute path). base.sdc itself sets or unsets propagated clocks
# (set_propagated_clock), so LibreLane's reader adds nothing of its own.
if { [info exists ::env(FALLBACK_SDC)] } { source $::env(FALLBACK_SDC) } else { source $::env(SCRIPTS_DIR)/base.sdc }
