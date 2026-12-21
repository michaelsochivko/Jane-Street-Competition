# Makefile
# See https://docs.cocotb.org/en/stable/quickstart.html for more info

# defaults
SIM ?= icarus
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src
PROJECT_SOURCES = project.v kairos_core.v kairos_lane.v kairos_mem.v host_spi.v rv_core.v

ifeq ($(YOSYS_GL),yes)

# Local gate-level simulation of the Yosys generic-gate netlist (make -C ../gl first).
# Run with GATES=yes as well, so that the long tests are skipped.
SIM_BUILD				= sim_build/ygl
VERILOG_SOURCES += $(PWD)/../gl/tt_um_kairos_p4_yosys.v $(shell yosys-config --datdir 2>/dev/null || echo /usr/share/yosys)/simcells.v

else ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD				= sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))

else

# Gate level simulation:
SIM_BUILD				= sim_build/gl
COMPILE_ARGS    += -DGL_TEST
COMPILE_ARGS    += -DFUNCTIONAL
COMPILE_ARGS    += -DSIM
# Cell models for the PDK in $(PDK) (ihp-sg13cmos5l or ihp-sg13g2), e.g. sg13cmos5l_stdcell.v
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v
# Newer PDK versions ship the UDP (user-defined primitive) models in a separate file
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v

# this gets copied in by the GDS action workflow
VERILOG_SOURCES += $(PWD)/gate_level_netlist.v

# The routed netlist instantiates the three SRAM macros: add the foundry's behavioural models
# (test/sram_model, as in Tiny Tapeout's SRAM example). Not needed with YOSYS_GL.
SRAM_DIR ?= $(PWD)/sram_model
VERILOG_SOURCES += $(SRAM_DIR)/RM_IHPSG13_1P_256x32_c2_bm_bist.v $(SRAM_DIR)/RM_IHPSG13_1P_512x32_c2_bm_bist.v
VERILOG_SOURCES += $(SRAM_DIR)/RM_IHPSG13_1P_core_behavioral_bm_bist.v

endif

# Allow sharing configuration between design and testbench via `include`:
COMPILE_ARGS 		+= -I$(SRC_DIR)
COMPILE_ARGS 		+= -g2012

# Include the testbench sources:
VERILOG_SOURCES += $(PWD)/tb.v
TOPLEVEL = tb

# List test modules to run, separated by commas and without the .py suffix:
COCOTB_TEST_MODULES = test

# MACRO=yes: simulate with the foundry's own behavioural models of the SRAM macros
# (RM_IHPSG13_1P_256x32/512x32) instead of the behavioural arrays in src/kairos_mem.v.
ifeq ($(MACRO),yes)
ifneq ($(GATES),yes)
SRAM_DIR ?= $(PWD)/sram_model
SIM_BUILD = sim_build/rtl_macro
VERILOG_SOURCES += $(SRAM_DIR)/RM_IHPSG13_1P_256x32_c2_bm_bist.v $(SRAM_DIR)/RM_IHPSG13_1P_512x32_c2_bm_bist.v
VERILOG_SOURCES += $(SRAM_DIR)/RM_IHPSG13_1P_core_behavioral_bm_bist.v
COMPILE_ARGS += -DKAIROS_MACRO -DFUNCTIONAL
endif
endif

# include cocotb's make rules to take care of the simulator setup
include $(shell cocotb-config --makefiles)/Makefile.sim
