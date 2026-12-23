# Chip-level tests of chip A (tt_um_kairos_p5) through its pins. cocotb 2.1 + Icarus.
#   make                       RTL (behavioural memories, latches and clock gates)
#   make MACRO=yes             RTL with the foundry's behavioural models of the SRAM macros
#   make GATES=yes MACRO=yes   the routed netlist in gate_level_netlist.v (copied in by the layout loop),
#                              with the PDK's functional cell models (PDK_ROOT must be set), as the TT flow does
SIM ?= icarus
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src
PROJECT_SOURCES = project.v kairos_core.v kairos_lane.v kairos_mem.v host_spi.v rv_core.v kairos_cells.v

ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD       = sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))
COMPILE_ARGS    += -DKAIROS_BEHAV
ifeq ($(MACRO),yes)
SRAM_DIR ?= $(PWD)/sram_model
SIM_BUILD = sim_build/rtl_macro
VERILOG_SOURCES += $(SRAM_DIR)/RM_IHPSG13_1P_256x32_c2_bm_bist.v $(SRAM_DIR)/RM_IHPSG13_1P_512x32_c2_bm_bist.v
VERILOG_SOURCES += $(SRAM_DIR)/RM_IHPSG13_1P_core_behavioral_bm_bist.v
COMPILE_ARGS += -DKAIROS_MACRO -DFUNCTIONAL
endif

else

# Gate level simulation:
SIM_BUILD      ?= sim_build/gl
COMPILE_ARGS    += -DGL_TEST
COMPILE_ARGS    += -DFUNCTIONAL
COMPILE_ARGS    += -DSIM
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v
GL_NETLIST ?= $(PWD)/gate_level_netlist.v
VERILOG_SOURCES += $(GL_NETLIST)
SRAM_DIR ?= $(PWD)/sram_model
VERILOG_SOURCES += $(SRAM_DIR)/RM_IHPSG13_1P_256x32_c2_bm_bist.v $(SRAM_DIR)/RM_IHPSG13_1P_512x32_c2_bm_bist.v
VERILOG_SOURCES += $(SRAM_DIR)/RM_IHPSG13_1P_core_behavioral_bm_bist.v

endif

COMPILE_ARGS    += -I$(SRC_DIR)
COMPILE_ARGS    += -g2012
VERILOG_SOURCES += $(PWD)/tb.v
TOPLEVEL = tb
COCOTB_TEST_MODULES ?= test,test_a1

include $(shell cocotb-config --makefiles)/Makefile.sim
