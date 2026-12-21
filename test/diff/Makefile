SIM ?= icarus
TOPLEVEL_LANG ?= verilog
SRC ?= $(PWD)/../../src
VERILOG_SOURCES = $(SRC)/kairos_core.v $(SRC)/kairos_lane.v $(SRC)/kairos_mem.v $(SRC)/rv_core.v $(PWD)/tb_core.v
COMPILE_ARGS += -g2012
TOPLEVEL = tb_core
COCOTB_TEST_MODULES = test_diff
include $(shell cocotb-config --makefiles)/Makefile.sim
