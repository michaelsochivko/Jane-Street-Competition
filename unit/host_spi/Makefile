SIM ?= icarus
TOPLEVEL_LANG ?= verilog
VERILOG_SOURCES = $(PWD)/../../src/host_spi.v $(PWD)/tb_host_spi.v
TOPLEVEL = tb_host_spi
COCOTB_TEST_MODULES = test_host_spi
include $(shell cocotb-config --makefiles)/Makefile.sim
