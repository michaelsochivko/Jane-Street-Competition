# Formal and structural checks. Needs Yosys, SymbiYosys and yices (OSS CAD Suite).
all: lane core shadow rv structural

mutate:
	python3 mutate.py
	python3 mutate_rv.py

lane:
	sby -f lane.sby full
	sby -f lane.sby light

core:
	sby -f core.sby

shadow:
	sby -f shadow.sby

rv:
	sby -f rv_core.sby prove
	sby -f rv_core.sby cover

structural:
	yosys -q -l structural.log structural.ys

.PHONY: all lane core shadow rv structural mutate
