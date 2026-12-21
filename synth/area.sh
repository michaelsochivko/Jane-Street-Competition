#!/usr/bin/env bash
# Quick area-only synthesis of the whole chip (the area step of lab/common/synth_ihp.sh, same
# commands) with top-level parameter overrides, used to price each slimming step.
#   synth/area.sh <tag> [NAME=value ...]      e.g.  synth/area.sh s2 L1_CRC=1 NCELL=4
# Writes synth/steps/<tag>.txt (the Yosys stat) and prints cells, flops and cell area.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); P=$(dirname "$HERE")
TAG="$1"; shift
LIBDIR="${IHP_LIBDIR:-$HOME/oss-cad-suite/pdk-ihp}"
TYP="$LIBDIR/sg13g2_stdcell_typ_1p20V_25C.lib"
SRAMLIBS=""; for f in "$LIBDIR"/sram/*_typ_1p20V_25C.lib; do SRAMLIBS="$SRAMLIBS read_liberty -lib -ignore_miss_func $f;"; done
CH=""; for kv in "$@"; do CH="$CH -chparam ${kv%%=*} ${kv##*=}"; done
mkdir -p "$HERE/steps"
SRCS="${SRCS:-$P/src/project.v $P/src/kairos_core.v $P/src/kairos_lane.v $P/src/kairos_mem.v $P/src/host_spi.v $P/src/rv_core.v}"
yosys -q -l "$HERE/steps/$TAG.log" -p "
  $SRAMLIBS
  read_verilog -sv -DSYNTHESIS -DKAIROS_MACRO $SRCS;
  hierarchy -check -top ${TOP:-tt_um_kairos_p4} $CH;
  synth -flatten -top ${TOP:-tt_um_kairos_p4};
  dfflibmap -liberty $TYP;
  abc -liberty $TYP -D 20000;
  opt_clean -purge;
  tee -o $HERE/steps/$TAG.txt stat -liberty $TYP;
" >/dev/null 2>&1 || { echo "synthesis failed, see $HERE/steps/$TAG.log"; exit 1; }
python3 "$HERE/area_stat.py" "$HERE/steps/$TAG.txt" "$TAG" "$*" | tee -a "$HERE/steps/summary.txt"
