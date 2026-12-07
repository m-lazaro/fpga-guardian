# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Marcos Lázaro Díaz
# FPGA Guardian -- build, lint, formal, simulation and synthesis targets.
# The open toolchain (OSS CAD Suite) lives on the JUEGOS disk; override
# OSS_CAD if it moves. Nothing is installed system-wide.
OSS_CAD ?= /media/marcos/JUEGOS/herramientas/oss-cad-suite
export PATH := $(OSS_CAD)/bin:$(PATH)

RTL := rtl/sync2.v rtl/quad_decoder.v rtl/pos_tracker.v rtl/adc_front.v \
       rtl/guardian_core.v rtl/guardian_top.v

.PHONY: all params lint prove bmc cover prove-top cover-top formal mutants sim \
        campaign campaign-dry analyze paper-data paper synth synth-ice40 synth-ecp5 clean

# Closed-loop bench model around the RTL (protocol v0, section 4).
# Verilator's own make defaults to -Os; -O3 gives the same results faster.
SIM_DIR := sim/build
sim: $(SIM_DIR)/bench

$(SIM_DIR)/bench: $(RTL) rtl/guardian_params.vh sim/bench.cpp
	verilator --cc --exe --build -O3 --x-assign fast --x-initial fast -Wno-WIDTH \
	  -CFLAGS "-march=native" -MAKEFLAGS "OPT_FAST=-O3 OPT_SLOW=-O2 OPT_GLOBAL=-O3" \
	  -Irtl --top-module guardian_top -Mdir $(SIM_DIR) -o bench $(RTL) sim/bench.cpp

# Simulation campaign (protocol v0, sections 4 and 5). The master seed is
# fixed in sim/master_seed.txt before the run (the second campaign, with
# D9: sim/master_seed_d9.txt; the third, with D10: sim/master_seed_d10.txt;
# the fourth, with D11: sim/master_seed_d11.txt).
# The session keeps the computer awake, runs at low priority and resumes if
# started again.
# Extra options go in ARGS, e.g. make campaign ARGS=--poweroff
CAMPAIGN ?= results/campaign
SEED_FILE ?= sim/master_seed.txt
campaign: sim
	systemd-inhibit --what=idle:sleep --who=guardian --why="simulation campaign" \
	  nice -n 10 python3 sim/campaign.py --out $(CAMPAIGN) \
	  --master-seed $$(cat $(SEED_FILE)) $(ARGS)

# A short dry run with another master seed, so that the campaign's own
# seeds are not seen before the code is frozen
campaign-dry: sim
	rm -rf results/dry
	python3 sim/campaign.py --out results/dry --master-seed 1 --runs 3 \
	  --clean-runs 2 --clean-seconds 20 --allow-dirty

analyze:
	python3 tools/analyze.py $(CAMPAIGN)

# Preprint 0: numbers, tables and figures from the four campaigns in
# results/ (published on Zenodo), then the PDF with Tectonic, which lives on
# the JUEGOS disk together with its package cache.
TECTONIC_DIR ?= /media/marcos/JUEGOS/herramientas/tectonic
paper-data:
	python3 tools/paper.py results paper/generated

paper: paper-data
	mkdir -p paper/build
	cd paper && TECTONIC_CACHE_DIR=$(TECTONIC_DIR)/cache XDG_CACHE_HOME=$(TECTONIC_DIR)/cache \
	  $(TECTONIC_DIR)/bin/tectonic -X compile --outdir build main.tex

# Synthesis and place and route with the open flow. The parallel test buses
# of guardian_top need more pins than small packages have, so the parts are
# an iCE40 HX8K (CT256) and an ECP5 25F (CABGA256).
SYN := syn/build
synth: synth-ice40 synth-ecp5

synth-ice40: $(RTL) rtl/guardian_params.vh
	mkdir -p $(SYN)
	yosys -q -l $(SYN)/ice40_yosys.log -p "read_verilog -Irtl $(RTL); synth_ice40 -top guardian_top -json $(SYN)/ice40.json; tee -o $(SYN)/ice40_stat.txt stat"
	nextpnr-ice40 -q -l $(SYN)/ice40_pnr.log --hx8k --package ct256 --freq 12 \
	  --pcf-allow-unconstrained --json $(SYN)/ice40.json --asc $(SYN)/ice40.asc \
	  --report $(SYN)/ice40_report.json
	icepack $(SYN)/ice40.asc $(SYN)/ice40.bin

synth-ecp5: $(RTL) rtl/guardian_params.vh
	mkdir -p $(SYN)
	yosys -q -l $(SYN)/ecp5_yosys.log -p "read_verilog -Irtl $(RTL); synth_ecp5 -top guardian_top -json $(SYN)/ecp5.json; tee -o $(SYN)/ecp5_stat.txt stat"
	nextpnr-ecp5 -q -l $(SYN)/ecp5_pnr.log --25k --package CABGA256 --freq 12 \
	  --lpf-allow-unconstrained --json $(SYN)/ecp5.json --textcfg $(SYN)/ecp5.config \
	  --report $(SYN)/ecp5_report.json
	ecppack $(SYN)/ecp5.config $(SYN)/ecp5.bit

all: lint formal

# Regenerate the synthesis parameters from the physical limits
params:
	python3 tools/params.py > rtl/guardian_params.vh

lint:
	verilator --lint-only -Wall -Wno-WIDTH -Irtl --top-module guardian_top $(RTL)

# Safety core alone
prove:
	cd formal && sby -f guardian_core.sby prove

bmc:
	cd formal && sby -f guardian_core.sby bmc

cover:
	cd formal && sby -f guardian_core.sby cover

# Whole guardian, pins to outputs
prove-top:
	cd formal && sby -f guardian_top.sby prove

cover-top:
	cd formal && sby -f guardian_top.sby cover

formal: prove bmc cover prove-top cover-top

# Broken copies of the core: the bounded check must fail on each
mutants:
	python3 formal/mutants.py

clean:
	rm -rf formal/*/ obj_dir $(SIM_DIR) $(SYN)
