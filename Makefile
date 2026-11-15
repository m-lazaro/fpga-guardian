# FPGA Guardian -- build, lint and formal targets.
# The open toolchain (OSS CAD Suite) lives on the JUEGOS disk; override
# OSS_CAD if it moves. Nothing is installed system-wide.
OSS_CAD ?= /media/marcos/JUEGOS/herramientas/oss-cad-suite
export PATH := $(OSS_CAD)/bin:$(PATH)

RTL := rtl/sync2.v rtl/quad_decoder.v rtl/pos_tracker.v rtl/adc_front.v \
       rtl/guardian_core.v rtl/guardian_top.v

.PHONY: all params lint prove bmc cover prove-top cover-top formal clean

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

clean:
	rm -rf formal/*/ obj_dir
