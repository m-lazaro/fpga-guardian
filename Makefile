# FPGA Guardian -- build, lint and formal targets.
# The open toolchain (OSS CAD Suite) lives on the JUEGOS disk; override
# OSS_CAD if it moves. Nothing is installed system-wide.
OSS_CAD ?= /media/marcos/JUEGOS/herramientas/oss-cad-suite
export PATH := $(OSS_CAD)/bin:$(PATH)

RTL := rtl/guardian_core.v

.PHONY: all params lint prove bmc cover formal clean

all: lint formal

# Regenerate the synthesis parameters from the physical limits
params:
	python3 tools/params.py > rtl/guardian_params.vh

lint:
	verilator --lint-only -Wall -Wno-WIDTH -Irtl --top-module guardian_core $(RTL)

prove:
	cd formal && sby -f guardian_core.sby prove

bmc:
	cd formal && sby -f guardian_core.sby bmc

cover:
	cd formal && sby -f guardian_core.sby cover

formal: prove bmc cover

clean:
	rm -rf formal/guardian_core_prove formal/guardian_core_bmc formal/guardian_core_cover obj_dir
