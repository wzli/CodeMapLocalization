PYTHON ?= $(shell [ -x .venv/bin/python ] && echo .venv/bin/python || echo python3)

all: seq_gen map_gen core

seq_gen:
	$(MAKE) -C seq_gen

map_gen:
	$(MAKE) -C map_gen

core:
	$(MAKE) -C core

test: core
	$(MAKE) -C core test

benchmark: core
	$(PYTHON) sim/benchmark.py

dataset: core
	$(PYTHON) sim/dataset_gen.py

eval-dataset: core
	$(PYTHON) sim/eval_dataset.py

sim: core
	$(PYTHON) sim/sim_gui.py

esp32-build:
	./esp32/run_idf.sh build

esp32-qemu:
	./esp32/run_idf.sh qemu

regenerate-map: seq_gen map_gen
	./seq_gen/build/seq_gen 16 sequences/gs_dmls_16.yaml
	./map_gen/build/map_gen -o core/src/cm2_map_index.c -m sim/test_map_256.pgm -x 0 -y 0 -w 256 -h 256 -p 16 -d 0.625 sequences/gs_dmls_16.yaml

clean:
	$(MAKE) -C seq_gen clean
	$(MAKE) -C map_gen clean
	$(MAKE) -C core clean

.PHONY: all seq_gen map_gen core test benchmark sim regenerate-map clean
