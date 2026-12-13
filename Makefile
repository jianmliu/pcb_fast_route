.PHONY: build test clean

CC ?= cc
PYTHON ?= python3

build: src/pcb_fast_route/_grid_astar.so

src/pcb_fast_route/_grid_astar.so: src/pcb_fast_route/_grid_astar.c
	$(CC) -O3 -shared -fPIC -o $@ $<

test: build
	PYTHONPATH=src $(PYTHON) -m pytest -q

clean:
	rm -f src/pcb_fast_route/_grid_astar.so
	rm -rf build dist *.egg-info .pytest_cache src/**/__pycache__ tests/__pycache__
