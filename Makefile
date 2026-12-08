.PHONY: install test bench render demo lint

PY ?= python3

install:
	$(PY) -m pip install -e ".[dev]"

test:
	$(PY) -m pytest -q

bench:
	$(PY) -m stopbench.run --out results/

render:
	$(PY) -m ptm.cli render-showcase --out results/gifs

demo:
	$(PY) -m ptm.cli demo

lint:
	$(PY) -m ruff check src tests stopbench
