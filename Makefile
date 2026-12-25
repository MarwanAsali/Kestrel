# Kestrel commands.
#
#   make build   compile the C code and unit tests
#   make test    run the C tests (normal and with sanitizers), the replay tests and the
#                requirement trace check. `make -j3 test` runs them side by side.
#   make sim     fly the scripted JSBSim flight and plot it into logs/
#   make results run every replay scenario and update the README tables and plots
#   make trace   update docs/trace_matrix.md
#
# These use .venv if it exists (create it with `make venv`), otherwise the tools on PATH.
# To run any of them inside the pinned Docker image, add the docker- prefix, for example
# `make docker-test`. Docker builds go to build-docker/ and ignore .venv, so the two never mix.

VENV_BIN := $(if $(wildcard .venv/bin/python),.venv/bin/,)
PYTHON   := $(if $(VENV_BIN),$(VENV_BIN)python,python3)
CMAKE    := $(VENV_BIN)cmake
CTEST    := $(VENV_BIN)ctest
BUILD    ?= build
IMAGE    ?= kestrel-tools

# Where the Python code finds the compiled flight software
export KESTREL_BUILD := $(BUILD)/plain

.PHONY: build build-sanitize test test-c test-plain test-sanitize test-py trace trace-check \
        sim results venv docker-image

build:
	$(CMAKE) -S . -B $(BUILD)/plain
	$(CMAKE) --build $(BUILD)/plain

build-sanitize:
	$(CMAKE) -S . -B $(BUILD)/sanitize -DKESTREL_SANITIZE=ON
	$(CMAKE) --build $(BUILD)/sanitize

test: test-c test-py trace-check

test-c: test-plain test-sanitize

test-plain: build
	$(CTEST) --test-dir $(BUILD)/plain --output-on-failure --no-tests=error

test-sanitize: build-sanitize
	$(CTEST) --test-dir $(BUILD)/sanitize --output-on-failure --no-tests=error

test-py: build
	$(PYTHON) -m pytest tests/replay -v

trace:
	$(PYTHON) tools/trace.py

trace-check:
	$(PYTHON) tools/trace.py --check

results: build
	$(PYTHON) sim/report.py

sim:
	$(PYTHON) sim/jsbsim_env.py --out logs/flight.csv
	$(PYTHON) sim/plots.py logs/flight.csv --out logs/flight.png

venv:
	python3 -m venv .venv
	.venv/bin/python -m pip install -r requirements.txt

docker-image:
	docker build --platform linux/amd64 -t $(IMAGE) .

docker-%: docker-image
	docker run --rm --platform linux/amd64 --user "$$(id -u):$$(id -g)" \
		-v "$(CURDIR)":/work $(IMAGE) make $* VENV_BIN= BUILD=build-docker
