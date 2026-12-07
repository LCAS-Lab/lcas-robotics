SHELL := /bin/bash
.DEFAULT_GOAL := help
.PHONY: help check host-check setup-host fetch-isaac fetch-vendor base image verify shell

help:
	@printf '%s\n' 'LCAS Robotics — M1 integration' \
	  '  make check        Syntax-check local and test scripts (no Docker)' \
	  '  make host-check   Read-only Linux / Jetson host inventory' \
	  '  make setup-host   Install pinned Python host tools into user venv' \
	  '  make fetch-isaac  Fetch pinned NVIDIA build tooling' \
	  '  make base         Build official Isaac ROS foundation' \
	  '  make image        Build LCAS extension of local foundation' \
	  '  make verify       Isolated ROS package and GPU smoke checks' \
	  '  make shell        Open isolated development shell' \
	  '  make fetch-vendor Fetch pinned AUBO source (no build or launch)' \
	  '  make aubo-inspect Inspect original AUBO image identity' \
	  '  make aubo-image   Build independent legacy AUBO candidate' \
	  '  make aubo-verify  Isolated AUBO candidate smoke checks' \
	  '  make aubo-shell   Open isolated AUBO candidate shell' \
	  '  make aubo-test-mock Run isolated mock trajectory regression' \
	  '  make integrated-image Build AUBO on Isaac ROS foundation' \
	  '  make integrated-verify Verify AUBO, MoveIt and CUDA' \
	  '  make integrated-test-mock Run integrated mock regression' \
	  '  make integrated-shell Open integrated development shell' \
	  '  make test-list    List regression tests' \
	  '  make test-all     Run all functional mock regressions'

check:
	@for f in scripts/*.sh tests/*/*.sh; do bash -n "$$f" || exit; done
	@echo 'Shell syntax checks passed (not a runtime qualification).'

host-check:
	@bash scripts/host-check.sh

fetch-isaac:
	@bash scripts/fetch.sh isaac

fetch-vendor:
	@bash scripts/fetch.sh vendor

base:
	@bash scripts/docker.sh base

image:
	@bash scripts/docker.sh image

verify:
	@bash scripts/docker.sh verify

shell:
	@bash scripts/docker.sh shell

.PHONY: aubo-inspect aubo-image aubo-build aubo-verify aubo-shell

aubo-inspect:
	@bash scripts/aubo-baseline.sh inspect

aubo-image:
	@bash scripts/aubo-baseline.sh image

aubo-build: aubo-image

aubo-verify:
	@bash scripts/aubo-baseline.sh verify

aubo-shell:
	@bash scripts/aubo-baseline.sh shell

setup-host:
	@bash scripts/setup-host.sh

.PHONY: aubo-test-mock
aubo-test-mock:
	@bash tests/mock/run.sh

.PHONY: integrated-image

integrated-image:
	@bash scripts/aubo-baseline.sh integrated-image

.PHONY: integrated-verify integrated-test-mock integrated-shell

integrated-verify:
	@bash scripts/docker.sh integrated-verify

integrated-test-mock:
	@bash tests/mock/run.sh integrated

integrated-shell:
	@bash scripts/docker.sh integrated-shell

.PHONY: integrated-shell-gui

integrated-shell-gui:
	@bash scripts/docker.sh integrated-shell-gui

# M1.9 unified regression interface
.PHONY: test-list test-smoke test-mock

test-list:
	@python3 tests/run_all.py --list

test-smoke:
	@python3 tests/run_all.py --group smoke

test-mock:
	@python3 tests/run_all.py --group mock

# M1.9 MoveIt numerical regressions (shared clean build)
.PHONY: test-moveit test-kinematics test-collision test-planning test-totg

test-moveit:
	@python3 tests/run_all.py --group moveit

test-kinematics:
	@python3 tests/run_all.py --group kinematics

test-collision:
	@python3 tests/run_all.py --group collision

test-planning:
	@python3 tests/run_all.py --group planning

test-totg:
	@python3 tests/run_all.py --group totg

# M1.9 headless Servo and full functional suite
.PHONY: test-servo test-all

test-servo:
	@python3 tests/run_all.py --group servo

test-all:
	@python3 tests/run_all.py --all
