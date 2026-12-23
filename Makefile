export PROJECT_ROOT=$(shell pwd)
export USER_ID=$(shell id -u)
export GROUP_ID=$(shell id -g)
export DRI_RENDER_GID=$(shell stat -c '%g' /dev/dri/renderD* 2>/dev/null | head -n 1)
export DRI_CARD_GID=$(shell stat -c '%g' /dev/dri/card* 2>/dev/null | head -n 1)

.DEFAULT_GOAL := ros2-up
SCAN ?= fresh
CAR ?= prius
GUI ?= true
AUTO ?= 0
DOMAIN ?= 42
RATE ?= 1.0
REGENERATE ?= 0
SNAKE ?= 1
SIDE_MODE ?= egor_v2
SPEED ?= 100
export SCAN CAR GUI AUTO DOMAIN RATE REGENERATE SPEED SIDE_MODE

.PHONY: wash
wash:
	$(if $(strip $(SPEED_FACTOR)),$(error SPEED_FACTOR заменён на SPEED — процент от 10 до 100))
	@test -n "$$(docker compose ps --status running -q ros2)" || docker compose up -d ros2
	@tty_flag=; if ! test -t 0; then tty_flag=-T; fi; \
	docker compose exec $$tty_flag ros2 bash tools/wash_demo.sh \
	    --scan "$$SCAN" --car "$$CAR" --gui "$$GUI" --domain "$$DOMAIN" --rate "$$RATE" \
	    $(if $(filter 1,$(AUTO)),--auto) $(if $(filter 1,$(REGENERATE)),--regenerate) \
	    $(if $(filter 1,$(SNAKE)),--snake) --speed-percent "$$SPEED" --side-mode "$$SIDE_MODE"

ros2-up:
	@xhost local:; \
	docker compose up --build -d ros2

ros2-enter:
	@docker compose exec ros2 bash

ros2-down:
	@docker compose down ros2

isaac_sim-up:
	@xhost local:; \
	mkdir -p ~/docker/isaac-sim/{cache/main,cache/computecache,cache/kit,config,logs,pkg}; \
	sudo chown -R 1234:1234 ~/docker/isaac-sim ~/.cache/ov/hub; \
	docker compose up --build -d isaac_sim_hub isaac_sim

isaac_sim-enter:
	@docker compose exec isaac_sim bash

isaac_sim-down:
	@sudo rm -rf ~/docker/isaac-sim; \
	docker compose down isaac_sim isaac_sim_hub
