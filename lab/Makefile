CC = aarch64-linux-gnu-gcc
CXX = aarch64-linux-gnu-g++
CFLAGS = -O3 -mcpu=cortex-a76.cortex-a55 -Wall
ULD = ../资料/DuckBuddy/tof/vendor
OPI = ../code/orangepi
all: build/store build/period build/bench build/tof
build:
	mkdir -p $@
build/%: %.c | build
	$(CC) $(CFLAGS) $< -o $@
build/tof: tof.c $(ULD)/probe.c $(ULD)/platform.c $(ULD)/vl53l5cx/vl53l5cx_api.c | build
	$(CC) -O2 -I$(ULD)/vl53l5cx -DTOF_PLATFORM=VL53L5CX_Platform $^ -o $@
