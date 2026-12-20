SHELL = /bin/bash
CC = aarch64-linux-gnu-gcc
CXX = aarch64-linux-gnu-g++
CFLAGS = -O3 -mcpu=cortex-a76.cortex-a55 -Wall
ULD = ../资料/DuckBuddy/tof/vendor
OPI = ../code/orangepi
.PHONY: all modules cache-module
all: build/store build/period build/bench build/tof build/ipc build/lab.bin build/imu
build:
	mkdir -p $@
build/%: %.c | build
	$(CC) $(CFLAGS) $< -o $@
build/tof: tof.c $(ULD)/probe.c $(ULD)/platform.c $(ULD)/vl53l5cx/vl53l5cx_api.c | build
	$(CC) -O2 -I$(ULD)/vl53l5cx -DTOF_PLATFORM=VL53L5CX_Platform $^ -o $@
RV = riscv64-unknown-elf-
FW = $(OPI)/e902/firmware
build/ipc: e902/client.cpp e902/mail.h | build
	$(CXX) $(CFLAGS) $< -o $@
build/lab.bin: e902/firmware.cpp e902/mail.h $(FW)/start.S $(FW)/link.ld | build
	$(RV)g++ -std=c++17 -march=rv32emc_zicsr -mabi=ilp32e -O3 -flto -msmall-data-limit=0 -fno-exceptions -fno-rtti -ffreestanding -nostdlib -T$(FW)/link.ld $(FW)/start.S $< -lgcc -o build/lab.elf
	$(RV)size build/lab.elf
	$(RV)objcopy -O binary build/lab.elf $@
modules: | build
	mkdir -p build/ipc-driver
	cp $(OPI)/driver/{pdb_uart.c,rt_core.h,uart_stats.h,Makefile} build/ipc-driver/
	sed -i 's/duckbuddy-e902.bin/duckbuddy-lab.bin/' build/ipc-driver/rt_core.h
	$(MAKE) -C build/ipc-driver ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- KDIR=$(abspath $(KDIR))
build/imu: imu.cpp $(OPI)/io/uart.cpp | build
	$(CXX) $(CFLAGS) $^ -o $@
cache-module:
	$(MAKE) -C $(KDIR) ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- M=$(CURDIR)/cache modules
