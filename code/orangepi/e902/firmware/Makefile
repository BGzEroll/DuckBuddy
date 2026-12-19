CROSS ?= riscv64-unknown-elf-
FLAGS = -march=rv32emc_zicsr -mabi=ilp32e -O3 -flto -msmall-data-limit=0 -fno-exceptions -fno-rtti -ffreestanding -nostdlib -Tlink.ld
build/io.bin: start.S io.cpp ../shared.h ../../../protocol/codec.h ../../../protocol/gateway.h link.ld Makefile
	mkdir -p build
	$(CROSS)g++ $(FLAGS) -std=c++17 start.S io.cpp -lgcc -o build/io.elf
	$(CROSS)size build/io.elf
	$(CROSS)objcopy -O binary build/io.elf $@
