RATE ?= 4000
WORDS ?= 4
RTT_DIV ?= 16
ELF = build/imu-$(RATE)-$(RTT_DIV)-$(WORDS).elf
CPU = -mcpu=cortex-m0plus -mthumb
FLAGS = -std=c++17 -O2 -g -Wall -Wextra -fno-tree-loop-distribute-patterns -fno-exceptions -fno-rtti -fno-math-errno -ffunction-sections -fdata-sections
OCD = openocd -c "gdb_port disabled; tcl_port disabled; telnet_port disabled" -f interface/cmsis-dap.cfg -f target/stm32g0x.cfg -c "adapter speed 4000"
CORE = mpu_armv7.h core_cm0plus.h cmsis_compiler.h cmsis_gcc.h cmsis_version.h
DEVICE = stm32g031xx.h system_stm32g0xx.h
.PHONY: all flash rtt clean
all: $(ELF)

$(ELF): $(wildcard *.cpp *.h) Makefile flash.ld $(addprefix build/include/,$(CORE) $(DEVICE))
	arm-none-eabi-g++ $(CPU) $(FLAGS) -Ibuild/include -DFIFO_WORDS=$(WORDS) -DPOLL_HZ=$(RATE) -DRTT_DIV=$(RTT_DIV) *.cpp --specs=nano.specs -nostartfiles -Tflash.ld -Wl,--gc-sections -lm -o $@
	arm-none-eabi-size $@

$(addprefix build/include/,$(CORE)): build/include/%:
	mkdir -p $(@D)
	curl -fsSL --retry 2 https://raw.githubusercontent.com/ARM-software/CMSIS_5/5.9.0/CMSIS/Core/Include/$* -o $@.tmp
	mv $@.tmp $@

$(addprefix build/include/,$(DEVICE)): build/include/%:
	mkdir -p $(@D)
	curl -fsSL --retry 2 https://raw.githubusercontent.com/STMicroelectronics/cmsis-device-g0/v1.4.4/Include/$* -o $@.tmp
	mv $@.tmp $@

flash: $(ELF)
	$(OCD) -c "program $(ELF) verify reset exit"

clean:
	rm -rf build

rtt:
	python3 -B rtt.py $(OCD) -c 'tcl_port pipe; init; rtt setup 0x20000000 8192 "SEGGER RTT"; rtt start; rtt polling_interval 5; rtt server start 9090 0'
