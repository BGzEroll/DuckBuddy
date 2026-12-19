SRC := main.cpp imu.cpp stream.cpp units.cpp bus.cpp servo.cpp transport.cpp
CORE := mpu_armv7.h core_cm0plus.h cmsis_compiler.h cmsis_gcc.h cmsis_version.h
DEVICE := stm32g031xx.h system_stm32g0xx.h
INCLUDE := build/include
FLAGS := -mcpu=cortex-m0plus -mthumb -std=c++17 -O3 -flto -g -Wall -Wextra \
         -fno-tree-loop-distribute-patterns -fno-exceptions -fno-rtti -ffunction-sections -fdata-sections

.PHONY: all flash clean
all: build/pdb.bin

build/pdb.bin: build/pdb.elf
	arm-none-eabi-objcopy -O binary $< $@

build/pdb.elf: $(SRC) $(wildcard *.h) ../protocol/gateway.h ../protocol/imu.h Makefile flash.ld $(addprefix $(INCLUDE)/,$(CORE) $(DEVICE))
	arm-none-eabi-g++ $(FLAGS) -I$(INCLUDE) $(SRC) --specs=nano.specs -nostartfiles \
	    -Tflash.ld -Wl,--gc-sections -lm -o $@
	arm-none-eabi-size $@

$(addprefix $(INCLUDE)/,$(CORE)): URL := ARM-software/CMSIS_5/5.9.0/CMSIS/Core/Include
$(addprefix $(INCLUDE)/,$(DEVICE)): URL := STMicroelectronics/cmsis-device-g0/v1.4.4/Include
$(INCLUDE)/%:
	mkdir -p $(@D)
	curl -fsSL --retry 2 https://raw.githubusercontent.com/$(URL)/$* -o $@.tmp
	mv $@.tmp $@

flash: build/pdb.bin
	openocd -f interface/cmsis-dap.cfg -f target/stm32g0x.cfg \
	    -c "adapter speed 4000; program build/pdb.elf verify reset exit"

clean:
	test ! -d build || rm -r build
