SRC := main.cpp imu.cpp stream.cpp units.cpp
CORE := mpu_armv7.h core_cm0plus.h cmsis_compiler.h cmsis_gcc.h cmsis_version.h
DEVICE := stm32g031xx.h system_stm32g0xx.h
INCLUDE := build/include
FLAGS := -mcpu=cortex-m0plus -mthumb -std=c++17 -O3 -flto -g -Wall -Wextra \
         -fno-tree-loop-distribute-patterns -fno-exceptions -fno-rtti -ffunction-sections -fdata-sections

.PHONY: all clean swd-factory swd-rescue
BUILD_ID ?= 0
DEPS = $(wildcard *.h ../protocol/*.h) Makefile flash.ld $(addprefix $(INCLUDE)/,$(CORE) $(DEVICE))
all: build/factory.bin

build/%.bin: build/%.elf
	arm-none-eabi-objcopy -O binary $< $@

build/factory.bin: build/pdb.bin build/boot.bin ../maintenance/image.py
	python3 ../maintenance/image.py build

build/boot.elf: FLAGS += -Os -DBOOT
build/boot.elf: boot.cpp $(DEPS)
build/pdb.elf: $(SRC) $(DEPS)
build/boot.elf build/pdb.elf:
	arm-none-eabi-g++ -E -P -x c++ $(FLAGS) -DBUILD_ID=$(BUILD_ID) flash.ld -o $@.ld
	arm-none-eabi-g++ $(FLAGS) $(EXTRA) -I$(INCLUDE) $(filter %.cpp,$^) --specs=nano.specs -nostartfiles \
	    -T$@.ld -Wl,--gc-sections,-Map=$(@:.elf=.map) -lm -o $@
	arm-none-eabi-size $@

$(addprefix $(INCLUDE)/,$(CORE)): URL := ARM-software/CMSIS_5/5.9.0/CMSIS/Core/Include
$(addprefix $(INCLUDE)/,$(DEVICE)): URL := STMicroelectronics/cmsis-device-g0/v1.4.4/Include
$(INCLUDE)/%:
	mkdir -p $(@D)
	curl -fsSL --retry 2 https://raw.githubusercontent.com/$(URL)/$* -o $@.tmp
	mv $@.tmp $@

swd-factory swd-rescue: build/factory.bin
	python3 ../maintenance/image.py build --verify
	openocd -f interface/cmsis-dap.cfg -f target/stm32g0x.cfg \
	    -c "tcl_port disabled; telnet_port disabled; gdb_port disabled; adapter speed 2000; init; if {[mrh 0x1fff75e0] != 64 || ([mrw 0x40015800] & 0xfff) != 0x466} {error target}; reset halt; flash probe 0; dump_image build/readback.bin 0x08000000 65536; shutdown"

	python3 ../maintenance/factory.py build >build/program.cfg
	openocd -f interface/cmsis-dap.cfg -f target/stm32g0x.cfg \
	    -c "tcl_port disabled; telnet_port disabled; gdb_port disabled; adapter speed 2000; init; if {[mrh 0x1fff75e0] != 64 || ([mrw 0x40015800] & 0xfff) != 0x466} {error target}; reset halt; flash probe 0; source build/program.cfg; reset run; shutdown"

clean:
	test ! -d build || rm -r build

.PHONY: rescue
rescue: build/rescue.bin

build/rescue.elf: ../maintenance/rescue.cpp ../maintenance/ram.ld $(DEPS)
	arm-none-eabi-g++ $(FLAGS) -I$(INCLUDE) $< --specs=nano.specs -nostartfiles \
	    -T../maintenance/ram.ld -Wl,--gc-sections,-Map=build/rescue.map -o $@
	arm-none-eabi-size $@
