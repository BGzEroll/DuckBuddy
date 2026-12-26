SRC := $(addprefix app/,main.cpp imu.cpp stream.cpp units.cpp)
CORE := mpu_armv7.h core_cm0plus.h cmsis_compiler.h cmsis_gcc.h cmsis_version.h
DEVICE := stm32g031xx.h system_stm32g0xx.h
INCLUDE := build/include
FLAGS := -mcpu=cortex-m0plus -mthumb -std=c++17 -O3 -flto -g -Wall -Wextra \
         -fno-tree-loop-distribute-patterns -fno-exceptions -fno-rtti -ffunction-sections -fdata-sections

CMSIS := $(addprefix $(INCLUDE)/,$(CORE) $(DEVICE))
SHARED := Makefile linker/flash.ld common/board.h common/record.h ../protocol/layout.h ../protocol/packet.h $(CMSIS)

.PHONY: all boot factory clean deploy swd-factory swd-rescue
all: build/pdb.bin
boot: build/boot.bin
factory: build/factory.bin build/factory.elf

build/boot.elf: FLAGS += -Os -DBOOT
build/boot.elf: boot/main.cpp $(wildcard boot/*.h) $(SHARED)
build/pdb.elf: $(SRC) $(wildcard app/*.h) ../protocol/imu.h ../protocol/snapshot.h $(SHARED)
build/boot.elf build/pdb.elf:
	arm-none-eabi-g++ -E -P -x c++ $(FLAGS) linker/flash.ld -o $@.ld
	arm-none-eabi-g++ $(FLAGS) -I$(INCLUDE) $(filter %.cpp,$^) --specs=nano.specs -nostartfiles \
	    -T$@.ld -Wl,--gc-sections,-Map=$(@:.elf=.map) -lm -o $@
	arm-none-eabi-size $@

build/%.bin: build/%.elf
	arm-none-eabi-objcopy -O binary $< $@

build/factory.bin: build/pdb.bin build/boot.bin tools/image.py
	python3 tools/image.py build

build/factory.elf: build/factory.bin linker/factory.ld
	arm-none-eabi-g++ -P -E -x c++ linker/factory.ld -o $@.ld
	arm-none-eabi-objcopy -I binary -O elf32-littlearm -B arm --set-section-flags .data=alloc,load,readonly,code,contents $< $@.o
	arm-none-eabi-ld -T $@.ld -Map=build/factory.map -e $$(od -An -j4 -N4 -tu4 $<) $@.o -o $@
	arm-none-eabi-objcopy -O binary $@ $@.check
	cmp $< $@.check

$(addprefix $(INCLUDE)/,$(CORE)): URL := ARM-software/CMSIS_5/5.9.0/CMSIS/Core/Include
$(addprefix $(INCLUDE)/,$(DEVICE)): URL := STMicroelectronics/cmsis-device-g0/v1.4.4/Include
$(INCLUDE)/%:
	mkdir -p $(@D)
	curl -fsSL --retry 2 https://raw.githubusercontent.com/$(URL)/$* -o $@.tmp
	mv $@.tmp $@

SWD := openocd -f interface/cmsis-dap.cfg -f target/stm32g0x.cfg
PROBE := tcl_port disabled; telnet_port disabled; gdb_port disabled; adapter speed 2000; init; \
    if {[mrh 0x1fff75e0] != 64 || ([mrw 0x40015800] & 0xfff) != 0x466} {error target}; reset halt; flash probe 0

swd-factory swd-rescue: factory
	python3 tools/image.py build --verify
	umask 077; $(SWD) -c "$(PROBE); dump_image build/readback.bin 0x08000000 65536; shutdown"
	python3 tools/factory.py build >build/program.cfg
	$(SWD) -c "$(PROBE); source build/program.cfg; reset run; shutdown"

clean:
	rm -rf build

deploy: build/pdb.bin
	$(MAKE) -C ../orangepi CXX=aarch64-linux-gnu-g++ build/libpdb.so
	tools/upgrade.sh "$(BOARD)"
