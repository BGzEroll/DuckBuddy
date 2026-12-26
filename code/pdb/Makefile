SRC := $(addprefix app/,main.cpp imu.cpp stream.cpp units.cpp)
CORE := mpu_armv7.h core_cm0plus.h cmsis_compiler.h cmsis_gcc.h cmsis_version.h
DEVICE := stm32g031xx.h system_stm32g0xx.h
INCLUDE := build/include
FLAGS := -mcpu=cortex-m0plus -mthumb -std=c++17 -O3 -flto -g -Wall -Wextra \
         -fno-tree-loop-distribute-patterns -fno-exceptions -fno-rtti -ffunction-sections -fdata-sections

.PHONY: all clean swd-factory swd-rescue
BUILD_ID := 0
DEPS = $(wildcard app/*.h common/*.h boot/*.h ../protocol/*.h) Makefile flash.ld $(addprefix $(INCLUDE)/,$(CORE) $(DEVICE))
all: build/factory.bin build/factory.elf

build/%.bin: build/%.elf
	arm-none-eabi-objcopy -O binary $< $@

build/factory.bin: build/pdb.bin build/boot.bin ../maintenance/image.py
	python3 ../maintenance/image.py build

build/factory.elf: build/factory.bin factory.ld
	arm-none-eabi-g++ -P -E -x c++ factory.ld -o $@.ld
	arm-none-eabi-objcopy -I binary -O elf32-littlearm -B arm --set-section-flags .data=alloc,load,readonly,code,contents $< $@.o
	arm-none-eabi-ld -T $@.ld -Map=build/factory.map -e $$(od -An -j4 -N4 -tu4 $<) $@.o -o $@
	arm-none-eabi-objcopy -O binary $@ $@.check
	cmp $< $@.check

# Test-only APPs stay outside the Release output and deployment bundle.
.PHONY: bench-images
bench-images: $(addprefix build/experiments/test,1.bin 2.bin 3.bin 4.bin)
build/experiments/test3.elf: EXTRA := -DNO_IMU
build/experiments/test4.elf: EXTRA := -DTEST_HANG
build/experiments/test%.elf: $(SRC) $(DEPS)
	mkdir -p $(@D)
	arm-none-eabi-g++ -E -P -x c++ $(FLAGS) -DBUILD_ID=$* flash.ld -o $@.ld
	arm-none-eabi-g++ $(FLAGS) $(EXTRA) -I$(INCLUDE) $(SRC) --specs=nano.specs -nostartfiles \
	    -T$@.ld -Wl,--gc-sections,-Map=$(@:.elf=.map) -lm -o $@

build/boot.elf: FLAGS += -Os -DBOOT
build/boot.elf: boot/main.cpp $(DEPS)
build/pdb.elf: $(SRC) $(DEPS)
build/boot.elf build/pdb.elf:
	arm-none-eabi-g++ -E -P -x c++ $(FLAGS) -DBUILD_ID=$(BUILD_ID) flash.ld -o $@.ld
	arm-none-eabi-g++ $(FLAGS) -I$(INCLUDE) $(filter %.cpp,$^) --specs=nano.specs -nostartfiles \
	    -T$@.ld -Wl,--gc-sections,-Map=$(@:.elf=.map) -lm -o $@
	arm-none-eabi-size $@

$(addprefix $(INCLUDE)/,$(CORE)): URL := ARM-software/CMSIS_5/5.9.0/CMSIS/Core/Include
$(addprefix $(INCLUDE)/,$(DEVICE)): URL := STMicroelectronics/cmsis-device-g0/v1.4.4/Include
$(INCLUDE)/%:
	mkdir -p $(@D)
	curl -fsSL --retry 2 https://raw.githubusercontent.com/$(URL)/$* -o $@.tmp
	mv $@.tmp $@

SWD := openocd -f interface/cmsis-dap.cfg -f target/stm32g0x.cfg
PROBE := tcl_port disabled; telnet_port disabled; gdb_port disabled; adapter speed 2000; init; \
    if {[mrh 0x1fff75e0] != 64 || ([mrw 0x40015800] & 0xfff) != 0x466} {error target}; reset halt; flash probe 0

swd-factory swd-rescue: build/factory.bin
	python3 ../maintenance/image.py build --verify
	umask 077; $(SWD) -c "$(PROBE); dump_image build/readback.bin 0x08000000 65536; shutdown"
	python3 ../maintenance/factory.py build >build/program.cfg
	$(SWD) -c "$(PROBE); source build/program.cfg; reset run; shutdown"

clean:
	test ! -d build || rm -r build

.PHONY: rescue
rescue: build/rescue.bin

build/rescue.elf: ../maintenance/rescue.cpp ../maintenance/ram.ld $(DEPS)
	arm-none-eabi-g++ $(FLAGS) -I$(INCLUDE) $< --specs=nano.specs -nostartfiles \
	    -T../maintenance/ram.ld -Wl,--gc-sections,-Map=build/rescue.map -o $@
	arm-none-eabi-size $@

.PHONY: deploy flash-factory
flash-factory: swd-factory
deploy:
	../maintenance/upgrade.sh "$(BOARD)"
