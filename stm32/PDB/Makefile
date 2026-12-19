SWD_HZ ?= 8000000
MODE ?= $(or $(firstword $(filter release debug profile,$(MAKECMDGOALS))),release)
RATE ?= 6400
WORDS ?= 3
HAODR ?= 1
LOAD ?= 0
BENCH ?= 0
RTT_DIV ?= 1

ifeq ($(filter $(MODE),release debug profile),)
$(error MODE must be release, debug or profile)
endif
ifneq ($(LOAD)$(BENCH),00)
ifneq ($(MODE),profile)
$(error LOAD/BENCH require MODE=profile)
endif
endif

override PROFILE := $(if $(filter profile,$(MODE)),1,0)
override TELEMETRY := $(if $(filter release,$(MODE)),0,1)
ELF = build/imu-$(MODE)-$(RATE)x$(WORDS)-ha$(HAODR)-load$(LOAD)-d$(RTT_DIV)-b$(BENCH).elf
override GATEWAY := $(if $(filter 0,$(BENCH)),1,0)
SRC = main.cpp imu.cpp stream.cpp units.cpp bus.cpp servo.cpp $(if $(filter 1,$(GATEWAY)),transport.cpp) $(if $(filter 2,$(BENCH)),control.cpp) $(if $(filter 3,$(BENCH)),fleet.cpp) $(if $(filter 1,$(BENCH)),bench.cpp) $(if $(filter 2,$(BENCH)),pair.cpp) $(if $(filter 1,$(TELEMETRY)),rtt.cpp)
CPU = -mcpu=cortex-m0plus -mthumb
FLAGS = -std=c++17 -O3 -flto -g -Wall -Wextra -fno-tree-loop-distribute-patterns -fno-exceptions -fno-rtti -ffunction-sections -fdata-sections
OCD = openocd -c "gdb_port disabled; tcl_port disabled; telnet_port disabled" -f interface/cmsis-dap.cfg -f target/stm32g0x.cfg -c "adapter speed 4000"
CORE = mpu_armv7.h core_cm0plus.h cmsis_compiler.h cmsis_gcc.h cmsis_version.h
DEVICE = stm32g031xx.h system_stm32g0xx.h
.PHONY: all flash rtt rtt-openocd clean release debug profile
all: $(ELF)

release debug profile: $(addprefix build/include/,$(CORE) $(DEVICE))
	$(MAKE) MODE=$@ all

$(ELF): $(SRC) $(wildcard *.h) Makefile flash.ld $(addprefix build/include/,$(CORE) $(DEVICE))
	arm-none-eabi-g++ $(CPU) $(FLAGS) -Ibuild/include -DPROFILE=$(PROFILE) -DTELEMETRY=$(TELEMETRY) \
	  -DHAODR=$(HAODR) -DTEST_LOAD=$(LOAD) -DBENCH=$(BENCH) -DGATEWAY=$(GATEWAY) -DFIFO_WORDS=$(WORDS) -DPOLL_HZ=$(RATE) -DRTT_DIV=$(RTT_DIV) \
	  $(SRC) --specs=nano.specs -nostartfiles -Tflash.ld -Wl,--gc-sections -lm -o $@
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

rtt-openocd:
	python3 -B rtt.py $(OCD) -c 'tcl_port pipe; init; rtt setup 0x20000000 8192 "SEGGER RTT"; rtt start; rtt polling_interval 5; rtt server start 9090 0'

build/dap: host/dap.cpp Makefile
	mkdir -p build
	g++ -std=c++17 -O3 -flto -Wall $< -o $@

rtt: build/dap
	python3 -B host/bridge.py $(SWD_HZ)

# 独立台架镜像，单台 SWD mailbox，TX DMA TC 测量由 Profile 启用。
.PHONY: bench
bench:
	$(MAKE) MODE=profile BENCH=1 RTT_DIV=32 RATE=6400 WORDS=3 HAODR=1 LOAD=0 all
	$(OCD) -c 'tcl_port 6667; set pdb_bench build/imu-profile-6400x3-ha1-load0-d32-b1.elf; program $$pdb_bench verify reset; sleep 250; rtt setup 0x20000000 8192 "SEGGER RTT"; rtt start; rtt polling_interval 5; rtt server start 9090 0'

# 双舵机台架，默认不使能，host/pair.py 单独触发。
.PHONY: pair
pair:
	$(MAKE) MODE=profile BENCH=2 RTT_DIV=32 RATE=6400 WORDS=3 HAODR=1 LOAD=0 all
	$(OCD) -c 'tcl_port 6667; set pdb_pair build/imu-profile-6400x3-ha1-load0-d32-b2.elf; program $$pdb_pair verify reset; sleep 250; rtt setup 0x20000000 8192 "SEGGER RTT"; rtt start; rtt polling_interval 5; rtt server start 9090 0'

# 15 只独立台架，程序启动后等待 SWD 命令。
.PHONY: fleet
fleet:
	$(MAKE) MODE=profile BENCH=3 RTT_DIV=32 RATE=6400 WORDS=3 HAODR=1 LOAD=0 all
	$(OCD) -c 'tcl_port 6667; set pdb_fleet build/imu-profile-6400x3-ha1-load0-d32-b3.elf; program $$pdb_fleet verify reset; sleep 250; rtt setup 0x20000000 8192 "SEGGER RTT"; rtt start; rtt polling_interval 5; rtt server start 9090 0'

# 网关实机回显测试。以本机 TX 代发上层帧，不包含模拟主机代码。
.PHONY: loopback
loopback:
	$(MAKE) MODE=profile BENCH=0 RTT_DIV=32 RATE=6400 WORDS=3 HAODR=1 LOAD=0 all
	$(OCD) -c 'tcl_port 6667; set pdb_loopback build/imu-profile-6400x3-ha1-load0-d32-b0.elf; program $$pdb_loopback verify reset; sleep 250; rtt setup 0x20000000 8192 "SEGGER RTT"; rtt start; rtt polling_interval 5; rtt server start 9090 0'
