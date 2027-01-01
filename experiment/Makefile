io := ../code/orangepi/io
ORT ?= $(HOME)/robot/onnxruntime-linux-aarch64-1.28.3
CROSS ?= aarch64-linux-gnu-
OUT ?= build/arm
flags := -O3 -std=c++17 -ffp-contract=off -Wall -Wextra -Werror -I$(io) -isystem $(ORT)/include
lib := -L$(ORT)/lib -lonnxruntime
driver := $(addprefix $(io)/,robot.cpp bus.cpp imu.cpp servo.cpp)
core := policy.cpp $(driver)
headers := policy.h client.h $(wildcard $(io)/*.h) $(io)/../motion/policy.h
wrap := open stat access close flock lseek ftruncate ioctl usleep clock_gettime clock_nanosleep \
        poll read write sched_setscheduler
virtual := $(foreach fn,$(wrap),-Wl,--wrap=$(fn))
baseline := $(addprefix $(io)/../motion/,control.cpp policy.cpp rise.cpp)

.PHONY: all offline
all: $(OUT)/manual $(OUT)/holder $(OUT)/shadow $(OUT)/example

$(OUT):
	mkdir -p $@

$(OUT)/holder $(OUT)/shadow: $(OUT)/%: %.cpp $(core) $(headers) | $(OUT)
	$(CROSS)g++ $(flags) $< $(core) $(lib) -o $@

$(OUT)/example: example.cpp client.h | $(OUT)
	$(CROSS)g++ $(flags) $< -o $@

$(OUT)/new $(OUT)/crash: example.cpp client.h | $(OUT)
	$(CROSS)g++ $(flags) -DVERSION=2 $(if $(findstring crash,$@),-DCRASH) $< -o $@

$(OUT)/manual: manual.cpp $(io)/bus.cpp $(io)/servo.cpp $(headers) | $(OUT)
	$(CROSS)g++ $(flags) $(filter %.cpp,$^) -o $@

offline:
	$(MAKE) CROSS= OUT=build/host $(addprefix build/host/,sim manual-sim example new crash)

$(OUT)/sim: holder.cpp $(core) $(headers) test/bus.h | $(OUT)
	$(CROSS)g++ $(flags) -DSIMULATED $< $(core) $(lib) $(virtual) -o $@

$(OUT)/manual-sim: manual.cpp $(io)/bus.cpp $(io)/servo.cpp $(headers) test/bus.h | $(OUT)
	$(CROSS)g++ $(flags) -DSIMULATED $(filter %.cpp,$^) $(virtual) -o $@

$(OUT)/regression: test/regression.cpp test/bus.h $(driver) $(baseline) $(headers) | $(OUT)
	$(CROSS)g++ $(flags) -I$(io)/../motion $(filter %.cpp,$^) $(lib) $(virtual) -o $@

$(OUT)/probe: real2sim/probe.cpp $(driver) $(headers) | $(OUT)
	$(CROSS)g++ $(flags) $(filter %.cpp,$^) -o $@

$(OUT)/probe-sim: real2sim/probe.cpp test/bus.h $(driver) $(headers) | $(OUT)
	$(CROSS)g++ $(flags) -DSIMULATED $(filter %.cpp,$^) $(virtual) -o $@

$(OUT)/busy $(OUT)/adjust $(OUT)/lift: $(OUT)/%: test/%.cpp test/bus.h $(driver) $(headers) | $(OUT)
	$(CROSS)g++ $(flags) $(filter %.cpp,$^) $(virtual) -o $@

$(OUT)/replay: test/replay.cpp policy.cpp policy.h $(io)/robot.h | $(OUT)
	$(CROSS)g++ $(flags) $(filter %.cpp,$^) $(lib) -o $@

$(OUT)/walk $(OUT)/r16 $(OUT)/r16-long: r16.cpp client.h $(io)/../motion/policy.cpp $(io)/../motion/policy.h $(io)/robot.h | $(OUT)
	$(CROSS)g++ $(flags) -DSTAND_TICKS=$(if $(findstring long,$@),150,100) $(filter %.cpp,$^) $(lib) -o $@
