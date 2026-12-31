# A733 Linux only. Native AArch64 builds use the system toolchain.
CROSS_COMPILE := $(if $(filter aarch64,$(shell uname -m)),,aarch64-linux-gnu-)
CC := $(CROSS_COMPILE)gcc
CXX := $(CROSS_COMPILE)g++
AR := $(CROSS_COMPILE)ar
# Match the original separately rounded tilt and clearance calculations.
CXXFLAGS := -O3 -ffp-contract=off -std=c++17 -Wall -Wextra -Werror -fPIC -MMD -MP
io := build/bus.o build/servo.o build/imu.o build/robot.o
motion_objects := $(addprefix build/motion/,$(addsuffix .o,main control policy rise))

.PHONY: all clean rebuild
all: build/libio.a build/libpdb.so

ifneq ($(MAKECMDGOALS),clean)
ifeq ($(filter aarch64%,$(shell $(CXX) -dumpmachine)),)
$(error $(CXX) must target AArch64)
endif
# An old host build can be newer than its sources. Invalidate those targets.
stale := $(shell for f in $(wildcard $(io) $(motion_objects) build/duck build/maint.o build/libpdb.so build/libio.a); do \
    LC_ALL=C readelf -h $$f 2>/dev/null | awk '/Machine:/ {n++; if ($$NF != "AArch64") bad=1} END {exit (!n || bad)}' || echo $$f; done)
ifneq ($(stale),)
$(stale): rebuild
endif
endif

build/%.o: io/%.cpp Makefile
	mkdir -p build
	$(CXX) $(CXXFLAGS) -c $< -o $@

build/maint.o: tools/maint.cpp Makefile
	mkdir -p build
	$(CXX) $(CXXFLAGS) -c $< -o $@

build/libio.a: $(io)
	rm -f $@
	$(AR) rcs $@ $(io)

build/libpdb.so: build/maint.o build/libio.a
	$(CXX) -shared -Wl,--exclude-libs,libio.a $^ -o $@

-include $(io:.o=.d) build/maint.d
clean:
	rm -rf build

# 使用与板上 r16 一致的 ONNX Runtime SDK。基础库不依赖推理环境。
ORT ?= $(HOME)/robot/onnxruntime-linux-aarch64-1.28.3
.PHONY: motion models
motion: build/duck

build/motion/%.o: motion/%.cpp Makefile
	mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) -isystem $(ORT)/include -c $< -o $@

build/duck: $(motion_objects) build/libio.a
	$(CXX) $^ -L$(ORT)/lib -lonnxruntime -o $@

build/r16.tgz:
	mkdir -p build
	curl -fL https://github.com/Animan-AI/DuckBuddy/releases/download/opi-image-r16/duckbuddy-r16-upgrade.tar.gz -o $@.tmp
	mv $@.tmp $@

models: build/r16.tgz
	mkdir -p build/policies
	echo '8a6e0238c2fbfd05e28e71cf1c91795ac1091b2ba872a200f98ea98b55c27a10  build/r16.tgz' | sha256sum -c
	tar -C build/policies -xzf build/r16.tgz --strip-components=2 $$(awk '{print "duckbuddy-r16-upgrade/policies/" $$2}' motion/models.sha256)
	cd build/policies && sha256sum -c ../../motion/models.sha256

-include $(motion_objects:.o=.d)
