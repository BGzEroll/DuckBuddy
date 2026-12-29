# A733 Linux only. Native AArch64 builds use the system toolchain.
CROSS_COMPILE := $(if $(filter aarch64,$(shell uname -m)),,aarch64-linux-gnu-)
CC := $(CROSS_COMPILE)gcc
CXX := $(CROSS_COMPILE)g++
AR := $(CROSS_COMPILE)ar
# Match the original separately rounded tilt and clearance calculations.
CXXFLAGS := -O3 -ffp-contract=off -std=c++17 -Wall -Wextra -Werror -fPIC -MMD -MP
io := build/bus.o build/servo.o build/imu.o build/robot.o

.PHONY: all clean rebuild
all: build/libio.a build/libpdb.so

ifneq ($(MAKECMDGOALS),clean)
ifeq ($(filter aarch64%,$(shell $(CXX) -dumpmachine)),)
$(error $(CXX) must target AArch64)
endif
# An old host build can be newer than its sources. Invalidate those targets.
stale := $(shell for f in $(wildcard $(io) build/maint.o build/libpdb.so build/libio.a); do \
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
