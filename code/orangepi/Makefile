CXXFLAGS = -O3 -flto -std=c++17 -Wall -Wextra -Werror -Iio
HEADERS = $(wildcard io/*.h) ../protocol/direct.h ../protocol/snapshot.h ../protocol/imu.h driver/allow.h ../protocol/layout.h
OUT ?= tools/build
.PHONY: all
all: $(OUT)/libpdb.so $(OUT)/bench

$(OUT)/libpdb.so: io/direct.cpp io/maint.cpp $(HEADERS) Makefile
	mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) -shared -fPIC $(filter %.cpp,$^) -o $@

$(OUT)/bench: io/direct.cpp io/hardware.cpp io/periodic.cpp tools/bench.cpp $(HEADERS) Makefile
	mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(filter %.cpp,$^) -o $@
