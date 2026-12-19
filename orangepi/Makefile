CXXFLAGS = -O3 -flto -std=c++17 -Wall -Wextra -Iio
HEADERS = $(wildcard io/*.h ../protocol/*.h)
IO = io/uart.cpp io/pdb.cpp

.PHONY: all
all: tools/build/test-io tools/build/async-io

tools/build/test-io: $(IO) tools/test-io.cpp $(HEADERS) Makefile
	mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(filter %.cpp,$^) -o $@

tools/build/async-io: e902/loader.cpp $(IO) io/periodic.cpp tools/async-io.cpp e902/*.h $(HEADERS) Makefile
	mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) -pthread $(filter %.cpp,$^) -o $@
