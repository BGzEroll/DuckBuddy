CXXFLAGS = -O3 -flto -std=c++17 -Wall -Wextra
all: build/test-io build/async-io
build/test-io: uart.cpp pdb.cpp test-io.cpp *.h ../imu.h Makefile
	mkdir -p build
	$(CXX) $(CXXFLAGS) uart.cpp pdb.cpp test-io.cpp -o $@
build/async-io: ../e902/loader.cpp ../e902/*.h uart.cpp pdb.cpp periodic.cpp async-io.cpp *.h ../imu.h Makefile
	mkdir -p build
	$(CXX) $(CXXFLAGS) -pthread ../e902/loader.cpp uart.cpp pdb.cpp periodic.cpp async-io.cpp -o $@
