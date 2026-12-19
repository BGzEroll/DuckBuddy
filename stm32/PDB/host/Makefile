CXXFLAGS = -O3 -flto -std=c++17 -Wall -Wextra
all: build/test-io
build/test-io: uart.cpp pdb.cpp test-io.cpp *.h ../imu.h Makefile
	mkdir -p build
	$(CXX) $(CXXFLAGS) uart.cpp pdb.cpp test-io.cpp -o $@
build/test-e902: ../e902/loader.cpp ../e902/*.h pdb.cpp test-io.cpp *.h ../imu.h Makefile
	mkdir -p build
	$(CXX) $(CXXFLAGS) -DWITH_E902 ../e902/loader.cpp pdb.cpp test-io.cpp -o $@
