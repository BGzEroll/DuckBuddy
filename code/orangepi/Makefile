CXXFLAGS := -O3 -std=c++17 -Wall -Wextra -Werror -fPIC -MMD -MP
io := build/direct.o build/hardware.o build/periodic.o
.PHONY: all clean
all: build/libio.a build/libpdb.so

build/%.o: io/%.cpp Makefile
	mkdir -p build
	$(CXX) $(CXXFLAGS) -c $< -o $@

build/maint.o: tools/maint.cpp Makefile
	mkdir -p build
	$(CXX) $(CXXFLAGS) -c $< -o $@

build/libio.a: $(io)
	$(AR) rcs $@ $^

build/libpdb.so: build/direct.o build/maint.o
	$(CXX) -shared $^ -o $@

-include $(io:.o=.d) build/maint.d
clean:
	rm -rf build
