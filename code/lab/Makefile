CXXFLAGS := -std=c++17 -Wall -Wextra -Werror -O2
.PHONY: check-boot bench fixture rescue
check-boot:
	mkdir -p build
	$(CXX) $(CXXFLAGS) -Itests/mock tests/boot_uart.cpp -o build/boot_uart
	timeout 2 ./build/boot_uart

bench:
	mkdir -p build
	$(CXX) $(CXXFLAGS) -I../orangepi/io tests/bench.cpp ../orangepi/io/*.cpp -pthread -o build/bench

# Offline archive fixture, separate from the normal APP.
fixture:
	mkdir -p build
	python3 -c 'import sys,pathlib; sys.path.insert(0,"../pdb/tools"); import image; b=bytearray(pathlib.Path("../pdb/build/pdb.bin").read_bytes()); b[image.offset+8]=1; pathlib.Path("build/test1.bin").write_bytes(b)'

rescue:
	mkdir -p build
	arm-none-eabi-g++ -mcpu=cortex-m0plus -mthumb -std=c++17 -O3 -flto -fno-exceptions -fno-rtti \
	    -I../pdb/build/include servo_migration/rescue.cpp --specs=nano.specs -nostartfiles \
	    -Tservo_migration/ram.ld -Wl,--gc-sections -o build/rescue.elf
	arm-none-eabi-objcopy -O binary build/rescue.elf build/rescue.bin
