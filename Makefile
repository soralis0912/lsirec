CFLAGS = -Wall -O2 -std=gnu99

all: lsirec

tests/sim: tests/sim.c lsirec.c
	$(CC) $(CFLAGS) -o $@ tests/sim.c

test: tests/sim
	cd tests && ./sim

clean:
	rm -f lsirec tests/sim
	rm -rf tests/sim-sysfs tests/in.bin tests/out.bin tests/flash.bin tests/img.bin

.PHONY: all test clean
