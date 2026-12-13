CC ?= cc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra -Wpedantic
CPPFLAGS += -pthread
LDLIBS += -lm -pthread

.PHONY: all test clean
all: vehicle encoder.so

vehicle: vehicle.o vehicle_hw.o encoder.o
	$(CC) $(LDFLAGS) -o $@ $^ $(LDLIBS)

vehicle.o vehicle_hw.o encoder.o: vehicle_hw.h

encoder.so: encoder.c vehicle_hw.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -fPIC -shared -o $@ encoder.c $(LDLIBS)

test: all
	./vehicle --self-test

clean:
	$(RM) vehicle vehicle.o vehicle_hw.o encoder.o encoder.so
