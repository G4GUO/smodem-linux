CC      ?= cc
CFLAGS  ?= -std=c99 -D_POSIX_C_SOURCE=200809L -O2 -Wall -Wextra -pedantic
LDLIBS  ?= -lm

all: demo libradioberry.a

demo: demo.o radioberry.o
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

libradioberry.a: radioberry.o
	$(AR) rcs $@ $^

%.o: %.c radioberry.h
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f *.o demo libradioberry.a
