CC      := gcc
CFLAGS  := -O2 -Wall
ifdef NO_DRIVE
CFLAGS  += -DNO_DRIVE
endif

LIB_SRCS := esc.c dshot.c dshot_telem.c analog.c smi_hw.c
LIB_HDRS := esc.h dshot.h dshot_telem.h analog.h smi_hw.h

EXAMPLES := $(patsubst examples/%.c,examples/bin/%,$(wildcard examples/*.c))

all: esc_test dshot_telem_test

esc_test: esc_test.c $(LIB_SRCS) $(LIB_HDRS)
	$(CC) $(CFLAGS) -o $@ esc_test.c $(LIB_SRCS)

dshot_telem_test: dshot_telem_test.c dshot_telem.c dshot_telem.h
	$(CC) $(CFLAGS) -o $@ dshot_telem_test.c dshot_telem.c

examples: $(EXAMPLES)

examples/bin/%: examples/%.c $(LIB_SRCS) $(LIB_HDRS)
	@mkdir -p examples/bin
	$(CC) $(CFLAGS) -I. -o $@ $< $(LIB_SRCS)

clean:
	rm -f esc_test dshot_telem_test
	rm -rf examples/bin

.PHONY: all examples clean
