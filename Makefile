CC      := gcc
CFLAGS  := -O2 -Wall
ifdef NO_DRIVE
CFLAGS  += -DNO_DRIVE
endif

LIB_SRCS := esc.c dshot.c dshot_telem.c analog.c smi_hw.c
LIB_HDRS := esc.h dshot.h dshot_telem.h analog.h smi_hw.h

EXAMPLES := $(patsubst examples/%.c,examples/bin/%,$(wildcard examples/*.c))

# The compiler and flags of the last build. Every program depends on it, so
# a build with other flags (make NO_DRIVE=1 after make, or the other way)
# builds them all again rather than keep one built the other way.
BUILD_FLAGS := .build-flags

all: esc_test dshot_telem_test

$(BUILD_FLAGS): FORCE
	@echo '$(CC) $(CFLAGS)' | cmp -s - $@ || echo '$(CC) $(CFLAGS)' > $@

esc_test: esc_test.c $(LIB_SRCS) $(LIB_HDRS) $(BUILD_FLAGS)
	$(CC) $(CFLAGS) -o $@ esc_test.c $(LIB_SRCS)

dshot_telem_test: dshot_telem_test.c dshot_telem.c dshot_telem.h $(BUILD_FLAGS)
	$(CC) $(CFLAGS) -o $@ dshot_telem_test.c dshot_telem.c

examples: $(EXAMPLES)

examples/bin/%: examples/%.c $(LIB_SRCS) $(LIB_HDRS) $(BUILD_FLAGS)
	@mkdir -p examples/bin
	$(CC) $(CFLAGS) -I. -o $@ $< $(LIB_SRCS)

clean:
	rm -f esc_test dshot_telem_test $(BUILD_FLAGS)
	rm -rf examples/bin

.PHONY: all examples clean FORCE
