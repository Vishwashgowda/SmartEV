CC     = gcc
CFLAGS = -Wall -Wextra -Werror -std=c11 -g -Iinclude

TARGET  = smartev
BUILD   = build
SRC     = $(wildcard src/*.c)
OBJ     = $(SRC:src/%.c=$(BUILD)/%.o)
LIB_OBJ = $(filter-out $(BUILD)/main.o,$(OBJ))

# make run SOC=21
SOC =

.PHONY: all run test sanitize coverage clean

all: $(TARGET)

$(TARGET): $(OBJ)
	$(CC) $(CFLAGS) $^ -o $@

# -MMD writes header dependencies, so editing a header rebuilds its users.
$(BUILD)/%.o: src/%.c | $(BUILD)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

$(BUILD)/%_test: tests/%_test.c tests/check.h $(LIB_OBJ) | $(BUILD)
	$(CC) $(CFLAGS) $< $(LIB_OBJ) -o $@

$(BUILD):
	mkdir -p $@

run: all
	./$(TARGET) $(SOC)

# The complete program, but storing a fault code always fails (no memory).
$(BUILD)/smartev_nomem: tests/fail_malloc.c $(OBJ) | $(BUILD)
	$(CC) $(CFLAGS) $^ -Wl,--wrap=malloc -o $@

test: $(TARGET) $(BUILD)/can_test $(BUILD)/modules_test $(BUILD)/smartev_nomem
	./$(BUILD)/can_test
	./$(BUILD)/modules_test
	./tests/integration_test.sh ./$(TARGET)
	./tests/fault_test.sh ./$(TARGET) ./$(BUILD)/smartev_nomem

# The same tests with memory and undefined-behaviour checking.
sanitize:
	$(MAKE) test BUILD=build/sanitize TARGET=build/sanitize/smartev \
	    CFLAGS="$(CFLAGS) -fsanitize=address,undefined,float-cast-overflow -fno-sanitize-recover=all"

# Line coverage of all tests together, printed per source file.
coverage:
	rm -rf build/coverage
	$(MAKE) test BUILD=build/coverage TARGET=build/coverage/smartev \
	    CFLAGS="$(CFLAGS) --coverage"
	cd build/coverage && gcov -r -s ../.. $(notdir $(SRC:.c=.gcda)) | \
	    grep -A1 "^File 'src"

clean:
	rm -rf build $(TARGET)

-include $(OBJ:.o=.d)
