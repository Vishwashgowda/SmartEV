CC     = gcc
CFLAGS = -Wall -Wextra -Werror -std=c11 -g -Iinclude

TARGET  = smartev
BUILD   = build
SRC     = $(wildcard src/*.c)
OBJ     = $(SRC:src/%.c=$(BUILD)/%.o)
LIB_OBJ = $(filter-out $(BUILD)/main.o,$(OBJ))

# make run SOC=21
SOC =

.PHONY: all run test sanitize clean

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

test: $(TARGET) $(BUILD)/can_test $(BUILD)/modules_test
	./$(BUILD)/can_test
	./$(BUILD)/modules_test
	./tests/integration_test.sh ./$(TARGET)

# The same tests with memory and undefined-behaviour checking.
sanitize:
	$(MAKE) test BUILD=build/sanitize TARGET=build/sanitize/smartev \
	    CFLAGS="$(CFLAGS) -fsanitize=address,undefined -fno-sanitize-recover=all"

clean:
	rm -rf build $(TARGET)

-include $(OBJ:.o=.d)
