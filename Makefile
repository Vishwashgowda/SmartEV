CC     = gcc
CFLAGS = -Wall -Wextra -Werror -std=c11 -g -Iinclude

TARGET  = smartev
BUILD   = build
SRC     = $(wildcard src/*.c)
OBJ     = $(SRC:src/%.c=$(BUILD)/%.o)
LIB_OBJ = $(filter-out $(BUILD)/main.o,$(OBJ))

# make run SOC=21
SOC =

# The optional ncurses dashboard (make tui). Only this program uses ncurses;
# the simulation itself never needs it. Override the two variables if the
# library is installed in an unusual place.
TUI            = $(BUILD)/smartev_tui
NCURSES_CFLAGS ?= $(shell pkg-config --cflags ncursesw 2>/dev/null)
NCURSES_LIBS   ?= $(shell pkg-config --libs ncursesw 2>/dev/null || echo -lncursesw)

.PHONY: all run tui csv web check-ncurses test sanitize coverage clean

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

tui: $(TUI)

# Stop with a clear message instead of a compiler error when the ncurses
# headers are missing. It is order-only, so it never forces a rebuild.
check-ncurses:
	@printf '#include <curses.h>\n' | \
	    $(CC) $(NCURSES_CFLAGS) -E - > /dev/null 2>&1 || { \
	    echo "The terminal dashboard needs the ncurses development files."; \
	    echo "Install them with:  sudo apt install libncurses-dev"; \
	    echo "(Fedora: sudo dnf install ncurses-devel)"; \
	    echo "The simulation itself does not need them: make && ./run.sh"; \
	    exit 1; }

$(TUI): ui/tui/smartev_tui.c include/telemetry.h $(BUILD)/telemetry.o \
        | $(BUILD) check-ncurses
	$(CC) $(CFLAGS) $(NCURSES_CFLAGS) $< $(BUILD)/telemetry.o -o $@ $(NCURSES_LIBS)

# A run with its telemetry in data/telemetry.csv, and the same run opened in
# the web replay page (make csv SOC=21).
csv:
	./run.sh --csv $(SOC)

web:
	./run.sh --web $(SOC)

# The complete program, but storing a fault code always fails (no memory).
$(BUILD)/smartev_nomem: tests/fail_malloc.c $(OBJ) | $(BUILD)
	$(CC) $(CFLAGS) $^ -Wl,--wrap=malloc -o $@

test: $(TARGET) $(BUILD)/can_test $(BUILD)/modules_test $(BUILD)/smartev_nomem
	./$(BUILD)/can_test
	./$(BUILD)/modules_test
	./tests/integration_test.sh ./$(TARGET)
	./tests/fault_test.sh ./$(TARGET) ./$(BUILD)/smartev_nomem
	./tests/ui_test.sh ./$(TARGET)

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
