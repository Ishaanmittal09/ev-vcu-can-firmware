CC       := gcc
CFLAGS   := -std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion -Wshadow -O2 -Iinclude
SANFLAGS := -fsanitize=address,undefined -fno-omit-frame-pointer -g

SRCS      := src/can_codec.c src/vcu_control.c
BUILD_DIR := build

.PHONY: all test asan sim clean

all: $(BUILD_DIR)/test_ev_vcu $(BUILD_DIR)/drive_cycle_sim

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/test_ev_vcu: $(SRCS) tests/test_ev_vcu.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(SRCS) tests/test_ev_vcu.c -o $@

$(BUILD_DIR)/drive_cycle_sim: $(SRCS) examples/drive_cycle_sim.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(SRCS) examples/drive_cycle_sim.c -o $@

test: $(BUILD_DIR)/test_ev_vcu
	./$(BUILD_DIR)/test_ev_vcu

asan: | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(SANFLAGS) $(SRCS) tests/test_ev_vcu.c -o $(BUILD_DIR)/test_asan
	./$(BUILD_DIR)/test_asan

sim: $(BUILD_DIR)/drive_cycle_sim
	./$(BUILD_DIR)/drive_cycle_sim

clean:
	rm -rf $(BUILD_DIR)
