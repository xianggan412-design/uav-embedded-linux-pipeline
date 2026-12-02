CXX ?= c++
CXXFLAGS ?= -std=c++14 -O2 -Wall -Wextra -Wpedantic -Werror -pthread -Iinclude

BUILD_DIR := build_make
LIB_SRCS := src/can_multiplexer.cpp src/binary_protocol.cpp src/graceful_udp_gateway.cpp src/rotating_logger.cpp src/vision_buffer_utils.cpp
LIB_OBJS := $(patsubst src/%.cpp,$(BUILD_DIR)/%.o,$(LIB_SRCS))
TESTS := test_can_multiplexer test_protocol_and_udp test_queue_and_logger test_vision_utils
TEST_BINS := $(addprefix $(BUILD_DIR)/,$(TESTS))

.PHONY: all test check-scripts clean
.PRECIOUS: $(LIB_OBJS)

all: $(TEST_BINS)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: src/%.cpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD_DIR)/%: tests/%.cpp $(LIB_OBJS) | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $< $(LIB_OBJS) -o $@

check-scripts:
	bash -n scripts/service_launcher.sh
	bash -n scripts/service_stopper.sh
	bash -n scripts/cross_build_template.sh

test: all check-scripts
	./$(BUILD_DIR)/test_can_multiplexer
	./$(BUILD_DIR)/test_protocol_and_udp
	./$(BUILD_DIR)/test_queue_and_logger
	./$(BUILD_DIR)/test_vision_utils

clean:
	rm -rf $(BUILD_DIR) build
