CXX      := g++
CXXFLAGS := -std=c++20 -O2 -Wall -Wextra -Wpedantic -Werror -Iinclude

BUILD_DIR := build
LIB_SRCS  := src/mavlink_frame.cpp
DEMO_BIN  := $(BUILD_DIR)/demo
TEST_BIN  := $(BUILD_DIR)/test_flight

.PHONY: all test clean

all: $(DEMO_BIN)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(DEMO_BIN): src/main.cpp $(LIB_SRCS) include/mavlink_frame.hpp include/fusion.hpp include/safety.hpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) src/main.cpp $(LIB_SRCS) -o $@

$(TEST_BIN): tests/test_flight.cpp $(LIB_SRCS) include/mavlink_frame.hpp include/fusion.hpp include/safety.hpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) tests/test_flight.cpp $(LIB_SRCS) -o $@

test: $(TEST_BIN)
	./$(TEST_BIN)

clean:
	rm -rf $(BUILD_DIR)
