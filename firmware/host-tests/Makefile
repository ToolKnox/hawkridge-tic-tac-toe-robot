# Host unit tests for the tic-tac-toe robot firmware logic. Native g++, no board.
# make -C firmware/host-tests              (build output in ./build unless BUILD=<dir> is given)
BUILD ?= build
CXX ?= g++
CXXFLAGS ?= -std=c++11 -Wall -Wextra -Werror -O1 -I../ttt

all: $(BUILD)/test_ttt_logic
	$(BUILD)/test_ttt_logic

$(BUILD)/test_ttt_logic: test_ttt_logic.cpp ../ttt/ttt_logic.h ../ttt/config.h
	mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -o $@ test_ttt_logic.cpp -lm

clean:
	rm -f $(BUILD)/test_ttt_logic

.PHONY: all clean
