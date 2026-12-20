CXX := clang++
CXXFLAGS := -std=c++20 -O3 -Wall -Wextra -pthread -Isrc
DEPFLAGS := -MMD -MP
LDFLAGS := -pthread

BUILD_DIR := build
OBJ_DIR := $(BUILD_DIR)/obj
TEST_BIN_DIR := $(BUILD_DIR)/tests

M1_SRCS := \
	src/cube/cube_state.cpp \
	src/cube/cube_solver.cpp \
	src/cube/cube_mechanics.cpp

M2_SRCS := $(wildcard src/physics/*.cpp src/robot/*.cpp)
M3_SRCS := $(wildcard src/controller/*.cpp src/sim/*.cpp)
M4_SRCS := $(wildcard src/server/*.cpp) $(wildcard src/main.cpp)

M1_OBJS := $(patsubst src/%.cpp,$(OBJ_DIR)/%.o,$(M1_SRCS))
M2_OBJS := $(patsubst src/%.cpp,$(OBJ_DIR)/%.o,$(M2_SRCS))
M3_OBJS := $(patsubst src/%.cpp,$(OBJ_DIR)/%.o,$(M3_SRCS))
M4_OBJS := $(patsubst src/%.cpp,$(OBJ_DIR)/%.o,$(M4_SRCS))

ALL_OBJS := $(M1_OBJS) $(M2_OBJS) $(M3_OBJS) $(M4_OBJS)
DEPS := $(ALL_OBJS:.o=.d)

TARGET := $(BUILD_DIR)/cube_juggle

.PHONY: all clean m1_build m1_test m2_test m3_test test verify

all: $(if $(wildcard src/main.cpp),$(TARGET),m1_build)

$(TARGET): $(ALL_OBJS)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $^ -o $@ $(LDFLAGS)

$(OBJ_DIR)/%.o: src/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(DEPFLAGS) -c $< -o $@

-include $(DEPS)

m1_build: $(M1_OBJS)

m1_test: $(M1_OBJS)
	@mkdir -p $(TEST_BIN_DIR)
	@if [ -f tests/test_cube_solver.cpp ]; then \
		$(CXX) $(CXXFLAGS) tests/test_cube_solver.cpp $(M1_OBJS) -o $(TEST_BIN_DIR)/test_cube_solver $(LDFLAGS) && \
		$(TEST_BIN_DIR)/test_cube_solver; \
	else \
		printf '%s\n' \
			'#include "cube/cube_state.hpp"' \
			'#include "cube/cube_solver.hpp"' \
			'#include "cube/cube_mechanics.hpp"' \
			'#include <cassert>' \
			'#include <iostream>' \
			'int main() {' \
			'  cube::CubeState s;' \
			'  assert(s.isSolved() && s.countSolvedFaces() == 6);' \
			'  s.scramble(42, 20);' \
			'  assert(!s.isSolved());' \
			'  auto sol = cube::CubeSolver::solve(s);' \
			'  assert(sol.size() <= 25);' \
			'  for (auto m : sol) s.applyMove(m);' \
			'  assert(s.isSolved());' \
			'  cube::CubeMechanics mech;' \
			'  mech.reset(cube::CubeState{});' \
			'  std::array<double,6> tl{}, tt{}, th{};' \
			'  tl[0] = 0.20; tt[0] = 0.0; th[0] = 0.20;' \
			'  for (int i = 0; i < 150 && mech.physicalTurnsCommitted() == 0; ++i) mech.step(0.001, tl, tt, th);' \
			'  assert(mech.physicalTurnsCommitted() == 1);' \
			'  std::cout << "M1 smoke passed (sol len=" << sol.size() << ")\n";' \
			'  return 0;' \
			'}' | $(CXX) $(CXXFLAGS) -x c++ - -x none $(M1_OBJS) -o $(TEST_BIN_DIR)/m1_smoke $(LDFLAGS) && \
		$(TEST_BIN_DIR)/m1_smoke; \
	fi

m2_test: $(M1_OBJS) $(M2_OBJS)
	@mkdir -p $(TEST_BIN_DIR)
	@if [ -f tests/test_physics_integrity.cpp ]; then \
		$(CXX) $(CXXFLAGS) tests/test_physics_integrity.cpp $(M1_OBJS) $(M2_OBJS) -o $(TEST_BIN_DIR)/test_physics_integrity $(LDFLAGS) && \
		$(TEST_BIN_DIR)/test_physics_integrity; \
	else \
		echo "M2 test skipped (tests/test_physics_integrity.cpp not yet present)"; \
	fi

m3_test: $(M1_OBJS) $(M2_OBJS) $(M3_OBJS)
	@mkdir -p $(TEST_BIN_DIR)
	@if [ -f tests/test_e2e_juggle_solve.cpp ]; then \
		$(CXX) $(CXXFLAGS) tests/test_e2e_juggle_solve.cpp $(M1_OBJS) $(M2_OBJS) $(M3_OBJS) -o $(TEST_BIN_DIR)/test_e2e_juggle_solve $(LDFLAGS) && \
		$(TEST_BIN_DIR)/test_e2e_juggle_solve; \
	else \
		echo "M3 test skipped (tests/test_e2e_juggle_solve.cpp not yet present)"; \
	fi

test: m1_test m2_test m3_test

verify: all test
	@if [ -f tests/test_server_api.py ]; then \
		python3 tests/test_server_api.py; \
	else \
		echo "Server API test skipped (tests/test_server_api.py not yet present)"; \
	fi

clean:
	rm -rf $(BUILD_DIR)
