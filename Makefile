CXX      := g++
CXXFLAGS := -std=c++17 -O3 -Wall -Wextra -pthread
LDFLAGS  :=

PHASE1_DIR := Phase-1
PHASE2_DIR := Phase-2
PHASE3_DIR := Phase-3

PHASE1_BIN := phase1
PHASE2_BIN := phase2
PHASE3_BIN := phase3

DRIVER_SRC := SampleDriver.cpp

PHASE1_SRC := $(filter-out $(PHASE1_DIR)/main.cpp $(PHASE1_DIR)/phase1.cpp, $(wildcard $(PHASE1_DIR)/*.cpp))
PHASE2_SRC := $(filter-out $(PHASE2_DIR)/main.cpp $(PHASE2_DIR)/phase2.cpp, $(wildcard $(PHASE2_DIR)/*.cpp))
PHASE3_SRC := $(filter-out $(PHASE3_DIR)/main.cpp $(PHASE3_DIR)/phase3.cpp, $(wildcard $(PHASE3_DIR)/*.cpp))

.PHONY: all clean run-phase1 run-phase2 run-phase3

all: phase1 phase2 phase3

phase1: $(DRIVER_SRC) $(PHASE1_SRC)
	$(CXX) $(CXXFLAGS) -DPHASE1 -I. -I$(PHASE1_DIR) $(DRIVER_SRC) $(PHASE1_SRC) -o $(PHASE1_BIN)

phase2: $(DRIVER_SRC) $(PHASE2_SRC)
	$(CXX) $(CXXFLAGS) -DPHASE2 -I. -I$(PHASE2_DIR) $(DRIVER_SRC) $(PHASE2_SRC) -o $(PHASE2_BIN)

phase3: $(DRIVER_SRC) $(PHASE3_SRC)
	$(CXX) $(CXXFLAGS) -DPHASE3 -I. -I$(PHASE3_DIR) $(DRIVER_SRC) $(PHASE3_SRC) -o $(PHASE3_BIN)

run-phase1: phase1
	@echo "Running Phase 1..."
	./$(PHASE1_BIN) inputs/graph.json inputs/queries.json outputs/output_p1.json

run-phase2: phase2
	@echo "Running Phase 2..."
	./$(PHASE2_BIN) inputs/graph.json inputs/queries.json outputs/output_p2.json

run-phase3: phase3
	@echo "Running Phase 3..."
	./$(PHASE3_BIN) inputs/graph.json inputs/queries.json outputs/output_p3.json

clean:
	rm -f $(PHASE1_BIN) $(PHASE2_BIN) $(PHASE3_BIN)
	rm -f *.o
