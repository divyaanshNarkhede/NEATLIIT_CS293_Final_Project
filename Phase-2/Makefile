CXX := g++
CXXFLAGS := -std=c++17 -Wall -Wextra -pedantic -O2
INCLUDES := -I.

SRC := main.cpp KShortestPathHeuristic.cpp KShortestpaths.cpp ApproxShortestPath.cpp

OBJ := $(SRC:.cpp=.o)
TARGET := phase2

.PHONY: all check clean rebuild run

all: $(TARGET)

$(TARGET): $(OBJ)
	$(CXX) $(CXXFLAGS) $(INCLUDES) $(OBJ) -o $@

main.o: main.cpp Graph.hpp json.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

KShortestPathHeuristic.o: KShortestPathHeuristic.cpp Graph.hpp json.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

KShortestpaths.o: KShortestpaths.cpp Graph.hpp json.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

ApproxShortestPath.o: ApproxShortestPath.cpp Graph.hpp json.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

check: all
	@echo "Build completed successfully."

run: all
	mkdir -p outputs
	./$(TARGET) ./inputs/graph.json ./inputs/queries.json ./outputs/output.json
	@echo "Wrote responses to outputs/output.json"

rebuild: clean all

clean:
	rm -f $(OBJ) $(TARGET)