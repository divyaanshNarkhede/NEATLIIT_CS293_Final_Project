CXX := g++
CXXFLAGS := -std=c++17 -Wall -Wextra -pedantic -O2
INCLUDES := -I.

# FIX 1: Add your KShortestpaths implementation file to the source list
# (If your file is not named KShortestpaths.cpp, change it here)
SRC := phase2.cpp main.cpp KShortestpaths.cpp

OBJ := $(SRC:.cpp=.o)
TARGET := phase2

.PHONY: all check clean rebuild run

all: $(TARGET)

$(TARGET): $(OBJ)
	$(CXX) $(CXXFLAGS) $(INCLUDES) $(OBJ) -o $@

phase2.o: phase2.cpp Graph.hpp json.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

main.o: main.cpp Graph.hpp json.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

KShortestpaths.o: KShortestpaths.cpp Graph.hpp json.hpp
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