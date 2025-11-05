CXX := g++
CXXFLAGS := -std=c++17 -Wall -Wextra -pedantic -O2
SRC := Graph.cpp phase2.cpp main.cpp
OBJ := $(SRC:.cpp=.o)
TARGET := graph_runner

.PHONY: all check clean rebuild run

all: $(TARGET)

$(TARGET): $(OBJ)
	$(CXX) $(CXXFLAGS) $(OBJ) -o $@

Graph.o: Graph.cpp Graph.hpp json.hpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

main.o: main.cpp Graph.hpp json.hpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

check: all
	@echo "Build completed successfully."

run: all
	./$(TARGET) ./inputs/graph.json ./inputs/queries.json ./outputs/output.json

rebuild: clean all

clean:
	rm -f $(OBJ) $(TARGET)
