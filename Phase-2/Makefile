CXX := g++
CXXFLAGS := -std=c++17 -Wall -Wextra -pedantic -O2
INCLUDES := -I.
SRC := phase2.cpp main.cpp
OBJ := $(SRC:.cpp=.o)
TARGET := phase2_runner

.PHONY: all check clean rebuild run

all: $(TARGET)

$(TARGET): $(OBJ)
	$(CXX) $(CXXFLAGS) $(INCLUDES) $(OBJ) -o $@

phase2.o: phase2.cpp Graph.hpp json.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

main.o: main.cpp Graph.hpp json.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

check: all
	@echo "Build completed successfully."

run: all
	./$(TARGET) ./inputs/graphs.json ./inputs/queries.json

rebuild: clean all

clean:
	rm -f $(OBJ) $(TARGET)
