CXX := g++
CXXFLAGS := -std=c++17 -O3 -Wall -Wextra
INCLUDES := -I.

SRC := main.cpp Graph.cpp
OBJ := $(SRC:.cpp=.o)
TARGET := phase3

DEPS := Graph.hpp json.hpp

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(OBJ)
	$(CXX) $(CXXFLAGS) $(INCLUDES) $(OBJ) -o $@

%.o: %.cpp $(DEPS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

run: $(TARGET)
	mkdir -p outputs
	./$(TARGET) inputs/graph.json inputs/queries.json outputs/output.json

clean:
	rm -f $(OBJ) $(TARGET)