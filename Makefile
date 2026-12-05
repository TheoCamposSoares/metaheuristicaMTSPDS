CXX := g++

ifeq ($(OS),Windows_NT)
TARGET := mtspds.exe
else
TARGET := mtspds
endif

CXXFLAGS := -std=c++17 -Wall -Wextra -pedantic
CPPFLAGS := -Iinclude -Iinclude/simulatedAnnealing

SOURCES := $(wildcard src/*.cpp src/heuristica/*.cpp src/ils/*.cpp src/simulatedAnnealing/*.cpp)

OBJECTS := $(addprefix build/,$(notdir $(SOURCES:.cpp=.o)))
DEPS := $(OBJECTS:.o=.d)

vpath %.cpp src src/heuristica src/ils src/simulatedAnnealing

.PHONY: all run clean

all: $(TARGET)

$(TARGET): $(OBJECTS)
	$(CXX) $(CXXFLAGS) $(OBJECTS) -o $@

build/%.o: %.cpp | build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -MMD -MP -c $< -o $@

build:
	mkdir build

run: $(TARGET)
	./$(TARGET)

clean:
ifeq ($(OS),Windows_NT)
	-if exist build rmdir /s /q build
	-if exist $(TARGET) del /q $(TARGET)
else
	rm -rf build $(TARGET)
endif

-include $(DEPS)
