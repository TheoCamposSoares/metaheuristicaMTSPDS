CXX := g++

ifeq ($(OS),Windows_NT)
TARGET := mtspds.exe
BUILD_DIR := build/mingw
else
TARGET := mtspds
BUILD_DIR := build/wsl
endif

CXXFLAGS := -std=c++17 -Wall -Wextra -pedantic
CPPFLAGS := -Iinclude -Iinclude/simulatedAnnealing

ifeq ($(V),1)
Q :=
else
Q := @
endif

SOURCES := $(wildcard src/*.cpp src/heuristica/*.cpp src/ils/*.cpp src/simulatedAnnealing/*.cpp)

OBJECTS := $(addprefix $(BUILD_DIR)/,$(notdir $(SOURCES:.cpp=.o)))
DEPS := $(OBJECTS:.o=.d)

vpath %.cpp src src/heuristica src/ils src/simulatedAnnealing

.PHONY: all run clean

all: $(TARGET)

$(TARGET): $(OBJECTS)
	@echo Linking $@
	$(Q)$(CXX) $(CXXFLAGS) $(OBJECTS) -o $@

$(BUILD_DIR)/%.o: %.cpp | $(BUILD_DIR)
	@echo Compiling $(notdir $<)
	$(Q)$(CXX) $(CPPFLAGS) $(CXXFLAGS) -MMD -MP -c $< -o $@

$(BUILD_DIR):
ifeq ($(OS),Windows_NT)
	@if not exist "$(subst /,\,$@)" mkdir "$(subst /,\,$@)"
else
	@mkdir -p "$@"
endif

run: $(TARGET)
	./$(TARGET)

clean:
ifeq ($(OS),Windows_NT)
	-if exist "$(subst /,\,$(BUILD_DIR))" rmdir /s /q "$(subst /,\,$(BUILD_DIR))"
	-if exist $(TARGET) del /q $(TARGET)
else
	rm -rf $(BUILD_DIR) $(TARGET)
endif

-include $(DEPS)
