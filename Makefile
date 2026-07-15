CXX := g++
CXXFLAGS := -O2 -std=c++17 -Wall -Wextra -Iinclude
SRC := src/main.cpp
BIN := segment

.PHONY: all clean run

all: $(BIN)

$(BIN): $(SRC) include/stb_image.h include/stb_image_write.h
	$(CXX) $(CXXFLAGS) $(SRC) -o $(BIN)

# Example: make run IMG=test.png
run: $(BIN)
	./$(BIN) $(IMG) output_mask.png --cutout

clean:
	rm -f $(BIN) output_mask.png foreground_cutout.png
