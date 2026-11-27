CXX = clang++
CXXFLAGS = -Wall -Wextra -Wpedantic -Werror -g --std=c++20 -fsanitize=address,undefined

SFML_CFLAGS := $(patsubst -I%,-isystem %,$(shell pkg-config --cflags sfml-graphics))
LDLIBS      := $(shell pkg-config --libs sfml-graphics)

.PHONY: all clean


all: main

main: main.cpp renderer.cpp fluid.h renderer.h
	$(CXX) $(CXXFLAGS) $(SFML_CFLAGS) -o main main.cpp renderer.cpp $(LDLIBS)

clean:
	rm -f main