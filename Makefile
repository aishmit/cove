CXX = clang++
WARNINGS = -Wall -Wextra -Wpedantic -Werror --std=c++20
CXXFLAGS = $(WARNINGS) -g -fsanitize=address,undefined   # debug: catches memory bugs and UB, slow
RELEASE_FLAGS = $(WARNINGS) -O2 -DNDEBUG   -g               # release: for actually watching it

SFML_CFLAGS := $(patsubst -I%,-isystem %,$(shell pkg-config --cflags sfml-graphics))
LDLIBS      := $(shell pkg-config --libs sfml-graphics)

SRCS = main.cpp renderer.cpp fluid.cpp threadpool.cpp ambient.cpp
HDRS = fluid.h renderer.h threadpool.h ambient.h

.PHONY: all release clean


all: main

release: main-release

main: $(SRCS) $(HDRS)
	$(CXX) $(CXXFLAGS) $(SFML_CFLAGS) -o main $(SRCS) $(LDLIBS)

main-release: $(SRCS) $(HDRS)
	$(CXX) $(RELEASE_FLAGS) $(SFML_CFLAGS) -o main-release $(SRCS) $(LDLIBS)

# Headless sim benchmark: release flags, no SFML.
bench: bench.cpp fluid.cpp fluid.h threadpool.cpp threadpool.h
	$(CXX) $(RELEASE_FLAGS) -o bench bench.cpp fluid.cpp threadpool.cpp

clean:
	rm -rf main main-release bench *.dSYM
