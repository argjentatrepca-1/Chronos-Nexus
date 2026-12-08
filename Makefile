CXX ?= g++
CXXFLAGS ?= -O3 -march=native -flto  -std=c++17 -w
# -DNDEBUG is release-only: it strips assert() checks, and tests_bin (tests/tests.cpp) should keep
# assertions active so `make test` can still catch regressions (including from the OpenMP/fitness changes
# above) rather than silently passing with checks compiled out.
RELFLAGS := $(CXXFLAGS) -DNDEBUG
all: chronos tests_bin
chronos: src/main.cpp src/*.hpp
	$(CXX) $(RELFLAGS) -o chronos src/main.cpp
tests_bin: tests/tests.cpp src/*.hpp
	$(CXX) $(CXXFLAGS) -o tests_bin tests/tests.cpp
test: tests_bin
	./tests_bin
clean:
	rm -f chronos tests_bin chronos_pg gmon.out