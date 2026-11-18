# AUV simulator — targets: make test (unit tests), make run (the simulator),
# make sanitize (tests under ASan+UBSan), make clean

CXX      := g++
CXXFLAGS := -std=c++20 -Wall -Wextra -pedantic
SANFLAGS := -g -O1 -fno-omit-frame-pointer -fsanitize=address,undefined -fno-sanitize-recover=undefined

APP_SRC  := $(filter-out src/main.cpp,$(wildcard src/*.cpp))
TEST_SRC := $(filter-out tests/test_main.cpp,$(wildcard tests/*.cpp))
HEADERS  := $(wildcard src/*.hpp)

all: bin/tests bin/auv_sim

test: bin/tests
	./bin/tests

# catch.hpp is large: isolate it in its own translation unit so its
# compilation cost is not paid again on every test change
build/test_main.o: tests/test_main.cpp tests/catch.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -c tests/test_main.cpp -o $@

bin/tests: build/test_main.o $(TEST_SRC) $(APP_SRC) $(HEADERS)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) build/test_main.o $(TEST_SRC) $(APP_SRC) -o $@

# Simulator binary. ARGS passes options: make run ARGS="--seed 7 --csv out.csv"
bin/auv_sim: src/main.cpp $(APP_SRC) $(HEADERS)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) src/main.cpp $(APP_SRC) -o $@

run: bin/auv_sim
	./bin/auv_sim $(ARGS)

# Same tests, instrumented. Separate object for catch.hpp: the instrumented
# build must not reuse the plain one
build/test_main_san.o: tests/test_main.cpp tests/catch.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $(SANFLAGS) -c tests/test_main.cpp -o $@

bin/tests_san: build/test_main_san.o $(TEST_SRC) $(APP_SRC) $(HEADERS)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $(SANFLAGS) build/test_main_san.o $(TEST_SRC) $(APP_SRC) -o $@

sanitize: bin/tests_san
	./bin/tests_san

clean:
	rm -rf bin build

.PHONY: all test run sanitize clean
