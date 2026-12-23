CXX ?= g++
CXXFLAGS ?= -std=c++17 -O3 -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare
LDFLAGSPAR = -pthread -latomic
LDFLAGS ?=
CPPFLAGS = -I./include

.PHONY: all edge-labeled test bench bench-wasm clean

all: vf3 vf3l vf3p

edge-labeled: vf3_el vf3l_el vf3p_el

bin:
	mkdir -p bin

vf3: bin
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -o bin/$@ main.cpp -DVF3 $(LDFLAGS)

vf3l: bin
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -o bin/$@ main.cpp -DVF3L $(LDFLAGS)

vf3p: bin
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -o bin/$@ main.cpp -DVF3P $(LDFLAGSPAR)
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -o bin/$@_bio main.cpp -DVF3BIO -DVF3P $(LDFLAGSPAR)

vf3_el: bin
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -o bin/$@ main.cpp -DVF3 -DVF3_EDGE_LABELS $(LDFLAGS)

vf3l_el: bin
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -o bin/$@ main.cpp -DVF3L -DVF3_EDGE_LABELS $(LDFLAGS)

vf3p_el: bin
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -o bin/$@ main.cpp -DVF3P -DVF3_EDGE_LABELS $(LDFLAGSPAR)

test: bin
	$(CXX) -std=c++17 -O2 -g -fsanitize=address,undefined $(CPPFLAGS) -o bin/test_vf3 tests/test_vf3.cpp $(LDFLAGSPAR)
	./bin/test_vf3

bench: bin
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -o bin/bench_vf3 benchmarks/bench_vf3.cpp $(LDFLAGSPAR)
	./bin/bench_vf3

bench-wasm:
	bash wasm/build.sh
	node benchmarks/bench_wasm.mjs

clean:
	rm -f bin/vf3 bin/vf3l bin/vf3p bin/vf3p_bio bin/vf3_el bin/vf3l_el bin/vf3p_el bin/test_vf3 bin/bench_vf3
