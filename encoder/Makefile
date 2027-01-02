# Builds natively on x86 (SSE2 or better) and ARM (NEON) processors.
CXXFLAGS = -O3 -march=native -ffast-math -Wall -I../components/elv1/decoder -std=c++17 -MMD -MP
MODULES = elvenc options picture transform coarse_motion motion_search mode_decision block32 frame_encoder gop muxer input

all: elvenc elvdec

elvenc: $(MODULES:%=build/%.o)
	$(CXX) -o $@ $^ -lpthread

elvdec: build/elvdec.o
	$(CXX) -o $@ $^

build/%.o: %.cpp Makefile
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -c -o $@ $<

clean:
	rm -rf build elvenc elvdec

-include $(wildcard build/*.d)
