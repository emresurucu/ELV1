# Builds natively on x86 (SSE2) and ARM (NEON) processors.
CXXFLAGS = -O3 -march=native -ffast-math -w -I../decoder

all: elvenc elvdec

elvenc: elvenc.cpp cost.inc
	$(CXX) $(CXXFLAGS) -o $@ elvenc.cpp -lpthread

elvdec: elvdec.cpp
	$(CXX) $(CXXFLAGS) -o $@ elvdec.cpp

clean:
	rm -f elvenc elvdec
