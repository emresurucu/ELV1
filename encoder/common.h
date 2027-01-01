// Shared includes and types of the encoder modules.
#pragma once
#include <stdint.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "elv_dec.h"

using namespace elv;
using std::vector;
typedef uint8_t u8;

static const float INFINITE_COST = 1e30f;

struct Mv {
  int x, y;
};
