// decoder.decode(), compiled once in its own file, which the linker fragment places in internal RAM.
#pragma once
#include <stddef.h>

#include "elv_dec.h"

elv::FrameInfo decode_frame(elv::Decoder& decoder, const uint8_t* data, size_t size);
