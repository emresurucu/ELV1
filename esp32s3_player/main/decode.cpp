// Hot decoder code. In its own file because linker.lf places this whole file in internal RAM.
#include <stddef.h>

#include "elv_dec.h"

elv::FrameInfo decode_frame(elv::Decoder& decoder, const uint8_t* data, size_t size) {
  return decoder.decode(data, size);
}

void finish_row(elv::Decoder& decoder, int row) { decoder.finish_row(row); }
