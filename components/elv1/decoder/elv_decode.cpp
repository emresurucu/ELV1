#include "elv_decode.h"

elv::FrameInfo decode_frame(elv::Decoder& decoder, const uint8_t* data, size_t size) {
  return decoder.decode(data, size);
}
