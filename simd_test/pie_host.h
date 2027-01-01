// On PC, routes elv_pie_* calls to the interpreter (pie_sim.h).
// Declarations are in decoder/elv_motion.h and elv_tiles.h; arguments go to registers starting at a2 in the same order.
#include "pie_sim.h"

#define PTR(x) (uint64_t)(uintptr_t)(x)
#define INT(x) (uint64_t)(int64_t)(x)

extern "C" {

// (dst, src, stride, h, k)
#define ELV_HOST_KERNEL(name)                                                 \
  void name(void* dst, const void* src, int stride, int h, const void* k) {   \
    pie::call(#name, {PTR(dst), PTR(src), INT(stride), INT(h), PTR(k)});      \
  }
ELV_HOST_KERNEL(elv_pie_out16)
ELV_HOST_KERNEL(elv_pie_out8)
ELV_HOST_KERNEL(elv_pie_v1_16)
ELV_HOST_KERNEL(elv_pie_v2_16)
ELV_HOST_KERNEL(elv_pie_v3_16)
ELV_HOST_KERNEL(elv_pie_v1_8)
ELV_HOST_KERNEL(elv_pie_v2_8)
ELV_HOST_KERNEL(elv_pie_v3_8)
ELV_HOST_KERNEL(elv_pie_avg16)
ELV_HOST_KERNEL(elv_pie_avg8)

// (dst, src, h, k)
#define ELV_HOST_HORIZONTAL(name)                             \
  void name(void* dst, const void* src, int h, const void* k) { \
    pie::call(#name, {PTR(dst), PTR(src), INT(h), PTR(k)});   \
  }
ELV_HOST_HORIZONTAL(elv_pie_h1)
ELV_HOST_HORIZONTAL(elv_pie_h2)
ELV_HOST_HORIZONTAL(elv_pie_h3)

// (dst, stride, h, two_halves, k)
#define ELV_HOST_DC(name)                                                                   \
  void name(void* dst, int stride, int h, const void* two_halves, const void* k) {          \
    pie::call(#name, {PTR(dst), INT(stride), INT(h), PTR(two_halves), PTR(k)});             \
  }
ELV_HOST_DC(elv_pie_dc16)
ELV_HOST_DC(elv_pie_dc8)

// (q0, stride, params, tc)
#define ELV_HOST_DEBLOCK(name)                                              \
  void name(void* q0, int stride, const void* params, const void* tc) {     \
    pie::call(#name, {PTR(q0), INT(stride), PTR(params), PTR(tc)});         \
  }
ELV_HOST_DEBLOCK(elv_pie_dbh16)
ELV_HOST_DEBLOCK(elv_pie_dbh8)

// (tmp, coef, k, scratch) and (dst, tmp, stride, k)
#define ELV_HOST_IDCT(size)                                                               \
  void elv_pie_idct_cols##size(void* tmp, void* coef, const void* k, void* scratch) {     \
    pie::call("elv_pie_idct_cols" #size, {PTR(tmp), PTR(coef), PTR(k), PTR(scratch)});    \
  }                                                                                       \
  void elv_pie_idct_rows##size(void* dst, const void* tmp, int stride, const void* k) {   \
    pie::call("elv_pie_idct_rows" #size, {PTR(dst), PTR(tmp), INT(stride), PTR(k)});      \
  }
ELV_HOST_IDCT(8_2)
ELV_HOST_IDCT(8_4)
ELV_HOST_IDCT(8_8)
ELV_HOST_IDCT(16_2)
ELV_HOST_IDCT(16_4)
ELV_HOST_IDCT(16_8)
ELV_HOST_IDCT(16_16)

void elv_pie_dbv16(void* first, void* second, int stride, const void* params, const void* tc, void* scratch) {
  pie::call("elv_pie_dbv16", {PTR(first), PTR(second), INT(stride), PTR(params), PTR(tc), PTR(scratch)});
}

void elv_pie_blk64(void* dst, const void* src, int n) {
  pie::call("elv_pie_blk64", {PTR(dst), PTR(src), INT(n)});
}

void elv_pie_tile_y(void* dst, const void* src, int stride, int n) { pie::call("elv_pie_tile_y", {PTR(dst), PTR(src), INT(stride), INT(n)}); }
void elv_pie_tile_uv(void* dst, const void* u, const void* v, int stride, int n) {
  pie::call("elv_pie_tile_uv", {PTR(dst), PTR(u), PTR(v), INT(stride), INT(n)});
}
#define ELV_HOST_TILES(name, type)                                                                                  \
  void name(void* dst, const void* tiles, const void* memory, int n, type k, int window) {                          \
    pie::call(#name, {PTR(dst), PTR(tiles), PTR(memory), INT(n), (uint64_t)(intptr_t)k, INT(window)});              \
  }
ELV_HOST_TILES(elv_pie_tfetch32, const void*)
ELV_HOST_TILES(elv_pie_tfetch16, const void*)
ELV_HOST_TILES(elv_pie_tcopy16, int)
ELV_HOST_TILES(elv_pie_tcopy8, int)
ELV_HOST_HORIZONTAL(elv_pie_uvh)
ELV_HOST_KERNEL(elv_pie_uvv16)
void elv_pie_uvv(void* u, void* v, const void* src, int stride, int h, const void* ck) {
  pie::call("elv_pie_uvv", {PTR(u), PTR(v), PTR(src), INT(stride), INT(h), PTR(ck)});
}
void elv_pie_uvout(void* u, void* v, const void* src, int stride, int h, const void* k) {
  pie::call("elv_pie_uvout", {PTR(u), PTR(v), PTR(src), INT(stride), INT(h), PTR(k)});
}
void elv_pie_uvsplit(void* u, void* v, const void* src, int stride, int h) {
  pie::call("elv_pie_uvsplit", {PTR(u), PTR(v), PTR(src), INT(stride), INT(h)});
}

}  // extern "C"
