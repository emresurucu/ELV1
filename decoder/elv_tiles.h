// Tiled frame slots, and motion compensation that reads tiles from internal RAM. Decoder only.
//
// A slot consists of 64-byte tiles (one cache line, one DMA burst), each 16 bytes wide and 4 rows high:
//   luma   : W x H pixels
//   chroma : W x H/2 bytes, U and V interleaved (U V U V ...), after the luma
// Tiles go left to right, then down; 4 rows of a plane still take 4 * W consecutive bytes.
//
// The CPU never reads a slot. TileFeed (elv_dec.h) lists the tiles that the coming blocks need and a DMA engine
// brings them to internal RAM. A Patch tells where the tiles of one prediction window ended up.
#pragma once
#include <string.h>

#include "elv.h"

namespace elv {

enum { TILE_BYTES = 64 };

ELV_AI int clamp_to(int v, int size) { return v < 0 ? 0 : v >= size ? size - 1 : v; }
// Row count rounded out to whole tiles
ELV_AI int tile_strips(int y, int h, int H) { return (clamp_to(y + h - 1, H) >> 2) - (clamp_to(y, H) >> 2) + 1; }

// Tiles of a prediction window: a table of offsets into the tile memory, `cols` per strip of 4 rows.
struct Patch {
  const uint16_t* tiles;
  int16_t x, y;       // upper left of the window, may be outside the frame. Chroma: x in bytes
  uint16_t position;  // for the tile kernels. Bits 0-3: first byte in the tile, 4-5: first row, 8-15: table bytes per strip
  uint8_t cols;
  bool inside;        // the whole window is inside the frame
};

// ---- Slot layout --------------------------------------------------------------------------------

#ifdef ELV_PIE
extern "C" {
// Tile n * 16 x 4 luma pixels, or n * 8 x 4 pixels of U and V
void elv_pie_tile_y(void* dst, const void* src, int stride, int n);
void elv_pie_tile_uv(void* dst, const void* u, const void* v, int stride, int n);
// Whole tiles -> intermediate buffer, 32 or 16 bytes wide. window: Patch::position
void elv_pie_tfetch32(void* dst, const void* tiles, const void* memory, int strips, const void* k, int window);
void elv_pie_tfetch16(void* dst, const void* tiles, const void* memory, int strips, const void* k, int window);
// Tiles -> pixels
void elv_pie_tcopy16(void* dst, const void* tiles, const void* memory, int h, int dst_stride, int window);
void elv_pie_tcopy8(void* dst, const void* tiles, const void* memory, int h, int dst_stride, int window);
// Interleaved chroma: horizontal filter; vertical filter to 16 bytes, or split to U and V; split only
void elv_pie_uvh(void* dst, const void* src, int h, const void* ck);
void elv_pie_uvv16(void* dst, const void* src, int dst_stride, int h, const void* ck);
void elv_pie_uvv(void* u, void* v, const void* src, int stride, int h, const void* ck);
void elv_pie_uvout(void* u, void* v, const void* src, int stride, int h, const void* k);  // from the intermediate buffer
void elv_pie_uvsplit(void* u, void* v, const void* src, int stride, int h);               // from pixels, 16 bytes per row
}
#endif

ELV_FAST static void tile_luma(uint8_t* dst, const uint8_t* src, int stride, int rows) {
  for (; rows > 0; rows -= 4, src += 4 * stride, dst += 4 * stride) {
#ifdef ELV_PIE
    elv_pie_tile_y(dst, src, stride, stride >> 4);
#else
    for (int y = 0; y < 4; y++)
      for (int x = 0; x < stride; x += 16) memcpy(dst + x * 4 + y * 16, src + y * stride + x, 16);
#endif
  }
}

// stride, rows: of one chroma plane
ELV_FAST static void tile_chroma(uint8_t* dst, const uint8_t* u, const uint8_t* v, int stride, int rows) {
  for (; rows > 0; rows -= 4, u += 4 * stride, v += 4 * stride, dst += 8 * stride) {
#ifdef ELV_PIE
    elv_pie_tile_uv(dst, u, v, stride, stride >> 3);
#else
    for (int y = 0; y < 4; y++)
      for (int x = 0; x < stride; x++) {
        uint8_t* out = dst + (x >> 3) * 64 + y * 16 + (x & 7) * 2;
        out[0] = u[y * stride + x];
        out[1] = v[y * stride + x];
      }
#endif
  }
}

// Slot -> consecutive Y, U, V planes; for tools on the PC
static inline void untile_frame(uint8_t* dst, const uint8_t* slot, int W, int H) {
  auto at = [&](const uint8_t* plane, int x, int y) { return plane[(y >> 2) * 4 * W + (x >> 4) * 64 + (y & 3) * 16 + (x & 15)]; };
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++) *dst++ = at(slot, x, y);
  for (int c = 0; c < 2; c++)
    for (int y = 0; y < H / 2; y++)
      for (int x = 0; x < W; x += 2) *dst++ = at(slot + W * H, x + c, y);
}

// ---- Motion compensation ------------------------------------------------------------------------

struct TileScratch {
#ifdef ELV_PIE
  PixelWord fetched[32 * (24 + 20) / 4] ELV_ALIGN16;  // 20: see fetch_outside_tiles()
  PixelWord filtered[32 * 24 / 4] ELV_ALIGN16;
#else
  PixelWord window[32 * 24 / 4];
  Scratch scratch;
#endif
  PixelWord second[16 * 16 / 4] ELV_ALIGN16;  // prediction from the second reference
  PixelWord uv[2][16 * 8 / 4] ELV_ALIGN16;
};

// The kernels for one fractional position, and where to read: everything about a patch that stays the same along a run.
#ifdef ELV_PIE
typedef void (*FetchKernel)(void* dst, const void* tiles, const void* memory, int strips, const void* k, int window);
typedef void (*HorizontalKernel)(void* dst, const void* src, int h, const void* k);
typedef void (*OutputKernel)(void* dst, const void* src, int dst_stride, int h, const void* k);

static ELV_TAB const HorizontalKernel LUMA_H[4] = {0, elv_pie_h1, elv_pie_h2, elv_pie_h3};
static ELV_TAB const OutputKernel LUMA_V[2][4] = {{elv_pie_out16, elv_pie_v1_16, elv_pie_v2_16, elv_pie_v3_16},
                                                  {elv_pie_out8, elv_pie_v1_8, elv_pie_v2_8, elv_pie_v3_8}};

// Bring a window that reaches outside the frame to the intermediate buffer, and repeat the edge pixels around the part
// inside. x, w in bytes; step: bytes per pixel. Returns the first row
ELV_SLOW const PixelWord* fetch_outside_tiles(const Patch& p, const uint8_t* memory, int W, int H, int x, int w, int h, int step,
                                              TileScratch& s) {
  const int x0 = x < 0 ? 0 : x >= W ? W - step : x, x1 = x + w <= 0 ? step : x + w > W ? W : x + w;
  const int y0 = clamp_to(p.y, H), y1 = clamp_to(p.y + h - 1, H) + 1;
  const int above = p.y >= 0 ? 0 : -p.y < h ? -p.y : h - 1;
  const uint16_t* tiles = p.tiles + (x0 >> 4) - (clamp_to(p.x, W) >> 4);
  const int position = (x0 & 15) | (y0 & 3) << 4 | p.cols << 9, strips = ((y0 & 3) + y1 - y0 + 3) >> 2;
  PixelWord* out = s.fetched + above * 8;
  if (x1 - x0 > 16) elv_pie_tfetch32(out, tiles, memory, strips, PIE_CONST, position);
  else              elv_pie_tfetch16(out, tiles, memory, strips, PIE_CONST, position);
  PixelWord* const first = out + (y0 & 3) * 8;

  const int left = x0 - x < 0 ? 0 : x0 - x > w - step ? w - step : x0 - x, valid = x1 - x0;
  if (left || valid < w) {
    for (int y = y0; y < y1; y++) {
      uint8_t* row = (uint8_t*)(first + (y - y0) * 8);
      if (left)
        for (int i = valid - 1; i >= 0; i--) row[left + i] = row[i];
      for (int i = left - 1; i >= 0; i--) row[i] = row[i + step];
      for (int i = left + valid; i < w; i++) row[i] = row[i - step];
    }
  }
  auto copy_row = [](PixelWord* to, const PixelWord* from) {
    for (int i = 0; i < 8; i++) to[i] = from[i];
  };
  for (int i = 1; i <= above; i++) copy_row(first - i * 8, first);
  for (int i = y1 - y0; i < h - above; i++) copy_row(first + i * 8, first + (i - 1) * 8);
  return first - above * 8;
}

// Predict `count` luma blocks next to each other, 16 or 8 pixels wide. average: with what dst holds
ELV_FAST static void tile_mc_luma(const Patch& p, const uint8_t* memory, int W, int H, int fx, int fy, int count, bool narrow,
                                  int h, uint8_t* dst, int stride, bool average, TileScratch& s) {
  const uint16_t* tiles = p.tiles;
  const int position = p.position, w = narrow ? 8 : 16;
  uint8_t* out = average ? (uint8_t*)s.second : dst;
  const int out_stride = average ? 16 : stride;
  int x = p.x;

  const int rows = h + (fy ? 5 : 0), row = position >> 4 & 3, strips = (row + rows + 3) >> 2;
  const FetchKernel fetch = fx && !narrow ? elv_pie_tfetch32 : elv_pie_tfetch16;
  const HorizontalKernel horizontal = LUMA_H[fx];
  const OutputKernel output = LUMA_V[narrow][fy];
  do {
    if (!(fx | fy) && ELV_LIKELY(p.inside)) {
      if (narrow) elv_pie_tcopy8(out, tiles, memory, h, out_stride, position);
      else        elv_pie_tcopy16(out, tiles, memory, h, out_stride, position);
    } else {
      const PixelWord* src = s.fetched + row * 8;
      if (ELV_LIKELY(p.inside)) fetch(s.fetched, tiles, memory, strips, PIE_CONST, position);
      else                      src = fetch_outside_tiles(p, memory, W, H, x, w + (fx ? 5 : 0), rows, 1, s);
      if (fx) {
        horizontal(s.filtered, src, rows, PIE_CONST);
        src = s.filtered;
      }
      output(out, src, out_stride, h, PIE_CONST);
    }
    if (average) {
      if (narrow) elv_pie_avg8(dst, out, stride, h, PIE_CONST);
      else        elv_pie_avg16(dst, out, stride, h, PIE_CONST);
      dst += 16;
    } else {
      out += 16;
    }
    tiles++;
    x += 16;
  } while (--count);
}

// Predict `count` chroma blocks next to each other, 8 or 4 pixels of U and V wide, from one patch or the average of
// two (patches: every other one). f[list][0 = x, 1 = y]: 1/8 pixel position
ELV_FAST static void tile_mc_chroma(const Patch* patches, int lists, const uint8_t* memory, int W, int H, const uint8_t (*f)[2],
                                    int count, bool narrow, int h, uint8_t* U, uint8_t* V, int stride, TileScratch& s) {
  PixelWord small[2][2 * 4] ELV_ALIGN16;
  uint8_t *u = U, *v = V;
  int step = stride;
  if (narrow) u = (uint8_t*)small[0], v = (uint8_t*)small[1], step = 8;

  for (int i = 0; i < count; i++) {
    for (int l = 0; l < lists; l++) {
      const Patch& p = patches[l * 2];
      const int fx = f[l][0], fy = f[l][1], rows = h + (fy ? 1 : 0), position = p.position;
      const PixelWord* src = s.fetched;
      if (ELV_LIKELY(p.inside)) {
        const int row = position >> 4 & 3, strips = (row + rows + 3) >> 2;
        if (lists > 1 && !(fx | fy)) {
          elv_pie_tcopy16(s.uv[l], p.tiles + i, memory, h, 16, position);
          continue;
        }
        if (fx && !narrow) elv_pie_tfetch32(s.fetched, p.tiles + i, memory, strips, PIE_CONST, position);
        else               elv_pie_tfetch16(s.fetched, p.tiles + i, memory, strips, PIE_CONST, position);
        src += row * 8;
      } else {
        src = fetch_outside_tiles(p, memory, W, H, p.x + i * 16, (narrow ? 8 : 16) + (fx ? 2 : 0), rows, 2, s);
      }
      if (fx) {
        elv_pie_uvh(s.filtered, src, rows, PIE_CHROMA_COEF[fx]);
        src = s.filtered;
      }
      if (lists == 1) {
        if (fy) elv_pie_uvv(u, v, src, step, h, PIE_CHROMA_COEF[fy]);
        else    elv_pie_uvout(u, v, src, step, h, PIE_CONST);
      } else {
        if (fy) elv_pie_uvv16(s.uv[l], src, 16, h, PIE_CHROMA_COEF[fy]);
        else    elv_pie_out16(s.uv[l], src, 16, h, PIE_CONST);
      }
    }
    if (lists > 1) {
      elv_pie_avg16(s.uv[0], s.uv[1], 16, h, PIE_CONST);
      elv_pie_uvsplit(u, v, s.uv[0], step, h);
    }
    u += 8;
    v += 8;
  }
  if (narrow)
    for (int y = 0; y < h; y++, U += stride, V += stride) {
      *(PixelWord*)U = small[0][y * 2];
      *(PixelWord*)V = small[1][y * 2];
    }
}

#else  // plain C++: the window is put together, then the filters of elv_motion.h do the work

// Byte (x, y) of a plane, through the patch; outside the frame the nearest edge pixel. step: bytes per pixel
ELV_AI uint8_t patch_pixel(const Patch& p, const uint8_t* memory, int W, int H, int x, int y, int step) {
  const int first_col = clamp_to(p.x, W) >> 4, first_strip = clamp_to(p.y, H) >> 2;
  y = clamp_to(y, H);
  if (step == 2) x = clamp_to(x >> 1, W >> 1) * 2 + (x & 1);
  else           x = clamp_to(x, W);
  return memory[p.tiles[((y >> 2) - first_strip) * p.cols + (x >> 4) - first_col] + (y & 3) * 16 + (x & 15)];
}

// Put a window together, byte by byte
ELV_SLOW void gather(const Patch& p, const uint8_t* memory, int W, int H, int x, int y, int w, int h, int step,
                     uint8_t* out, int stride) {
  for (int j = 0; j < h; j++)
    for (int i = 0; i < w; i++) out[j * stride + i] = patch_pixel(p, memory, W, H, x + i, y + j, step);
}

ELV_FAST static void tile_mc_luma(const Patch& p, const uint8_t* memory, int W, int H, int fx, int fy, int count, bool narrow,
                                  int h, uint8_t* dst, int stride, bool average, TileScratch& s) {
  const int w = narrow ? 8 : 16;
  for (int i = 0; i < count; i++, dst += 16) {
    gather(p, memory, W, H, p.x + i * 16, p.y, w + (fx ? 5 : 0), h + (fy ? 5 : 0), 1, (uint8_t*)s.window, 32);
    mc_luma((const uint8_t*)s.window, 32, 64, fx ? 2 : 0, fy ? 2 : 0, fx, fy, w, h, average ? s.second : (PixelWord*)dst,
            average ? 4 : stride >> 2, s.scratch);
    if (average) average_into(s.second, 4, (PixelWord*)dst, stride >> 2, w, h);
  }
}

ELV_FAST static void tile_mc_chroma(const Patch* patches, int lists, const uint8_t* memory, int W, int H, const uint8_t (*f)[2],
                                    int count, bool narrow, int h, uint8_t* U, uint8_t* V, int stride, TileScratch& s) {
  const int w = narrow ? 4 : 8;
  for (int i = 0; i < count; i++)
    for (int l = 0; l < lists; l++) {
      const Patch& p = patches[l * 2];
      const int fx = f[l][0], fy = f[l][1];
      for (int c = 0; c < 2; c++) {
        uint8_t* window = (uint8_t*)s.window;
        for (int y = 0; y < h + (fy ? 1 : 0); y++)
          for (int x = 0; x < w + (fx ? 1 : 0); x++)
            window[y * 32 + x] = patch_pixel(p, memory, W, H, p.x + i * 16 + x * 2 + c, p.y + y, 2);
        PixelWord* dst = (PixelWord*)((c ? V : U) + i * 8);
        mc_chroma(window, 32, 64, 0, 0, fx, fy, w, h, l ? s.second : dst, l ? 4 : stride >> 2, s.scratch);
        if (l) average_into(s.second, 4, dst, stride >> 2, w, h);
      }
    }
}
#endif

// Predict w x h luma pixels and their chroma. patches: luma, chroma of each list used. w: 8 or a multiple of 16
ELV_STAGE void predict_patches(const MotionInfo& motion, const Patch* patches, const uint8_t* memory, int W, int H, int w, int h,
                               uint8_t* Y, int y_stride, uint8_t* U, uint8_t* V, int c_stride, TileScratch& s) {
  const int first = first_list(motion), lists = last_list(motion) - first + 1;
  const bool narrow = w < 16;
  const int count = narrow ? 1 : w >> 4;
  uint8_t f[2][2];
  for (int l = 0; l < lists; l++) {
    const int mvx = motion.mv[first + l][0], mvy = motion.mv[first + l][1];
    f[l][0] = mvx & 7;
    f[l][1] = mvy & 7;
    tile_mc_luma(patches[l * 2], memory, W, H, mvx & 3, mvy & 3, count, narrow, h, Y, y_stride, l, s);
  }
  tile_mc_chroma(patches + 1, lists, memory, W, H >> 1, f, count, narrow, h >> 1, U, V, c_stride, s);
}

}  // namespace elv
