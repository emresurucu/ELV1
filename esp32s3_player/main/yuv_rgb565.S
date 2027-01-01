// YUV420 -> RGB565, ESP32-S3 PIE (128-bit SIMD). Call only from tasks, never from an ISR.
//
// All math is 8-bit saturating arithmetic, 16 pixels at a time. Colors are held offset by -128,
// so int8 saturation is exactly the clamp to 0..255. Chroma contributions do not fit in int8
// (±204); half is added twice, and since both have the same sign the result is unchanged.
//
// Constant table YUV_CONST (screen.cpp), each row is 16 copies of one byte:
//   chroma:  0: 102 (V->R/2)   16: -25 (U->G/2)   32: -52 (V->G/2)   48: 1 (rounding)   64: 128
//   luma:   80: 21 (Y * 21/128)   96: 2   112: 0xF8   128: 4   144: 16   160: 0xE0
    .text

// Pixels come as 64-byte tiles of 4 rows x 16 bytes (decoder/elv_tiles.h): the next 16 bytes of a line are 64 bytes away.

// void yuv_chroma_line(int8_t* out, const uint8_t* uv, int n, const void* k)
// Expand n x 16 samples of U and V (interleaved, 2 tiles) into 32-pixel contributions: R, G, B per 16 pixels
// (3 x 16 bytes). The result is shared by two adjacent lines. uv and out must be 16-byte aligned.
    .align  4
    .global yuv_chroma_line
    .type   yuv_chroma_line, @function
yuv_chroma_line:
    entry   a1, 32
    ssai    7
    movi.n  a6, 64
    add.n   a7, a5, a6
    ee.vld.128.ip q7, a7, 0
    loopgtz a4, 1f
    ee.vld.128.xp q0, a3, a6
    ee.vld.128.xp q1, a3, a6
    mov.n   a7, a5
    ee.vunzip.8 q0, q1          // U, V
    ee.vld.128.ip q2, a7, 16
    ee.xorq q0, q0, q7          // U - 128; twice this is the B contribution
    ee.xorq q1, q1, q7          // V - 128
    ee.vmul.s8 q3, q1, q2
    ee.vld.128.ip q4, a7, 16
    ee.vld.128.ip q5, a7, 16
    ee.vmul.s8 q4, q0, q4
    ee.vmul.s8 q5, q1, q5
    ee.vld.128.ip q2, a7, 16
    ee.vadds.s8 q4, q4, q5
    ee.vadds.s8 q3, q3, q2
    ee.vadds.s8 q4, q4, q2
    // Duplicate each sample into two adjacent pixels; first and second 16 pixels are 48 bytes apart
    mv.qr   q1, q3
    mv.qr   q2, q4
    mv.qr   q5, q0
    ee.vzip.8 q3, q1
    ee.vzip.8 q4, q2
    ee.vzip.8 q0, q5
    ee.vst.128.ip q3, a2, 16
    ee.vst.128.ip q4, a2, 16
    ee.vst.128.ip q0, a2, 16
    ee.vst.128.ip q1, a2, 16
    ee.vst.128.ip q2, a2, 16
    ee.vst.128.ip q5, a2, 16
1:
    retw.n
    .size   yuv_chroma_line, .-yuv_chroma_line

// void yuv_rgb_line(uint16_t* out, const uint8_t* y, const int8_t* chroma, int n, const void* k)
// One line of n x 16 pixels, from n tiles. out and y MUST be 16-byte aligned (otherwise writes are shifted).
    .align  4
    .global yuv_rgb_line
    .type   yuv_rgb_line, @function
yuv_rgb_line:
    entry   a1, 32
    ssai    7
    addi    a7, a6, 64
    ee.vld.128.ip q7, a7, 16
    ee.vld.128.ip q6, a7, 16
    addi    a6, a6, 96
    movi.n  a8, 64
    loopgtz a5, 1f
    ee.vld.128.xp q0, a3, a8
    mov.n   a7, a6
    ee.vld.128.ip q1, a7, 16
    ee.xorq q0, q0, q7
    ee.vadds.s8 q0, q0, q1      // Y - 126
    ee.vmul.s8 q1, q0, q6
    ee.vld.128.ip q3, a4, 16
    ee.vadds.s8 q0, q0, q1      // 1.164 * (Y - 16) - 128
    // Colors, offset by -128: R = q2, G = q4, B = q0
    ee.vadds.s8 q2, q0, q3
    ee.vld.128.ip q1, a4, 16
    ee.vadds.s8 q2, q2, q3
    ee.vadds.s8 q4, q0, q1
    ee.vld.128.ip q3, a4, 16
    ee.vadds.s8 q4, q4, q1
    ee.vadds.s8 q0, q0, q3
    ee.vld.128.ip q1, a7, 16
    ee.vadds.s8 q0, q0, q3
    ee.xorq q2, q2, q7
    ee.vld.128.ip q3, a7, 16
    ee.xorq q4, q4, q7
    ee.xorq q0, q0, q7
    ee.andq q2, q2, q1
    ee.vmul.u8 q1, q4, q3       // G >> 5
    ee.vld.128.ip q3, a7, 16
    ssai    3
    ee.vsl.32 q4, q4            // G << 3; the mask clears bits spilled from the neighbor byte
    ssai    7
    ee.vmul.u8 q0, q0, q3       // B >> 3
    ee.vld.128.ip q3, a7, 16
    ee.orq  q2, q2, q1          // high byte: RRRRRGGG
    ee.andq q4, q4, q3
    ee.orq  q0, q0, q4          // low byte: GGGBBBBB
    ee.vzip.8 q0, q2
    ee.vst.128.ip q0, a2, 16
    ee.vst.128.ip q2, a2, 16
1:
    retw.n
    .size   yuv_rgb_line, .-yuv_rgb_line
