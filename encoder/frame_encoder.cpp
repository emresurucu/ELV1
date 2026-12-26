#include "frame_encoder.h"

#include "metrics.h"

void FrameEncoder::write_residual(const MbChoice& mb, int mx, int my) {
  rc.bit(c->tx_size[mb.intra][0], mb.tx > 0);
  if (mb.tx) rc.bit(c->tx_size[mb.intra][1], mb.tx == 2);

  const int log2n = 4 - mb.tx, n = 1 << log2n, cls = CLASS_LUMA16 - mb.tx;
  const int blocks = 1 << (2 * mb.tx);
  bool any = false, group_coded = true;
  for (int k = 0; k < blocks; k++) {
    if (mb.tx == 2 && (k & 3) == 0) {  // shared bit of four 4x4s
      group_coded = false;
      for (int i = 0; i < 4; i++) group_coded |= mb.last[k + i] >= 0;
      rc.bit(c->cbf_luma[2], group_coded);
    }
    if (mb.intra) {
      const BlockPosition pos = block_position(mb.tx, k);
      const int x4 = mx * 4 + pos.x / 4, y4 = my * 4 + pos.y / 4;
      const int mode = mb.luma_modes[mb.tx == 1 ? k * 4 : k];
      write_intra_mode(rc, *c, mode_left_of(x4, y4), mode_above(x4, y4), mode);
      set_modes(x4, y4, n / 4, mode);
    }
    if (!group_coded) continue;
    const bool coded = mb.last[k] >= 0;
    rc.bit(c->cbf_luma[mb.tx == 2 ? 3 : mb.tx], coded);
    if (coded) write_coefs(rc, *c, cls, log2n, mb.levels + k * n * n, mb.last[k]);
    any |= coded;
  }

  if (mb.intra) {
    rc.bit(c->chroma_mode_explicit, !mb.chroma_from_luma);
    if (!mb.chroma_from_luma) write_tree(rc, c->chroma_mode_tree, 2, mb.chroma_mode);
  }
  int coded_before = any;
  for (int p = 0; p < 2; p++) {
    const int last = mb.last[16 + p];
    rc.bit(c->cbf_chroma[p][coded_before], last >= 0);
    if (last >= 0) write_coefs(rc, *c, CLASS_CHROMA, 3, mb.levels + 256 + p * 64, last);
    coded_before = p ? 0 : coded_before + (last >= 0);
  }
}

void FrameEncoder::encode_macroblock(int mx, int my) {
  MotionInfo* m = motion_at(mx, my);
  MbChoice best;
  if (type != FRAME_I) try_inter(best, mx, my, m);
  if (type == FRAME_I || (best.cost > lambda * 12 && estimate_intra(mx, my) < 1.3f * inter_estimate)) try_intra(best, mx, my, m);

  // Bitstream
  write_header(rc, best, mx, my, m);
  skip_grid[my * codec.mbw + mx] = best.skip;
  intra_grid[my * codec.mbw + mx] = best.intra;
  if (!best.intra) set_modes(mx * 4, my * 4, 4, MODE_DC);
  int coded = 0;  // one bit per 8x8
  if (!best.skip) {
    write_residual(best, mx, my);
    for (int k = 0; k < (1 << (2 * best.tx)); k++)
      if (best.last[k] >= 0) coded |= best.tx == 0 ? 15 : best.tx == 1 ? 1 << k : 1 << (k >> 2);
  }

  // State seen by later MBs
  for (int i = 0; i < 4; i++) {
    MotionInfo motion = best.motion[i];
    motion.residual = (coded >> i & 1) ? (best.tx == 0 ? RESIDUAL_TX16 : RESIDUAL_CODED) : RESIDUAL_NONE;
    m[(i >> 1) * mi_stride + (i & 1)] = motion;
  }
  cycles += cycles_macroblock(best);
  const u8* planes[3] = {best.Y, best.U, best.V};
  for (int p = 0; p < 3; p++) {
    const int n = p ? 8 : 16, stride = recon->stride(p);
    for (int y = 0; y < n; y++)
      memcpy(recon->plane(p) + (my * n + y) * stride + mx * n, planes[p] + y * n, n);
  }
}

// Choose filter strength (0..7) by trial: the one minimizing true SSE wins.
PicturePtr FrameEncoder::choose_deblocking(int qp, int& best_strength, double best_sse[3]) {
  PicturePtr best;
  double best_total = 1e30;
  best_strength = 0;
  for (int strength = 0; strength < 8; strength++) {
    PicturePtr filtered = std::make_shared<Picture>();
    filtered->alloc(W, H);
    filtered->pixels = recon->pixels;
    for (int my = 0; my < codec.mbh; my++)
      deblock_row(filtered->plane(0) + my * 16 * W, filtered->plane(1) + my * 8 * (W / 2),
                  filtered->plane(2) + my * 8 * (W / 2), W, codec.mbw, my > 0, motion_at(0, my),
                  mi_stride, qp, strength);
    double plane_sse[3], total = 0;
    for (int p = 0; p < 3; p++) {
      plane_sse[p] = sse(source.plane(p), source.stride(p), filtered->plane(p), filtered->stride(p),
                         p ? W / 2 : W, p ? H / 2 : H);
      total += plane_sse[p];
    }
    if (total < best_total) {
      best_total = total;
      best_strength = strength;
      best = filtered;
      for (int p = 0; p < 3; p++) best_sse[p] = plane_sse[p];
    }
  }
  return best;
}

EncodedFrame FrameEncoder::encode(int frame_type, int qp, int ref0, int ref1, int store, int disp) {
  type = frame_type;
  qstep = QSTEP[qp];
  step = qstep / 16.f;
  const float type_scale = type == FRAME_B_NONREF ? opt.lambda_b_nonref : type == FRAME_B ? opt.lambda_b : 1.f;
  lambda = type_scale * opt.lambda_scale * step * step;
  sqrt_lambda = sqrtf(lambda);
  cycle_lambda = cycle_weight * lambda / 1000;
  build_cycle_cost();
  if (type == FRAME_I)
    for (auto& contexts : codec.contexts) reset(contexts);
  c = &codec.contexts[type > FRAME_B ? FRAME_B : type];

  mi_stride = codec.mbw * 2 + 2;
  MotionInfo outside = {};
  outside.ref = REF_OUTSIDE;
  motion_grid.assign(mi_stride * (codec.mbh * 2 + 1), outside);
  skip_grid.assign(codec.mbw * codec.mbh, 0);
  intra_grid = skip_grid;
  mode_grid.assign(W / 4 * (H / 4), MODE_DC);

  if (type != FRAME_I) {
    refs[0] = codec.slots[ref0].get();
    refs[1] = codec.slots[ref1].get();
    for (int l = 0; l < 2; l++)
      for (int p = 0; p < 3; p++) ref_planes[l].plane[p] = refs[l]->plane(p);
  }
  recon = std::make_shared<Picture>();
  recon->alloc(W, H);
  for (int my = 0; my < codec.mbh; my++)
    for (int mx = 0; mx < codec.mbw; mx++) encode_macroblock(mx, my);
  rc.finish();

  EncodedFrame frame;
  int deblock;
  PicturePtr final_picture = choose_deblocking(qp, deblock, frame.sse);
  if (type != FRAME_B_NONREF) {
    final_picture->build_quarter_planes();
    final_picture->build_low_res();
  }
  codec.slots[store] = final_picture;

  cycles += cycles_frame(rc.out.size(), type, deblock, codec.mbw * codec.mbh);
  frame.type = type;
  frame.deblock = deblock;
  frame.qp = qp;
  frame.refs[0] = ref0;
  frame.refs[1] = ref1;
  frame.store = store;
  frame.disp = disp;
  frame.cycles = cycles;
  frame.payload = std::move(rc.out);
  return frame;
}
