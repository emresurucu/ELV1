#include "frame_encoder.h"

#include "metrics.h"

const Effort EFFORT[4] = {
  {.intra_modes = 4},  // I
  {.fully_coded = 4, .candidate_range = 1.25f, .precise_starts = 9, .subpel_rounds = 2, .bi_rounds = 4,
   .split_threshold = 50, .split_gain = INFINITE_COST, .intra_modes = 4, .intra_threshold = 12, .block32_coded = 3},  // P
  {.fully_coded = 3, .candidate_range = 1.12f, .precise_starts = 1, .subpel_rounds = 2, .bi_rounds = 4,
   .split_threshold = 120, .split_gain = 1, .intra_modes = 2, .intra_threshold = 12, .block32_coded = 2},  // B
  {.fully_coded = 3, .candidate_range = 1.12f, .precise_starts = 1, .subpel_rounds = 1, .bi_rounds = 2,
   .split_threshold = INFINITE_COST, .split_gain = 0, .intra_modes = 2, .intra_threshold = 60, .block32_coded = 2},  // B that is not a reference
};

void FrameEncoder::write_residual(const MbChoice& mb, int mx, int my) {
  BitRecorder& rc = row_bits[my].residual;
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

void FrameEncoder::choose_macroblock(MbChoice& best, int mx, int my) {
  MotionInfo* m = motion_at(mx, my);
  for (bool& valid : coef_costs_valid) valid = false;
  if (type != FRAME_I) try_inter(best, mx, my, m);
  if (type == FRAME_I || (best.cost > lambda * effort.intra_threshold && intra_may_win(mx, my))) try_intra(best, mx, my, m);
}

// Update the state seen by later MBs.
void FrameEncoder::store_macroblock(const MbChoice& best, int mx, int my) {
  MotionInfo* m = motion_at(mx, my);
  skip_grid[my * codec.mbw + mx] = best.skip;
  intra_grid[my * codec.mbw + mx] = best.intra;
  if (!best.intra) set_modes(mx * 4, my * 4, 4, MODE_DC);
  int coded = 0;  // one bit per 8x8
  if (!best.skip) {
    for (int k = 0; best.intra && k < (1 << (2 * best.tx)); k++) {
      const BlockPosition pos = block_position(best.tx, k);
      set_modes(mx * 4 + pos.x / 4, my * 4 + pos.y / 4, 4 >> best.tx, best.luma_modes[best.tx == 1 ? k * 4 : k]);
    }
    for (int k = 0; k < (1 << (2 * best.tx)); k++)
      if (best.last[k] >= 0) coded |= best.tx == 0 ? 15 : best.tx == 1 ? 1 << k : 1 << (k >> 2);
  }

  for (int i = 0; i < 4; i++) {
    MotionInfo motion = best.motion[i];
    motion.residual = (coded >> i & 1) ? (best.tx == 0 ? RESIDUAL_TX16 : RESIDUAL_CODED) : RESIDUAL_NONE;
    m[(i >> 1) * mi_stride + (i & 1)] = motion;
  }
  const u8* planes[3] = {best.Y, best.U, best.V};
  for (int p = 0; p < 3; p++) {
    const int n = p ? 8 : 16, stride = recon->stride(p);
    for (int y = 0; y < n; y++)
      memcpy(recon->plane(p) + (my * n + y) * stride + mx * n, planes[p] + y * n, n);
  }
}

void FrameEncoder::encode_macroblock(int mx, int my) {
  MbChoice& best = chosen[mx];
  if (!is_chosen[mx]) {
    best = MbChoice();
    choose_macroblock(best, mx, my);
  }
  is_chosen[mx] = false;
  write_header(row_bits[my].header, best, mx, my, motion_at(mx, my));
  if (!best.skip) write_residual(best, mx, my);
  if (!best.intra) {
    work += fetch(best.motion, mx, my);
    mark_tiles(best.motion, mx, my);
  }
  store_macroblock(best, mx, my);
  work.cycles += cycles_macroblock(best);
}

// Choose filter strength (0..7) by trial: the one minimizing true SSE wins.
PicturePtr FrameEncoder::choose_deblocking(int qp, int& best_strength, double best_sse[3]) {
  // Filter and compare a part of the frame. Filtering reaches 8 rows (4 in chroma) into the MB row above.
  PicturePtr filtered = std::make_shared<Picture>();
  filtered->alloc(W, H);
  auto filter_rows = [&](int first, int end, int strength, int64_t error[3]) {
    for (int p = 0; p < 3; p++) {
      const int n = p ? 8 : 16, stride = recon->stride(p), from = std::max(0, first * n - n / 2) * stride;
      memcpy(filtered->plane(p) + from, recon->plane(p) + from, end * n * stride - from);
    }
    for (int my = first; my < end && strength; my++)
      deblock_row(filtered->plane(0) + my * 16 * W, filtered->plane(1) + my * 8 * (W / 2),
                  filtered->plane(2) + my * 8 * (W / 2), W, codec.mbw, my > 0, motion_at(0, my), mi_stride, qp, strength);
    for (int p = 0; p < 3; p++) {
      const int n = p ? 8 : 16, stride = recon->stride(p);
      error[p] += sse(source.plane(p) + first * n * stride, stride, filtered->plane(p) + first * n * stride, stride,
                      stride, (end - first) * n);
    }
  };
  int64_t errors[8];
  for (int64_t& e : errors) e = -1;
  auto error_at = [&](int strength) -> int64_t {
    if (strength < 0 || strength > 7) return INT64_MAX;
    if (errors[strength] < 0) {
      int64_t error[3] = {0};
      for (int my = codec.mbh > 1; my < codec.mbh; my += 2)  // every other row tells enough
        filter_rows(my, my + 1, strength, error);
      errors[strength] = error[0] + error[1] + error[2];
    }
    return errors[strength];
  };
  // The error has a single minimum over strength: walk downhill from the previous frame's choice.
  int strength = codec.deblock_strength[type];
  while (error_at(strength - 1) <= error_at(strength)) strength--;
  while (error_at(strength + 1) < error_at(strength)) strength++;
  codec.deblock_strength[type] = best_strength = strength;

  int64_t error[3] = {0};
  filter_rows(0, codec.mbh, strength, error);
  for (int p = 0; p < 3; p++) best_sse[p] = error[p];
  return filtered;
}

EncodedFrame FrameEncoder::encode(int frame_type, int qp, int ref0, int ref1, int store, int disp) {
  type = frame_type;
  effort = EFFORT[type];
  qstep = QSTEP[qp];
  step = qstep / 16.f;
  const float type_scale = type >= FRAME_B ? LAMBDA_B : 1.f;
  lambda = type_scale * LAMBDA_SCALE * step * step;
  sqrt_lambda = sqrtf(lambda);
  cycle_lambda = cycle_weight * lambda / 1000;
  if (board.slowness > 0) {  // what matters more depends on the frame: take the last one of this type
    const DecoderWork& last = codec.last_work[type];
    const double bytes = last.tiles * 64 + W * H * 1.5, time = board.time(last.cycles, bytes);
    const double cycle_share = std::max(0.05, pow(last.cycles / time, 2));
    cycle_lambda *= cycle_share;
    tile_cycles = 64 * board.slowness * pow(bytes / time, 2) / cycle_share;
  }
  build_cycle_cost();
  if (type == FRAME_I)
    for (int i = 0; i < 3; i++) reset(codec.contexts[i], i);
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
  block32_grid.assign((codec.mbw / 2 + 1) * (codec.mbh / 2 + 1), BLOCK32_NONE);
  chosen.resize(codec.mbw);
  is_chosen.assign(codec.mbw, false);
  block32_lower.resize(codec.mbw);
  row_bits.resize(codec.mbh);
  tile_stamp.assign(2 * (W / 16) * (H / 4 + (H / 2 + 3) / 4), 0);

  EncodedFrame frame;
  for (int my = 0; my < codec.mbh; my++)
    for (int mx = 0; mx < codec.mbw; mx++) {
      if (type != FRAME_I && !(mx & 1) && encode_block32_row(mx, my)) mx++;
      else encode_macroblock(mx, my);
    }
  RangeEncoder rc;
  row_bits[0].header.replay(rc);
  for (int my = 0; my < codec.mbh; my++) {
    if (my + 1 < codec.mbh) row_bits[my + 1].header.replay(rc);
    row_bits[my].residual.replay(rc);
  }
  rc.finish();

  int deblock;
  PicturePtr final_picture = choose_deblocking(qp, deblock, frame.sse);
  if (type != FRAME_B_NONREF) {
    final_picture->build_search_planes();
    final_picture->build_low_res();
  }
  codec.slots[store] = final_picture;

  work.cycles += cycles_frame(rc.out.size(), type, deblock, codec.mbw * codec.mbh);
  frame.type = type;
  frame.deblock = deblock;
  frame.qp = qp;
  frame.refs[0] = ref0;
  frame.refs[1] = ref1;
  frame.store = store;
  frame.disp = disp;
  codec.last_work[type] = work;
  frame.cycles = board.time(work.cycles, work.tiles * 64 + W * H * 1.5);
  frame.payload = std::move(rc.out);
  return frame;
}
