// SPDX-License-Identifier: GPL-3.0-or-later
// H.264 decoder front end: NAL units, parameter sets, slice headers, picture order count, reference picture management and output order.
#include "psprt/h264.hpp"

#include <algorithm>
#include <climits>

#include "h264_internal.hpp"

namespace psprt::h264 {

namespace {

const u8 kDefault4x4Intra[16] = {6, 13, 13, 20, 20, 20, 28, 28, 28, 28, 32, 32, 32, 37, 37, 42};
const u8 kDefault4x4Inter[16] = {10, 14, 14, 20, 20, 20, 24, 24, 24, 24, 27, 27, 27, 30, 30, 34};

// Parses one scaling_list(); returns false when useDefaultScalingMatrixFlag is set.
bool parse_scaling_list(BitReader& r, u8* list, int size) {
  int last = 8, next = 8;
  bool use_default = false;
  for (int j = 0; j < size; ++j) {
    if (next != 0) {
      int delta = r.se();
      next = (last + delta + 256) & 255;
      use_default = (j == 0 && next == 0);
    }
    int v = next == 0 ? last : next;
    if (size == 16) list[j] = static_cast<u8>(v);
    last = v;
  }
  return !use_default;
}

void skip_hrd(BitReader& r) {
  u32 cnt = r.ue() + 1;
  r.read(8);
  for (u32 i = 0; i < cnt && i < 32; ++i) {
    r.ue();
    r.ue();
    r.read1();
  }
  r.read(20);
}

// Resolves the 4x4 lists of a parameter set into raster order weights. `fallback_b` is the sequence-level list set used by fall-back
// rule B (or nullptr for rule A).
void resolve_lists(const bool* present, const bool* use_default_ok, const u8 (*raw)[16], const u8 (*fb)[16], u8 (*out)[16]) {
  for (int i = 0; i < 6; ++i) {
    u8 zz[16];
    if (present[i]) {
      if (use_default_ok[i]) std::memcpy(zz, raw[i], 16);
      else std::memcpy(zz, i < 3 ? kDefault4x4Intra : kDefault4x4Inter, 16);
    } else if (i == 0 || i == 3) {
      if (fb) {
        // fall-back rule B: the sequence-level list (stored raster); convert back is not needed, copy directly below
        std::memcpy(out[i], fb[i], 16);
        continue;
      }
      std::memcpy(zz, i == 0 ? kDefault4x4Intra : kDefault4x4Inter, 16);
    } else {
      std::memcpy(out[i], out[i - 1], 16);
      continue;
    }
    for (int k = 0; k < 16; ++k) out[i][kZigzag4x4[k]] = zz[k];
  }
}

}  // namespace

Decoder::Impl::Impl() {
  std::memset(dq, 0, sizeof(dq));
  std::memset(coef, 0, sizeof(coef));
  std::memset(coef_c, 0, sizeof(coef_c));
}

void Decoder::Impl::reset() {
  for (auto& s : sps_) s = Sps();
  for (auto& p : pps_) p = Pps();
  sps = nullptr;
  pps = nullptr;
  pool.clear();
  refs.clear();
  out_q.clear();
  ready.clear();
  cur = nullptr;
  gray.reset();
  pic_open = false;
  prev_poc_msb = prev_poc_lsb = prev_frame_num_offset = prev_frame_num = prev_ref_frame_num = 0;
  prev_mmco5 = false;
  have_idr = false;
  mbw = mbh = 0;
  pictures = 0;
  errors = 0;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Parameter sets
// ---------------------------------------------------------------------------------------------------------------------------------
bool Decoder::Impl::parse_sps(BitReader& r) {
  Sps s;
  s.profile_idc = r.read(8);
  s.constraint = r.read(8);
  s.level_idc = r.read(8);
  s.id = r.ue();
  if (s.id > 31) return false;
  int p = s.profile_idc;
  if (p == 100 || p == 110 || p == 122 || p == 244 || p == 44 || p == 83 || p == 86 || p == 118 || p == 128 || p == 138 || p == 139 ||
      p == 134 || p == 135) {
    s.chroma_format_idc = r.ue();
    if (s.chroma_format_idc == 3) r.read1();
    s.bit_depth_luma = r.ue() + 8;
    s.bit_depth_chroma = r.ue() + 8;
    r.read1();  // qpprime_y_zero_transform_bypass_flag
    s.scaling_matrix_present = r.read1();
    if (s.scaling_matrix_present) {
      int n = s.chroma_format_idc != 3 ? 8 : 12;
      for (int i = 0; i < n; ++i) {
        if (r.read1()) {
          u8 tmp[64];
          bool ok = parse_scaling_list(r, i < 6 ? s.scaling_raw[i] : tmp, i < 6 ? 16 : 64);
          if (i < 6) {
            s.scaling_present[i] = true;
            s.scaling_use_list[i] = ok;
          }
        }
      }
    }
    if (s.chroma_format_idc != 1 || s.bit_depth_luma != 8 || s.bit_depth_chroma != 8) s.unsupported = true;
  }
  s.log2_max_frame_num = r.ue() + 4;
  s.poc_type = r.ue();
  if (s.log2_max_frame_num > 16 || s.poc_type > 2) return false;
  if (s.poc_type == 0) {
    s.log2_max_poc_lsb = r.ue() + 4;
    if (s.log2_max_poc_lsb > 16) return false;
  } else if (s.poc_type == 1) {
    s.delta_pic_order_always_zero = r.read1();
    s.offset_for_non_ref_pic = r.se();
    s.offset_for_top_to_bottom = r.se();
    s.num_ref_frames_in_poc_cycle = r.ue();
    if (s.num_ref_frames_in_poc_cycle > 255) return false;
    for (int i = 0; i < s.num_ref_frames_in_poc_cycle; ++i) s.offset_for_ref_frame[i] = r.se();
  }
  s.max_num_ref_frames = r.ue();
  if (s.max_num_ref_frames > 16) return false;
  s.gaps_allowed = r.read1();
  int wmbs = r.ue() + 1;
  int hmap = r.ue() + 1;
  s.frame_mbs_only = r.read1();
  if (!s.frame_mbs_only) {
    s.mbaff = r.read1();
    if (s.mbaff) s.unsupported = true;
  }
  s.mb_w = wmbs;
  s.mb_h = hmap * (s.frame_mbs_only ? 1 : 2);
  if (wmbs > 512 || s.mb_h > 512 || wmbs * s.mb_h > 36864) return false;
  s.direct_8x8_inference = r.read1();
  if (r.read1()) {
    int cux = 2, cuy = 2 * (s.frame_mbs_only ? 1 : 2);
    s.crop_l = r.ue() * cux;
    s.crop_r = r.ue() * cux;
    s.crop_t = r.ue() * cuy;
    s.crop_b = r.ue() * cuy;
    if (s.crop_l + s.crop_r >= s.mb_w * 16 || s.crop_t + s.crop_b >= s.mb_h * 16) return false;
  }
  if (r.read1()) {  // vui_parameters_present_flag
    if (r.read1()) {
      if (r.read(8) == 255) r.read(32);
    }
    if (r.read1()) r.read1();
    if (r.read1()) {
      r.read(4);
      if (r.read1()) r.read(24);
    }
    if (r.read1()) {
      r.ue();
      r.ue();
    }
    if (r.read1()) {
      r.read(32);
      r.read(32);
      r.read1();
    }
    bool nal_hrd = r.read1();
    if (nal_hrd) skip_hrd(r);
    bool vcl_hrd = r.read1();
    if (vcl_hrd) skip_hrd(r);
    if (nal_hrd || vcl_hrd) r.read1();
    r.read1();  // pic_struct_present_flag
    if (r.read1()) {
      r.read1();
      r.ue();
      r.ue();
      r.ue();
      r.ue();
      int reorder = r.ue();
      int maxdec = r.ue();
      if (!r.overrun()) {
        s.num_reorder_frames = reorder;
        s.max_dec_frame_buffering = maxdec;
      }
    }
  }
  if (r.overrun() && s.num_reorder_frames >= 0) {
    // only the optional VUI tail was truncated
  }
  s.valid = true;
  sps_[s.id] = s;
  return true;
}

bool Decoder::Impl::parse_pps(BitReader& r) {
  Pps p;
  p.id = r.ue();
  p.sps_id = r.ue();
  if (p.id > 255 || p.sps_id > 31) return false;
  p.cabac = r.read1();
  p.bottom_field_pic_order = r.read1();
  p.num_slice_groups = r.ue() + 1;
  if (p.num_slice_groups > 1) {
    p.unsupported = true;  // FMO: the slice group map is not parsed
    p.valid = true;
    pps_[p.id] = p;
    return true;
  }
  p.num_ref_idx_default[0] = r.ue() + 1;
  p.num_ref_idx_default[1] = r.ue() + 1;
  if (p.num_ref_idx_default[0] > 32 || p.num_ref_idx_default[1] > 32) return false;
  p.weighted_pred = r.read1();
  p.weighted_bipred_idc = r.read(2);
  p.init_qp = 26 + r.se();
  p.init_qs = 26 + r.se();
  p.chroma_qp_offset[0] = r.se();
  p.chroma_qp_offset[1] = p.chroma_qp_offset[0];
  p.deblocking_control = r.read1();
  p.constrained_intra = r.read1();
  p.redundant_pic_cnt_present = r.read1();
  if (r.more_rbsp_data()) {
    p.transform_8x8 = r.read1();
    p.scaling_matrix_present = r.read1();
    if (p.scaling_matrix_present) {
      const Sps& s = sps_[p.sps_id];
      int n = 6 + ((s.valid ? s.chroma_format_idc : 1) != 3 ? 2 : 6) * (p.transform_8x8 ? 1 : 0);
      for (int i = 0; i < n; ++i) {
        if (r.read1()) {
          u8 tmp[64];
          bool ok = parse_scaling_list(r, i < 6 ? p.scaling_raw[i] : tmp, i < 6 ? 16 : 64);
          if (i < 6) {
            p.scaling_present[i] = true;
            p.scaling_use_list[i] = ok;
          }
        }
      }
    }
    p.chroma_qp_offset[1] = r.se();
    if (p.transform_8x8) p.unsupported = true;
  }
  if (r.overrun()) return false;
  p.valid = true;
  pps_[p.id] = p;
  return true;
}

bool Decoder::Impl::parse_slice_header(BitReader& r, int nal_type, int nal_ref_idc, SliceHeader& s) {
  s = SliceHeader();
  s.nal_type = nal_type;
  s.nal_ref_idc = nal_ref_idc;
  s.idr = nal_type == 5;
  s.first_mb = r.ue();
  u32 st = r.ue();
  if (st > 9) return false;
  st %= 5;
  if (st >= 3) return false;  // SP / SI
  s.type = st == 0 ? 0 : st == 1 ? 1 : 2;
  s.pps_id = r.ue();
  if (s.pps_id > 255 || !pps_[s.pps_id].valid) return false;
  const Pps& p = pps_[s.pps_id];
  if (!sps_[p.sps_id].valid) return false;
  const Sps& sp = sps_[p.sps_id];
  s.frame_num = r.read(sp.log2_max_frame_num);
  if (!sp.frame_mbs_only) {
    s.field_pic = r.read1();
    if (s.field_pic) s.bottom_field = r.read1();
  }
  if (s.idr) s.idr_pic_id = r.ue();
  if (sp.poc_type == 0) {
    s.poc_lsb = r.read(sp.log2_max_poc_lsb);
    if (p.bottom_field_pic_order && !s.field_pic) s.delta_poc_bottom = r.se();
  } else if (sp.poc_type == 1 && !sp.delta_pic_order_always_zero) {
    s.delta_poc[0] = r.se();
    if (p.bottom_field_pic_order && !s.field_pic) s.delta_poc[1] = r.se();
  }
  if (p.redundant_pic_cnt_present) s.redundant_pic_cnt = r.ue();
  if (s.type == 1) s.direct_spatial = r.read1();
  s.num_ref_idx[0] = p.num_ref_idx_default[0];
  s.num_ref_idx[1] = p.num_ref_idx_default[1];
  if (s.type != 2) {
    if (r.read1()) {
      s.num_ref_idx[0] = r.ue() + 1;
      if (s.type == 1) s.num_ref_idx[1] = r.ue() + 1;
    }
    if (s.num_ref_idx[0] > 32 || s.num_ref_idx[1] > 32) return false;
  }
  if (s.type != 1) s.num_ref_idx[1] = 0;
  if (s.type == 2) s.num_ref_idx[0] = 0;
  for (int l = 0; l < (s.type == 1 ? 2 : s.type == 0 ? 1 : 0); ++l) {
    if (r.read1()) {
      for (;;) {
        u32 op = r.ue();
        if (op == 3) break;
        if (op > 3 || s.reorder_n[l] >= 33 || r.overrun()) return false;
        s.reorder[l][s.reorder_n[l]].op = op;
        s.reorder[l][s.reorder_n[l]].val = r.ue();
        ++s.reorder_n[l];
      }
    }
  }
  s.explicit_weights = (p.weighted_pred && s.type == 0) || (p.weighted_bipred_idc == 1 && s.type == 1);
  if (s.explicit_weights) {
    s.luma_log2_wd = r.ue();
    s.chroma_log2_wd = r.ue();
    if (s.luma_log2_wd > 7 || s.chroma_log2_wd > 7) return false;
    for (int l = 0; l < (s.type == 1 ? 2 : 1); ++l) {
      for (int i = 0; i < s.num_ref_idx[l]; ++i) {
        WeightEntry& w = s.weights[l][i];
        w.w[0] = static_cast<s16>(1 << s.luma_log2_wd);
        w.w[1] = w.w[2] = static_cast<s16>(1 << s.chroma_log2_wd);
        if (r.read1()) {
          w.luma_flag = true;
          w.w[0] = static_cast<s16>(r.se());
          w.o[0] = static_cast<s16>(r.se());
        }
        if (r.read1()) {
          w.chroma_flag = true;
          for (int c = 1; c < 3; ++c) {
            w.w[c] = static_cast<s16>(r.se());
            w.o[c] = static_cast<s16>(r.se());
          }
        }
      }
    }
  }
  if (nal_ref_idc != 0) {
    if (s.idr) {
      s.no_output_of_prior_pics = r.read1();
      s.long_term_reference_flag = r.read1();
    } else {
      s.adaptive_ref_pic_marking = r.read1();
      if (s.adaptive_ref_pic_marking) {
        for (;;) {
          u32 op = r.ue();
          if (op == 0) break;
          if (op > 6 || s.mmco_n >= 66 || r.overrun()) return false;
          Mmco& m = s.mmco[s.mmco_n++];
          m.op = op;
          if (op == 1 || op == 3) m.a = r.ue();
          if (op == 2) m.a = r.ue();
          if (op == 3) m.b = r.ue();
          if (op == 6) m.b = r.ue();
          if (op == 4) m.a = r.ue();
        }
      }
    }
  }
  if (p.cabac && s.type != 2) s.cabac_init_idc = r.ue();
  if (s.cabac_init_idc > 2) return false;
  s.qp = p.init_qp + r.se();
  if (p.deblocking_control) {
    s.disable_deblock = r.ue();
    if (s.disable_deblock > 2) return false;
    if (s.disable_deblock != 1) {
      s.alpha_off = r.se() * 2;
      s.beta_off = r.se() * 2;
      if (std::abs(s.alpha_off) > 12 || std::abs(s.beta_off) > 12) return false;
    }
  }
  if (s.qp < 0 || s.qp > 51) return false;
  if (r.overrun()) return false;
  s.data_bit_pos = r.pos();
  return true;
}

// Builds dq[list][qp][raster] from the active scaling matrices (flat when none are sent).
void Decoder::Impl::setup_dequant() {
  static const int kNorm[6][3] = {{10, 16, 13}, {11, 18, 14}, {13, 20, 16}, {14, 23, 18}, {16, 25, 20}, {18, 29, 23}};
  u8 seq[6][16], pic[6][16];
  if (asps.scaling_matrix_present) {
    resolve_lists(asps.scaling_present, asps.scaling_use_list, asps.scaling_raw, nullptr, seq);
  } else {
    std::memset(seq, 16, sizeof(seq));
  }
  if (pps->scaling_matrix_present) {
    resolve_lists(pps->scaling_present, pps->scaling_use_list, pps->scaling_raw, asps.scaling_matrix_present ? seq : nullptr, pic);
  } else {
    std::memcpy(pic, seq, sizeof(pic));
  }
  for (int l = 0; l < 6; ++l)
    for (int q = 0; q < 52; ++q)
      for (int i = 0; i < 16; ++i) {
        int x = i & 3, y = i >> 2;
        int cls = ((x & 1) == 0 && (y & 1) == 0) ? 0 : ((x & 1) && (y & 1)) ? 1 : 2;
        dq[l][q][i] = (pic[l][i] * kNorm[q % 6][cls]) << (q / 6);
      }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// NAL units
// ---------------------------------------------------------------------------------------------------------------------------------
int Decoder::Impl::decode(const u8* data, size_t size, s64 pts) {
  errors_this_call = 0;
  cur_pts = pts;
  size_t i = 0;
  // find the first start code
  auto find_start = [&](size_t from) -> size_t {
    for (size_t k = from; k + 2 < size; ++k) {
      if (data[k + 2] > 1) {
        k += 2;
        continue;
      }
      if (data[k] == 0 && data[k + 1] == 0 && data[k + 2] == 1) return k;
    }
    return size;
  };
  i = find_start(0);
  while (i < size) {
    size_t begin = i + 3;
    size_t next = find_start(begin);
    size_t end = next;
    while (end > begin && data[end - 1] == 0) --end;  // trailing_zero_8bits / the zero of a 4 byte start code
    if (end > begin) {
      const u8* nal = data + begin;
      size_t n = end - begin;
      int hdr = nal[0];
      if (hdr & 0x80) {
        note_error();
      } else {
        int type = hdr & 31, ref_idc = (hdr >> 5) & 3;
        rbsp.resize(n + 16);
        size_t o = 0;
        int zeros = 0;
        for (size_t k = 1; k < n; ++k) {
          u8 b = nal[k];
          if (zeros >= 2 && b == 3) {
            zeros = 0;
            continue;
          }
          zeros = b == 0 ? zeros + 1 : 0;
          rbsp[o++] = b;
        }
        std::memset(rbsp.data() + o, 0, 16);
        handle_nal(rbsp.data(), o, type, ref_idc);
      }
    }
    i = next;
  }
  if (pic_open) finish_picture();
  return errors_this_call;
}

void Decoder::Impl::handle_nal(const u8* d, size_t n, int type, int ref_idc) {
  BitReader r(d, n);
  switch (type) {
    case 1:
    case 5: {
      SliceHeader s;
      if (!parse_slice_header(r, type, ref_idc, s)) {
        note_error();
        return;
      }
      handle_slice(r, d, n, s);
      break;
    }
    case 2:
    case 3:
    case 4:
      note_error();  // data partitioning
      break;
    case 7:
      if (!parse_sps(r)) note_error();
      break;
    case 8:
      if (!parse_pps(r)) note_error();
      break;
    default:
      break;
  }
}

static bool new_picture(const SliceHeader& a, const SliceHeader& b, const Sps& sp) {
  if (a.frame_num != b.frame_num || a.pps_id != b.pps_id || a.field_pic != b.field_pic || a.bottom_field != b.bottom_field) return true;
  if ((a.nal_ref_idc == 0) != (b.nal_ref_idc == 0)) return true;
  if (sp.poc_type == 0 && (a.poc_lsb != b.poc_lsb || a.delta_poc_bottom != b.delta_poc_bottom)) return true;
  if (sp.poc_type == 1 && (a.delta_poc[0] != b.delta_poc[0] || a.delta_poc[1] != b.delta_poc[1])) return true;
  if (a.idr != b.idr) return true;
  if (a.idr && b.idr && a.idr_pic_id != b.idr_pic_id) return true;
  return false;
}

void Decoder::Impl::handle_slice(BitReader& r, const u8* d, size_t n, SliceHeader& s) {
  const Pps& p = pps_[s.pps_id];
  const Sps& sp = sps_[p.sps_id];
  if (s.redundant_pic_cnt > 0) return;
  if (sp.unsupported || p.unsupported || s.field_pic) {
    note_error();
    return;
  }
  if (pic_open && (new_picture(first_sh, s, sp) || (s.first_mb == 0 && mbs_decoded > 0))) finish_picture();
  if (!pic_open) {
    if (!start_picture(s)) {
      note_error();
      return;
    }
  }
  if (s.first_mb >= mbw * mbh) {
    note_error();
    return;
  }
  pps = &p;
  sh = s;
  if (s.type != 2 && !build_ref_lists()) {
    note_error();
    return;
  }
  slice_data_bytes = d;
  slice_data_size = n;
  br = r;
  if (!decode_slice_data()) note_error();
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Picture start / end
// ---------------------------------------------------------------------------------------------------------------------------------
Pic* Decoder::Impl::alloc_pic() {
  Pic* p = nullptr;
  for (auto& up : pool) {
    Pic* q = up.get();
    if (q == cur) continue;
    if (std::find(refs.begin(), refs.end(), q) != refs.end()) continue;
    if (std::find(out_q.begin(), out_q.end(), q) != out_q.end()) continue;
    p = q;
    break;
  }
  if (!p) {
    pool.push_back(std::make_unique<Pic>());
    p = pool.back().get();
  }
  int W = mbw * 16, H = mbh * 16;
  if (p->w != W || p->h != H) {
    p->w = W;
    p->h = H;
    p->plane[0].assign(size_t(W) * H, 0);
    p->plane[1].assign(size_t(W / 2) * (H / 2), 0);
    p->plane[2].assign(size_t(W / 2) * (H / 2), 0);
    p->stride[0] = W;
    p->stride[1] = p->stride[2] = W / 2;
    for (int l = 0; l < 2; ++l) {
      p->mv[l].assign(size_t(w4) * h4, Pic::Mv{0, 0});
      p->ref[l].assign(size_t(w4) * h4, -1);
      p->refid[l].assign(size_t(w4) * h4, -1);
    }
  }
  p->id = next_pic_id++;
  p->ref_state = 0;
  p->non_existing = false;
  p->lt_idx = 0;
  return p;
}

void Decoder::Impl::activate_sps(const Sps& s) {
  bool change = sps == nullptr || asps.mb_w != s.mb_w || asps.mb_h != s.mb_h;
  if (change) {
    // new picture size: everything queued goes out first, the buffers are rebuilt
    output_all();
    refs.clear();
    pool.clear();
    cur = nullptr;
    gray.reset();
  }
  asps = s;
  sps = &asps;
  mbw = s.mb_w;
  mbh = s.mb_h;
  w4 = mbw * 4;
  h4 = mbh * 4;
  if (change) {
    size_t nmb = size_t(mbw) * mbh;
    mbi.assign(nmb, MbInfo());
    nnz.assign(size_t(w4) * h4, 0);
    for (auto& v : nnz_c) v.assign(size_t(w4 / 2) * (h4 / 2), 0);
    ipred.assign(size_t(w4) * h4, 2);
    for (auto& v : mvd) v.assign(size_t(w4) * h4 * 2, 0);
    gray = std::make_unique<Pic>();
    Pic* g = gray.get();
    g->w = mbw * 16;
    g->h = mbh * 16;
    g->plane[0].assign(size_t(g->w) * g->h, 128);
    g->plane[1].assign(size_t(g->w / 2) * (g->h / 2), 128);
    g->plane[2].assign(size_t(g->w / 2) * (g->h / 2), 128);
    g->stride[0] = g->w;
    g->stride[1] = g->stride[2] = g->w / 2;
    for (int l = 0; l < 2; ++l) {
      g->mv[l].assign(size_t(w4) * h4, Pic::Mv{0, 0});
      g->ref[l].assign(size_t(w4) * h4, -1);
      g->refid[l].assign(size_t(w4) * h4, -1);
    }
    g->id = 0;
    g->ref_state = 1;
  }
  // number of pictures that may wait for output
  if (s.poc_type == 2) {
    max_reorder = 0;
  } else if (s.num_reorder_frames >= 0) {
    max_reorder = s.num_reorder_frames;
  } else {
    static const struct {
      int level;
      int mbs;
    } kDpb[] = {{9, 396},    {10, 396},   {11, 900},   {12, 2376},  {13, 2376},  {20, 2376},  {21, 4752},
                {22, 8100},  {30, 8100},  {31, 18000}, {32, 20480}, {40, 32768}, {41, 32768}, {42, 34816},
                {50, 110400}, {51, 184320}, {52, 184320}};
    int mbs = 184320;
    for (auto& e : kDpb)
      if (e.level >= s.level_idc) {
        mbs = e.mbs;
        break;
      }
    int frames = std::clamp(mbs / (mbw * mbh), 1, 16);
    if (s.max_dec_frame_buffering >= 0) frames = std::max(s.max_dec_frame_buffering, 1);
    max_reorder = std::max(frames, s.max_num_ref_frames);
  }
}

bool Decoder::Impl::start_picture(const SliceHeader& s) {
  const Pps& p = pps_[s.pps_id];
  const Sps& sp = sps_[p.sps_id];
  // the active SPS lives in sps_[]; a re-sent identical SPS overwrites it with the same content
  activate_sps(sp);
  if (s.idr) {
    // all earlier pictures go out, every reference is dropped
    output_all();
    for (Pic* q : refs) q->ref_state = 0;
    refs.clear();
    prev_ref_frame_num = 0;
    prev_frame_num = 0;
    have_idr = true;
  } else if (!have_idr && refs.empty()) {
    // decoding starts in the middle of a sequence: nothing to predict from, P/B slices use the gray picture
    have_idr = true;
  }
  if (!s.idr && s.frame_num != prev_ref_frame_num && s.frame_num != (prev_ref_frame_num + 1) % (1 << sp.log2_max_frame_num)) {
    handle_frame_num_gap(s);
  }
  compute_poc(s);
  cur = alloc_pic();
  cur->frame_num = s.frame_num;
  cur->poc = cur_poc;
  cur->pts = cur_pts;
  first_sh = s;
  pic_open = true;
  slice_count = 0;
  mbs_decoded = 0;
  for (auto& m : mbi) m = MbInfo();
  slice_dbk.clear();
  return true;
}

void Decoder::Impl::handle_frame_num_gap(const SliceHeader& s) {
  // Missing frames ("non-existing"): the stream skipped frame_num values. They enter the reference list through the sliding window
  // so that the later reference indices still line up; their content is a copy of the newest reference (or gray).
  int max_fn = 1 << sps->log2_max_frame_num;
  int unused = (prev_ref_frame_num + 1) % max_fn;
  int guard = 0;
  while (unused != s.frame_num && guard++ < 64) {
    Pic* q = alloc_pic();
    q->non_existing = true;
    q->frame_num = unused;
    Pic* src = newest_ref();
    if (src) {
      for (int c = 0; c < 3; ++c) q->plane[c] = src->plane[c];
    } else {
      for (int c = 0; c < 3; ++c) std::fill(q->plane[c].begin(), q->plane[c].end(), 128);
    }
    for (int l = 0; l < 2; ++l) {
      std::fill(q->ref[l].begin(), q->ref[l].end(), -1);
      std::fill(q->refid[l].begin(), q->refid[l].end(), -1);
    }
    // POC of a missing frame: only meaningful for type 1/2 (derived from frame_num); keep decode order
    SliceHeader fake = s;
    fake.frame_num = unused;
    fake.nal_ref_idc = 1;
    fake.idr = false;
    compute_poc(fake);
    q->poc = cur_poc;
    // sliding window, then the frame becomes a short-term reference
    update_frame_num_wrap(unused);
    sliding_window();
    q->ref_state = 1;
    refs.push_back(q);
    prev_ref_frame_num = unused;
    prev_frame_num = unused;
    prev_frame_num_offset = cur_frame_num_offset;
    unused = (unused + 1) % max_fn;
  }
}

Pic* Decoder::Impl::newest_ref() {
  Pic* best = nullptr;
  for (Pic* q : refs)
    if (!best || q->id > best->id) best = q;
  return best;
}

void Decoder::Impl::compute_poc(const SliceHeader& s) {
  const Sps& sp = *sps;
  int max_fn = 1 << sp.log2_max_frame_num;
  int top = 0, bottom = 0;
  if (sp.poc_type == 0) {
    int pmsb, plsb;
    if (s.idr) {
      pmsb = plsb = 0;
    } else {
      pmsb = prev_poc_msb;
      plsb = prev_poc_lsb;
    }
    int max_lsb = 1 << sp.log2_max_poc_lsb;
    int msb;
    if (s.poc_lsb < plsb && plsb - s.poc_lsb >= max_lsb / 2) msb = pmsb + max_lsb;
    else if (s.poc_lsb > plsb && s.poc_lsb - plsb > max_lsb / 2) msb = pmsb - max_lsb;
    else msb = pmsb;
    top = msb + s.poc_lsb;
    bottom = top + s.delta_poc_bottom;
    if (s.nal_ref_idc != 0) {
      cur_poc_msb = msb;
      cur_poc_lsb = s.poc_lsb;
    }
  } else {
    int fno;
    if (s.idr) fno = 0;
    else if (prev_frame_num > s.frame_num) fno = prev_frame_num_offset + max_fn;
    else fno = prev_frame_num_offset;
    cur_frame_num_offset = fno;
    if (sp.poc_type == 1) {
      int abs_fn = sp.num_ref_frames_in_poc_cycle != 0 ? fno + s.frame_num : 0;
      if (s.nal_ref_idc == 0 && abs_fn > 0) --abs_fn;
      int expected = 0;
      if (abs_fn > 0) {
        int n = sp.num_ref_frames_in_poc_cycle;
        int cycle = (abs_fn - 1) / n, in_cycle = (abs_fn - 1) % n;
        int per_cycle = 0;
        for (int i = 0; i < n; ++i) per_cycle += sp.offset_for_ref_frame[i];
        expected = cycle * per_cycle;
        for (int i = 0; i <= in_cycle; ++i) expected += sp.offset_for_ref_frame[i];
      }
      if (s.nal_ref_idc == 0) expected += sp.offset_for_non_ref_pic;
      top = expected + s.delta_poc[0];
      bottom = top + sp.offset_for_top_to_bottom + s.delta_poc[1];
    } else {
      int t = s.idr ? 0 : (s.nal_ref_idc == 0 ? 2 * (fno + s.frame_num) - 1 : 2 * (fno + s.frame_num));
      top = bottom = t;
    }
  }
  cur_poc = std::min(top, bottom);
  cur_poc_top = top;
  cur_poc_bottom = bottom;
}

void Decoder::Impl::update_frame_num_wrap(int cur_frame_num) {
  int max_fn = 1 << sps->log2_max_frame_num;
  for (Pic* q : refs)
    if (q->ref_state == 1) q->frame_num_wrap = q->frame_num > cur_frame_num ? q->frame_num - max_fn : q->frame_num;
}

void Decoder::Impl::sliding_window() {
  int nshort = 0, nlong = 0;
  for (Pic* q : refs) (q->ref_state == 1 ? nshort : nlong) += 1;
  if (nshort + nlong >= std::max(sps->max_num_ref_frames, 1) && nshort > 0) {
    Pic* victim = nullptr;
    for (Pic* q : refs)
      if (q->ref_state == 1 && (!victim || q->frame_num_wrap < victim->frame_num_wrap)) victim = q;
    victim->ref_state = 0;
    refs.erase(std::find(refs.begin(), refs.end(), victim));
  }
}

void Decoder::Impl::mark_references(const SliceHeader& s) {
  prev_mmco5 = false;
  if (s.nal_ref_idc == 0) return;
  int max_fn = 1 << sps->log2_max_frame_num;
  (void)max_fn;
  bool cur_long = false;
  if (s.idr) {
    for (Pic* q : refs) q->ref_state = 0;
    refs.clear();
    if (s.long_term_reference_flag) {
      cur_long = true;
      cur->lt_idx = 0;
      max_lt_idx = 0;
    } else {
      max_lt_idx = -1;
    }
  } else {
    update_frame_num_wrap(s.frame_num);
    if (!s.adaptive_ref_pic_marking) {
      sliding_window();
    } else {
      auto find_short = [&](int pic_num) -> Pic* {
        for (Pic* q : refs)
          if (q->ref_state == 1 && q->frame_num_wrap == pic_num) return q;
        return nullptr;
      };
      auto drop = [&](Pic* q) {
        if (!q) return;
        q->ref_state = 0;
        refs.erase(std::find(refs.begin(), refs.end(), q));
      };
      auto free_lt_idx = [&](int idx, Pic* keep) {
        for (Pic* q : std::vector<Pic*>(refs))
          if (q->ref_state == 2 && q->lt_idx == idx && q != keep) drop(q);
      };
      for (int i = 0; i < s.mmco_n; ++i) {
        const Mmco& m = s.mmco[i];
        switch (m.op) {
          case 1:
            drop(find_short(s.frame_num - (m.a + 1)));
            break;
          case 2:
            for (Pic* q : std::vector<Pic*>(refs))
              if (q->ref_state == 2 && q->lt_idx == m.a) drop(q);
            break;
          case 3: {
            Pic* q = find_short(s.frame_num - (m.a + 1));
            if (q) {
              free_lt_idx(m.b, q);
              q->ref_state = 2;
              q->lt_idx = m.b;
            }
            break;
          }
          case 4:
            max_lt_idx = m.a - 1;
            for (Pic* q : std::vector<Pic*>(refs))
              if (q->ref_state == 2 && q->lt_idx > max_lt_idx) drop(q);
            break;
          case 5:
            for (Pic* q : refs) q->ref_state = 0;
            refs.clear();
            max_lt_idx = -1;
            prev_mmco5 = true;
            break;
          case 6:
            free_lt_idx(m.b, nullptr);
            cur_long = true;
            cur->lt_idx = m.b;
            break;
          default:
            break;
        }
      }
    }
  }
  if (cur_long) {
    cur->ref_state = 2;
  } else {
    cur->ref_state = 1;
    cur->frame_num_wrap = s.frame_num;
  }
  // a damaged stream may leave more references than allowed: keep the DPB bounded
  while (refs.size() >= 16) {
    Pic* victim = refs.front();
    victim->ref_state = 0;
    refs.erase(refs.begin());
  }
  refs.push_back(cur);
}

void Decoder::Impl::finish_picture() {
  if (!pic_open) return;
  pic_open = false;
  if (mbs_decoded < mbw * mbh) conceal_missing();
  deblock_picture();
  ++pictures;
  const SliceHeader& s = first_sh;
  mark_references(s);
  int tmp_frame_num = s.frame_num;
  if (prev_mmco5) {
    // memory_management_control_operation 5: the picture is treated as frame_num 0 with POC relative to itself
    output_all();
    int t = std::min(cur_poc_top, cur_poc_bottom);
    cur->poc = cur_poc - t;
    cur_poc_top -= t;
    cur->frame_num = 0;
    cur->frame_num_wrap = 0;
    tmp_frame_num = 0;
  }
  // state for the next picture
  if (s.nal_ref_idc != 0) {
    prev_ref_frame_num = tmp_frame_num;
    if (sps->poc_type == 0) {
      if (prev_mmco5) {
        prev_poc_msb = 0;
        prev_poc_lsb = cur_poc_top;  // TopFieldOrderCnt after the reset (frame)
      } else {
        prev_poc_msb = cur_poc_msb;
        prev_poc_lsb = cur_poc_lsb;
      }
    }
  }
  prev_frame_num = tmp_frame_num;
  prev_frame_num_offset = prev_mmco5 ? 0 : cur_frame_num_offset;
  out_q.push_back(cur);
  Pic* done = cur;
  (void)done;
  cur = nullptr;
  output_ready();
}

void Decoder::Impl::conceal_missing() {
  Pic* ref = newest_ref();
  // a pseudo slice without deblocking for the macroblocks that never arrived
  int idx = static_cast<int>(slice_dbk.size());
  slice_dbk.push_back(SliceDeblock{1, 0, 0, 0, 0});
  for (int a = 0; a < mbw * mbh; ++a) {
    MbInfo& m = mbi[a];
    if (m.slice >= 0) continue;
    note_error();
    int mx = a % mbw, my = a / mbw;
    for (int c = 0; c < 3; ++c) {
      int bs = c ? 8 : 16;
      int stride = cur->stride[c];
      u8* dst = cur->plane[c].data() + size_t(my) * bs * stride + size_t(mx) * bs;
      const u8* src = ref ? ref->plane[c].data() + size_t(my) * bs * stride + size_t(mx) * bs : nullptr;
      for (int y = 0; y < bs; ++y) {
        if (src) std::memcpy(dst + y * stride, src + y * stride, bs);
        else std::memset(dst + y * stride, 128, bs);
      }
    }
    m = MbInfo();
    m.slice = idx;
    m.kind = kMbSkip;
    for (int by = 0; by < 4; ++by)
      for (int bx = 0; bx < 4; ++bx) {
        size_t g = size_t(my * 4 + by) * w4 + mx * 4 + bx;
        for (int l = 0; l < 2; ++l) {
          cur->mv[l][g] = Pic::Mv{0, 0};
          cur->ref[l][g] = -1;
          cur->refid[l][g] = -1;
        }
        nnz[g] = 0;
      }
  }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Output
// ---------------------------------------------------------------------------------------------------------------------------------
void Decoder::Impl::emit(Pic* p) {
  const Sps& s = *sps;
  Frame f;
  f.w = s.mb_w * 16 - s.crop_l - s.crop_r;
  f.h = s.mb_h * 16 - s.crop_t - s.crop_b;
  f.pts = p->pts;
  int cw = (f.w + 1) / 2, ch = (f.h + 1) / 2;
  f.y.resize(size_t(f.w) * f.h);
  f.u.resize(size_t(cw) * ch);
  f.v.resize(size_t(cw) * ch);
  for (int y = 0; y < f.h; ++y) std::memcpy(&f.y[size_t(y) * f.w], &p->plane[0][size_t(y + s.crop_t) * p->stride[0] + s.crop_l], f.w);
  for (int y = 0; y < ch; ++y) {
    std::memcpy(&f.u[size_t(y) * cw], &p->plane[1][size_t(y + s.crop_t / 2) * p->stride[1] + s.crop_l / 2], cw);
    std::memcpy(&f.v[size_t(y) * cw], &p->plane[2][size_t(y + s.crop_t / 2) * p->stride[2] + s.crop_l / 2], cw);
  }
  ready.push_back(std::move(f));
}

void Decoder::Impl::output_ready() {
  while (static_cast<int>(out_q.size()) > max_reorder) {
    auto it = std::min_element(out_q.begin(), out_q.end(), [](Pic* a, Pic* b) { return a->poc < b->poc; });
    Pic* p = *it;
    out_q.erase(it);
    if (!p->non_existing) emit(p);
  }
}

void Decoder::Impl::output_all() {
  std::sort(out_q.begin(), out_q.end(), [](Pic* a, Pic* b) { return a->poc < b->poc; });
  for (Pic* p : out_q)
    if (!p->non_existing) emit(p);
  out_q.clear();
}

bool Decoder::Impl::next_frame(Frame& out) {
  if (ready.empty()) return false;
  out = std::move(ready.front());
  ready.pop_front();
  return true;
}

void Decoder::Impl::flush() {
  if (pic_open) finish_picture();
  output_all();
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Reference lists
// ---------------------------------------------------------------------------------------------------------------------------------
bool Decoder::Impl::build_ref_lists() {
  const SliceHeader& s = sh;
  int max_fn = 1 << sps->log2_max_frame_num;
  update_frame_num_wrap(s.frame_num);
  std::vector<Pic*> shorts, longs;
  for (Pic* q : refs) {
    if (q == cur) continue;
    (q->ref_state == 1 ? shorts : longs).push_back(q);
  }
  std::sort(longs.begin(), longs.end(), [](Pic* a, Pic* b) { return a->lt_idx < b->lt_idx; });
  std::vector<Pic*> init[2];
  if (s.type == 0) {
    std::sort(shorts.begin(), shorts.end(), [](Pic* a, Pic* b) { return a->frame_num_wrap > b->frame_num_wrap; });
    init[0] = shorts;
    init[0].insert(init[0].end(), longs.begin(), longs.end());
  } else {
    std::vector<Pic*> before, after;
    for (Pic* q : shorts) (q->poc < cur_poc ? before : after).push_back(q);
    std::sort(before.begin(), before.end(), [](Pic* a, Pic* b) { return a->poc > b->poc; });
    std::sort(after.begin(), after.end(), [](Pic* a, Pic* b) { return a->poc < b->poc; });
    init[0] = before;
    init[0].insert(init[0].end(), after.begin(), after.end());
    init[0].insert(init[0].end(), longs.begin(), longs.end());
    init[1] = after;
    init[1].insert(init[1].end(), before.begin(), before.end());
    init[1].insert(init[1].end(), longs.begin(), longs.end());
    if (init[1].size() > 1 && init[0] == init[1]) std::swap(init[1][0], init[1][1]);
  }
  int nl = s.type == 1 ? 2 : 1;
  for (int l = 0; l < nl; ++l) {
    int n = s.num_ref_idx[l];
    std::vector<Pic*> list = init[l];
    if (static_cast<int>(list.size()) > n) list.resize(n);
    list.resize(n, nullptr);
    // modification (8.2.4.3)
    int pred = s.frame_num;
    int idx = 0;
    for (int k = 0; k < s.reorder_n[l]; ++k) {
      const auto& m = s.reorder[l][k];
      Pic* target = nullptr;
      if (m.op < 2) {
        int diff = m.val + 1;
        int no_wrap;
        if (m.op == 0) {
          no_wrap = pred - diff;
          if (no_wrap < 0) no_wrap += max_fn;
        } else {
          no_wrap = pred + diff;
          if (no_wrap >= max_fn) no_wrap -= max_fn;
        }
        pred = no_wrap;
        int pic_num = no_wrap > s.frame_num ? no_wrap - max_fn : no_wrap;
        for (Pic* q : refs)
          if (q != cur && q->ref_state == 1 && q->frame_num_wrap == pic_num) target = q;
      } else {
        for (Pic* q : refs)
          if (q != cur && q->ref_state == 2 && q->lt_idx == m.val) target = q;
      }
      if (!target || idx >= n) {
        if (!target) note_error();
        continue;
      }
      list.insert(list.begin() + idx, target);
      ++idx;
      // remove the duplicate behind the inserted entry
      for (int j = idx; j < static_cast<int>(list.size()); ++j) {
        if (list[j] == target) {
          list.erase(list.begin() + j);
          break;
        }
      }
      list.resize(n);
    }
    Pic* fallback = nullptr;
    for (Pic* q : list)
      if (q) {
        fallback = q;
        break;
      }
    if (!fallback) fallback = !init[0].empty() ? init[0][0] : gray.get();
    for (int i = 0; i < n; ++i) {
      if (!list[i]) {
        list[i] = fallback;
        note_error();
      }
      rl[l][i] = list[i];
    }
    rl_n[l] = n;
  }
  return true;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Public wrapper
// ---------------------------------------------------------------------------------------------------------------------------------
Decoder::Decoder() : impl_(std::make_unique<Impl>()) {}
Decoder::~Decoder() = default;
void Decoder::reset() { impl_->reset(); }
int Decoder::decode(const u8* data, size_t size, s64 pts) { return impl_->decode(data, size, pts); }
bool Decoder::next_frame(Frame& out) { return impl_->next_frame(out); }
void Decoder::flush() { impl_->flush(); }
int Decoder::width() const { return impl_->sps ? impl_->sps->mb_w * 16 - impl_->sps->crop_l - impl_->sps->crop_r : 0; }
int Decoder::height() const { return impl_->sps ? impl_->sps->mb_h * 16 - impl_->sps->crop_t - impl_->sps->crop_b : 0; }
std::size_t Decoder::pictures_decoded() const { return impl_->pictures; }
std::size_t Decoder::errors() const { return impl_->errors; }

void yuv420_to_rgba(const Frame& f, u8* rgba, std::size_t stride) {
  int cw = (f.w + 1) / 2;
  auto clamp = [](int v) { return static_cast<u8>(v < 0 ? 0 : v > 255 ? 255 : v); };
  for (int y = 0; y < f.h; ++y) {
    const u8* yr = &f.y[size_t(y) * f.w];
    const u8* ur = &f.u[size_t(y >> 1) * cw];
    const u8* vr = &f.v[size_t(y >> 1) * cw];
    u8* o = rgba + size_t(y) * stride;
    for (int x = 0; x < f.w; ++x) {
      int c = 298 * (yr[x] - 16) + 128;
      int d = ur[x >> 1] - 128, e = vr[x >> 1] - 128;
      o[0] = clamp((c + 409 * e) >> 8);
      o[1] = clamp((c - 100 * d - 208 * e) >> 8);
      o[2] = clamp((c + 516 * d) >> 8);
      o[3] = 255;
      o += 4;
    }
  }
}

}  // namespace psprt::h264
