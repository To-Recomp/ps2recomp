// SPDX-License-Identifier: GPL-3.0-or-later
// Internals of the H.264 decoder shared by its source files and its tests: bit reader, CABAC engine, constant tables, the pixel kernels
// (transforms, intra and inter prediction, deblocking) and the decoder core.
#pragma once

#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <memory>
#include <vector>

#include "psprt/h264.hpp"

namespace psprt::h264 {

// ---------------------------------------------------------------------------------------------------------------------------------
// Bit reader (RBSP, emulation prevention bytes already removed). Reads past the end return zeros and set the overrun state.
// ---------------------------------------------------------------------------------------------------------------------------------
class BitReader {
public:
  BitReader() = default;
  BitReader(const u8* d, size_t n) { init(d, n); }
  void init(const u8* d, size_t n);

  // The next n bits (1..32) without consuming them.
  u32 peek(int n) const;
  void skip(size_t n) { pos_ += n; }
  u32 read(int n);  // 0..32
  u32 read1() { return read(1); }
  u32 ue();    // ue(v); a code longer than 32 bits is an error and reads as 0
  s32 se();    // se(v)
  u32 te(u32 max);  // te(v) with the largest value `max`
  size_t pos() const { return pos_; }
  size_t size_bits() const { return size_; }
  bool overrun() const { return pos_ > size_ || bad_; }
  bool byte_aligned() const { return (pos_ & 7) == 0; }
  void align() { pos_ = (pos_ + 7) & ~size_t(7); }
  // more_rbsp_data(): true while bits before the rbsp_stop_one_bit remain.
  bool more_rbsp_data() const { return pos_ < stop_; }
  const u8* data() const { return d_; }

private:
  const u8* d_ = nullptr;
  size_t n_ = 0;     // bytes
  size_t size_ = 0;  // bits
  size_t pos_ = 0;
  size_t stop_ = 0;  // bit index of the rbsp_stop_one_bit
  bool bad_ = false;
};

// ---------------------------------------------------------------------------------------------------------------------------------
// CABAC arithmetic decoder (9.3.1.2, 9.3.3.2). A context is (pStateIdx << 1) | valMPS.
// ---------------------------------------------------------------------------------------------------------------------------------
extern const u8 kRangeLps[64][4];
extern const s8 kCabacInitI[1024][2];
extern const s8 (*const kCabacInitPB[3])[2];
extern const u8 kTransIdxLps[64];

class Cabac {
public:
  // Starts at byte `d` (the first byte of slice_data after cabac_alignment_one_bit) of an RBSP of `n` bytes.
  void init(const u8* d, size_t n);
  int decode(u8& ctx);
  int bypass();
  int terminate();
  // Byte index (from the start of the RBSP) of the first byte after the arithmetic code word; valid after terminate() returned 1.
  size_t byte_pos_after_terminate() const;
  // Restarts the engine at byte index `pos` of the same buffer (after I_PCM samples).
  void restart(size_t pos);
  bool overrun() const { return over_ > 4; }

private:
  void refill();
  const u8* base_ = nullptr;
  size_t n_ = 0;
  size_t p_ = 0;  // next byte to load
  u64 value_ = 0;  // codIOffset << k_ | the next k_ bits
  u32 range_ = 0;
  int k_ = 0;
  int over_ = 0;
};

// Initialises the 1024 context states for a slice (9.3.1.1). `idc` < 0 selects the I table.
void cabac_init_contexts(u8* ctx, int slice_qp, int idc);

// ---------------------------------------------------------------------------------------------------------------------------------
// CAVLC tables (generated, h264_tables.cpp) and decoding helpers.
// ---------------------------------------------------------------------------------------------------------------------------------
extern const u8 kCoeffTokenLen[4][68];
extern const u8 kCoeffTokenBits[4][68];
extern const u8 kChromaDcCoeffTokenLen[20];
extern const u8 kChromaDcCoeffTokenBits[20];
extern const u8 kTotalZerosLen[15][16];
extern const u8 kTotalZerosBits[15][16];
extern const u8 kChromaDcTotalZerosLen[3][4];
extern const u8 kChromaDcTotalZerosBits[3][4];
extern const u8 kRunBeforeLen[7][16];
extern const u8 kRunBeforeBits[7][16];

// Decodes one residual_block_cavlc into `coeffs` (levels at scan positions startIdx..endIdx, the rest zero), maxNumCoeff entries.
// nC: -1 chroma DC (4:2:0), otherwise the neighbour based value. Returns TotalCoeff, or -1 on a bitstream error.
int cavlc_residual_block(BitReader& br, int nC, int max_coeff, s16* coeffs);

// me(v) mapping of coded_block_pattern (4:2:0): codeNum -> cbp, intra and inter.
extern const u8 kCbpIntra[48];
extern const u8 kCbpInter[48];

// ---------------------------------------------------------------------------------------------------------------------------------
// Pixel kernels.
// ---------------------------------------------------------------------------------------------------------------------------------
extern const u8 kZigzag4x4[16];  // scan index -> raster position (y * 4 + x)
extern const u8 kQpChroma[52];

// Inverse 4x4 transform of the residual `c` (raster order, already scaled) added to dst with clipping; `c` is cleared.
void idct4x4_add(u8* dst, int stride, s16* c);
// Same for a block whose only non-zero coefficient is c[0].
void idct4x4_dc_add(u8* dst, int stride, s16* c);
// Luma DC of Intra16x16 (8.5.10): `c` is the 4x4 matrix (raster) of parsed levels; `ls00` is LevelScale4x4[qp % 6][0][0]; out[i] is the DC of
// the 4x4 block at raster position i (blkX + 4 * blkY).
void inv_luma_dc(const s32* c, int qp, int ls00, s16* out);
// Chroma DC 2x2 (8.5.11), out[i] for chroma blocks in raster order.
void inv_chroma_dc(const s32* c, int qpc, int ls00, s16* out);

// Intra prediction. The neighbours are read from the picture around dst (dst[-1 + y * stride], dst[-stride + x]). `left/top/topleft` say
// which of them may be used.
void intra4x4_pred(u8* dst, int stride, int mode, bool left, bool top, bool topright, bool topleft);
void intra16x16_pred(u8* dst, int stride, int mode, bool left, bool top, bool topleft);
void intra_chroma_pred(u8* dst, int stride, int mode, bool left, bool top, bool topleft);

// Motion compensation. `ref` is a plane of rw x rh samples; (x, y) the integer sample position of the block's top-left corner in the
// reference and (fx, fy) the fractional part (quarter samples for luma, eighth samples for chroma). Positions outside the plane clamp to
// the edge sample. The result (w x h, w <= 16) is written to dst.
void mc_luma(u8* dst, int dstride, const u8* ref, int rstride, int rw, int rh, int x, int y, int fx, int fy, int w, int h);
void mc_chroma(u8* dst, int dstride, const u8* ref, int rstride, int rw, int rh, int x, int y, int fx, int fy, int w, int h);

// Deblocking filter for one line of samples across an edge. p points at q0; `step` is the distance between samples across the edge
// (p[-step] = p0, p[step] = q1). Returns nothing; modifies in place. bS < 4 uses tc0.
void deblock_luma_line(u8* q0, int step, int alpha, int beta, int bs, int tc0);
void deblock_chroma_line(u8* q0, int step, int alpha, int beta, int bs, int tc0);
extern const u8 kAlpha[52];
extern const u8 kBeta[52];
extern const u8 kTc0[52][3];

// ---------------------------------------------------------------------------------------------------------------------------------
// Parameter sets and slice header.
// ---------------------------------------------------------------------------------------------------------------------------------
struct Sps {
  bool valid = false;
  int profile_idc = 0, constraint = 0, level_idc = 0, id = 0;
  int chroma_format_idc = 1;
  int bit_depth_luma = 8, bit_depth_chroma = 8;
  int log2_max_frame_num = 4;
  int poc_type = 0;
  int log2_max_poc_lsb = 4;
  bool delta_pic_order_always_zero = false;
  int offset_for_non_ref_pic = 0, offset_for_top_to_bottom = 0;
  int num_ref_frames_in_poc_cycle = 0;
  int offset_for_ref_frame[256] = {};
  int max_num_ref_frames = 0;
  bool gaps_allowed = false;
  int mb_w = 0, mb_h = 0;  // in frame macroblocks
  bool frame_mbs_only = true, mbaff = false, direct_8x8_inference = false;
  int crop_l = 0, crop_r = 0, crop_t = 0, crop_b = 0;  // in luma samples
  int num_reorder_frames = -1, max_dec_frame_buffering = -1;
  bool scaling_matrix_present = false;
  bool scaling_present[6] = {};
  bool scaling_use_list[6] = {};  // false: useDefaultScalingMatrixFlag
  u8 scaling_raw[6][16] = {};     // as transmitted (zig-zag order)
  bool unsupported = false;
};

struct Pps {
  bool valid = false;
  int id = 0, sps_id = 0;
  bool cabac = false;
  bool bottom_field_pic_order = false;
  int num_slice_groups = 1;
  int num_ref_idx_default[2] = {1, 1};
  bool weighted_pred = false;
  int weighted_bipred_idc = 0;
  int init_qp = 26, init_qs = 26;
  int chroma_qp_offset[2] = {0, 0};
  bool deblocking_control = false, constrained_intra = false, redundant_pic_cnt_present = false;
  bool transform_8x8 = false;
  bool scaling_matrix_present = false;
  bool scaling_present[6] = {};
  bool scaling_use_list[6] = {};
  u8 scaling_raw[6][16] = {};
  bool unsupported = false;
};

struct WeightEntry {
  s16 w[3] = {};  // Y, Cb, Cr
  s16 o[3] = {};
  bool luma_flag = false, chroma_flag = false;
};

struct Mmco {
  int op = 0, a = 0, b = 0;
};

struct SliceHeader {
  int nal_ref_idc = 0, nal_type = 0;
  bool idr = false;
  int first_mb = 0;
  int type = 2;  // 0 P, 1 B, 2 I (SP and SI are rejected)
  int pps_id = 0;
  int frame_num = 0;
  bool field_pic = false, bottom_field = false;
  int idr_pic_id = 0;
  int poc_lsb = 0;
  int delta_poc_bottom = 0;
  int delta_poc[2] = {0, 0};
  int redundant_pic_cnt = 0;
  bool direct_spatial = true;
  int num_ref_idx[2] = {0, 0};
  int reorder_n[2] = {0, 0};
  struct Reorder {
    int op, val;
  } reorder[2][34] = {};
  bool explicit_weights = false;
  int luma_log2_wd = 0, chroma_log2_wd = 0;
  WeightEntry weights[2][32];
  bool no_output_of_prior_pics = false, long_term_reference_flag = false, adaptive_ref_pic_marking = false;
  int mmco_n = 0;
  Mmco mmco[68] = {};
  int cabac_init_idc = 0;
  int qp = 26;
  int disable_deblock = 0;
  int alpha_off = 0, beta_off = 0;  // already multiplied by 2
  size_t data_bit_pos = 0;          // position of slice_data() in the RBSP
};

// A picture buffer with the motion data later pictures need for direct prediction.
struct Pic {
  int id = 0;        // unique per decoded picture
  int w = 0, h = 0;  // macroblock aligned luma size
  std::vector<u8> plane[3];
  int stride[3] = {};
  struct Mv {
    s16 x, y;
  };
  std::vector<Mv> mv[2];      // per 4x4 block
  std::vector<s8> ref[2];     // per 4x4 block: index into the list, -1 unused (-2 while undecided)
  std::vector<s32> refid[2];  // id of the picture the reference index pointed at, -1 unused
  int ref_state = 0;          // 0 unused, 1 short-term, 2 long-term
  int lt_idx = 0;
  int frame_num = 0, frame_num_wrap = 0;
  int poc = 0;
  bool non_existing = false;
  s64 pts = 0;
};

// Per macroblock state kept for the picture being decoded.
enum MbKind : u8 { kMbNone = 0, kMbI4x4, kMbI16x16, kMbIPCM, kMbInter, kMbSkip };

struct MbInfo {
  s32 slice = -1;  // slice number within the picture, -1 not decoded
  u8 kind = kMbNone;
  u8 cbp = 0;  // luma bits 0..3, chroma in bits 4..5
  s8 qp = 0;   // QPY (0 for I_PCM, as used by the deblocking filter)
  u8 chroma_mode = 0;
  u8 cbf_dc = 0;   // bit 0 luma DC (Intra16x16), 1 Cb DC, 2 Cr DC
  u8 direct = 0;   // bits 0..3: 8x8 blocks predicted in direct mode; bit 4: B_Skip or B_Direct_16x16
  bool intra() const { return kind >= kMbI4x4 && kind <= kMbIPCM; }
};

struct SliceDeblock {
  u8 disable = 0;
  s8 alpha = 0, beta = 0;
  s8 cb_off = 0, cr_off = 0;
};

struct Decoder::Impl {
  Impl();

  // ---- public operations
  int decode(const u8* data, size_t size, s64 pts);
  bool next_frame(Frame& out);
  void flush();
  void reset();

  // ---- parameter sets and stream state
  Sps sps_[32];
  Pps pps_[256];
  Sps asps;                  // copy of the active sequence parameter set
  const Sps* sps = nullptr;  // &asps once a sequence is active
  int mbw = 0, mbh = 0, w4 = 0, h4 = 0;
  size_t pictures = 0, errors = 0;
  int errors_this_call = 0;
  std::vector<u8> rbsp;

  std::vector<std::unique_ptr<Pic>> pool;
  std::vector<Pic*> refs;   // reference pictures (short and long term), not including the picture being decoded
  std::vector<Pic*> out_q;  // waiting for output
  std::deque<Frame> ready;
  Pic* cur = nullptr;
  int next_pic_id = 1;
  std::unique_ptr<Pic> gray;  // stand-in for missing references
  s64 cur_pts = 0;

  // POC / frame_num state
  int prev_poc_msb = 0, prev_poc_lsb = 0, prev_frame_num_offset = 0, prev_frame_num = 0, prev_ref_frame_num = 0;
  int cur_poc_msb = 0, cur_poc_lsb = 0, cur_frame_num_offset = 0;
  int cur_poc = 0, cur_poc_top = 0, cur_poc_bottom = 0;
  int max_lt_idx = -1;
  bool prev_mmco5 = false;
  bool have_idr = false;
  int max_reorder = 0;

  // ---- the picture being decoded
  SliceHeader first_sh;  // header of the first slice of the picture (new-picture detection)
  bool pic_open = false;
  int slice_count = 0;
  int mbs_decoded = 0;
  std::vector<MbInfo> mbi;
  std::vector<SliceDeblock> slice_dbk;
  std::vector<u8> nnz;       // luma total_coeff per 4x4 block, w4 x h4
  std::vector<u8> nnz_c[2];  // chroma, (w4/2) x (h4/2)
  std::vector<s8> ipred;     // intra 4x4 prediction modes
  std::vector<u8> mvd[2];    // |mvd| per 4x4 block, 2 components, clipped to 255

  // ---- the slice being decoded
  SliceHeader sh;
  const Pps* pps = nullptr;
  Pic* rl[2][33] = {};  // reference lists
  int rl_n[2] = {};
  s32 dq[6][52][16];  // scaling for residual levels: [list][qp][raster] = LevelScale4x4 << (qp / 6)
  const u8* slice_data_bytes = nullptr;
  size_t slice_data_size = 0;
  bool use_cabac = false;
  int slice_num = 0;
  int qp = 0;  // QPY of the current macroblock
  int last_dqp = 0;
  BitReader br;
  Cabac cabac;
  size_t cabac_base = 0;
  u8 cctx[1024];
  s8 implicit_w1[32][32];  // implicit bi-prediction weight of list 1 (list 0 gets 64 - w)
  bool wp_explicit = false, wp_implicit = false;

  // ---- per macroblock scratch
  int mb_x = 0, mb_y = 0, mb_addr = 0;
  MbInfo* cmb = nullptr;
  bool avail_a = false, avail_b = false, avail_c = false, avail_d = false;  // neighbour macroblocks in the same slice
  bool ia_a = false, ia_b = false, ia_c = false, ia_d = false;              // usable for intra prediction
  alignas(16) s16 coef[16][16];  // luma blocks (raster block index), dequantised, raster coefficient order
  alignas(16) s16 coef_c[2][4][16];
  s16 dc_luma[16];
  s16 dc_chroma[2][4];
  u8 blk_has[16], blk_has_c[2][4];
  int mb_ref[2][4];  // reference index of each 8x8 block while parsing
  u8 mb_direct = 0;
  bool bslice = false;
  int cur_i16_pred = 0;
  s8 dref[2][16];        // direct prediction result per 4x4 block of the macroblock
  Pic::Mv dmv[2][16];

  // ---- h264.cpp
  bool parse_sps(BitReader& r);
  bool parse_pps(BitReader& r);
  bool parse_slice_header(BitReader& r, int nal_type, int nal_ref_idc, SliceHeader& s);
  void handle_nal(const u8* rbsp, size_t n, int nal_type, int nal_ref_idc);
  void handle_slice(BitReader& r, const u8* d, size_t n, SliceHeader& s);
  void activate_sps(const Sps& s);
  bool start_picture(const SliceHeader& s);
  void finish_picture();
  void conceal_missing();
  Pic* alloc_pic();
  Pic* newest_ref();
  void compute_poc(const SliceHeader& s);
  bool build_ref_lists();
  void mark_references(const SliceHeader& s);
  void sliding_window();
  void update_frame_num_wrap(int cur_frame_num);
  void handle_frame_num_gap(const SliceHeader& s);
  void output_ready();
  void output_all();
  void emit(Pic* p);
  void note_error() {
    ++errors;
    ++errors_this_call;
  }

  // ---- h264_mb.cpp
  bool decode_slice_data();
  void setup_dequant();
  void setup_implicit_weights();
  void begin_mb(int addr);
  bool macroblock(bool skip);
  struct MbType;
  bool read_mb_type(MbType& t);
  int read_ref_idx(int list, int bx, int by);
  void read_mvd(int list, int bx, int by, int bw, int bh, int& dx, int& dy);
  int read_sub_mb_type();
  int read_cbp(bool intra);
  bool read_qp_delta(int& dq);
  int read_chroma_mode();
  bool read_intra4x4_modes();
  int read_residual_block(int cat, int comp, int bx, int by, int max_coeff, s16* lv);
  bool read_residual(int cbp, bool i16);
  void recon_intra();
  void recon_chroma_residual();
  void recon_luma_residual_inter();
  void set_intra_motion();
  void write_direct(int b8, int list);
  int neighbour_ref(int list, int bx, int by, Pic::Mv& mv);
  void pred_mv(int list, int bx, int by, int bw, int ref, int dir, int part, int& mx, int& my);
  void pred_mv_skip(int& mx, int& my);
  void set_motion(int list, int bx, int by, int bw, int bh, int ref, int mx, int my);
  void direct_motion(int mask8x8);
  bool mb_inter(const MbType& t);
  void predict_inter();
  void mc_block(int bx, int by, int bw, int bh);
  void skip_mb();

  // ---- h264_deblock.cpp
  void deblock_picture();
};

}  // namespace psprt::h264
