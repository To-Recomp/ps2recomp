// SPDX-License-Identifier: GPL-3.0-or-later
// Internal declarations of the ATRAC3plus decoder: bit reader, Huffman tables, channel-unit state, tables and
// the signal-processing stages. Shared by atrac3plus.cpp (bitstream syntax), atrac3plus_dsp.cpp (synthesis)
// and atrac3plus_tables.cpp (constants); unit tests include it to exercise the stages in isolation.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "psprt/types.hpp"

namespace psprt::at3p {

constexpr int kSubbands = 16;                                 // PQF bands
constexpr int kSubbandSamples = 128;                          // samples per band and frame
constexpr int kFrameSamples = kSubbands * kSubbandSamples;    // 2048 per channel
constexpr int kPqfFirLen = 12;
constexpr int kPowerCompOff = 15;

// ---- bit reader -----------------------------------------------------------------------------------------
// MSB-first reader over a byte span. Reading past the end yields zero bits and sets overrun().
class BitReader {
public:
    BitReader(const u8* data, size_t size) : data_(data), size_(size), pos_(0) {}

    // 0 <= n <= 32.
    u32 get(unsigned n) {
        if (n == 0) return 0;
        u32 v = static_cast<u32>(window() >> (64 - n));
        pos_ += n;
        return v;
    }
    u32 get1() { return get(1); }
    // Peek n (1..32) bits without consuming them.
    u32 peek(unsigned n) const { return static_cast<u32>(window() >> (64 - n)); }
    void skip(unsigned n) { pos_ += n; }
    size_t bit_pos() const { return pos_; }
    size_t bits_left() const { return pos_ >= size_ * 8 ? 0 : size_ * 8 - pos_; }
    bool overrun() const { return pos_ > size_ * 8; }

private:
    u64 window() const {
        size_t byte = pos_ >> 3;
        u64 w = 0;
        if (byte + 8 <= size_) {
            for (int i = 0; i < 8; ++i) w = (w << 8) | data_[byte + i];
        } else {
            for (int i = 0; i < 8; ++i) w = (w << 8) | (byte + i < size_ ? data_[byte + i] : 0u);
        }
        return w << (pos_ & 7);
    }

    const u8* data_;
    size_t size_;
    size_t pos_;
};

// ---- canonical Huffman code books ------------------------------------------------------------------------
// A code book is described by the number of codes of each length 1..12 and the symbols in code order. Codes
// are assigned canonically: shortest first, in symbol order, counting up from zero.
struct Vlc {
    struct Entry {
        u8 sym;
        u8 len;  // 0 = unassigned code
    };
    unsigned bits = 0;
    std::vector<Entry> table;

    // `counts` holds the 12 per-length counts; consumes sum(counts) symbols from `xlat`. Returns false when the
    // description is not a valid prefix code (more than 2^len codes at some length).
    bool build(const u8* counts, const u8* xlat);
    // Decodes one symbol; -1 on an unassigned code.
    int get(BitReader& br) const {
        const Entry& e = table[br.peek(bits)];
        if (!e.len) return -1;
        br.skip(e.len);
        return e.sym;
    }
    size_t num_codes = 0;
    // Number of table slots covered by codes (equals 1<<bits for a complete code).
    u64 covered = 0;
};

struct VlcSet {
    Vlc wl[4], ct[4], sf[8], gain[11], tone[7];
    Vlc spec_store[112];
    const Vlc* spec[112];  // some spectrum tables share a book
};
// Builds (once) and returns all code books of the codec.
const VlcSet& vlc_set();

// ---- channel-unit state ----------------------------------------------------------------------------------
struct GainInfo {
    int num_points;
    int lev_code[7];
    int loc_code[7];
};

struct WaveEnvelope {
    int has_start_point;
    int has_stop_point;
    int start_pos;
    int stop_pos;
};

struct WavesData {
    WaveEnvelope pend_env;
    WaveEnvelope curr_env;
    int num_wavs;
    int start_index;
};

struct WaveParam {
    int freq_index;
    int amp_sf;
    int amp_index;
    int phase_index;
};

struct ChanParams {
    int ch_num;
    int num_coded_vals;
    int fill_mode;
    int split_point;
    int table_type;
    int qu_wordlen[32];
    int qu_sf_idx[32];
    int qu_tab_idx[32];
    s16 spectrum[kFrameSamples];
    u8 power_levs[5];
    u8 wnd_shape_hist[2][kSubbands];
    GainInfo gain_data_hist[2][kSubbands];
    WavesData tones_info_hist[2][kSubbands];
    int num_gain_subbands;
    int hist_cur;  // index of the "current frame" slot; the other one holds the previous frame

    u8* wnd_shape() { return wnd_shape_hist[hist_cur]; }
    u8* wnd_shape_prev() { return wnd_shape_hist[hist_cur ^ 1]; }
    GainInfo* gain_data() { return gain_data_hist[hist_cur]; }
    GainInfo* gain_data_prev() { return gain_data_hist[hist_cur ^ 1]; }
    WavesData* tones_info() { return tones_info_hist[hist_cur]; }
    WavesData* tones_info_prev() { return tones_info_hist[hist_cur ^ 1]; }
};

struct WaveSynthParams {
    int tones_present;
    int amplitude_mode;
    int num_tone_bands;
    u8 tone_sharing[kSubbands];
    u8 tone_master[kSubbands];
    u8 invert_phase[kSubbands];
    int tones_index;
    WaveParam waves[48];
};

struct IpqfChannelCtx {
    float buf1[kPqfFirLen * 2][8];
    float buf2[kPqfFirLen * 2][8];
    int pos;
};

enum ChannelUnitType { kUnitMono = 0, kUnitStereo = 1, kUnitExtension = 2, kUnitTerminator = 3 };

struct ChanUnitCtx {
    int unit_type;
    int num_quant_units;
    int num_subbands;
    int used_quant_units;
    int num_coded_subbands;
    int mute_flag;
    int use_full_table;
    int noise_present;
    int noise_level_index;
    int noise_table_index;
    u8 swap_channels[kSubbands];
    u8 negate_coeffs[kSubbands];
    ChanParams channels[2];

    WaveSynthParams wave_synth_hist[2];
    int waves_cur;
    IpqfChannelCtx ipqf[2];
    float prev_buf[2][kFrameSamples];

    WaveSynthParams* waves_info() { return &wave_synth_hist[waves_cur]; }
    WaveSynthParams* waves_info_prev() { return &wave_synth_hist[waves_cur ^ 1]; }
};

void init_chan_unit(ChanUnitCtx& ctx);

// Parses one channel unit (after the 2-bit unit type). Returns false on an invalid bitstream.
bool decode_channel_unit(BitReader& gb, ChanUnitCtx& ctx, int num_channels);

// ---- synthesis stages (atrac3plus_dsp.cpp) --------------------------------------------------------------
// Dequantised spectrum of the unit incl. power compensation and channel swapping: out[ch][2048].
void decode_residual_spectrum(ChanUnitCtx& unit, float out[2][kFrameSamples], int num_channels);
// IMDCT + gain compensation + tones + IPQF of one unit; writes outp[ch][2048] and swaps the history slots.
void reconstruct_frame(ChanUnitCtx& unit, float samples[2][kFrameSamples], int num_channels,
                       float outp[2][kFrameSamples]);

// 256-sample windowed IMDCT of 128 coefficients of subband `sb` (in is modified in odd bands).
// wind_id bit1 = steep first half, bit0 = steep second half.
void imdct_subband(float* in, float* out, int wind_id, int sb);
// Plain scaled inverse MDCT: n coefficients -> 2n samples, out[i] = scale * sum_k in[k] cos(pi/n (i+.5+n/2)(k+.5)).
void imdct_full(const float* in, float* out, int n, float scale);
// Same transform computed directly in O(n^2); reference for the tests.
void imdct_full_naive(const float* in, float* out, int n, float scale);
// Synthesis through the 16-band polyphase quadrature filter bank; hist is the per-channel filter state.
void ipqf(IpqfChannelCtx& hist, const float* in, float* out);

extern const u16 qu_to_spec_pos[33];

// ---- tables (atrac3plus_tables.cpp) ---------------------------------------------------------------------
struct SpecCodeTab {
    u8 group_size;
    u8 num_coeffs;
    u8 bits;
    u8 is_signed;
};

extern const u8 atrac3p_wl_cbs[][12];
extern const u8 atrac3p_ct_cbs[][12];
extern const u8 atrac3p_wl_ct_xlats[];
extern const u8 atrac3p_sf_cbs[][12];
extern const u8 atrac3p_sf_xlats[];
extern const s8 atrac3p_wl_weights[6][32];
extern const s8 atrac3p_sf_weights[2][32];
extern const u8 atrac3p_qu_num_to_seg[32];
extern const u8 atrac3p_qu_to_subband[32];
extern const int atrac3p_subband_to_num_powgrps[16];
extern const s8 atrac3p_wl_shapes[8][16][9];
extern const s8 atrac3p_sf_shapes[64][9];
extern const u8 atrac3p_ct_restricted_to_full[2][7][4];
extern const s16 atrac3p_spectra_cbs[][12];
extern const u8 atrac3p_spectra_xlats[];
extern const SpecCodeTab atrac3p_spectra_tabs[112];
extern const u8 atrac3p_gain_cbs[][12];
extern const u8 atrac3p_gain_xlats[];
extern const u8 atrac3p_tone_cbs[][12];
extern const u8 atrac3p_tone_xlats[];
extern const float sf_tab[64];
extern const float mant_tab[8];
extern const float noise_tab[1024];
extern const float pwc_levs[16];
extern const float ipqf_coeffs1[kPqfFirLen][16];
extern const float ipqf_coeffs2[kPqfFirLen][16];

}  // namespace psprt::at3p
