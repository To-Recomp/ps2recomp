// SPDX-License-Identifier: GPL-3.0-or-later
// ATRAC3plus bitstream syntax: code books, channel-unit parsing (word lengths, scale factors, code tables,
// spectra, gain control, tonal components) and the frame-level decoder object.
#include "psprt/atrac3plus.hpp"

#include <cstdlib>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>

#include "atrac3plus_internal.hpp"

namespace psprt::at3p {

// ---- code books -----------------------------------------------------------------------------------------

bool Vlc::build(const u8* counts, const u8* xlat) {
    u8 lens[256];
    size_t n = 0;
    for (unsigned len = 1; len <= 12; ++len) {
        for (unsigned i = counts[len - 1]; i > 0; --i) {
            if (n >= 256) return false;
            lens[n++] = static_cast<u8>(len);
        }
    }
    if (n == 0) return false;
    bits = lens[n - 1];
    table.assign(size_t(1) << bits, Entry{0, 0});
    num_codes = n;
    covered = 0;
    u64 code = 0;  // left aligned in 32 bits
    for (size_t i = 0; i < n; ++i) {
        unsigned len = lens[i];
        if (code & ((u64(1) << (32 - len)) - 1)) return false;
        if (code >= (u64(1) << 32)) return false;
        size_t first = static_cast<size_t>(code >> (32 - bits));
        size_t cnt = size_t(1) << (bits - len);
        if (first + cnt > table.size()) return false;
        for (size_t k = 0; k < cnt; ++k) table[first + k] = Entry{xlat[i], static_cast<u8>(len)};
        covered += cnt;
        code += u64(1) << (32 - len);
    }
    return true;
}

namespace {

size_t cb_count(const u8* cb) {
    size_t n = 0;
    for (int i = 0; i < 12; ++i) n += cb[i];
    return n;
}

struct VlcSetBuilder {
    VlcSet set;
    bool ok = true;

    VlcSetBuilder() {
        const u8* xl = atrac3p_wl_ct_xlats;
        for (int i = 0; i < 4; ++i) {
            ok &= set.wl[i].build(atrac3p_wl_cbs[i], xl);
            xl += cb_count(atrac3p_wl_cbs[i]);
            ok &= set.ct[i].build(atrac3p_ct_cbs[i], xl);
            xl += cb_count(atrac3p_ct_cbs[i]);
        }
        xl = atrac3p_sf_xlats;
        for (int i = 0; i < 8; ++i) {
            ok &= set.sf[i].build(atrac3p_sf_cbs[i], xl);
            xl += cb_count(atrac3p_sf_cbs[i]);
        }
        xl = atrac3p_spectra_xlats;
        for (int i = 0; i < 112; ++i) {
            if (atrac3p_spectra_cbs[i][0] >= 0) {
                u8 counts[12];
                for (int k = 0; k < 12; ++k) counts[k] = static_cast<u8>(atrac3p_spectra_cbs[i][k]);
                ok &= set.spec_store[i].build(counts, xl);
                xl += cb_count(counts);
                set.spec[i] = &set.spec_store[i];
            } else {
                set.spec[i] = set.spec[-atrac3p_spectra_cbs[i][0]];
            }
        }
        xl = atrac3p_gain_xlats;
        for (int i = 0; i < 11; ++i) {
            ok &= set.gain[i].build(atrac3p_gain_cbs[i], xl);
            xl += cb_count(atrac3p_gain_cbs[i]);
        }
        xl = atrac3p_tone_xlats;
        for (int i = 0; i < 7; ++i) {
            ok &= set.tone[i].build(atrac3p_tone_cbs[i], xl);
            xl += cb_count(atrac3p_tone_cbs[i]);
        }
    }
};

}  // namespace

const VlcSet& vlc_set() {
    static const VlcSetBuilder b;
    return b.set;
}

// ---- helpers --------------------------------------------------------------------------------------------

namespace {

inline int sign_extend(int v, int bits) { return (v << (32 - bits)) >> (32 - bits); }
inline int log2i(unsigned v) { return v ? 31 - static_cast<int>(clz_nonzero(v)) : 0; }
inline u32 get_bitsz(BitReader& gb, unsigned n) { return n ? gb.get(n) : 0; }

// Parser for one channel unit. Errors set bad_ (invalid code / out-of-range field); decoding of the unit then
// stops at the next checkpoint.
class UnitParser {
public:
    UnitParser(BitReader& gb, ChanUnitCtx& ctx, int num_channels)
        : gb_(gb), ctx_(ctx), nch_(num_channels), v_(vlc_set()) {}

    bool run();

private:
    int vlc(const Vlc& t) {
        int s = t.get(gb_);
        if (s < 0) {
            bad_ = true;
            return 0;
        }
        return s;
    }

    bool num_coded_units(ChanParams& chan);
    bool add_wordlen_weights(ChanParams& chan, int wtab_idx);
    bool subtract_sf_weights(ChanParams& chan, int wtab_idx);
    void unpack_vq_shape(int start_val, const s8* shape_vec, int* dst, int num_values);
    bool decode_channel_wordlen(int ch_num);
    bool decode_channel_sf_idx(int ch_num);
    bool decode_quant_wordlen();
    bool decode_scale_factors();
    int get_num_ct_values();
    bool decode_channel_code_tab(int ch_num);
    bool decode_code_table_indexes();
    void decode_qu_spectra(const SpecCodeTab& tab, const Vlc& vt, s16* out, int num_specs, int limit);
    void decode_spectrum();
    int get_subband_flags(u8* out, int num_flags);
    void decode_window_shape();
    bool decode_gainc_npoints(int ch_num, int coded_subbands);
    void gainc_level_mode1m(GainInfo& dst);
    bool decode_gainc_levels(int ch_num, int coded_subbands);
    void gainc_loc_mode0(GainInfo& dst, int pos);
    void gainc_loc_mode1(GainInfo& dst);
    bool decode_gainc_loc_codes(int ch_num, int coded_subbands);
    bool decode_gainc_data();
    void decode_tones_envelope(int ch_num, const int* band_has_tones);
    bool decode_band_numwavs(int ch_num, const int* band_has_tones);
    void decode_tones_frequency(int ch_num, const int* band_has_tones);
    void decode_tones_amplitude(int ch_num, const int* band_has_tones);
    void decode_tones_phase(int ch_num, const int* band_has_tones);
    bool decode_tones_info();

    BitReader& gb_;
    ChanUnitCtx& ctx_;
    int nch_;
    const VlcSet& v_;
    bool bad_ = false;
};

bool UnitParser::num_coded_units(ChanParams& chan) {
    chan.fill_mode = static_cast<int>(gb_.get(2));
    if (!chan.fill_mode) {
        chan.num_coded_vals = ctx_.num_quant_units;
    } else {
        chan.num_coded_vals = static_cast<int>(gb_.get(5));
        if (chan.num_coded_vals > ctx_.num_quant_units) return false;
        if (chan.fill_mode == 3) chan.split_point = static_cast<int>(gb_.get(2)) + (chan.ch_num << 1) + 1;
    }
    return true;
}

bool UnitParser::add_wordlen_weights(ChanParams& chan, int wtab_idx) {
    const s8* weights = atrac3p_wl_weights[chan.ch_num * 3 + wtab_idx - 1];
    for (int i = 0; i < ctx_.num_quant_units; ++i) {
        chan.qu_wordlen[i] += weights[i];
        if (chan.qu_wordlen[i] < 0 || chan.qu_wordlen[i] > 7) return false;
    }
    return true;
}

bool UnitParser::subtract_sf_weights(ChanParams& chan, int wtab_idx) {
    const s8* weights = atrac3p_sf_weights[wtab_idx - 1];
    for (int i = 0; i < ctx_.used_quant_units; ++i) {
        chan.qu_sf_idx[i] -= weights[i];
        if (chan.qu_sf_idx[i] < 0 || chan.qu_sf_idx[i] > 63) return false;
    }
    return true;
}

void UnitParser::unpack_vq_shape(int start_val, const s8* shape_vec, int* dst, int num_values) {
    if (num_values) {
        dst[0] = dst[1] = dst[2] = start_val;
        for (int i = 3; i < num_values; ++i) dst[i] = start_val - shape_vec[atrac3p_qu_num_to_seg[i] - 1];
    }
}

bool UnitParser::decode_channel_wordlen(int ch_num) {
    int weight_idx = 0;
    ChanParams& chan = ctx_.channels[ch_num];
    ChanParams& ref = ctx_.channels[0];
    int* wl = chan.qu_wordlen;

    chan.fill_mode = 0;

    switch (gb_.get(2)) {
    case 0:
        for (int i = 0; i < ctx_.num_quant_units; ++i) wl[i] = static_cast<int>(gb_.get(3));
        break;
    case 1:
        if (ch_num) {
            if (!num_coded_units(chan)) return false;
            if (chan.num_coded_vals) {
                const Vlc& t = v_.wl[gb_.get(2)];
                for (int i = 0; i < chan.num_coded_vals; ++i) {
                    int delta = vlc(t);
                    wl[i] = (ref.qu_wordlen[i] + delta) & 7;
                }
            }
        } else {
            weight_idx = static_cast<int>(gb_.get(2));
            if (!num_coded_units(chan)) return false;
            if (chan.num_coded_vals) {
                int pos = static_cast<int>(gb_.get(5));
                if (pos > chan.num_coded_vals) return false;
                int delta_bits = static_cast<int>(gb_.get(2));
                int min_val = static_cast<int>(gb_.get(3));
                for (int i = 0; i < pos; ++i) wl[i] = static_cast<int>(gb_.get(3));
                for (int i = pos; i < chan.num_coded_vals; ++i)
                    wl[i] = (min_val + static_cast<int>(get_bitsz(gb_, delta_bits))) & 7;
            }
        }
        break;
    case 2:
        if (!num_coded_units(chan)) return false;
        if (ch_num && chan.num_coded_vals) {
            const Vlc& t = v_.wl[gb_.get(2)];
            int delta = vlc(t);
            wl[0] = (ref.qu_wordlen[0] + delta) & 7;
            for (int i = 1; i < chan.num_coded_vals; ++i) {
                int diff = ref.qu_wordlen[i] - ref.qu_wordlen[i - 1];
                delta = vlc(t);
                wl[i] = (wl[i - 1] + diff + delta) & 7;
            }
        } else if (chan.num_coded_vals) {
            int flag = static_cast<int>(gb_.get(1));
            const Vlc& t = v_.wl[gb_.get(1)];
            int start_val = static_cast<int>(gb_.get(3));
            unpack_vq_shape(start_val, atrac3p_wl_shapes[start_val][gb_.get(4)], wl, chan.num_coded_vals);
            if (!flag) {
                for (int i = 0; i < chan.num_coded_vals; ++i) wl[i] = (wl[i] + vlc(t)) & 7;
            } else {
                int i;
                for (i = 0; i < (chan.num_coded_vals & -2); i += 2) {
                    if (!gb_.get1()) {
                        wl[i] = (wl[i] + vlc(t)) & 7;
                        wl[i + 1] = (wl[i + 1] + vlc(t)) & 7;
                    }
                }
                if (chan.num_coded_vals & 1) wl[i] = (wl[i] + vlc(t)) & 7;
            }
        }
        break;
    case 3:
        weight_idx = static_cast<int>(gb_.get(2));
        if (!num_coded_units(chan)) return false;
        if (chan.num_coded_vals) {
            const Vlc& t = v_.wl[gb_.get(2)];
            wl[0] = static_cast<int>(gb_.get(3));
            for (int i = 1; i < chan.num_coded_vals; ++i) {
                int delta = vlc(t);
                wl[i] = (wl[i - 1] + delta) & 7;
            }
        }
        break;
    }

    if (chan.fill_mode == 2) {
        for (int i = chan.num_coded_vals; i < ctx_.num_quant_units; ++i) wl[i] = ch_num ? static_cast<int>(gb_.get1()) : 1;
    } else if (chan.fill_mode == 3) {
        int pos = ch_num ? chan.num_coded_vals + chan.split_point : ctx_.num_quant_units - chan.split_point;
        if (pos > 32) pos = 32;
        for (int i = chan.num_coded_vals; i < pos; ++i) wl[i] = 1;
    }

    if (weight_idx) return add_wordlen_weights(chan, weight_idx);
    return true;
}

bool UnitParser::decode_channel_sf_idx(int ch_num) {
    int weight_idx = 0;
    ChanParams& chan = ctx_.channels[ch_num];
    ChanParams& ref = ctx_.channels[0];
    int* sf = chan.qu_sf_idx;
    const int used = ctx_.used_quant_units;

    switch (gb_.get(2)) {
    case 0:
        for (int i = 0; i < used; ++i) sf[i] = static_cast<int>(gb_.get(6));
        break;
    case 1:
        if (ch_num) {
            const Vlc& t = v_.sf[gb_.get(2)];
            for (int i = 0; i < used; ++i) {
                int delta = vlc(t);
                sf[i] = (ref.qu_sf_idx[i] + delta) & 0x3F;
            }
        } else {
            weight_idx = static_cast<int>(gb_.get(2));
            if (weight_idx == 3) {
                int start_val = static_cast<int>(gb_.get(6));
                unpack_vq_shape(start_val, atrac3p_sf_shapes[gb_.get(6)], sf, used);
                int num_long_vals = static_cast<int>(gb_.get(5));
                int delta_bits = static_cast<int>(gb_.get(2));
                int min_val = static_cast<int>(gb_.get(4)) - 7;
                for (int i = 0; i < num_long_vals; ++i) sf[i] = (sf[i] + static_cast<int>(gb_.get(4)) - 7) & 0x3F;
                for (int i = num_long_vals; i < used; ++i)
                    sf[i] = (sf[i] + min_val + static_cast<int>(get_bitsz(gb_, delta_bits))) & 0x3F;
            } else {
                int num_long_vals = static_cast<int>(gb_.get(5));
                int delta_bits = static_cast<int>(gb_.get(3));
                int min_val = static_cast<int>(gb_.get(6));
                if (num_long_vals > used || delta_bits == 7) return false;
                for (int i = 0; i < num_long_vals; ++i) sf[i] = static_cast<int>(gb_.get(6));
                for (int i = num_long_vals; i < used; ++i)
                    sf[i] = (min_val + static_cast<int>(get_bitsz(gb_, delta_bits))) & 0x3F;
            }
        }
        break;
    case 2:
        if (ch_num) {
            const Vlc& t = v_.sf[gb_.get(2)];
            int delta = vlc(t);
            sf[0] = (ref.qu_sf_idx[0] + delta) & 0x3F;
            for (int i = 1; i < used; ++i) {
                int diff = ref.qu_sf_idx[i] - ref.qu_sf_idx[i - 1];
                delta = vlc(t);
                sf[i] = (sf[i - 1] + diff + delta) & 0x3F;
            }
        } else {
            const Vlc& t = v_.sf[gb_.get(2) + 4];
            int start_val = static_cast<int>(gb_.get(6));
            unpack_vq_shape(start_val, atrac3p_sf_shapes[gb_.get(6)], sf, used);
            for (int i = 0; i < used; ++i) {
                int delta = vlc(t);
                sf[i] = (sf[i] + sign_extend(delta, 4)) & 0x3F;
            }
        }
        break;
    case 3:
        if (ch_num) {
            for (int i = 0; i < used; ++i) sf[i] = ref.qu_sf_idx[i];
        } else {
            weight_idx = static_cast<int>(gb_.get(2));
            unsigned vlc_sel = gb_.get(2);
            const Vlc* t = &v_.sf[vlc_sel];
            if (weight_idx == 3) {
                t = &v_.sf[vlc_sel + 4];
                int start_val = static_cast<int>(gb_.get(6));
                unpack_vq_shape(start_val, atrac3p_sf_shapes[gb_.get(6)], sf, used);
                int diff = (static_cast<int>(gb_.get(4)) + 56) & 0x3F;
                sf[0] = (sf[0] + diff) & 0x3F;
                for (int i = 1; i < used; ++i) {
                    int delta = vlc(*t);
                    diff = (diff + sign_extend(delta, 4)) & 0x3F;
                    sf[i] = (diff + sf[i]) & 0x3F;
                }
            } else {
                sf[0] = static_cast<int>(gb_.get(6));
                for (int i = 1; i < used; ++i) {
                    int delta = vlc(*t);
                    sf[i] = (sf[i - 1] + delta) & 0x3F;
                }
            }
        }
        break;
    }

    if (weight_idx && weight_idx < 3) return subtract_sf_weights(chan, weight_idx);
    return true;
}

bool UnitParser::decode_quant_wordlen() {
    for (int ch = 0; ch < nch_; ++ch) {
        std::memset(ctx_.channels[ch].qu_wordlen, 0, sizeof(ctx_.channels[ch].qu_wordlen));
        if (!decode_channel_wordlen(ch)) return false;
        if (bad_) return false;
        // Shape-coded lengths that were not refined can lie outside 0..7 in corrupt streams.
        for (int i = 0; i < ctx_.num_quant_units; ++i)
            if (ctx_.channels[ch].qu_wordlen[i] < 0 || ctx_.channels[ch].qu_wordlen[i] > 7) return false;
    }
    int i;
    for (i = ctx_.num_quant_units - 1; i >= 0; --i)
        if (ctx_.channels[0].qu_wordlen[i] || (nch_ == 2 && ctx_.channels[1].qu_wordlen[i])) break;
    ctx_.used_quant_units = i + 1;
    return true;
}

bool UnitParser::decode_scale_factors() {
    if (!ctx_.used_quant_units) return true;
    for (int ch = 0; ch < nch_; ++ch) {
        std::memset(ctx_.channels[ch].qu_sf_idx, 0, sizeof(ctx_.channels[ch].qu_sf_idx));
        if (!decode_channel_sf_idx(ch)) return false;
        if (bad_) return false;
    }
    return true;
}

int UnitParser::get_num_ct_values() {
    if (gb_.get1()) {
        int n = static_cast<int>(gb_.get(5));
        if (n > ctx_.used_quant_units) return -1;
        return n;
    }
    return ctx_.used_quant_units;
}

bool UnitParser::decode_channel_code_tab(int ch_num) {
    const int mask = ctx_.use_full_table ? 7 : 3;
    ChanParams& chan = ctx_.channels[ch_num];
    ChanParams& ref = ctx_.channels[0];
    int* ti = chan.qu_tab_idx;

    chan.table_type = static_cast<int>(gb_.get1());

    // Shared walk over the units; `coded(i)` yields the table index of a unit with a non-zero word length.
    auto walk = [&](auto&& coded) -> bool {
        int num_vals = get_num_ct_values();
        if (num_vals < 0) return false;
        for (int i = 0; i < num_vals; ++i) {
            if (chan.qu_wordlen[i]) {
                ti[i] = coded(i);
            } else if (ch_num && ref.qu_wordlen[i]) {
                ti[i] = static_cast<int>(gb_.get1());  // clone-master flag
            }
        }
        return !bad_;
    };

    switch (gb_.get(2)) {
    case 0: {
        unsigned num_bits = static_cast<unsigned>(ctx_.use_full_table) + 2;
        return walk([&](int) { return static_cast<int>(gb_.get(num_bits)); });
    }
    case 1: {
        const Vlc& t = ctx_.use_full_table ? v_.ct[1] : v_.ct[0];
        return walk([&](int) { return vlc(t); });
    }
    case 2: {
        const Vlc& t = ctx_.use_full_table ? v_.ct[1] : v_.ct[0];
        const Vlc& dt = ctx_.use_full_table ? v_.ct[2] : v_.ct[0];
        int pred = 0;
        return walk([&](int i) {
            int r = (!i) ? vlc(t) : (pred + vlc(dt)) & mask;
            pred = r;
            return r;
        });
    }
    case 3:
        if (ch_num) {
            const Vlc& t = ctx_.use_full_table ? v_.ct[3] : v_.ct[0];
            return walk([&](int i) { return (ref.qu_tab_idx[i] + vlc(t)) & mask; });
        }
        break;
    }
    return true;
}

bool UnitParser::decode_code_table_indexes() {
    if (!ctx_.used_quant_units) return true;
    ctx_.use_full_table = static_cast<int>(gb_.get1());
    for (int ch = 0; ch < nch_; ++ch) {
        std::memset(ctx_.channels[ch].qu_tab_idx, 0, sizeof(ctx_.channels[ch].qu_tab_idx));
        if (!decode_channel_code_tab(ch)) return false;
    }
    return true;
}

void UnitParser::decode_qu_spectra(const SpecCodeTab& tab, const Vlc& vt, s16* out, int num_specs, int limit) {
    const int group_size = tab.group_size;
    const int num_coeffs = tab.num_coeffs;
    const unsigned bits = tab.bits;
    const bool is_signed = tab.is_signed;

    for (int pos = 0; pos < num_specs;) {
        if (group_size == 1 || gb_.get1()) {
            for (int j = 0; j < group_size; ++j) {
                unsigned val = static_cast<unsigned>(vlc(vt));
                for (int i = 0; i < num_coeffs; ++i) {
                    int cf = static_cast<int>(val & ((1u << bits) - 1));
                    if (is_signed)
                        cf = sign_extend(cf, static_cast<int>(bits));
                    else if (cf && gb_.get1())
                        cf = -cf;
                    if (pos < limit) out[pos] = static_cast<s16>(cf);
                    ++pos;
                    val >>= bits;
                }
            }
        } else {
            pos += group_size * num_coeffs;
        }
    }
}

void UnitParser::decode_spectrum() {
    for (int ch = 0; ch < nch_; ++ch) {
        ChanParams& chan = ctx_.channels[ch];
        std::memset(chan.spectrum, 0, sizeof(chan.spectrum));
        std::memset(chan.power_levs, kPowerCompOff, sizeof(chan.power_levs));

        for (int qu = 0; qu < ctx_.used_quant_units; ++qu) {
            int num_specs = qu_to_spec_pos[qu + 1] - qu_to_spec_pos[qu];
            int wordlen = chan.qu_wordlen[qu];
            int codetab = chan.qu_tab_idx[qu];
            if (wordlen) {
                if (!ctx_.use_full_table) codetab = atrac3p_ct_restricted_to_full[chan.table_type][wordlen - 1][codetab];
                int tab_index = (chan.table_type * 8 + codetab) * 7 + wordlen - 1;
                decode_qu_spectra(atrac3p_spectra_tabs[tab_index], *v_.spec[tab_index],
                                  &chan.spectrum[qu_to_spec_pos[qu]], num_specs, kFrameSamples - qu_to_spec_pos[qu]);
            } else if (ch && ctx_.channels[0].qu_wordlen[qu] && !codetab) {
                std::memcpy(&chan.spectrum[qu_to_spec_pos[qu]], &ctx_.channels[0].spectrum[qu_to_spec_pos[qu]],
                            num_specs * sizeof(s16));
                chan.qu_wordlen[qu] = ctx_.channels[0].qu_wordlen[qu];
            }
        }

        // Power compensation levels exist only above the two lowest quant units.
        if (ctx_.used_quant_units > 2) {
            int n = atrac3p_subband_to_num_powgrps[ctx_.num_coded_subbands - 1];
            for (int i = 0; i < n; ++i) chan.power_levs[i] = static_cast<u8>(gb_.get(4));
        }
    }
}

int UnitParser::get_subband_flags(u8* out, int num_flags) {
    std::memset(out, 0, num_flags);
    int result = static_cast<int>(gb_.get1());
    if (result) {
        if (gb_.get1()) {
            for (int i = 0; i < num_flags; ++i) out[i] = static_cast<u8>(gb_.get1());
        } else {
            std::memset(out, 1, num_flags);
        }
    }
    return result;
}

void UnitParser::decode_window_shape() {
    for (int ch = 0; ch < nch_; ++ch) get_subband_flags(ctx_.channels[ch].wnd_shape(), ctx_.num_subbands);
}

bool UnitParser::decode_gainc_npoints(int ch_num, int coded_subbands) {
    ChanParams& chan = ctx_.channels[ch_num];
    ChanParams& ref = ctx_.channels[0];
    GainInfo* g = chan.gain_data();
    const GainInfo* rg = ref.gain_data();

    switch (gb_.get(2)) {
    case 0:
        for (int i = 0; i < coded_subbands; ++i) g[i].num_points = static_cast<int>(gb_.get(3));
        break;
    case 1:
        for (int i = 0; i < coded_subbands; ++i) g[i].num_points = vlc(v_.gain[0]);
        break;
    case 2:
        if (ch_num) {
            for (int i = 0; i < coded_subbands; ++i) {
                int delta = vlc(v_.gain[1]);
                g[i].num_points = (rg[i].num_points + delta) & 7;
            }
        } else {
            g[0].num_points = vlc(v_.gain[0]);
            for (int i = 1; i < coded_subbands; ++i) {
                int delta = vlc(v_.gain[1]);
                g[i].num_points = (g[i - 1].num_points + delta) & 7;
            }
        }
        break;
    case 3:
        if (ch_num) {
            for (int i = 0; i < coded_subbands; ++i) g[i].num_points = rg[i].num_points;
        } else {
            int delta_bits = static_cast<int>(gb_.get(2));
            int min_val = static_cast<int>(gb_.get(3));
            for (int i = 0; i < coded_subbands; ++i) {
                g[i].num_points = min_val + static_cast<int>(get_bitsz(gb_, delta_bits));
                if (g[i].num_points > 7) return false;
            }
        }
        break;
    }
    // The point counts index fixed 7-entry arrays.
    for (int i = 0; i < coded_subbands; ++i)
        if (g[i].num_points < 0 || g[i].num_points > 7) return false;
    return !bad_;
}

static void gainc_level_mode3s(GainInfo& dst, const GainInfo& ref) {
    for (int i = 0; i < dst.num_points; ++i) dst.lev_code[i] = (i >= ref.num_points) ? 7 : ref.lev_code[i];
}

void UnitParser::gainc_level_mode1m(GainInfo& dst) {
    if (dst.num_points > 0) dst.lev_code[0] = vlc(v_.gain[2]);
    for (int i = 1; i < dst.num_points; ++i) {
        int delta = vlc(v_.gain[3]);
        dst.lev_code[i] = (dst.lev_code[i - 1] + delta) & 0xF;
    }
}

bool UnitParser::decode_gainc_levels(int ch_num, int coded_subbands) {
    ChanParams& chan = ctx_.channels[ch_num];
    ChanParams& ref = ctx_.channels[0];
    GainInfo* g = chan.gain_data();
    GainInfo* rg = ref.gain_data();

    switch (gb_.get(2)) {
    case 0:
        for (int sb = 0; sb < coded_subbands; ++sb)
            for (int i = 0; i < g[sb].num_points; ++i) g[sb].lev_code[i] = static_cast<int>(gb_.get(4));
        break;
    case 1:
        if (ch_num) {
            for (int sb = 0; sb < coded_subbands; ++sb)
                for (int i = 0; i < g[sb].num_points; ++i) {
                    int delta = vlc(v_.gain[5]);
                    int pred = (i >= rg[sb].num_points) ? 7 : rg[sb].lev_code[i];
                    g[sb].lev_code[i] = (pred + delta) & 0xF;
                }
        } else {
            for (int sb = 0; sb < coded_subbands; ++sb) gainc_level_mode1m(g[sb]);
        }
        break;
    case 2:
        if (ch_num) {
            for (int sb = 0; sb < coded_subbands; ++sb)
                if (g[sb].num_points > 0) {
                    if (gb_.get1())
                        gainc_level_mode1m(g[sb]);
                    else
                        gainc_level_mode3s(g[sb], rg[sb]);
                }
        } else {
            if (g[0].num_points > 0) gainc_level_mode1m(g[0]);
            for (int sb = 1; sb < coded_subbands; ++sb)
                for (int i = 0; i < g[sb].num_points; ++i) {
                    int delta = vlc(v_.gain[4]);
                    int pred = (i >= g[sb - 1].num_points) ? 7 : g[sb - 1].lev_code[i];
                    g[sb].lev_code[i] = (pred + delta) & 0xF;
                }
        }
        break;
    case 3:
        if (ch_num) {
            for (int sb = 0; sb < coded_subbands; ++sb) gainc_level_mode3s(g[sb], rg[sb]);
        } else {
            int delta_bits = static_cast<int>(gb_.get(2));
            int min_val = static_cast<int>(gb_.get(4));
            for (int sb = 0; sb < coded_subbands; ++sb)
                for (int i = 0; i < g[sb].num_points; ++i) {
                    g[sb].lev_code[i] = min_val + static_cast<int>(get_bitsz(gb_, delta_bits));
                    if (g[sb].lev_code[i] > 15) return false;
                }
        }
        break;
    }
    return !bad_;
}

void UnitParser::gainc_loc_mode0(GainInfo& dst, int pos) {
    if (!pos || dst.loc_code[pos - 1] < 15) {
        dst.loc_code[pos] = static_cast<int>(gb_.get(5));
    } else if (dst.loc_code[pos - 1] >= 30) {
        dst.loc_code[pos] = 31;
    } else {
        int delta_bits = log2i(30 - dst.loc_code[pos - 1]) + 1;
        dst.loc_code[pos] = dst.loc_code[pos - 1] + static_cast<int>(gb_.get(delta_bits)) + 1;
    }
}

void UnitParser::gainc_loc_mode1(GainInfo& dst) {
    if (dst.num_points > 0) {
        dst.loc_code[0] = static_cast<int>(gb_.get(5));
        for (int i = 1; i < dst.num_points; ++i) {
            const Vlc& t = (dst.lev_code[i] <= dst.lev_code[i - 1]) ? v_.gain[7] : v_.gain[9];
            dst.loc_code[i] = dst.loc_code[i - 1] + vlc(t);
        }
    }
}

bool UnitParser::decode_gainc_loc_codes(int ch_num, int coded_subbands) {
    ChanParams& chan = ctx_.channels[ch_num];
    ChanParams& ref = ctx_.channels[0];
    GainInfo* g = chan.gain_data();
    GainInfo* rg = ref.gain_data();

    switch (gb_.get(2)) {
    case 0:
        for (int sb = 0; sb < coded_subbands; ++sb)
            for (int i = 0; i < g[sb].num_points; ++i) gainc_loc_mode0(g[sb], i);
        break;
    case 1:
        if (ch_num) {
            for (int sb = 0; sb < coded_subbands; ++sb) {
                if (g[sb].num_points <= 0) continue;
                GainInfo* dst = &g[sb];
                GainInfo* r = &rg[sb];
                int delta = vlc(v_.gain[10]);
                int pred = r->num_points > 0 ? r->loc_code[0] : 0;
                dst->loc_code[0] = (pred + delta) & 0x1F;
                for (int i = 1; i < dst->num_points; ++i) {
                    bool more_than_ref = i >= r->num_points;
                    if (dst->lev_code[i] > dst->lev_code[i - 1]) {
                        if (more_than_ref) {
                            delta = vlc(v_.gain[9]);
                            dst->loc_code[i] = dst->loc_code[i - 1] + delta;
                        } else if (gb_.get1()) {
                            gainc_loc_mode0(*dst, i);
                        } else {
                            dst->loc_code[i] = r->loc_code[i];
                        }
                    } else {
                        delta = vlc(more_than_ref ? v_.gain[7] : v_.gain[10]);
                        if (more_than_ref)
                            dst->loc_code[i] = dst->loc_code[i - 1] + delta;
                        else
                            dst->loc_code[i] = (r->loc_code[i] + delta) & 0x1F;
                    }
                }
            }
        } else {
            for (int sb = 0; sb < coded_subbands; ++sb) gainc_loc_mode1(g[sb]);
        }
        break;
    case 2:
        if (ch_num) {
            for (int sb = 0; sb < coded_subbands; ++sb) {
                if (g[sb].num_points <= 0) continue;
                GainInfo* dst = &g[sb];
                GainInfo* r = &rg[sb];
                if (dst->num_points > r->num_points || gb_.get1())
                    gainc_loc_mode1(*dst);
                else
                    for (int i = 0; i < dst->num_points; ++i) dst->loc_code[i] = r->loc_code[i];
            }
        } else {
            for (int i = 0; i < g[0].num_points; ++i) gainc_loc_mode0(g[0], i);
            for (int sb = 1; sb < coded_subbands; ++sb) {
                if (g[sb].num_points <= 0) continue;
                GainInfo* dst = &g[sb];
                GainInfo* prv = &g[sb - 1];
                int delta = vlc(v_.gain[6]);
                int pred = prv->num_points > 0 ? prv->loc_code[0] : 0;
                dst->loc_code[0] = (pred + delta) & 0x1F;
                for (int i = 1; i < dst->num_points; ++i) {
                    int more_than_ref = i >= prv->num_points;
                    const Vlc& t = v_.gain[(dst->lev_code[i] > dst->lev_code[i - 1]) * 2 + more_than_ref + 6];
                    delta = vlc(t);
                    if (more_than_ref)
                        dst->loc_code[i] = dst->loc_code[i - 1] + delta;
                    else
                        dst->loc_code[i] = (prv->loc_code[i] + delta) & 0x1F;
                }
            }
        }
        break;
    case 3:
        if (ch_num) {
            for (int sb = 0; sb < coded_subbands; ++sb)
                for (int i = 0; i < g[sb].num_points; ++i) {
                    if (i >= rg[sb].num_points)
                        gainc_loc_mode0(g[sb], i);
                    else
                        g[sb].loc_code[i] = rg[sb].loc_code[i];
                }
        } else {
            int delta_bits = static_cast<int>(gb_.get(2)) + 1;
            int min_val = static_cast<int>(gb_.get(5));
            for (int sb = 0; sb < coded_subbands; ++sb)
                for (int i = 0; i < g[sb].num_points; ++i)
                    g[sb].loc_code[i] = min_val + i + static_cast<int>(gb_.get(delta_bits));
        }
        break;
    }

    if (bad_) return false;
    for (int sb = 0; sb < coded_subbands; ++sb)
        for (int i = 0; i < g[sb].num_points; ++i)
            if (g[sb].loc_code[i] < 0 || g[sb].loc_code[i] > 31 || (i && g[sb].loc_code[i] <= g[sb].loc_code[i - 1]))
                return false;
    return true;
}

bool UnitParser::decode_gainc_data() {
    for (int ch = 0; ch < nch_; ++ch) {
        ChanParams& chan = ctx_.channels[ch];
        std::memset(chan.gain_data(), 0, sizeof(GainInfo) * kSubbands);

        if (gb_.get1()) {
            int coded_subbands = static_cast<int>(gb_.get(4)) + 1;
            if (gb_.get1())
                chan.num_gain_subbands = static_cast<int>(gb_.get(4)) + 1;
            else
                chan.num_gain_subbands = coded_subbands;

            if (!decode_gainc_npoints(ch, coded_subbands) || !decode_gainc_levels(ch, coded_subbands) ||
                !decode_gainc_loc_codes(ch, coded_subbands))
                return false;

            if (coded_subbands > 0)
                for (int sb = coded_subbands; sb < chan.num_gain_subbands; ++sb)
                    chan.gain_data()[sb] = chan.gain_data()[sb - 1];
        } else {
            chan.num_gain_subbands = 0;
        }
    }
    return true;
}

void UnitParser::decode_tones_envelope(int ch_num, const int* band_has_tones) {
    WavesData* dst = ctx_.channels[ch_num].tones_info();
    WavesData* ref = ctx_.channels[0].tones_info();
    WaveSynthParams* wi = ctx_.waves_info();

    if (!ch_num || !gb_.get1()) {
        for (int sb = 0; sb < wi->num_tone_bands; ++sb) {
            if (!band_has_tones[sb]) continue;
            dst[sb].pend_env.has_start_point = static_cast<int>(gb_.get1());
            dst[sb].pend_env.start_pos = dst[sb].pend_env.has_start_point ? static_cast<int>(gb_.get(5)) : -1;
            dst[sb].pend_env.has_stop_point = static_cast<int>(gb_.get1());
            dst[sb].pend_env.stop_pos = dst[sb].pend_env.has_stop_point ? static_cast<int>(gb_.get(5)) : 32;
        }
    } else {
        for (int sb = 0; sb < wi->num_tone_bands; ++sb) {
            if (!band_has_tones[sb]) continue;
            dst[sb].pend_env = ref[sb].pend_env;
        }
    }
}

bool UnitParser::decode_band_numwavs(int ch_num, const int* band_has_tones) {
    WavesData* dst = ctx_.channels[ch_num].tones_info();
    WavesData* ref = ctx_.channels[0].tones_info();
    WaveSynthParams* wi = ctx_.waves_info();

    unsigned mode = gb_.get(ch_num + 1);
    switch (mode) {
    case 0:
        for (int sb = 0; sb < wi->num_tone_bands; ++sb)
            if (band_has_tones[sb]) dst[sb].num_wavs = static_cast<int>(gb_.get(4));
        break;
    case 1:
        for (int sb = 0; sb < wi->num_tone_bands; ++sb)
            if (band_has_tones[sb]) dst[sb].num_wavs = vlc(v_.tone[1]);
        break;
    case 2:
        for (int sb = 0; sb < wi->num_tone_bands; ++sb)
            if (band_has_tones[sb]) {
                int delta = sign_extend(vlc(v_.tone[2]), 3);
                dst[sb].num_wavs = (ref[sb].num_wavs + delta) & 0xF;
            }
        break;
    case 3:
        for (int sb = 0; sb < wi->num_tone_bands; ++sb)
            if (band_has_tones[sb]) dst[sb].num_wavs = ref[sb].num_wavs;
        break;
    }

    for (int sb = 0; sb < wi->num_tone_bands; ++sb)
        if (band_has_tones[sb]) {
            if (wi->tones_index + dst[sb].num_wavs > 48) return false;
            dst[sb].start_index = wi->tones_index;
            wi->tones_index += dst[sb].num_wavs;
        }
    return !bad_;
}

void UnitParser::decode_tones_frequency(int ch_num, const int* band_has_tones) {
    WavesData* dst = ctx_.channels[ch_num].tones_info();
    WavesData* ref = ctx_.channels[0].tones_info();
    WaveSynthParams* wi = ctx_.waves_info();

    if (!ch_num || !gb_.get1()) {
        for (int sb = 0; sb < wi->num_tone_bands; ++sb) {
            if (!band_has_tones[sb] || !dst[sb].num_wavs) continue;
            WaveParam* iwav = &wi->waves[dst[sb].start_index];
            int direction = (dst[sb].num_wavs > 1) ? static_cast<int>(gb_.get1()) : 0;
            if (direction) {
                iwav[dst[sb].num_wavs - 1].freq_index = static_cast<int>(gb_.get(10));
                for (int i = dst[sb].num_wavs - 2; i >= 0; --i) {
                    int nbits = log2i(iwav[i + 1].freq_index) + 1;
                    iwav[i].freq_index = static_cast<int>(gb_.get(nbits));
                }
            } else {
                for (int i = 0; i < dst[sb].num_wavs; ++i) {
                    if (!i || iwav[i - 1].freq_index < 512) {
                        iwav[i].freq_index = static_cast<int>(gb_.get(10));
                    } else {
                        int nbits = log2i(1023 - iwav[i - 1].freq_index) + 1;
                        iwav[i].freq_index = static_cast<int>(gb_.get(nbits)) + 1024 - (1 << nbits);
                    }
                }
            }
        }
    } else {
        for (int sb = 0; sb < wi->num_tone_bands; ++sb) {
            if (!band_has_tones[sb] || !dst[sb].num_wavs) continue;
            WaveParam* iwav = &wi->waves[ref[sb].start_index];
            WaveParam* owav = &wi->waves[dst[sb].start_index];
            for (int i = 0; i < dst[sb].num_wavs; ++i) {
                int delta = sign_extend(vlc(v_.tone[6]), 8);
                int pred = (i < ref[sb].num_wavs) ? iwav[i].freq_index
                                                  : (ref[sb].num_wavs ? iwav[ref[sb].num_wavs - 1].freq_index : 0);
                owav[i].freq_index = (pred + delta) & 0x3FF;
            }
        }
    }
}

void UnitParser::decode_tones_amplitude(int ch_num, const int* band_has_tones) {
    int refwaves[48] = {0};
    WavesData* dst = ctx_.channels[ch_num].tones_info();
    WavesData* ref = ctx_.channels[0].tones_info();
    WaveSynthParams* wi = ctx_.waves_info();

    if (ch_num) {
        for (int sb = 0; sb < wi->num_tone_bands; ++sb) {
            if (!band_has_tones[sb] || !dst[sb].num_wavs) continue;
            WaveParam* wsrc = &wi->waves[dst[sb].start_index];
            WaveParam* wref = &wi->waves[ref[sb].start_index];
            for (int j = 0; j < dst[sb].num_wavs; ++j) {
                int fi = 0, maxdiff = 1024;
                for (int i = 0; i < ref[sb].num_wavs; ++i) {
                    int diff = std::abs(wsrc[j].freq_index - wref[i].freq_index);
                    if (diff < maxdiff) {
                        maxdiff = diff;
                        fi = i;
                    }
                }
                if (maxdiff < 8)
                    refwaves[dst[sb].start_index + j] = fi + ref[sb].start_index;
                else if (j < ref[sb].num_wavs)
                    refwaves[dst[sb].start_index + j] = j + ref[sb].start_index;
                else
                    refwaves[dst[sb].start_index + j] = -1;
            }
        }
    }

    auto clamp_sf = [](int x) { return std::min(x, 63); };
    unsigned mode = gb_.get(ch_num + 1);
    switch (mode) {
    case 0:
        for (int sb = 0; sb < wi->num_tone_bands; ++sb) {
            if (!band_has_tones[sb] || !dst[sb].num_wavs) continue;
            if (wi->amplitude_mode)
                for (int i = 0; i < dst[sb].num_wavs; ++i) wi->waves[dst[sb].start_index + i].amp_sf = static_cast<int>(gb_.get(6));
            else
                wi->waves[dst[sb].start_index].amp_sf = static_cast<int>(gb_.get(6));
        }
        break;
    case 1:
        for (int sb = 0; sb < wi->num_tone_bands; ++sb) {
            if (!band_has_tones[sb] || !dst[sb].num_wavs) continue;
            if (wi->amplitude_mode)
                for (int i = 0; i < dst[sb].num_wavs; ++i)
                    wi->waves[dst[sb].start_index + i].amp_sf = clamp_sf(vlc(v_.tone[3]) + 20);
            else
                wi->waves[dst[sb].start_index].amp_sf = clamp_sf(vlc(v_.tone[4]) + 24);
        }
        break;
    case 2:
        for (int sb = 0; sb < wi->num_tone_bands; ++sb) {
            if (!band_has_tones[sb] || !dst[sb].num_wavs) continue;
            for (int i = 0; i < dst[sb].num_wavs; ++i) {
                int delta = sign_extend(vlc(v_.tone[5]), 5);
                int pred = refwaves[dst[sb].start_index + i] >= 0 ? wi->waves[refwaves[dst[sb].start_index + i]].amp_sf : 34;
                wi->waves[dst[sb].start_index + i].amp_sf = (pred + delta) & 0x3F;
            }
        }
        break;
    case 3:
        for (int sb = 0; sb < wi->num_tone_bands; ++sb) {
            if (!band_has_tones[sb]) continue;
            for (int i = 0; i < dst[sb].num_wavs; ++i)
                wi->waves[dst[sb].start_index + i].amp_sf =
                    refwaves[dst[sb].start_index + i] >= 0 ? wi->waves[refwaves[dst[sb].start_index + i]].amp_sf : 32;
        }
        break;
    }
}

void UnitParser::decode_tones_phase(int ch_num, const int* band_has_tones) {
    WavesData* dst = ctx_.channels[ch_num].tones_info();
    WaveSynthParams* wi = ctx_.waves_info();
    for (int sb = 0; sb < wi->num_tone_bands; ++sb) {
        if (!band_has_tones[sb]) continue;
        WaveParam* wp = &wi->waves[dst[sb].start_index];
        for (int i = 0; i < dst[sb].num_wavs; ++i) wp[i].phase_index = static_cast<int>(gb_.get(5));
    }
}

bool UnitParser::decode_tones_info() {
    int band_has_tones[16];
    WaveSynthParams* wi = ctx_.waves_info();

    for (int ch = 0; ch < nch_; ++ch) std::memset(ctx_.channels[ch].tones_info(), 0, sizeof(WavesData) * kSubbands);

    wi->tones_present = static_cast<int>(gb_.get1());
    if (!wi->tones_present) return true;

    std::memset(wi->waves, 0, sizeof(wi->waves));

    wi->amplitude_mode = static_cast<int>(gb_.get1());
    if (!wi->amplitude_mode) return false;  // GHA amplitude mode 0 is not used by any known encoder

    wi->num_tone_bands = vlc(v_.tone[0]) + 1;
    if (bad_ || wi->num_tone_bands > kSubbands) return false;

    if (nch_ == 2) {
        get_subband_flags(wi->tone_sharing, wi->num_tone_bands);
        get_subband_flags(wi->tone_master, wi->num_tone_bands);
        get_subband_flags(wi->invert_phase, wi->num_tone_bands);
    }

    wi->tones_index = 0;

    for (int ch = 0; ch < nch_; ++ch) {
        for (int i = 0; i < wi->num_tone_bands; ++i) band_has_tones[i] = !ch ? 1 : !wi->tone_sharing[i];

        decode_tones_envelope(ch, band_has_tones);
        if (!decode_band_numwavs(ch, band_has_tones)) return false;
        decode_tones_frequency(ch, band_has_tones);
        decode_tones_amplitude(ch, band_has_tones);
        decode_tones_phase(ch, band_has_tones);
        if (bad_) return false;
    }

    if (nch_ == 2) {
        for (int i = 0; i < wi->num_tone_bands; ++i) {
            if (wi->tone_sharing[i]) ctx_.channels[1].tones_info()[i] = ctx_.channels[0].tones_info()[i];
            if (wi->tone_master[i]) std::swap(ctx_.channels[0].tones_info()[i], ctx_.channels[1].tones_info()[i]);
        }
    }
    return true;
}

bool UnitParser::run() {
    ctx_.num_quant_units = static_cast<int>(gb_.get(5)) + 1;
    if (ctx_.num_quant_units > 28 && ctx_.num_quant_units < 32) return false;

    ctx_.mute_flag = static_cast<int>(gb_.get1());

    if (!decode_quant_wordlen()) return false;

    ctx_.num_subbands = atrac3p_qu_to_subband[ctx_.num_quant_units - 1] + 1;
    ctx_.num_coded_subbands = ctx_.used_quant_units ? atrac3p_qu_to_subband[ctx_.used_quant_units - 1] + 1 : 0;

    if (!decode_scale_factors()) return false;
    if (!decode_code_table_indexes()) return false;

    decode_spectrum();
    if (bad_) return false;

    if (nch_ == 2) {
        get_subband_flags(ctx_.swap_channels, ctx_.num_coded_subbands);
        get_subband_flags(ctx_.negate_coeffs, ctx_.num_coded_subbands);
    }

    decode_window_shape();

    if (!decode_gainc_data()) return false;
    if (!decode_tones_info()) return false;

    ctx_.noise_present = static_cast<int>(gb_.get1());
    if (ctx_.noise_present) {
        ctx_.noise_level_index = static_cast<int>(gb_.get(4));
        ctx_.noise_table_index = static_cast<int>(gb_.get(4));
    }
    return !bad_ && !gb_.overrun();
}

}  // namespace

void init_chan_unit(ChanUnitCtx& ctx) {
    std::memset(&ctx, 0, sizeof(ctx));
    for (int ch = 0; ch < 2; ++ch) ctx.channels[ch].ch_num = ch;
}

bool decode_channel_unit(BitReader& gb, ChanUnitCtx& ctx, int num_channels) {
    UnitParser p(gb, ctx, num_channels);
    return p.run();
}

}  // namespace psprt::at3p

// ---- decoder object -------------------------------------------------------------------------------------

namespace psprt {

struct Atrac3plusDecoder::Impl {
    unsigned channels = 0;
    unsigned block_align = 0;
    int num_blocks = 0;
    u8 block_types[5] = {};
    const u8* channel_map = nullptr;
    std::vector<at3p::ChanUnitCtx> units;
    alignas(32) float samples[2][at3p::kFrameSamples];
    alignas(32) float outp[2][at3p::kFrameSamples];
    float pcm[8][at3p::kFrameSamples];  // planar output in output channel order
};

namespace {
const u8 kChannelMap[8][8] = {
    {0}, {0, 1}, {0, 1, 2}, {0, 1, 2, 3}, {0}, {0, 1, 2, 4, 5, 3}, {0, 1, 2, 4, 5, 6, 3}, {0, 1, 2, 4, 5, 6, 7, 3},
};
}

Atrac3plusDecoder::Atrac3plusDecoder() = default;
Atrac3plusDecoder::~Atrac3plusDecoder() = default;

bool Atrac3plusDecoder::init(unsigned channels, unsigned block_align) {
    auto impl = std::make_unique<Impl>();
    if (!block_align) return false;
    struct Cfg {
        int blocks;
        u8 types[5];
    };
    static const Cfg cfgs[9] = {
        {0, {}},
        {1, {at3p::kUnitMono}},
        {1, {at3p::kUnitStereo}},
        {2, {at3p::kUnitStereo, at3p::kUnitMono}},
        {3, {at3p::kUnitStereo, at3p::kUnitMono, at3p::kUnitMono}},
        {0, {}},
        {4, {at3p::kUnitStereo, at3p::kUnitMono, at3p::kUnitStereo, at3p::kUnitMono}},
        {5, {at3p::kUnitStereo, at3p::kUnitMono, at3p::kUnitStereo, at3p::kUnitMono, at3p::kUnitMono}},
        {5, {at3p::kUnitStereo, at3p::kUnitMono, at3p::kUnitStereo, at3p::kUnitStereo, at3p::kUnitMono}},
    };
    if (channels < 1 || channels > 8 || !cfgs[channels].blocks) return false;
    if (!at3p::vlc_set().wl[0].bits) return false;
    impl->channels = channels;
    impl->block_align = block_align;
    impl->num_blocks = cfgs[channels].blocks;
    std::memcpy(impl->block_types, cfgs[channels].types, 5);
    impl->channel_map = kChannelMap[channels - 1];
    impl->units.resize(impl->num_blocks);
    for (auto& u : impl->units) at3p::init_chan_unit(u);
    impl_ = std::move(impl);
    return true;
}

void Atrac3plusDecoder::reset() {
    if (!impl_) return;
    for (auto& u : impl_->units) at3p::init_chan_unit(u);
}

unsigned Atrac3plusDecoder::channels() const { return impl_ ? impl_->channels : 0; }

int Atrac3plusDecoder::decode_frame_f32(const u8* frame, size_t len, float* const* planes) {
    if (!impl_) return kErrNotInitialised;
    Impl& m = *impl_;
    if (len > m.block_align) len = m.block_align;
    at3p::BitReader gb(frame, len);

    if (gb.get1()) return kErrBitstream;  // start bit must be 0

    int ch_block = 0, out_ch = 0;
    while (gb.bits_left() >= 2) {
        unsigned id = gb.get(2);
        if (id == at3p::kUnitTerminator) break;
        if (id == at3p::kUnitExtension) return kErrBitstream;
        if (ch_block >= m.num_blocks || m.block_types[ch_block] != id) return kErrBitstream;

        at3p::ChanUnitCtx& u = m.units[ch_block];
        u.unit_type = static_cast<int>(id);
        int nch = static_cast<int>(id) + 1;
        if (!at3p::decode_channel_unit(gb, u, nch)) return kErrBitstream;
        at3p::decode_residual_spectrum(u, m.samples, nch);
        at3p::reconstruct_frame(u, m.samples, nch, m.outp);
        for (int i = 0; i < nch; ++i)
            std::memcpy(planes[m.channel_map[out_ch + i]], m.outp[i], at3p::kFrameSamples * sizeof(float));
        ++ch_block;
        out_ch += nch;
    }
    return at3p::kFrameSamples;
}

int Atrac3plusDecoder::decode_frame(const u8* frame, size_t len, s16* out_interleaved) {
    if (!impl_) return kErrNotInitialised;
    Impl& m = *impl_;
    float* planes[8];
    for (unsigned c = 0; c < m.channels; ++c) {
        planes[c] = m.pcm[c];
        std::memset(m.pcm[c], 0, sizeof(m.pcm[c]));
    }
    int r = decode_frame_f32(frame, len, planes);
    if (r < 0) return r;
    const unsigned nch = m.channels;
    for (int i = 0; i < at3p::kFrameSamples; ++i)
        for (unsigned c = 0; c < nch; ++c) {
            float x = m.pcm[c][i] * 32768.0f;
            int s = static_cast<int>(std::lrintf(x));
            out_interleaved[i * nch + c] = static_cast<s16>(std::min(32767, std::max(-32768, s)));
        }
    return r;
}

}  // namespace psprt
