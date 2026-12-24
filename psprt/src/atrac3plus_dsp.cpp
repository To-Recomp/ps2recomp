// SPDX-License-Identifier: GPL-3.0-or-later
// ATRAC3plus synthesis: dequantisation with noise filling, IMDCT with the two window shapes, gain compensation,
// tonal component generation and the 16-band polyphase quadrature filter bank.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>

#include "atrac3plus_internal.hpp"
#include "detmath.hpp"

namespace psprt::at3p {

const u16 qu_to_spec_pos[33] = {0,   16,  32,  48,  64,  80,  96,   112,  128,  160,  192,
                                224, 256, 288, 320, 352, 384, 448,  512,  576,  640,  704,
                                768, 896, 1024, 1152, 1280, 1408, 1536, 1664, 1792, 1920, 2048};

namespace {

constexpr double kPi = 3.14159265358979323846;

// e^{i a} rounded to float from the machine-independent sin and cos (see detmath.hpp).
std::complex<float> unit(float a) { return {detmath::cosf(a), detmath::sinf(a)}; }

// ---- fast DCT-IV / IMDCT ---------------------------------------------------------------------------------
// DCT-IV of size n via a complex FFT of size n/2:
//   c[k] = x[2k] + i x[n-1-2k]; t = e^{-i pi (m + 1/4)/n} FFT(c[k] e^{-i pi k/n})[m];
//   u[2m] = Re t, u[n-1-2m] = -Im t.
class Dct4 {
public:
    explicit Dct4(int n) : n_(n), h_(n / 2) {
        pre_.resize(h_);
        post_.resize(h_);
        for (int k = 0; k < h_; ++k) {
            pre_[k] = unit(static_cast<float>(-kPi * k / n));
            post_[k] = unit(static_cast<float>(-kPi * (k + 0.25) / n));
        }
        tw_.resize(h_ / 2 > 0 ? h_ / 2 : 1);
        for (int k = 0; k < h_ / 2; ++k) tw_[k] = unit(static_cast<float>(-2.0 * kPi * k / h_));
        rev_.resize(h_);
        int bits = 0;
        while ((1 << bits) < h_) ++bits;
        for (int i = 0; i < h_; ++i) {
            int r = 0;
            for (int b = 0; b < bits; ++b)
                if (i & (1 << b)) r |= 1 << (bits - 1 - b);
            rev_[i] = r;
        }
    }

    void run(const float* x, float* u) const {
        std::complex<float> z[512];
        for (int k = 0; k < h_; ++k) z[rev_[k]] = std::complex<float>(x[2 * k], x[n_ - 1 - 2 * k]) * pre_[k];
        for (int len = 2; len <= h_; len <<= 1) {
            int half = len >> 1, step = h_ / len;
            for (int base = 0; base < h_; base += len)
                for (int j = 0; j < half; ++j) {
                    std::complex<float> a = z[base + j], b = z[base + j + half] * tw_[j * step];
                    z[base + j] = a + b;
                    z[base + j + half] = a - b;
                }
        }
        for (int m = 0; m < h_; ++m) {
            std::complex<float> t = z[m] * post_[m];
            u[2 * m] = t.real();
            u[n_ - 1 - 2 * m] = -t.imag();
        }
    }

    int size() const { return n_; }

private:
    int n_, h_;
    std::vector<std::complex<float>> pre_, post_, tw_;
    std::vector<int> rev_;
};

const Dct4& dct4_for(int n) {
    switch (n) {
    case 16: { static const Dct4 d(16); return d; }
    case 32: { static const Dct4 d(32); return d; }
    case 64: { static const Dct4 d(64); return d; }
    case 256: { static const Dct4 d(256); return d; }
    default: { static const Dct4 d(128); return d; }
    }
}

// ---- tables -----------------------------------------------------------------------------------------------
struct DspTables {
    float sine_table[2048];
    float hann[256];
    float amp_sf[64];
    float sine128[128];
    float sine64[64];
    float gain_tab1[16];
    float gain_tab2[31];

    DspTables() {
        for (int i = 0; i < 2048; ++i) sine_table[i] = static_cast<float>(detmath::sin(2 * kPi * i / 2048));
        for (int i = 0; i < 256; ++i) hann[i] = static_cast<float>((1.0f - detmath::cos(2 * kPi * i / 256.0f)) * 0.5f);
        for (int i = 0; i < 64; ++i) amp_sf[i] = detmath::exp2f((i - 3) / 4.0f);
        for (int i = 0; i < 128; ++i) sine128[i] = static_cast<float>(detmath::sin((i + 0.5) * kPi / 256.0));
        for (int i = 0; i < 64; ++i) sine64[i] = static_cast<float>(detmath::sin((i + 0.5) * kPi / 128.0));
        for (int i = 0; i < 16; ++i) gain_tab1[i] = detmath::powf(2.0f, static_cast<float>(6 - i));
        for (int i = -15; i < 16; ++i) gain_tab2[i + 15] = detmath::powf(2.0f, -1.0f / 4 * static_cast<float>(i));
    }
};

const DspTables& tabs() {
    static const DspTables t;
    return t;
}

constexpr int kGainLocScale = 2;
constexpr int kGainLocSize = 1 << kGainLocScale;
constexpr int kGainId2ExpOffset = 6;

const u8 subband_to_powgrp[kSubbands] = {0, 1, 1, 2, 2, 2, 3, 3, 3, 3, 3, 4, 4, 4, 4, 4};
const u8 subband_to_qu[17] = {0, 8, 12, 16, 18, 20, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32};

// Gain compensation and overlap-add of one subband; see the ATRAC family gain control description.
void gain_compensation(const float* in, float* prev, const GainInfo& gc_now, const GainInfo& gc_next,
                       int num_samples, float* out) {
    const DspTables& t = tabs();
    float gc_scale = gc_next.num_points ? t.gain_tab1[gc_next.lev_code[0]] : 1.0f;

    if (!gc_now.num_points) {
        for (int pos = 0; pos < num_samples; ++pos) out[pos] = in[pos] * gc_scale + prev[pos];
    } else {
        int pos = 0;
        for (int i = 0; i < gc_now.num_points; ++i) {
            int lastpos = gc_now.loc_code[i] << kGainLocScale;
            float lev = t.gain_tab1[gc_now.lev_code[i]];
            float gain_inc = t.gain_tab2[(i + 1 < gc_now.num_points ? gc_now.lev_code[i + 1] : kGainId2ExpOffset) -
                                         gc_now.lev_code[i] + 15];
            for (; pos < lastpos; ++pos) out[pos] = (in[pos] * gc_scale + prev[pos]) * lev;
            for (; pos < lastpos + kGainLocSize; ++pos) {
                out[pos] = (in[pos] * gc_scale + prev[pos]) * lev;
                lev *= gain_inc;
            }
        }
        for (; pos < num_samples; ++pos) out[pos] = in[pos] * gc_scale + prev[pos];
    }
    std::memcpy(prev, &in[num_samples], num_samples * sizeof(float));
}

void power_compensation(ChanUnitCtx& ctx, int ch_index, float* sp, int rng_index, int sb) {
    float pwcsp[kSubbandSamples];
    int swap_ch = (ctx.unit_type == kUnitStereo && ctx.swap_channels[sb]) ? 1 : 0;
    ChanParams& src = ctx.channels[ch_index ^ swap_ch];

    if (src.power_levs[subband_to_powgrp[sb]] == kPowerCompOff) return;

    for (int i = 0; i < kSubbandSamples; ++i, ++rng_index) pwcsp[i] = noise_tab[rng_index & 0x3FF];

    const GainInfo& g1 = src.gain_data()[sb];
    const GainInfo& g2 = src.gain_data_prev()[sb];

    int gain_lev = (g1.num_points > 0) ? (6 - g1.lev_code[0]) : 0;
    int gcv = 0;
    for (int i = 0; i < g2.num_points; ++i) gcv = std::max(gcv, gain_lev - (g2.lev_code[i] - 6));
    for (int i = 0; i < g1.num_points; ++i) gcv = std::max(gcv, 6 - g1.lev_code[i]);

    float grp_lev = pwc_levs[src.power_levs[subband_to_powgrp[sb]]] / static_cast<float>(1 << gcv);

    ChanParams& me = ctx.channels[ch_index];
    for (int qu = subband_to_qu[sb] + (!sb ? 2 : 0); qu < subband_to_qu[sb + 1]; ++qu) {
        if (me.qu_wordlen[qu] <= 0) continue;
        float qu_lev = sf_tab[me.qu_sf_idx[qu]] * mant_tab[me.qu_wordlen[qu]] /
                       static_cast<float>(1 << me.qu_wordlen[qu]) * grp_lev;
        float* dst = &sp[qu_to_spec_pos[qu]];
        int nsp = qu_to_spec_pos[qu + 1] - qu_to_spec_pos[qu];
        for (int i = 0; i < nsp; ++i) dst[i] += pwcsp[i] * qu_lev;
    }
}

// Sums the sine waves of one band for one half-window and applies the envelope edges.
void waves_synth(const WaveSynthParams& synth, const WavesData& waves, const WaveEnvelope& env, bool invert_phase,
                 int reg_offset, float* out) {
    const DspTables& t = tabs();
    const WaveParam* wp = &synth.waves[waves.start_index];

    for (int wn = 0; wn < waves.num_wavs; ++wn, ++wp) {
        double amp = t.amp_sf[wp->amp_sf] * (!synth.amplitude_mode ? (wp->amp_index + 1) / 15.13f : 1.0f);
        int inc = wp->freq_index;
        int pos = (((wp->phase_index & 0x1F) << 6) - (reg_offset ^ 128) * inc) & 2047;
        for (int i = 0; i < 128; ++i) {
            out[i] += static_cast<float>(t.sine_table[pos] * amp);
            pos = (pos + inc) & 2047;
        }
    }

    if (invert_phase)
        for (int i = 0; i < 128; ++i) out[i] *= -1.0f;

    if (env.has_start_point) {
        int pos = (env.start_pos << 2) - reg_offset;
        if (pos > 0 && pos <= 128) {
            std::memset(out, 0, pos * sizeof(float));
            if (!env.has_stop_point || env.start_pos != env.stop_pos) {
                out[pos + 0] *= t.hann[0];
                out[pos + 1] *= t.hann[32];
                out[pos + 2] *= t.hann[64];
                out[pos + 3] *= t.hann[96];
            }
        }
    }

    if (env.has_stop_point) {
        int pos = ((env.stop_pos + 1) << 2) - reg_offset;
        if (pos > 0 && pos <= 128) {
            out[pos - 4] *= t.hann[96];
            out[pos - 3] *= t.hann[64];
            out[pos - 2] *= t.hann[32];
            out[pos - 1] *= t.hann[0];
            std::memset(&out[pos], 0, (128 - pos) * sizeof(float));
        }
    }
}

void generate_tones(ChanUnitCtx& unit, int ch_num, int sb, float* out) {
    const DspTables& t = tabs();
    float wavreg1[128 + 4] = {0};  // envelope edge writes may touch up to 4 samples past the band
    float wavreg2[128 + 4] = {0};
    WavesData* tones_now = &unit.channels[ch_num].tones_info_prev()[sb];
    WavesData* tones_next = &unit.channels[ch_num].tones_info()[sb];

    // Rebuild the full envelopes of both overlapping regions from the truncated bitstream data.
    if (tones_next->pend_env.has_start_point && tones_next->pend_env.start_pos < tones_next->pend_env.stop_pos) {
        tones_next->curr_env.has_start_point = 1;
        tones_next->curr_env.start_pos = tones_next->pend_env.start_pos + 32;
    } else if (tones_now->pend_env.has_start_point) {
        tones_next->curr_env.has_start_point = 1;
        tones_next->curr_env.start_pos = tones_now->pend_env.start_pos;
    } else {
        tones_next->curr_env.has_start_point = 0;
        tones_next->curr_env.start_pos = 0;
    }

    if (tones_now->pend_env.has_stop_point && tones_now->pend_env.stop_pos >= tones_next->curr_env.start_pos) {
        tones_next->curr_env.has_stop_point = 1;
        tones_next->curr_env.stop_pos = tones_now->pend_env.stop_pos;
    } else if (tones_next->pend_env.has_stop_point) {
        tones_next->curr_env.has_stop_point = 1;
        tones_next->curr_env.stop_pos = tones_next->pend_env.stop_pos + 32;
    } else {
        tones_next->curr_env.has_stop_point = 0;
        tones_next->curr_env.stop_pos = 64;
    }

    bool reg1_env_nonzero = !(tones_now->curr_env.stop_pos < 32);
    bool reg2_env_nonzero = !(tones_next->curr_env.start_pos >= 32);

    if (tones_now->num_wavs && reg1_env_nonzero)
        waves_synth(*unit.waves_info_prev(), *tones_now, tones_now->curr_env,
                    (unit.waves_info_prev()->invert_phase[sb] & ch_num) != 0, 128, wavreg1);
    if (tones_next->num_wavs && reg2_env_nonzero)
        waves_synth(*unit.waves_info(), *tones_next, tones_next->curr_env,
                    (unit.waves_info()->invert_phase[sb] & ch_num) != 0, 0, wavreg2);

    // Hann windowing for the non-faded wave signals.
    if (tones_now->num_wavs && tones_next->num_wavs && reg1_env_nonzero && reg2_env_nonzero) {
        for (int i = 0; i < 128; ++i) {
            wavreg1[i] *= t.hann[128 + i];
            wavreg2[i] *= t.hann[i];
        }
    } else {
        if (tones_now->num_wavs && !tones_now->curr_env.has_stop_point)
            for (int i = 0; i < 128; ++i) wavreg1[i] *= t.hann[128 + i];
        if (tones_next->num_wavs && !tones_next->curr_env.has_start_point)
            for (int i = 0; i < 128; ++i) wavreg2[i] *= t.hann[i];
    }

    for (int i = 0; i < 128; ++i) out[i] += wavreg1[i] + wavreg2[i];
}

}  // namespace

// ---- transforms -------------------------------------------------------------------------------------------

void imdct_full_naive(const float* in, float* out, int n, float scale) {
    for (int i = 0; i < 2 * n; ++i) {
        double s = 0;
        for (int k = 0; k < n; ++k) s += in[k] * detmath::cos(kPi / n * (i + 0.5 + n / 2.0) * (k + 0.5));
        out[i] = static_cast<float>(s * scale);
    }
}

void imdct_full(const float* in, float* out, int n, float scale) {
    float u[256];
    dct4_for(n).run(in, u);
    const int h = n / 2;
    for (int i = 0; i < h; ++i) out[i] = scale * u[h + i];
    for (int i = h; i < 3 * h; ++i) out[i] = -scale * u[3 * h - 1 - i];
    for (int i = 3 * h; i < 2 * n; ++i) out[i] = -scale * u[i - 3 * h];
}

void imdct_subband(float* in, float* out, int wind_id, int sb) {
    const DspTables& t = tabs();
    if (sb & 1)
        for (int i = 0; i < kSubbandSamples / 2; ++i) std::swap(in[i], in[kSubbandSamples - 1 - i]);

    imdct_full(in, out, kSubbandSamples, -1.0f);

    // Two window shapes: the plain 256-point sine window, and the 128-point sine window padded with a zero
    // region at the start / a one region at the end (32 samples each).
    if (wind_id & 2) {
        std::memset(out, 0, 32 * sizeof(float));
        for (int i = 0; i < 64; ++i) out[32 + i] *= t.sine64[i];
    } else {
        for (int i = 0; i < 128; ++i) out[i] *= t.sine128[i];
    }

    if (wind_id & 1) {
        for (int i = 0; i < 64; ++i) out[160 + i] *= t.sine64[63 - i];
        std::memset(&out[224], 0, 32 * sizeof(float));
    } else {
        for (int i = 0; i < 128; ++i) out[128 + i] *= t.sine128[127 - i];
    }
}

void ipqf(IpqfChannelCtx& hist, const float* in, float* out) {
    float idct_in[kSubbands];
    float full[32];
    const float scale = 32.0f / 32768.0f;

    auto wrap = [](int x) { return x >= 24 ? x - 24 : x; };

    for (int s = 0; s < kSubbandSamples; ++s) {
        for (int sb = 0; sb < kSubbands; ++sb) idct_in[sb] = in[sb * kSubbandSamples + s];

        // Sine and cosine part of the PQF through the middle 16 samples of a 16-point inverse MDCT.
        imdct_full(idct_in, full, 16, scale);
        const float* idct_out = full + 8;

        for (int i = 0; i < 8; ++i) {
            hist.buf1[hist.pos][i] = idct_out[i + 8];
            hist.buf2[hist.pos][i] = idct_out[7 - i];
        }

        float acc[16] = {0};
        int pos_now = hist.pos;
        int pos_next = wrap(pos_now + 1);
        for (int t = 0; t < kPqfFirLen; ++t) {
            const float* b1 = hist.buf1[pos_now];
            const float* b2 = hist.buf2[pos_next];
            for (int i = 0; i < 8; ++i) {
                acc[i] += b1[i] * ipqf_coeffs1[t][i] + b2[i] * ipqf_coeffs2[t][i];
                acc[i + 8] += b1[7 - i] * ipqf_coeffs1[t][i + 8] + b2[7 - i] * ipqf_coeffs2[t][i + 8];
            }
            pos_now = wrap(pos_next + 1);
            pos_next = wrap(pos_now + 1);
        }
        for (int i = 0; i < 16; ++i) out[s * 16 + i] = acc[i];

        hist.pos = hist.pos == 0 ? 23 : hist.pos - 1;
    }
}

// ---- frame stages -----------------------------------------------------------------------------------------

void decode_residual_spectrum(ChanUnitCtx& unit, float out[2][kFrameSamples], int num_channels) {
    int sb_RNG_index[kSubbands] = {0};

    if (unit.mute_flag) {
        for (int ch = 0; ch < num_channels; ++ch) std::memset(out[ch], 0, kFrameSamples * sizeof(float));
        return;
    }

    int RNG_index = 0;
    for (int qu = 0; qu < unit.used_quant_units; ++qu)
        RNG_index += unit.channels[0].qu_sf_idx[qu] + unit.channels[1].qu_sf_idx[qu];

    for (int sb = 0; sb < unit.num_coded_subbands; ++sb, RNG_index += 128) sb_RNG_index[sb] = RNG_index & 0x3FC;

    for (int ch = 0; ch < num_channels; ++ch) {
        std::memset(out[ch], 0, kFrameSamples * sizeof(float));

        for (int qu = 0; qu < unit.used_quant_units; ++qu) {
            const s16* src = &unit.channels[ch].spectrum[qu_to_spec_pos[qu]];
            float* dst = &out[ch][qu_to_spec_pos[qu]];
            int nspeclines = qu_to_spec_pos[qu + 1] - qu_to_spec_pos[qu];
            if (unit.channels[ch].qu_wordlen[qu] > 0) {
                float q = sf_tab[unit.channels[ch].qu_sf_idx[qu]] * mant_tab[unit.channels[ch].qu_wordlen[qu]];
                for (int i = 0; i < nspeclines; ++i) dst[i] = src[i] * q;
            }
        }

        for (int sb = 0; sb < unit.num_coded_subbands; ++sb) power_compensation(unit, ch, out[ch], sb_RNG_index[sb], sb);
    }

    if (unit.unit_type == kUnitStereo) {
        for (int sb = 0; sb < unit.num_coded_subbands; ++sb) {
            float* l = &out[0][sb * kSubbandSamples];
            float* r = &out[1][sb * kSubbandSamples];
            if (unit.swap_channels[sb])
                for (int i = 0; i < kSubbandSamples; ++i) std::swap(l[i], r[i]);
            if (unit.negate_coeffs[sb])
                for (int i = 0; i < kSubbandSamples; ++i) r[i] = -r[i];
        }
    }
}

void reconstruct_frame(ChanUnitCtx& unit, float samples[2][kFrameSamples], int num_channels,
                       float outp[2][kFrameSamples]) {
    alignas(32) float time_buf[kFrameSamples];

    for (int ch = 0; ch < num_channels; ++ch) {
        ChanParams& chan = unit.channels[ch];
        for (int sb = 0; sb < unit.num_subbands; ++sb) {
            float mdct[2 * kSubbandSamples];
            imdct_subband(&samples[ch][sb * kSubbandSamples], mdct, (chan.wnd_shape_prev()[sb] << 1) + chan.wnd_shape()[sb], sb);
            gain_compensation(mdct, &unit.prev_buf[ch][sb * kSubbandSamples], chan.gain_data_prev()[sb],
                              chan.gain_data()[sb], kSubbandSamples, &time_buf[sb * kSubbandSamples]);
        }

        // Unused subbands are silent in both the output and the overlap buffers.
        std::memset(&unit.prev_buf[ch][unit.num_subbands * kSubbandSamples], 0,
                    (kSubbands - unit.num_subbands) * kSubbandSamples * sizeof(float));
        std::memset(&time_buf[unit.num_subbands * kSubbandSamples], 0,
                    (kSubbands - unit.num_subbands) * kSubbandSamples * sizeof(float));

        if (unit.waves_info()->tones_present || unit.waves_info_prev()->tones_present) {
            for (int sb = 0; sb < unit.num_subbands; ++sb)
                if (chan.tones_info()[sb].num_wavs || chan.tones_info_prev()[sb].num_wavs)
                    generate_tones(unit, ch, sb, &time_buf[sb * kSubbandSamples]);
        }

        ipqf(unit.ipqf[ch], time_buf, outp[ch]);
    }

    for (int ch = 0; ch < num_channels; ++ch) unit.channels[ch].hist_cur ^= 1;
    unit.waves_cur ^= 1;
}

}  // namespace psprt::at3p
