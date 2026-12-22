// SPDX-License-Identifier: GPL-3.0-or-later
// ATRAC3plus decoder and .at3 container tests. Everything runs on synthetic data; set TOE_AT3 to the path of
// an extracted .at3 file to additionally run the real-data sanity checks (TOE_AT3_WAV=<path> also writes the
// decoded audio as a 16-bit WAV for listening).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "../src/atrac3plus_internal.hpp"
#include "psprt/at3.hpp"
#include "psprt/atrac3plus.hpp"

using namespace psprt;
constexpr double kPi = 3.14159265358979323846;

static int g_failures = 0;
#define CHECK(cond)                                                                    \
    do {                                                                               \
        if (!(cond)) {                                                                 \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                \
            ++g_failures;                                                              \
        }                                                                              \
    } while (0)
#define CHECK_NEAR(a, b, tol)                                                          \
    do {                                                                               \
        double va_ = (a), vb_ = (b);                                                   \
        if (!(std::fabs(va_ - vb_) <= (tol))) {                                        \
            std::printf("FAIL %s:%d: %s=%g vs %s=%g (tol %g)\n", __FILE__, __LINE__, #a, va_, #b, vb_, \
                        double(tol));                                                  \
            ++g_failures;                                                              \
        }                                                                              \
    } while (0)

namespace {

// MSB-first bit writer, the counterpart of at3p::BitReader.
class BitWriter {
public:
    void put(u32 value, unsigned n) {
        for (unsigned i = n; i-- > 0;) {
            if (nbits_ % 8 == 0) bytes_.push_back(0);
            if ((value >> i) & 1) bytes_.back() = static_cast<u8>(bytes_.back() | (0x80 >> (nbits_ % 8)));
            ++nbits_;
        }
    }
    // Writes the code of `sym` from a canonical code book.
    void put_sym(const at3p::Vlc& v, int sym) {
        for (size_t idx = 0; idx < v.table.size(); ++idx) {
            const auto& e = v.table[idx];
            if (e.len && e.sym == sym) {
                put(static_cast<u32>(idx >> (v.bits - e.len)), e.len);
                return;
            }
        }
        std::printf("FAIL: symbol %d missing from code book\n", sym);
        ++g_failures;
    }
    std::vector<u8> finish(size_t size) {
        bytes_.resize(size, 0);
        return bytes_;
    }

private:
    std::vector<u8> bytes_;
    size_t nbits_ = 0;
};

// ---- bit reader --------------------------------------------------------------------------------------------
void test_bit_reader() {
    const u8 d[] = {0xA5, 0x0F, 0xFF, 0x00, 0x80};
    at3p::BitReader br(d, sizeof(d));
    CHECK(br.get1() == 1);
    CHECK(br.get(3) == 0x2);
    CHECK(br.get(4) == 0x5);
    CHECK(br.get(0) == 0);
    CHECK(br.get(12) == 0x0FF);       // crosses a byte boundary
    CHECK(br.peek(8) == 0xF0);        // peeking does not consume
    CHECK(br.get(20) == 0xF0080u);
    CHECK(br.bit_pos() == 8 + 12 + 20);
    // Reading past the end yields zeros and flags the overrun.
    at3p::BitReader tail(d, 2);
    CHECK(tail.get(16) == 0xA50F);
    CHECK(!tail.overrun());
    CHECK(tail.get(8) == 0);
    CHECK(tail.overrun());
    CHECK(tail.bits_left() == 0);
    // 32-bit read at a non-aligned position.
    const u8 e[] = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC};
    at3p::BitReader r32(e, sizeof(e));
    r32.skip(4);
    CHECK(r32.get(32) == 0x23456789u);
}

// ---- code books --------------------------------------------------------------------------------------------
bool prefix_free(const at3p::Vlc& v) {
    // Every table slot belongs to at most one code by construction; additionally verify that code ranges of
    // different symbols do not overlap by re-deriving the canonical codes.
    std::vector<int> owner(v.table.size(), -1);
    size_t codes = 0;
    for (size_t i = 0; i < v.table.size();) {
        const auto& e = v.table[i];
        if (!e.len) {
            ++i;
            continue;
        }
        size_t span = size_t(1) << (v.bits - e.len);
        if (i % span) return false;  // codes are aligned to their span
        for (size_t k = 0; k < span; ++k) {
            if (v.table[i + k].len != e.len || v.table[i + k].sym != e.sym) return false;
            if (owner[i + k] != -1) return false;
            owner[i + k] = static_cast<int>(codes);
        }
        i += span;
        ++codes;
    }
    return codes == v.num_codes;
}

void test_vlc_tables() {
    const at3p::VlcSet& s = at3p::vlc_set();
    int books = 0, complete = 0;
    auto check = [&](const at3p::Vlc& v) {
        ++books;
        CHECK(v.bits >= 1 && v.bits <= 12);
        CHECK(v.num_codes > 0);
        CHECK(prefix_free(v));
        // The Kraft sum can never exceed 1; real books are complete or nearly so.
        CHECK(v.covered <= (u64(1) << v.bits));
        if (v.covered == (u64(1) << v.bits)) ++complete;
    };
    for (const auto& v : s.wl) check(v);
    for (const auto& v : s.ct) check(v);
    for (const auto& v : s.sf) check(v);
    for (const auto& v : s.gain) check(v);
    for (const auto& v : s.tone) check(v);
    for (int i = 0; i < 112; ++i) {
        CHECK(s.spec[i] != nullptr);
        if (s.spec[i] == &s.spec_store[i]) check(s.spec_store[i]);
    }
    std::printf("code books: %d, complete: %d\n", books, complete);
    CHECK(books >= 100);

    // Every symbol round-trips through the writer and the reader.
    for (const at3p::Vlc* v : {&s.wl[2], &s.sf[5], &s.gain[3], &s.tone[1], s.spec[0], s.spec[50]}) {
        for (size_t idx = 0; idx < v->table.size(); ++idx) {
            const auto& e = v->table[idx];
            if (!e.len) continue;
            BitWriter bw;
            bw.put_sym(*v, e.sym);
            bw.put(0x5A, 8);
            auto bytes = bw.finish(8);
            at3p::BitReader br(bytes.data(), bytes.size());
            CHECK(v->get(br) == e.sym);
            CHECK(br.bit_pos() == e.len);
        }
    }

    // The restricted-table mapping must point at real spectrum books.
    for (int t = 0; t < 2; ++t)
        for (int wl = 0; wl < 7; ++wl)
            for (int c = 0; c < 4; ++c) CHECK(at3p::atrac3p_ct_restricted_to_full[t][wl][c] < 8);
}

// ---- transforms --------------------------------------------------------------------------------------------
void test_imdct() {
    for (int n : {16, 32, 64, 128, 256}) {
        std::vector<float> in(n), fast(2 * n), ref(2 * n);
        unsigned seed = 1234u + n;
        for (auto& x : in) {
            seed = seed * 1664525u + 1013904223u;
            x = static_cast<float>(static_cast<int>(seed >> 8) % 20001 - 10000) / 10000.0f;
        }
        at3p::imdct_full(in.data(), fast.data(), n, -1.0f);
        at3p::imdct_full_naive(in.data(), ref.data(), n, -1.0f);
        double maxerr = 0;
        for (int i = 0; i < 2 * n; ++i) maxerr = std::max(maxerr, double(std::fabs(fast[i] - ref[i])));
        std::printf("imdct n=%d max error vs naive: %.3g\n", n, maxerr);
        CHECK(maxerr < 2e-4);
    }
    // Windowed subband IMDCT: steep window halves are zero/one padded.
    float in[128], out[256];
    for (int i = 0; i < 128; ++i) in[i] = std::sin(0.3f * i);
    float copy[128];
    std::memcpy(copy, in, sizeof(in));
    at3p::imdct_subband(in, out, 3, 0);
    for (int i = 0; i < 32; ++i) CHECK(out[i] == 0.0f);
    for (int i = 224; i < 256; ++i) CHECK(out[i] == 0.0f);
    // Odd subbands reverse the spectrum: equals even-band transform of the reversed input.
    float rev[128], a[256], b[256];
    for (int i = 0; i < 128; ++i) rev[i] = copy[127 - i];
    std::memcpy(in, copy, sizeof(in));
    at3p::imdct_subband(in, a, 0, 1);
    at3p::imdct_subband(rev, b, 0, 0);
    for (int i = 0; i < 256; ++i) CHECK_NEAR(a[i], b[i], 1e-6);
}

// Energy of x[from..from+n) between the normalised frequencies f0 and f1 (cycles/sample), by sampling a Hann-windowed DFT.
double band_energy(const std::vector<float>& x, size_t from, size_t n, double f0, double f1) {
    double e = 0;
    const int steps = 24;
    for (int s = 0; s < steps; ++s) {
        double f = f0 + (f1 - f0) * (s + 0.5) / steps;
        double re = 0, im = 0;
        for (size_t i = 0; i < n; ++i) {
            double w = 0.5 - 0.5 * std::cos(2 * kPi * (i + 0.5) / n);  // Hann
            re += w * x[from + i] * std::cos(2 * kPi * f * i);
            im -= w * x[from + i] * std::sin(2 * kPi * f * i);
        }
        e += re * re + im * im;
    }
    return e / steps * (f1 - f0);  // spectral power integrated over the band
}

void test_ipqf() {
    // A constant stream in subband k synthesises a tone inside the frequency range of band k.
    // Bands are 1/32 wide in cycles/sample (fs/32 = 689 Hz at 44.1 kHz).
    for (int k : {0, 1, 4, 7, 8, 12, 15}) {
        at3p::IpqfChannelCtx hist;
        std::memset(&hist, 0, sizeof(hist));
        std::vector<float> in(at3p::kFrameSamples, 0.0f), all;
        for (int s = 0; s < 128; ++s) in[k * 128 + s] = 1.0f;
        std::vector<float> out(at3p::kFrameSamples);
        for (int fr = 0; fr < 3; ++fr) {
            at3p::ipqf(hist, in.data(), out.data());
            all.insert(all.end(), out.begin(), out.end());
        }
        // Steady state: second frame.
        size_t from = 2048 + 512, n = 1024;
        double lo = k / 32.0, hi = (k + 1) / 32.0;  // band edges in cycles/sample
        double inband = band_energy(all, from, n, lo, hi);
        double below = lo > 0.02 ? band_energy(all, from, n, 0.0, lo - 0.008) : 0.0;
        double above = hi < 0.48 ? band_energy(all, from, n, hi + 0.008, 0.5) : 0.0;
        double rms = 0;
        for (size_t i = 0; i < n; ++i) rms += double(all[from + i]) * all[from + i];
        rms = std::sqrt(rms / n);
        std::printf("ipqf band %2d: rms %.3e in-band %.3g below %.3g above %.3g\n", k, rms, inband, below, above);
        CHECK(rms > 1e-5);
        CHECK(inband > 100 * below);
        CHECK(inband > 100 * above);
    }
    // Linearity and a silent input leaving a decaying tail only.
    at3p::IpqfChannelCtx h1, h2, h3;
    std::memset(&h1, 0, sizeof(h1));
    std::memset(&h2, 0, sizeof(h2));
    std::memset(&h3, 0, sizeof(h3));
    std::vector<float> a(2048), b(2048), c(2048), oa(2048), ob(2048), oc(2048);
    unsigned seed = 7;
    for (int i = 0; i < 2048; ++i) {
        seed = seed * 1664525u + 1013904223u;
        a[i] = float(int(seed >> 16) % 2001 - 1000) / 1000.0f;
        seed = seed * 1664525u + 1013904223u;
        b[i] = float(int(seed >> 16) % 2001 - 1000) / 1000.0f;
        c[i] = a[i] + 0.5f * b[i];
    }
    at3p::ipqf(h1, a.data(), oa.data());
    at3p::ipqf(h2, b.data(), ob.data());
    at3p::ipqf(h3, c.data(), oc.data());
    double maxerr = 0;
    for (int i = 0; i < 2048; ++i) maxerr = std::max(maxerr, double(std::fabs(oc[i] - (oa[i] + 0.5f * ob[i]))));
    CHECK(maxerr < 1e-5);
    std::vector<float> zero(2048, 0.0f);
    at3p::ipqf(h1, zero.data(), oa.data());
    at3p::ipqf(h1, zero.data(), oa.data());
    double tail = 0;
    for (float x : oa) tail = std::max(tail, double(std::fabs(x)));
    CHECK(tail == 0.0);  // the filter memory (12 taps of 16 samples) is flushed within one frame
}

// ---- end to end on a hand-built bitstream -----------------------------------------------------------------
// Frame with one mono channel unit: a single quantisation unit (16 lines) of word length 1, scale factor
// `sf` and the spectral lines `lines` (each -2..1).
std::vector<u8> make_mono_frame(int sf, const int (&lines)[16], size_t block_align) {
    const at3p::VlcSet& vs = at3p::vlc_set();
    BitWriter bw;
    bw.put(0, 1);        // start bit
    bw.put(0, 2);        // mono unit
    bw.put(0, 5);        // 1 quantisation unit
    bw.put(0, 1);        // not muted
    bw.put(0, 2);        // word lengths: constant bit count
    bw.put(1, 3);        //   unit 0: word length 1
    bw.put(0, 2);        // scale factors: 6 bit each
    bw.put(sf, 6);
    bw.put(0, 1);        // restricted code table list
    bw.put(0, 1);        // table type 0
    bw.put(0, 2);        // table indexes: direct
    bw.put(0, 1);        //   all units coded
    bw.put(0, 2);        //   unit 0: table 0
    // Spectrum: restricted table 0 for wordlen 1 maps to a full table; look it up from the same tables the
    // decoder uses.
    int codetab = at3p::atrac3p_ct_restricted_to_full[0][0][0];
    int tab_index = (0 * 8 + codetab) * 7 + 0;
    const at3p::SpecCodeTab& t = at3p::atrac3p_spectra_tabs[tab_index];
    for (int pos = 0; pos < 16;) {
        if (t.group_size > 1) bw.put(1, 1);  // group present
        for (int g = 0; g < t.group_size; ++g) {
            u32 val = 0;
            for (int i = 0; i < t.num_coeffs; ++i) {
                int cf = t.is_signed ? lines[pos + i] : std::abs(lines[pos + i]);
                val |= (static_cast<u32>(cf) & ((1u << t.bits) - 1)) << (t.bits * i);
            }
            bw.put_sym(*vs.spec[tab_index], static_cast<int>(val));
            if (!t.is_signed)
                for (int i = 0; i < t.num_coeffs; ++i)
                    if (lines[pos + i]) bw.put(lines[pos + i] < 0, 1);
            pos += t.num_coeffs;
        }
    }
    bw.put(0, 1);        // window shape flags: none
    bw.put(0, 1);        // no gain control
    bw.put(0, 1);        // no tones
    bw.put(0, 1);        // no noise info
    bw.put(3, 2);        // terminator
    return bw.finish(block_align);
}

void test_synthetic_frame() {
    const int lines[16] = {1, 0, -1, 1, 0, 0, 1, -1, 0, 1, 1, 0, -1, 0, 0, 1};
    const int sf = 30;
    const size_t block_align = 192;
    std::vector<u8> f0 = make_mono_frame(sf, lines, block_align);

    Atrac3plusDecoder dec;
    CHECK(!dec.init(0, block_align));
    CHECK(!dec.init(2, 0));
    CHECK(dec.init(1, block_align));

    std::vector<float> plane(2048);
    float* planes[1] = {plane.data()};
    CHECK(dec.decode_frame_f32(f0.data(), f0.size(), planes) == 2048);

    // Reference: dequantise, windowed IMDCT of band 0 (first half only; no previous overlap), IPQF.
    float spec[128] = {0};
    float q = at3p::sf_tab[sf] * at3p::mant_tab[1];
    for (int i = 0; i < 16; ++i) spec[i] = lines[i] * q;
    float mdct[256];
    at3p::imdct_subband(spec, mdct, 0, 0);
    std::vector<float> sb(2048, 0.0f), expect(2048);
    for (int i = 0; i < 128; ++i) sb[i] = mdct[i];
    at3p::IpqfChannelCtx hist;
    std::memset(&hist, 0, sizeof(hist));
    at3p::ipqf(hist, sb.data(), expect.data());
    double maxerr = 0, energy = 0;
    for (int i = 0; i < 2048; ++i) {
        maxerr = std::max(maxerr, double(std::fabs(plane[i] - expect[i])));
        energy += double(plane[i]) * plane[i];
    }
    std::printf("synthetic frame 0: energy %.4g, max error vs staged reference %.3g\n", energy, maxerr);
    CHECK(energy > 1e-6);
    CHECK(maxerr < 1e-6);

    // Second frame without any coded content: the overlap half of frame 0 is released.
    BitWriter bw;
    bw.put(0, 1);
    bw.put(3, 2);  // terminator right away: no channel unit, output is whatever the planes held
    std::vector<u8> empty = bw.finish(block_align);
    CHECK(dec.decode_frame_f32(empty.data(), empty.size(), planes) == 2048);

    // A second unit with all-zero spectrum and no content (mono, 1 qu, word length 0).
    BitWriter z;
    z.put(0, 1);
    z.put(0, 2);
    z.put(0, 5);
    z.put(0, 1);
    z.put(0, 2);
    z.put(0, 3);  // word length 0 -> no coded units
    z.put(0, 1);  // window shape
    z.put(0, 1);  // gain
    z.put(0, 1);  // tones
    z.put(0, 1);  // noise
    z.put(3, 2);
    std::vector<u8> zf = z.finish(block_align);
    CHECK(dec.decode_frame_f32(zf.data(), zf.size(), planes) == 2048);
    double e1 = 0;
    for (float x : plane) e1 += double(x) * x;
    CHECK(e1 > 1e-9);  // the overlap tail of frame 0 is still audible in frame 1
    CHECK(dec.decode_frame_f32(zf.data(), zf.size(), planes) == 2048);  // filter-bank tail
    CHECK(dec.decode_frame_f32(zf.data(), zf.size(), planes) == 2048);
    double e2 = 0;
    for (float x : plane) e2 += double(x) * x;
    CHECK(e2 == 0.0);

    // s16 output agrees with the float output.
    dec.reset();
    std::vector<s16> pcm(2048);
    CHECK(dec.decode_frame(f0.data(), f0.size(), pcm.data()) == 2048);
    for (int i = 0; i < 2048; ++i) CHECK(std::abs(pcm[i] - std::lrintf(expect[i] * 32768.0f)) <= 1);

    // Corrupt frames are reported and do not crash: start bit set; wrong unit type for the configuration;
    // truncated data.
    std::vector<u8> bad = f0;
    bad[0] |= 0x80;
    CHECK(dec.decode_frame(bad.data(), bad.size(), pcm.data()) == Atrac3plusDecoder::kErrBitstream);
    BitWriter st;
    st.put(0, 1);
    st.put(1, 2);  // stereo unit in a mono stream
    std::vector<u8> sf2 = st.finish(block_align);
    CHECK(dec.decode_frame(sf2.data(), sf2.size(), pcm.data()) == Atrac3plusDecoder::kErrBitstream);
    for (size_t cut : {size_t(1), size_t(3), size_t(5), size_t(8)}) {
        dec.decode_frame(f0.data(), cut, pcm.data());  // must simply return
    }
    // Pseudo-random garbage never crashes or overruns.
    unsigned seed = 99;
    std::vector<u8> junk(block_align);
    for (int it = 0; it < 300; ++it) {
        for (auto& b : junk) {
            seed = seed * 1664525u + 1013904223u;
            b = static_cast<u8>(seed >> 24);
        }
        junk[0] &= 0x7F;
        dec.decode_frame(junk.data(), junk.size(), pcm.data());
    }
    Atrac3plusDecoder st2;
    CHECK(st2.init(2, block_align));
    for (int it = 0; it < 300; ++it) {
        for (auto& b : junk) {
            seed = seed * 1664525u + 1013904223u;
            b = static_cast<u8>(seed >> 24);
        }
        junk[0] = static_cast<u8>((junk[0] & 0x3F) | 0x40);  // start bit 0, stereo unit
        std::vector<s16> out2(4096);
        st2.decode_frame(junk.data(), junk.size(), out2.data());
    }
}

// ---- container ---------------------------------------------------------------------------------------------
void put32(std::vector<u8>& v, u32 x) {
    for (int i = 0; i < 4; ++i) v.push_back(static_cast<u8>(x >> (8 * i)));
}
void put16(std::vector<u8>& v, u32 x) {
    v.push_back(static_cast<u8>(x));
    v.push_back(static_cast<u8>(x >> 8));
}

std::vector<u8> make_at3(unsigned frames, bool with_smpl) {
    static const u8 guid[16] = {0xbf, 0xaa, 0x23, 0xe9, 0x58, 0xcb, 0x71, 0x44, 0xa1, 0x19, 0xff, 0xfa, 0x01, 0xe4, 0xce, 0x62};
    std::vector<u8> v;
    auto tag = [&](const char* t) { v.insert(v.end(), t, t + 4); };
    tag("RIFF");
    put32(v, 0);
    tag("WAVE");
    tag("fmt ");
    put32(v, 52);
    put16(v, 0xFFFE);
    put16(v, 2);
    put32(v, 44100);
    put32(v, 8096);
    put16(v, 376);
    put16(v, 0);
    put16(v, 34);
    put16(v, 0x0800);
    put32(v, 3);
    v.insert(v.end(), guid, guid + 16);
    put16(v, 1);
    v.push_back(0x28);
    v.push_back(0x2e);
    for (int i = 0; i < 8; ++i) v.push_back(0);
    tag("fact");
    put32(v, 8);
    put32(v, frames * 2048 - 2048);
    put32(v, 1000);
    if (with_smpl) {
        tag("smpl");
        put32(v, 60);
        for (int i = 0; i < 7; ++i) put32(v, 0);
        put32(v, 1);  // loops
        put32(v, 0);  // sampler data
        put32(v, 0);  // cue id
        put32(v, 0);  // type
        put32(v, 4096);
        put32(v, 6143);
        put32(v, 0);
        put32(v, 0);
    }
    tag("data");
    put32(v, frames * 376);
    for (unsigned i = 0; i < frames * 376; ++i) v.push_back(static_cast<u8>(i));
    return v;
}

void test_container() {
    std::vector<u8> f = make_at3(5, true);
    At3File a;
    CHECK(a.parse(f));
    CHECK(a.channels == 2);
    CHECK(a.sample_rate == 44100);
    CHECK(a.block_align == 376);
    CHECK(a.avg_bytes_per_sec == 8096);
    CHECK(a.codec_params == 0x282e);
    CHECK(((a.codec_params & 0x3FF) * 8 + 8) == a.block_align);
    CHECK(((a.codec_params >> 10) & 7) == a.channels);
    CHECK(a.total_samples == 4 * 2048);
    CHECK(a.start_offset == 1000);
    CHECK(a.skip_samples() == 1000 + At3File::kCodecDelay);
    CHECK(a.has_loop() && a.loops.size() == 1);
    CHECK(a.loops[0].start == 4096 && a.loops[0].end == 6143 && a.loops[0].play_count == 0);
    CHECK(a.frame_count == 5);
    CHECK(a.data_size == 5 * 376);
    CHECK(a.frame_offset(0) == a.data_offset);
    CHECK(a.frame_offset(3) == a.data_offset + 3 * 376);
    CHECK(f[a.frame_offset(1)] == static_cast<u8>(376));
    CHECK(a.frame_of_sample(4096) == 2);

    // Without smpl; truncated data keeps only whole frames.
    std::vector<u8> g = make_at3(4, false);
    g.resize(g.size() - 100);
    At3File b;
    CHECK(b.parse(g));
    CHECK(!b.has_loop());
    CHECK(b.frame_count == 3);

    // Rejections.
    std::vector<u8> bad = f;
    bad[0] = 'X';
    At3File c;
    CHECK(!c.parse(bad) && !c.error.empty());
    bad = f;
    bad[20] = 0x70;  // format tag 0x0270 (plain ATRAC3)
    bad[21] = 0x02;
    CHECK(!c.parse(bad));
    bad = f;
    bad[44 + 4] ^= 0xFF;  // GUID byte
    CHECK(!c.parse(bad));
    CHECK(!c.parse(std::vector<u8>(f.begin(), f.begin() + 30)));
    CHECK(!c.parse(std::vector<u8>{}));
}

// ---- real data ---------------------------------------------------------------------------------------------
void write_wav(const std::string& path, const std::vector<s16>& pcm, unsigned channels, unsigned rate) {
    std::vector<u8> h;
    auto tag = [&](const char* t) { h.insert(h.end(), t, t + 4); };
    u32 bytes = static_cast<u32>(pcm.size() * 2);
    tag("RIFF");
    put32(h, 36 + bytes);
    tag("WAVE");
    tag("fmt ");
    put32(h, 16);
    put16(h, 1);
    put16(h, channels);
    put32(h, rate);
    put32(h, rate * channels * 2);
    put16(h, channels * 2);
    put16(h, 16);
    tag("data");
    put32(h, bytes);
    std::ofstream o(path, std::ios::binary);
    o.write(reinterpret_cast<const char*>(h.data()), h.size());
    o.write(reinterpret_cast<const char*>(pcm.data()), bytes);
}

void test_real_file(const char* path) {
    std::ifstream in(path, std::ios::binary);
    std::vector<u8> file((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    At3File a;
    if (!a.parse(file)) {
        std::printf("FAIL: %s: %s\n", path, a.error.c_str());
        ++g_failures;
        return;
    }
    std::printf("%s: %u ch, %u Hz, %u frames of %u bytes, fact %u (+%u), %zu loop(s)\n", path, a.channels,
                a.sample_rate, a.frame_count, a.block_align, a.total_samples, a.start_offset, a.loops.size());
    Atrac3plusDecoder dec;
    CHECK(dec.init(a.channels, a.block_align));
    const unsigned nch = a.channels;
    std::vector<s16> pcm(size_t(a.frame_count) * 2048 * nch);
    unsigned errors = 0;
    for (u32 n = 0; n < a.frame_count; ++n) {
        int r = dec.decode_frame(file.data() + a.frame_offset(n), a.block_align, &pcm[size_t(n) * 2048 * nch]);
        if (r != 2048) {
            ++errors;
            std::fill_n(&pcm[size_t(n) * 2048 * nch], 2048 * nch, s16(0));
        }
    }
    CHECK(errors == 0);
    std::printf("  decode errors: %u\n", errors);

    // Per-frame level (dBFS of the channel-averaged signal).
    std::vector<double> level(a.frame_count);
    size_t clipped = 0;
    double peak = 0, sumsq = 0;
    for (u32 n = 0; n < a.frame_count; ++n) {
        double e = 0;
        for (size_t i = 0; i < 2048 * nch; ++i) {
            double x = pcm[size_t(n) * 2048 * nch + i];
            e += x * x;
            peak = std::max(peak, std::fabs(x));
            if (std::abs(int(pcm[size_t(n) * 2048 * nch + i])) >= 32767) ++clipped;
        }
        sumsq += e;
        level[n] = 10 * std::log10(e / (2048.0 * nch) / (32768.0 * 32768.0) + 1e-12);
    }
    // Smoothness: level changes between consecutive frames (ignoring near-silent ones).
    std::vector<double> jumps;
    for (u32 n = 1; n < a.frame_count; ++n)
        if (level[n] > -70 && level[n - 1] > -70) jumps.push_back(std::fabs(level[n] - level[n - 1]));
    std::sort(jumps.begin(), jumps.end());
    double p50 = jumps.empty() ? 0 : jumps[jumps.size() / 2], p99 = jumps.empty() ? 0 : jumps[jumps.size() * 99 / 100];
    std::printf("  level: peak %.0f (%.1f dBFS), rms %.1f dBFS, frame-to-frame change median %.2f dB, p99 %.2f dB\n",
                peak, 20 * std::log10(peak / 32768.0 + 1e-12),
                10 * std::log10(sumsq / double(pcm.size()) / (32768.0 * 32768.0) + 1e-12), p50, p99);
    CHECK(p99 < 40.0);  // note onsets after rests are legitimate jumps
    CHECK(double(clipped) / double(pcm.size()) < 0.01);
    std::printf("  clipped samples: %zu\n", clipped);

    // Spectrum: octave-ish bands from frames spread over the file (left channel).
    const double edges[] = {0, 150, 300, 600, 1200, 2400, 4800, 9600, 14000, 22050};
    double band[9] = {0};
    int used = 0;
    for (u32 n = 8; n + 8 < a.frame_count && used < 40; n += std::max<u32>(1, a.frame_count / 40)) {
        std::vector<float> x(2048);
        for (int i = 0; i < 2048; ++i) x[i] = pcm[(size_t(n) * 2048 + i) * nch];
        for (int b = 0; b < 9; ++b)
            band[b] += band_energy(x, 0, 2048, edges[b] / a.sample_rate, edges[b + 1] / a.sample_rate);
        ++used;
    }
    double total = 0;
    for (double e : band) total += e;
    std::printf("  band energy share (Hz):");
    for (int b = 0; b < 9; ++b) std::printf(" %g-%g:%.1f%%", edges[b], edges[b + 1], 100 * band[b] / total);
    std::printf("\n");
    CHECK(band[0] + band[1] + band[2] + band[3] + band[4] + band[5] + band[6] > 0.9 * total);  // band-limited
    CHECK(band[7] + band[8] < 0.05 * total);                                                   // little above 9.6 kHz

    // Continuity at the frame boundaries: the step across a boundary compared with the typical step inside.
    std::vector<double> ratios;
    for (u32 n = 1; n < a.frame_count; ++n) {
        if (level[n] < -50 || level[n - 1] < -50) continue;
        double inside = 0;
        for (int i = 1; i <= 64; ++i)
            inside += std::fabs(double(pcm[(size_t(n) * 2048 + i) * nch]) - pcm[(size_t(n) * 2048 + i - 1) * nch]);
        inside = std::max(inside / 64, 1.0);
        double jump = std::fabs(double(pcm[(size_t(n) * 2048) * nch]) - pcm[(size_t(n) * 2048 - 1) * nch]);
        ratios.push_back(jump / inside);
    }
    std::sort(ratios.begin(), ratios.end());
    double r50 = ratios.empty() ? 0 : ratios[ratios.size() / 2], r99 = ratios.empty() ? 0 : ratios[ratios.size() * 99 / 100];
    std::printf("  boundary step / in-frame step: median %.2f, p99 %.2f\n", r50, r99);
    CHECK(r99 < 6.0);

    if (const char* wav = std::getenv("TOE_AT3_WAV")) {
        write_wav(wav, pcm, nch, a.sample_rate);
        std::printf("  wrote %s\n", wav);
    }
}

}  // namespace

int main() {
    test_bit_reader();
    test_vlc_tables();
    test_imdct();
    test_ipqf();
    test_synthetic_frame();
    test_container();
    if (const char* real = std::getenv("TOE_AT3")) test_real_file(real);

    if (g_failures) {
        std::printf("%d check(s) failed\n", g_failures);
        return 1;
    }
    std::printf("all atrac3plus tests passed\n");
    return 0;
}
