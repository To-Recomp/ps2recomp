// SPDX-License-Identifier: GPL-3.0-or-later
// IPU registers, FIFOs and command sequencing. The decoding itself lives in ipu_decode.cpp and ipu_csc.cpp.
#include <cstdio>
#include "ps2rt/ipu.hpp"

#include <algorithm>
#include <cstring>

#include "ipu_impl.hpp"

namespace ps2rt {

namespace {

// IPU_CTRL layout.
constexpr u32 kCtrlCbpShift = 8, kCtrlEcd = 1u << 14, kCtrlScd = 1u << 15, kCtrlBusy = 1u << 31, kCtrlRst = 1u << 30;
constexpr u32 kCtrlWritable = (3u << 16) | (1u << 20) | (1u << 21) | (1u << 22) | (1u << 23) | (7u << 24);  // IDP AS IVF QST MP1 PCT

}  // namespace

Ipu::Ipu() { reset(); }

void Ipu::clear_stream() {
  fifo_head_ = fifo_count_ = 0;
  win_.clear();
  bitpos_ = 0;
}

void Ipu::reset() {
  clear_stream();
  out_.clear();
  out_pos_ = 0;
  ctrl_ = 0;
  cmd_data_ = 0;
  th0_ = th1_ = 0;
  std::memcpy(intra_matrix_, ipu_detail::kDefaultIntra, 64);
  std::memset(nonintra_matrix_, 16, 64);
  std::memset(vq_clut_, 0, sizeof vq_clut_);
  dc_pred_[0] = dc_pred_[1] = dc_pred_[2] = 0;
  dc_reset_pending_ = true;
  pending_ = false;
  pend_cmd_ = 0;
  pend_mb_left_ = 0;
  counted_stall_ = false;
}

// ---------------------------------------------------------------------------------------------------------------- bit stream

bool Ipu::pull() {
  if (fifo_count_ == 0) return false;
  const u8* q = fifo_.data() + static_cast<std::size_t>(fifo_head_) * 16;
  win_.insert(win_.end(), q, q + 16);
  fifo_head_ = (fifo_head_ + 1) % kFifoQwords;
  --fifo_count_;
  return true;
}

s64 Ipu::available() const { return window_bits() + static_cast<s64>(fifo_count_) * 128 - bitpos_; }

bool Ipu::ensure(unsigned bits) {
  while (window_bits() - bitpos_ < static_cast<s64>(bits)) {
    if (!pull()) return false;
  }
  return true;
}

u32 Ipu::peek(unsigned bits) {
  if (bits == 0) return 0;
  ensure(bits);
  const std::size_t byte = static_cast<std::size_t>(bitpos_ >> 3);
  u64 acc = 0;
  for (std::size_t k = 0; k < 5; ++k) acc = (acc << 8) | (byte + k < win_.size() ? win_[byte + k] : 0u);
  const unsigned shift = 40 - static_cast<unsigned>(bitpos_ & 7) - bits;
  return static_cast<u32>((acc >> shift) & ((1ull << bits) - 1));
}

bool Ipu::skip(unsigned bits) {
  if (!ensure(bits)) {
    return false;
  }
  bitpos_ += bits;
  return true;
}

bool Ipu::get(unsigned bits, u32& v) {
  if (!ensure(bits)) {
    v = 0;
    return false;
  }
  v = peek(bits);
  bitpos_ += bits;
  return true;
}

void Ipu::read_bytes(u8* dst, std::size_t n) {
  const std::size_t b = static_cast<std::size_t>(bitpos_ >> 3);
  const unsigned off = static_cast<unsigned>(bitpos_ & 7);
  if (off == 0) {
    std::memcpy(dst, win_.data() + b, n);
  } else {
    for (std::size_t i = 0; i < n; ++i) dst[i] = static_cast<u8>((win_[b + i] << off) | (win_[b + i + 1] >> (8 - off)));
  }
  bitpos_ += static_cast<s64>(n) * 8;
}

void Ipu::refill() {
  while (win_.size() < 32 && pull()) {
  }
}

void Ipu::commit(u64 bits_used) {
  bits_total_ += bits_used;
  stats_.decode_errors += unit_errors_;
  unit_errors_ = 0;
  stats_.bytes_consumed = bits_total_ >> 3;
  const s64 q = bitpos_ / 128;
  const std::size_t n = std::min(static_cast<std::size_t>(q) * 16, win_.size());
  if (n) {
    win_.erase(win_.begin(), win_.begin() + static_cast<std::ptrdiff_t>(n));
    bitpos_ -= static_cast<s64>(n) * 8;
  }
  refill();
}

void Ipu::restore(const Snapshot& s) {
  bitpos_ = s.bitpos;
  for (int i = 0; i < 3; ++i) dc_pred_[i] = s.dc_pred[i];
  dc_reset_pending_ = s.dc_reset_pending;
  unit_errors_ = 0;
}

// SCD / ECD, as the hardware (and PCSX2) reports them after a decoding command: when the next eight bits are zero the stream is aligned
// to a byte and the zero bytes are skipped; if the 24 bits then found are 00 00 01 a start code follows (SCD, whatever its value,
// the sequence end code included), any other non-zero value is an error code (ECD). Data that does not start with a zero byte sets
// neither. The library polls them to find the end of a slice or a picture; they are recomputed after every command that moves the
// bit position, and the bit position itself is left where it is.
void Ipu::update_start_code_flags() {
  ctrl_ &= ~(kCtrlScd | kCtrlEcd);
  const s64 save = bitpos_;
  if (available() >= 8 && peek(8) == 0) {
    bitpos_ += (8 - (bitpos_ & 7)) & 7;
    while (available() >= 32) {
      const u32 w = peek(32);
      if ((w >> 8) == 0) {
        bitpos_ += 8;
        continue;
      }
      ctrl_ |= (w >> 8) == 1 ? kCtrlScd : kCtrlEcd;
      break;
    }
    bitpos_ = save;
  }
}

u32 Ipu::top() { return peek(32); }

// -------------------------------------------------------------------------------------------------------------------- registers

u32 Ipu::ctrl() const {
  u32 v = ctrl_ & (kCtrlWritable | (0x3Fu << kCtrlCbpShift) | kCtrlEcd | kCtrlScd);
  v |= std::min(fifo_count_, 8u) | (std::min(output_qwords(), 8u) << 4);
  if (pending_) v |= kCtrlBusy;
  return v;
}

u64 Ipu::read(u32 addr, unsigned bytes) {
  const u32 off = addr - kRegBase;
  if (off & 8) return 0;  // the upper doubleword of each 128-bit register slot is unused
  u64 v = 0;
  switch (off & 0xF0) {
    case 0x00: v = cmd_data_ | (pending_ ? 1ull << 63 : 0); break;
    case 0x10: v = ctrl(); break;
    case 0x20: {
      // BP (bit position in the first quadword of the window), IFC and FP
      const u32 bp = static_cast<u32>(bitpos_ & 127);
      const u32 fp = static_cast<u32>(std::min<std::size_t>(win_.size() / 16, 3));
      v = bp | (std::min(fifo_count_, 15u) << 8) | (fp << 16);
      break;
    }
    case 0x30: {
      const bool starving = available() < 32;
      v = top() | (starving ? 1ull << 63 : 0);
      break;
    }
    default: break;
  }
  v >>= (off & 7) * 8;
  return bytes >= 8 ? v : (v & ((1ull << (bytes * 8)) - 1));
}

void Ipu::write(u32 addr, unsigned, u64 value) {
  const u32 off = addr - kRegBase;
  if ((off & 8) || (off & 4)) return;  // only the low word of IPU_CMD and IPU_CTRL is writable
  const u32 v = static_cast<u32>(value);
  switch (off & 0xF0) {
    case 0x00: {
      if (pending_) {
        if ((v >> 28) != kBclr) {  // the hardware ignores a command while busy
          ++stats_.dropped_commands;
          return;
        }
        pending_ = false;  // BCLR is how the library abandons a command stuck on missing data
      }
      start_command(v);
      break;
    }
    case 0x10:
      if (v & kCtrlRst) {
        reset();
      } else {
        ctrl_ = (ctrl_ & ~kCtrlWritable) | (v & kCtrlWritable);
      }
      break;
    default: break;
  }
}

Reg128 Ipu::read128(u32 addr) {
  Reg128 r;
  r.d[0] = r.d[1] = 0;
  if (addr >= kFifoOut && addr < kFifoOut + 16) dma_from_ipu(r.b, 1);
  return r;
}

bool Ipu::write128(u32 addr, const Reg128& value) {
  if (addr >= kFifoIn && addr < kFifoIn + 16) return dma_to_ipu(value.b, 1) == 1;
  return false;
}

// ----------------------------------------------------------------------------------------------------------------- DMA and FIFOs

u32 Ipu::dma_to_ipu(const u8* data, u32 qwords) {
  u32 done = 0;
  while (done < qwords) {
    const u32 space = kFifoQwords - fifo_count_;
    if (space == 0) break;
    const u32 n = std::min(space, qwords - done);
    for (u32 i = 0; i < n; ++i) {
      const unsigned tail = (fifo_head_ + fifo_count_) % kFifoQwords;
      std::memcpy(fifo_.data() + static_cast<std::size_t>(tail) * 16, data + static_cast<std::size_t>(done + i) * 16, 16);
      ++fifo_count_;
    }
    if (trace_es_) std::fwrite(data + static_cast<std::size_t>(done) * 16, 16, n, trace_es_);
    fed_bytes_ += static_cast<u64>(n) * 16;
    done += n;
    if (pending_) service();  // a command stalled on data consumes what arrived, which makes room for the rest
    else refill();
  }
  return done;
}

u32 Ipu::dma_from_ipu(u8* dst, u32 qwords) {
  const u32 n = std::min(qwords, output_qwords());
  if (n) {
    std::memcpy(dst, out_.data() + out_pos_, static_cast<std::size_t>(n) * 16);
    out_pos_ += static_cast<std::size_t>(n) * 16;
    if (out_pos_ == out_.size()) {
      out_.clear();
      out_pos_ = 0;
    } else if (out_pos_ >= 65536) {
      out_.erase(out_.begin(), out_.begin() + static_cast<std::ptrdiff_t>(out_pos_));
      out_pos_ = 0;
    }
  }
  return n;
}

// -------------------------------------------------------------------------------------------------------------------- commands

void Ipu::start_command(u32 cmd) {
  if (trace_) std::fprintf(trace_, "%llu write %08x pc %08x%s\n", static_cast<unsigned long long>(trace_clock_()), cmd, trace_pc_(), pending_ ? " (busy)" : "");
  pend_cmd_ = cmd;
  pending_ = true;
  counted_stall_ = false;
  const unsigned c = cmd >> 28;
  pend_mb_left_ = (c == kCsc || c == kPack) ? (cmd & 0x7FF) : 0;
  service();
}

void Ipu::finish_command(Command c) {
  ++stats_.commands[c];
  pending_ = false;
  if (irq_) irq_();
}

void Ipu::set_trace(const std::string& path, std::function<u64()> clock, std::function<u32()> pc) {
  trace_clock_ = std::move(clock);
  trace_pc_ = std::move(pc);
  trace_ = std::fopen(path.c_str(), "w");
  trace_es_ = std::fopen((path + ".es").c_str(), "wb");
}

void Ipu::service() {
  if (!pending_) return;
  const s64 before = trace_ ? stream_pos() : 0;
  if (run_command()) {
    if (trace_) {
      std::fprintf(trace_, "%llu cmd %08x pct %u from %lld to %lld data %08x errors %llu\n", static_cast<unsigned long long>(trace_clock_()), pend_cmd_, (ctrl_ >> 24) & 7, static_cast<long long>(before),
                   static_cast<long long>(stream_pos()), cmd_data_, static_cast<unsigned long long>(stats_.decode_errors));
      std::fflush(trace_);
    }
    finish_command(static_cast<Command>(std::min(pend_cmd_ >> 28, 9u)));
  } else if (!counted_stall_) {
    counted_stall_ = true;
    ++stats_.stalls;
  }
  refill();
}

bool Ipu::run_command() {
  const u32 cmd = pend_cmd_;
  switch (cmd >> 28) {
    case kBclr:
      clear_stream();
      bitpos_ = cmd & 0x7F;
      ctrl_ &= ~(kCtrlScd | kCtrlEcd);
      dc_reset_pending_ = true;
      return true;
    case kIdec: return cmd_idec(cmd);
    case kBdec: return cmd_bdec(cmd);
    case kVdec: return cmd_vdec(cmd);
    case kFdec: return cmd_fdec(cmd);
    case kSetiq: return cmd_setiq(cmd);
    case kSetvq: return cmd_setvq(cmd);
    case kCsc: return cmd_csc(cmd);
    case kPack: return cmd_pack(cmd);
    case kSetth:
      th0_ = cmd & 0x1FF;
      th1_ = (cmd >> 16) & 0x1FF;
      return true;
    default: return true;  // codes 10..15 do nothing
  }
}

std::string Ipu::describe() const {
  static const char* const kNames[10] = {"BCLR", "IDEC", "BDEC", "VDEC", "FDEC", "SETIQ", "SETVQ", "CSC", "PACK", "SETTH"};
  u64 total = 0;
  std::string cmds;
  for (int i = 0; i < 10; ++i) {
    total += stats_.commands[i];
    if (stats_.commands[i]) cmds += std::string(cmds.empty() ? "" : ", ") + kNames[i] + " " + std::to_string(stats_.commands[i]);
  }
  return "IPU: " + std::to_string(total) + " commands (" + cmds + "), " + std::to_string(stats_.bytes_consumed) + " bytes consumed, " +
         std::to_string(stats_.stalls) + " stalls, " + std::to_string(stats_.out_qwords) + " quadwords produced, " +
         std::to_string(stats_.dropped_commands) + " commands dropped while busy, " + std::to_string(stats_.decode_errors) +
         " decode errors" +
         (pending_ ? ", busy with command 0x" + [&] { char b[16]; std::snprintf(b, sizeof b, "%08x", pend_cmd_); return std::string(b); }() + " (" +
                         std::to_string(pend_mb_left_) + " macroblocks left), " + std::to_string(fifo_count_) + " quadwords in the input FIFO, " +
                         std::to_string(window_bits()) + " bits in the window at bit " + std::to_string(bitpos_)
                   : std::string(", idle"));
}

}  // namespace ps2rt
