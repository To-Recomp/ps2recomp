// SPDX-License-Identifier: GPL-3.0-or-later
// The byte stream a save state is written to and read from. One `sync(Ar&)` per device describes its state once, for both directions: the same
// list of fields saves and loads, so the two cannot drift apart.
#pragma once
#include <cstddef>
#include <cstring>
#include <string>
#include <type_traits>
#include <vector>

#include "psprt/types.hpp"

namespace psprt {

class Ar {
public:
  explicit Ar(std::vector<u8>& out) : out_(&out) {}                           // saving: appends to `out`
  Ar(const u8* data, std::size_t size) : in_(data), size_(size) {}            // loading
  bool saving() const { return out_ != nullptr; }
  bool ok() const { return ok_; }
  std::size_t left() const { return size_ - pos_; }

  void raw(void* p, std::size_t n) {
    if (out_) {
      const u8* b = static_cast<const u8*>(p);
      out_->insert(out_->end(), b, b + n);
    } else if (ok_ && n <= size_ - pos_) {
      std::memcpy(p, in_ + pos_, n);
      pos_ += n;
    } else {
      ok_ = false;
      std::memset(p, 0, n);
    }
  }
  template <class T> Ar& operator()(T& v) {
    static_assert(std::is_trivially_copyable<T>::value, "state fields are plain data");
    raw(&v, sizeof v);
    return *this;
  }
  template <class T> Ar& operator()(std::vector<T>& v) {
    static_assert(std::is_trivially_copyable<T>::value, "state fields are plain data");
    u64 n = v.size();
    raw(&n, sizeof n);
    if (!out_) {
      if (!ok_ || n > left() / (sizeof(T) ? sizeof(T) : 1)) { ok_ = false; v.clear(); return *this; }
      v.resize(static_cast<std::size_t>(n));
    }
    if (n) raw(v.data(), static_cast<std::size_t>(n) * sizeof(T));
    return *this;
  }
  Ar& operator()(std::string& s) {
    u64 n = s.size();
    raw(&n, sizeof n);
    if (!out_) {
      if (!ok_ || n > left()) { ok_ = false; s.clear(); return *this; }
      s.resize(static_cast<std::size_t>(n));
    }
    if (n) raw(s.data(), static_cast<std::size_t>(n));
    return *this;
  }
  // A big block of memory with long runs of zeros (RAM): pages of 4 KiB that are all zero cost a flag, not 4 KiB.
  void sparse(std::vector<u8>& v) {
    constexpr std::size_t kPage = 4096;
    u64 n = v.size();
    raw(&n, sizeof n);
    if (!out_) {
      if (!ok_ || n != v.size()) { ok_ = false; return; }  // a block of another size is another machine
    }
    for (std::size_t at = 0; at < n; at += kPage) {
      const std::size_t len = n - at < kPage ? static_cast<std::size_t>(n - at) : kPage;
      u8 zero = 1;
      if (out_) {
        for (std::size_t i = 0; i < len; ++i)
          if (v[at + i]) { zero = 0; break; }
      }
      raw(&zero, 1);
      if (!zero) raw(v.data() + at, len);
      else if (!out_) std::memset(v.data() + at, 0, len);
    }
  }
  // A marker between sections: a state that does not line up (a field added since it was written) fails here instead of loading garbage.
  void tag(u32 value) {
    u32 v = value;
    raw(&v, sizeof v);
    if (!out_ && v != value) ok_ = false;
  }

private:
  std::vector<u8>* out_ = nullptr;
  const u8* in_ = nullptr;
  std::size_t size_ = 0, pos_ = 0;
  bool ok_ = true;
};

}  // namespace psprt
