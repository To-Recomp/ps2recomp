// SPDX-License-Identifier: GPL-3.0-or-later
// The byte stream a save state is written to and read from. One `sync(Ar&)` per device describes its state once, for both directions: the same
// list of fields saves and loads, so the two cannot drift apart.
#pragma once
#include <cstddef>
#include <cstring>
#include <string>
#include <type_traits>
#include <vector>

#include "ps1rt/types.hpp"

namespace ps1rt {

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

}  // namespace ps1rt
