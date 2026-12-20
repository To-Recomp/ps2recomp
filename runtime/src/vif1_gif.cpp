// SPDX-License-Identifier: GPL-3.0-or-later
// Adapts the real Gif to the GifSink the VIF talks to. Kept apart so that code using only GifSink does not link the GIF.
#include "vif1_impl.hpp"

namespace ps2rt {
namespace {

class GifAdapter : public GifSink {
public:
  explicit GifAdapter(Gif& g) : gif_(g) {}
  void submit(int path, const std::uint8_t* data, std::size_t qwords) override { gif_.submit(path, data, qwords); }

private:
  Gif& gif_;
};

}  // namespace

Vif1::Vif1(Memory& mem, Gif& gif) {
  std::unique_ptr<GifSink> a(new GifAdapter(gif));
  GifSink* s = a.get();
  impl_ = new Impl(mem, s, std::move(a));
}

}  // namespace ps2rt
