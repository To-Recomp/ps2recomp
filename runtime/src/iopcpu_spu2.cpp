// SPDX-License-Identifier: GPL-3.0-or-later
// Adapts the SPU2 chip (class Spu2, spu2.hpp) to the small interface the IOP bus uses, so that the bus code and its tests do not
// depend on the chip's implementation.
#include "ps2rt/iop_runtime.hpp"

#if defined(__has_include)
#if __has_include("ps2rt/spu2.hpp")
#include "ps2rt/spu2.hpp"
#define PS2RT_HAVE_SPU2 1
#endif
#endif

namespace ps2rt {

#ifdef PS2RT_HAVE_SPU2
namespace {
class Spu2Adapter final : public Spu2Port {
public:
  explicit Spu2Adapter(Spu2* spu) : spu_(spu) {}
  u16 read16(u32 off) override { return spu_->read16(off); }
  void write16(u32 off, u16 v) override { spu_->write16(off, v); }
  void dma_write(int core, const u8* d, u32 bytes) override { spu_->dma_write(core, d, bytes); }
  void dma_read(int core, u8* d, u32 bytes) override { spu_->dma_read(core, d, bytes); }
  bool autodma(int core) override { return spu_->autodma(core); }
  void set_irq_callback(std::function<void(int, int)> cb) override { spu_->set_irq_callback(std::move(cb)); }
  void run(u64 ns) override { spu_->run(ns); }
  std::string describe() const override { return spu_->describe(); }

private:
  Spu2* spu_;
};
}  // namespace

std::unique_ptr<Spu2Port> make_spu2_adapter(Spu2* spu) {
  if (!spu) return nullptr;
  return std::make_unique<Spu2Adapter>(spu);
}
#else
std::unique_ptr<Spu2Port> make_spu2_adapter(Spu2*) { return nullptr; }
#endif

}  // namespace ps2rt
