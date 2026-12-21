// SPDX-License-Identifier: GPL-3.0-or-later
// The GE (graphics engine): interprets display lists (command words: 8 bit command, 24 bit argument) written by the game, and draws with a
// software rasteriser into the frame buffer the lists name (VRAM or RAM). Lists run to their stall address (or END) at the moment they are queued;
// sceGeDrawSync therefore always finds them done. The finish and signal callbacks run in interrupt context right after.
#pragma once
#include <array>
#include <map>
#include <vector>

#include "psprt/types.hpp"

namespace psprt {

class Machine;
struct Cpu;

struct GeList {
  u32 id = 0;
  u32 start = 0, pc = 0, stall = 0;
  u32 cbid = 0, arg = 0;
  bool done = false;
  bool finished_signalled = false;
  std::vector<u32> call_stack;
  u32 base = 0;  // the BASE register of this list (address high bits for VADDR / IADDR / JUMP)
};

class Ge {
public:
  explicit Ge(Machine& m);
  u32 enqueue(u32 list_addr, u32 stall, u32 cbid, u32 arg, bool head);
  s32 update_stall(u32 id, u32 stall);
  u32 set_callback(u32 signal_func, u32 signal_arg, u32 finish_func, u32 finish_arg);
  bool unset_callback(u32 id);
  s32 list_status(u32 id) const;  // 0 done, 1 queued/stalled
  void on_vblank() {}
  // The statistics of the commands executed: how often each command number was seen; commands that the rasteriser does not implement are listed.
  std::map<u32, u64> command_counts;
  u64 prims = 0, triangles = 0, sprites = 0;

private:
  struct Vertex {
    float x = 0, y = 0, z = 0;  // screen space (pixels) after the transform
    float w = 1;                // 1 / clip w for perspective correction (3D only)
    float u = 0, v = 0;
    u32 color = 0xffffffffu;    // RGBA8888 as 0xAABBGGRR
  };
  struct Callback { u32 signal_func = 0, signal_arg = 0, finish_func = 0, finish_arg = 0; };

  void run(GeList& l);
  void exec(GeList& l, u32 op, u32 arg);
  void prim(u32 type, u32 count);
  bool read_vertex(u32 addr, Vertex& out, bool& through_ok);
  void draw_triangle(const Vertex& a, const Vertex& b, const Vertex& c);
  void draw_sprite(const Vertex& a, const Vertex& b);
  void draw_line(const Vertex& a, const Vertex& b);
  void draw_point(const Vertex& a);
  void fire(u32 func, u32 id, u32 arg);
  bool plot(int x, int y, float z, u32 color_rgba, float u, float v, u32 vertex_color, bool textured);
  u32 sample_texture(float u, float v) const;
  u32 texel(int x, int y) const;
  void load_clut();
  u32 clut_entry(u32 index) const;
  void block_transfer();
  u8* mem(u32 addr, u32 len) const;
  u32 fb_addr() const;
  u32 zb_addr() const;
  float fget(u32 arg) const;

  Machine& m_;
  std::map<u32, GeList> lists_;
  std::map<u32, Callback> callbacks_;
  u32 next_list_ = 1, next_cb_ = 1;
  std::array<u32, 256> reg_{};   // the last argument of every command
  float world_[12] = {}, view_[12] = {}, proj_[16] = {}, tgen_[12] = {};
  float bone_[8][12] = {};
  u32 world_idx_ = 0, view_idx_ = 0, proj_idx_ = 0, tgen_idx_ = 0, bone_idx_ = 0;
  u32 vaddr_ = 0, iaddr_ = 0;
  std::vector<u32> clut_;  // the palette as loaded: 1024 words (up to 1024 32 bit entries or 2048 16 bit ones)
  bool in_signal_ = false;
};

}  // namespace psprt
