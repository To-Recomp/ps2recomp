// VU1 interpreter and VIF1 tests. Programs are assembled by tests/vu1_asm.hpp; every expected value is worked out by hand from the
// VU / EE User's Manuals (the comment next to each case says how).
#include <cstdio>

#include "vu1_cases_e.hpp"

namespace {
void run_all() {
  t::test_arith();
  t::test_misc_upper();
  t::test_qp();
  t::test_div_flags();
  t::test_branches();
  t::test_calls();
  t::test_integer_ops();
  t::test_clip_flags();
  t::test_clip_latency_old_value();
  t::test_mac_flags();
  t::test_underflow_flag();
  t::test_max_min_keep_bits();
  t::test_convert();
  t::test_ldst_forms();
  t::test_random_unit();
  t::test_xgkick();
  t::test_xgkick_wrap();
  t::test_runaway();
  t::test_unpack_formats();
  t::test_write_cycles_and_masks();
  t::test_mpg_and_registers();
  t::test_stall();
  t::test_direct();
  t::test_transform_end_to_end();
  t::test_double_buffer();
  t::test_split_streams();
  t::test_lane_interlock();
  t::test_accumulator_forwarding();
  t::test_load_latency();
  t::test_div_status_with_q();
  t::test_waitp_release();
  t::test_branch_vi_delay();
  t::test_ilw_branch_stall();
  t::test_pair_writes_same_register();
}
}  // namespace

int main() {
  try {
    // every case on both VU1 engines: the pair interpreter (the reference), the block engine and the machine code back end
    for (const char* engine : {"interp", "fast", "jit"}) {
      ps2rt::set_vu1_engine(engine);
      run_all();
    }
  } catch (const std::exception& e) {
    std::printf("FAIL: unexpected exception: %s\n", e.what());
    return 1;
  }
  if (t::failures()) {
    std::printf("%d check(s) failed\n", t::failures());
    return 1;
  }
  std::printf("vu1/vif1 tests passed\n");
  return 0;
}
