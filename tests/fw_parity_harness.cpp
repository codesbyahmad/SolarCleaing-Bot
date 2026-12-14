
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "config.h"
#include "control_core.h"

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr, "Usage: fw_parity_harness <variant> <tilt_deg> <mu_est>\n");
        return 2;
    }
    ScConfig cfg;
    if (std::strcmp(argv[1], "v2.1") == 0)            sc_config_preset_v21(&cfg);
    else if (std::strcmp(argv[1], "bench") == 0)      sc_config_preset_bench(&cfg);
    else                                              sc_config_preset_610w(&cfg);
    cfg.tilt_deg = (float)std::atof(argv[2]);
    cfg.mu_est   = (float)std::atof(argv[3]);

    ScCore core;
    sc_core_init(&core, &cfg);
    if (std::strcmp(argv[1], "manual") != 0) {
        sc_core_start_auto(&core, 0, 0, 0);
    }

    // Input format per line:
    // now_ms raw_f dist_f f_cnt raw_l dist_l l_cnt joy_x joy_y last_joy_ms joy_fresh vbat_mv rhold_act rhold_ms rhold_exp
    ScInput in;
    ScOutput out;
    std::memset(&in, 0, sizeof(in));
    while (std::scanf("%u %d %d %u %d %d %u %d %d %u %hhu %d %hhu %u %hhu",
                      &in.now_ms, &in.raw_f, &in.dist_f, &in.front_read_count,
                      &in.raw_l, &in.dist_l, &in.left_read_count,
                      &in.joy_x, &in.joy_y, &in.last_joy_ms, &in.joy_fresh,
                      &in.vbat_mv, &in.rhold_active, &in.rhold_last_ms, &in.rhold_expect) == 15) {
        in.measured_v_mps = 0.0f;
        sc_core_step(&core, &in, &out);
        std::printf("%d %d %u %u %d %d %d %d\n",
                    out.pwm_l, out.pwm_r, out.brake_l, out.brake_r,
                    out.mode, out.phase, out.fault, out.active_pwm_cap);
    }
    return 0;
}
