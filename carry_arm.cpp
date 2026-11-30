// ============================================================================
// carry_arm.cpp — アームを決めた角度まで動かす
// ============================================================================
#include "carry_arm.h"
#include "carry_time.h"
#include <cstdlib>
#include <cstdio>

bool carry_move_arm(RobotContext& ctx,int32_t target,int power,
                    const CarryConfig& config,uint64_t run_start) {
    rc_stop(ctx);
    const uint64_t start=ctx.clock.now();
    uint64_t progress_at=start;
    int32_t progress_count=ctx.arm_motor.getCount();
    while (ctx.clock.now()-run_start<CARRY_RUN_LIMIT_US &&
           ctx.clock.now()-start<(uint64_t)config.arm_timeout_ms*1000) {
        const int32_t count=ctx.arm_motor.getCount();
        const int32_t error=target-count;
        if (std::abs(error)<=3) { ctx.arm_motor.hold(); return true; }
        if (std::abs(count-progress_count)>=2) {
            progress_at=ctx.clock.now(); progress_count=count;
        } else if (ctx.clock.now()-progress_at>=800000) {
            break;
        }
        ctx.arm_motor.setPower(error>0 ? power : -power);
        ctx.clock.sleep(4000);
    }
    ctx.arm_motor.hold();
    std::printf("Carry arm failed: target=%ld actual=%ld\n",(long)target,
                (long)ctx.arm_motor.getCount());
    return false;
}
