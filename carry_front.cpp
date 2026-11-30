// ============================================================================
// carry_front.cpp — スタートから LAP の青の終わりまで
// ----------------------------------------------------------------------------
//   ① LT1（lt1_linetrace3。緑ショートカット）で走り、LAP の青を確定する
//   ② 止まらずに lt_simple で青の終わりまで線をなぞる（出力60%）
//   ③ 青の終わりで hold して止める
// ②でなぞる縁は LT1 と同じ縁（route_plan.h の ROUTE_TRACE_RIGHT）にする。違う縁へ
//   乗り換えると、線の幅（約22mm）ぶん横へ飛び移ろうとして振られる。
// 原点は「最後に青を見た所＝青帯の終わり」。止まるまでに進んだぶんは実測して
//   carry_run の原点に足す（carry_set_entry_overrun）。原点の x はなぞる縁の x
//   （course_config.h の CFG_CARRY_ENTRY_SENSOR_X_MM）。
// ============================================================================
#include "carry_front.h"
#include "carry_run.h"
#include "lt1_linetrace3.h"
#include "lt_simple.h"
#include "carry_time.h"
#include "lt1_front/route_plan.h"
#include <cstdio>

// なぞる縁と原点の x が食い違っていないか（右の縁なら x は線の右の縁 ≒ -725）
static_assert((ROUTE_TRACE_RIGHT != 0) == (CFG_CARRY_ENTRY_SENSOR_X_MM > -736.0),
              "ROUTE_TRACE_RIGHT と CFG_CARRY_ENTRY_SENSOR_X_MM（右の縁 -725 / 左の縁 -747.4）が合っていない");

namespace {
// ② と ③。戻り値: 青の終わりを取れたか。overrun_mm に「最後に青を見た所から止まった所まで」を返す。
bool lap_exit_trace(RobotContext& ctx, lt_edge_t edge, double* overrun_mm)
{
    const int speed = CFG_LAP_MARKER_EXIT_SPEED_PCT;
    const int32_t start_left  = ctx.left_wheel.getCount();
    const int32_t start_right = ctx.right_wheel.getCount();
    const uint64_t start_us = ctx.clock.now();
    lts_sample_t s;
    lts_read(ctx, s);
    lts_state_t lts;
    lts_begin(lts, edge, speed, s);
    int32_t last_blue_l = start_left, last_blue_r = start_right;
    int not_blue = 0;
    bool ended = false;
    double moved = 0.0;
    uint64_t next_us = ctx.clock.now();
    while (true) {
        lts_read(ctx, s);
        moved = rc_moved_mm(ctx, start_left, start_right);
        const bool blue = lt1_linetrace3_blue_now(ctx);
        if (blue) {
            not_blue = 0;
            last_blue_l = ctx.left_wheel.getCount();
            last_blue_r = ctx.right_wheel.getCount();
        } else {
            ++not_blue;
        }
        if (moved >= (double)CFG_LAP_MARKER_EXIT_MIN_MM && not_blue >= CFG_LAP_MARKER_EXIT_CONFIRM) {
            ended = true; break;
        }
        if (moved >= (double)CFG_LAP_OVERRUN_MAX_MM) {
            std::printf("Carry LAP exit: blue end not found within %d mm\n", CFG_LAP_OVERRUN_MAX_MM);
            break;
        }
        if (ctx.clock.now() - start_us >= (uint64_t)CFG_LAP_EXIT_TIMEOUT_MS * 1000ULL) {
            std::printf("Carry LAP exit: timeout\n");
            break;
        }
        lts_step(ctx, lts, s);
        next_us += CFG_LTS_PERIOD_US;
        const uint64_t now = ctx.clock.now();
        if (next_us > now) ctx.clock.sleep((uint32_t)(next_us - now));
        else next_us = now;
    }
    // hold で止め、滑ったぶんを戻し終えるまで待つ（止めてからログを出す）
    rc_hold(ctx);
    rc_sleep_ms(ctx, CFG_LAP_HOLD_WAIT_MS);
    *overrun_mm = rc_moved_mm(ctx, last_blue_l, last_blue_r);
    std::printf("Carry LAP exit: %s at %.1f mm (traced the %s edge at %d%%); "
                "stopped %.1f mm past the last blue sample\n",
                ended ? "blue end" : "NO blue end", moved,
                edge == LT_EDGE_RIGHT ? "RIGHT" : "LEFT", speed, *overrun_mm);
    return ended;
}
}

bool carry_front_run(RobotContext& ctx, uint64_t run_start_us)
{
    constexpr uint64_t budget_us = CARRY_RUN_LIMIT_US;
    const uint64_t elapsed = ctx.clock.now() - run_start_us;
    if (elapsed >= budget_us) {
        rc_stop(ctx);
        return false;
    }
    lt_request_t request{};
    request.edge = LT_EDGE_LEFT;   // LT1 は ROUTE_TRACE_RIGHT が 1 ならこれを無視して右の縁をなぞる
    request.stop_on_blue = true;
    request.ignore_marker_mm = CFG_MARKER_REARM_MM;
    request.timeout_ms = (uint32_t)((budget_us - elapsed + 999) / 1000);
    rc_show(ctx, '1');
    const lt_result_t result = lt1_linetrace3_run(ctx, request);
    if (result != LT_STOP_BLUE) {
        rc_stop(ctx);
        std::printf("Carry LT1 failed: result=%d\n", (int)result);
        return false;
    }
    // ② ③ LT1 と同じ縁のまま青の終わりまでなぞって止まる
    const lt_edge_t edge = ROUTE_TRACE_RIGHT ? LT_EDGE_RIGHT : LT_EDGE_LEFT;
    double overrun = 0.0;
    const bool ok = lap_exit_trace(ctx, edge, &overrun);
    carry_set_entry_overrun(ok ? overrun : 0.0);
    // 青の終わりを取れなかったときも止まらずに進む（原点は止まった所＝補正なし）
    return true;
}
