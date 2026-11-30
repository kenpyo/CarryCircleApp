// ============================================================================
// carry_turn.cpp — その場旋回（先行角の自己補正つき）とブレーキ
// ============================================================================
#include "carry_turn.h"
#include "course_config.h"
#include <cmath>
#include <cstdio>

namespace {
constexpr double EXIT_DEG      = 1.5;    // 判定窓 [度]
constexpr double LEAD_INIT     = -3.8;   // 先行角の係数の初期値
constexpr double LEAD_GAIN     = 0.4;    // 係数を直すゲイン
constexpr int    LEAD_SKIP     = 1;      // 最初の何回は係数を直さない（ライントレース直後で姿勢が代表的でない）
constexpr double LEAD_MIN      = -10.0;  // 係数の範囲
constexpr double LEAD_MAX      =   4.0;
constexpr int    PRE_SETTLE_MS  = 10;    // 回り始める前の待ち（減速の揺れが収まるまで）
constexpr int    POST_SETTLE_MS = 30;    // 止めてから残り角を測るまでの待ち
constexpr int    BRAKE_TICKS    = 6;     // ct_brake で 0 へ落とすまでの周期数
constexpr uint64_t TURN_TIMEOUT_US = 8ULL * 1000ULL * 1000ULL;
// その場旋回でも、左右のモーターの差で少しずつ前へ出てしまう。左右へ同じ量を
// 足し引きしても左右差（＝回転）は変わらないので、回り方を変えずに並進だけを
// 打ち消せる。(左+右)/2 の進みを 0 に保つ。
constexpr double DRIFT_KP_DPS_PER_DEG = 4.0;   // 進んだ車輪角[度]あたりの戻し[dps]
constexpr double DRIFT_TRIM_MAX_DPS   = 150.0; // 戻しの上限

double g_lead = LEAD_INIT;
int    g_turns = 0, g_under = 0, g_over = 0, g_adapts = 0;
double g_resid_sum = 0.0, g_resid_max = 0.0;

double clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
}

void ct_reset(void)
{
    g_lead = LEAD_INIT;
    g_turns = g_under = g_over = g_adapts = 0;
    g_resid_sum = g_resid_max = 0.0;
}

bool ct_pivot(RobotContext& ctx, float target_yaw_deg, dr_abort_fn abort_fn,
              uint64_t deadline_us)
{
    const float target = dr_normalize_deg(target_yaw_deg);
    const float first_err = dr_normalize_deg(target - dr_yaw_deg(ctx));
    if (std::fabs(first_err) <= (float)EXIT_DEG) return true;

    // 減速による揺れが収まってから回り始める。
    rc_stop(ctx);
    rc_sleep_ms(ctx, PRE_SETTLE_MS);

    // 先行角。行き過ぎるぶんだけ「手前」を狙う（係数が負なら手前）。
    const double dir = (first_err > 0.0f) ? 1.0 : -1.0;
    const float aim = dr_normalize_deg((float)(target + dir * EXIT_DEG * g_lead));

    const uint64_t start = ctx.clock.now();
    // 並進を打ち消すための基準。旋回を始めた時点の車輪角。
    const int32_t drift_l0 = ctx.left_wheel.getCount();
    const int32_t drift_r0 = ctx.right_wheel.getCount();
    double drift_deg = 0.0, drift_max = 0.0;
    bool converged = false;
    while (true) {
        if (abort_fn != nullptr && abort_fn(ctx)) { rc_stop(ctx); return false; }
        const float err = dr_normalize_deg(aim - dr_yaw_deg(ctx));
        if (std::fabs(err) <= (float)EXIT_DEG) { converged = true; break; }
        const uint64_t now = ctx.clock.now();
        if (now - start > TURN_TIMEOUT_US || now >= deadline_us) break;
        double power = CFG_DRIVE_TURN_KP * std::fabs((double)err);
        power = clamp(power, CFG_DRIVE_TURN_POWER_MIN, CFG_DRIVE_TURN_POWER);
        const int p = (int)std::lround(power);
        const int lc = (err > 0.0f) ? -p : p;
        const int rc = (err > 0.0f) ?  p : -p;
        // 並進（前に出た量）を測って、左右へ同じだけ戻す。回転には効かない。
        drift_deg = (((double)ctx.left_wheel.getCount() - drift_l0) +
                     ((double)ctx.right_wheel.getCount() - drift_r0)) * 0.5;
        if (std::fabs(drift_deg) > std::fabs(drift_max)) drift_max = drift_deg;
        const int trim = (int)std::lround(clamp(-DRIFT_KP_DPS_PER_DEG * drift_deg,
                                                -DRIFT_TRIM_MAX_DPS, DRIFT_TRIM_MAX_DPS));
        // 片輪が出せる上限を超えると左右差（＝回転）が変わってしまうので、
        // 両輪が収まる範囲へ戻しを切り詰める。
        const int full = rc_pct_to_dps(100);
        const int ls = rc_pct_to_dps(lc), rs = rc_pct_to_dps(rc);
        int t = trim;
        const int hi = full - (ls > rs ? ls : rs);
        const int lo = -full - (ls < rs ? ls : rs);
        if (t > hi) t = hi;
        if (t < lo) t = lo;
        ctx.left_wheel.setSpeed(ls + t);
        ctx.right_wheel.setSpeed(rs + t);
        ctx.clock.sleep((uint32_t)CFG_DRIVE_TURN_POLL_US);
    }
    rc_hold(ctx);
    rc_sleep_ms(ctx, POST_SETTLE_MS);

    // 静止してから、本当の目標に対する残り角を測り直す。
    const double resid = (double)dr_normalize_deg(target - dr_yaw_deg(ctx));
    const double signed_deg = resid * dir > 0.0 ? std::fabs(resid) : -std::fabs(resid);
    g_turns++;
    g_resid_sum += signed_deg;
    if (std::fabs(resid) > g_resid_max) g_resid_max = std::fabs(resid);
    if (std::fabs(resid) > EXIT_DEG) { (signed_deg > 0.0 ? g_under : g_over)++; }

    // 先行角の自己補正。正しい係数 = いまの係数 + 残り角[度] / 判定窓[度]。
    // 1回目はライントレース直後で姿勢が代表的でないため見送る。
    if (g_turns > LEAD_SKIP) {
        g_lead = clamp(g_lead + LEAD_GAIN * signed_deg / EXIT_DEG, LEAD_MIN, LEAD_MAX);
        g_adapts++;
    }
    const double mm_per_deg = 3.141592653589793 * CFG_WHEEL_DIAMETER_MM / 360.0;
    const double drift_end = (((double)ctx.left_wheel.getCount() - drift_l0) +
                              ((double)ctx.right_wheel.getCount() - drift_r0)) * 0.5;
    std::printf("Carry turn %d: target=%.1f aim=%.1f resid=%+.2f deg lead=%.2f; "
                "creep %+.1f mm (peak %+.1f mm, trimmed)%s\n",
                g_turns, (double)target, (double)aim, signed_deg, g_lead,
                drift_end * mm_per_deg, drift_max * mm_per_deg,
                converged ? "" : " (timeout)");
    // 整定後の残り角では失敗にしない（残りは次の直進の方位 PD が吸収する）。
    // 残り角で失敗にすると、呼び出し側がやり直すたびに揺り戻して、何度も向き直す。
    return converged;
}

void ct_brake(RobotContext& ctx, int last_left, int last_right)
{
    if (BRAKE_TICKS <= 0 || (last_left == 0 && last_right == 0)) { rc_stop(ctx); return; }
    for (int i = BRAKE_TICKS - 1; i >= 0; --i) {
        const double t = (double)i / (double)BRAKE_TICKS;
        const double s = t * t * (3.0 - 2.0 * t);   // smoothstep
        ctx.left_wheel.setPower((int)std::lround(last_left * s));
        ctx.right_wheel.setPower((int)std::lround(last_right * s));
        rc_sleep_ms(ctx, CFG_CONTROL_PERIOD_MS);
    }
    rc_stop(ctx);
}

void ct_report(void)
{
    if (g_turns == 0) { std::printf("Carry turn stats: no pivot\n"); return; }
    std::printf("Carry turn stats: turns=%d mean_resid=%+.2f max_resid=%.2f deg "
                "under=%d over=%d lead=%.2f (adapted %d times, start %.2f)\n",
                g_turns, g_resid_sum / g_turns, g_resid_max, g_under, g_over,
                g_lead, g_adapts, LEAD_INIT);
    if (g_lead <= LEAD_MIN + 0.01 || g_lead >= LEAD_MAX - 0.01)
        std::printf("Carry turn stats: lead factor hit its limit; friction or hardware issue\n");
}
