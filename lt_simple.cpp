// ============================================================================
// lt_simple.cpp — 黒線・青線のライントレースの制御（仕様は lt_simple.h）
// ============================================================================
#include "lt_simple.h"

namespace {

int lts_clamp(int v, int lo, int hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

float lts_clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

int lts_avg(const lts_state_t& st)
{
    // 整数の移動平均（反射光は 0〜100 なので切り捨て＝四捨五入しない）
    return (int)((st.ref_hist[0] + st.ref_hist[1] + st.ref_hist[2]) / 3);
}

float lts_error(lt_edge_t edge, int avg, float target)
{
    // 左エッジ: 平均 − 目標 / 右エッジ: 目標 − 平均
    return (edge == LT_EDGE_RIGHT) ? (target - (float)avg) : ((float)avg - target);
}

} // namespace

void lts_read(RobotContext& ctx, lts_sample_t& s)
{
    ctx.color_sensor.getRGB(s.rgb);
    ctx.color_sensor.getHSV(s.hsv);
    s.reflection = (int)ctx.color_sensor.getReflection();
}

bool lts_is_blue(const lts_sample_t& s)
{
    const bool blue_hsv =
        (s.hsv.h >= CFG_LTS_BLUE_H_MIN && s.hsv.h <= CFG_LTS_BLUE_H_MAX &&
         s.hsv.s >= CFG_LTS_BLUE_S_MIN && s.hsv.v >= CFG_LTS_BLUE_V_MIN);

    const int rg_max = (s.rgb.r > s.rgb.g) ? s.rgb.r : s.rgb.g;
    const bool blue_rgb =
        (s.hsv.s >= CFG_LTS_BLUE_S_MIN &&
         s.rgb.b >= CFG_LTS_BLUE_RGB_B_MIN &&
         (s.rgb.b - rg_max) >= CFG_LTS_BLUE_RGB_CHROMA_MIN &&
         (float)s.rgb.b >= 1.4F * (float)s.rgb.r &&
         (float)s.rgb.b >= 1.2F * (float)s.rgb.g);

    return (blue_hsv || blue_rgb) && s.reflection > CFG_LTS_BLUE_MIN_REFLECTION;
}

void lts_begin(lts_state_t& st, lt_edge_t edge, int speed, const lts_sample_t& s)
{
    st.edge   = edge;
    st.speed  = speed;
    // 開始時は、いま見ている色の目標から始める（0.5 ずつ寄せる途中から始めない）
    st.target = lts_is_blue(s) ? CFG_LTS_BLUE_TARGET : CFG_LTS_BLACK_TARGET;
    st.ref_hist[0] = s.reflection;
    st.ref_hist[1] = s.reflection;
    st.ref_hist[2] = s.reflection;
    st.integral          = 0.0F;
    st.smoothed_steering = 0.0F;
    st.prev_error        = lts_error(st.edge, lts_avg(st), st.target);
}

void lts_set_speed(lts_state_t& st, int speed)
{
    st.speed = speed;
}

void lts_step(RobotContext& ctx, lts_state_t& st, const lts_sample_t& s)
{
    // ---- 1. 目標反射光: 青なら 43.5、それ以外は 41 へ、1周期に最大 0.5 ずつ ----
    const float desired = lts_is_blue(s) ? CFG_LTS_BLUE_TARGET : CFG_LTS_BLACK_TARGET;
    if (st.target < desired) {
        st.target += CFG_LTS_TARGET_STEP;
        if (st.target > desired) st.target = desired;
    } else if (st.target > desired) {
        st.target -= CFG_LTS_TARGET_STEP;
        if (st.target < desired) st.target = desired;
    }

    // ---- 2. 反射光: 直近3回の整数移動平均 ----
    st.ref_hist[0] = st.ref_hist[1];
    st.ref_hist[1] = st.ref_hist[2];
    st.ref_hist[2] = s.reflection;
    const int avg = lts_avg(st);

    // ---- 3. PID（時間係数は掛けない。4ms 周期前提のゲイン） ----
    const float error = lts_error(st.edge, avg, st.target);
    st.integral = lts_clampf(st.integral + error,
                             -CFG_LTS_INTEGRAL_MAX, CFG_LTS_INTEGRAL_MAX);
    const float derivative = error - st.prev_error;
    st.prev_error = error;

    float steering = CFG_LTS_KP * error
                   + CFG_LTS_KI * st.integral
                   + CFG_LTS_KD * derivative;

    // ---- 4. 操舵を ±40 に制限して一次フィルタ ----
    steering = lts_clampf(steering, -CFG_LTS_STEER_MAX, CFG_LTS_STEER_MAX);
    st.smoothed_steering += CFG_LTS_STEER_ALPHA * (steering - st.smoothed_steering);

    // ---- 5. 出力: 左 = 速度 + 操舵 / 右 = 速度 − 操舵（青でも速度は変えない。補正表は通さない） ----
    const int steer_i = (int)st.smoothed_steering;   // 整数化（0 方向へ切り捨て）
    const int left    = lts_clamp(st.speed + steer_i, -100, 100);
    const int right   = lts_clamp(st.speed - steer_i, -100, 100);

    ctx.left_wheel.setPower(left);
    ctx.right_wheel.setPower(right);
}
