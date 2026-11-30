// ============================================================================
// lt1_linetrace3.cpp — LT1: スタートから LAP の青まで（緑ショートカットつきライントレース）
// ----------------------------------------------------------------------------
// 10ms 周期で、
//   ・近道の区間（route_plan.h の表）にいる間は、route_step() が出す操舵と出力で走る
//     （直進・円弧・線を探す。向きはジャイロ、距離は車輪で数える）
//   ・線をなぞる区間は、反射光の PID でなぞる。誤差の大きさで P の傾きを3段階に変え、
//     平均した誤差で直線かカーブかを判定し、カーブでは平均した操舵量で速度を落とす
//   ・LAP の青を BLUE_DETECT_COUNT 回数えたら、車輪を回したまま戻る（青の終わりまで
//     なぞる続きは carry_front.cpp）
// 制御の定数は lt1_front/LineTracer.h、近道の表は lt1_front/route_plan.h。
// ============================================================================
#include "lt1_linetrace3.h"
#include "lt1_front/LineTracer.h"
#include "lt1_front/route_plan.h"
#include "lt1_front/shortcut_config.h"
#include "lt1_front/genchi.h"
#include <cmath>
#include <cstdio>

// 向きは pbio の 3D の読み方（重力基準）で読む。
extern "C" {
#include <pbio/imu.h>
}

/* 直線と判定している間、これより小さい操舵は 0 にする（左右とも 100 で走る）。
 *   直線で線から外れやすくなったら下げる（1 ずつ） */
#ifndef LT1_STRAIGHT_STEER_DB
#define LT1_STRAIGHT_STEER_DB (3.0F)
#endif

namespace {
// 向き [度]。L コース基準・時計回りが正（R コースは rc_mirror_deg で符号を反転）。
float lt1_heading_deg()
{
    return rc_mirror_deg(pbio_imu_get_heading(PBIO_IMU_HEADING_TYPE_3D));
}

// 反射光を、genchi.h の黒・白の実測値から紙の目盛り（黒 NORM_BLACK〜白 NORM_WHITE）に換算する。
int32_t normalize_ref(int32_t raw)
{
    float span_now  = (float)(GENCHI_WHITE - GENCHI_BLACK);
    if (span_now < 10.0F) span_now = 10.0F;   /* 測り間違いで0割りにならないように */
    const float span_norm = (float)(NORM_WHITE - NORM_BLACK);
    float n = (float)NORM_BLACK + ((float)raw - (float)GENCHI_BLACK) * span_norm / span_now;
    if (n < 0.0F)   n = 0.0F;
    if (n > 120.0F) n = 120.0F;   /* 白より明るい所（反射の強い所）はそのまま少し上まで許す */
    return (int32_t)(n + 0.5F);
}
}

bool lt1_linetrace3_blue_now(RobotContext& ctx)
{
    spikeapi::ColorSensor::HSV hsv;
    ctx.color_sensor.getHSV(hsv);
    return hsv.h >= BLUE_HUE_MIN && hsv.h <= BLUE_HUE_MAX &&
        hsv.s >= BLUE_SATURATION_MIN && hsv.v >= BLUE_VALUE_MIN;
}

void lt1_prepare_route(void)
{
    route_prepare();   /* 重い表づくりを先に済ませる（lt1_linetrace3.h のコメント参照） */
}

lt_result_t lt1_linetrace3_run(RobotContext& ctx, const lt_request_t& req)
{
    const int req_edge = req.edge == LT_EDGE_RIGHT ? RIGHT_EDGE : LEFT_EDGE;
    /* なぞる縁は route_plan.h の ROUTE_TRACE_RIGHT で選ぶ（1 ＝ 右の縁、0 ＝ req の縁） */
    const int edge = ROUTE_TRACE_RIGHT ? RIGHT_EDGE : req_edge;
    // 向きの基準は、この関数を始めた瞬間（スタート待ちで置いた向き）。
    const float initial_heading = lt1_heading_deg();
    const uint64_t start_us = ctx.clock.now();
    uint64_t next_tick_us = start_us;
    const int32_t start_left = ctx.left_wheel.getCount();
    const int32_t start_right = ctx.right_wheel.getCount();
    const auto tick = [&]() {
        next_tick_us += 10000;
        const uint64_t now = ctx.clock.now();
        if (next_tick_us > now) ctx.clock.sleep(next_tick_us - now);
        else next_tick_us = now;
    };
    int32_t  ref;
    float    error;
    float    abs_error;
    float    steering_f;
    float    abs_steering;
    float    speed_ratio;
    int16_t  steering;
    int      target_speed;
    int      base_speed_now;
    int      left_power;
    int      right_power;

    float prev_error       = 0.0F;
    int   prev_error_ready = 0;    /* 0=まだprev_errorが未初期化 */
    float d_filtered       = 0.0F; /* フィルタ後の誤差変化量 */
    float integral         = 0.0F; /* ∫error dt */
    float prev_steering    = 0.0F;
    int   blue_count       = 0;
    int   lost_count       = 0;
    int   straight_count   = 0;
    int   is_straight      = 0;
    int   base_speed_cmd   = 0;    /* 加減速制限後のベース速度 */

    /* カーブ判定用（平均した誤差） */
    float error_lpf        = 0.0F;
    float abs_steering_lpf = 0.0F; /* 減速量を決めるための平均ステアリング量 */

    /* 白の中のショートカット（shortcut_config.h） */
    route_state_t sc = {};
    int     sc_started    = 0;
    int     sc_enabled    = 0;
    int     sc_gyro_ready = 0;
    int32_t sc_prev_left  = 0;
    int32_t sc_prev_right = 0;
    uint32_t sc_ticks     = 0;      /* 走り始めてからの周期数（ジャイロのずれの補正用） */
    spikeapi::ColorSensor::HSV current_color;

    for (;;) {
        if (req.timeout_ms > 0 &&
            ctx.clock.now() - start_us >= (uint64_t)req.timeout_ms * 1000) {
            rc_stop(ctx);
            return LT_STOP_TIMEOUT;
        }
        const double moved = rc_moved_mm(ctx, start_left, start_right);
        if (req.stop_distance_mm > 0 && moved >= req.stop_distance_mm) {
            rc_stop(ctx);
            return LT_STOP_DISTANCE;
        }
        ctx.color_sensor.getHSV(current_color);
        const bool blue = current_color.h >= BLUE_HUE_MIN &&
            current_color.h <= BLUE_HUE_MAX &&
            current_color.s >= BLUE_SATURATION_MIN &&
            current_color.v >= BLUE_VALUE_MIN;
        if (moved < req.ignore_marker_mm) blue_count = 0;
        else if (blue) ++blue_count;
        else if (blue_count > 0) --blue_count;
        if (req.stop_on_blue && blue_count >= BLUE_DETECT_COUNT) {
            printf("linetrace3 LT1: blue confirmed, time=%lums route=%d/%d failure=%d\n",
                   (unsigned long)((ctx.clock.now() - start_us) / 1000),
                   sc.k, sc.n, sc.found_fail ? 1 : 0);
            // 車輪は回したまま戻る（青の終わりまでなぞる続きは carry_front.cpp）。
            return LT_STOP_BLUE;
        }
    /* ---- 反射光（紙の目盛りに換算）。P項は換算した生の値を使う ---- */
    ref = normalize_ref(ctx.color_sensor.getReflection());

    /* ---- 白の中のショートカット ---- */
    {
        const int32_t cl = ctx.left_wheel.getCount();
        const int32_t cr = ctx.right_wheel.getCount();
        float sc_steer = 0.0F;
        int   sc_drive = 0;
        bool  sc_rejoined = false;
        bool  sc_lost_now = false;
        bool  use_sc;
        bool  sc_green;
        float step_mm;
        float heading;

        if (!sc_started) {
            /* 最初の周期: 使うかどうかを決める */
            const int edge_ok = req_edge == LEFT_EDGE;   /* L コースの向きの確認なので、選んだ縁ではなく req の縁で見る */
            sc_gyro_ready = ctx.imu.isReady() ? 1 : 0;
            sc_enabled    = (SC_ENABLE && edge_ok && sc_gyro_ready &&
                             (GENCHI_START_MODE == MODE_WHITE || GENCHI_START_MODE == MODE_GREEN)) ? 1 : 0;
            route_begin(sc, sc_enabled != 0);
            sc_prev_left  = cl;
            sc_prev_right = cr;
            sc_started    = 1;
        }

        /* MODE_GREEN（緑ショートカット）は逆向きに置いているので、近道が使えないとき
         * （ジャイロの準備ができていない など）にライントレースで走り出すと危ない → 動かずに止まる。 */
        if (GENCHI_START_MODE == MODE_GREEN && !sc_enabled) {
            ctx.left_wheel.setPower(0);
            ctx.right_wheel.setPower(0);
            rc_stop(ctx);
            rc_show(ctx, 'F');
            return LT_STOP_TIMEOUT;
        }

        /* この周期に進んだ距離[mm]（左右の平均。前進だけなので絶対値） */
        step_mm = fabsf((float)((cl - sc_prev_left) + (cr - sc_prev_right)) * 0.5F)
                * 3.14159265F * SC_WHEEL_DIAMETER_MM / 360.0F;
        sc_prev_left  = cl;
        sc_prev_right = cr;

        /* ジャイロ（時計回りが＋）。Rコースは左右反転して Lコースの地図で考える */
        heading = 0.0F;
        if (sc_enabled) {
            /* 止まっていても増えていく分の補正（genchi.h の J） */
            heading = (lt1_heading_deg() - initial_heading)
                    - (float)GENCHI_GYRO_DRIFT_X100 * 0.01F * (float)sc_ticks * 0.010F;
        }
        sc_ticks++;


        /* 緑の判定（緑は反射光が黒に近いので色で分ける。shortcut_config.h の GREEN_*） */
        {
            const int h = (int)current_color.h;
            const int sa = (int)current_color.s;
            sc_green = (h >= CFG_LT1_SC_GREEN_H_MIN && h <= CFG_LT1_SC_GREEN_H_MAX &&
                        sa >= CFG_LT1_SC_GREEN_S_MIN &&
                        ref >= CFG_LT1_SC_GREEN_REF_MIN && ref <= CFG_LT1_SC_GREEN_REF_MAX);
        }

        use_sc = route_step(sc, step_mm, heading, (int)ref, sc_green,
                            &sc_steer, &sc_drive, &sc_rejoined, &sc_lost_now);

        if (sc_rejoined) {
            /* 近道から線に戻った: PIDの状態を作り直す。速度は落とさない */
            prev_error_ready = 0;
            d_filtered       = 0.0F;
            integral         = 0.0F;
            prev_steering    = 0.0F;
            straight_count   = 0;
            is_straight      = 0;
            error_lpf        = 0.0F;
            abs_steering_lpf = 0.0F;
            base_speed_cmd   = BASE_SPEED;
            /* 線を見つけられずに戻したときは、見失い時の「操舵の保持」をせず
             * すぐにPIDで線へ向かわせる */
            lost_count = sc_lost_now ? (LOST_CONFIRM_COUNT + LOST_HOLD_MAX_COUNT) : 0;
        }

        if (use_sc) {
            const int si = (int)(sc_steer + ((sc_steer >= 0.0F) ? 0.5F : -0.5F));
            left_power  = sc_drive + si;
            right_power = sc_drive - si;
            if      (left_power  >  100) left_power  =  100;
            else if (left_power  < -100) left_power  = -100;
            if      (right_power >  100) right_power =  100;
            else if (right_power < -100) right_power = -100;
            /* 円弧の半径はどれも輪距の半分(58.5mm)より大きいので、内輪も常に前進する。 */
            ctx.left_wheel.setPower(left_power);
            ctx.right_wheel.setPower(right_power);
            tick();
            continue;
        }
    }

    if (edge == RIGHT_EDGE) {
        error = (float)TARGET_BRIGHTNESS - (float)ref;
    } else {
        error = (float)ref - (float)TARGET_BRIGHTNESS;
    }
    abs_error = (error < 0.0F) ? -error : error;

    /* ---- ライン見失い判定（連続 LOST_CONFIRM_COUNT 回で確定） ---- */
    if (ref >= WHITE_BRIGHTNESS - LOST_REF_MARGIN) {
        if (lost_count < LOST_CONFIRM_COUNT + LOST_HOLD_MAX_COUNT) {
            lost_count++; /* 上限で止める＝保持時間を過ぎたら通常PIDのまま */
        }
    } else {
        lost_count = 0;
    }

    if (lost_count >= LOST_CONFIRM_COUNT &&
        lost_count <  LOST_CONFIRM_COUNT + LOST_HOLD_MAX_COUNT) {
        /* 見失い中：直前のステアリングを維持して復帰を試みる */
        steering_f = prev_steering;

        /* PIDに戻ったとき古いprev_errorでD項が跳ねないようリセット */
        prev_error_ready = 0;
        d_filtered       = 0.0F;

        straight_count = 0;
        is_straight    = 0;
    } else {
        /* ---- 通常のPID計算 ---- */
        float p_term;
        float i_term;
        float d_term;

        if (!prev_error_ready) {
            /* 初回はD項が急に効かないよう、prev_errorを現在値で揃える */
            prev_error       = error;
            prev_error_ready = 1;
        }

        /* D項：誤差の変化速度（誤差/秒）を一次フィルタで平滑化 */
        d_filtered = D_FILTER_ALPHA * ((error - prev_error) / CONTROL_PERIOD_SEC)
                   + (1.0F - D_FILTER_ALPHA) * d_filtered;

        /* P項：誤差の大きさで傾き（ゲイン）を3段階に変える（つなぎ目は連続）
         *   |誤差| <= CENTER_ERROR      : 傾き KP_CENTER        （直線の中心付近：弱く）
         *   |誤差| <= CURVE_ERROR_START : 傾き KP               （通常）
         *   |誤差| >  CURVE_ERROR_START : 傾き KP + KP_CURVE    （カーブ：強く） */
        /* 平均した誤差（カーブ判定用）。揺れは打ち消し合い、カーブの片寄りだけが残る */
        error_lpf = CURVE_DETECT_ALPHA * error + (1.0F - CURVE_DETECT_ALPHA) * error_lpf;

        {
            float p_abs;
            float curve_weight = 1.0F;   /* カーブ用ゲインの効き具合（0〜1） */

            if (CURVE_DETECT_USE && abs_error < CURVE_FORCE_ERROR) {
                const float abs_lpf = (error_lpf < 0.0F) ? -error_lpf : error_lpf;
                curve_weight = (abs_lpf - CURVE_LPF_START) / (CURVE_LPF_FULL - CURVE_LPF_START);
                if      (curve_weight < 0.0F) curve_weight = 0.0F;
                else if (curve_weight > 1.0F) curve_weight = 1.0F;
            }

            if (abs_error <= CENTER_ERROR) {
                p_abs = KP_CENTER * abs_error;
            } else {
                p_abs = KP_CENTER * CENTER_ERROR + KP * (abs_error - CENTER_ERROR);
                if (abs_error > CURVE_ERROR_START) {
                    p_abs += KP_CURVE * curve_weight * (abs_error - CURVE_ERROR_START);
                }
            }
            p_term = (error >= 0.0F) ? p_abs : -p_abs;
        }
        i_term = KI * integral;
        d_term = KD * d_filtered;


        steering_f = p_term + i_term + d_term;

        /* I項の積分（次の周期から効く）
         * ・誤差が小さいときだけ積分（カーブの大きな誤差を溜めない）
         * ・ステアリングが上限に張り付いている方向には積分しない */
        if (abs_error <= I_ACTIVE_ERROR &&
            !(steering_f >=  100.0F && error > 0.0F) &&
            !(steering_f <= -100.0F && error < 0.0F)) {
            integral += error * CONTROL_PERIOD_SEC;
        }
        if (KI > 0.0F) {
            const float integral_limit = I_STEER_LIMIT / KI;
            if      (integral >  integral_limit) integral =  integral_limit;
            else if (integral < -integral_limit) integral = -integral_limit;
        } else {
            integral = 0.0F;
        }

        prev_error = error;

        /* ---- 直進判定（ヒステリシス付き） ----
         * CURVE_DETECT_USE=1 のときは平均した誤差で判定する
         * （直線の細かい揺れで直線判定が外れて減速するのを防ぐ） */
        {
        const float judge_error = CURVE_DETECT_USE
                                ? ((error_lpf < 0.0F) ? -error_lpf : error_lpf)
                                : abs_error;
        if (is_straight) {
            if (judge_error > STRAIGHT_EXIT_MARGIN) {
                is_straight    = 0;
                straight_count = 0;
            }
        } else {
            if (judge_error <= STRAIGHT_ENTER_MARGIN) {
                straight_count++;
                if (straight_count >= STRAIGHT_HOLD_COUNT) {
                    is_straight = 1;
                }
            } else {
                straight_count = 0;
            }
        }
        }
    }

    if      (steering_f >  100.0F) steering_f =  100.0F;
    else if (steering_f < -100.0F) steering_f = -100.0F;

    prev_steering = steering_f;
    steering      = (int16_t)steering_f;
    /* 直線と判定している間は、小さな操舵（LT1_STRAIGHT_STEER_DB 未満）を 0 にして、左右の車輪を
     *   両方 100 で走らせる（操舵があると内側の車輪が 100 − 2×操舵 に落ち、直線の細かい揺れの
     *   ぶんだけ遅くなる）。線から少し離れて操舵が大きくなったら直す。 */
    if (is_straight && fabsf(steering_f) < LT1_STRAIGHT_STEER_DB) steering = 0;

    /* ---- 目標ベース速度（直線はBASE_SPEED、カーブはステアリング量で減速） ----
     * ステアリングは周期ごとに細かく上下するので、そのまま速度に使うと
     * 速度まで細かく上下して「ぎこちない」走りになる。平均したステアリング量で減速量を決める。 */
    {
        const float abs_now = (steering_f < 0.0F) ? -steering_f : steering_f;
        abs_steering_lpf = SPEED_STEER_ALPHA * abs_now + (1.0F - SPEED_STEER_ALPHA) * abs_steering_lpf;
    }
    abs_steering = abs_steering_lpf;

    if (is_straight) {
        speed_ratio = 1.0F;
    } else {
        speed_ratio = 1.0F - (abs_steering / 100.0F) * SPEED_DROP_RATIO;
        if (speed_ratio < MIN_SPEED_RATIO) {
            speed_ratio = MIN_SPEED_RATIO;
        }
    }
    target_speed = (int)(BASE_SPEED * speed_ratio);

    /* ---- 加減速制限（速度の急変を外乱にしない） ---- */
    if (target_speed > base_speed_cmd + SPEED_UP_STEP) {
        base_speed_cmd += SPEED_UP_STEP;
    } else if (target_speed < base_speed_cmd - SPEED_DOWN_STEP) {
        base_speed_cmd -= SPEED_DOWN_STEP;
    } else {
        base_speed_cmd = target_speed;
    }
    base_speed_now = base_speed_cmd;

    /* ステアリング量に上限を食われないよう、base側を抑える
     * （片側だけ100%でクリップされると左右非対称になり、直線でも蛇行しやすい） */
    {
        int max_abs_steering = (steering >= 0) ? steering : -steering;
        int max_allowed_base = 100 - max_abs_steering;
        if (base_speed_now > max_allowed_base) {
            base_speed_now = max_allowed_base;
        }
        if (base_speed_now < 0) {
            base_speed_now = 0; /* 念のためのフェイルセーフ */
        }
    }

    /* ---- モーターへ出力 ---- */
    left_power  = base_speed_now + steering;
    right_power = base_speed_now - steering;

    if      (left_power  >  100) left_power  =  100;
    else if (left_power  < -100) left_power  = -100;
    if      (right_power >  100) right_power =  100;
    else if (right_power < -100) right_power = -100;

    ctx.left_wheel.setPower(left_power);
    ctx.right_wheel.setPower(right_power);


        tick();
    }
}