// ============================================================================
// carry_run.cpp — 運搬を走る（経路の段を順に実行し、最後に周回へ入る）
// ----------------------------------------------------------------------------
// 段の種類ごとの走り方:
//   TRANSIT / CONTACT … その場で向きを合わせてから直進（ETラリーと同じ直進制御）。
//                       格子の線の上では灰色の目印で位置を直す。
//   PUSH              … 円弧は操舵の比率を守って押す。運ぶ先の最後の直線は、
//                       負荷で当たりを見て止める（carry_load_detector.h）。
//   RELEASE / RELEASE_PIVOT … 下がりながらアームを上げ、その場旋回で抜ける。
//   LINE_CROSS_FIX / LINE_MARK_FIX … 縦の黒線を横切って x、縁をなぞって目印で y を直す。
//   CIRCLE_APPROACH / CIRCLE_RUN … 接線へ向いてから周回（circle_run.cpp）。
// 押し終わりでは、自己位置を経路の押し終わりの点へ寄せる（carry_plan.h の snap_pose_*）。
// 当日の手直し（carry_nudge.h）は、走り出す前に経路の目標点へ当てる。
// ============================================================================
#include "carry_run.h"
#include "carry_tracking.h"
#include "carry_line_fix.h"
#include "carry_yellow_fix.h"
#include "carry_gray_fix.h"
#include "carry_rally_fix.h"
#include "carry_nudge.h"
#include "carry_time.h"
#include "circle_run.h"
#include "et_drive.h"
#include "heading_pd.h"
#include "carry_load.h"
#include "carry_turn.h"
#include "carry_arm.h"
#include "rally_cross_control.h"
#include <cmath>
#include <cstdio>

namespace {
constexpr uint64_t RUN_LIMIT_US=CARRY_RUN_LIMIT_US;
// 原点（LAP の青帯の終わり）から、実際に止まった所までの距離 [mm]（carry_front が渡す）。
double entry_overrun_mm=0;
// 最後に掴みに行った段の様子。実機ではシリアルが見えないので表示に出す。
char   catch_gate='-';
double push_snap_last=0;
int    nudge_applied=0;     // 当日の手直しが何行効いたか
bool   push_on_contact=false;   // 最後の押しが「当たって」止まったか
double catch_lateral=0;
int    catch_grey=0,grey_applied_run=0,grey_applied_at_catch=0;
static CarryPlan plan;
char load_failure=0;
// stall_continue で走り続けたとき、何回失速したか／最初の失速はどこか。
int  stall_count=0;
char stall_first=0;
// 離脱のその場旋回が実際に何度回ったか（最初の1回）。表示に出す。
double pivot_meas_deg=-1.0, pivot_want_deg=-1.0;
// 実機の表示だけで「どこで止まったか」が分かるようにするための記録。
//   cur_* は今走っている段。止まった時点の値がそのまま原因の場所になる。
int  cur_step=-1, cur_gate=-1; char cur_kind='-';
int  fail_step=-1, fail_gate=-1; char fail_kind='-';
// 止まった瞬間の横ずれ(mm)。正=予定線より右（carry_tracking.h の cross）。
double cur_cross=0, fail_cross=0;
bool fail_recorded=false;
// 段の種類を1文字に落とす。表示は5x5の1文字ずつなので短くする。
char carry_kind_char(CarryKind k) {
    switch (k) {
    case CarryKind::TRANSIT:         return 'T';   // 空荷の移動
    case CarryKind::CONTACT:         return 'C';   // 掴みに行く
    case CarryKind::PUSH:            return 'P';   // 押す
    case CarryKind::RELEASE:         return 'R';   // 離す
    case CarryKind::LINE_CROSS_FIX:
    case CarryKind::LINE_MARK_FIX:   return 'L';   // 縦線での位置調整
    case CarryKind::RELEASE_PIVOT:   return 'V';   // 離脱のその場旋回
    case CarryKind::CIRCLE_APPROACH:
    case CarryKind::CIRCLE_RUN:      return 'O';   // 周回
    default:                         return 'E';
    }
}
void carry_note_failure() {
    if (fail_recorded) return;
    fail_recorded=true; fail_step=cur_step; fail_kind=cur_kind; fail_gate=cur_gate;
    fail_cross=cur_cross;
}
uint64_t pivot_deadline_us=0;
const char* gate_label(int gate) {
    return gate==0 ? "red" : (gate==1 ? "blue" : "yellow");
}
bool pivot_time_up(RobotContext& ctx) {
    return ctx.clock.now()>=pivot_deadline_us || !std::isfinite(dr_yaw_deg(ctx)) ||
        ctx.left_wheel.hasError() || ctx.right_wheel.hasError();
}
/* 離脱のその場旋回（移動の旋回 carry_turn とは別の、単純な制御）。両輪を逆に回し、
   出力 = KP × 残り角[度] を下限〜上限に収める。判定窓 release_pivot_tol_deg、周期 2ms。
   先行角の自己補正は持たず、判定窓に入るか時間が来たら、残り角があっても次へ進む
   （離脱の向きにそこまでの精度は要らず、残りは次の直進の方位 PD が吸収する）。 */
bool carry_release_pivot(RobotContext& ctx,const CarryConfig& config,
                         float heading,uint64_t run_start) {
    const float yaw0=dr_yaw_deg(ctx);
    const float first=dr_normalize_deg(heading-yaw0);
    if (pivot_want_deg<0) pivot_want_deg=std::fabs((double)first);
    if (std::fabs(first)<=(float)config.release_pivot_tol_deg) { rc_stop(ctx); return true; }
    const uint64_t start=ctx.clock.now();
    const uint64_t limit=(uint64_t)config.release_pivot_timeout_ms*1000ULL;
    bool reached=false;
    while (ctx.clock.now()-run_start<RUN_LIMIT_US) {
        const float yaw=dr_yaw_deg(ctx);
        if (!std::isfinite(yaw)) break;
        const float ae=dr_normalize_deg(heading-yaw);     // 残り角[度]
        if (std::fabs(ae)<=(float)config.release_pivot_tol_deg) { reached=true; break; }
        if (ctx.clock.now()-start>=limit) break;
        double pw=config.release_pivot_kp*(double)std::fabs(ae);
        if (pw>config.release_pivot_power)     pw=config.release_pivot_power;
        if (pw<config.release_pivot_power_min) pw=config.release_pivot_power_min;
        const int p=(int)std::lround(pw);
        const int d=(ae<0.0F) ? -1 : 1;                    // 毎周期、残り角の符号で決める
        ctx.left_wheel.setPower(-d*p);
        ctx.right_wheel.setPower(d*p);
        ctx.clock.sleep(2000);                             // TURN_POLL_INTERVAL_US
    }
    // 回転の慣性が残っているので、両輪を hold して止めてから次へ。
    rc_hold(ctx);
    if (config.release_pivot_settle_ms>0)
        ctx.clock.sleep((uint32_t)config.release_pivot_settle_ms*1000U);
    rc_hold(ctx);
    if (pivot_meas_deg<0)
        pivot_meas_deg=std::fabs((double)dr_normalize_deg(dr_yaw_deg(ctx)-yaw0));
    std::printf("Carry release pivot: want %.1f got %.1f deg, %s residual %.1f deg\n",
                (double)std::fabs(first),
                (double)std::fabs(dr_normalize_deg(dr_yaw_deg(ctx)-yaw0)),
                reached ? "reached" : "timeout",
                (double)dr_normalize_deg(heading-dr_yaw_deg(ctx)));
    return true;   // 残り角があっても次へ進む
}

bool carry_pivot(RobotContext& ctx,float heading,uint64_t run_start,
                 uint64_t until_us=RUN_LIMIT_US) {
    pivot_deadline_us=run_start+until_us;
    // 135度を超える旋回は半分に分けて2回で回る（誤差が±180をまたぐと符号が反転し、
    //   逆回りを始めてしまうため）。
    {
        const float err=dr_normalize_deg(heading-dr_yaw_deg(ctx));
        if (std::fabs(err)>135.0F) {
            const float half=dr_normalize_deg(dr_yaw_deg(ctx)+err*0.5F);
            std::printf("Carry pivot split: %.1f deg -> via %.1f\n",(double)err,(double)half);
            while (!pivot_time_up(ctx)) {
                if (ct_pivot(ctx,half,pivot_time_up,pivot_deadline_us)) break;
                if (pivot_time_up(ctx)) break;
                const uint64_t rem=pivot_deadline_us-ctx.clock.now();
                ctx.clock.sleep(rem<4000 ? rem : 4000);
            }
        }
    }
    while (!pivot_time_up(ctx)) {
        // 先行角の自己補正つきの旋回（carry_turn.cpp）。
        if (ct_pivot(ctx,heading,pivot_time_up,pivot_deadline_us)) return true;
        if (pivot_time_up(ctx)) break;
        std::printf("Carry pivot retry: continue heading correction, not a navigation F stop\n");
        const uint64_t remaining=pivot_deadline_us-ctx.clock.now();
        ctx.clock.sleep(remaining<4000 ? remaining : 4000);
    }
    load_failure=ctx.clock.now()>=pivot_deadline_us ? 'T' : 'V';
    rc_stop(ctx); return false;
}
void update_pose(RobotContext& ctx,CarryOdom& pose) {
    pose.update(ctx.left_wheel.getCount(),ctx.right_wheel.getCount(),
                dr_yaw_deg(ctx),CFG_WHEEL_DIAMETER_MM);
}
HeadingPdSpeeds release_output(HeadingPdSpeeds output,const CarryConfig& config,uint64_t elapsed_us) {
    const double peak=std::fmax(std::abs(output.left),std::abs(output.right));
    double scale=peak>config.release_wheel_limit ? config.release_wheel_limit/peak : 1;
    if (config.release_ramp_ms>0) {
        const double ramp=elapsed_us/(config.release_ramp_ms*1000.0);
        scale*=std::fmin(ramp,1.0);
    }
    // 左右を同じ割合で絞って、計画どおりの曲がり方を保つ。
    return {(int)std::lround(output.left*scale),(int)std::lround(output.right*scale)};
}

/* 押しの出力。heading_pd_speeds() は片輪が±100に当たると操舵量のほうを削って
   平均の速さを保つので、出力が高いほど曲がれなくなる。
     出力50 → 操舵の上限50 → 曲がれる最小半径 58mm
     出力70 → 操舵の上限30 → 曲がれる最小半径136mm
     出力80 → 操舵の上限20 → 曲がれる最小半径234mm
   押している間は逆に操舵の比率を守り、速さのほうを落とす。遅くはなるが、
   計画どおりの半径で曲がれる。 */
HeadingPdSpeeds push_transport_output(int power,float correction) {
    const int trim=(int)std::lround(correction);
    const int left=power-trim,right=power+trim;
    const int peak=std::abs(left)>std::abs(right) ? std::abs(left) : std::abs(right);
    if (peak>100) return {(int)std::lround(left*100.0/peak),
                          (int)std::lround(right*100.0/peak)};
    return {left,right};
}

struct ReleaseArmState {
    int32_t left=0,right=0,target=0;
    uint64_t ramp_start_us=0;
    bool raised=false;
    // 走りながら上げるときの回す向き。目標を通り越したら止めるだけにして、
    //   戻す向きには回さない（±3度の窓で符号を決めると、窓を通り越して振動する）。
    int dir=0;
};

bool prepare_gate_catch(RobotContext& ctx,const CarryConfig& config,CarryOdom& pose,
                        const CarryStep& step,int32_t arm_home,uint64_t run_start) {
    if (std::fabs(dr_normalize_deg(step.heading_deg-dr_yaw_deg(ctx)))>3 &&
        !carry_pivot(ctx,step.heading_deg,run_start)) {
        rc_stop(ctx);
        load_failure=ctx.clock.now()-run_start>=RUN_LIMIT_US ? 'T' : 'P';
        return false;
    }
    update_pose(ctx,pose);
    std::printf("Carry catch arm: gate=%d home=%ld target=%ld heading=%.1f\n",
                step.gate,(long)arm_home,(long)(arm_home+config.arm_carry_raise_deg),step.heading_deg);
    // すでに掴む高さにあるなら呼ばない。carry_move_arm は先頭で rc_stop するので、
    //   呼ぶだけで車輪が止まる（1つ前の段で前倒しした場合はここを飛ばす）。
    if (std::abs(arm_home+config.arm_carry_raise_deg-ctx.arm_motor.getCount())>3 &&
        !carry_move_arm(ctx,arm_home+config.arm_carry_raise_deg,config.arm_up_power,config,run_start)) {
        load_failure=ctx.clock.now()-run_start>=RUN_LIMIT_US ? 'T' : 'A';
        return false;
    }
    update_pose(ctx,pose);
    return true;
}

bool execute_step(RobotContext& ctx,const CarryConfig& config,CarryOdom& pose,
                  CarryPoint planned_start,double planned_heading,const CarryStep& step,
                  uint64_t run_start,uint64_t release_start_us,bool initial_return,bool gray_enabled,
                  uint64_t phase_until_us=0,bool* phase_ended=nullptr,
                  ReleaseArmState* release_arm=nullptr,bool brake_at_end=true,
                  int ramp_from=0,double ramp_offset_mm=0,int power_override=0);

bool join_vertical_line(RobotContext& ctx,const CarryConfig& config,CarryOdom& pose,
                     const CarryStep& step,uint64_t run_start) {
    const bool west=step.heading_deg<0;
    const double heading=west ? -90 : 90;
    const int power=config.right_line_join_power;
    const char* label="vertical line";
    const auto fail=[&]() {
        load_failure=ctx.clock.now()-run_start>=RUN_LIMIT_US ? 'T' : 'L';
        rc_stop(ctx); return false;
    };
    if (!carry_pivot(ctx,heading,run_start)) return fail();
    update_pose(ctx,pose);
    // 白→黒→白の読み方（CarryDangoFix）を、この線の位置で使う。
    static CarryConfig line_config;
    line_config=config;
    line_config.dango_x_mm=step.target.x;
    line_config.dango_max_width_mm=config.dango_max_width_mm;
    // 押したあとは自己位置がずれているので、推定の x ではなく色で線を探す。
    CarryDangoFix fix(line_config,west,false);
    HeadingPd pd{6.23F,0.0698F,0.03F,8};
    const uint64_t start=ctx.clock.now();
    uint64_t previous=start;
    // 残り時間を見ながら眠る。
    const auto nap=[&](uint64_t us) {
        const uint64_t elapsed=ctx.clock.now()-run_start;
        if (elapsed>=RUN_LIMIT_US) return false;
        const uint64_t rest=RUN_LIMIT_US-elapsed;
        ctx.clock.sleep(us<rest ? us : rest);
        return true;
    };
    // 黒を line_join_black_confirm 回続けて読んだら、その場で止める（止まる位置が
    //   速さに左右されない）。センサは車軸の sensor_forward_mm 前にあるので、そのまま
    //   旋回すると車軸が縁の手前に残り、旋回後にセンサが線から外れる。止めたあと、
    //   車軸を縁へ載せるぶんだけを距離制御で詰めてから返す。
    const bool edge_stop=config.line_join_stop_on_black;
    const double axle_target_x=step.target.x+config.post_red_edge_offset_mm;
    const double first_edge_x=step.target.x+(west ? config.post_red_edge_offset_mm
                                                  : -config.post_red_edge_offset_mm);
    int white_seen=0,dark_count=0;
    double first_dark_sensor_x=0;
    bool anchored=false;
    // 探す距離の上限。超えたら諦めて次の段へ（線が見つからないまま走り続けて
    //   コースの外へ出ないように）。
    const int32_t search_l=ctx.left_wheel.getCount(),search_r=ctx.right_wheel.getCount();
    while (ctx.clock.now()-run_start<RUN_LIMIT_US) {
        if (config.line_join_search_max_mm>0 &&
            rc_moved_mm(ctx,search_l,search_r)>config.line_join_search_max_mm) {
            rc_stop(ctx);
            std::printf("Carry %s join: no line within %.0f mm; give up and continue "
                        "(axle=(%.1f,%.1f))\n",label,config.line_join_search_max_mm,
                        pose.point.x,pose.point.y);
            load_failure='L';
            return config.never_stop;
        }
        const uint64_t now=ctx.clock.now();
        update_pose(ctx,pose);
        const int ref=ctx.color_sensor.getReflection();
        if (ref<0 || ref>100 || !std::isfinite(pose.yaw) ||
            !std::isfinite(pose.point.x) || !std::isfinite(pose.point.y)) return fail();
        int line_ref=ref;
        spikeapi::ColorSensor::HSV hsv{}; ctx.color_sensor.getHSV(hsv);
        if (!carry_gray_valid({ref,hsv.h,hsv.s,hsv.v})) return fail();
        // 押したあとは高さが不確かなので、線の上の色円で横切ることもある。色円は黒として扱う。
        const bool colour=hsv.s>=45 && hsv.v>=15 &&
            (hsv.h<=20 || hsv.h>=340 || (hsv.h>=35 && hsv.h<=75) ||
             (hsv.h>=80 && hsv.h<=170) || (hsv.h>=180 && hsv.h<=260));
        if (colour) line_ref=config.dango_dark_max_reflection;
        const double sensor_x=pose.point.x+config.sensor_forward_mm*
            std::sin(pose.yaw*3.141592653589793/180.0);
        if (edge_stop) {
            const bool aligned=std::fabs(dr_normalize_deg(heading-pose.yaw))<=15;
            // 色円の上は縁が線の中心からずれるので、黒だけを縁として採る。
            //   色円で横切ったときは下の fix（渡り切って幅から中心）が拾う。
            if (ref>=config.dango_white_min_reflection && white_seen<config.dango_confirm_count)
                ++white_seen;
            if (aligned && white_seen>=config.dango_confirm_count && !colour &&
                ref<=config.dango_dark_max_reflection) {
                if (dark_count==0) first_dark_sensor_x=sensor_x;
                if (++dark_count>=config.line_join_black_confirm) {
                    rc_stop(ctx);
                    if (!nap((uint64_t)CFG_LINE_JOIN_SETTLE_MS*1000)) return fail();
                    update_pose(ctx,pose);
                    // 最初に黒くなった所がこちら側の縁。そこで x を直す。
                    const double shift=first_edge_x-first_dark_sensor_x;
                    pose.point.x+=shift;
                    std::printf("Carry %s edge stop: black at sensor x=%.1f -> edge %.1f "
                                "shift=%+.1f mm; axle=(%.1f,%.1f)\n",
                                label,first_dark_sensor_x,first_edge_x,shift,
                                pose.point.x,pose.point.y);
                    anchored=true;
                    break;
                }
            } else {
                dark_count=0;
            }
        }
        const bool was_done=fix.done();
        if (!fix.done() && std::fabs(dr_normalize_deg(heading-pose.yaw))>15)
            fix.reset(); // 斜めに横切ったときは使わない（向きを直しながら読み直す）
        else
            fix.update(pose,line_ref);
        if (fix.failed()) {
            std::printf("Carry %s join retry: %s\n",label,fix.error);
            fix.reset();
        }
        if (!was_done && fix.done()) {
            pd.reset();
            std::printf("Carry %s X anchor: centre=%.1f width=%.1f shift=%+.1f mm\n",
                        label,step.target.x,fix.width_mm,fix.correction_mm);
        }
        // センサは車軸より前にあるので、車軸が縁に着くまで進む。止める先は、なぞるときに
        //   狙う縁にそろえる（色の丸の上を横切ると幅が80mmになり、幅/2 では手前で止まる）。
        const double stop_x=axle_target_x;
        if (fix.done() && (west ? pose.point.x<=stop_x : pose.point.x>=stop_x)) {
            rc_stop(ctx);
            return true;
        }
        const float trim=pd.update(dr_normalize_deg(heading-pose.yaw),(now-previous)/1000000.0F);
        previous=now;
        // 線の近くでは速度を落とす。黒で止めるときの制動距離を短くする。
        const int run_power=(edge_stop &&
            std::fabs(sensor_x-step.target.x)<=config.line_join_slow_window_mm) ?
            config.line_join_near_power : power;
        const auto output=heading_pd_speeds(run_power,run_power,trim);
        ctx.left_wheel.setPower(output.left); ctx.right_wheel.setPower(output.right);
        const uint64_t remaining=RUN_LIMIT_US-(now-run_start);
        ctx.clock.sleep(remaining<4000 ? remaining : 4000);
    }
    if (anchored) {
        // 車軸を線の縁へ載せるぶんだけ詰める。制動で既に越えていれば何もしない。
        HeadingPd creep{6.23F,0.0698F,0.03F,8};
        uint64_t prev=ctx.clock.now();
        const double need=west ? pose.point.x-axle_target_x : axle_target_x-pose.point.x;
        // 進まなくなったら諦めてそこで止める（出力が足りなくても止まり続けない）。
        //   詰める距離はセンサの前出し量ぶんなので、その2倍で頭打ちにする。
        const double creep_max=2*config.sensor_forward_mm+10;
        const int32_t creep_l=ctx.left_wheel.getCount(),creep_r=ctx.right_wheel.getCount();
        double progress=0; uint64_t progress_at=ctx.clock.now();
        while (ctx.clock.now()-run_start<RUN_LIMIT_US) {
            const uint64_t now=ctx.clock.now();
            update_pose(ctx,pose);
            if (!std::isfinite(pose.yaw) || !std::isfinite(pose.point.x)) return fail();
            const double moved=rc_moved_mm(ctx,creep_l,creep_r);
            if (moved>=creep_max) {
                std::printf("Carry %s creep: stopped at the %.0f mm cap\n",label,creep_max);
                break;
            }
            if (moved>=progress+1.0) { progress=moved; progress_at=now; }
            else if (now-progress_at>=600000) {
                std::printf("Carry %s creep: no progress in 0.6 s, stop here (%.1f of %.1f mm)\n",
                            label,moved,need);
                break;
            }
            const double rest=west ? pose.point.x-axle_target_x : axle_target_x-pose.point.x;
            if (rest<=0) break;
            const double u=config.line_join_creep_decel_mm>0 ?
                std::fmin(1.0,rest/config.line_join_creep_decel_mm) : 1.0;
            // 詰めるのは40mmほどなので、速い巡航出力まで上げない。
            const int top=config.line_join_near_power>config.line_join_creep_power ?
                config.line_join_near_power : config.line_join_creep_power;
            const int p=(int)std::lround(config.line_join_creep_power+
                (top-config.line_join_creep_power)*u*u*(3-2*u));
            const float trim=creep.update(dr_normalize_deg(heading-pose.yaw),
                                          (now-prev)/1000000.0F);
            prev=now;
            const auto output=heading_pd_speeds(p,p,trim);
            ctx.left_wheel.setPower(output.left); ctx.right_wheel.setPower(output.right);
            if (!nap(4000)) break;
        }
        rc_hold(ctx);
        if (!nap((uint64_t)CFG_LINE_JOIN_SETTLE_MS*1000)) return fail();
        update_pose(ctx,pose);
        std::printf("Carry %s join done: creep %.1f mm to the edge; axle=(%.1f,%.1f) "
                    "target x=%.1f\n",label,need,pose.point.x,pose.point.y,axle_target_x);
        return true;
    }
    std::printf("Carry %s join failed: overall 120-second deadline\n",label);
    return fail();
}











/* ----------------------------------------------------------------------------
   縦の黒線の縁をなぞって走り、線の上の目印（団子線の色の丸 / 右の黒線の青の帯）で
   y を取る。step.target = (線の x, 目印の y)。走る向きは step.heading_deg
   （180=上 / 0=下）。どちらの向きでもよい。
   直前の LINE_CROSS_FIX で線を横切って縁に止まっているので、縁の PID で線に沿える。
   目印は線より太い（丸 直径80mm / 帯 高さ100mm、線の幅は約20mm）ので、縁をなぞって
   いれば必ず踏む。
   ---------------------------------------------------------------------------- */
bool follow_line_mark(RobotContext& ctx,const CarryConfig& config,CarryOdom& pose,
                      const CarryStep& step,uint64_t run_start) {
    // 計画が決めた向き（180=上 / 0=下）。どちらでも目印は踏める。
    const float heading=(float)step.heading_deg;
    const bool up=std::fabs(step.heading_deg)>90.0;
    const double sgn=up ? 1.0 : -1.0;   // 線へ寄せる向きの符号（走る向きで反転）
    if (!carry_pivot(ctx,heading,run_start)) { rc_stop(ctx); return false; }
    update_pose(ctx,pose);
    rc_show(ctx,'L');
    std::printf("Carry line mark: line_x=%.1f mark_y=%.1f heading=%.0f power=%d\n",
                step.target.x,step.target.y,(double)heading,config.post_red_fix_power);
    HeadingPd pd{6.23F,0.0698F,0.03F,20.0F};
    // 位置の窓は使わない。横切った直後で Y はまだ信用できないため、
    // 「最初に見えた色」をこの目印とみなす。計画側が、目印の手前から走り出し、
    // 途中に別の目印が無いことを保証する。
    CarryYellowFix mark(config,step.target.y,false,true);
    const uint64_t start=ctx.clock.now();
    uint64_t previous=start;
    float previous_error=0,filtered_steer=0;
    bool pid_ready=false,on_colour=false;
    int clear_count=0;
    double traced_x_mm=0; int traced_n=0;   // 縁で直した x の合計（ログ用）
    while (ctx.clock.now()-run_start<RUN_LIMIT_US) {
        update_pose(ctx,pose);
        if (!std::isfinite(pose.yaw) || !std::isfinite(pose.point.x) ||
            !std::isfinite(pose.point.y)) { load_failure='V'; break; }
        if (mark.done() && (up ? pose.point.y<=step.target.y+3
                               : pose.point.y>=step.target.y-3)) {
            rc_stop(ctx);
            std::printf("Carry line mark complete: axle=(%.1f,%.1f) Y fix=%+.1f mm; "
                        "edge trace X fix=%+.1f mm over %d samples\n",
                        pose.point.x,pose.point.y,mark.correction_mm,traced_x_mm,traced_n);
            return true;
        }
        // 目印が見つからないまま行き過ぎたら、補正なしで切り上げる（走行は続ける）。
        if (!mark.done() &&
            (up ? pose.point.y<step.target.y-config.line_fix_cross_offset_mm
                : pose.point.y>step.target.y+config.line_fix_cross_offset_mm)) {
            rc_stop(ctx);
            std::printf("Carry line mark MISSING: no colour seen; continue without the Y fix\n");
            return true;
        }
        spikeapi::ColorSensor::HSV hsv{};
        ctx.color_sensor.getHSV(hsv);
        const CarryGrayReading reading{ctx.color_sensor.getReflection(),hsv.h,hsv.s,hsv.v};
        if (!carry_gray_valid(reading)) { load_failure='L'; break; }
        // 色円・青帯のどれでも拾う（線の上に乗っている色はこれしかない）。
        const bool colour=hsv.s>=45 && hsv.v>=15 &&
            (hsv.h<=20 || hsv.h>=340 || (hsv.h>=35 && hsv.h<=75) ||
             (hsv.h>=80 && hsv.h<=170) || (hsv.h>=180 && hsv.h<=260));
        if (!mark.done()) {
            mark.update(pose,colour,reading.reflection);
            if (mark.error) mark.reset();
            else if (mark.done())
                std::printf("Carry line mark Y fix: centre=%.1f width=%.1f shift=%+.1f axle_y=%.1f\n",
                            mark.observed_center_y,mark.width_mm,mark.correction_mm,pose.point.y);
        }
        if (colour) { on_colour=true; clear_count=0; }
        else if (on_colour && ++clear_count>=3) on_colour=false;
        const uint64_t now=ctx.clock.now();
        float correction;
        // 線の縁の x。狙いにも、自己位置を直すのにも使う。
        const double edge=step.target.x+config.post_red_edge_offset_mm;
        if (on_colour || reading.reflection>=config.dango_white_min_reflection ||
            std::fabs(dr_normalize_deg(heading-(float)pose.yaw))>25) {
            // 色や白の上では縁が読めないので、横切って分かっている線の x へ戻る向きを狙う。
            //   寄せる向きの符号は走る向きで反転する（上へ走るか下へ走るかで、左右が逆）。
            const double lateral=pose.point.x-edge;
            const double angle=sgn*std::fmax(-12.0,std::fmin(12.0,
                std::atan2(lateral,140.0)*180/3.141592653589793));
            correction=pd.update(dr_normalize_deg(heading+(float)angle-dr_yaw_deg(ctx)),
                                 (now-previous)/1000000.0F);
            pid_ready=false; filtered_steer=0;
        } else {
            // 縁が読めている＝センサは線の縁にいる。自己位置の x をそこへ寄せる
            //   （寄せないと、色の丸に乗ったときに、ずれた x で戻る向きを計算して斜めに逸れる）。
            //   センサは車軸の sensor_forward_mm 前にあるので、その分戻す。
            if (config.line_fix_trace_x_gain>0.0) {
                const double sx=edge-config.sensor_forward_mm*
                    std::sin((double)pose.yaw*3.141592653589793/180.0);
                const double d=(sx-pose.point.x)*config.line_fix_trace_x_gain;
                pose.point.x+=d; traced_x_mm+=d; ++traced_n;
            }
            // 縁のPIDも同じ。進む向きが逆なら車輪のトリムの向きも逆。
            const float error=CFG_LINE_TARGET_BRIGHTNESS-reading.reflection;
            if (!pid_ready) { previous_error=error; pid_ready=true; }
            const float steer=0.45F*error+2.5F*(error-previous_error);
            previous_error=error;
            filtered_steer+=0.35F*(steer-filtered_steer);
            correction=-(float)sgn*std::fmax(-20.0F,std::fmin(20.0F,filtered_steer));
            pd.reset();
        }
        previous=now;
        const auto output=heading_pd_speeds(config.post_red_fix_power,
                                            config.post_red_fix_power,correction);
        ctx.left_wheel.setPower(output.left); ctx.right_wheel.setPower(output.right);
        const uint64_t remaining=RUN_LIMIT_US-(now-run_start);
        ctx.clock.sleep(remaining<4000 ? remaining : 4000);
    }
    if (ctx.clock.now()-run_start>=RUN_LIMIT_US) load_failure='T';
    std::printf("Carry line mark stopped: sensor fault or overall deadline\n");
    rc_stop(ctx);
    return false;
}

bool execute_step(RobotContext& ctx,const CarryConfig& config,CarryOdom& pose,
                  CarryPoint planned_start,double planned_heading,
                  const CarryStep& step,uint64_t run_start,uint64_t release_start_us=0,
                  bool initial_return=false,bool gray_enabled=false,
                  uint64_t phase_until_us,bool* phase_ended,ReleaseArmState* release_arm,
                  bool brake_at_end,int ramp_from,double ramp_offset_mm,int power_override) {
    if (phase_ended) *phase_ended=false;
    const auto time_to_leave=[&]() {
        if (phase_until_us==0 || ctx.clock.now()-run_start<phase_until_us) return false;
        if (phase_ended) *phase_ended=true;
        rc_stop(ctx);
        return true;
    };
    if (time_to_leave()) return false;
    if (step.kind==CarryKind::RELEASE_PIVOT) {
        // 離脱のその場旋回。直前の後退で上げ切れていなければ、ここで上げる。
        //   旋回のために止まっているので、余分な停止は増えない。
        if (release_arm && !release_arm->raised) {
            if (!carry_move_arm(ctx,release_arm->target,config.arm_up_power,
                                config,run_start)) {
                load_failure=ctx.clock.now()-run_start>=RUN_LIMIT_US ? 'T' : 'A';
                return false;
            }
            release_arm->raised=true;
            release_arm->ramp_start_us=ctx.clock.now();
            update_pose(ctx,pose);
        }
        // 離脱専用の旋回。窓を広く取り、近づいたら出力を落として止める。
        carry_release_pivot(ctx,config,step.heading_deg,run_start);
        if (ctx.clock.now()-run_start>=RUN_LIMIT_US) {
            rc_stop(ctx); load_failure='T'; return false;
        }
        rc_stop(ctx); update_pose(ctx,pose); return true;
    }
    if (step.kind==CarryKind::LINE_CROSS_FIX)
        return join_vertical_line(ctx,config,pose,step,run_start);
    if (step.kind==CarryKind::LINE_MARK_FIX)
        return follow_line_mark(ctx,config,pose,step,run_start);
    // 空荷の移動と掴みに行く段は、走り出す前にその場で向きを合わせる。
    const bool free=step.kind==CarryKind::TRANSIT || step.kind==CarryKind::CONTACT;
    const bool navigation=free && step.kind!=CarryKind::CONTACT;
    if (ctx.clock.now()-run_start>=RUN_LIMIT_US) return false;
    if (free && std::fabs(dr_normalize_deg(step.heading_deg-dr_yaw_deg(ctx)))>3) {
        const bool turned=carry_pivot(ctx,step.heading_deg,run_start,
                                      phase_until_us>0 ? phase_until_us : RUN_LIMIT_US);
        update_pose(ctx,pose);
        if (!turned) { time_to_leave(); return false; }
    }
    int power=config.transit_power;
    if (initial_return) power=config.initial_return_power;
    if (step.kind==CarryKind::PUSH) power=config.push_power;
    int last_left_power=0,last_right_power=0;   // ct_brake に渡す「直前の出力」
    // 止まる押し（運ぶ先で止める最後の直線）は、負荷で当たりを見て止める。
    const bool load_push=config.placement_load_enabled && step.kind==CarryKind::PUSH &&
        step.stop && !step.reverse;
    const bool push_until_contact=load_push && config.placement_load_until_contact;
    // 負荷の基準は、押す長さから決めた段付きの出力で学習する:
    //   速く押す → auto_load_decel_mm で学習の出力へ落とす → auto_load_learn_mm で基準を学習
    const bool staged_load=load_push;
    const double push_len=carry_distance(planned_start,step.target);
    const double load_decel_mm=config.auto_load_decel_mm;
    const double load_fast_mm=
        std::fmax(0.0,push_len-config.auto_load_decel_mm-config.auto_load_learn_mm);
    const int load_contact_power=config.auto_load_contact_power;
    if (load_push) power=config.placement_load_power;
    if (step.kind==CarryKind::CONTACT) power=config.contact_power;
    if (step.kind==CarryKind::RELEASE) power=config.release_power;
    // 呼び出し元からの出力指定（団子線を出る短い直線など）。
    if (power_override>0) power=power_override;
    if (step.reverse) power=-power;
    const double length=carry_distance(planned_start,step.target);
    const bool fix_dango=carry_crosses_dango(config,planned_start,step);
    CarryDangoFix line_fix(config,step.target.x<planned_start.x);
    const bool curve=step.kind==CarryKind::PUSH || step.kind==CarryKind::RELEASE;
    const double angle=curve ? std::remainder(step.heading_deg-planned_heading,360.0) : 0;
    const double signed_length=step.reverse ? -length : length;
    const double curvature=length>0.01 ? angle*3.141592653589793/(180*signed_length) : 0;
    const double feedforward=power*config.wheel_tread_mm*0.5*curvature;
    HeadingPd pd{6.23F,0.0698F,0.03F,load_push ? (float)config.placement_load_steering_limit : 35.0F};
    // 空荷の直進はラリーと同じ制御で走る（目標の向きのずれは小さく、操舵の上限は出力に比例）。
    // 後退のときは基準の向きを180度回す（carry_track_error の target_heading と同じ約束）。
    const bool guided=free;
    const double nominal_heading=carry_heading(planned_start,step.target)+
        (step.reverse ? 180.0 : 0.0);
    RallyCrossGuide straight_guide(nominal_heading,pose.yaw);
    if (guided) pd.correction_limit=18.5F*std::abs(power)/99.0F;
    if (step.kind==CarryKind::PUSH) push_on_contact=false;
    carry_load::Detector load_detector;
    // 格子の線（250mm ごと）に沿った空荷の移動では、灰色の目印を踏んだときに位置を直す。
    CarryRallyFix rally_fix(config);
    const bool horizontal=std::fabs(step.target.y-planned_start.y)<0.01;
    const bool vertical=std::fabs(step.target.x-planned_start.x)<0.01;
    const double line=horizontal ? planned_start.y : planned_start.x;
    const bool measuring=gray_enabled && step.kind==CarryKind::TRANSIT &&
        (horizontal || vertical) && line>=0 && line<=4*config.pitch_mm &&
        std::fabs(std::remainder(line,config.pitch_mm))<1;
    const auto report_grey=[&]() {
        // 灰色の目印を踏めたかを段ごとに残す。entered=0 なら、センサが目印の上を通っていない。
        if (!measuring) return;
        grey_applied_run+=rally_fix.applied;
        std::printf("Carry rally grey summary: line=%.0f entered=%d applied=%d chord_rejected=%d association_rejected=%d axle=(%.1f,%.1f)\n",
            line,rally_fix.entered,rally_fix.applied,rally_fix.chord_rejected,
            rally_fix.association_rejected,pose.point.x,pose.point.y);
    };
    const uint64_t start=ctx.clock.now();
    // 立ち上がりの傾き制限に使う今の共通出力。前の段から止まらずに流れ込んだときに
    //   急減速しないよう、今の車輪の速さから始める。
    double speed_mag=0;
    {
        const double full=(double)rc_pct_to_dps(100);
        if (full>1.0) {
            const double now_dps=0.5*(std::fabs((double)ctx.left_wheel.getSpeed())+
                                      std::fabs((double)ctx.right_wheel.getSpeed()));
            speed_mag=std::fmin(100.0,100.0*now_dps/full);
        }
    }
    uint64_t last_load_log=start;
    uint64_t load_learning_start=start;
    bool load_learning_started=!staged_load;
    const int32_t load_start_left=ctx.left_wheel.getCount(),load_start_right=ctx.right_wheel.getCount();
    if (load_push) {
        load_failure=0;
        std::printf("Carry load placement: gate=%d power=%d nominal=%.1f mm window=%.1f mm extra_limit=%.1f mm\n",
            step.gate,power,length,config.placement_load_window_mm,config.placement_load_extra_limit_mm);
        if (push_until_contact)
            std::printf("Carry load placement: distance cap/acceptance window DISABLED; load stop with cross <=25 mm, fault/120s limits retained\n");
        std::printf("Carry load heading: steering_limit=+/- %d, heading-error stop DISABLED, cross_guard=65 mm\n",
                    config.placement_load_steering_limit);
        if (staged_load)
            std::printf("Carry %s power: %d for %.1f mm, ramp %.1f mm to %d, THEN settle/learn load at that power\n",
                        gate_label(step.gate),config.placement_load_power,
                        load_fast_mm,load_decel_mm,load_contact_power);
    }
    if (release_start_us==0) release_start_us=start;
    uint64_t previous=start,progress_at=start;
    CarryPoint progress_point=pose.point;
    const bool releasing=step.kind==CarryKind::RELEASE;
    // 運ぶ先で止める押し以外は、横ずれが残っていても次の段で取り返せるので、
    //   ずれで打ち切らない（円弧の途中の一時的なずれで走りごと失敗にしない）。
    const bool recoverable_motion=navigation ||
        (step.kind==CarryKind::PUSH && !load_push);
    // 離す段は遅くても続ける（全体の時間の上限は効く）。
    const uint64_t local_limit=push_until_contact || releasing || navigation ? RUN_LIMIT_US :
        (uint64_t)(2000000+carry_distance(planned_start,step.target)*60000);
    uint64_t arm_pause_us=0;
    while (ctx.clock.now()-run_start<RUN_LIMIT_US && ctx.clock.now()-start-arm_pause_us<local_limit) {
        const uint64_t now=ctx.clock.now();
        update_pose(ctx,pose);
        if (!std::isfinite(pose.point.x) || !std::isfinite(pose.point.y) || !std::isfinite(pose.yaw)) {
            load_failure='V'; rc_stop(ctx); return false;
        }
        if (time_to_leave()) { report_grey(); return false; }
        // 離すときは、下がりながらアームを上げる（車輪を止めない）。
        if (step.kind==CarryKind::RELEASE && release_arm && !release_arm->raised) {
            const int32_t cnt=ctx.arm_motor.getCount();
            if (release_arm->dir==0)
                release_arm->dir = release_arm->target>=cnt ? 1 : -1;
            // 目標に届いた（通り越した）ら止める。戻す向きには回さない。
            const bool done = release_arm->dir>0 ? (cnt>=release_arm->target-3)
                                                 : (cnt<=release_arm->target+3);
            if (done) {
                ctx.arm_motor.hold(); release_arm->raised=true;
                release_arm->ramp_start_us=now;
                std::printf("Carry release: arm reached %ld while moving\n",(long)cnt);
            } else {
                ctx.arm_motor.setPower(release_arm->dir>0 ? config.arm_up_power
                                                          : -config.arm_up_power);
            }
        }
        if (measuring) {
            spikeapi::ColorSensor::HSV hsv{};
            ctx.color_sensor.getHSV(hsv);
            const CarryGrayReading reading{ctx.color_sensor.getReflection(),hsv.h,hsv.s,hsv.v};
            if (!carry_gray_valid(reading)) break;
            const int previous_applied=rally_fix.applied;
            rally_fix.update(pose,true,carry_is_gray(reading));
            if (rally_fix.applied!=previous_applied)
                std::printf("Carry rally grey: marker=(%.1f,%.1f) chord=%.1f raw=%.1f along=%.1f lateral=%.1f shift=(%.1f,%.1f)\n",
                    rally_fix.last_marker.x,rally_fix.last_marker.y,rally_fix.last.chord,
                    rally_fix.last.raw_along,rally_fix.last.along,rally_fix.last.lateral,
                    rally_fix.last.delta.x,rally_fix.last.delta.y);
        }
        if (fix_dango && !line_fix.done()) {
            line_fix.update(pose,ctx.color_sensor.getReflection());
            if (line_fix.failed()) {
                std::printf("Carry dango fix failed: %s\n",line_fix.error);
                break;
            }
            if (line_fix.done())
                std::printf("Carry dango fix: center=%.1f width=%.1f shift_x=%.1f axle_x=%.1f\n",
                    line_fix.observed_center_x,line_fix.width_mm,line_fix.correction_mm,pose.point.x);
        }
        const CarryTrackError error=carry_track_error(planned_start,step.target,pose.point,step.reverse);
        cur_cross=error.cross;
        if (load_push) {
            const float load_yaw=dr_yaw_deg(ctx);
            if (!std::isfinite(load_yaw) ||
                !std::isfinite(error.remaining) || !std::isfinite(error.cross)) {
                load_failure='4';
                std::printf("Carry load placement: invalid heading/tracking measurement\n"); break;
            }
            const double wheel_travel=rc_moved_mm(ctx,load_start_left,load_start_right);
            if (!push_until_contact && wheel_travel>=length+config.placement_load_extra_limit_mm) {
                load_failure='2';
                std::printf("Carry load placement: NO CONTACT by distance limit %.1f mm; abort placement\n",
                            wheel_travel); break;
            }
            if (staged_load) {
                // 出力を変えないとき（placement_load_power と同じ）は、減速に
                //   距離を使う意味がない。学習をすぐ始める。
                const double ramp_mm=(load_contact_power==config.placement_load_power)
                                     ? 0.0 : load_decel_mm;
                const double progress=load_learning_started ? 1.0 :
                    (ramp_mm<=0.01 ? (wheel_travel>=load_fast_mm ? 1.0 : 0.0)
                                   : std::fmax(0.0,std::fmin(1.0,
                                        (wheel_travel-load_fast_mm)/ramp_mm)));
                power=(int)std::lround(config.placement_load_power+
                    progress*(load_contact_power-config.placement_load_power));
                if (!load_learning_started && progress>=1) {
                    load_learning_started=true;
                    load_learning_start=now;
                    std::printf("Carry %s load learning starts: travel=%.1f mm power=%d; settle=%lu ms\n",
                                gate_label(step.gate),wheel_travel,power,
                                (unsigned long)(carry_load::WARMUP_US/1000));
                }
            }
            carry_load::Reading reading{};
            if (!carry_read_push_load(ctx,reading)) {
                load_failure='5';
                std::printf("Carry load placement: motor measurement API error\n"); break;
            }
            const auto previous_load_phase=load_detector.phase;
            const bool accept_load_position=(push_until_contact || error.remaining<=config.placement_load_window_mm) &&
                std::fabs(error.cross)<=25;
            // 速く押している間・減速中の負荷は、基準の学習に入れない。
            if (load_learning_started)
                load_detector.update(now-load_learning_start,reading,accept_load_position,staged_load);
            if (load_detector.phase==carry_load::Phase::FAILED) {
                load_failure='1';
                std::printf("Carry load placement: baseline/measurement failure\n"); break;
            }
            if (now-last_load_log>=50000 || load_detector.phase!=previous_load_phase) {
                std::printf("Carry load: gate=%d power=%d t=%lu remain=%.1f speed=(%.0f,%.0f) load=(%.0f,%.0f) base_speed=(%.1f,%.1f) base_load=(%.1f,%.1f) phase=%d mask=%u\n",
                    step.gate,power,(unsigned long)((now-start)/1000),error.remaining,
                    reading.left_speed,reading.right_speed,reading.left_load,reading.right_load,
                    load_detector.base_speed[0],load_detector.base_speed[1],
                    load_detector.base_load[0],load_detector.base_load[1],
                    (int)load_detector.phase,load_detector.hit_mask);
                last_load_log=now;
            }
            if (load_detector.phase==carry_load::Phase::CONTACT) {
                rc_stop(ctx);
                if (!accept_load_position) {
                    load_failure='3';
                    std::printf("Carry load placement F3: remaining=%+.1f mm cross=%+.1f mm until_contact=%d; rejected load position\n",
                                error.remaining,error.cross,push_until_contact);
                    return false;
                }
                rc_show(ctx,'Q');
                push_on_contact=true;
                std::printf("Carry load placement Q: gate=%d mode=%s remaining=%+.1f mm axle=(%.1f,%.1f)\n",
                            step.gate,load_detector.load_only_contact ? "sustained_load" : "load_and_slowdown",
                            error.remaining,pose.point.x,pose.point.y);
                return true;
            }
        }
        {
        // 離す段の時間切れ。進めなくなっても必ず次へ進む（離す段は行き過ぎ・失速の
        //   判定が効かないので、これが無いと抜けられない）。
        if (releasing && config.release_step_timeout_ms>0 &&
            now-start >= (uint64_t)config.release_step_timeout_ms*1000ULL) {
            rc_stop(ctx);
            std::printf("Carry release step timeout: remaining=%+.1f mm\n",error.remaining);
            report_grey();
            return true;
        }
        // 離す段の行き過ぎの上限。ここで止めて次へ進む（失敗にはしない）。
        if (releasing && std::isfinite(error.remaining) &&
            error.remaining < -config.release_extra_limit_mm) {
            rc_stop(ctx);
            std::printf("Carry release overrun: remaining=%+.1f mm; stop and continue\n",
                        error.remaining);
            report_grey();
            return true;
        }
        const bool over=!push_until_contact &&
            error.remaining<-(load_push ? config.placement_load_extra_limit_mm+20 : 40);
        const bool off=std::fabs(error.cross)>65;
        if (!releasing && !navigation && (over || off)) {
            load_failure=off ? '7' : '9';
            carry_note_failure();
            std::printf("Carry tracking limit: kind=%s gate=%d along=%.1f cross=%.1f\n",
                        carry_kind_name(step.kind),step.gate,error.remaining,error.cross);
            break;
        }
        }
        // 離す段では横ずれを見ない（ゲートから離れるための動きで、位置のずれはこのあとの
        //   位置調整で取り直す）。
        if (!load_push && error.remaining<=3 &&
            (recoverable_motion || releasing || std::fabs(error.cross)<=25)) {
            if (fix_dango && !line_fix.done()) {
                break;   // 団子線を横切る段なのに線を読めなかった
            } else {
                if (step.stop && brake_at_end) {
                    // 直前の出力から smoothstep で 0 へ落としてから止める（いきなり止めると
                    //   前のめりになり、通り過ぎる量が増える）。brake_at_end=false のときは
                    //   止めずに次の段へ流す。
                    if (step.kind!=CarryKind::RELEASE)
                        ct_brake(ctx,last_left_power,last_right_power);
                    else rc_stop(ctx);
                }
                report_grey();
                return true;
            }
        }
        if (carry_distance(progress_point,pose.point)>=2) {
            progress_at=now; progress_point=pose.point;
        } else if (!releasing && !recoverable_motion && now-progress_at>1200000) {
            // 動けなくなった段の種類を、表示の1文字で分かるように分ける。
            //     C=掴みに行く途中 / 8=押している最中 / 6=離脱 / E=その他
            const char why = step.kind==CarryKind::CONTACT ? 'C' :
                             step.kind==CarryKind::PUSH ? '8' :
                             step.kind==CarryKind::RELEASE ? '6' : 'E';
            std::printf("Carry drive stalled: kind=%s gate=%d remain=%.1f cross=%.1f\n",
                        carry_kind_name(step.kind),step.gate,error.remaining,error.cross);
            // stall_continue: 止めずにこの段だけ諦めて次へ進む。
            if (config.stall_continue) {
                if (stall_count<99) stall_count++;
                if (stall_first==0) { stall_first=why; carry_note_failure(); }
                rc_stop(ctx);
                report_grey();
                return true;
            }
            load_failure = why;
            break;
        }
        const float dt=(now-previous)/1000000.0F;
        previous=now;
        double target_heading=error.target_heading;
        if (guided) {
            straight_guide.cross_left_mm=error.cross;
            target_heading=straight_guide.update(0,pose.yaw,dt,(now-start)/1000000.0);
        } else if (curve && length>0.01) {
            double progress=1-error.remaining/length;
            if (progress<0) progress=0;
            if (progress>1) progress=1;
            const double chord=carry_heading(planned_start,step.target)+(step.reverse ? 180 : 0);
            target_heading=planned_heading+progress*angle+
                std::remainder(error.target_heading-chord,360.0);
        }
        // 離す間は操舵を弱める（ゲートから離れるだけなので精密な追従は要らず、出力が低いと
        //   わずかな向きの誤差で大きく振られる）。
        const float steer_cap=(releasing && config.release_steer_limit>0)
                              ? (float)config.release_steer_limit : 1e9F;
        const float correction=feedforward+
            pd.update(dr_normalize_deg(target_heading-dr_yaw_deg(ctx)),dt);
        // 止まる段は、最後の approach_decel_mm で approach_ratio 倍まで落として行き過ぎを
        //   減らす（運ぶ先の押し・離すは自分の出力の決め方を持つので除く）。
        float correction_c = correction >  steer_cap ?  steer_cap :
                                  (correction < -steer_cap ? -steer_cap : correction);
        int drive_power=power;
        // brake_at_end=false の段は止まらないので、手前で落とす必要がない。
        //   掴み終わりは出力を保ったまま押しへ入る。
        if (!load_push && step.stop && brake_at_end && config.approach_decel_mm>0.01 &&
            step.kind!=CarryKind::RELEASE && std::isfinite(error.remaining)) {
            const double u=std::fmin(1.0,std::fmax(0.0,error.remaining/config.approach_decel_mm));
            const double ease=u*u*(3-2*u);
            const double scale=config.approach_ratio+(1-config.approach_ratio)*ease;
            drive_power=(int)std::lround(power*scale);
        }
        // 掴みから止まらずに入った押しは、掴みの出力から押しの出力へ走りながら上げる。
        if (ramp_from>0 && !load_push && step.kind==CarryKind::PUSH &&
            config.push_rampup_mm>0.01) {
            // 引き上げは段をまたいで続く。ramp_offset_mm は、掴み終わりから
            //   この段の開始までに押した距離（呼び出し側が積む）。
            const double moved=ramp_offset_mm+
                std::fabs(rc_moved_mm(ctx,load_start_left,load_start_right));
            double k=moved/config.push_rampup_mm;
            if (k<0) k=0;
            if (k>1) k=1;
            drive_power=(int)std::lround(ramp_from+k*(drive_power-ramp_from));
        }
        // 立ち上がりの傾きを制限する（旋回直後にいきなり巡航出力にすると、残っている
        //   向きのずれで大きく振られる）。減速側は制限しない。
        if (guided && config.straight_accel_pct_per_10ms>0.01) {
            const double lim=config.straight_accel_pct_per_10ms*(double)dt*100.0;
            double mag=std::fabs((double)drive_power);
            if (mag>speed_mag+lim) mag=speed_mag+lim;
            speed_mag=mag;
            drive_power=(int)std::lround(drive_power<0 ? -mag : mag);
        }
        // 操舵の上限は今の速さに比例させる（一定だと、走り出しと止まる直前に舵が強すぎて
        //   ジグザグになる）。
        if (guided && config.straight_trim_follows_speed) {
            const float lim=18.5F*(float)std::abs(drive_power)/99.0F;
            if (correction_c> lim) correction_c= lim;
            if (correction_c<-lim) correction_c=-lim;
        }
        // 押しは操舵の比率を守る（上の push_transport_output を参照）。
        HeadingPdSpeeds output=
            (step.kind==CarryKind::PUSH && !step.reverse)
                ? push_transport_output(drive_power,correction_c)
                : heading_pd_speeds(drive_power,drive_power,correction_c);
        if (step.kind==CarryKind::RELEASE)
            output=release_output(output,config,
                now-(release_arm ? release_arm->ramp_start_us : release_start_us));
        ctx.left_wheel.setPower(output.left);
        ctx.right_wheel.setPower(output.right);
        last_left_power=output.left; last_right_power=output.right;
        const uint64_t elapsed=ctx.clock.now()-run_start;
        const uint64_t deadline=phase_until_us>0 ? phase_until_us : RUN_LIMIT_US;
        const uint64_t remaining=elapsed<deadline ? deadline-elapsed : 0;
        const uint64_t period=load_push ? carry_load::POLL_US : 4000;
        ctx.clock.sleep(remaining<period ? remaining : period);
    }
    rc_stop(ctx);
    if (load_push && load_failure==0)
        load_failure=ctx.clock.now()-run_start>=RUN_LIMIT_US ? 'T' : '9';
    if (step.kind==CarryKind::RELEASE && load_failure==0)
        load_failure=ctx.clock.now()-run_start>=RUN_LIMIT_US ? 'T' : 'R';
    report_grey();
    return false;
}

}

void carry_set_entry_overrun(double mm) { entry_overrun_mm=mm; }
char carry_failure_detail() { return load_failure; }
int  carry_stall_count() { return stall_count; }
int  carry_pivot_measured_deg() { return pivot_meas_deg<0 ? -1 : (int)(pivot_meas_deg+0.5); }
int  carry_pivot_wanted_deg()   { return pivot_want_deg<0 ? -1 : (int)(pivot_want_deg+0.5); }
char carry_stall_first() { return stall_first; }
int  carry_failure_step() { carry_note_failure(); return fail_step; }
char carry_failure_kind() { carry_note_failure(); return fail_kind; }
int  carry_failure_gate() { carry_note_failure(); return fail_gate; }
char   carry_catch_gate() { return catch_gate; }
double carry_push_snap_mm() { return push_snap_last; }
int    carry_nudge_applied() { return nudge_applied; }
bool   carry_push_on_contact() { return push_on_contact; }
double carry_catch_lateral_mm() { return catch_lateral; }
int    carry_catch_grey_count() { return catch_grey; }
double carry_failure_cross() { carry_note_failure(); return fail_cross; }

bool carry_run(RobotContext& ctx,const CarryConfig& config,uint64_t run_start_us) {
    load_failure=0; stall_count=0; stall_first=0;
    pivot_meas_deg=-1.0; pivot_want_deg=-1.0;
    cur_step=-1; cur_gate=-1; cur_kind='-'; cur_cross=0;
    fail_step=-1; fail_gate=-1; fail_kind='-'; fail_cross=0; fail_recorded=false;
    catch_gate='-'; catch_lateral=0; catch_grey=0; push_snap_last=0; push_on_contact=false;
    grey_applied_run=0; grey_applied_at_catch=0;
    const double yaw=dr_yaw_deg(ctx);
    // 原点は「青帯の終わりを見た場所」。そこから止まるまでに進んだぶんを
    //   足して、いまセンサがどこに居るかにする（entry_overrun_mm）。
    const CarryPoint entry_fwd=carry_direction(yaw);
    const CarryPoint entry_now=carry_add(config.entry_sensor,
        carry_scale(entry_fwd,entry_overrun_mm));
    const CarryPoint axle=carry_add(entry_now,
        carry_scale(entry_fwd,-config.sensor_forward_mm));
    CarryOdom pose{axle,ctx.left_wheel.getCount(),ctx.right_wheel.getCount(),yaw};
    std::printf("Carry configured origin: blue edge=(%.1f,%.1f) + overrun %.1f mm -> sensor=(%.1f,%.1f) "
                "axle=(%.1f,%.1f) yaw=%.1f\n",
        config.entry_sensor.x,config.entry_sensor.y,entry_overrun_mm,
        entry_now.x,entry_now.y,axle.x,axle.y,yaw);
    ct_reset();
    rc_show(ctx,'P');
    if (!carry_build_plan(config,pose.point,plan)) {
        std::printf("Carry plan rejected: %s\n",plan.error); rc_stop(ctx); return false;
    }
    // 当日の手直し（carry_nudge.h）。段の目標点をまとめて平行移動する。
    //   ここで経路そのものを書き換えるので、押し終わりの自己位置合わせや
    //   離脱・次の段の始点も、ずらした位置で一貫して動く。向きは変えない。
    nudge_applied=0;
    for (int k=0;k<CARRY_NUDGE_COUNT;++k) {
        const CarryNudge& nd=CARRY_NUDGES[k];
        if (nd.dx==0 && nd.dy==0) continue;
        const int to=nd.to<0 ? plan.count-1 : nd.to;
        bool used=false;
        for (int i=nd.from;i<=to && i<plan.count;++i) {
            if (i<0) continue;
            CarryStep& st=plan.steps[i];
            // ramp なら from〜to の間で 0→満額へ。to で満額になる。
            const double f=nd.ramp ? (double)(i-nd.from+1)/(double)(to-nd.from+1) : 1.0;
            const double ddx=nd.dx*f, ddy=nd.dy*f;
            st.target.x+=ddx; st.target.y+=ddy; used=true;
            if (st.kind==CarryKind::CIRCLE_RUN) {
                plan.circle_center.x+=ddx; plan.circle_center.y+=ddy;
                plan.circle_entry.x+=ddx;  plan.circle_entry.y+=ddy;
            }
        }
        if (used) {
            ++nudge_applied;
            std::printf("Carry nudge: steps %d..%d shifted by (%+.1f,%+.1f) mm%s\n",
                        nd.from,to,nd.dx,nd.dy,nd.ramp ? " (ramped from 0)" : "");
        }
    }
    std::printf("Carry route: %d steps; load placement=%d; gate pose itself is NOT measured\n",
                plan.count,config.placement_load_enabled);
    CarryPoint planned_start=pose.point;
    double planned_heading=yaw;
    // 移動中の灰色の補正は、スタート直後は効かせる（ライントレースで入ってくるので
    // 自己位置は確か）。ゲートを押すと横ずれが乗るので止め、縦線の目印で直したら戻す。
    bool gray_transit_enabled=true;
    const int32_t arm_home=ctx.arm_motor.getCount();
    bool arm_pre_raised=false;   // 掴む段の前にアームを上げ済みか
    bool prev_braked=true;       // 直前の段の終わりで止まったか
    bool   ramping=false;        // 掴みの出力から押しの出力へ引き上げ中か
    double ramp_travelled_mm=0;  // その引き上げで既に押した距離
    // 離すときの出力の立ち上げは段をまたいで共有し、アームを上げたあとにやり直す。
    uint64_t release_start_us=0;
    ReleaseArmState release_arm;
    // 経路と同じく、作業用の写しは main タスクの 4KB のスタックに置かない。
    static CarryConfig circle_config;
    circle_config=config;
    CarryPoint release_shift{0,0};
    // 部分走行（試験用）。経路の一部だけを走らせて動きを見る。
    //   機体は「段 from の1つ前の段の終わり」に置く前提で、自己位置と向きを
    //   そこに合わせてから走り出す。ジャイロは起動時の向きが基準なので、
    //   通常のスタート向きで電源を入れてから運んで置くこと。
    int i_from=0, i_to=plan.count-1;
    if (config.partial_from>=0) {
        i_from=config.partial_from<plan.count ? config.partial_from : plan.count-1;
        if (config.partial_to>=0 && config.partial_to<plan.count) i_to=config.partial_to;
        if (i_to<i_from) i_to=i_from;
        if (i_from>0) {
            pose.point=plan.steps[i_from-1].target;
            planned_start=pose.point;
            planned_heading=plan.steps[i_from-1].heading_deg;
        }
        std::printf("Carry PARTIAL run: steps %d..%d of %d; place the robot at "
                    "(%.1f,%.1f) heading %.1f deg (boot facing the normal start)\n",
                    i_from,i_to,plan.count,pose.point.x,pose.point.y,planned_heading);
    }
    for (int i=i_from;i<=i_to;++i) {
        const auto& s=plan.steps[i];
        cur_step=i; cur_kind=carry_kind_char(s.kind); cur_gate=s.gate;
        if (s.kind==CarryKind::CIRCLE_APPROACH) {
            // 周回円の中心・半径・向きは経路が持っている。ここでは接線の向きへ回るだけ。
            rc_stop(ctx); update_pose(ctx,pose);
            circle_config.circle_radius_mm=plan.circle_radius_mm;
            // 向く先は、決めた入口の向きではなく、いま居る場所での円の接線（円周に沿って
            //   ずれていても、その場所から正しく入れる）。
            const double appr_dir=plan.circle_increasing ? -1.0 : 1.0;
            const double appr_arm=carry_heading(plan.circle_center,pose.point);
            const double appr_tangent=appr_dir<0 ? appr_arm-90 : appr_arm+90;
            std::printf("Carry auto circle: center=(%.1f,%.1f) radius=%.1f %s entry=(%.1f,%.1f) "
                        "yaw %.1f -> tangent here %.1f (planned entry heading %.1f); axle=(%.1f,%.1f) "
                        "to centre %.1f\n",
                        plan.circle_center.x,plan.circle_center.y,plan.circle_radius_mm,
                        plan.circle_increasing ? "right(yaw-)" : "left(yaw+)",
                        plan.circle_entry.x,plan.circle_entry.y,
                        pose.yaw,appr_tangent,plan.circle_entry_heading_deg,
                        pose.point.x,pose.point.y,
                        carry_distance(pose.point,plan.circle_center));
            if (!carry_pivot(ctx,(float)appr_tangent,run_start_us)) {
                load_failure='P'; carry_note_failure();
                std::printf("Carry %d: circle approach pivot failed\n",i);
                if (!config.never_stop) return false;
                if (stall_count<99) stall_count++;
                if (stall_first==0) stall_first='P';   // never_stop: 打ち切らずにこの段を諦めて次へ
            }
            update_pose(ctx,pose);
            planned_start=s.target; planned_heading=s.heading_deg;
            continue;
        }
        if (s.kind==CarryKind::CIRCLE_RUN) {
            const bool success=carry_circle_run(ctx,circle_config,plan,pose,run_start_us);
            if (!success) {
                load_failure=carry_circle_failure_detail();
                carry_note_failure();
                if (stall_count<99) stall_count++;
                if (stall_first==0) stall_first=load_failure ? load_failure : 'O';
            }
            // 周回は最後の段。never_stop のときは「走り切った」として返す
            //   （失敗の内容は表示とログに残る）。
            return success || config.never_stop;
        }
        if (s.kind==CarryKind::PUSH)                gray_transit_enabled=false;
        else if (s.kind==CarryKind::LINE_MARK_FIX)  gray_transit_enabled=true;
        // 離脱は RELEASE と RELEASE_PIVOT が交互に並ぶ。旋回の段を間に挟むたびに
        //   release_arm を作り直すと、アームの状態も出力の立ち上げもやり直しになる。
        if (s.kind==CarryKind::RELEASE &&
            (i==0 || (plan.steps[i-1].kind!=CarryKind::RELEASE &&
                      plan.steps[i-1].kind!=CarryKind::RELEASE_PIVOT))) {
            rc_stop(ctx);
            release_start_us=ctx.clock.now();
            release_arm={ctx.left_wheel.getCount(),ctx.right_wheel.getCount(),
                         arm_home+config.arm_raise_deg,release_start_us,false};
            std::printf("Carry release: first %.1f mm at carry arm height, then arm up and remaining reverse\n",
                        config.release_before_arm_mm);
        }
        rc_show(ctx,s.gate==0 ? 'R' : (s.gate==1 ? 'B' : (s.gate==2 ? 'Y' : 'C')));
        if (i==0 || s.kind!=plan.steps[i-1].kind || s.stop)
            std::printf("Carry %d: %s gate=%d (%.1f,%.1f) yaw=%.1f reverse=%d\n",
                i,carry_kind_name(s.kind),s.gate,s.target.x,s.target.y,s.heading_deg,s.reverse);
        CarryStep execution_step=s;
        CarryPoint execution_start=planned_start;
        bool skip_step=false;
        if (s.kind==CarryKind::RELEASE) {
            execution_step.target=carry_add(s.target,release_shift);
            execution_start=carry_add(planned_start,release_shift);
        } else if (s.kind==CarryKind::TRANSIT && i>0 &&
                   (plan.steps[i-1].kind==CarryKind::RELEASE ||
                    plan.steps[i-1].kind==CarryKind::RELEASE_PIVOT)) {
            // 計画の離脱の終点ではなく、実際にいる所から出発する。
            execution_start=pose.point;
            // この段は、押しの誤差でずれた機体を計画上の点（周回の入口など）へ戻すための
            //   もの。すでにその点にいるときは向きが雑音になる（意味のない大旋回が入る）ので、
            //   段ごと飛ばす。
            const double to_target=carry_distance(pose.point,s.target);
            if (to_target<config.transit_skip_mm) {
                skip_step=true;
                std::printf("Carry %d: already %.1f mm from the target; skip this step "
                            "(no pivot, keep yaw %.1f)\n",i,to_target,pose.yaw);
            } else {
                execution_step.heading_deg=carry_heading(pose.point,s.target);
            }
        }
        // この段の終わりで止めるか。止めるのは「次の段で向きを変える」ときと、
        //   止まったままでしか始められない段の前だけ。それ以外は流す。
        bool brake_at_end=true;
        // 直前が掴みで、そこで止まらなかったなら、押しは掴みの出力から始める。
        if (s.kind==CarryKind::PUSH && i>0 &&
            plan.steps[i-1].kind==CarryKind::CONTACT && !prev_braked &&
            config.flow_between_steps) {
            ramping=true; ramp_travelled_mm=0;     // 掴みから流れ込んだ
        } else if (s.kind!=CarryKind::PUSH) {
            ramping=false;
        }
        const bool flowed_from_catch=ramping && s.kind==CarryKind::PUSH;
        if (config.flow_between_steps && s.stop && i+1<plan.count) {
            const auto& nx=plan.steps[i+1];
            const double dh=std::fabs(dr_normalize_deg(nx.heading_deg-s.heading_deg));
            // その場旋回が入るのは execute_step が free とみなす段だけ。
            // 押し(PUSH)や離し(RELEASE)は free ではないので旋回しない。
            const bool next_free=
                nx.kind==CarryKind::TRANSIT || nx.kind==CarryKind::CONTACT ||
                nx.kind==CarryKind::CIRCLE_APPROACH;
            // 止まった状態から始める段（掴み・位置調整・周回・離脱）の前では止める。
            const bool next_special=
                nx.kind==CarryKind::CONTACT ||
                nx.kind==CarryKind::LINE_CROSS_FIX || nx.kind==CarryKind::LINE_MARK_FIX ||
                nx.kind==CarryKind::CIRCLE_APPROACH || nx.kind==CarryKind::CIRCLE_RUN ||
                nx.kind==CarryKind::RELEASE || nx.kind==CarryKind::RELEASE_PIVOT;
            // 前進と後退の切り替えも、止まらずには向きを変えられない。
            if ((!next_free || dh<=3.0) && nx.reverse==s.reverse && !next_special)
                brake_at_end=false;
        }
        // アームを上げる動作は車輪を止めるので、掴む段の1つ前の段の始めに前倒しする
        //   （掴む直前に上げると、掴みへ向かう直線の途中で止まってしまう）。
        if (i+1<plan.count &&
            plan.steps[i+1].kind==CarryKind::CONTACT && s.kind!=CarryKind::CONTACT &&
            !arm_pre_raised) {
            if (!carry_move_arm(ctx,arm_home+config.arm_carry_raise_deg,
                                config.arm_up_power,config,run_start_us)) {
                load_failure=ctx.clock.now()-run_start_us>=RUN_LIMIT_US ? 'T' : 'A';
                carry_note_failure();
                std::printf("Carry %d: pre-raise of the arm failed\n",i);
                if (!config.never_stop) return false;
                if (stall_count<99) stall_count++;
                if (stall_first==0) stall_first='A';   // never_stop: 打ち切らずにこの段を諦めて次へ
            }
            arm_pre_raised=true;
            update_pose(ctx,pose);
        }
        if (s.kind==CarryKind::CONTACT && s.gate>=0 && s.gate<3 &&
            !prepare_gate_catch(ctx,config,pose,execution_step,arm_home,run_start_us)) {
            carry_note_failure();
            std::printf("Carry %d: gate catch preparation failed\n",i);
            if (!config.never_stop) return false;
            if (stall_count<99) stall_count++;
            if (stall_first==0) stall_first='C';       // never_stop: 打ち切らずにこの段を諦めて次へ
        }
        if (s.kind==CarryKind::CONTACT) {
            arm_pre_raised=false;
            // 掴みに行く直前の状態を残す。掴める横ずれの許容は
            //   (アームの間 - 支柱の太さ)/2 しかないので、ここで自己位置が
            //   どれだけ計画からずれているかが分かれば原因を追える。
            //   lateral が許容に近いときは、その前の位置合わせを疑う。
            const CarryPoint cf=carry_direction(s.heading_deg);
            const CarryPoint cn={-cf.y,cf.x};
            const CarryPoint d={pose.point.x-execution_step.target.x,
                                pose.point.y-execution_step.target.y};
            const double tol=config.arm_gap_mm/2-config.post_radius_mm;
            catch_gate=s.gate==0 ? 'R' : s.gate==1 ? 'B' : 'Y';
            catch_lateral=d.x*cn.x+d.y*cn.y;
            catch_grey=grey_applied_run-grey_applied_at_catch;
            grey_applied_at_catch=grey_applied_run;
            std::printf("Carry catch check: gate=%d axle=(%.1f,%.1f) planned=(%.1f,%.1f) "
                        "remaining %.1f mm, lateral %+.1f mm (catch tolerance +-%.1f mm); "
                        "grey marks used on the way=%d\n",
                        s.gate,pose.point.x,pose.point.y,
                        execution_step.target.x,execution_step.target.y,
                        -(d.x*cf.x+d.y*cf.y),catch_lateral,tol,catch_grey);
        }
        // 縦線の目印を読み終えた直後の短い直線（線を出て格子の行へ）は、位置調整と同じ
        //   出力のまま出る（巡航出力に跳ね上がると、短い段では減速が間に合わず格子の行を
        //   行き過ぎ、次の横移動で灰色の目印を外す）。
        const int exit_power=(s.kind==CarryKind::TRANSIT && i>0 &&
            (plan.steps[i-1].kind==CarryKind::LINE_MARK_FIX ||
             plan.steps[i-1].kind==CarryKind::LINE_CROSS_FIX)) ?
            config.post_red_fix_power : 0;
        if (!skip_step &&
            !execute_step(ctx,config,pose,execution_start,planned_heading,execution_step,run_start_us,release_start_us,
                          i==0,gray_transit_enabled,0,nullptr,
                          (s.kind==CarryKind::RELEASE ||
                           s.kind==CarryKind::RELEASE_PIVOT) ? &release_arm : nullptr,
                          brake_at_end,
                          flowed_from_catch ? config.contact_power : 0,
                          ramp_travelled_mm,exit_power)) {
            if (load_failure==0)
                load_failure=ctx.clock.now()-run_start_us>=RUN_LIMIT_US ? 'T' :
                    (s.kind==CarryKind::RELEASE ? 'R' : 'M');
            std::printf("Carry step failed %d actual=(%.1f,%.1f)\n",i,pose.point.x,pose.point.y);
            carry_note_failure();
            rc_stop(ctx);
            if (!config.never_stop) return false;       // never_stop: 打ち切らずにこの段を諦めて次へ
            if (stall_count<99) stall_count++;
            if (stall_first==0) stall_first=load_failure ? load_failure : 'M';
            std::printf("Carry %d abandoned; never_stop: continue with the next step\n",i);
        }
        prev_braked=brake_at_end;
        if (ramping && s.kind==CarryKind::PUSH) {
            ramp_travelled_mm+=carry_distance(planned_start,s.target);
            if (ramp_travelled_mm>=config.push_rampup_mm) ramping=false;
        }
        if (s.kind==CarryKind::PUSH && s.stop) {
            release_shift={pose.point.x-s.target.x,pose.point.y-s.target.y};
            std::printf("Carry placement release shift=(%+.1f,%+.1f) mm; CHECK actual gate alignment\n",
                        release_shift.x,release_shift.y);
            // 支柱は車軸の contact_forward_mm 前に固定されているので、このずれはそのまま
            //   機体から見たゲートのずれ。自己位置を押し終わりの点へ寄せれば、機体から見て
            //   ゲートは経路どおりの位置に来る（周回はこの座標でゲートをくぐる）。向きは触らない。
            if (config.snap_pose_after_push) {
                // 向きがずれていても、掴んでいた支柱が経路の位置に来るように合わせる。
                //   支柱 = 車軸 + cf·前方。向きは実測を使うので、その分だけ
                //   車軸の合わせ先をずらす（向き3度のずれで 3.7mm の差）。
                const CarryPoint fwd_now=carry_direction(pose.yaw);
                const CarryPoint fwd_plan=carry_direction(s.heading_deg);
                const CarryPoint full={
                    s.target.x+config.contact_forward_mm*(fwd_plan.x-fwd_now.x),
                    s.target.y+config.contact_forward_mm*(fwd_plan.y-fwd_now.y)};
                // どれだけ寄せるか。止まり方で分ける。
                //   当たって止まった（接触検知）なら、ゲートは当て台に突き当たって
                //   設計どおりの位置にある。つまり機体も設計どおりの位置にいる
                //   はずで、ずれはオドメトリの誤差。全部合わせるのが正しい。
                //   当たらずに距離で終わったときは、ゲートが本当に届いていない
                //   可能性があるので、他の2つと誤差を分け合う。
                double k=push_on_contact ? 1.0 : config.snap_pose_fraction;
                if (!(k>=0)) k=0;
                if (k>1) k=1;
                const CarryPoint snapped={pose.point.x+k*(full.x-pose.point.x),
                                          pose.point.y+k*(full.y-pose.point.y)};
                const double gap=carry_distance(pose.point,full);
                push_snap_last=gap;
                std::printf("Carry placement: push ended %s, %.1f mm from the plan; snap %.0f%% "
                            "(%.1f,%.1f) -> (%.1f,%.1f) [plan target (%.1f,%.1f), yaw %.1f vs "
                            "planned %.1f = %+.1f deg]; the rest is shared with the other gates\n",
                            push_on_contact ? "on contact" : "by distance (no contact)",
                            gap,k*100,pose.point.x,pose.point.y,snapped.x,snapped.y,
                            s.target.x,s.target.y,pose.yaw,s.heading_deg,
                            dr_normalize_deg((float)(pose.yaw-s.heading_deg)));
                pose.point=snapped;
                release_shift=carry_scale(release_shift,1.0-k);
            }
        }
        // 離脱は RELEASE と RELEASE_PIVOT が並ぶ。アームを下げるのは、その並びの最後の段の
        //   あと（途中で下げると、上げた前端で作った経路と当たり判定が合わない）。センサは
        //   アームを上げたままでは床を読めないので、下げてから位置調整に入る。
        const bool escaping = (s.kind==CarryKind::RELEASE ||
                               s.kind==CarryKind::RELEASE_PIVOT);
        if (escaping &&
            (i+1==plan.count || (plan.steps[i+1].kind!=CarryKind::RELEASE &&
                                 plan.steps[i+1].kind!=CarryKind::RELEASE_PIVOT))) {
            // 自動配置では「このあと掴むゲートがもう無い」＝最後の離脱。
            bool more_catches=false;
            for (int j=i+1;j<plan.count;++j)
                if (plan.steps[j].kind==CarryKind::CONTACT) { more_catches=true; break; }
            if (!more_catches) {
                planned_start=s.target; planned_heading=s.heading_deg;
                continue; // 周回へ入るまでアームは上げたまま
            }
            std::printf("Carry arm down after %s release: home=%ld deg\n",
                        gate_label(s.gate),(long)arm_home);
            if (!carry_move_arm(ctx,arm_home,config.arm_down_power,config,run_start_us)) {
                load_failure=ctx.clock.now()-run_start_us>=RUN_LIMIT_US ? 'T' : 'A';
                return false;
            }
            if (s.gate==0) gray_transit_enabled=false;
        }
        planned_start=s.target;
        planned_heading=s.heading_deg;
    }
    rc_hold(ctx);
    std::printf("Carry route complete\n");
    return true;
}
