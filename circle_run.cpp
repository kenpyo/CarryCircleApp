// ============================================================================
// circle_run.cpp — 集めたゲートのまわりを周回する（止めるまで回り続ける）
// ----------------------------------------------------------------------------
// 走らせ方:
//   ・走り出し（circle_start_speed_ms）は両輪とも速度指令。静止摩擦で外輪が
//     出遅れると、内輪だけが進んで内側へ切れ込むため。
//   ・そのあと外輪を出力固定（circle_outer_power）へ移す（circle_handover_* で
//     なめらかに上げる）。内輪は「測った外輪の速度 × 内外の比」で速度指令する。
//     外輪の速度はランプの形から circle_lead_ms 先を見込んで、内輪の遅れを打ち消す。
//   ・内外の比は、狙う曲率と実効輪距から出す。実効輪距は、速度が落ち着いて
//     いる間だけ「(外輪−内輪)の速さ ÷ 回転の速さ」で測って更新する。
//   ・狙う曲率には、計画の円の中心からの半径方向のずれと、円から離れていく速さを
//     足し、ずれを1周以内に消す（circle_fb_*。carry_plan.h の解説を参照）。
// 周回は止めずに続ける。120 秒の打ち切りもここでは効かせない（止めるのは人）。
// ============================================================================
#include "circle_run.h"
#include "circle_motion.h"
#include "carry_time.h"
#include "et_drive.h"
#include <cmath>
#include <cstdio>

namespace {
constexpr uint64_t POLL_US=4000,STALL_US=1500000,RAMP_US=600000;
constexpr uint64_t ANGLE_WINDOW_US=1000000,MAX_YAW_GAP_US=200000;
char circle_failure=0;
double laps_done=0;     // 実際に回れた周回数（ジャイロ）
double plan_gap_mm=0;   // 入った所から引いた円の中心と、計画の中心との差（自己位置の誤差）
void update(RobotContext& ctx,CarryOdom& pose) {
    pose.update(ctx.left_wheel.getCount(),ctx.right_wheel.getCount(),
        dr_yaw_deg(ctx),CFG_WHEEL_DIAMETER_MM);
}
// 車輪がどちらも 1.5 秒以上止まっていないか。
struct ProgressWatch {
    int32_t left,right;
    uint64_t left_at,right_at;
    bool ok(RobotContext& ctx) {
        const int32_t l=ctx.left_wheel.getCount(),r=ctx.right_wheel.getCount();
        const uint64_t now=ctx.clock.now();
        if (std::fabs((double)l-left)>=2) { left=l; left_at=now; }
        if (std::fabs((double)r-right)>=2) { right=r; right_at=now; }
        return now-left_at<STALL_US && now-right_at<STALL_US;
    }
};
}

char carry_circle_failure_detail() { return circle_failure; }
double carry_circle_plan_gap_mm() { return plan_gap_mm; }
double carry_circle_laps_done() { return laps_done; }

bool carry_circle_run(RobotContext& ctx,const CarryConfig& c,const CarryPlan& route,
                      CarryOdom& pose,uint64_t run_start) {
    circle_failure=0; plan_gap_mm=0; laps_done=0;
    const auto fail=[&](const char* reason,char detail) {
        rc_stop(ctx);
        circle_failure=detail;
        std::printf("Carry circle stopped: F%c %s elapsed=%.3f\n",detail,reason,
            (ctx.clock.now()-run_start)/1000000.0);
        return false;
    };
    update(ctx,pose);
    // 半径と回る向きは経路から。向きは「yaw が増えるほうなら +1」。
    const double radius=circle_radius(c,route),dir=circle_dir(route);
    // 入る位置は「円からの半径方向のずれ」と「接線からの向きのずれ」で確かめる。
    // 円周に沿ったずれは、どこから入っても同じ円を回るだけなので問わない。
    const double to_center=carry_distance(pose.point,route.circle_center);
    const double radial_mm=to_center-radius;
    const double arm_deg=carry_heading(route.circle_center,pose.point);
    const double tangent_deg=dir<0 ? arm_deg-90 : arm_deg+90;   // dir<0 は中心が右
    const double head_err=dr_normalize_deg(pose.yaw-tangent_deg);
    // いまいる場所と向きから引いた円の中心。計画の中心との差が自己位置の誤差で、
    // 走り終わりの表示（E）に出す。周回そのものは計画の中心を基準に回る。
    const CarryPoint here_center=carry_add(pose.point,
        carry_scale(carry_direction(pose.yaw+dir*90),radius));
    plan_gap_mm=carry_distance(here_center,route.circle_center);
    const CarryPoint fb_center=route.circle_center;
    std::printf("Carry circle entry: axle=(%.1f,%.1f) yaw=%.1f; to centre %.1f (radius %.1f, "
                "radial %+.1f mm / limit %.1f); tangent %.1f (error %+.1f deg / limit %.1f); "
                "centre from here=(%.1f,%.1f) is %.1f mm from the plan\n",
                pose.point.x,pose.point.y,pose.yaw,to_center,radius,radial_mm,
                c.circle_entry_radial_mm,tangent_deg,head_err,c.circle_entry_heading_deg,
                here_center.x,here_center.y,plan_gap_mm);
    if (!std::isfinite(pose.yaw) || !std::isfinite(to_center) ||
        std::fabs(radial_mm)>c.circle_entry_radial_mm ||
        std::fabs(head_err)>c.circle_entry_heading_deg) {
        if (!c.never_stop) return fail("tangent entry pose invalid; no pivot inside gates",'P');
        circle_failure='P';
        std::printf("Carry circle: entry pose out of tolerance; never_stop: enter anyway\n");
    }
    const int32_t left_start=ctx.left_wheel.getCount(),right_start=ctx.right_wheel.getCount();
    const double initial_yaw=pose.yaw;
    const uint64_t start=ctx.clock.now();
    ProgressWatch watch{left_start,right_start,start,start};
    double turned_deg=0,previous_yaw=initial_yaw;
    double window_gyro=0,window_encoder=0;
    uint64_t window_start=start,last_yaw_at=start;
    int displayed=-1;
    rc_show(ctx,'O');
    double cmd_outer=0,cmd_inner=0;
    circle_wheel_dps(c,radius,&cmd_outer,&cmd_inner);
    std::printf("Carry circle: centre=(%.1f,%.1f) radius=%.1f; outer wheel at fixed power after "
                "%.0f ms on speed control; inner wheel from the measured effective tread "
                "(start %.0f dps / tread %.0f mm, gain %.1f, window %.0f ms, lead %.0f ms); "
                "radial feedback (gain %.2f zeta %.2f); %s; runs until stopped by hand\n",
        route.circle_center.x,route.circle_center.y,radius,c.circle_start_speed_ms,
        cmd_inner,c.wheel_tread_mm,c.circle_tread_gain,c.circle_rate_window_ms,c.circle_lead_ms,
        c.circle_fb_gain,c.circle_fb_zeta,dir>0 ? "left (yaw+)" : "right (yaw-)");
    const double mm_per_dps=CIRCLE_PI*CFG_WHEEL_DIAMETER_MM/360.0;
    const bool left_is_outer=dir<0;                       // dir<0 は右回り＝左輪が外
    double outer_dps=c.circle_outer_speed_dps;            // 速度指令で走る間の外輪
    if (c.circle_max_wheel_dps>0 && outer_dps>c.circle_max_wheel_dps)
        outer_dps=c.circle_max_wheel_dps;
    double tread_eff=c.wheel_tread_mm;                    // 測って更新する実効輪距
    double k_ratio=(2*radius-tread_eff)/(2*radius+tread_eff);   // 内輪／外輪
    double inner_cmd=0,outer_rate=0;
    uint64_t rate_at=start,tick_at=start;
    double rate_yaw=initial_yaw,rate_outer=0,rate_inner=0,tick_outer=0;
    double last_outer_dps=0,last_omega=0,fb_eps=0,fb_head=0,cmd_radius=radius;
    bool warned_wheel=false,warned_gyro=false,warned_match=false,warned_nan=false;
    double last_reported_window=-1e18;
    for (;;) {
        update(ctx,pose);
        if (!std::isfinite(pose.yaw)) {
            if (!c.never_stop) return fail("invalid yaw",'V');
            if (!warned_nan) { warned_nan=true; circle_failure='V';
                std::printf("Carry circle: yaw is not finite; never_stop: hold the last command\n"); }
            ctx.clock.sleep(POLL_US);
            continue;
        }
        const double left_deg=(double)ctx.left_wheel.getCount()-left_start;
        const double right_deg=(double)ctx.right_wheel.getCount()-right_start;
        const double encoder_distance=circle_progress_mm(radius,dir,left_deg,right_deg,
                                                        CFG_WHEEL_DIAMETER_MM,c.wheel_tread_mm);
        if (left_deg<-5 || right_deg<-5 || encoder_distance<-5 || !watch.ok(ctx)) {
            if (!c.never_stop) return fail("wheel stalled or wrong direction",'W');
            if (!warned_wheel) { warned_wheel=true; circle_failure='W';
                std::printf("Carry circle: wheel stalled or turning backwards; never_stop: keep going\n"); }
        }
        const uint64_t now=ctx.clock.now();
        const double yaw_delta=dr_normalize_deg(pose.yaw-previous_yaw);
        if (now-last_yaw_at>MAX_YAW_GAP_US || std::fabs(yaw_delta)>30) {
            if (!c.never_stop) return fail("gyro jump or sample gap during circle",'V');
            if (!warned_gyro) { warned_gyro=true; circle_failure='V';
                std::printf("Carry circle: gyro jump or sample gap; never_stop: ignore this sample\n"); }
            previous_yaw=pose.yaw; last_yaw_at=now;
            ctx.clock.sleep(POLL_US);
            continue;
        }
        turned_deg+=dir*yaw_delta;   // 回った量はどちらの向きでも正
        previous_yaw=pose.yaw; last_yaw_at=now;
        // ジャイロとエンコーダで、1 秒の窓の中の回転量が 20 度以上食い違ったら異常。
        const double encoder_angle=encoder_distance/radius*180/CIRCLE_PI;
        const double window_error=(turned_deg-window_gyro)-(encoder_angle-window_encoder);
        if (turned_deg<-5 || std::fabs(window_error)>20) {
            // 窓ごとに1回だけ出す。毎周期出すとシリアルが詰まり、制御周期が乱れる。
            if (!warned_match || window_gyro!=last_reported_window) {
                last_reported_window=window_gyro;
                std::printf("Carry circle angle: gyro_turns=%.2f encoder_turns=%.2f window_error=%.2f total_error=%.2f deg\n",
                    turned_deg/360,encoder_angle/360,window_error,turned_deg-encoder_angle);
            }
            if (!c.never_stop) return fail("short-window gyro/encoder mismatch over 20 degrees",'G');
            if (!warned_match) { warned_match=true; circle_failure='G';
                std::printf("Carry circle: gyro/encoder mismatch; never_stop: keep going\n"); }
        }
        if (now-window_start>=ANGLE_WINDOW_US) {
            window_start=now; window_gyro=turned_deg; window_encoder=encoder_angle;
        }
        laps_done=turned_deg/360.0;
        const int turns=(int)std::fmax(0.0,std::floor(turned_deg/360));
        if (turns!=displayed) {
            displayed=turns;
            rc_show(ctx,'0'+turns%10);
            // 実際に描けている円の半径＝「車軸が進んだ距離 ÷ 回った角(rad)」。
            const double axle_mm=(left_deg+right_deg)*0.5*CFG_WHEEL_DIAMETER_MM*CIRCLE_PI/360;
            const double rad=turned_deg*CIRCLE_PI/180;
            const double measured_r=rad>0.1 ? axle_mm/rad : 0;
            const double secs=(now-start)/1000000.0;
            std::printf("Carry gyro turn=%d; encoder_turns=%.2f; measured radius=%.0f mm "
                        "(target %.0f); radial %+.1f mm, tangent error %+.1f deg, commanded radius "
                        "%.0f mm; outer %.0f dps, inner cmd %.0f dps, turn rate %.0f deg/s, "
                        "effective tread %.0f mm; mean L=%.0f R=%.0f dps\n",
                        turns,encoder_angle/360,measured_r,radius,fb_eps,fb_head,cmd_radius,
                        last_outer_dps,inner_cmd,last_omega,tread_eff,
                        secs>0.1 ? left_deg/secs : 0,secs>0.1 ? right_deg/secs : 0);
        }
        // 回転の速さを窓で測って、実効輪距を更新する。
        const double outer_deg=left_is_outer ? left_deg : right_deg;
        const double inner_deg=left_is_outer ? right_deg : left_deg;
        if (now-rate_at>=(uint64_t)(c.circle_rate_window_ms*1000)) {
            const double dt=(now-rate_at)/1000000.0;
            const double outer_now=(outer_deg-rate_outer)/dt;
            const double inner_now=(inner_deg-rate_inner)/dt;
            const double omega=dir*dr_normalize_deg(pose.yaw-rate_yaw)/dt*CIRCLE_PI/180;  // rad/s
            // 加速している間は内輪が追いつけず内外の差が大きく出て、輪距を過大に
            // 見積もる（＝半径を小さくしてしまう）。速度が落ち着いているときだけ測る。
            const bool steady=now-start>RAMP_US+150000 &&
                std::fabs(outer_now-last_outer_dps)<0.05*std::fmax(outer_now,1.0);
            if (omega>0.05 && outer_now>50 && steady) {
                const double t_meas=(outer_now-inner_now)*mm_per_dps/omega;
                if (t_meas>=c.circle_tread_min_mm && t_meas<=c.circle_tread_max_mm)
                    tread_eff+=c.circle_tread_gain*(t_meas-tread_eff);
            }
            last_outer_dps=outer_now; last_omega=omega*180/CIRCLE_PI;
            rate_at=now; rate_yaw=pose.yaw; rate_outer=outer_deg; rate_inner=inner_deg;
        }
        // 内輪の速度は毎周期、いまの外輪の速さから出す。外輪は出力固定なので
        // 立ち上がりや負荷で速さが変わり、古い値で決めると遅れが半径の誤差になる。
        if (now-tick_at>=20000) {
            const double d=(now-tick_at)/1000000.0;
            const double r=(outer_deg-tick_outer)/d;
            outer_rate+=(outer_rate<=0 ? 1.0 : 0.5)*(r-outer_rate);
            tick_at=now; tick_outer=outer_deg;
        }
        // 先出しはランプの形から出す（出力がランプに比例するので、速度もほぼ比例する）。
        // 加速度を微分で作ると、エンコーダの刻み(1度)で指令が荒れる。
        double outer_pred=outer_rate;
        if (c.circle_lead_ms>0) {
            const double r0=circle_ramp(now-start);
            const double r1=circle_ramp(now-start+(uint64_t)(c.circle_lead_ms*1000));
            const double f=r0>0.05 ? r1/r0 : 3.0;
            outer_pred=outer_rate*(f>3.0 ? 3.0 : f);
        }
        // 狙う曲率。1/radius に、半径方向のずれと円から離れていく速さを足す。
        double kappa=1.0/radius;
        if (c.circle_feedback) {
            const double to_c=carry_distance(pose.point,fb_center);
            fb_eps=to_c-radius;
            if (fb_eps>c.circle_fb_max_mm) fb_eps=c.circle_fb_max_mm;
            if (fb_eps<-c.circle_fb_max_mm) fb_eps=-c.circle_fb_max_mm;
            const double arm=carry_heading(fb_center,pose.point);
            const double tang=dir<0 ? arm-90 : arm+90;
            fb_head=dr_normalize_deg(pose.yaw-tang);
            const double eta=-dir*std::sin(fb_head*CIRCLE_PI/180);  // 離れていく速さ
            const double wn=c.circle_fb_gain/radius;
            kappa+=(wn*wn-1.0/(radius*radius))*fb_eps+2*c.circle_fb_zeta*wn*eta;
            const double lo=c.circle_fb_min_ratio/radius,hi=c.circle_fb_max_ratio/radius;
            if (kappa<lo) kappa=lo;
            if (kappa>hi) kappa=hi;
        }
        cmd_radius=kappa>1e-9 ? 1.0/kappa : radius;
        k_ratio=(2-kappa*tread_eff)/(2+kappa*tread_eff);
        if (k_ratio<0) k_ratio=0;
        if (k_ratio>1) k_ratio=1;
        const double ramp=circle_ramp(now-start);
        const uint64_t speed_phase_us=(uint64_t)(c.circle_start_speed_ms*1000);
        if (c.circle_outer_power>0 && now-start>=speed_phase_us) {
            // 外輪は出力固定、内輪は速度指令。
            inner_cmd=k_ratio*outer_pred;
            if (inner_cmd<0) inner_cmd=0;
            double op=c.circle_outer_power;
            if (c.circle_handover_ms>0 && speed_phase_us>0 && c.circle_handover_power<op) {
                const double u=std::fmin(1.0,(now-start-speed_phase_us)/(c.circle_handover_ms*1000.0));
                op=c.circle_handover_power+(op-c.circle_handover_power)*u*u*(3-2*u);
            } else {
                op*=ramp;
            }
            const int outer_power=(int)std::lround(op);
            const int inner_speed=(int)std::lround(inner_cmd);
            if (left_is_outer) { ctx.left_wheel.setPower(outer_power); ctx.right_wheel.setSpeed(inner_speed); }
            else                { ctx.right_wheel.setPower(outer_power); ctx.left_wheel.setSpeed(inner_speed); }
        } else {
            // 走り出し: 両輪とも速度指令で同じランプ。
            inner_cmd=k_ratio*outer_dps;
            const int outer_speed=(int)std::lround(outer_dps*ramp);
            const int inner_speed=(int)std::lround(inner_cmd*ramp);
            if (left_is_outer) { ctx.left_wheel.setSpeed(outer_speed); ctx.right_wheel.setSpeed(inner_speed); }
            else                { ctx.right_wheel.setSpeed(outer_speed); ctx.left_wheel.setSpeed(inner_speed); }
        }
        ctx.clock.sleep(POLL_US);
    }
}
