// ============================================================================
// app.cpp — CarryCircleApp のメインタスク
// ----------------------------------------------------------------------------
// 走りの流れ:
//   1) デバイスを作り、IMU の準備を待つ（表示 I）。LT1 の経路表を先に作る。
//   2) フォースセンサーを押して離すとスタート（表示 R で待つ）。時間は押した瞬間から。
//   3) LT1: スタートから LAP の青まで線をなぞる（緑ショートカット）。青の終わりまで
//      なぞって止まる（carry_front.cpp）。そこが運搬の原点。
//   4) 運搬: 焼いた経路のとおりにゲートを2つ運んで集める（carry_run.cpp）。
//   5) 周回: 集めたゲートのまわりを、止めるまで回り続ける（circle_run.cpp）。
// 途中で止まったときは、原因を5x5の表示に流し続ける（下の finish() の表）。
//
// L コース・R コースは course_config.h の CFG_COURSE_IS_L の1行で切り替える。
// プログラムの中の世界は常に L コース。R コースでは
//   ① 左右の車輪モーター（ポートと回転方向）を入れ替える（ここ）
//   ② ジャイロの角度の符号を反転する（robot_context の rc_mirror_deg）
// を同時に行い、走り全体を鏡像にする。どちらか片方だけだと逆に曲がるので、
// ジャイロを読む・張るのは rc_imu_heading / rc_set_heading / rc_mirror_deg を
// 通した所だけにする（imu.getHeading を直接呼ばない）。
// ============================================================================
#include "app.h"
#include "carry_run.h"
#include "carry_config.h"
#include "carry_front.h"
#include "lt1_linetrace3.h"
#include "lt1_front/genchi.h"   // 後ろ向きに置くか（GENCHI_CUT_X_MM）で、押したときの向きを決める
#include "carry_time.h"
#include "carry_turn.h"
#include "circle_run.h"
#include <cstdio>

using namespace spikeapi;

namespace {
/* 止まった理由を表示だけで読み取れるようにする（実機ではシリアルが見えないため）。
   5x5 の表示は1文字ずつなので、短い文字列を 0.7 秒ずつ流し、最後に 1.4 秒の区切りを置く。
     F C P B 0 4 4 X R 1 2 ...
     | | | | +-+-+  段の番号（3桁。carry_baked_plan.h の段と対応）
     | | | +------  ゲート R=赤 B=青 Y=黄 -=なし
     | | +--------  段の種類 T移動 C掴み P押し R離し V旋回 L位置調整 O周回
     | +----------  原因の文字（下の表）
     +------------  F=失敗 D=完走（D のあとは、段を諦めて先へ進んだ回数 0〜9）
   原因の文字
     C 掴みに行く途中で動けなくなった      8 押している最中で動けなくなった
     6 離脱で動けなくなった                E その他の段で動けなくなった
     T 120秒の時間切れ                     P その場旋回に失敗
     A アームが動かない                    L 線を見つけられない
     V 自己位置がおかしい                  M 段の実行に失敗（上記以外）
     R 離す動作に失敗
     1 負荷の基準を学習できなかった        2 距離の上限まで押しても接触しない
     3 接触したが位置がずれていて却下      4 計測値がおかしい
     5 モーターの計測APIが失敗             7 横ずれが65mmを超えた
     9 目標を行き過ぎた
     W / G / V（周回） 車輪が止まった・ジャイロとエンコーダの食い違い・ジャイロの異常
   続く記号（記録が取れた所まで出る）
     X <L|R> <2桁>  止まった瞬間の横ずれ。L=予定線より左 R=右、mm（99で頭打ち）
     V <3桁>        離脱のその場旋回が実際に回った角度
     C <R|B|Y> G <1桁> X <L|R> <2桁>
                    最後に掴みに行ったゲート、そこまでに効いた灰色の目印の数、
                    掴みに入る直前の進入線からの横ずれ [mm]。掴める横ずれは ±18mm
                    （(アームの間57 − 支柱20) ÷ 2）。G が 0 なら目印を踏めていない。
     P または N <2桁>
                    最後の押しの終わり方。P=当たって止まった / N=当たらず距離で終わった。
                    2桁は、押し終わりが計画から何 mm 離れていたか。
     M <1桁>        当日の手直し（carry_nudge.h）が効いた行数
     L <2桁>        回れた周回数（ジャイロ、切り捨て）
     E <2桁>        周回に入った場所から引いた円の中心と、計画の中心の差 [mm]
                    （＝自己位置の誤差。大きいほど集めたゲートとの関係がずれている） */
void finish(Display& display,Clock& clock,const char* text) {
    for (;;) {
        for (const char* p=text;*p;++p) {
            display.showChar(*p);
            clock.sleep(700000);
        }
        display.showChar('-');
        clock.sleep(1400000);
    }
}
}

void main_task(intptr_t unused)
{
    (void)unused;
    Display display;
    Clock clock;
    IMU imu;
    Light light;
    // 物理的な配線は変えない: 左車輪=PORT_B / 右車輪=PORT_A のまま。
    // Rコースでは「左」の役を右車輪に、「右」の役を左車輪にさせる（鏡像）。
    const EPort LEFT_PORT  = CFG_COURSE_IS_L ? EPort::PORT_B : EPort::PORT_A;
    const EPort RIGHT_PORT = CFG_COURSE_IS_L ? EPort::PORT_A : EPort::PORT_B;
    const Motor::EDirection LEFT_DIR  = CFG_COURSE_IS_L
        ? Motor::EDirection::COUNTERCLOCKWISE : Motor::EDirection::CLOCKWISE;
    const Motor::EDirection RIGHT_DIR = CFG_COURSE_IS_L
        ? Motor::EDirection::CLOCKWISE : Motor::EDirection::COUNTERCLOCKWISE;
    Motor left(LEFT_PORT,LEFT_DIR,true);
    Motor right(RIGHT_PORT,RIGHT_DIR,true);
    Motor arm(EPort::PORT_C,Motor::EDirection::COUNTERCLOCKWISE,true);
    ColorSensor color(EPort::PORT_E);
    ForceSensor force(EPort::PORT_D);
    UltrasonicSensor ultrasonic(EPort::PORT_F);
    // 表示は物理的なポート名（Rコースでは役が入れ替わっているので注意）
    if (left.hasError()) finish(display,clock,CFG_COURSE_IS_L ? "B" : "A");
    if (right.hasError()) finish(display,clock,CFG_COURSE_IS_L ? "A" : "B");
    if (arm.hasError()) finish(display,clock,"C");
    for (int retry=0;retry<30 && (color.hasError() || force.hasError());++retry) {
        clock.sleep(100000);
        if (color.hasError()) color=ColorSensor(EPort::PORT_E);
        if (force.hasError()) force=ForceSensor(EPort::PORT_D);
    }
    if (color.hasError()) finish(display,clock,"E");
    if (force.hasError()) finish(display,clock,"D");
    imu.setTilt(CFG_IMU_TILT_DEG);
    RobotContext ctx={left,right,arm,color,force,ultrasonic,imu,clock,display,light};
    // IMU の準備中は、すべてのモーターを空転（coast）にしておく。
    left.stop(); right.stop(); arm.stop();
    display.showChar('I');
    const uint64_t imu_start=clock.now();
    while (!imu.isReady() && clock.now()-imu_start<60000000) clock.sleep(10000);
    if (!imu.isReady()) {
        rc_stop(ctx); arm.hold();
        finish(display,clock,"I");
    }
    rc_stop(ctx); arm.hold();
    // LT1 の経路表は押す前に作っておく（押した瞬間から走り出せるように）。
    // 緑ショートカットで後ろ向きに置く（GENCHI_CUT_X_MM がマイナス）ときは、機体は
    // -y 向き（180度）。基準をそこに張っておけば、LT1 の最後の直線（線を下向きに
    // なぞる）がちょうど 0 度になり、運搬の自己位置がそのまま使える。
    {
        const uint64_t t0=clock.now();
        lt1_prepare_route();
        std::printf("LT1の経路表を先に作成（%u ms）\n",(unsigned)((clock.now()-t0)/1000));
    }
    float start_heading_deg=CFG_START_HEADING_DEG;
    if (GENCHI_START_MODE==MODE_GREEN &&
        !cutplan::is_fwd((float)GENCHI_CUT_X_MM))
        start_heading_deg=CFG_START_HEADING_DEG+180.0F;
    display.showChar('R');
    std::printf("CarryCircleApp: course=%s (motors %s, gyro sign %s)\n",
                CFG_COURSE_IS_L ? "L" : "R",
                CFG_COURSE_IS_L ? "left=B right=A" : "SWAPPED left=A right=B",
                CFG_COURSE_IS_L ? "as is" : "inverted");
    std::printf("CarryCircleApp: start = LT1 (mode %d, cut %d mm); "
                "place the robot facing %.0f deg, then press and release\n",
                (int)GENCHI_START_MODE,(int)GENCHI_CUT_X_MM,(double)start_heading_deg);
    // 押しっぱなしで電源を入れたときは、一度離してから押し直させる。
    while (force.isTouched()) { rc_set_heading(ctx,start_heading_deg,0); clock.sleep(5000); }
    CarryStartGate start_gate;
    for (;;) {
        const bool released=start_gate.update(force.isTouched(),clock.now());
        rc_set_heading(ctx,start_heading_deg,0);
        if (start_gate.started() && clock.now()-start_gate.start_us()>=CARRY_RUN_LIMIT_US) {
            rc_hold(ctx); arm.hold();
            finish(display,clock,"F");
        }
        if (released) break;
        clock.sleep(5000);
    }
    left.resetCount(); right.resetCount(); arm.resetCount(); arm.hold();
    const uint64_t run_start=start_gate.start_us();
    std::printf("Carry timer: press start; release elapsed=%.3f s; absolute stop by 120 s\n",
                (clock.now()-run_start)/1000000.0);
    const CarryConfig config=carry_config();
    // 部分走行（試験用）のときは、スタートのライントレースを飛ばす（機体はコースの途中に
    // 置くので線が無い）。自己位置と向きは carry_run が段から決める。
    const bool partial=config.partial_from>=0;
    if (partial)
        std::printf("Carry PARTIAL: skip the entry line trace; start from step %d\n",
                    config.partial_from);
    const bool entered=partial ? true : carry_front_run(ctx,run_start);
    const bool success=entered && carry_run(ctx,config,run_start);
    rc_hold(ctx); arm.hold();
    ct_report();                                // 旋回の残り角と先行角の収束
    // 止まった理由を表示だけで読み取れるようにする。書式は finish() の上を見ること。
    const int stalls=carry_stall_count();
    char msg[48]; int n=0;
    msg[n++]=success ? 'D' : 'F';
    if (success && stalls==0) {
        msg[n]=0;                       // 何事もなく完走。D のあとに旋回量だけ足す。
    } else {
        const char det=success ? (char)('0'+(stalls>9 ? 9 : stalls))
                               : (carry_failure_detail() ? carry_failure_detail() : '?');
        msg[n++]=det;
        msg[n++]=carry_failure_kind();
        const int g=carry_failure_gate();
        msg[n++]=g==0 ? 'R' : g==1 ? 'B' : g==2 ? 'Y' : '-';
        int st=carry_failure_step();
        if (st<0) st=0;
        if (st>999) st=999;
        msg[n++]=(char)('0'+st/100);
        msg[n++]=(char)('0'+(st/10)%10);
        msg[n++]=(char)('0'+st%10);
        // 横ずれ。X のあと L=予定線より左 / R=右、続けて mm を2桁（99で頭打ち）。
        //   掴む段で 25mm を超えていると、段が完了せずに行き過ぎて 9 になる。
        const double cx=carry_failure_cross();
        int mm=(int)(cx<0 ? -cx : cx);
        if (mm>99) mm=99;
        msg[n++]='X';
        msg[n++]=cx<0 ? 'L' : 'R';
        msg[n++]=(char)('0'+mm/10);
        msg[n++]=(char)('0'+mm%10);
        msg[n]=0;
    }
    // 離脱の旋回が実際に何度回ったかを表示に足す。V のあと3桁。
    //   例: V 0 9 0 なら 90度回った。V 1 7 8 なら 178度回っている。
    if (carry_pivot_measured_deg()>=0 && n<(int)sizeof(msg)-5) {
        int mv=carry_pivot_measured_deg(); if (mv>999) mv=999;
        msg[n++]='V';
        msg[n++]=(char)('0'+mv/100);
        msg[n++]=(char)('0'+(mv/10)%10);
        msg[n++]=(char)('0'+mv%10);
        msg[n]=0;
    }
    // 最後に掴みに行った段の様子を表示に足す（ログが見えないため）。
    //   C <掴んだゲート R/B/Y> G <そこまでに効いた灰色の目印の数 0〜9>
    //   X <L|R> <横ずれmm 2桁>  … 掴みに入る直前の、計画の進入線からの横ずれ。
    //   掴める横ずれの許容は ±18mm なので、ここが 1 0 を超えていたら要注意。
    if (carry_catch_gate()!='-' && n<(int)sizeof(msg)-9) {
        const double cl=carry_catch_lateral_mm();
        int clm=(int)(cl<0 ? -cl : cl); if (clm>99) clm=99;
        int g=carry_catch_grey_count(); if (g<0) g=0; if (g>9) g=9;
        msg[n++]='C';
        msg[n++]=carry_catch_gate();
        msg[n++]='G';
        msg[n++]=(char)('0'+g);
        msg[n++]='X';
        msg[n++]=cl<0 ? 'L' : 'R';
        msg[n++]=(char)('0'+clm/10);
        msg[n++]=(char)('0'+clm%10);
        msg[n]=0;
    }
    // 最後の押しが計画からどれだけ離れて終わったか。P のあと2桁[mm]。
    //   これがそのまま「集めたゲートと周回円のずれ」の元になる。
    if (carry_push_snap_mm()>0 && n<(int)sizeof(msg)-4) {
        int ps=(int)(carry_push_snap_mm()+0.5); if (ps>99) ps=99;
        msg[n++]=carry_push_on_contact() ? 'P' : 'N';
        msg[n++]=(char)('0'+ps/10);
        msg[n++]=(char)('0'+ps%10);
        msg[n]=0;
    }
    // 当日の手直し(carry_nudge.h)が入っていれば M と行数。
    if (carry_nudge_applied()>0 && n<(int)sizeof(msg)-3) {
        msg[n++]='M';
        msg[n++]=(char)('0'+(carry_nudge_applied()>9 ? 9 : carry_nudge_applied()));
        msg[n]=0;
    }
    // 回れた周回数。L のあと2桁。
    if (carry_circle_laps_done()>0 && n<(int)sizeof(msg)-4) {
        int lp=(int)carry_circle_laps_done(); if (lp>99) lp=99;
        msg[n++]='L';
        msg[n++]=(char)('0'+lp/10);
        msg[n++]=(char)('0'+lp%10);
        msg[n]=0;
    }
    // 周回に入った場所から引いた円の中心が、計画の中心からどれだけ離れていたか。
    //   E のあと2桁[mm]。これが自己位置の誤差（周回そのものは計画の中心で回る）。
    if (carry_circle_plan_gap_mm()>0 && n<(int)sizeof(msg)-4) {
        int eg=(int)(carry_circle_plan_gap_mm()+0.5); if (eg>99) eg=99;
        msg[n++]='E';
        msg[n++]=(char)('0'+eg/10);
        msg[n++]=(char)('0'+eg%10);
        msg[n]=0;
    }
    std::printf("Carry finished: pivot want=%d got=%d; %s display=%s stalls=%d first=%c step=%d kind=%c gate=%d cross=%+.1f; "
                "last catch=%c lateral=%+.1f grey=%d\n",
                carry_pivot_wanted_deg(), carry_pivot_measured_deg(),
                success ? "completed" : "failed", msg, stalls,
                carry_stall_first() ? carry_stall_first() : '-',
                carry_failure_step(), carry_failure_kind(), carry_failure_gate(),
                carry_failure_cross(),
                carry_catch_gate(), carry_catch_lateral_mm(), carry_catch_grey_count());
    std::printf("Carry circle laps: %.2f turns by gyro\n",carry_circle_laps_done());
    std::printf("Carry placement error: last push ended %s, %.1f mm from the plan\n",
                carry_push_on_contact() ? "on contact" : "by distance (no contact)",
                carry_push_snap_mm());
    finish(display,clock,msg);
}
