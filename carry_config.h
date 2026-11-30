// ============================================================================
// carry_config.h — 運搬・周回の設定（CarryConfig）を、このロボットとコースの値で作る
// ----------------------------------------------------------------------------
// 項目の意味と既定値は carry_plan.h の CarryConfig にある。ここでは既定値から
// 変えているものと、course_config.h（当日に書き換える値）から写すものだけを書く。
// ============================================================================
#ifndef CARRY_CONFIG_H
#define CARRY_CONFIG_H
#include "carry_plan.h"
#include "course_config.h"

// 格子点 G<col>-<row>。G1-1 が原点で、1マス 250mm。+x は図の右、+y は図の下。
inline CarryPoint carry_grid(int col,int row) {
    return {(col-1)*250.0,(row-1)*250.0};
}

inline CarryConfig carry_config() {
    CarryConfig c;
    // ---- ゲート配置（course_config.h の CFG_RALLY_* から） ----
    //   赤と黄は横置き（COL1〜COL2、ROW）、青は縦置き（COL、ROW1〜ROW2）。
    c.initial[0]={carry_grid(CFG_RALLY_RED_COL1,CFG_RALLY_RED_ROW),
                  carry_grid(CFG_RALLY_RED_COL2,CFG_RALLY_RED_ROW)};
    c.initial[1]={carry_grid(CFG_RALLY_BLUE_COL,CFG_RALLY_BLUE_ROW1),
                  carry_grid(CFG_RALLY_BLUE_COL,CFG_RALLY_BLUE_ROW2)};
    c.initial[2]={carry_grid(CFG_RALLY_YELLOW_COL1,CFG_RALLY_YELLOW_ROW),
                  carry_grid(CFG_RALLY_YELLOW_COL2,CFG_RALLY_YELLOW_ROW)};
    // ---- 原点 ----
    //   LAP の青帯の終わりで、カラーセンサがいる位置。x は LT1 がなぞる縁、
    //   y は青帯の終わり（コース図から実測）。
    c.entry_sensor={CFG_CARRY_ENTRY_SENSOR_X_MM,517.1};

    // ---- 出力 [%] ----
    c.initial_return_power=70;   // 最初の段（原点から最初のゲートへ）
    c.transit_power=90;          // 空荷の移動。操舵の上限は出力に比例するので、90 でも左右に余裕が残る
    c.contact_power=50;          // 掴みに行く段。掴み終わりで止まらず、この出力のまま押しへ入る
    c.push_power=60;             // 押しの円弧。掴みの出力から push_rampup_mm かけて上げる
                                 // （高すぎるとゲートが重いときに空回りし、低すぎると円弧の終わりで負ける）
    c.placement_load_power=50;   // 運ぶ先の最後の直線。負荷の基準を学習する出力と同じにする
    c.placement_load_enabled=true;        // 最後の直線は、負荷で当たりを見て止める
    c.placement_load_until_contact=true;  // 距離ではなく当たるまで押す
    c.placement_load_steering_limit=10;
    c.release_power=30;          // 離す（下がる）
    c.release_wheel_limit=45;
    c.release_before_arm_mm=20;  // 離してからアームを上げきるまでに下がる距離（下がりながら上げる）
    c.right_line_join_power=50;  // 縦線へ寄せる
    c.post_red_fix_power=50;     // 縦線をなぞって目印を読む

    // ---- 経路の選び方 ----
    //   押す 1mm を空荷の 1mm の何倍とみなすか。押しは出力が低く、負荷の学習と
    //   最後の減速が付くので、1mm あたり遅い（ホストの模擬で 1.2 が最短だった）。
    c.push_cost_weight=1.2;
    c.approach_decel_mm=120;     // 止まる段では、最後のこの距離で approach_ratio まで落とす
    c.approach_ratio=0.5;

    // ---- アーム（モーターの回転角 [度]。一番下げた位置が 0） ----
    c.arm_carry_raise_deg=90;    // 掴んでから押し終わるまで
    c.arm_raise_deg=170;         // 離すとき
    c.arm_up_power=45;
    c.arm_down_power=55;

    // ---- 周回 ----
    c.circle_radius_mm=160;      // 経路が半径を決めないときの値（ふだんは経路の半径を使う）
    c.circle_outer_speed_dps=1000;
    // 車輪の速さの上限は、ほかの走りと同じ「出力100%」にそろえる。外輪だけが
    // 頭打ちになると内外の比が崩れるので、比を保ったまま下げる（circle_motion.h）。
    c.circle_max_wheel_dps=CFG_MAX_SPEED_DPS;
    c.circle_exit_mm=350;        // 周回の入口を選ぶとき、接線の先にこれだけ空いていること

    // ---- 当日の上書き（course_config.h の CFG_CARRY_*） ----
    c.pinwheel_pin_anvil=CFG_CARRY_PIN_ANVIL;
    c.pinwheel_pin_first=CFG_CARRY_PIN_FIRST;
    c.pinwheel_pin_inner=CFG_CARRY_PIN_INNER;
    c.pinwheel_pin_shape=CFG_CARRY_PIN_SHAPE;
    c.pin_grab[0]=CFG_CARRY_PIN_GRAB1; c.pin_side[0]=CFG_CARRY_PIN_SIDE1;
    c.pin_grab[1]=CFG_CARRY_PIN_GRAB2; c.pin_side[1]=CFG_CARRY_PIN_SIDE2;
    c.line_fix_pin_ref=CFG_CARRY_PIN_FIX_LINE;
    c.line_fix_pin_mark=CFG_CARRY_PIN_FIX_MARK;
    c.line_fix_pin_mark2=CFG_CARRY_PIN_FIX_MARK2;
    c.line_fix_mark_by_height=CFG_CARRY_FIX_MARK_BY_HEIGHT;
    c.keepout_n=CFG_CARRY_KEEPOUT_N;
    for (int z=0;z<CFG_CARRY_KEEPOUT_N && z<CARRY_KEEPOUT_MAX;z++)
        c.keepout[z]={CFG_CARRY_KEEPOUT[z][0],CFG_CARRY_KEEPOUT[z][1],
                      CFG_CARRY_KEEPOUT[z][2],CFG_CARRY_KEEPOUT[z][3]};
    c.keepout_margin_mm=CFG_CARRY_KEEPOUT_MARGIN_MM;
    c.partial_from=CFG_CARRY_PARTIAL_FROM;
    c.partial_to=CFG_CARRY_PARTIAL_TO;
    c.stall_continue=CFG_CARRY_STALL_CONTINUE;
    c.never_stop=CFG_CARRY_NEVER_STOP;
    c.flow_between_steps=CFG_CARRY_FLOW_STEPS;
    return c;
}
#endif
