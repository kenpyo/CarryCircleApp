// ============================================================================
// lt1_linetrace3.h — LT1: スタートから LAP の青まで
// ============================================================================
#ifndef LT1_LINETRACE3_H
#define LT1_LINETRACE3_H
#include "et_linetrace.h"

// LT1 の経路表（近道の表）を先に作る。フォースセンサーを押す前に1回呼ぶ
// （押した瞬間から走り出せるようにするためで、走りは変わらない）。
void lt1_prepare_route(void);
// スタートから走り、req の条件（青・距離・時間）で戻る。青で戻るときは車輪を回したまま。
lt_result_t lt1_linetrace3_run(RobotContext& ctx, const lt_request_t& req);
// いま青の上か（LT1 と同じ判定）
bool lt1_linetrace3_blue_now(RobotContext& ctx);
#endif
