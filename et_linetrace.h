// ============================================================================
// et_linetrace.h — ライントレース区間の指定（lt_request_t）と終了理由（lt_result_t）
// ----------------------------------------------------------------------------
// LT1（lt1_linetrace3）に「どの縁をなぞり、何で止まるか」を渡すための型。
// ============================================================================
#ifndef ET_LINETRACE_H
#define ET_LINETRACE_H

#include <stdint.h>
#include "robot_context.h"
#include "course_config.h"   // lt_edge_t

typedef enum {
    LT_STOP_BLUE,       // 青マーカーを連続して読んで止まった
    LT_STOP_RED_GATE,   // 赤ゲートラインを連続して読んで止まった
    LT_STOP_GRAY,       // 灰色を連続して読んで止まった
    LT_STOP_LINE_END,   // 線が途切れた
    LT_STOP_DISTANCE,   // 決めた距離を走った
    LT_STOP_TIMEOUT,    // 時間切れ
} lt_result_t;

typedef struct {
    lt_edge_t edge;             // なぞる縁（左/右。LT1 は ROUTE_TRACE_RIGHT が優先）
    bool      stop_on_blue;     // 青マーカーで止まるか
    double    stop_distance_mm; // この距離を走ったら止まる（<=0 で無効）
    uint32_t  timeout_ms;       // 時間切れ（0 で無効）
    double    ignore_marker_mm; // 走り始めからこの距離はマーカーを数えない
} lt_request_t;

#endif // ET_LINETRACE_H
