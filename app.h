/* メインタスクの定義。spike-rt の sample_cpp5 の app.h をもとにしている（LICENSE を参照）。 */
#ifndef APP_H
#define APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include <kernel.h>

/* タスク優先度 */
#define MAIN_PRIORITY    5 /* メインタスク */

/* フォースセンサー待機時のポーリング間隔 */
#define FORCE_SENSOR_POLL_INTERVAL (10 * 1000) /* 10msec */

/* メインタスクのスタック。実機で経路を解く（use_baked_plan=false）ときは、いちばん深い
 *   呼び出しで約 4.2KB 要る（-fstack-usage で測定）ので 16KB にしてある。 */
#ifndef STACK_SIZE
#define STACK_SIZE      (16384)
#endif /* STACK_SIZE */

#ifndef TOPPERS_MACRO_ONLY

extern void main_task(intptr_t exinf);

#endif /* TOPPERS_MACRO_ONLY */

#ifdef __cplusplus
}
#endif

#endif /* APP_H */
