/**
 * @file    demo_axis_sequence.h
 * @brief   上电自动演示动作序列（轴 3 → 轴 2 → 轴 1）。
 *
 * 演示序列（每轮）：
 *   1. 等待本段要用的轴初始化完成且当前可通信；
 *   2. 轴 3（磨角，时代电机）：相对 +30° → 相对 -30° 回到原角度；
 *   3. 轴 2（转台，步进）：相对 +360° → 相对 -360° 回到原角度；
 *   4. 轴 1（变径，步进）：绝对位置 30000 ↔ 60000 单程往返
 *      （靠近 30000 就去 60000，靠近 60000 就回 30000；每轮只走一个方向）。
 *
 * 两套构建（不是运行期切换，二者互斥，需重新编译烧录）：
 *   - 演示模式：cmake --preset Demo     → 本文件参与编译，上电自动演示
 *   - 实际使用模式：cmake --preset Product → 本文件不参与编译，上电静默等命令
 * 也可用 build_flash.ps1 Demo / Product 一键切换。
 *
 * 轴 1 为什么不是 100000 → 30000：
 *   Board 层软限位是 [25000, 100000]，100000 正贴上限；而实测单次
 *   MOVE_ABSOLUTE 位移 > 40000 计数会返回 0x000B。100000→30000 一次跨 70000，
 *   必须拆成两段接力才能走完。演示采用 30000↔60000（每段 30000），
 *   单段安全、机构不易卡死。若确实要走到 100000，改成两段接力。
 *
 * 设计约束（与工程既有约定一致）：
 * - 本任务通过 motor_base 公共接口访问电机，不直接碰 UART/CRC/Modbus；
 * - 每一步都等“真的结束”才走下一步：主判据是状态字 BUSY/RUNNING 已清除，
 *   位置反馈**能读到**时才额外要求位置收敛到目标附近；
 * - **轴 2（转台）与轴 3（磨角）不得同时运动**：每段起动前都用“静止判据”
 *   核实其余轴已停稳，而不是只看上一步命令是否已返回；
 * - 每一步前后都检查上位机是否有待执行命令，有就让路并中止整轮演示；
 * - 台架可用性优先：某轴未就绪、使能失败、或某一步动作失败，都只跳过该轴
 *   这一段并记入 skipped_mask / last_error，其余轴继续演示；只有上位机接管
 *   才终止整个任务。
 */
#ifndef DEMO_AXIS_SEQUENCE_H
#define DEMO_AXIS_SEQUENCE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 兜底默认必须是 0：只允许显式打开（-DDEMO_AXIS_SEQUENCE=ON / presets Demo）。
 * 任何"宏没传进来"的构建，都应该表现为上电不动。 */
#ifndef DEMO_AXIS_SEQUENCE
#define DEMO_AXIS_SEQUENCE 0
#endif

/*
 * 轴 1 的两个往复位置（PMC006B6 原生计数）。
 * Board 层软限位是 25000..100000。
 * 坐标语义：数值小 = 伸开最大，数值大 = 更收缩。
 *   30000 = 伸开最大，60000 = 收缩到中途；两点相距 30000 计数。
 * 单程固定 30000 计数：实测单次 MOVE_ABSOLUTE 位移 > 40000 会返回 0x000B，
 * 且更大幅度更容易被机构卡住。要走 100000 需要两段接力。
 */
#define DEMO_AXIS1_POS_LOW  30000
#define DEMO_AXIS1_POS_HIGH 60000
/* 中点：当前位置 >= 它视为"靠近 60000"，否则视为"靠近 30000"。 */
#define DEMO_AXIS1_MID      45000

/* 轴 3 相对角度（输出轴角度，度）。Board 层软限位为 ±90°，+30 后必须回 -30。 */
#define DEMO_AXIS3_DEGREES 30

/*
 * 轴 2 相对角度（输出轴角度，度）。该轴减速比 10:1，360° 输出 = 电机 10 圈。
 * 每轮先 +360° 再 -360°，净位移为 0：否则 int32 位置计数每轮累加
 * 163840（16384 计数/圈 × 10），约 1.3 万轮后接近上限。
 */
#define DEMO_AXIS2_DEGREES 360

/*
 * 任务栈与优先级不在这里定义：实际的 osThreadAttr 写在 freertos.c 里
 * （栈 3 KB、osPriorityBelowNormal）。原先这里有一对 DEMO_TASK_STACK_SIZE /
 * DEMO_TASK_PRIORITY_OFFSET 宏，但从来没有任何文件引用过，已删除，避免
 * 让人以为改这里就能调栈大小。
 */

/*
 * 循环次数上限。0 = 无限循环（默认）；> 0 = 跑满足够轮数后以 DONE 结束。
 * 三个轴每轮都回到起点（净位移 0），所以从位置计数角度长时间循环是安全的；
 * 仍保留这个上限，是因为连续机械往复主要受机械寿命和发热限制，
 * 需要长时间无人值守时可设成一个小正数。
 */
#ifndef DEMO_CYCLE_LIMIT
#define DEMO_CYCLE_LIMIT 0
#endif

/* 两轮演示之间的停顿，让机械和驱动器完全稳定。 */
#ifndef DEMO_CYCLE_INTERVAL_MS
#define DEMO_CYCLE_INTERVAL_MS 2000U
#endif

/* 演示进度（供 J-Link / 诊断读取）。 */
enum demo_state {
    DEMO_STATE_IDLE = 0,
    DEMO_STATE_WAITING_READY,
    DEMO_STATE_RUNNING,
    DEMO_STATE_DONE,
    DEMO_STATE_ABORTED_HOST,
    DEMO_STATE_ABORTED_ERROR
};

/*
 * 被跳过的轴记录：某轴在限定时间内没有就绪（未接线/未上电/站号错）时，
 * 只跳过该轴那一段，继续演示其它轴，而不是整条序列放弃。
 * 位定义：bit0 = 轴 1，bit1 = 轴 2，bit2 = 轴 3。
 */
#define DEMO_SKIP_AXIS1 (UINT8_C(1) << 0)
#define DEMO_SKIP_AXIS2 (UINT8_C(1) << 1)
#define DEMO_SKIP_AXIS3 (UINT8_C(1) << 2)

struct demo_progress {
    volatile int32_t state;        /* enum demo_state */
    volatile int32_t step;         /* 本轮已完成步数 0..6 */
    volatile int32_t step_total;
    volatile int32_t last_error;   /* 最近一步返回的 motor_result */
    volatile uint32_t cycle;       /* 已完成轮数（每跑完一整轮 +1） */
    volatile uint32_t skipped_mask;/* 本轮被跳过的轴：DEMO_SKIP_AXISx 位图 */
    volatile int32_t axis1_pos;
    volatile int32_t axis2_pos;
    volatile int32_t axis3_pos;
};

/* 演示进度全局量，便于调试器直接观察。 */
extern struct demo_progress g_demo_progress;

/*
 * 演示任务入口，由 freertos.c 在 DEMO_AXIS_SEQUENCE 打开时创建。
 *
 * 参数不使用（传 NULL）：任务自己读取 Board 层发布的
 * g_motor_stepper_1 / g_motor_stepper_2 / g_motor_era。
 *
 * 就绪判据按"按需等待"处理：每段动作开始前，只等待本段要用到的轴。
 * 某轴在 DEMO_AXIS_READY_TIMEOUT_MS 内没有就绪（指针未发布，或状态读不到）
 * 就记入 skipped_mask 并跳过该段，继续演示后面的轴。
 */
void demo_axis_sequence_task(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* DEMO_AXIS_SEQUENCE_H */
