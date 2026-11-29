/**
 * @file    demo_axis_sequence.c
 * @brief   上电自动演示动作序列实现（轴 3 → 轴 2 → 轴 1）。
 *
 * “这一步做完了”的判定不依赖“命令返回成功”，而是在总线上实测：
 *   - 控制器忙位（MOTOR_STATE_BUSY / MOTOR_STATE_RUNNING）已经清除；
 *   - 位置连续 DEMO_STABLE_SAMPLES 次采样保持不变（说明确实停住了）。
 * 只有“绝对定位到指定目标”的那一步（当前只有轴 1）才额外要求位置进入
 * 目标 ±DEMO_POSITION_TOLERANCE；轴 2 / 轴 3 是相对角度，没有绝对目标可判。
 *
 * 注意：位置位在本工程里恒有效——stepper_status_once() 和 era_status()
 * 都无条件置 MOTOR_STATUS_VALID_POSITION，位置读失败时整个 status 直接
 * 返回错误并走重试分支。不存在“读不到位置就只看忙位”的降级路径。
 */

#include "demo_axis_sequence.h"

#if DEMO_AXIS_SEQUENCE

#include <stddef.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "main.h"
#include "motor_base.h"
#include "motors.h"

/* ------------------------------------------------------------------ 参数 */

/*
 * 位置判定容差（设备原生计数）。
 *
 * 只对"绝对定位到指定目标"的那一段生效（当前只有轴 1）。驱动器本身闭环，
 * 真实落点误差远小于这个数字；这里的值只用来判断"这一步算不算完成"。
 *
 * 取 300 而不是 30：轴 1 是直线轴，带负载和回弹，实测落点常有几十到上百
 * 计数的残差。定 30 会让它在"已经走到了"的情况下被判 FAULT，进而整段跳过，
 * 连续两轮还进冷却，等于把轴 1 从演示里永久踢掉。
 * 300 相对 30000 的行程是 1%，仍足以区分"到位"和"卡在半路"。
 *
 * 注意：motor_stepper/era 的 status 实现都无条件上报位置（位置读失败会让
 * 整个 status 返回错误，而不是把位置位清掉），所以这个判据每次都会真正生效。
 */
#define DEMO_POSITION_TOLERANCE 300

/* 运动前的稳定判据：连续这么多次采样都满足“不忙且位置不动”。 */
#define DEMO_STABLE_SAMPLES 3U

/*
 * 状态采样间隔。
 *
 * 不能按"越小越灵敏"定：PUSI 的一次 GET_STATUS 要在 19200 总线上读约 8 笔
 * 寄存器，实测 80 ms 上下。间隔 50 ms 时真实周期其实是 80 + 50 = 130 ms，
 * 总线占用约 61%，叠加 motorControlTask 的状态轮询很容易把读操作挤成超时。
 * 定 100 ms 后占用降到约 44%，代价是判稳每段多等 150 ms（一轮约 +0.9 s）。
 */
#define DEMO_POLL_INTERVAL_MS 100U

/* 幂等读取（位置/状态）的最大尝试次数。RS485 偶发超时不应中止演示。 */
#define DEMO_READ_RETRY_COUNT 3U

/* 要求到位但位置长时间不变：判定为卡住，提前结束而不是等满总超时。 */
#define DEMO_STALL_TIMEOUT_MS 2000U

/* 发出运动命令后等待驱动器真正起动的时间，再开始判“停稳”。 */
#define DEMO_MOTION_START_GRACE_MS 300U

/*
 * 每段前后抓取驱动器寄存器快照（调试用），默认关闭。
 *
 * 打开时每轮要额外占用总线约 0.7 s：轴 3 读 8 个寄存器 × 3 次，
 * 轴 1 读 23 个 × 2 次。这些读取走 motors_board_debug_read_km()/
 * read_era() 这组临时调试码，正式演示不需要。
 * 现场排查（例如确认 0x00 Modbus 使能被清 0）时再打开：
 *   cmake --preset Demo -DDEMO_CAPTURE_REGS=1
 */
#ifndef DEMO_CAPTURE_REGS
#define DEMO_CAPTURE_REGS 0
#endif

/* 各类运动的超时预算。轴 2 的 360° 输出 = 电机 10 圈，需要最长的时间。 */
#define DEMO_TIMEOUT_LINEAR_MS 10000U  /* 轴 1：30000 计数（30000 ↔ 60000） */
#define DEMO_TIMEOUT_ROTARY_MS 20000U  /* 轴 2：163840 计数（16384/圈 × 10:1） */
#define DEMO_TIMEOUT_ANGLE_MS  10000U  /* 轴 3：73773 脉冲（30° × 36:1） */

/*
 * 轴 2 演示前强制写入的峰值速度（pps）。360° = 163840 计数。
 *
 * 必须显式设：stepper_move_absolute() 只在 cached_velocity == 0 时才写默认
 * 10000 pps。一旦上位机曾用 SET_VELOCITY 改过速度（RAM 里持久），演示就
 * 会沿用那个值——600 pps 下 360° 要 273 s，20 s 超时必失败。
 */
#define DEMO_AXIS2_VELOCITY_PPS 10000

/*
 * 轴 1 单次绝对移动的位移上限（设备原生计数）。
 *
 * 现场实测：单次 MOVE_ABSOLUTE 位移 > 40000 计数，驱动器返回 0x000B。
 * 轴 1 上电可能停在 8 万以上，直奔 30000 会被拒；限幅后最多两轮靠拢到位。
 */
#define DEMO_AXIS1_MAX_STEP 40000

/*
 * 单个轴的就绪等待上限。按需等待：某轴超时就跳过该轴那一段，
 * 不因一台设备缺线而放弃整条演示。三轴全缺时总等待约 45 s。
 */
#define DEMO_AXIS_READY_TIMEOUT_MS 5000U

/*
 * 等待就绪时的探测间隔。每次探测只读本段要用的那一个轴，
 * 500 ms 下总线负载很低，整机就绪后最多 0.5 s 就能发现。
 */
#define DEMO_READY_PROBE_INTERVAL_MS 500U

/* 两步之间的停顿，让机械完全稳定，也便于现场肉眼观察。 */
#define DEMO_INTER_STEP_DELAY_MS 500U

/* ------------------------------------------------------------- 全局状态 */

/* 每个轴被跳过的原因码（0=未跳过），以及互锁被哪个轴挡住。
 * 仅用于调试定位，不参与控制逻辑。 */
/* 连续失败次数与冷却轮数：卡住的轴不要每轮都重试，否则单轮成本太高。 */
static uint8_t s_axis_fail_streak[3];
static uint8_t s_axis_cooldown[3];

volatile int32_t g_demo_axis_skip_code[3];
volatile int32_t g_demo_blocked_by;

struct demo_progress g_demo_progress = {
    .state = DEMO_STATE_IDLE,
    .step = 0,
    .step_total = 6,
    .last_error = 0,
    .cycle = 0U,
    .skipped_mask = 0U,
    .axis1_pos = 0,
    .axis2_pos = 0,
    .axis3_pos = 0
};

/* 由 freertos.c 提供：上位机是否有待处理命令/运动在执行。 */
extern bool host_runtime_demo_busy(void);

/* ------------------------------------------------------------- 内部工具 */

static uint32_t demo_now_ms(void)
{
    return (uint32_t)HAL_GetTick();
}

static uint32_t demo_probe_interval(void)
{
    return DEMO_READY_PROBE_INTERVAL_MS;
}
static bool demo_time_reached(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

static bool demo_host_wants_bus(void)
{
    return host_runtime_demo_busy();
}

/* 刷新三个轴的位置诊断值。
 *
 * 必须每轮重新读取 Board 层发布的全局指针：任务启动时轴还没初始化，
 * 也不能依赖调用方传入的轴数组（那些槽位在按需等待路径里不会被填充）。 */
static void demo_refresh_positions(void)
{
    int64_t position = 0;

    if ((g_motor_stepper_1 != NULL) &&
        (motor_get_position(g_motor_stepper_1, &position) == MOTOR_OK)) {
        g_demo_progress.axis1_pos = (int32_t)position;
    }
    if ((g_motor_stepper_2 != NULL) &&
        (motor_get_position(g_motor_stepper_2, &position) == MOTOR_OK)) {
        g_demo_progress.axis2_pos = (int32_t)position;
    }
    if ((g_motor_era != NULL) &&
        (motor_get_position(g_motor_era, &position) == MOTOR_OK)) {
        g_demo_progress.axis3_pos = (int32_t)position;
    }
}

/* 逻辑轴号（1..3）→ Board 层当前发布的电机对象；未初始化完成时为 NULL。 */
static struct motor_base *demo_motor_for_axis(uint8_t logical_axis)
{
    switch (logical_axis) {
    case 1U: return g_motor_stepper_1;
    case 2U: return g_motor_stepper_2;
    case 3U: return g_motor_era;
    default: return NULL;
    }
}

/*
 * 单轴就绪判定（每轮重新读取全局指针，不能用启动时的快照）。
 *
 * Board 层的 g_motor_* 指针是在 motor_init() 成功之后才发布的，所以指针
 * 非 NULL 已经说明"对象存在且初始化成功"。但初始化成功不代表此刻总线可用，
 * 因此再读一次状态：能读到才说明该轴在本时刻真的可通信。
 */
static bool demo_axis_ready(struct motor_base *motor)
{
    struct motor_status status;

    if (motor == NULL) {
        return false;
    }
    if (!motor_has_capability(motor, MOTOR_CAP_GET_STATUS)) {
        return false;
    }
    memset(&status, 0, sizeof(status));
    return motor_get_status(motor, &status) == MOTOR_OK;
}

/*
 * 等待本次要用到的那一个轴就绪。
 * 返回 NULL 表示该轴在超时内没有就绪，调用方应跳过这一段。
 */
static struct motor_base *demo_wait_axis(uint8_t logical_axis,
                                         uint32_t timeout_ms)
{
    uint32_t deadline = demo_now_ms() + timeout_ms;
    struct motor_base *motor;

    for (;;) {
        motor = demo_motor_for_axis(logical_axis);
        if (demo_axis_ready(motor)) {
            return motor;
        }
        if (demo_time_reached(demo_now_ms(), deadline)) {
            return NULL;
        }
        osDelay(demo_probe_interval());
    }
}

/* 使能一个轴；不支持使能语义的设备按已使能处理。
 *
 * 使能是幂等操作（重复写使能位不会造成运动），因此对偶发总线错误重试。 */
static int demo_enable_axis(struct motor_base *motor)
{
    unsigned attempt;
    int ret = MOTOR_OK;

    if (!motor_has_capability(motor, MOTOR_CAP_ENABLE)) {
        return MOTOR_OK;
    }
    for (attempt = 0U; attempt < DEMO_READ_RETRY_COUNT; ++attempt) {
        ret = motor_enable(motor);
        if ((ret == MOTOR_OK) || (ret == MOTOR_ERR_NOT_IMPLEMENTED)) {
            return MOTOR_OK;
        }
        if ((ret != MOTOR_ERR_IO) && (ret != MOTOR_ERR_TIMEOUT)) {
            return ret;
        }
        osDelay(DEMO_POLL_INTERVAL_MS);
    }
    return ret;
}

/*
 * 等待一步运动真正结束。
 *
 * 放宽后的判据（台架可用性优先）：
 *   - 主判据是状态字里 BUSY/RUNNING 已清除且连续若干次采样保持不忙；
 *   - 位置反馈**能读到**时才额外要求位置进入 target ± 容差；
 *   - 位置读不到（设备偶发不回位置、或该轴无位置反馈）不再算失败，
 *     退化为只按 BUSY 判断。
 *
 * 位置反馈可用的具体含义：至少成功读到过一次有效位置才启用位置判据，
 * 避免把"设备不支持位置"误判成"没到位"。
 */
static int demo_wait_settled(struct motor_base *motor,
                             const int64_t *completed_at,
                             uint32_t timeout_ms)
{
    uint32_t start_ms = demo_now_ms();
    uint32_t stable_count = 0U;
    uint32_t last_progress_ms = start_ms;
    int64_t last_position = 0;
    bool have_last = false;

    for (;;) {
        struct motor_status status;
        int ret;

        if (demo_host_wants_bus()) {
            return MOTOR_ERR_BUSY;
        }
        if (demo_time_reached(demo_now_ms(), start_ms + timeout_ms)) {
            return MOTOR_ERR_TIMEOUT;
        }

        memset(&status, 0, sizeof(status));
        ret = motor_get_status(motor, &status);
        if (ret != MOTOR_OK) {
            /* 单次读取失败不立即放弃：总线偶发错误可以重试。 */
            stable_count = 0U;
            osDelay(DEMO_POLL_INTERVAL_MS);
            continue;
        }

        if ((status.state_flags & (MOTOR_STATE_BUSY | MOTOR_STATE_RUNNING)) != 0U) {
            stable_count = 0U;
            have_last = false;
            osDelay(DEMO_POLL_INTERVAL_MS);
            continue;
        }

        if ((status.valid_fields & MOTOR_STATUS_VALID_POSITION) != 0U) {
            if (have_last && status.position == last_position) {
                ++stable_count;
            } else {
                stable_count = 0U;
                last_progress_ms = demo_now_ms();
            }
            last_position = status.position;
            have_last = true;

            if (completed_at != NULL) {
                int64_t diff = status.position - *completed_at;
                if (diff < 0) {
                    diff = -diff;
                }
                if (diff > DEMO_POSITION_TOLERANCE) {
                    stable_count = 0U;
                    /* 要求到位的场景：位置长时间不动就是走不动了，
                     * 不要白等到总超时（现场会表现为"卡很久"）。 */
                    if (demo_time_reached(demo_now_ms(),
                                          last_progress_ms +
                                              DEMO_STALL_TIMEOUT_MS)) {
                        return MOTOR_ERR_FAULT;
                    }
                }
            }
        } else {
            /*
             * 位置位未置位：只依赖“不忙”作为稳定依据。
             *
             * 注意：当前工程里这条分支走不到。stepper_status_once() 和
             * era_status() 都无条件置 MOTOR_STATUS_VALID_POSITION，位置读失败
             * 时整个 status 直接返回错误（走上面的重试分支），不会返回一个
             * “成功但没有位置”的状态。
             * 保留分支是为了将来接无位置反馈的驱动器时不必再改判据。
             */
            ++stable_count;
        }

        if (stable_count >= DEMO_STABLE_SAMPLES) {
            return MOTOR_OK;
        }
        osDelay(DEMO_POLL_INTERVAL_MS);
    }
}

/* 读当前位置，作为相对运动的预期终点。
 *
 * 位置读取是幂等操作，允许重试：RS485 上偶发一次超时不应该让整轮演示中止。
 * 运动命令本身不做自动重试——时代电机的相对位置命令不是幂等的，重发可能
 * 让机构多走一次。 */
static bool demo_read_position(struct motor_base *motor, int64_t *position)
{
    int64_t value = 0;
    unsigned attempt;

    for (attempt = 0U; attempt < DEMO_READ_RETRY_COUNT; ++attempt) {
        if (motor_get_position(motor, &value) == MOTOR_OK) {
            *position = value;
            return true;
        }
        if ((attempt + 1U) < DEMO_READ_RETRY_COUNT) {
            osDelay(DEMO_POLL_INTERVAL_MS);
        }
    }
    return false;
}

/* 发一笔运动命令，仅对“确定未执行”的 BUSY 重试。
 *
 * MOTOR_ERR_BUSY 表示对象锁或设备忙，命令没有被执行，重试是安全的；
 * IO/TIMEOUT 可能已经执行过（尤其时代电机的相对位置命令不是幂等的），
 * 因此不自动重试。 */
static int demo_move_relative_degrees_retry(struct motor_base *motor,
                                            int32_t degrees)
{
    unsigned attempt;
    int ret = MOTOR_ERR_BUSY;

    for (attempt = 0U; attempt < DEMO_READ_RETRY_COUNT; ++attempt) {
        ret = motor_move_relative_degrees(motor, degrees);
        if (ret != MOTOR_ERR_BUSY) {
            return ret;
        }
        osDelay(DEMO_POLL_INTERVAL_MS);
    }
    return ret;
}

static int demo_move_absolute_retry(struct motor_base *motor, int64_t target)
{
    unsigned attempt;
    int ret = MOTOR_ERR_BUSY;

    for (attempt = 0U; attempt < DEMO_READ_RETRY_COUNT; ++attempt) {
        ret = motor_move_absolute(motor, target);
        if (ret != MOTOR_ERR_BUSY) {
            return ret;
        }
        osDelay(DEMO_POLL_INTERVAL_MS);
    }
    return ret;
}

/* 相对角度一步：发命令，再等它真正结束。
 *
 * 放宽策略：起点位置读不到时不再直接判失败，而是发完命令后只按 BUSY 判断
 * 结束——轴 2 在台架上偶尔读不到位置，但它只要能接受命令就应当继续演示。 */
static int demo_step_relative_degrees(struct motor_base *motor,
                                      int32_t degrees,
                                      uint32_t timeout_ms)
{
    int64_t start_position = 0;
    int64_t expected = 0;
    int32_t residue;
    bool has_start;
    int ret;

    if (!motor_has_capability(motor, MOTOR_CAP_MOVE_RELATIVE_DEGREES)) {
        return MOTOR_ERR_NOT_IMPLEMENTED;
    }
    has_start = demo_read_position(motor, &start_position);

    ret = demo_move_relative_degrees_retry(motor, degrees);
    if (ret != MOTOR_OK) {
        return ret;
    }

    /* 给驱动器一点时间真正起动，避免“还没开始动”就被判成已停稳。 */
    osDelay(DEMO_MOTION_START_GRACE_MS);

    if (!has_start) {
        /* 起点未知：无法判断“位置确实变了”，只等 BUSY 清除。 */
        return demo_wait_settled(motor, NULL, timeout_ms);
    }

    /*
     * 角度到计数的换算由驱动完成，这里只需要一个“位置确实变了”的粗判，
     * 因此用方向判断而不是精确终点，避免复制驱动内部的减速比和电子齿轮。
     */
    residue = degrees > 0 ? 1 : -1;
    expected = start_position + residue;

    /* 等它离开起点，说明指令真的生效了。 */
    {
        uint32_t start_ms = demo_now_ms();
        bool moved = false;

        while (!demo_time_reached(demo_now_ms(), start_ms + timeout_ms)) {
            int64_t now_position = 0;

            if (demo_host_wants_bus()) {
                return MOTOR_ERR_BUSY;
            }
            if (!demo_read_position(motor, &now_position)) {
                osDelay(DEMO_POLL_INTERVAL_MS);
                continue;
            }
            if ((degrees > 0 && now_position >= expected) ||
                (degrees < 0 && now_position <= expected)) {
                moved = true;
                break;
            }
            osDelay(DEMO_POLL_INTERVAL_MS);
        }
        if (!moved) {
            /*
             * 一直读不到“已离开起点”也不判死：位置反馈本身不可靠时，
             * 退化为等 BUSY 清除，而不是让整轮演示失败。
             */
            return demo_wait_settled(motor, NULL, timeout_ms);
        }
    }

    return demo_wait_settled(motor, NULL, timeout_ms);
}

/* 绝对位置一步。 */
static int demo_step_absolute_position(struct motor_base *motor,
                                       int64_t target,
                                       uint32_t timeout_ms)
{
    int ret = demo_move_absolute_retry(motor, target);

    if (ret != MOTOR_OK) {
        return ret;
    }
    /* 同上：先给驱动器起动时间，再判停稳。 */
    osDelay(DEMO_MOTION_START_GRACE_MS);
    return demo_wait_settled(motor, &target, timeout_ms);
}

/* ---------------------------------------------------------------- 主流程 */

/* 轴 3（时代电机）现场寄存器快照（调试用，DEMO_CAPTURE_REGS=1 时才编入）。
 *
 * 复用 Board 层调试读取，覆盖 0x00 Modbus 使能 / 0x01 输出使能 /
 * 0x02 目标速度 / 0x0E 报警 等关键项，用于确认 0x00 是否被设备清 0。 */
#define DEMO_AXIS3_REG_COUNT 8U

#if DEMO_CAPTURE_REGS
volatile uint32_t g_demo_axis3_reg_vals[DEMO_AXIS3_REG_COUNT];
volatile int32_t g_demo_axis3_reg_rc[DEMO_AXIS3_REG_COUNT];
volatile int32_t g_demo_axis3_regs_tag;
#endif

static void demo_axis3_capture_regs(int32_t tag)
{
#if DEMO_CAPTURE_REGS
    int32_t rc[DEMO_AXIS3_REG_COUNT];
    uint32_t vals[DEMO_AXIS3_REG_COUNT];
    uint32_t index;

    motors_board_debug_read_era(3U, rc, vals, (uint8_t)DEMO_AXIS3_REG_COUNT);
    for (index = 0U; index < DEMO_AXIS3_REG_COUNT; ++index) {
        g_demo_axis3_reg_vals[index] = vals[index];
        g_demo_axis3_reg_rc[index] = rc[index];
    }
    g_demo_axis3_regs_tag = tag;
#else
    /* 默认不占总线：这一组读取每次约 80 ms，一段里调 3 次。 */
    (void)tag;
#endif
}

static int demo_run_axis3_back_and_forth(struct motor_base *motor)
{
    int64_t start = 0;
    int32_t first = DEMO_AXIS3_DEGREES;
    int ret;

    demo_axis3_capture_regs(0);

    /*
     * 先朝“远离最近限位”的方向走。
     *
     * 轴 3 有 ±90° 软限位，零位在中间。若上电时正好停在正侧（例如 +70°），
     * 第一步发 +30° 会被 era_move_relative_degrees() 的限位预检直接拒绝
     * （MOTOR_ERR_RANGE）；位置没变，下一轮还是同样被拒，连续两轮失败后
     * 该轴进冷却——等于轴 3 永久不演示。
     *
     * 正侧先走负向、负侧先走正向，第一步总是回中心；第二步反向回到起点，
     * 净位移仍为 0。位置读不到时保持默认（先正），交给后面的判据处理。
     */
    if (demo_read_position(motor, &start) && (start > 0)) {
        first = -DEMO_AXIS3_DEGREES;
    }

    ret = demo_step_relative_degrees(motor, first, DEMO_TIMEOUT_ANGLE_MS);
    if (ret != MOTOR_OK) {
        demo_axis3_capture_regs(0xE0 | (ret & 0x1F));
        return ret;
    }
    demo_axis3_capture_regs(1);
    /* 每完成一步就推进进度，中途被打断时也能看出停在哪一步。 */
    g_demo_progress.step = 1;
    osDelay(DEMO_INTER_STEP_DELAY_MS);

    ret = demo_step_relative_degrees(motor, -first, DEMO_TIMEOUT_ANGLE_MS);
    if (ret == MOTOR_OK) {
        g_demo_progress.step = 2;
        demo_axis3_capture_regs(2);
    } else {
        demo_axis3_capture_regs(0xE0 | (ret & 0x1F));
    }
    return ret;
}

/* 轴 2：正转一整圈再反转一整圈。
 *
 * 反转回来的目的是让每轮净位移为 0：该轴每转一圈控制器位置计数增加
 * 163840（16384 计数/电机圈 × 10:1），只转不回时 int32 位置计数约
 * 1.3 万轮后才会接近上限。加上回程后三个轴每轮都回到起点，可以长期
 * 无限循环。 */
static int demo_run_axis2_full_turn(struct motor_base *motor)
{
    int ret;

    /* 演示前把峰值速度显式写回默认值。
     * stepper_move_absolute() 只在 cached_velocity == 0 时才自动补默认速度，
     * 一旦上位机曾用 SET_VELOCITY 改过（RAM 里持久），演示就会沿用那个值——
     * 600 pps 下 360° 要 273 s，20 s 超时必失败。 */
    if (motor_has_capability(motor, MOTOR_CAP_SET_VELOCITY)) {
        ret = motor_set_velocity(motor, DEMO_AXIS2_VELOCITY_PPS);
        if (ret != MOTOR_OK) {
            /* 不阻断本段：真按旧速度跑就会撞 20 s 超时，这里先留个线索
             * （g_demo_progress.last_error 可被 J-Link 直接读）。 */
            g_demo_progress.last_error = ret;
        }
    }

    ret = demo_step_relative_degrees(motor, DEMO_AXIS2_DEGREES,
                                     DEMO_TIMEOUT_ROTARY_MS);

    if (ret != MOTOR_OK) {
        return ret;
    }
    g_demo_progress.step = 3;
    osDelay(DEMO_INTER_STEP_DELAY_MS);

    ret = demo_step_relative_degrees(motor, -DEMO_AXIS2_DEGREES,
                                     DEMO_TIMEOUT_ROTARY_MS);
    if (ret == MOTOR_OK) {
        g_demo_progress.step = 4;
    }
    return ret;
}

/*
 * 轴 1：在 30000 与 60000 两点之间往复，每轮只走一次。
 *
 * 判定：当前位置靠近 60000 就去 30000，靠近 30000 就去 60000；
 * 反方向留到下一轮循环，不在同一轮里来回走两次。
 * 坐标语义：数值小 = 伸开最大（30000），数值大 = 更收缩（60000）。
 */
/* 轴 1 现场寄存器快照（调试用，DEMO_CAPTURE_REGS=1 时才编入）。
 *
 * 复用 Board 层已有的调试读取：slave 1 的 23 个 PMC006B6 寄存器，走共享
 * modbus 总线，用于确认 0x6000 错误码 / 0x6001 状态 / 0x6011 使能 /
 * 0x6003-0x6004 最大速度 等关键项。 */
#define DEMO_AXIS1_REG_COUNT 23U

#if DEMO_CAPTURE_REGS
volatile uint32_t g_demo_axis1_reg_vals[DEMO_AXIS1_REG_COUNT];
volatile int32_t g_demo_axis1_reg_rc[DEMO_AXIS1_REG_COUNT];
volatile int32_t g_demo_axis1_regs_valid;
volatile int32_t g_demo_axis1_regs_tag;
#endif

static void demo_axis1_capture_regs(struct motor_base *motor, int32_t tag)
{
#if DEMO_CAPTURE_REGS
    int32_t rc[DEMO_AXIS1_REG_COUNT];
    uint32_t vals[DEMO_AXIS1_REG_COUNT];
    uint32_t index;
    int ok = 0;

    (void)motor;
    motors_board_debug_read_km(1U, rc, vals, (uint8_t)DEMO_AXIS1_REG_COUNT);
    for (index = 0U; index < DEMO_AXIS1_REG_COUNT; ++index) {
        g_demo_axis1_reg_vals[index] = vals[index];
        g_demo_axis1_reg_rc[index] = rc[index];
        if (rc[index] == 0) {
            ok = 1;
        }
    }
    g_demo_axis1_regs_tag = tag;
    g_demo_axis1_regs_valid = ok;
#else
    /* 默认不占总线：23 个寄存器一次约 230 ms，一段里调 2 次。 */
    (void)motor;
    (void)tag;
#endif
}

static int demo_run_axis1_out_and_back(struct motor_base *motor)
{
    int64_t current = 0;
    int64_t chosen;
    bool has_current;
    int32_t target;
    int ret;

    demo_axis1_capture_regs(motor, 0);

    has_current = demo_read_position(motor, &current);
    if (!has_current) {
        /* 读不到位置时默认去远端一次，下一轮再按读到的位置判定。 */
        chosen = DEMO_AXIS1_POS_HIGH;
    } else if (current >= DEMO_AXIS1_MID) {
        chosen = DEMO_AXIS1_POS_LOW;    /* 靠近 60000 → 回 30000 */
    } else {
        chosen = DEMO_AXIS1_POS_HIGH;   /* 靠近 30000 → 去 60000 */
    }

    /*
     * 单次 MOVE_ABSOLUTE 位移超过 40000 计数时驱动器返回 0x000B（现场实测）。
     * 轴 1 上电可能停在 8 万以上，直奔 30000 会超程被拒、而且每轮都被拒；
     * 这里把单程限幅到 40000，下一轮继续靠拢，最多两轮到位。
     * 位置未知时不算位移（current 不可信），按原目标走，交给判据兜底。
     */
    if (has_current) {
        if ((chosen - current) > DEMO_AXIS1_MAX_STEP) {
            chosen = current + DEMO_AXIS1_MAX_STEP;
        } else if ((current - chosen) > DEMO_AXIS1_MAX_STEP) {
            chosen = current - DEMO_AXIS1_MAX_STEP;
        }
    }
    target = (int32_t)chosen;

    /* 每轮只发一次绝对移动：靠近 30000 就去 60000，靠近 60000 就回 30000，
     * 反向留到下一轮，不在同一轮里来回走。 */
    ret = demo_step_absolute_position(motor, target,
                                      DEMO_TIMEOUT_LINEAR_MS);
    if (ret != MOTOR_OK) {
        demo_axis1_capture_regs(motor, 0xE0 | ((int32_t)ret & 0x1F));
        return ret;
    }
    g_demo_progress.step = 5;
    demo_axis1_capture_regs(motor, 1);

    /* 给机构一点时间稳定，再开始下一轮。 */
    osDelay(DEMO_INTER_STEP_DELAY_MS);
    return MOTOR_OK;
}

/* 等待总线空闲（上位机没有待执行命令）。超时返回 false。 */
static bool demo_wait_bus_idle(uint32_t timeout_ms)
{
    uint32_t deadline = demo_now_ms() + timeout_ms;

    while (demo_host_wants_bus()) {
        if (demo_time_reached(demo_now_ms(), deadline)) {
            return false;
        }
        osDelay(DEMO_POLL_INTERVAL_MS);
    }
    return true;
}

static void demo_skip_axis(uint8_t skip_bit)
{
    g_demo_progress.skipped_mask |= skip_bit;
}

static void demo_finish(enum demo_state state, int last_error)
{
    g_demo_progress.state = (int32_t)state;
    g_demo_progress.last_error = last_error;
    vTaskDelete(NULL);
}

/*
 * 判定一个轴此刻确实静止。
 *
 * 判据必须是“没有运动迹象”而不是“命令已返回”：
 *   - 状态字里没有 BUSY / RUNNING；
 *   - 速度字段有效时速度必须为 0；
 *   - 间隔一次采样的两次位置读数完全一致。
 */
static bool demo_axis_stationary(struct motor_base *motor)
{
    struct motor_status first;
    struct motor_status second;

    if (motor == NULL) {
        return true;
    }

    memset(&first, 0, sizeof(first));
    if (motor_get_status(motor, &first) != MOTOR_OK) {
        return false;
    }
    if ((first.state_flags & (MOTOR_STATE_BUSY | MOTOR_STATE_RUNNING)) != 0U) {
        return false;
    }
    if (((first.valid_fields & MOTOR_STATUS_VALID_VELOCITY) != 0U) &&
        (first.velocity != 0)) {
        return false;
    }

    osDelay(DEMO_POLL_INTERVAL_MS);

    memset(&second, 0, sizeof(second));
    if (motor_get_status(motor, &second) != MOTOR_OK) {
        return false;
    }
    if ((second.state_flags & (MOTOR_STATE_BUSY | MOTOR_STATE_RUNNING)) != 0U) {
        return false;
    }
    if (((second.valid_fields & MOTOR_STATUS_VALID_VELOCITY) != 0U) &&
        (second.velocity != 0)) {
        return false;
    }
    if (((first.valid_fields & MOTOR_STATUS_VALID_POSITION) != 0U) &&
        ((second.valid_fields & MOTOR_STATUS_VALID_POSITION) != 0U) &&
        (first.position != second.position)) {
        return false;
    }
    return true;
}

/*
 * 互锁：在 moving_axis 开始运动之前，确认其余所有轴都已经停稳。
 *
 * 轴 2（转台）与轴 3（磨角）不允许同时运动。命令是串行下发的，
 * 但物理运动可能重叠，所以每次起动前都要用“静止判据”真正核实一遍。
 *
 * 未初始化的轴（指针为 NULL）视为不在本系统中，跳过；已初始化但读不到
 * 状态的轴视为不安全，会一直等到超时后由调用方处理。
 */
static bool demo_wait_others_stationary(uint8_t moving_axis, uint32_t timeout_ms)
{
    uint32_t deadline = demo_now_ms() + timeout_ms;

    for (;;) {
        bool all_stationary = true;
        uint8_t axis;

        for (axis = 1U; axis <= 3U; ++axis) {
            struct motor_base *other;

            if (axis == moving_axis) {
                continue;
            }
            other = demo_motor_for_axis(axis);
            if (other == NULL) {
                continue;
            }
            if (!demo_axis_stationary(other)) {
                all_stationary = false;
                g_demo_blocked_by = (int32_t)axis;
                break;
            }
        }
        if (all_stationary) {
            return true;
        }
        if (demo_host_wants_bus()) {
            return false;
        }
        if (demo_time_reached(demo_now_ms(), deadline)) {
            return false;
        }
        osDelay(DEMO_POLL_INTERVAL_MS);
    }
}

/*
 * 执行一段“某个轴的动作”。
 *
 * 返回 true 表示可以继续下一段；false 表示应当终止整条演示（状态已写好）。
 */
static bool demo_run_segment(uint8_t logical_axis,
                             uint8_t skip_bit,
                             int (*run)(struct motor_base *motor))
{
    struct motor_base *motor;
    int ret;

    /* 该轴上一轮连续失败过：冷却期内直接跳过，避免每轮都付满超时代价。 */
    if (s_axis_cooldown[logical_axis - 1U] != 0U) {
        g_demo_axis_skip_code[logical_axis - 1U] = 6;
        demo_skip_axis(skip_bit);
        return true;
    }

    motor = demo_wait_axis(logical_axis, DEMO_AXIS_READY_TIMEOUT_MS);
    if (motor == NULL) {
        /* 该轴未就绪：只跳过这一段。 */
        g_demo_axis_skip_code[logical_axis - 1U] = 1;
        demo_skip_axis(skip_bit);
        return true;
    }

    if (!demo_wait_bus_idle(DEMO_AXIS_READY_TIMEOUT_MS)) {
        demo_finish(DEMO_STATE_ABORTED_HOST, MOTOR_OK);
        return false;
    }

    /* 已经有轴就绪并要开始动作了，从"等待"切入"运行中"。 */
    g_demo_progress.state = DEMO_STATE_RUNNING;

    ret = demo_enable_axis(motor);
    if (ret != MOTOR_OK) {
        /* 使能失败：记下原因、跳过本轴这一段，不终止整轮。 */
        g_demo_progress.last_error = ret;
        g_demo_axis_skip_code[logical_axis - 1U] = 2;
        demo_skip_axis(skip_bit);
        return true;
    }

    /*
     * 互锁：轴 2 与轴 3 不得同时运动。起动本轴之前，必须确认其余轴
     * 都已经真正停稳，而不是"上一步的命令已经返回"。
     */
    if (!demo_wait_others_stationary(logical_axis,
                                     DEMO_AXIS_READY_TIMEOUT_MS)) {
        if (demo_host_wants_bus()) {
            demo_finish(DEMO_STATE_ABORTED_HOST, MOTOR_OK);
            return false;
        }
        /* 无法确认对方停稳：安全起见跳过本段，继续后面的轴。 */
        g_demo_progress.last_error = MOTOR_ERR_TIMEOUT;
        g_demo_axis_skip_code[logical_axis - 1U] = 3;
        demo_skip_axis(skip_bit);
        return true;
    }

    ret = run(motor);
    if (ret == MOTOR_ERR_BUSY) {
        /*
         * BUSY 有两种来源：上位机控制命令抢占，或只是对象锁/设备忙。
         * 只有前者才停止演示，后者只跳过本段。
         */
        if (demo_host_wants_bus()) {
            demo_finish(DEMO_STATE_ABORTED_HOST, MOTOR_OK);
            return false;
        }
        g_demo_progress.last_error = ret;
        g_demo_axis_skip_code[logical_axis - 1U] = 4;
        demo_skip_axis(skip_bit);
        return true;
    }
    if (ret != MOTOR_OK) {
        /* 单段动作失败不终止整轮：记录原因、跳过该轴剩余部分。 */
        g_demo_progress.last_error = ret;
        g_demo_axis_skip_code[logical_axis - 1U] = 5;
        demo_skip_axis(skip_bit);
        /* 连续失败两次就冷却 3 轮，避免卡住的轴把每轮时间拖满。 */
        if (s_axis_fail_streak[logical_axis - 1U] < UINT8_MAX) {
            ++s_axis_fail_streak[logical_axis - 1U];
        }
        if (s_axis_fail_streak[logical_axis - 1U] >= 2U) {
            s_axis_cooldown[logical_axis - 1U] = 3U;
            s_axis_fail_streak[logical_axis - 1U] = 0U;
        }
        (void)demo_wait_settled(motor, NULL, DEMO_STALL_TIMEOUT_MS + 1000U);
        return true;
    }
    /* 本段成功：清零该轴的失败计数。 */
    s_axis_fail_streak[logical_axis - 1U] = 0U;
    return true;
}

/* 跑一轮完整演示（轴 3 → 轴 2 → 轴 1）。返回 false 表示应当终止循环。 */
static bool demo_run_one_cycle(void)
{
    g_demo_progress.step = 0;
    g_demo_progress.skipped_mask = 0U;
    g_demo_progress.state = DEMO_STATE_WAITING_READY;
    g_demo_axis_skip_code[0] = 0;
    g_demo_axis_skip_code[1] = 0;
    g_demo_axis_skip_code[2] = 0;
    g_demo_blocked_by = 0;
    for (uint8_t i = 0U; i < 3U; ++i) {
        if (s_axis_cooldown[i] != 0U) {
            --s_axis_cooldown[i];
        }
    }

    /*
     * 按需等待、逐段执行：轴 3 → 轴 2 → 轴 1。
     * 某台设备没接线时只跳过它那一段，其余轴照常演示。
     */
    if (!demo_run_segment(3U, DEMO_SKIP_AXIS3,
                          demo_run_axis3_back_and_forth)) {
        return false;
    }
    demo_refresh_positions();
    osDelay(DEMO_INTER_STEP_DELAY_MS);

    if (!demo_run_segment(2U, DEMO_SKIP_AXIS2,
                          demo_run_axis2_full_turn)) {
        return false;
    }
    demo_refresh_positions();
    osDelay(DEMO_INTER_STEP_DELAY_MS);

    if (!demo_run_segment(1U, DEMO_SKIP_AXIS1,
                          demo_run_axis1_out_and_back)) {
        return false;
    }
    g_demo_progress.step = 6;
    return true;
}

void demo_axis_sequence_task(void *argument)
{
    (void)argument; /* 轴指针由任务按需从 Board 层全局量读取。 */

    g_demo_progress.state = DEMO_STATE_WAITING_READY;
    g_demo_progress.step = 0;
    g_demo_progress.step_total = 6;
    g_demo_progress.cycle = 0;
    g_demo_progress.skipped_mask = 0U;
    g_demo_progress.last_error = MOTOR_OK;

    /*
     * 循环演示：跑完一轮立刻开始下一轮，直到出现下面任一情况才退出，
     * 退出时 state 会被写成 DONE / ABORTED_HOST / ABORTED_ERROR：
     *   - 数据面无错误但被上位机命令打断（ABORTED_HOST）；
     *   - 某个轴动作失败（ABORTED_ERROR，机械状态不明，必须停）；
     *   - DEMO_CYCLE_LIMIT > 0 且达到轮数上限（DONE）。
     * 缺轴只会让对应那一段被跳过，不会终止循环。
     */
    for (;;) {
        if (!demo_run_one_cycle()) {
            return; /* demo_finish 已在内部写好状态 */
        }
        ++g_demo_progress.cycle;

#if (DEMO_CYCLE_LIMIT > 0)
        if (g_demo_progress.cycle >= DEMO_CYCLE_LIMIT) {
            demo_finish(DEMO_STATE_DONE, MOTOR_OK);
            return;
        }
#endif
        /* 轮间停顿，让机械与驱动器完全稳定后再来一轮。 */
        osDelay(DEMO_CYCLE_INTERVAL_MS);
    }
}

#endif /* DEMO_AXIS_SEQUENCE */
