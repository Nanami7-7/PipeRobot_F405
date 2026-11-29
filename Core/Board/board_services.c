#include "board_services.h"

#include <string.h>

#include "spi.h"

/* Current board header mapping (PA9/PA10 stay with USART1). */
#define BOARD_AUX_Q0_0_PORT GPIOA
#define BOARD_AUX_Q0_0_PIN  GPIO_PIN_8
#define BOARD_AUX_Q0_1_PORT GPIOC
#define BOARD_AUX_Q0_1_PIN  GPIO_PIN_6
#define BOARD_AUX_Q0_2_PORT GPIOC
#define BOARD_AUX_Q0_2_PIN  GPIO_PIN_7

struct board_gpio_output {
    GPIO_TypeDef *port;
    uint16_t pin;
};

/* The singleton is initialized before the RTOS starts and then shared read-only
 * by the host runtime, except for the diagnostics object itself. */
static struct board_services g_board_services;

static int board_gpio_write(void *context, bool level)
{
    const struct board_gpio_output *output =
        (const struct board_gpio_output *)context;

    if (output == NULL || output->port == NULL || output->pin == 0U) {
        return AUX_IO_ERR_INVALID_ARGUMENT;
    }

    /* The MOSFET input module is documented as high-level active. */
    HAL_GPIO_WritePin(output->port, output->pin,
                      level ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return AUX_IO_OK;
}

static struct board_gpio_output g_aux_q0_0 = {
    BOARD_AUX_Q0_0_PORT, BOARD_AUX_Q0_0_PIN
};
static struct board_gpio_output g_aux_q0_1 = {
    BOARD_AUX_Q0_1_PORT, BOARD_AUX_Q0_1_PIN
};
static struct board_gpio_output g_aux_q0_2 = {
    BOARD_AUX_Q0_2_PORT, BOARD_AUX_Q0_2_PIN
};

struct board_services *board_services_instance(void)
{
    return &g_board_services;
}

int board_services_early_init(void)
{
    int ret;

    memset(&g_board_services, 0, sizeof(g_board_services));
    ret = stm32_reset_capture_init(&g_board_services.reset_capture);
    if (ret != STM32_RESET_CAPTURE_OK) {
        g_board_services.last_error = BOARD_SERVICES_ERR_RESET_CAPTURE;
        return BOARD_SERVICES_ERR_RESET_CAPTURE;
    }
    return BOARD_SERVICES_OK;
}

int board_services_init_aux_io(void)
{
    const struct aux_io_config config = {
        { &g_aux_q0_0, board_gpio_write },
        { &g_aux_q0_1, board_gpio_write },
        { &g_aux_q0_2, board_gpio_write }
    };
    int ret;

    ret = aux_io_init(&g_board_services.aux_io, &config);
    if (ret != AUX_IO_OK) {
        g_board_services.aux_io_ready = 0U;
        g_board_services.last_error = BOARD_SERVICES_ERR_AUX_IO;
        return BOARD_SERVICES_ERR_AUX_IO;
    }

    g_board_services.aux_io_ready = 1U;
    return BOARD_SERVICES_OK;
}

bool board_services_aux_io_is_ready(void)
{
    return g_board_services.aux_io_ready != 0U;
}

struct aux_io *board_services_aux_io(void)
{
    return board_services_aux_io_is_ready() ? &g_board_services.aux_io : NULL;
}

int board_services_capture_reset(void)
{
    int ret;

    /*
     * 【审核修正（第四轮）】新一轮复位原因捕获周期【开始】处清除"已落盘"状态，
     * 使本轮复位原因可以（且只能）记录一次。
     * 原实现把该语句放在函数末尾的 return 之后 ⇒ **不可达代码**
     * ⇒ 跨捕获周期无法重新记录（第二次 capture 后 persist 仍被拦截）。
     */
    g_board_services.reset_reason_recorded = 0U;
    g_board_services.reset_reason_pending = 0U;

    ret = stm32_reset_capture_capture(&g_board_services.reset_capture);
    g_board_services.reset_captured =
        g_board_services.reset_capture.captured ? 1U : 0U;
    g_board_services.reset_capture_error = (ret != STM32_RESET_CAPTURE_OK) ?
        1U : 0U;
    if (ret != STM32_RESET_CAPTURE_OK) {
        /*
         * 捕获失败：**显式清空本次捕获内容**，避免失败路径残留上一轮
         * 的 raw_rcc_flags/reset_captured 而被误用（审核建议）。
         */
        memset(&g_board_services.reset_capture, 0,
               sizeof(g_board_services.reset_capture));
        g_board_services.reset_captured = 0U;
        g_board_services.last_error = BOARD_SERVICES_ERR_RESET_CAPTURE;
        return BOARD_SERVICES_ERR_RESET_CAPTURE;
    }
    if (g_board_services.reset_captured != 0U &&
        g_board_services.reset_capture.raw_rcc_flags != 0U) {
        g_board_services.reset_reason_pending = 1U;
    }
    return BOARD_SERVICES_OK;
}


static void board_services_disable_storage(void)
{
    diagnostics_w25q64_storage_deinit(&g_board_services.diagnostics_storage);
    w25q64_nor_deinit(&g_board_services.nor);
    w25q64_spi2_adapter_deinit(&g_board_services.w25q64_bus);
    memset(&g_board_services.diagnostics_storage_iface, 0,
           sizeof(g_board_services.diagnostics_storage_iface));
    g_board_services.w25q64_present = 0U;
    g_board_services.diagnostics_ready = 0U;
}

int board_services_init_storage(SPI_HandleTypeDef *hspi,
                                GPIO_TypeDef *cs_port,
                                uint16_t cs_pin)
{
    struct w25q64_spi2_adapter_config bus_config;
    int ret;

    if (hspi == NULL || cs_port == NULL || cs_pin == 0U) {
        g_board_services.last_error = BOARD_SERVICES_ERR_INVALID_ARGUMENT;
        return BOARD_SERVICES_ERR_INVALID_ARGUMENT;
    }

    board_services_disable_storage();
    memset(g_board_services.jedec_id, 0, sizeof(g_board_services.jedec_id));

    bus_config.hspi = hspi;
    bus_config.cs_port = cs_port;
    bus_config.cs_pin = cs_pin;
    bus_config.transfer_timeout_ms = W25Q64_SPI2_ADAPTER_DEFAULT_TIMEOUT_MS;
    ret = w25q64_spi2_adapter_init(&g_board_services.w25q64_bus,
                                   &bus_config);
    if (ret != W25Q64_SPI2_ADAPTER_OK) {
        g_board_services.last_error = BOARD_SERVICES_ERR_W25Q64_CONFIGURATION;
        return BOARD_SERVICES_ERR_W25Q64_CONFIGURATION;
    }

    ret = w25q64_spi2_adapter_init_nor(&g_board_services.w25q64_bus,
                                       &g_board_services.nor,
                                       W25Q64_NOR_DEFAULT_TIMEOUT_MS,
                                       W25Q64_NOR_DEFAULT_POLL_MS);
    if (ret != W25Q64_NOR_OK) {
        board_services_disable_storage();
        g_board_services.last_error = BOARD_SERVICES_ERR_W25Q64_CONFIGURATION;
        return BOARD_SERVICES_ERR_W25Q64_CONFIGURATION;
    }

    /*
     * JEDEC 读取重试（实测存在间歇失败，last_error = BOARD_SERVICES_ERR_W25Q64_JEDEC）。
     * 该失败的特征是【SPI 传输成功但返回的 ID 校验不匹配】（见下方判定：
     * ret == W25Q64_NOR_OK 却仍报 JEDEC 错），典型原因是器件上电后尚未就绪、
     * 或首次采样不稳定。重试 3 次可显著提高成功率。
     * 注意：本函数在 osKernelStart() 之前执行；启动路径不得调用依赖调度器的
     * 阻塞式 RTOS 原语。这里的 NOR SPI 访问是 HAL 阻塞传输，不使用 RTOS 锁。
     */
    {
        uint8_t attempt;
        uint8_t last_ret = W25Q64_NOR_ERR_IO;

        for (attempt = 0U; attempt < 3U; ++attempt) {
            memset(g_board_services.jedec_id, 0, sizeof(g_board_services.jedec_id));
            ret = w25q64_nor_read_jedec_id(&g_board_services.nor,
                                           g_board_services.jedec_id);
            last_ret = (uint8_t)(ret & 0xFF);
            if (ret == W25Q64_NOR_OK &&
                w25q64_nor_is_expected_jedec_id(g_board_services.jedec_id)) {
                break;      /* 读取且校验通过 */
            }
            if (attempt + 1U < 3U) {
                HAL_Delay(2U);   /* 给器件上电/复位后一点就绪时间 */
            }
        }
        (void)last_ret;
    }
    if (ret != W25Q64_NOR_OK ||
        !w25q64_nor_is_expected_jedec_id(g_board_services.jedec_id)) {
        board_services_disable_storage();
        g_board_services.last_error =
            ret == W25Q64_NOR_OK ? BOARD_SERVICES_ERR_W25Q64_JEDEC :
                                   BOARD_SERVICES_ERR_W25Q64_NOT_PRESENT;
        return g_board_services.last_error;
    }
    g_board_services.w25q64_present = 1U;

    ret = w25q64_nor_layout_default(&g_board_services.layout);
    if (ret != W25Q64_NOR_OK ||
        w25q64_nor_layout_validate(&g_board_services.layout) != W25Q64_NOR_OK) {
        board_services_disable_storage();
        g_board_services.last_error = BOARD_SERVICES_ERR_W25Q64_CONFIGURATION;
        return BOARD_SERVICES_ERR_W25Q64_CONFIGURATION;
    }

    /* Use only the confirmed diagnostics event-journal region.  No startup
     * formatting/erase is performed; blank/bad records are handled by
     * diagnostics_init(). */
    ret = diagnostics_w25q64_storage_init(&g_board_services.diagnostics_storage,
                                          &g_board_services.nor,
                                          &g_board_services.layout.event_journal);
    if (ret != DIAGNOSTICS_OK) {
        board_services_disable_storage();
        g_board_services.last_error = BOARD_SERVICES_ERR_DIAGNOSTICS;
        return BOARD_SERVICES_ERR_DIAGNOSTICS;
    }
    ret = diagnostics_w25q64_storage_bind(
        &g_board_services.diagnostics_storage_iface,
        &g_board_services.diagnostics_storage);
    if (ret != DIAGNOSTICS_OK) {
        board_services_disable_storage();
        g_board_services.last_error = BOARD_SERVICES_ERR_DIAGNOSTICS;
        return BOARD_SERVICES_ERR_DIAGNOSTICS;
    }
    /* This path runs before osKernelStart(): inspect the journal read-only and
     * leave any legacy migration to the StorageTask-owned worker. */
    ret = diagnostics_init_deferred(&g_board_services.diagnostics,
                                    &g_board_services.diagnostics_storage_iface);
    if (ret != DIAGNOSTICS_OK) {
        /*
         * 初始化可能因读通信失败或记录校验失败而返回错误；不能据此擦除日志。
         * 保留数据并在 StorageTask 中有限次重试只读扫描，迁移写入也继续由
         * diagnostics_worker 独占。
         */
        g_board_services.journal_recovery_pending = 1U;
        g_board_services.last_error = BOARD_SERVICES_ERR_DIAGNOSTICS;
        return BOARD_SERVICES_ERR_DIAGNOSTICS;
    }
    g_board_services.diagnostics_ready = 1U;

    /* Defer reset-reason persistence until the StorageTask owns the worker. */
    if (g_board_services.reset_captured &&
        g_board_services.reset_capture.raw_rcc_flags != 0U) {
        g_board_services.reset_reason_pending = 1U;
    }

    g_board_services.last_error = BOARD_SERVICES_OK;
    return BOARD_SERVICES_OK;
}

int board_services_recover_journal(void)
{
    struct diagnostics_storage *iface = &g_board_services.diagnostics_storage_iface;
    int ret;
    uint8_t attempt;

    if (g_board_services.journal_recovery_pending == 0U) {
        return BOARD_SERVICES_OK;   /* 无需恢复 */
    }

    /*
     * 【审核修正 P1】此处**不再自动擦除日志区**。
     * 原因：diagnostics_init() 对"读失败"与"记录损坏"返回同一个错误，无法区分；
     * 若仅因一次临时 SPI/CS/上电时序错误就擦除整区，会**销毁有效历史数据**。
     *
     * 现在的策略（保守、安全）：
     *   1) 只做有限次"重新初始化"重试（覆盖临时读错误）；
     *   2) 仍失败则保留数据并标记诊断不可用，等待人工/主机侧显式格式化指令。
     * 若将来要支持自动格式化，必须先让 diagnostics_init() 能区分：
     *   空白记录（正常）/ 单条记录 CRC 错误（跳过）/ 读通信错误（重试）/ 全区间不可恢复（才允许格式化）。
     */
    for (attempt = 0U; attempt < 3U; ++attempt) {
        ret = diagnostics_init_deferred(&g_board_services.diagnostics, iface);
        if (ret == DIAGNOSTICS_OK) {
            g_board_services.diagnostics_ready = 1U;
            g_board_services.journal_recovery_pending = 0U;
            /* 补设：若本次捕获到复位原因且首次初始化失败过，此处恢复后应补记。 */
            if (g_board_services.reset_captured != 0U &&
                g_board_services.reset_capture.raw_rcc_flags != 0U) {
                g_board_services.reset_reason_pending = 1U;
            }
            g_board_services.last_error = BOARD_SERVICES_OK;
            return BOARD_SERVICES_OK;
        }
        HAL_Delay(2U);   /* 调度器已启动，但此处仍用 HAL_Delay 保持与启动期一致 */
    }

    /* Keep the journal intact and make the failed recovery observable. */
    g_board_services.diagnostics_ready = 0U;
    g_board_services.journal_recovery_pending = 1U;
    g_board_services.last_error = BOARD_SERVICES_ERR_DIAGNOSTICS;
    return BOARD_SERVICES_ERR_DIAGNOSTICS;
}

int board_services_persist_reset_reason(void)
{
    int ret;

    /*
     * 审核修正 P2：与"首次日志初始化是否成功"解耦。
     * 原实现只依赖 reset_reason_pending，而该标志仅在首次 diagnostics_init() 成功的路径上设置；
     * 若首次失败、随后 recover_journal() 重试成功，本标志仍为 0 ⇒ 本次复位原因被漏记。
     * 现在直接以"是否真的捕获到复位原因"为判据。
     *
     * 审核修正（第三轮）：补齐**幂等性**。
     * 仅清 reset_reason_pending 不足以防止重复写入（判据仍在 ⇒ 再次调用会再写一条）。
     * 现引入 reset_reason_recorded 作为**一次性消费**状态：
     * 本次复位原因一旦落盘即置位，后续调用直接返回 ⇒ "恰好记录一次"。
     * （reset_reason_recorded 在每次 capture_reset() 时清除，故每次复位重新允许记录一次。）
     */
    if (g_board_services.diagnostics_ready == 0U ||
        g_board_services.reset_captured == 0U ||
        g_board_services.reset_capture.raw_rcc_flags == 0U ||
        g_board_services.reset_reason_recorded != 0U) {
        return BOARD_SERVICES_OK;   /* 诊断不可用 / 无复位原因 / 本次已记录过 */
    }

    ret = diagnostics_record_reset(
        &g_board_services.diagnostics,
        HAL_GetTick(),
        g_board_services.reset_capture.mapped_host_flags,
        (int32_t)g_board_services.reset_capture.cause);
    if (ret != DIAGNOSTICS_OK) {
        /* Keep the worker usable and leave this capture pending.  A transient
         * erase/program/readback failure must be retried, not converted into a
         * false "reset reason already completed" state. */
        g_board_services.last_error = BOARD_SERVICES_ERR_DIAGNOSTICS;
        return BOARD_SERVICES_ERR_DIAGNOSTICS;
    }
    g_board_services.reset_reason_pending = 0U;
    g_board_services.reset_reason_recorded = 1U;   /* 一次性消费：置位后不再重复记录 */
    return BOARD_SERVICES_OK;
}

void board_services_deinit_storage(void)
{
    board_services_disable_storage();
}

bool board_services_w25q64_is_present(void)
{
    return g_board_services.w25q64_present != 0U;
}

bool board_services_diagnostics_is_ready(void)
{
    return g_board_services.diagnostics_ready != 0U;
}

struct diagnostics *board_services_diagnostics(void)
{
    return g_board_services.diagnostics_ready != 0U ?
        &g_board_services.diagnostics : NULL;
}

const struct stm32_reset_capture *board_services_reset_capture(void)
{
    return &g_board_services.reset_capture;
}

int board_services_last_error(void)
{
    return g_board_services.last_error;
}

int board_services_diagnostics_dependency_init(void *context,
                                               uint32_t now_ms)
{
    (void)now_ms;
    if (context != &g_board_services ||
        !board_services_diagnostics_is_ready()) {
        return BOARD_SERVICES_ERR_DIAGNOSTICS;
    }
    return BOARD_SERVICES_OK;
}

int board_services_diagnostics_dependency_deinit(void *context)
{
    return context == &g_board_services ? BOARD_SERVICES_OK :
                                           BOARD_SERVICES_ERR_INVALID_ARGUMENT;
}

int board_services_diagnostics_dependency_poll(void *context,
                                               uint32_t now_ms)
{
    (void)now_ms;
    if (context != &g_board_services ||
        !board_services_diagnostics_is_ready()) {
        return BOARD_SERVICES_ERR_DIAGNOSTICS;
    }
    return BOARD_SERVICES_OK;
}

