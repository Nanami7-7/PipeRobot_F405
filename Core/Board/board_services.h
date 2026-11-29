#ifndef BOARD_SERVICES_H
#define BOARD_SERVICES_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f4xx_hal.h"
#include "aux_io.h"
#include "diagnostics.h"
#include "diagnostics_w25q64_storage.h"
#include "stm32_reset_capture.h"
#include "w25q64_nor.h"
#include "w25q64_spi2_adapter.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Board-owned hardware services.  The current CubeMX/software configuration
 * assigns W25Q64 CS#=PB12 and SPI2=PB13/PB14/PB15.  The auxiliary outputs
 * use the currently available header pins PA8/PC6/PC7: Q0.0=PA8 (forward),
 * Q0.1=PC6 (reverse), and Q0.2=PC7 (camera fill light).  PA9/PA10 remain
 * reserved for USART1 host communication.  The external MOSFET input shown
 * in the supplied schematic is high-level active; nevertheless, the mapping
 * still requires no-load continuity and polarity measurement on the assembled
 * board before connecting a motor or lamp.
 */
enum board_services_result {
    BOARD_SERVICES_OK = 0,
    BOARD_SERVICES_ERR_INVALID_ARGUMENT = -1,
    BOARD_SERVICES_ERR_RESET_CAPTURE = -2,
    BOARD_SERVICES_ERR_W25Q64_NOT_PRESENT = -3,
    BOARD_SERVICES_ERR_W25Q64_CONFIGURATION = -4,
    BOARD_SERVICES_ERR_W25Q64_JEDEC = -5,
    BOARD_SERVICES_ERR_DIAGNOSTICS = -6,
    BOARD_SERVICES_ERR_AUX_IO = -7,
};

struct board_services {
    struct w25q64_spi2_adapter w25q64_bus;
    struct w25q64_nor nor;
    struct diagnostics_w25q64_storage diagnostics_storage;
    struct diagnostics_storage diagnostics_storage_iface;
    struct diagnostics diagnostics;
    struct aux_io aux_io;
    struct w25q64_nor_layout layout;
    struct stm32_reset_capture reset_capture;
    uint8_t w25q64_present;
    uint8_t diagnostics_ready;
    uint8_t aux_io_ready;
    uint8_t reset_captured;
    uint8_t reset_reason_pending;
    uint8_t reset_reason_recorded;  /* 一次性消费：本次复位原因是否已落盘 */
    uint8_t journal_recovery_pending;   /* Init read failed; retry after scheduler, never erase. */
    uint8_t reset_capture_error;
    uint8_t jedec_id[3];
    int last_error;
};

/* The application owns no board-service storage; this returns the singleton. */
struct board_services *board_services_instance(void);

/* Must run before SystemClock_Config so reset flags are captured early. */
int board_services_early_init(void);
int board_services_capture_reset(void);

/* Initialize configured auxiliary outputs in the safe all-low state. */
int board_services_init_aux_io(void);
bool board_services_aux_io_is_ready(void);
struct aux_io *board_services_aux_io(void);

/*
 * Binds an already initialized SPI2/GPIO configuration.  This function never
 * erases the chip.  A missing or unexpected JEDEC device is a safe degraded
 * result: motor/host service may continue, but diagnostics_ready remains 0.
 */
int board_services_init_storage(SPI_HandleTypeDef *hspi,
                                GPIO_TypeDef *cs_port,
                                uint16_t cs_pin);
void board_services_deinit_storage(void);

/* C9 修复：在调度器启动后落盘"复位原因"（含 W25Q64 写入，不得放在启动关键路径）。 */
int board_services_persist_reset_reason(void);

/* Retry journal reads a bounded number of times after scheduler startup. */
int board_services_recover_journal(void);

/* 审核修正：在调度器启动后完成"旧格式日志迁移"写入（启动前只登记不写，保持只读约束）。 */
bool board_services_w25q64_is_present(void);
bool board_services_diagnostics_is_ready(void);
struct diagnostics *board_services_diagnostics(void);
const struct stm32_reset_capture *board_services_reset_capture(void);
int board_services_last_error(void);

/* host_runtime diagnostics-storage dependency callbacks. */
int board_services_diagnostics_dependency_init(void *context,
                                               uint32_t now_ms);
int board_services_diagnostics_dependency_deinit(void *context);
int board_services_diagnostics_dependency_poll(void *context,
                                               uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_SERVICES_H */

