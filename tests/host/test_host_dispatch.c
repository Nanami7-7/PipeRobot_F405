#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "host_dispatch.h"
#include "host_protocol.h"
#include "host_watchdog.h"
#include "motor_base.h"
#include "test_support.h"

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)

struct fake_motor {
    struct motor_base base;
    uint32_t mode;
    bool busy;
    unsigned init_calls;
    unsigned enable_calls;
    unsigned disable_calls;
    unsigned stop_calls;
    unsigned relative_calls;
    unsigned absolute_calls;
    unsigned velocity_calls;
    unsigned mode_get_calls;
    unsigned mode_set_calls;
    unsigned status_get_calls;
    unsigned encoder_get_calls;
    bool invalid_mode_readback;
    int stop_result;
    int status_result;
    int encoder_result;
    int64_t last_position;
    int32_t last_velocity;
    int64_t actual_position;
    int32_t actual_velocity;
    int64_t encoder_position;
};

static struct fake_motor *s_fake_motors[3];

static struct fake_motor *fake_lookup(struct motor_base *base)
{
    unsigned i;

    for (i = 0U; i < sizeof(s_fake_motors) / sizeof(s_fake_motors[0]); ++i) {
        if (s_fake_motors[i] != NULL && &s_fake_motors[i]->base == base) {
            return s_fake_motors[i];
        }
    }
    return NULL;
}

static int fake_init(struct motor_base *base)
{
    struct fake_motor *motor = fake_lookup(base);
    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    ++motor->init_calls;
    return MOTOR_OK;
}

static int fake_enable(struct motor_base *base)
{
    struct fake_motor *motor = fake_lookup(base);
    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    ++motor->enable_calls;
    return MOTOR_OK;
}

static int fake_disable(struct motor_base *base)
{
    struct fake_motor *motor = fake_lookup(base);
    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    ++motor->disable_calls;
    return MOTOR_OK;
}

static int fake_stop(struct motor_base *base)
{
    struct fake_motor *motor = fake_lookup(base);
    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    ++motor->stop_calls;
    return motor->stop_result;
}

static int fake_move_relative(struct motor_base *base, int64_t position)
{
    struct fake_motor *motor = fake_lookup(base);
    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    ++motor->relative_calls;
    motor->last_position = position;
    return MOTOR_OK;
}

static int fake_move_absolute(struct motor_base *base, int64_t position)
{
    struct fake_motor *motor = fake_lookup(base);
    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    ++motor->absolute_calls;
    motor->last_position = position;
    return MOTOR_OK;
}

static int fake_set_velocity(struct motor_base *base, int32_t velocity)
{
    struct fake_motor *motor = fake_lookup(base);
    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    ++motor->velocity_calls;
    motor->last_velocity = velocity;
    return MOTOR_OK;
}

static int fake_get_status(struct motor_base *base, struct motor_status *status)
{
    struct fake_motor *motor = fake_lookup(base);
    if (motor == NULL || status == NULL) {
        return MOTOR_ERR_INVALID;
    }
    ++motor->status_get_calls;
    if (motor->status_result != MOTOR_OK) {
        return motor->status_result;
    }
    memset(status, 0, sizeof(*status));
    status->valid_fields = MOTOR_STATUS_VALID_POSITION |
                           MOTOR_STATUS_VALID_VELOCITY |
                           MOTOR_STATUS_VALID_ALARM;
    status->state_flags = MOTOR_STATE_ENABLED;
    status->position = motor->actual_position;
    status->velocity = motor->actual_velocity;
    status->alarm_code = 0U;
    return MOTOR_OK;
}

static int fake_set_mode(struct motor_base *base, uint32_t mode)
{
    struct fake_motor *motor = fake_lookup(base);
    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    if (motor->busy) {
        return MOTOR_ERR_BUSY;
    }
    ++motor->mode_set_calls;
    motor->mode = mode;
    return MOTOR_OK;
}

static int fake_get_mode(struct motor_base *base, uint32_t *mode)
{
    struct fake_motor *motor = fake_lookup(base);
    if (motor == NULL || mode == NULL) {
        return MOTOR_ERR_INVALID;
    }
    ++motor->mode_get_calls;
    *mode = motor->invalid_mode_readback ? UINT32_C(0x7F) : motor->mode;
    return MOTOR_OK;
}

static int fake_get_encoder_position(struct motor_base *base, int64_t *position)
{
    struct fake_motor *motor = fake_lookup(base);
    if (motor == NULL || position == NULL) {
        return MOTOR_ERR_INVALID;
    }
    ++motor->encoder_get_calls;
    if (motor->encoder_result == MOTOR_OK) {
        *position = motor->encoder_position;
    }
    return motor->encoder_result;
}

static const struct motor_ops s_motor_ops = {
    .capability_mask = MOTOR_CAP_ENABLE | MOTOR_CAP_DISABLE | MOTOR_CAP_STOP,
    .init = fake_init,
    .deinit = NULL,
    .enable = fake_enable,
    .disable = fake_disable,
    .stop = fake_stop,
    .quick_stop = NULL,
    .reset = NULL,
    .clear_fault = NULL,
};

static const struct motor_motion_ops s_motion_ops = {
    .capability_mask = MOTOR_CAP_MOVE_RELATIVE | MOTOR_CAP_MOVE_ABSOLUTE |
                       MOTOR_CAP_SET_VELOCITY,
    .move_relative = fake_move_relative,
    .move_absolute = fake_move_absolute,
    .set_velocity = fake_set_velocity,
    .set_acceleration = NULL,
    .set_deceleration = NULL,
    .home = NULL,
};

static const struct motor_feedback_ops s_feedback_ops = {
    .capability_mask = MOTOR_CAP_GET_STATUS | MOTOR_CAP_GET_ENCODER_POSITION,
    .get_position = NULL,
    .get_encoder_position = fake_get_encoder_position,
    .get_velocity = NULL,
    .get_current = NULL,
    .get_temperature = NULL,
    .get_alarm = NULL,
    .get_status = fake_get_status,
};

static const struct motor_config_ops s_config_ops = {
    .capability_mask = MOTOR_CAP_SET_MODE | MOTOR_CAP_GET_MODE,
    .set_mode = fake_set_mode,
    .get_mode = fake_get_mode,
    .save_parameters = NULL,
    .read_parameter = NULL,
    .write_parameter = NULL,
};

static int fake_motor_start(struct fake_motor *motor, unsigned index)
{
    char name[16];
    int ret;

    memset(motor, 0, sizeof(*motor));
    motor->mode = HOST_PROTOCOL_MODE_POSITION;
    motor->stop_result = MOTOR_OK;
    motor->status_result = MOTOR_OK;
    motor->encoder_result = MOTOR_ERR_NOT_IMPLEMENTED;
    motor->actual_position = INT64_C(700);
    motor->actual_velocity = INT32_C(-12);
    motor->encoder_position = INT64_C(4321);
    (void)snprintf(name, sizeof(name), "fake-%u", index + 1U);
    s_fake_motors[index] = motor;
    ret = motor_base_init(&motor->base, name, &s_motor_ops, &s_motion_ops,
                          &s_feedback_ops, &s_config_ops);
    if (ret != MOTOR_OK) {
        s_fake_motors[index] = NULL;
        return ret;
    }
    ret = motor_init(&motor->base);
    if (ret != MOTOR_OK) {
        (void)motor_deinit(&motor->base);
    }
    return ret;
}

static void fake_motor_reset_all(void)
{
    unsigned i;
    for (i = 0U; i < sizeof(s_fake_motors) / sizeof(s_fake_motors[0]); ++i) {
        s_fake_motors[i] = NULL;
    }
}

static int dispatch_request(struct host_dispatch *dispatch,
                            uint8_t command,
                            uint8_t axis,
                            uint16_t sequence,
                            uint32_t now_ms,
                            struct host_protocol_frame *response,
                            bool *has_response)
{
    struct host_protocol_frame request;
    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST,
                             sequence, command, axis);
    return host_dispatch_handle(dispatch, &request, now_ms, response,
                                has_response);
}

static int response_result(const struct host_protocol_frame *response,
                           uint16_t expected)
{
    uint16_t result = UINT16_C(0xFFFF);
    if (response == NULL || response->payload_length < 2U) {
        return 0;
    }
    if (host_protocol_payload_read_u16(response->payload,
                                       response->payload_length, 0U,
                                       &result) != HOST_PROTOCOL_OK) {
        return 0;
    }
    return result == expected;
}


static int test_job_execute_contracts(void)
{
    struct fake_motor motors[3];
    struct motor_base *axes[HOST_MOTOR_JOB_AXIS_COUNT];
    struct host_motor_job job;
    struct host_motor_completion completion;
    struct host_dispatch dispatch;
    struct host_watchdog watchdog;
    struct host_protocol_frame request;
    struct host_protocol_frame response;
    bool needs_execution;
    bool has_response;
    unsigned before;
    int ret;

    fake_freertos_reset();
    fake_motor_reset_all();
    CHECK(fake_motor_start(&motors[0], 0U) == MOTOR_OK);
    CHECK(fake_motor_start(&motors[1], 1U) == MOTOR_OK);
    CHECK(fake_motor_start(&motors[2], 2U) == MOTOR_OK);
    axes[0] = &motors[0].base;
    axes[1] = &motors[1].base;
    axes[2] = &motors[2].base;

    CHECK(host_watchdog_init(&watchdog, 0U, 500U) == HOST_WATCHDOG_OK);
    host_dispatch_init(&dispatch, axes, &watchdog);

    /* prepare 只生成 Job/即时 Completion，不得触碰 fake motor。 */
    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 1U,
                             HOST_PROTOCOL_CMD_HEARTBEAT, 0U);
    CHECK(host_dispatch_prepare(&dispatch, &request, 0U, &job, &completion,
                                &needs_execution) == HOST_PROTOCOL_OK);
    CHECK(!needs_execution && !completion.response_required);
    CHECK(motors[0].enable_calls == 0U);
    CHECK(host_dispatch_complete(&completion, &response, &has_response) ==
          HOST_PROTOCOL_OK);
    CHECK(!has_response);

    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 2U,
                             HOST_PROTOCOL_CMD_ENABLE, 1U);
    before = motors[0].enable_calls;
    CHECK(host_dispatch_prepare(&dispatch, &request, 1U, &job, &completion,
                                &needs_execution) == HOST_PROTOCOL_OK);
    CHECK(needs_execution);
    CHECK(motors[0].enable_calls == before);
    CHECK(job.valid && job.operation == HOST_MOTOR_JOB_ENABLE);
    CHECK(host_motor_job_execute(&job, axes, &completion) == MOTOR_OK);
    CHECK(motors[0].enable_calls == before + 1U);
    CHECK(completion.valid);
    CHECK(completion.sequence == 2U && completion.command ==
          HOST_PROTOCOL_CMD_ENABLE && completion.axis == 1U);
    CHECK(completion.motor_result == MOTOR_OK);
    CHECK(host_dispatch_complete(&completion, &response, &has_response) ==
          HOST_PROTOCOL_OK);
    CHECK(has_response);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));

    /* 绝对位置 0 必须在执行层被拒绝且不能触发驱动调用。 */
    host_motor_job_init(&job);
    job.valid = true;
    job.operation = HOST_MOTOR_JOB_MOVE_ABSOLUTE;
    job.command = HOST_PROTOCOL_CMD_MOVE_ABSOLUTE;
    job.axis = 1U;
    job.argument.position = 0;
    before = motors[0].absolute_calls;
    ret = host_motor_job_execute(&job, axes, &completion);
    CHECK(ret == MOTOR_ERR_RANGE);
    CHECK(completion.motor_result == MOTOR_ERR_RANGE);
    CHECK(motors[0].absolute_calls == before);

    /* YZ-AIM 允许用绝对位置 0 回到零点；不能复用 PMC006B6 的限制。 */
    host_motor_job_init(&job);
    job.valid = true;
    job.operation = HOST_MOTOR_JOB_MOVE_ABSOLUTE;
    job.command = HOST_PROTOCOL_CMD_MOVE_ABSOLUTE;
    job.axis = 3U;
    job.argument.position = 0;
    before = motors[2].absolute_calls;
    ret = host_motor_job_execute(&job, axes, &completion);
    CHECK(ret == MOTOR_OK);
    CHECK(completion.motor_result == MOTOR_OK);
    CHECK(completion.target_position_valid);
    CHECK(completion.target_position == 0);
    CHECK(motors[2].absolute_calls == before + 1U);

    /* 非法轴和未初始化轴都不得调用任何 fake motor；执行层区分
     * 非法轴和合法但未初始化的轴。 */
    host_motor_job_init(&job);
    job.valid = true;
    job.operation = HOST_MOTOR_JOB_ENABLE;
    job.command = HOST_PROTOCOL_CMD_ENABLE;
    job.axis = 0U;
    before = motors[0].enable_calls + motors[1].enable_calls +
             motors[2].enable_calls;
    ret = host_motor_job_execute(&job, axes, &completion);
    CHECK(ret == MOTOR_ERR_INVALID);
    CHECK(motors[0].enable_calls + motors[1].enable_calls +
          motors[2].enable_calls == before);

    axes[1] = NULL;
    job.axis = 2U;
    ret = host_motor_job_execute(&job, axes, &completion);
    CHECK(ret == MOTOR_ERR_NOT_INITIALIZED);
    CHECK(motors[0].enable_calls + motors[1].enable_calls +
          motors[2].enable_calls == before);

    /* GET_STATUS 主状态成功但编码器读取失败时，编码器字段必须无效，
     * 不能把错误伪装成位置 0，也不能让主状态失败。 */
    axes[1] = &motors[1].base;
    motors[0].encoder_result = MOTOR_ERR_IO;
    host_motor_job_init(&job);
    job.valid = true;
    job.operation = HOST_MOTOR_JOB_GET_STATUS;
    job.command = HOST_PROTOCOL_CMD_GET_STATUS;
    job.axis = 1U;
    ret = host_motor_job_execute(&job, axes, &completion);
    CHECK(ret == MOTOR_OK);
    CHECK(completion.status_valid);
    CHECK(!completion.encoder_position_valid);
    CHECK(completion.encoder_position == 0);
    CHECK(motors[0].encoder_get_calls == 1U);

    /* SET_MODE 必须写入后再次读回，并以读回值作为 completion。 */
    host_motor_job_init(&job);
    job.valid = true;
    job.operation = HOST_MOTOR_JOB_SET_MODE;
    job.command = HOST_PROTOCOL_CMD_SET_MODE;
    job.axis = 1U;
    job.argument.mode = HOST_PROTOCOL_MODE_PV;
    before = motors[0].mode_get_calls;
    CHECK(host_motor_job_execute(&job, axes, &completion) == MOTOR_OK);
    CHECK(motors[0].mode_set_calls == 1U);
    CHECK(motors[0].mode_get_calls == before + 1U);
    CHECK(completion.mode_valid && completion.mode == HOST_PROTOCOL_MODE_PV);

    /* STOP_ALL 的 execute 结果保留逐轴内部错误；整体协议聚合由
     * host_dispatch_complete() 负责。 */
    motors[1].stop_result = MOTOR_ERR_IO;
    host_motor_job_init(&job);
    job.valid = true;
    job.operation = HOST_MOTOR_JOB_STOP_ALL;
    job.command = HOST_PROTOCOL_CMD_STOP_ALL;
    job.axis = 0U;
    CHECK(host_motor_job_execute(&job, axes, &completion) == MOTOR_ERR_IO);
    CHECK(completion.stop_results[0] == MOTOR_OK);
    CHECK(completion.stop_results[1] == MOTOR_ERR_IO);
    CHECK(completion.stop_results[2] == MOTOR_OK);
    return 0;
}

static int test_feedback_validity_and_failed_transaction(void)
{
    struct fake_motor motors[3];
    struct motor_base *axes[HOST_MOTOR_JOB_AXIS_COUNT];
    struct host_motor_job job;
    struct host_motor_completion completion;

    fake_freertos_reset();
    fake_motor_reset_all();
    CHECK(fake_motor_start(&motors[0], 0U) == MOTOR_OK);
    CHECK(fake_motor_start(&motors[1], 1U) == MOTOR_OK);
    CHECK(fake_motor_start(&motors[2], 2U) == MOTOR_OK);
    axes[0] = &motors[0].base;
    axes[1] = &motors[1].base;
    axes[2] = &motors[2].base;

    /* 目标命令只记录目标值；不能伪造实际反馈有效位或实际位置。 */
    host_motor_job_init(&job);
    job.valid = true;
    job.operation = HOST_MOTOR_JOB_MOVE_RELATIVE;
    job.command = HOST_PROTOCOL_CMD_MOVE_RELATIVE;
    job.axis = 1U;
    job.argument.position = INT64_C(1234);
    completion.status_valid = true;
    completion.status.position = INT64_C(9999);
    completion.encoder_position_valid = true;
    completion.encoder_position = INT64_C(8888);
    CHECK(host_motor_job_execute(&job, axes, &completion) == MOTOR_OK);
    CHECK(motors[0].last_position == INT64_C(1234));
    CHECK(motors[0].actual_position == INT64_C(700));
    CHECK(!completion.status_valid);
    CHECK(!completion.encoder_position_valid);
    CHECK(completion.status.position == 0);
    CHECK(completion.encoder_position == 0);

    /* 状态读取返回实际反馈；它与上一条目标值保持分离。 */
    motors[0].encoder_result = MOTOR_OK;
    motors[0].encoder_position = INT64_C(4321);
    host_motor_job_init(&job);
    job.valid = true;
    job.operation = HOST_MOTOR_JOB_GET_STATUS;
    job.command = HOST_PROTOCOL_CMD_GET_STATUS;
    job.axis = 1U;
    CHECK(host_motor_job_execute(&job, axes, &completion) == MOTOR_OK);
    CHECK(completion.status_valid);
    CHECK(completion.status.position == INT64_C(700));
    CHECK(completion.status.velocity == INT32_C(-12));
    CHECK(completion.encoder_position_valid);
    CHECK(completion.encoder_position == INT64_C(4321));
    CHECK(motors[0].last_position == INT64_C(1234));

    /* 主状态事务失败时，不保留旧 status/encoder 值，也不设置有效位。 */
    motors[0].status_result = MOTOR_ERR_IO;
    completion.status_valid = true;
    completion.status.position = INT64_C(7777);
    completion.encoder_position_valid = true;
    completion.encoder_position = INT64_C(6666);
    CHECK(host_motor_job_execute(&job, axes, &completion) == MOTOR_ERR_IO);
    CHECK(!completion.status_valid);
    CHECK(!completion.encoder_position_valid);
    CHECK(completion.status.valid_fields == 0U);
    CHECK(completion.status.position == 0);
    CHECK(completion.status.velocity == 0);
    CHECK(completion.encoder_position == 0);
    CHECK(motors[0].last_position == INT64_C(1234));

    (void)motor_deinit(&motors[2].base);
    (void)motor_deinit(&motors[1].base);
    (void)motor_deinit(&motors[0].base);
    return 0;
}

static int test_invalid_completion_semantics(void)
{
    struct host_motor_completion completion;
    struct host_motor_job job;
    struct host_protocol_frame response;
    bool has_response = true;

    host_motor_completion_init(&completion);
    completion.protocol_result_valid = true;
    completion.protocol_result = HOST_PROTOCOL_RESULT_OK;
    CHECK(host_dispatch_complete(&completion, &response, &has_response) ==
          HOST_PROTOCOL_ERR_INVALID_ARGUMENT);
    CHECK(!has_response);

    host_motor_job_init(&job);
    CHECK(host_motor_job_execute(NULL, NULL, &completion) == MOTOR_ERR_INVALID);
    CHECK(!completion.valid);
    CHECK(completion.motor_result == MOTOR_ERR_NOT_INITIALIZED);
    CHECK(completion.response_required);

    job.valid = false;
    CHECK(host_motor_job_execute(&job, NULL, &completion) == MOTOR_ERR_INVALID);
    CHECK(!completion.valid);
    CHECK(completion.motor_result == MOTOR_ERR_NOT_INITIALIZED);
    return 0;
}

static int test_cancelled_completion_semantics(void)
{
    struct host_motor_completion completion;
    struct host_protocol_frame response;
    bool has_response = false;

    host_motor_completion_init(&completion);
    completion.valid = true;
    completion.operation = HOST_MOTOR_JOB_GET_STATUS;
    completion.sequence = 0x1234U;
    completion.command = HOST_PROTOCOL_CMD_GET_STATUS;
    completion.axis = 1U;
    completion.status_valid = true;
    completion.status.position = INT64_C(9001);
    completion.actual_position_valid = true;
    completion.actual_position = INT64_C(9001);

    host_motor_completion_mark_cancelled(
        &completion, HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED);
    CHECK(completion.cancelled);
    CHECK(completion.cancel_reason == HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED);
    CHECK(completion.protocol_result_valid);
    CHECK(completion.protocol_result ==
          HOST_PROTOCOL_RESULT_COMMAND_CANCELLED);
    CHECK(completion.cancel_protocol_result ==
          HOST_PROTOCOL_RESULT_COMMAND_CANCELLED);
    CHECK(!completion.status_valid);
    CHECK(!completion.actual_position_valid);

    /* 即使原操作是 GET_STATUS，被取消时也只能返回 result:u16，
     * 不能拼出 40 字节状态数据。 */
    CHECK(host_dispatch_complete(&completion, &response, &has_response) ==
          HOST_PROTOCOL_OK);
    CHECK(has_response);
    CHECK(response.payload_length == 2U);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_COMMAND_CANCELLED));

    host_motor_completion_init(&completion);
    completion.valid = true;
    completion.operation = HOST_MOTOR_JOB_MOVE_RELATIVE;
    completion.sequence = 2U;
    completion.command = HOST_PROTOCOL_CMD_MOVE_RELATIVE;
    completion.axis = 2U;
    host_motor_completion_mark_cancelled(
        &completion, HOST_MOTOR_JOB_CANCEL_WATCHDOG);
    CHECK(completion.protocol_result == HOST_PROTOCOL_RESULT_WATCHDOG_LATCHED);
    CHECK(host_motor_job_cancel_reason_to_protocol_result(
              HOST_MOTOR_JOB_CANCEL_QUEUE_FLUSHED) ==
          HOST_PROTOCOL_RESULT_COMMAND_CANCELLED);
    return 0;
}

static int test_completion_reinitialization(void)
{
    struct host_motor_completion completion;

    memset(&completion, 0xA5, sizeof(completion));
    completion.valid = true;
    completion.response_required = false;
    completion.protocol_result_valid = true;
    completion.protocol_result = HOST_PROTOCOL_RESULT_OK;
    completion.watchdog_state_valid = true;
    completion.watchdog_latched = true;
    completion.stop_results[0] = MOTOR_OK;
    host_motor_completion_init(&completion);

    CHECK(!completion.valid);
    CHECK(completion.response_required);
    CHECK(!completion.protocol_result_valid);
    CHECK(completion.protocol_result == 0U);
    CHECK(completion.motor_result == MOTOR_ERR_NOT_INITIALIZED);
    CHECK(!completion.watchdog_state_valid && !completion.watchdog_latched);
    CHECK(completion.stop_results[0] == MOTOR_ERR_NOT_INITIALIZED);
    CHECK(completion.stop_results[1] == MOTOR_ERR_NOT_INITIALIZED);
    CHECK(completion.stop_results[2] == MOTOR_ERR_NOT_INITIALIZED);

    completion.valid = true;
    completion.response_required = false;
    completion.protocol_result = HOST_PROTOCOL_RESULT_UNKNOWN_COMMAND;
    host_motor_completion_init(&completion);
    CHECK(!completion.valid && completion.response_required);
    CHECK(completion.protocol_result == 0U);
    CHECK(completion.motor_result == MOTOR_ERR_NOT_INITIALIZED);
    return 0;
}

static int test_dispatch_commands_and_mode(void)
{
    struct fake_motor motors[3];
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT];
    struct host_dispatch dispatch;
    struct host_watchdog watchdog;
    struct host_protocol_frame response;
    bool has_response;
    unsigned before;
    int ret;

    fake_freertos_reset();
    fake_motor_reset_all();
    CHECK(fake_motor_start(&motors[0], 0U) == MOTOR_OK);
    CHECK(fake_motor_start(&motors[1], 1U) == MOTOR_OK);
    CHECK(fake_motor_start(&motors[2], 2U) == MOTOR_OK);
    axes[0] = &motors[0].base;
    axes[1] = &motors[1].base;
    axes[2] = &motors[2].base;
    CHECK(host_watchdog_init(&watchdog, 0U, 500U) == HOST_WATCHDOG_OK);
    host_dispatch_init(&dispatch, axes, &watchdog);

    ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_ENABLE, 1U, 1U,
                           1U, &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && has_response);
    CHECK(response_result(&response,
                          HOST_PROTOCOL_RESULT_WATCHDOG_NOT_READY));
    CHECK(motors[0].enable_calls == 0U);

    ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 2U,
                           10U, &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && !has_response);

    ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_ENABLE, 1U, 3U,
                           20U, &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && has_response);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
    CHECK(motors[0].enable_calls == 1U);

    ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_GET_MODE, 1U, 4U,
                           30U, &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && has_response);
    CHECK(response.payload_length == 3U);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
    CHECK(response.payload[2] == HOST_PROTOCOL_MODE_POSITION);

    ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_SET_MODE, 1U, 5U,
                           40U, &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);

    {
        struct host_protocol_frame request;
        host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 5U,
                                 HOST_PROTOCOL_CMD_SET_MODE, 1U);
        request.payload_length = 1U;
        request.payload[0] = HOST_PROTOCOL_MODE_PV;
        ret = host_dispatch_handle(&dispatch, &request, 50U, &response,
                                   &has_response);
    }
    CHECK(ret == HOST_PROTOCOL_OK && has_response);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
    CHECK(response.payload_length == 3U);
    CHECK(response.payload[2] == HOST_PROTOCOL_MODE_PV);
    CHECK(motors[0].mode_set_calls == 1U && motors[0].mode_get_calls == 2U);

    before = motors[2].mode_get_calls;
    ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_GET_MODE, 3U, 6U,
                           60U, &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && has_response);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_NOT_SUPPORTED));
    CHECK(motors[2].mode_get_calls == before);

    {
        struct host_protocol_frame request;
        host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 7U,
                                 HOST_PROTOCOL_CMD_MOVE_RELATIVE, 1U);
        request.payload_length = 8U;
        CHECK(host_protocol_payload_write_i64(request.payload,
                                               request.payload_length, 0U,
                                               1234) == HOST_PROTOCOL_OK);
        ret = host_dispatch_handle(&dispatch, &request, 70U, &response,
                                   &has_response);
    }
    CHECK(ret == HOST_PROTOCOL_OK && has_response);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
    CHECK(motors[0].relative_calls == 1U && motors[0].last_position == 1234);

    return 0;
}


static int test_capability_contracts(void)
{
    struct fake_motor motors[3];
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT];
    motor_capability_mask_t original_caps[HOST_DISPATCH_AXIS_COUNT];
    struct host_dispatch dispatch;
    struct host_watchdog watchdog;
    struct host_protocol_frame request;
    struct host_protocol_frame response;
    struct host_motor_completion completion;
    bool has_response;
    uint16_t result;
    unsigned before;
    int ret;
    unsigned i;

    fake_freertos_reset();
    fake_motor_reset_all();
    for (i = 0U; i < HOST_DISPATCH_AXIS_COUNT; ++i) {
        CHECK(fake_motor_start(&motors[i], i) == MOTOR_OK);
        axes[i] = &motors[i].base;
        original_caps[i] = motors[i].base.capabilities;
    }
    CHECK(host_watchdog_init(&watchdog, 0U, 500U) == HOST_WATCHDOG_OK);
    host_dispatch_init(&dispatch, axes, &watchdog);
    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 1U,
                           1U, &response, &has_response) == HOST_PROTOCOL_OK);
    CHECK(!has_response);

    motors[0].base.capabilities &= ~MOTOR_CAP_ENABLE;
    ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_ENABLE, 1U, 2U,
                           10U, &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && response_result(
              &response, HOST_PROTOCOL_RESULT_NOT_SUPPORTED));
    CHECK(motors[0].enable_calls == 0U);
    motors[0].base.capabilities |= MOTOR_CAP_ENABLE;

    motors[0].base.capabilities &= ~MOTOR_CAP_DISABLE;
    ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_DISABLE, 1U, 3U,
                           20U, &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && response_result(
              &response, HOST_PROTOCOL_RESULT_NOT_SUPPORTED));
    CHECK(motors[0].disable_calls == 0U);
    motors[0].base.capabilities |= MOTOR_CAP_DISABLE;

    motors[0].base.capabilities &= ~MOTOR_CAP_STOP;
    ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_STOP, 1U, 4U,
                           30U, &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && response_result(
              &response, HOST_PROTOCOL_RESULT_NOT_SUPPORTED));
    CHECK(motors[0].stop_calls == 0U);
    motors[0].base.capabilities |= MOTOR_CAP_STOP;

    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 5U,
                             HOST_PROTOCOL_CMD_MOVE_RELATIVE, 1U);
    request.payload_length = 8U;
    CHECK(host_protocol_payload_write_i64(request.payload,
                                          request.payload_length, 0U,
                                          10) == HOST_PROTOCOL_OK);
    motors[0].base.capabilities &= ~MOTOR_CAP_MOVE_RELATIVE;
    before = motors[0].relative_calls;
    ret = host_dispatch_handle(&dispatch, &request, 40U, &response,
                               &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && response_result(
              &response, HOST_PROTOCOL_RESULT_NOT_SUPPORTED));
    CHECK(motors[0].relative_calls == before);
    motors[0].base.capabilities |= MOTOR_CAP_MOVE_RELATIVE;

    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 6U,
                             HOST_PROTOCOL_CMD_MOVE_ABSOLUTE, 1U);
    request.payload_length = 8U;
    CHECK(host_protocol_payload_write_i64(request.payload,
                                          request.payload_length, 0U,
                                          10) == HOST_PROTOCOL_OK);
    motors[0].base.capabilities &= ~MOTOR_CAP_MOVE_ABSOLUTE;
    before = motors[0].absolute_calls;
    ret = host_dispatch_handle(&dispatch, &request, 50U, &response,
                               &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && response_result(
              &response, HOST_PROTOCOL_RESULT_NOT_SUPPORTED));
    CHECK(motors[0].absolute_calls == before);
    motors[0].base.capabilities |= MOTOR_CAP_MOVE_ABSOLUTE;

    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 7U,
                             HOST_PROTOCOL_CMD_SET_VELOCITY, 1U);
    request.payload_length = 4U;
    CHECK(host_protocol_payload_write_i32(request.payload,
                                          request.payload_length, 0U,
                                          123) == HOST_PROTOCOL_OK);
    motors[0].base.capabilities &= ~MOTOR_CAP_SET_VELOCITY;
    before = motors[0].velocity_calls;
    ret = host_dispatch_handle(&dispatch, &request, 60U, &response,
                               &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && response_result(
              &response, HOST_PROTOCOL_RESULT_NOT_SUPPORTED));
    CHECK(motors[0].velocity_calls == before);
    motors[0].base.capabilities |= MOTOR_CAP_SET_VELOCITY;

    motors[0].base.capabilities &= ~MOTOR_CAP_GET_STATUS;
    before = motors[0].status_get_calls;
    ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_GET_STATUS, 1U, 8U,
                           70U, &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && response_result(
              &response, HOST_PROTOCOL_RESULT_NOT_SUPPORTED));
    CHECK(motors[0].status_get_calls == before);
    motors[0].base.capabilities |= MOTOR_CAP_GET_STATUS;

    motors[0].base.capabilities &= ~MOTOR_CAP_GET_MODE;
    before = motors[0].mode_get_calls;
    ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_GET_MODE, 1U, 9U,
                           80U, &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && response_result(
              &response, HOST_PROTOCOL_RESULT_NOT_SUPPORTED));
    CHECK(motors[0].mode_get_calls == before);
    motors[0].base.capabilities |= MOTOR_CAP_GET_MODE;

    motors[0].base.capabilities &= ~MOTOR_CAP_SET_MODE;
    before = motors[0].mode_set_calls;
    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 10U,
                             HOST_PROTOCOL_CMD_SET_MODE, 1U);
    request.payload_length = 1U;
    request.payload[0] = HOST_PROTOCOL_MODE_PV;
    ret = host_dispatch_handle(&dispatch, &request, 90U, &response,
                               &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && response_result(
              &response, HOST_PROTOCOL_RESULT_NOT_SUPPORTED));
    CHECK(motors[0].mode_set_calls == before);
    motors[0].base.capabilities |= MOTOR_CAP_SET_MODE;

    motors[0].base.capabilities &= ~MOTOR_CAP_GET_MODE;
    before = motors[0].mode_set_calls;
    ret = host_dispatch_handle(&dispatch, &request, 100U, &response,
                               &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && response_result(
              &response, HOST_PROTOCOL_RESULT_NOT_SUPPORTED));
    CHECK(motors[0].mode_set_calls == before);
    motors[0].base.capabilities |= MOTOR_CAP_GET_MODE;

    motors[0].invalid_mode_readback = true;
    ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_GET_MODE, 1U, 11U,
                           110U, &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && response_result(
              &response, HOST_PROTOCOL_RESULT_PROTOCOL));
    before = motors[0].mode_set_calls;
    ret = host_dispatch_handle(&dispatch, &request, 120U, &response,
                               &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && response_result(
              &response, HOST_PROTOCOL_RESULT_PROTOCOL));
    CHECK(motors[0].mode_set_calls == before + 1U);
    motors[0].invalid_mode_readback = false;

    for (i = 0U; i < HOST_DISPATCH_AXIS_COUNT; ++i) {
        motors[i].base.capabilities = original_caps[i];
    }

    /* Complete 只聚合 execute 已写入的逐轴结果，不调用任何 fake motor。 */
    host_motor_completion_init(&completion);
    completion.valid = true;
    completion.response_required = true;
    completion.operation = HOST_MOTOR_JOB_STOP_ALL;
    completion.sequence = 13U;
    completion.command = HOST_PROTOCOL_CMD_STOP_ALL;
    completion.axis = 0U;
    completion.stop_results[0] = MOTOR_OK;
    completion.stop_results[1] = MOTOR_ERR_NOT_IMPLEMENTED;
    completion.stop_results[2] = MOTOR_OK;
    before = motors[0].stop_calls + motors[1].stop_calls + motors[2].stop_calls;
    CHECK(host_dispatch_complete(&completion, &response, &has_response) ==
          HOST_PROTOCOL_OK);
    CHECK(has_response);
    CHECK(host_protocol_payload_read_u16(response.payload,
                                         response.payload_length, 0U,
                                         &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_MULTI_AXIS_NOT_ALL_OK);
    CHECK(host_protocol_payload_read_u16(response.payload,
                                         response.payload_length, 2U,
                                         &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(host_protocol_payload_read_u16(response.payload,
                                         response.payload_length, 4U,
                                         &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_NOT_SUPPORTED);
    CHECK(host_protocol_payload_read_u16(response.payload,
                                         response.payload_length, 6U,
                                         &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(motors[0].stop_calls + motors[1].stop_calls + motors[2].stop_calls ==
          before);
    return 0;
}

static int test_watchdog_latch_stop_all_and_unknown(void)
{
    struct fake_motor motors[3];
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT];
    struct host_dispatch dispatch;
    struct host_watchdog watchdog;
    struct host_protocol_frame response;
    struct host_protocol_frame request;
    bool has_response;
    uint16_t result;
    int ret;

    fake_freertos_reset();
    fake_motor_reset_all();
    CHECK(fake_motor_start(&motors[0], 0U) == MOTOR_OK);
    CHECK(fake_motor_start(&motors[1], 1U) == MOTOR_OK);
    CHECK(fake_motor_start(&motors[2], 2U) == MOTOR_OK);
    axes[0] = &motors[0].base;
    axes[1] = &motors[1].base;
    axes[2] = &motors[2].base;
    CHECK(host_watchdog_init(&watchdog, 0U, 500U) == HOST_WATCHDOG_OK);
    host_dispatch_init(&dispatch, axes, &watchdog);

    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 1U,
                           1U, &response, &has_response) == HOST_PROTOCOL_OK);
    CHECK(!has_response);
    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_MOVE_RELATIVE, 1U,
                           2U, 100U, &response, &has_response) ==
          HOST_PROTOCOL_ERR_INVALID_PAYLOAD);

    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 2U,
                             HOST_PROTOCOL_CMD_MOVE_RELATIVE, 1U);
    request.payload_length = 8U;
    CHECK(host_protocol_payload_write_i64(request.payload,
                                          request.payload_length, 0U,
                                          88) == HOST_PROTOCOL_OK);
    CHECK(host_dispatch_handle(&dispatch, &request, 100U, &response,
                               &has_response) == HOST_PROTOCOL_OK);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));

    /* 超时锁存后，运动被拒绝，而 STOP_ALL 仍逐轴尝试。 */
    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_ENABLE, 1U, 3U,
                           601U, &response, &has_response) == HOST_PROTOCOL_OK);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_WATCHDOG_LATCHED));
    CHECK(motors[0].stop_calls == 0U);

    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_STOP_ALL, 0U, 4U,
                           602U, &response, &has_response) == HOST_PROTOCOL_OK);
    CHECK(has_response && response.payload_length == 8U);
    CHECK(host_protocol_payload_read_u16(response.payload,
                                         response.payload_length, 0U,
                                         &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(motors[0].stop_calls == 1U && motors[1].stop_calls == 1U &&
          motors[2].stop_calls == 1U);

    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 5U,
                             0x99U, 0U);
    CHECK(host_dispatch_handle(&dispatch, &request, 603U, &response,
                               &has_response) == HOST_PROTOCOL_OK);
    CHECK(has_response);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_UNKNOWN_COMMAND));

    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 6U,
                           610U, &response, &has_response) == HOST_PROTOCOL_OK);
    CHECK(!has_response);
    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_CLEAR_WATCHDOG, 0U,
                           7U, 620U, &response, &has_response) ==
          HOST_PROTOCOL_OK);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
    return 0;
}

int main(void)
{
    CHECK(test_job_execute_contracts() == 0);
    CHECK(test_feedback_validity_and_failed_transaction() == 0);
    CHECK(test_invalid_completion_semantics() == 0);
    CHECK(test_cancelled_completion_semantics() == 0);
    CHECK(test_completion_reinitialization() == 0);
    CHECK(test_dispatch_commands_and_mode() == 0);
    CHECK(test_capability_contracts() == 0);
    CHECK(test_watchdog_latch_stop_all_and_unknown() == 0);
    puts("host dispatch tests passed");
    return 0;
}
