#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "host_dispatch.h"
#include "host_protocol.h"
#include "host_status_reporter.h"
#include "host_watchdog.h"
#include "motor_base.h"
#include "test_support.h"

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)

struct fake_dc_output {
    unsigned calls;
    uint32_t rpm;
    bool enabled;
    int result;
};

static int fake_dc_apply(void *context, uint32_t rpm, bool enabled)
{
    struct fake_dc_output *output = (struct fake_dc_output *)context;
    ++output->calls;
    output->rpm = rpm;
    output->enabled = enabled;
    return output->result;
}

static int fake_dc_init(struct dc_motor *dc, struct fake_dc_output *output)
{
    const struct dc_motor_config config = {
        .configured = true,
        .max_rpm = 3000U,
        .context = output,
        .apply = fake_dc_apply
    };
    memset(output, 0, sizeof(*output));
    output->result = MOTOR_OK;
    return dc_motor_init(dc, &config);
}

struct fake_motor {
    struct motor_base base;
    uint32_t mode;
    bool busy;
    unsigned init_calls;
    unsigned enable_calls;
    unsigned disable_calls;
    unsigned stop_calls;
    unsigned relative_calls;
    unsigned relative_degrees_calls;
    unsigned absolute_degrees_calls;
    unsigned zero_calls;
    int32_t last_degrees;
    unsigned absolute_calls;
    unsigned velocity_calls;
    unsigned mode_get_calls;
    unsigned mode_set_calls;
    unsigned position_set_calls;
    int64_t set_position_value;
    unsigned status_get_calls;
    unsigned encoder_get_calls;
    bool invalid_mode_readback;
    /* 为 true 时状态字带上 BUSY/RUNNING，用于验证轴 2 / 轴 3 运动互锁。 */
    bool status_busy;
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

static int fake_move_relative_degrees(struct motor_base *base, int32_t degrees)
{
    struct fake_motor *motor = fake_lookup(base);
    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    ++motor->relative_degrees_calls;
    motor->last_degrees = degrees;
    return MOTOR_OK;
}

static int fake_move_absolute_degrees(struct motor_base *base, int32_t degrees)
{
    struct fake_motor *motor = fake_lookup(base);
    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    ++motor->absolute_degrees_calls;
    motor->last_degrees = degrees;
    return MOTOR_OK;
}

static int fake_set_zero(struct motor_base *base)
{
    struct fake_motor *motor = fake_lookup(base);
    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    ++motor->zero_calls;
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
    if (motor->status_busy) {
        status->state_flags |= MOTOR_STATE_BUSY | MOTOR_STATE_RUNNING;
    }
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

static int fake_set_position(struct motor_base *base, int64_t position)
{
    struct fake_motor *motor = fake_lookup(base);
    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    ++motor->position_set_calls;
    motor->set_position_value = position;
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
                       MOTOR_CAP_MOVE_RELATIVE_DEGREES |
                       MOTOR_CAP_MOVE_ABSOLUTE_DEGREES | MOTOR_CAP_SET_VELOCITY,
    .move_relative = fake_move_relative,
    .move_relative_degrees = fake_move_relative_degrees,
    .move_absolute_degrees = fake_move_absolute_degrees,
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
    .capability_mask = MOTOR_CAP_SET_MODE | MOTOR_CAP_GET_MODE |
                       MOTOR_CAP_SET_POSITION | MOTOR_CAP_SET_ZERO,
    .set_mode = fake_set_mode,
    .get_mode = fake_get_mode,
    .set_position = fake_set_position,
    .set_zero = fake_set_zero,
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
    struct dc_motor dc = {0};
    struct fake_dc_output dc_output;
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

    CHECK(fake_dc_init(&dc, &dc_output) == MOTOR_OK);

    /* STOP_ALL 的 execute 结果保留逐轴内部错误；整体协议聚合由
     * host_dispatch_complete() 负责。 */
    motors[1].stop_result = MOTOR_ERR_IO;
    host_motor_job_init(&job);
    job.valid = true;
    job.operation = HOST_MOTOR_JOB_STOP_ALL;
    job.command = HOST_PROTOCOL_CMD_STOP_ALL;
    job.axis = 0U;
    CHECK(host_motor_job_execute_with_dc(&job, axes, &dc, &completion) == MOTOR_ERR_IO);
    CHECK(completion.stop_results[0] == MOTOR_OK);
    CHECK(completion.stop_results[1] == MOTOR_ERR_IO);
    CHECK(completion.stop_results[2] == MOTOR_OK);
    CHECK(completion.stop_results[3] == MOTOR_OK);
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
    CHECK(completion.stop_results[3] == MOTOR_ERR_NOT_INITIALIZED);
    CHECK(!completion.dc_status_valid);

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

    {
        struct host_protocol_frame request;
        host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 6U,
                                 HOST_PROTOCOL_CMD_SET_POSITION, 1U);
        request.payload_length = 8U;
        request.payload[0] = 0x00U;
        request.payload[1] = 0x00U;
        request.payload[2] = 0x00U;
        request.payload[3] = 0x00U;
        request.payload[4] = 0x00U;
        request.payload[5] = 0x00U;
        request.payload[6] = 0x00U;
        request.payload[7] = 0x00U;
        ret = host_dispatch_handle(&dispatch, &request, 55U, &response,
                                   &has_response);
        CHECK(ret == HOST_PROTOCOL_OK && has_response);
        CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
        CHECK(motors[0].position_set_calls == 1U);
        CHECK(motors[0].set_position_value == 0);
    }

    {
        struct host_protocol_frame request;
        host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 7U,
                                 HOST_PROTOCOL_CMD_MOVE_RELATIVE_DEGREES, 1U);
        request.payload_length = 4U;
        request.payload[0] = 0x5AU;   /* 90（LE i32） */
        request.payload[1] = 0x00U;
        request.payload[2] = 0x00U;
        request.payload[3] = 0x00U;
        ret = host_dispatch_handle(&dispatch, &request, 56U, &response,
                                   &has_response);
        CHECK(ret == HOST_PROTOCOL_OK && has_response);
        CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
        CHECK(motors[0].relative_degrees_calls == 1U);
        CHECK(motors[0].last_degrees == 90);
    }

    {
        struct host_protocol_frame request;
        host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 8U,
                                 HOST_PROTOCOL_CMD_SET_ZERO, 1U);
        request.payload_length = 0U;
        ret = host_dispatch_handle(&dispatch, &request, 57U, &response,
                                   &has_response);
        CHECK(ret == HOST_PROTOCOL_OK && has_response);
        CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
        CHECK(motors[0].zero_calls == 1U);
    }
    {
        struct host_protocol_frame request;
        host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 9U,
                                 HOST_PROTOCOL_CMD_MOVE_ABSOLUTE_DEGREES, 1U);
        request.payload_length = 4U;
        request.payload[0] = 0x5AU;   /* 90（LE i32） */
        request.payload[1] = 0x00U;
        request.payload[2] = 0x00U;
        request.payload[3] = 0x00U;
        ret = host_dispatch_handle(&dispatch, &request, 58U, &response,
                                   &has_response);
        CHECK(ret == HOST_PROTOCOL_OK && has_response);
        CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
        CHECK(motors[0].absolute_degrees_calls == 1U);
        CHECK(motors[0].last_degrees == 90);
    }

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


static int response_identity_matches(const struct host_protocol_frame *response,
                                     uint16_t sequence,
                                     uint8_t command,
                                     uint8_t axis)
{
    return response != NULL &&
           response->type == HOST_PROTOCOL_TYPE_RESPONSE &&
           response->sequence == sequence &&
           response->command == command &&
           response->axis == axis;
}

static int dispatch_i64_request(struct host_dispatch *dispatch,
                                uint8_t command,
                                uint8_t axis,
                                uint16_t sequence,
                                uint32_t now_ms,
                                int64_t value,
                                struct host_protocol_frame *response,
                                bool *has_response)
{
    struct host_protocol_frame request;

    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, sequence,
                             command, axis);
    request.payload_length = 8U;
    if (host_protocol_payload_write_i64(request.payload,
                                        request.payload_length, 0U,
                                        value) != HOST_PROTOCOL_OK) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    return host_dispatch_handle(dispatch, &request, now_ms, response,
                                has_response);
}

static int dispatch_i32_request(struct host_dispatch *dispatch,
                                uint8_t command,
                                uint8_t axis,
                                uint16_t sequence,
                                uint32_t now_ms,
                                int32_t value,
                                struct host_protocol_frame *response,
                                bool *has_response)
{
    struct host_protocol_frame request;

    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, sequence,
                             command, axis);
    request.payload_length = 4U;
    if (host_protocol_payload_write_i32(request.payload,
                                        request.payload_length, 0U,
                                        value) != HOST_PROTOCOL_OK) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    return host_dispatch_handle(dispatch, &request, now_ms, response,
                                has_response);
}

static int dispatch_mode_request(struct host_dispatch *dispatch,
                                 uint8_t axis,
                                 uint16_t sequence,
                                 uint32_t now_ms,
                                 uint8_t mode,
                                 struct host_protocol_frame *response,
                                 bool *has_response)
{
    struct host_protocol_frame request;

    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, sequence,
                             HOST_PROTOCOL_CMD_SET_MODE, axis);
    request.payload_length = 1U;
    request.payload[0] = mode;
    return host_dispatch_handle(dispatch, &request, now_ms, response,
                                has_response);
}

static int test_three_axis_normal_dispatch_matrix(void)
{
    struct fake_motor motors[3];
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT];
    struct host_dispatch dispatch;
    struct host_watchdog watchdog;
    struct host_protocol_frame response;
    bool has_response;
    const int64_t relative_positions[HOST_DISPATCH_AXIS_COUNT] = {
        INT64_C(101), -INT64_C(202), INT64_C(303)
    };
    const int64_t absolute_positions[HOST_DISPATCH_AXIS_COUNT] = {
        INT64_C(1001), -INT64_C(2002), INT64_C(3003)
    };
    const int32_t velocities[HOST_DISPATCH_AXIS_COUNT] = {
        INT32_C(11), -INT32_C(22), INT32_C(33)
    };
    const uint8_t modes[HOST_DISPATCH_AXIS_COUNT] = {
        HOST_PROTOCOL_MODE_PV, HOST_PROTOCOL_MODE_VELOCITY,
        HOST_PROTOCOL_MODE_POSITION
    };
    unsigned axis;
    uint16_t sequence;
    uint16_t result;
    int64_t position;
    int ret;

    fake_freertos_reset();
    fake_motor_reset_all();
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
        CHECK(fake_motor_start(&motors[axis], axis) == MOTOR_OK);
        motors[axis].actual_position = INT64_C(700) +
                                       (INT64_C(1000) * (int64_t)axis);
        axes[axis] = &motors[axis].base;
    }
    CHECK(host_watchdog_init(&watchdog, 0U, 500U) == HOST_WATCHDOG_OK);
    host_dispatch_init(&dispatch, axes, &watchdog);

    /* 所有带轴请求前先建立看门狗租约；心跳本身没有普通响应。 */
    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 1U,
                           1U, &response, &has_response) == HOST_PROTOCOL_OK);
    CHECK(!has_response);

    sequence = 10U;
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis, ++sequence) {
        ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_ENABLE,
                               (uint8_t)(axis + 1U), sequence, sequence,
                               &response, &has_response);
        CHECK(ret == HOST_PROTOCOL_OK && has_response);
        CHECK(response_identity_matches(&response, sequence,
                                        HOST_PROTOCOL_CMD_ENABLE,
                                        (uint8_t)(axis + 1U)));
        CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
        CHECK(motors[axis].enable_calls == 1U);
    }

    sequence = 20U;
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis, ++sequence) {
        ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_DISABLE,
                               (uint8_t)(axis + 1U), sequence, sequence,
                               &response, &has_response);
        CHECK(ret == HOST_PROTOCOL_OK && has_response);
        CHECK(response_identity_matches(&response, sequence,
                                        HOST_PROTOCOL_CMD_DISABLE,
                                        (uint8_t)(axis + 1U)));
        CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
        CHECK(motors[axis].disable_calls == 1U);
    }

    sequence = 30U;
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis, ++sequence) {
        ret = dispatch_i64_request(&dispatch,
                                   HOST_PROTOCOL_CMD_MOVE_RELATIVE,
                                   (uint8_t)(axis + 1U), sequence, sequence,
                                   relative_positions[axis], &response,
                                   &has_response);
        CHECK(ret == HOST_PROTOCOL_OK && has_response);
        CHECK(response_identity_matches(&response, sequence,
                                        HOST_PROTOCOL_CMD_MOVE_RELATIVE,
                                        (uint8_t)(axis + 1U)));
        CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
        CHECK(motors[axis].relative_calls == 1U);
        CHECK(motors[axis].last_position == relative_positions[axis]);
    }

    sequence = 40U;
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis, ++sequence) {
        ret = dispatch_i64_request(&dispatch,
                                   HOST_PROTOCOL_CMD_MOVE_ABSOLUTE,
                                   (uint8_t)(axis + 1U), sequence, sequence,
                                   absolute_positions[axis], &response,
                                   &has_response);
        CHECK(ret == HOST_PROTOCOL_OK && has_response);
        CHECK(response_identity_matches(&response, sequence,
                                        HOST_PROTOCOL_CMD_MOVE_ABSOLUTE,
                                        (uint8_t)(axis + 1U)));
        CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
        CHECK(motors[axis].absolute_calls == 1U);
        CHECK(motors[axis].last_position == absolute_positions[axis]);
    }

    sequence = 50U;
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis, ++sequence) {
        ret = dispatch_i32_request(&dispatch, HOST_PROTOCOL_CMD_SET_VELOCITY,
                                   (uint8_t)(axis + 1U), sequence, sequence,
                                   velocities[axis], &response, &has_response);
        CHECK(ret == HOST_PROTOCOL_OK && has_response);
        CHECK(response_identity_matches(&response, sequence,
                                        HOST_PROTOCOL_CMD_SET_VELOCITY,
                                        (uint8_t)(axis + 1U)));
        CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
        CHECK(motors[axis].velocity_calls == 1U);
        CHECK(motors[axis].last_velocity == velocities[axis]);
    }

    sequence = 60U;
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis, ++sequence) {
        ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_STOP,
                               (uint8_t)(axis + 1U), sequence, sequence,
                               &response, &has_response);
        CHECK(ret == HOST_PROTOCOL_OK && has_response);
        CHECK(response_identity_matches(&response, sequence,
                                        HOST_PROTOCOL_CMD_STOP,
                                        (uint8_t)(axis + 1U)));
        CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
        CHECK(motors[axis].stop_calls == 1U);
    }

    sequence = 70U;
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis, ++sequence) {
        ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_GET_STATUS,
                               (uint8_t)(axis + 1U), sequence, sequence,
                               &response, &has_response);
        CHECK(ret == HOST_PROTOCOL_OK && has_response);
        CHECK(response_identity_matches(&response, sequence,
                                        HOST_PROTOCOL_CMD_GET_STATUS,
                                        (uint8_t)(axis + 1U)));
        CHECK(response.payload_length == HOST_STATUS_REPORTER_STATUS_PAYLOAD_SIZE);
        CHECK(host_protocol_payload_read_u16(response.payload,
                                             response.payload_length, 0U,
                                             &result) == HOST_PROTOCOL_OK);
        CHECK(result == HOST_PROTOCOL_RESULT_OK);
        CHECK(host_protocol_payload_read_i64(response.payload,
                                             response.payload_length, 12U,
                                             &position) == HOST_PROTOCOL_OK);
        CHECK(position == motors[axis].actual_position);
        /*
         * status_get_calls 里还包含运动互锁的探测：轴 2 / 轴 3 在对方执行
         * MOVE_RELATIVE、MOVE_ABSOLUTE、SET_VELOCITY 时各被读一次（共 3 次），
         * 再加上本次 GET_STATUS 的 1 次。轴 1 不在互锁对内。
         */
        CHECK(motors[axis].status_get_calls == (axis == 0U ? 1U : 4U));
    }

    /* 轴 1/2 支持工作模式；轴 3 的 ERA 设备模式不是 PMC 模式接口。 */
    for (axis = 0U; axis < 2U; ++axis) {
        sequence = (uint16_t)(80U + axis);
        ret = dispatch_mode_request(&dispatch, (uint8_t)(axis + 1U),
                                    sequence, sequence, modes[axis],
                                    &response, &has_response);
        CHECK(ret == HOST_PROTOCOL_OK && has_response);
        CHECK(response_identity_matches(&response, sequence,
                                        HOST_PROTOCOL_CMD_SET_MODE,
                                        (uint8_t)(axis + 1U)));
        CHECK(response.payload_length == 3U);
        CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
        CHECK(response.payload[2] == modes[axis]);
        CHECK(motors[axis].mode_set_calls == 1U);
    }
    ret = dispatch_mode_request(&dispatch, 3U, 82U, 82U, modes[2],
                                &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && has_response);
    CHECK(response_identity_matches(&response, 82U,
                                    HOST_PROTOCOL_CMD_SET_MODE, 3U));
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_NOT_SUPPORTED));
    CHECK(motors[2].mode_set_calls == 0U);

    for (axis = 0U; axis < 2U; ++axis) {
        sequence = (uint16_t)(90U + axis);
        ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_GET_MODE,
                               (uint8_t)(axis + 1U), sequence, sequence,
                               &response, &has_response);
        CHECK(ret == HOST_PROTOCOL_OK && has_response);
        CHECK(response_identity_matches(&response, sequence,
                                        HOST_PROTOCOL_CMD_GET_MODE,
                                        (uint8_t)(axis + 1U)));
        CHECK(response.payload_length == 3U);
        CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
        CHECK(response.payload[2] == modes[axis]);
        CHECK(motors[axis].mode_get_calls == 2U);
    }
    ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_GET_MODE, 3U, 92U,
                           92U, &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && has_response);
    CHECK(response_identity_matches(&response, 92U,
                                    HOST_PROTOCOL_CMD_GET_MODE, 3U));
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_NOT_SUPPORTED));
    CHECK(motors[2].mode_get_calls == 0U);

    /* 单轴反馈失败只影响该轴；其余轴仍返回自己的 identity 和数据。 */
    motors[1].status_result = MOTOR_ERR_IO;
    ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_GET_STATUS, 2U, 100U,
                           100U, &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && has_response);
    CHECK(response_identity_matches(&response, 100U,
                                    HOST_PROTOCOL_CMD_GET_STATUS, 2U));
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_COMMUNICATION));
    /* 3 次运动互锁探测 + 矩阵里一次 GET_STATUS + 本次 GET_STATUS = 5 次。 */
    CHECK(motors[1].status_get_calls == 5U);

    motors[1].status_result = MOTOR_OK;
    ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_GET_STATUS, 1U, 101U,
                           101U, &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && has_response);
    CHECK(response_identity_matches(&response, 101U,
                                    HOST_PROTOCOL_CMD_GET_STATUS, 1U));
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
    ret = dispatch_request(&dispatch, HOST_PROTOCOL_CMD_GET_STATUS, 3U, 102U,
                           102U, &response, &has_response);
    CHECK(ret == HOST_PROTOCOL_OK && has_response);
    CHECK(response_identity_matches(&response, 102U,
                                    HOST_PROTOCOL_CMD_GET_STATUS, 3U));
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
    CHECK(motors[0].status_get_calls == 2U);
    /* 轴 3 同理：3 次运动互锁探测 + 2 次 GET_STATUS。 */
    CHECK(motors[2].status_get_calls == 5U);
    CHECK(motors[0].actual_position == INT64_C(700));
    CHECK(motors[1].actual_position == INT64_C(1700));
    CHECK(motors[2].actual_position == INT64_C(2700));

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
    completion.stop_results[3] = MOTOR_OK;
    before = motors[0].stop_calls + motors[1].stop_calls + motors[2].stop_calls;
    CHECK(host_dispatch_complete(&completion, &response, &has_response) ==
          HOST_PROTOCOL_OK);
    CHECK(has_response && response.payload_length == 10U);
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
    struct dc_motor dc = {0};
    struct fake_dc_output dc_output;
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
    CHECK(fake_dc_init(&dc, &dc_output) == MOTOR_OK);
    dispatch.dc = &dc;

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
    CHECK(has_response && response.payload_length == 10U);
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

static int test_axis4_unconfigured_dispatch_and_stop_all(void)
{
    static const uint8_t commands[] = {
        HOST_PROTOCOL_CMD_ENABLE, HOST_PROTOCOL_CMD_DISABLE,
        HOST_PROTOCOL_CMD_STOP, HOST_PROTOCOL_CMD_SET_VELOCITY
    };
    struct fake_motor motors[HOST_DISPATCH_AXIS_COUNT];
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT];
    struct host_dispatch dispatch;
    struct host_watchdog watchdog;
    struct host_protocol_frame request;
    struct host_protocol_frame response;
    bool has_response;
    uint16_t result;
    unsigned index;

    fake_freertos_reset();
    fake_motor_reset_all();
    for (index = 0U; index < HOST_DISPATCH_AXIS_COUNT; ++index) {
        CHECK(fake_motor_start(&motors[index], index) == MOTOR_OK);
        axes[index] = &motors[index].base;
    }
    CHECK(host_watchdog_init(&watchdog, 0U, 500U) == HOST_WATCHDOG_OK);
    host_dispatch_init(&dispatch, axes, &watchdog);
    CHECK(dispatch.dc == NULL);
    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                           0x4500U, 0U, &response, &has_response) == HOST_PROTOCOL_OK);
    for (index = 0U; index < sizeof(commands); ++index) {
        host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST,
                                 (uint16_t)(0x4501U + index), commands[index], 4U);
        if (commands[index] == HOST_PROTOCOL_CMD_SET_VELOCITY) {
            request.payload_length = 4U;
            CHECK(host_protocol_payload_write_i32(request.payload, 4U, 0U, 1200) == HOST_PROTOCOL_OK);
        }
        CHECK(host_dispatch_handle(&dispatch, &request, 1U, &response,
                                    &has_response) == HOST_PROTOCOL_OK);
        CHECK(has_response && response.axis == 4U && response.payload_length == 2U);
        CHECK(response_result(&response, HOST_PROTOCOL_RESULT_NOT_CONFIGURED));
    }
    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_GET_DEVICE_INFO, 0U,
                           0x4510U, 2U, &response, &has_response) == HOST_PROTOCOL_OK);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
    CHECK(response.payload_length == 19U && response.payload[2] == 4U);
    CHECK(response.payload[15] == 4U && response.payload[16] == 3U);
    CHECK(response.payload[17] == 0U && response.payload[18] == 3U);
    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_GET_DEVICE_INFO, 4U,
                           0x4511U, 2U, &response, &has_response) == HOST_PROTOCOL_OK);
    CHECK(response.payload_length == 7U && response.payload[2] == 1U);
    CHECK(response.payload[3] == 4U && response.payload[4] == 3U);

    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_STOP_ALL, 0U,
                           0x4512U, 3U, &response, &has_response) == HOST_PROTOCOL_OK);
    CHECK(has_response && response.payload_length == 10U);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_MULTI_AXIS_NOT_ALL_OK));
    for (index = 0U; index < HOST_DISPATCH_AXIS_COUNT; ++index) {
        CHECK(host_protocol_payload_read_u16(response.payload, 10U,
                                              (uint16_t)(2U + 2U * index), &result) == HOST_PROTOCOL_OK);
        CHECK(result == HOST_PROTOCOL_RESULT_OK);
        CHECK(motors[index].stop_calls == 1U);
        CHECK(motors[index].enable_calls == 0U && motors[index].disable_calls == 0U);
        CHECK(motors[index].velocity_calls == 0U);
        CHECK(motor_deinit(&motors[index].base) == MOTOR_OK);
    }
    CHECK(host_protocol_payload_read_u16(response.payload, 10U, 8U, &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_NOT_CONFIGURED);
    CHECK(host_protocol_validate_frame(&response) == HOST_PROTOCOL_OK);
    return 0;
}

static int test_axis4_configured_dispatch_and_stop_failure(void)
{
    struct fake_motor motors[HOST_DISPATCH_AXIS_COUNT];
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT];
    struct dc_motor dc = {0};
    struct fake_dc_output output;
    struct host_dispatch dispatch;
    struct host_watchdog watchdog;
    struct host_protocol_frame request;
    struct host_protocol_frame response;
    bool has_response;
    uint16_t result;
    unsigned index;

    fake_freertos_reset();
    fake_motor_reset_all();
    for (index = 0U; index < HOST_DISPATCH_AXIS_COUNT; ++index) {
        CHECK(fake_motor_start(&motors[index], index) == MOTOR_OK);
        axes[index] = &motors[index].base;
    }
    CHECK(fake_dc_init(&dc, &output) == MOTOR_OK);
    CHECK(host_watchdog_init(&watchdog, 0U, 500U) == HOST_WATCHDOG_OK);
    host_dispatch_init(&dispatch, axes, &watchdog);
    dispatch.dc = &dc;
    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                           0x4600U, 0U, &response, &has_response) == HOST_PROTOCOL_OK);
    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 0x4601U,
                             HOST_PROTOCOL_CMD_SET_VELOCITY, 4U);
    request.payload_length = 4U;
    CHECK(host_protocol_payload_write_i32(request.payload, 4U, 0U, 1200) == HOST_PROTOCOL_OK);
    CHECK(host_dispatch_handle(&dispatch, &request, 1U, &response, &has_response) == HOST_PROTOCOL_OK);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_ENABLE, 4U,
                           0x4602U, 2U, &response, &has_response) == HOST_PROTOCOL_OK);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
    CHECK(output.rpm == 1200U && output.enabled);
    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_STOP_ALL, 0U,
                           0x4603U, 3U, &response, &has_response) == HOST_PROTOCOL_OK);
    CHECK(response.payload_length == 10U && response_result(&response, HOST_PROTOCOL_RESULT_OK));
    CHECK(!output.enabled && output.rpm == 0U);

    output.result = MOTOR_ERR_IO;
    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_STOP_ALL, 0U,
                           0x4604U, 4U, &response, &has_response) == HOST_PROTOCOL_OK);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_MULTI_AXIS_NOT_ALL_OK));
    CHECK(host_protocol_payload_read_u16(response.payload, 10U, 8U, &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_COMMUNICATION);
    for (index = 0U; index < HOST_DISPATCH_AXIS_COUNT; ++index) {
        CHECK(motors[index].stop_calls == 2U);
        CHECK(motors[index].enable_calls == 0U && motors[index].velocity_calls == 0U);
        CHECK(motor_deinit(&motors[index].base) == MOTOR_OK);
    }
    return 0;
}

/*
 * 轴 2（转台）与轴 3（磨角）不得同时运动。
 *
 * 命令返回 OK 只代表被驱动器接受，物理运动可能仍在进行，因此执行器在
 * 下发运动前会读另一轴状态：只要对方报告 BUSY/RUNNING，本次运动命令
 * 返回 BUSY，由上位机等待后重试。查询与安全类命令不受此限制。
 */
static int test_axis2_axis3_motion_interlock(void)
{
    struct fake_motor motors[3];
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT];
    struct host_dispatch dispatch;
    struct host_watchdog watchdog;
    struct host_protocol_frame response;
    bool has_response;
    unsigned axis;

    fake_freertos_reset();
    fake_motor_reset_all();
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
        CHECK(fake_motor_start(&motors[axis], axis) == MOTOR_OK);
        axes[axis] = &motors[axis].base;
    }
    CHECK(host_watchdog_init(&watchdog, 0U, 500U) == HOST_WATCHDOG_OK);
    host_dispatch_init(&dispatch, axes, &watchdog);
    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 1U, 1U,
                           &response, &has_response) == HOST_PROTOCOL_OK);
    CHECK(!has_response);

    /* 轴 2 还在运动：轴 3 的相对运动被拒绝，且没有真的下发。 */
    motors[1].status_busy = true;
    CHECK(dispatch_i64_request(&dispatch, HOST_PROTOCOL_CMD_MOVE_RELATIVE, 3U,
                              2U, 2U, INT64_C(500), &response,
                              &has_response) == HOST_PROTOCOL_OK);
    CHECK(has_response);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_BUSY));
    CHECK(motors[2].relative_calls == 0U);

    /* 反过来同样成立：轴 3 在运动时轴 2 的绝对运动被拒绝。 */
    motors[1].status_busy = false;
    motors[2].status_busy = true;
    CHECK(dispatch_i64_request(&dispatch, HOST_PROTOCOL_CMD_MOVE_ABSOLUTE, 2U,
                              3U, 3U, INT64_C(900), &response,
                              &has_response) == HOST_PROTOCOL_OK);
    CHECK(has_response);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_BUSY));
    CHECK(motors[1].absolute_calls == 0U);

    /* 安全/查询命令不受互锁影响，仍可立即执行。 */
    CHECK(dispatch_request(&dispatch, HOST_PROTOCOL_CMD_STOP, 2U, 4U, 4U,
                           &response, &has_response) == HOST_PROTOCOL_OK);
    CHECK(has_response);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
    CHECK(motors[1].stop_calls == 1U);

    /* 对方停稳后，运动命令恢复正常。 */
    motors[1].status_busy = false;
    motors[2].status_busy = false;
    CHECK(dispatch_i64_request(&dispatch, HOST_PROTOCOL_CMD_MOVE_RELATIVE, 3U,
                              5U, 5U, INT64_C(400), &response,
                              &has_response) == HOST_PROTOCOL_OK);
    CHECK(has_response);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
    CHECK(motors[2].relative_calls == 1U);

    /* 轴 1 不在互锁对内：轴 3 运动不影响轴 1。 */
    motors[2].status_busy = true;
    CHECK(dispatch_i64_request(&dispatch, HOST_PROTOCOL_CMD_MOVE_RELATIVE, 1U,
                              6U, 6U, INT64_C(100), &response,
                              &has_response) == HOST_PROTOCOL_OK);
    CHECK(has_response);
    CHECK(response_result(&response, HOST_PROTOCOL_RESULT_OK));
    CHECK(motors[0].relative_calls == 1U);

    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
        CHECK(motor_deinit(&motors[axis].base) == MOTOR_OK);
    }
    return 0;
}

int main(void)
{
    CHECK(test_axis4_unconfigured_dispatch_and_stop_all() == 0);
    CHECK(test_axis4_configured_dispatch_and_stop_failure() == 0);
    CHECK(test_job_execute_contracts() == 0);
    CHECK(test_feedback_validity_and_failed_transaction() == 0);
    CHECK(test_invalid_completion_semantics() == 0);
    CHECK(test_cancelled_completion_semantics() == 0);
    CHECK(test_completion_reinitialization() == 0);
    CHECK(test_dispatch_commands_and_mode() == 0);
    CHECK(test_three_axis_normal_dispatch_matrix() == 0);
    CHECK(test_axis2_axis3_motion_interlock() == 0);
    CHECK(test_capability_contracts() == 0);
    CHECK(test_watchdog_latch_stop_all_and_unknown() == 0);
    puts("host dispatch tests passed");
    return 0;
}
