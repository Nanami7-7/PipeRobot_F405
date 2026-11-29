/*
 * Test-only acceptance model for the future host_service FAULT and
 * STOP_FAILURE producer chain.  This file intentionally does not include
 * production headers or claim that those producer APIs already exist.
 */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define TEST_EVENT_QUEUE_CAPACITY 4U

enum test_event_kind {
    TEST_EVENT_FAULT = 1,
    TEST_EVENT_STOP_FAILURE = 5,
};

enum test_event_submit_result {
    TEST_EVENT_ACCEPTED = 0,
    TEST_EVENT_DUPLICATE = 1,
    TEST_EVENT_FULL = 2,
    TEST_EVENT_INVALID = -1,
};

struct test_event {
    uint32_t incident_id;
    enum test_event_kind kind;
    uint8_t axis;
    int32_t code;
    int32_t detail;
};

struct test_event_mailbox {
    struct test_event events[TEST_EVENT_QUEUE_CAPACITY];
    size_t head;
    size_t count;
};

static void check_failed(const char *expression, int line)
{
    fprintf(stderr, "FAIL line %d: %s\n", line, expression);
}

#define CHECK(expression) \
    do { \
        if (!(expression)) { \
            check_failed(#expression, __LINE__); \
            return 1; \
        } \
    } while (0)

static void test_event_mailbox_init(struct test_event_mailbox *mailbox)
{
    memset(mailbox, 0, sizeof(*mailbox));
}

static int test_event_is_valid(const struct test_event *event)
{
    return event != NULL && event->incident_id != 0U &&
           (event->kind == TEST_EVENT_FAULT ||
            event->kind == TEST_EVENT_STOP_FAILURE);
}

static int test_event_same_identity(const struct test_event *left,
                                    const struct test_event *right)
{
    return left->incident_id == right->incident_id &&
           left->kind == right->kind && left->axis == right->axis;
}

static enum test_event_submit_result test_event_mailbox_submit(
    struct test_event_mailbox *mailbox, const struct test_event *event)
{
    size_t index;

    if (mailbox == NULL || !test_event_is_valid(event)) {
        return TEST_EVENT_INVALID;
    }

    for (index = 0U; index < mailbox->count; ++index) {
        size_t slot = (mailbox->head + index) % TEST_EVENT_QUEUE_CAPACITY;
        if (test_event_same_identity(&mailbox->events[slot], event)) {
            return TEST_EVENT_DUPLICATE;
        }
    }

    if (mailbox->count == TEST_EVENT_QUEUE_CAPACITY) {
        return TEST_EVENT_FULL;
    }

    mailbox->events[(mailbox->head + mailbox->count) %
                    TEST_EVENT_QUEUE_CAPACITY] = *event;
    mailbox->count++;
    return TEST_EVENT_ACCEPTED;
}

static int test_event_mailbox_pop(struct test_event_mailbox *mailbox,
                                  struct test_event *event)
{
    if (mailbox == NULL || event == NULL || mailbox->count == 0U) {
        return 0;
    }

    *event = mailbox->events[mailbox->head];
    mailbox->head = (mailbox->head + 1U) % TEST_EVENT_QUEUE_CAPACITY;
    mailbox->count--;
    return 1;
}

static struct test_event make_event(uint32_t incident_id,
                                    enum test_event_kind kind,
                                    uint8_t axis,
                                    int32_t code,
                                    int32_t detail)
{
    struct test_event event = {
        .incident_id = incident_id,
        .kind = kind,
        .axis = axis,
        .code = code,
        .detail = detail,
    };
    return event;
}

static int test_distinct_fault_and_stop_failure_are_retained(void)
{
    struct test_event_mailbox mailbox;
    struct test_event fault = make_event(7U, TEST_EVENT_FAULT, 1U, 10, 20);
    struct test_event stop_failure =
        make_event(7U, TEST_EVENT_STOP_FAILURE, 1U, 30, 40);

    test_event_mailbox_init(&mailbox);
    CHECK(test_event_mailbox_submit(&mailbox, &fault) == TEST_EVENT_ACCEPTED);
    CHECK(test_event_mailbox_submit(&mailbox, &stop_failure) ==
          TEST_EVENT_ACCEPTED);
    CHECK(mailbox.count == 2U);
    return 0;
}

static int test_duplicate_identity_is_suppressed(void)
{
    struct test_event_mailbox mailbox;
    struct test_event first = make_event(9U, TEST_EVENT_FAULT, 2U, 11, 22);
    struct test_event retry = make_event(9U, TEST_EVENT_FAULT, 2U, 99, 88);

    test_event_mailbox_init(&mailbox);
    CHECK(test_event_mailbox_submit(&mailbox, &first) == TEST_EVENT_ACCEPTED);
    CHECK(test_event_mailbox_submit(&mailbox, &retry) == TEST_EVENT_DUPLICATE);
    CHECK(mailbox.count == 1U);
    return 0;
}

static int test_full_queue_preserves_pending_event_for_retry(void)
{
    struct test_event_mailbox mailbox;
    struct test_event popped;
    struct test_event pending =
        make_event(99U, TEST_EVENT_STOP_FAILURE, 3U, 50, 60);
    uint32_t incident_id;

    test_event_mailbox_init(&mailbox);
    for (incident_id = 1U; incident_id <= TEST_EVENT_QUEUE_CAPACITY;
         ++incident_id) {
        struct test_event event =
            make_event(incident_id, TEST_EVENT_FAULT, 0U, 1, 2);
        CHECK(test_event_mailbox_submit(&mailbox, &event) ==
              TEST_EVENT_ACCEPTED);
    }

    CHECK(test_event_mailbox_submit(&mailbox, &pending) == TEST_EVENT_FULL);
    CHECK(test_event_mailbox_pop(&mailbox, &popped) == 1);
    CHECK(popped.incident_id == 1U);
    CHECK(test_event_mailbox_submit(&mailbox, &pending) == TEST_EVENT_ACCEPTED);

    CHECK(test_event_mailbox_pop(&mailbox, &popped) == 1);
    CHECK(popped.incident_id == 2U);
    CHECK(test_event_mailbox_pop(&mailbox, &popped) == 1);
    CHECK(popped.incident_id == 3U);
    CHECK(test_event_mailbox_pop(&mailbox, &popped) == 1);
    CHECK(popped.incident_id == 4U);
    CHECK(test_event_mailbox_pop(&mailbox, &popped) == 1);
    CHECK(popped.incident_id == 99U);
    CHECK(mailbox.count == 0U);
    return 0;
}

static int test_duplicate_is_reported_even_when_queue_is_full(void)
{
    struct test_event_mailbox mailbox;
    struct test_event duplicate = make_event(2U, TEST_EVENT_FAULT, 0U, 90, 91);
    uint32_t incident_id;

    test_event_mailbox_init(&mailbox);
    for (incident_id = 1U; incident_id <= TEST_EVENT_QUEUE_CAPACITY;
         ++incident_id) {
        struct test_event event =
            make_event(incident_id, TEST_EVENT_FAULT, 0U, 1, 2);
        CHECK(test_event_mailbox_submit(&mailbox, &event) ==
              TEST_EVENT_ACCEPTED);
    }

    CHECK(test_event_mailbox_submit(&mailbox, &duplicate) ==
          TEST_EVENT_DUPLICATE);
    CHECK(mailbox.count == TEST_EVENT_QUEUE_CAPACITY);
    return 0;
}

int main(void)
{
    CHECK(test_distinct_fault_and_stop_failure_are_retained() == 0);
    CHECK(test_duplicate_identity_is_suppressed() == 0);
    CHECK(test_full_queue_preserves_pending_event_for_retry() == 0);
    CHECK(test_duplicate_is_reported_even_when_queue_is_full() == 0);

    puts("diagnostic event acceptance tests: PASS");
    return 0;
}
