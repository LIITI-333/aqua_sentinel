#ifndef TEST_STUB_EVENT_GROUPS_H
#define TEST_STUB_EVENT_GROUPS_H

#include <stdint.h>

typedef void *EventGroupHandle_t;
typedef uint32_t EventBits_t;

static inline EventGroupHandle_t xEventGroupCreate(void)
{
    return (EventGroupHandle_t)0x2;
}

static inline EventBits_t xEventGroupSetBits(EventGroupHandle_t event_group,
                                             EventBits_t bits_to_set)
{
    (void)event_group;
    return bits_to_set;
}

#endif
