#ifndef TEST_STUB_CMSIS_OS2_H
#define TEST_STUB_CMSIS_OS2_H

#include <stdint.h>

typedef void *osMutexId_t;
typedef struct {
    const char *name;
    uint32_t attr_bits;
} osMutexAttr_t;

#define osMutexRecursive  0x01U
#define osMutexPrioInherit 0x02U
#define osWaitForever     0xFFFFFFFFU

static inline osMutexId_t osMutexNew(const osMutexAttr_t *attr)
{
    (void)attr;
    return (osMutexId_t)0x1;
}

static inline int32_t osMutexAcquire(osMutexId_t mutex_id, uint32_t timeout)
{
    (void)mutex_id;
    (void)timeout;
    return 0;
}

static inline int32_t osMutexRelease(osMutexId_t mutex_id)
{
    (void)mutex_id;
    return 0;
}

#endif
