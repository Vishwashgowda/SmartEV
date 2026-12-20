/*
 * Fault injection: linked with -Wl,--wrap=malloc, so that every malloc() of
 * the project comes here. Storing a fault code fails as if no memory were left.
 */
#include <stdlib.h>

#include "diagnostics.h"

void *__real_malloc(size_t size);
void *__wrap_malloc(size_t size);

void *__wrap_malloc(size_t size)
{
    return size == sizeof(DtcNode) ? NULL : __real_malloc(size);
}
