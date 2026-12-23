// The kernel includes <stdlib.h> but uses nothing from it beyond NULL and size_t (it would call
// malloc only with configSUPPORT_DYNAMIC_ALLOCATION, which is off). No C library here: see string.h
#pragma once
#include <stddef.h>
