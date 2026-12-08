/*
 * Host-test stand-in for esp_heap_caps.h (allocations are counted).
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#define MALLOC_CAP_DMA (1u << 3)

void *heap_caps_calloc(size_t n, size_t size, uint32_t caps);
void heap_caps_free(void *ptr);
