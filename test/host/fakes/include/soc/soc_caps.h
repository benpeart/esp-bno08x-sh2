/*
 * Host-test stand-in for soc/soc_caps.h (a chip whose pad holds need the
 * global deep-sleep hold switch, so that path is exercised).
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#define SOC_GPIO_SUPPORT_HOLD_IO_IN_DSLP 1
#define SOC_GPIO_SUPPORT_HOLD_SINGLE_IO_IN_DSLP 0
