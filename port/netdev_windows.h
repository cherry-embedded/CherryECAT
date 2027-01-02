/*
 * Copyright (c) 2026, sakumisu
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdint.h>

int ec_windows_list_adapters(void);
int ec_windows_open_adapter(uint32_t index);
void ec_windows_close_adapter(void);
#ifdef CONFIG_EC_WINDOWS_ASYNC_TX
void ec_windows_tx_stats(void);
#endif
