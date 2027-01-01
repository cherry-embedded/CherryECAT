/*
 * Copyright (c) 2025, sakumisu
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef EC_TOPOLOGY_H
#define EC_TOPOLOGY_H

#include "ec_master.h"

int ec_slave_read_receive_times(ec_slave_t *slave);
int ec_slave_read_dl_status(ec_slave_t *slave);

int ec_master_read_bus_state(ec_master_t *master);
int ec_master_latch_receive_times(ec_master_t *master);
int ec_master_calc_dc(ec_master_t *master);

#endif
