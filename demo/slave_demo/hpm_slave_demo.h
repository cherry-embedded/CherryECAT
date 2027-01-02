/*
 * Copyright (c) 2024 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */

#ifndef HPM_SLAVE_DEMO_H
#define HPM_SLAVE_DEMO_H

void hpm_motor_reset_all(void);
int motor_control(int argc, const char **argv);
int speed_control(int argc, const char **argv);
int position_control(int argc, const char **argv);

#endif
