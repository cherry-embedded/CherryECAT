/*
 * Copyright (c) 2024 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */

#include <errno.h>
#include "ec_master.h"
#include "cia402_def.h"
#include "hpm_slave_demo.h"

#define TEST_HPM_MOTOR_MAX_SLAVES 32U

typedef struct {
    volatile bool enable;
    bool fault_reset_sent;
    volatile bool position_set;
    volatile int32_t speed;
    volatile int32_t position;
} hpm_motor_config_t;

static hpm_motor_config_t hpm_motors[TEST_HPM_MOTOR_MAX_SLAVES];

static uint8_t hpm_motor_mode(const ec_slave_t *slave)
{
    if ((slave->sii.product_code != 0x00000003U && slave->sii.product_code != 0x00000004U) ||
        slave->odata_size != sizeof(TCiA402PDO1601) ||
        slave->idata_size != sizeof(TCiA402PDO1A01) || !slave->config) {
        return NO_MODE;
    }

    for (uint8_t i = 0; i < slave->config->sync_count; i++) {
        const ec_sync_info_t *sync = &slave->config->sync[i];
        if (sync->dir != EC_DIR_OUTPUT || sync->n_pdos != 1) {
            continue;
        }
        if (sync->pdos[0].index == 0x1601) {
            return CYCLIC_SYNC_POSITION_MODE;
        }
        if (sync->pdos[0].index == 0x1602) {
            return CYCLIC_SYNC_VELOCITY_MODE;
        }
    }
    return NO_MODE;
}

static void hpm_motor_pdo(ec_slave_t *slave, uint8_t *output, uint8_t *input, uint8_t mode)
{
    hpm_motor_config_t *motor = &hpm_motors[slave->index];
    TCiA402PDO1A01 feedback;

    ec_memcpy(&feedback, input, sizeof(feedback));
    uint16_t state = EC_READ_U16(input);
    state &= STATUSWORD_STATE_MASK;
    int32_t actual_position = feedback.ObjPositionActualValue;
    uint16_t control = CONTROLWORD_COMMAND_DISABLEVOLTAGE;

    bool enable = motor->enable;
    if (!enable) {
        control = CONTROLWORD_COMMAND_DISABLEVOLTAGE;
        motor->fault_reset_sent = false;
    } else {
        switch (state) {
            case STATUSWORD_STATE_SWITCHEDONDISABLED:
                control = CONTROLWORD_COMMAND_SHUTDOWN;
                break;
            case STATUSWORD_STATE_READYTOSWITCHON:
                control = CONTROLWORD_COMMAND_SWITCHON;
                break;
            case STATUSWORD_STATE_SWITCHEDON:
            case STATUSWORD_STATE_OPERATIONENABLED:
            case STATUSWORD_STATE_QUICKSTOPACTIVE:
                control = CONTROLWORD_COMMAND_ENABLEOPERATION;
                break;
            case STATUSWORD_STATE_FAULT:
                if (!motor->fault_reset_sent) {
                    control = CONTROLWORD_COMMAND_FAULTRESET;
                    motor->fault_reset_sent = true;
                }
                break;
            default:
                break;
        }
        if (state != STATUSWORD_STATE_FAULT) {
            motor->fault_reset_sent = false;
        }
    }

    /* Packed PDO fields may be unaligned in the process data buffer. */
    if (mode == CYCLIC_SYNC_VELOCITY_MODE) {
        TCiA402PDO1602 command = {
            .ObjControlWord = control,
            .ObjTargetVelocity = enable ? motor->speed : 0,
            .Padding16Bit = 0,
        };
        ec_memcpy(output, &command, sizeof(command));
    } else {
        TCiA402PDO1601 command = {
            .ObjControlWord = control,
            .ObjTargetPosition = enable && motor->position_set ? motor->position : actual_position,
            .Padding16Bit = 0,
        };
        ec_memcpy(output, &command, sizeof(command));
    }
}

// weak api used in ec_cmd.c
void ec_pdo_callback(ec_slave_t *slave, uint8_t *output, uint8_t *input)
{
    if (slave->sii.vendor_id != 0x0048504DU || slave->current_state != EC_SLAVE_STATE_OP) {
        return;
    }

    switch (slave->sii.product_code) {
        case 0x00000001U:
        case 0x00000005U: {
            if (slave->idata_size == sizeof(uint32_t) && slave->odata_size == sizeof(uint32_t)) {
                uint32_t value = EC_READ_U32(input);
                EC_WRITE_U32(output, value);
            }
            break;
        }
        case 0x00000003U:
        case 0x00000004U: {
            uint8_t mode = hpm_motor_mode(slave);
            if (mode != NO_MODE && slave->index < TEST_HPM_MOTOR_MAX_SLAVES) {
                hpm_motor_pdo(slave, output, input, mode);
            }
        } break;
    }
}

void hpm_motor_reset_all(void)
{
    size_t flags = ec_osal_enter_critical_section();
    memset(hpm_motors, 0, sizeof(hpm_motors));
    ec_osal_leave_critical_section(flags);
}

static hpm_motor_config_t *parse_motor_args(int argc, const char **argv, int32_t *value)
{
    if (argc != 4 || strcmp(argv[1], "-p") != 0) {
        return NULL;
    }

    char *end;
    unsigned long index = strtoul(argv[2], &end, 10);
    if (argv[2][0] < '0' || argv[2][0] > '9' || *end || index >= TEST_HPM_MOTOR_MAX_SLAVES) {
        return NULL;
    }

    errno = 0;
    long target = strtol(argv[3], &end, 10);
    if (end == argv[3] || *end || errno == ERANGE || target < INT32_MIN || target > INT32_MAX) {
        return NULL;
    }
    *value = (int32_t)target;
    return &hpm_motors[index];
}

int motor_control(int argc, const char **argv)
{
    int32_t enable;
    hpm_motor_config_t *motor = parse_motor_args(argc, argv, &enable);
    if (!motor || (enable != 0 && enable != 1)) {
        printf("Usage: motor_control -p <idx> <0|1>\n");
        return -1;
    }

    size_t flags = ec_osal_enter_critical_section();
    motor->enable = enable;
    ec_osal_leave_critical_section(flags);
    return 0;
}

int speed_control(int argc, const char **argv)
{
    int32_t speed;
    hpm_motor_config_t *motor = parse_motor_args(argc, argv, &speed);
    if (!motor) {
        printf("Usage: speed_control -p <idx> <velocity>\n");
        return -1;
    }

    size_t flags = ec_osal_enter_critical_section();
    motor->speed = speed;
    ec_osal_leave_critical_section(flags);
    return 0;
}

int position_control(int argc, const char **argv)
{
    int32_t position;
    hpm_motor_config_t *motor = parse_motor_args(argc, argv, &position);
    if (!motor) {
        printf("Usage: position_control -p <idx> <position>\n");
        return -1;
    }

    size_t flags = ec_osal_enter_critical_section();
    motor->position = position;
    motor->position_set = true;
    ec_osal_leave_critical_section(flags);
    return 0;
}
