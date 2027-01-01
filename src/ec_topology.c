/*
 * Copyright (c) 2025, sakumisu
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "ec_topology.h"

static uint8_t ec_slave_get_previous_port(const ec_slave_t *slave, uint8_t port_index)
{
    static const uint8_t prev_table[EC_MAX_PORTS] = {
        2, 3, 1, 0
    };

    do {
        port_index = prev_table[port_index];
        if (slave->ports[port_index].next_slave) {
            return port_index;
        }
    } while (port_index);

    return 0;
}

static uint8_t ec_slave_get_next_port(const ec_slave_t *slave, uint8_t port_index)
{
    static const uint8_t next_table[EC_MAX_PORTS] = {
        3, 2, 0, 1
    };

    do {
        port_index = next_table[port_index];
        if (slave->ports[port_index].next_slave) {
            return port_index;
        }
    } while (port_index);

    return 0;
}

/* Build the port tree in ESC traversal order (0 -> 3 -> 1 -> 2).
 * Backtrack via port 0 when a branch ends. A master-facing port has no child. */
static int ec_master_calc_topology(ec_master_t *master)
{
    static const uint8_t next_table[EC_MAX_PORTS] = { 3, 2, 0, 1 };
    ec_slave_t *parent = NULL;
    uint32_t connections = 0;

    for (uint32_t i = 0; i < master->slave_count; i++) {
        ec_slave_t *slave = &master->slaves[i];
        unsigned int outputs = 0;
        for (uint8_t p = 0; p < EC_MAX_PORTS; p++) {
            slave->ports[p].next_slave = NULL;
            slave->ports[p].delay_to_next_dc = 0;
            if (p && !slave->ports[p].link.loop_closed) {
                outputs++;
            }
        }
        connections += outputs;
        if (i + 1 == master->slave_count && connections != master->slave_count - 1) {
            return -EC_ERR_WC;
        }
        while (parent) {
            uint8_t p = next_table[0];
            while (p && (parent->ports[p].link.loop_closed || parent->ports[p].next_slave)) {
                p = next_table[p];
            }
            if (p) {
                parent->ports[p].next_slave = slave;
                slave->ports[0].next_slave = parent;
                break;
            }
            parent = parent->ports[0].next_slave;
        }
        if (i && !parent) {
            return -EC_ERR_WC;
        }
        parent = slave;
    }
    return 0;
}

/** Calculates the sum of round-trip-times of connected ports 1-3.
 *
 * \return Round-trip-time in ns.
 */
static uint32_t ec_slave_calc_rtt_sum(const ec_slave_t *slave)
{
    uint32_t rtt_sum = 0, rtt;
    uint8_t port_index = ec_slave_get_next_port(slave, 0);

    while (port_index != 0) {
        uint8_t prev_index =
            ec_slave_get_previous_port(slave, port_index);

        rtt = slave->ports[port_index].receive_time -
              slave->ports[prev_index].receive_time;
        rtt_sum += rtt;
        port_index = ec_slave_get_next_port(slave, port_index);
    }

    return rtt_sum;
}

/* Walk linear chains without consuming one stack frame per slave. */
static ec_slave_t *ec_slave_find_next_dc_slave(ec_slave_t *slave)
{
    while (slave && !slave->base_dc_supported) {
        uint8_t p = ec_slave_get_next_port(slave, 0);
        if (!p) {
            return NULL;
        }
        uint8_t next;
        while ((next = ec_slave_get_next_port(slave, p)) != 0) {
            ec_slave_t *dc = ec_slave_find_next_dc_slave(slave->ports[p].next_slave);
            if (dc) {
                return dc;
            }
            p = next;
        }
        slave = slave->ports[p].next_slave;
    }
    return slave;
}

static void ec_slave_calc_port_delays(ec_slave_t *slave)
{
    uint8_t port_index;
    ec_slave_t *next_slave, *next_dc;
    uint32_t rtt, next_rtt_sum;

    port_index = ec_slave_get_next_port(slave, 0);

    while (port_index != 0) {
        next_slave = slave->ports[port_index].next_slave;
        next_dc = ec_slave_find_next_dc_slave(next_slave);

        if (next_dc) {
            uint8_t prev_port =
                ec_slave_get_previous_port(slave, port_index);

            rtt = slave->ports[port_index].receive_time -
                  slave->ports[prev_port].receive_time;
            next_rtt_sum = ec_slave_calc_rtt_sum(next_dc);

            slave->ports[port_index].delay_to_next_dc =
                (rtt - next_rtt_sum) / 2;
            next_dc->ports[0].delay_to_next_dc =
                (rtt - next_rtt_sum) / 2;
        }

        port_index = ec_slave_get_next_port(slave, port_index);
    }
}

/* Only a branch with a remaining sibling needs a recursive return. */
static uint32_t ec_slave_calc_transmission_delays(ec_slave_t *slave, uint32_t delay)
{
    uint32_t return_delay = 0;

    while (slave) {
        slave->transmission_delay = delay;
        return_delay += slave->ports[0].delay_to_next_dc;
        uint8_t p = ec_slave_get_next_port(slave, 0);
        if (!p) {
            break;
        }
        uint8_t next;
        while ((next = ec_slave_get_next_port(slave, p)) != 0) {
            ec_slave_t *child = ec_slave_find_next_dc_slave(slave->ports[p].next_slave);
            if (child) {
                delay = ec_slave_calc_transmission_delays(child, delay + slave->ports[p].delay_to_next_dc);
            }
            p = next;
        }
        ec_slave_port_t *port = &slave->ports[p];
        slave = ec_slave_find_next_dc_slave(port->next_slave);
        if (slave) {
            delay += port->delay_to_next_dc;
        }
    }
    return delay + return_delay;
}

int ec_slave_read_receive_times(ec_slave_t *slave)
{
    ec_datagram_t *d = &slave->master->main_datagram;

    ec_datagram_fprd(d, slave->station_address, ESCREG_OF(ESCREG->RCV_TIME[0]), 16);
    ec_datagram_zero(d);
    d->netdev_idx = slave->netdev_idx;
    int ret = ec_master_queue_ext_datagram(slave->master, d, true, true);
    if (ret < 0) {
        return ret;
    }
    for (uint8_t i = 0; i < EC_MAX_PORTS; i++) {
        slave->ports[i].receive_time = EC_READ_U32(d->data + 4 * i);
    }
    return 0;
}

int ec_slave_read_dl_status(ec_slave_t *slave)
{
    ec_datagram_t *d = &slave->master->main_datagram;

    ec_datagram_fprd(d, slave->station_address, ESCREG_OF(ESCREG->ESC_DL_STAT), 2);
    ec_datagram_zero(d);
    d->netdev_idx = slave->netdev_idx;
    int ret = ec_master_queue_ext_datagram(slave->master, d, true, true);
    if (ret < 0) {
        return ret;
    }
    uint16_t status = EC_READ_U16(d->data);
    for (uint8_t i = 0; i < EC_MAX_PORTS; i++) {
        slave->ports[i].link.link_up = (status >> (4 + i)) & 1U;
        slave->ports[i].link.loop_closed = (status >> (8 + i * 2)) & 1U;
        slave->ports[i].link.signal_detected = (status >> (9 + i * 2)) & 1U;
    }
    return 0;
}

int ec_master_read_bus_state(ec_master_t *master)
{
    ec_datagram_t *datagram = &master->main_datagram;

    ec_datagram_brd(datagram, ESCREG_OF(ESCREG->AL_STAT), 2);
    ec_datagram_zero(datagram);
    datagram->netdev_idx = EC_NETDEV_MAIN;
    return ec_master_queue_ext_datagram(master, datagram, true, true);
}

int ec_master_latch_receive_times(ec_master_t *master)
{
    ec_datagram_t *d = &master->main_datagram;

    ec_datagram_bwr(d, ESCREG_OF(ESCREG->RCV_TIME[0]), 4);
    ec_datagram_zero(d);
    d->netdev_idx = EC_NETDEV_MAIN;
    return ec_master_queue_ext_datagram(master, d, true, true);
}

static void ec_master_set_dc_ref_clock(ec_master_t *master, ec_slave_t *ref)
{
    master->dc_ref_clock = ref;

    if (ref) {
        EC_LOG_INFO("Using slave %u as DC reference clock\n", ref->index);
    } else {
        EC_LOG_INFO("No DC reference clock found\n");
    }

    ec_datagram_fpwr(&master->dc_ref_sync_datagram,
                     ref ? ref->station_address : 0xffff, ESCREG_OF(ESCREG->SYS_TIME), ref ? (ref->base_dc_range == EC_DC_64 ? 8 : 4) : 4);
    ec_datagram_frmw(&master->dc_all_sync_datagram,
                     ref ? ref->station_address : 0xffff, ESCREG_OF(ESCREG->SYS_TIME), ref ? (ref->base_dc_range == EC_DC_64 ? 8 : 4) : 4);
}

int ec_master_calc_dc(ec_master_t *master)
{
    ec_slave_t *first_dc = NULL;
    int ret = ec_master_calc_topology(master);
    if (ret < 0) {
        return ret;
    }

    for (uint32_t i = 0; i < master->slave_count; i++) {
        ec_slave_t *slave = &master->slaves[i];
        if (slave->base_dc_supported) {
            if (!first_dc) {
                first_dc = slave;
            }
            ec_slave_calc_port_delays(slave);
        }
    }
    ec_slave_calc_transmission_delays(first_dc, 0);
    ec_master_set_dc_ref_clock(master, first_dc);
    return 0;
}
