/*
 * Copyright (c) 2025, sakumisu
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "ec_master.h"

#define EC_DATAGRAM_TIMEOUT_NS      (50 * 1000 * 1000ULL) // 50ms
#define EC_NONPERIOD_POLL_BUDGET_NS (1 * 1000 * 1000ULL)  // 1ms
#define EC_LINK_POLL_INTERVAL_MS    100

void ec_master_period_process(void *arg);

EC_FAST_CODE_SECTION void ec_master_queue_datagram(ec_master_t *master, ec_datagram_t *datagram)
{
    ec_datagram_t *queued_datagram;

    datagram->working_counter = 0;

    ec_dlist_for_each_entry(queued_datagram, &master->datagram_queue, queue)
    {
        if (queued_datagram == datagram) {
            datagram->state = EC_DATAGRAM_QUEUED;
            return;
        }
    }

    ec_dlist_add_tail(&master->datagram_queue, &datagram->queue);
    datagram->state = EC_DATAGRAM_QUEUED;
}

EC_FAST_CODE_SECTION void ec_master_unqueue_datagram(ec_master_t *master, ec_datagram_t *datagram)
{
    (void)master;

    ec_dlist_del_init(&datagram->queue);

    if (datagram->waiter) {
        datagram->waiter = false;
        ec_osal_sem_give(datagram->wait);
    }
}

EC_FAST_CODE_SECTION void ec_master_send_datagrams(ec_master_t *master, uint8_t netdev_idx)
{
    ec_datagram_t *datagram, *next;
    size_t datagram_size;
    uint8_t *frame_data, *cur_data = NULL;
    void *follows_word;
    uint64_t jiffies_sent;
    unsigned int more_datagrams_waiting;
    ec_dlist_t sent_datagrams;

    ec_dlist_init(&sent_datagrams);

    do {
        size_t time_offset = 0;
        frame_data = NULL;
        follows_word = NULL;
        more_datagrams_waiting = 0;

        // fill current frame with datagrams
        ec_dlist_for_each_entry(datagram, &master->datagram_queue, queue)
        {
            if (datagram->state != EC_DATAGRAM_QUEUED ||
                datagram->netdev_idx != netdev_idx) {
                continue;
            }

            if (!frame_data) {
                // fetch pointer to transmit socket buffer
                frame_data =
                    ec_netdev_get_txbuf(master->netdev[netdev_idx]);
                cur_data = frame_data + EC_FRAME_HEADER_SIZE;
            }

            // does the current datagram fit in the frame?
            datagram_size = EC_DATAGRAM_HEADER_SIZE + datagram->data_size + EC_DATAGRAM_WC_SIZE;
            if (cur_data - frame_data + datagram_size > ETH_DATA_LEN) {
                more_datagrams_waiting = 1;
                break;
            }

            ec_dlist_add_tail(&sent_datagrams, &datagram->sent);
            datagram->index = master->datagram_index++;

            EC_LOG_DBG("Adding datagram 0x%02X\n", datagram->index);

            // set "datagram following" flag in previous datagram
            if (follows_word) {
                EC_WRITE_U16(follows_word,
                             EC_READ_U16(follows_word) | 0x8000);
            }

            // EtherCAT datagram header
            EC_WRITE_U8(cur_data, datagram->type);
            EC_WRITE_U8(cur_data + 1, datagram->index);
            ec_memcpy(cur_data + 2, datagram->address, EC_ADDR_LEN);
            EC_WRITE_U16(cur_data + 6, datagram->data_size & 0x7FF);
            EC_WRITE_U16(cur_data + 8, 0x0000); // IRQ
            follows_word = cur_data + 6;
            cur_data += EC_DATAGRAM_HEADER_SIZE;

            if (datagram == &master->dc_ref_sync_datagram && datagram->type == EC_DATAGRAM_FPWR) {
                time_offset = cur_data - frame_data;
            }
            // EtherCAT datagram data
            ec_memcpy(cur_data, datagram->data, datagram->data_size);
            cur_data += datagram->data_size;

            // EtherCAT datagram footer
            EC_WRITE_U16(cur_data, 0x0000); // reset working counter
            cur_data += EC_DATAGRAM_WC_SIZE;
        }

        if (ec_dlist_isempty(&sent_datagrams)) {
            EC_LOG_DBG("nothing to send.\n");
            break;
        }

        // EtherCAT frame header
        EC_WRITE_U16(frame_data, ((cur_data - frame_data - EC_FRAME_HEADER_SIZE) & 0x7FF) | 0x1000);

        // pad frame
        while (cur_data - frame_data < ETH_ZLEN - ETH_HLEN)
            EC_WRITE_U8(cur_data++, 0x00);

        EC_LOG_DBG("frame size: %u\n", cur_data - frame_data);

        // send frame
        jiffies_sent = ec_jiffies;
        if (time_offset) {
            if (master->dc_ref_sync_datagram.data_size == 8) {
                EC_WRITE_U64(frame_data + time_offset, jiffies_sent);
            } else {
                EC_WRITE_U32(frame_data + time_offset, jiffies_sent);
            }
        }
        if (ec_netdev_send(master->netdev[netdev_idx], cur_data - frame_data) < 0) {
            EC_LOG_ERR("ec_netdev_send() failed.\n");
        }

        // set datagram states and sending timestamps
        ec_dlist_for_each_entry_safe(datagram, next, &sent_datagrams, sent)
        {
            datagram->state = EC_DATAGRAM_SENT;
            datagram->jiffies_sent = jiffies_sent;
            ec_dlist_del_init(&datagram->sent);
        }
    } while (more_datagrams_waiting);
}

static inline bool ec_datagram_has_read_data(ec_datagram_type_t type)
{
    return type != EC_DATAGRAM_APWR && type != EC_DATAGRAM_FPWR &&
           type != EC_DATAGRAM_BWR && type != EC_DATAGRAM_LWR;
}

EC_FAST_CODE_SECTION void ec_master_receive_datagrams(ec_master_t *master,
                                                      uint8_t rx_netdev_idx,
                                                      const uint8_t *frame_data,
                                                      size_t size)
{
    size_t frame_size, data_size;
    uint8_t datagram_type, datagram_index;
    bool matched;
    const uint8_t *cur_data;
    uint64_t jiffies_received;
    ec_datagram_t *datagram;

    if (rx_netdev_idx >= CONFIG_EC_MAX_NETDEVS) {
        return;
    }

    frame_size = size >= EC_FRAME_HEADER_SIZE ? EC_READ_U16(frame_data) & 0x07FF : 0;
    if (frame_size < EC_DATAGRAM_HEADER_SIZE + EC_DATAGRAM_WC_SIZE ||
        frame_size + EC_FRAME_HEADER_SIZE > size) {
        goto corrupted;
    }

    jiffies_received = ec_jiffies;
    cur_data = frame_data + EC_FRAME_HEADER_SIZE;
    size = frame_size + EC_FRAME_HEADER_SIZE;

    /* Reject a truncated datagram chain before completing any requests. */
    size_t offset = EC_FRAME_HEADER_SIZE;
    do {
        if (size - offset < EC_DATAGRAM_HEADER_SIZE + EC_DATAGRAM_WC_SIZE) {
            goto corrupted;
        }
        uint16_t length = EC_READ_U16(frame_data + offset + 6);
        offset += EC_DATAGRAM_HEADER_SIZE + (length & 0x07ff) + EC_DATAGRAM_WC_SIZE;
        if (offset > size || ((length & 0x8000) != 0) != (offset < size)) {
            goto corrupted;
        }
    } while (offset < size);

    while (cur_data < frame_data + size) {
        const uint8_t *header = cur_data;
        const uint8_t *payload = header + EC_DATAGRAM_HEADER_SIZE;
        datagram_type = EC_READ_U8(header);
        datagram_index = EC_READ_U8(header + 1);
        data_size = EC_READ_U16(header + 6) & 0x07FF;
        uint16_t wc = EC_READ_U16(payload + data_size);
        cur_data = payload + data_size + EC_DATAGRAM_WC_SIZE;

        // search for matching datagram in the queue
        matched = false;
        ec_dlist_for_each_entry(datagram, &master->datagram_queue, queue)
        {
            if ((datagram->index == datagram_index) &&
                (datagram->state == EC_DATAGRAM_SENT) &&
                (datagram->type == datagram_type) &&
                (datagram->data_size == data_size)) {
                matched = true;
                break;
            }
        }

        // no matching datagram was found
        if (!matched || datagram->netdev_idx != rx_netdev_idx) {
            EC_LOG_DBG("No matching datagram found for index 0x%02X, type 0x%02X, size %u on %s\n",
                       datagram_index, datagram_type, data_size,
                       master->netdev[rx_netdev_idx]->name);
            master->stats.unmatched++;
            continue;
        }

        datagram->working_counter = wc;
        if (ec_datagram_has_read_data(datagram->type)) {
            ec_memcpy(datagram->data, payload, data_size);
        }

        // dequeue the received datagram
        datagram->jiffies_received = jiffies_received;
        datagram->state = EC_DATAGRAM_RECEIVED;
        ec_master_unqueue_datagram(master, datagram);
    }
    return;

corrupted:
    master->stats.corrupted++;
}

EC_FAST_CODE_SECTION void ec_master_send(ec_master_t *master)
{
    ec_datagram_t *datagram, *n;
    uint8_t netdev_idx;
    uint64_t start_time;
    uint32_t exec_ns;

    start_time = ec_timestamp_get_time_ns();

    // update netdev statistics
    for (netdev_idx = EC_NETDEV_MAIN; netdev_idx < CONFIG_EC_MAX_NETDEVS;
         netdev_idx++) {
        if (master->netdev[netdev_idx]) {
            ec_netdev_update_stats(master->netdev[netdev_idx]);
        }
    }

    // dequeue all datagrams that timed out
    ec_dlist_for_each_entry_safe(datagram, n, &master->datagram_queue, queue)
    {
        if (datagram->state != EC_DATAGRAM_SENT)
            continue;

        if ((ec_jiffies - datagram->jiffies_sent) > EC_DATAGRAM_TIMEOUT_NS) {
            datagram->state = EC_DATAGRAM_TIMED_OUT;
            ec_master_unqueue_datagram(master, datagram);
            master->stats.timeouts++;
        }
    }

    for (netdev_idx = EC_NETDEV_MAIN; netdev_idx < CONFIG_EC_MAX_NETDEVS; netdev_idx++) {
        if (!master->netdev[netdev_idx]) {
            continue;
        }

        if (!master->netdev[netdev_idx]->link_state) {
            // link is down, no datagram can be sent
            ec_dlist_for_each_entry_safe(datagram, n, &master->datagram_queue, queue)
            {
                if (datagram->netdev_idx == netdev_idx) {
                    datagram->state = EC_DATAGRAM_ERROR;
                    ec_master_unqueue_datagram(master, datagram);
                }
            }

            // clear frame statistics
            memset(&master->netdev[netdev_idx]->stats, 0, sizeof(ec_netdev_stats_t));
            continue;
        }

        // send frames
        ec_master_send_datagrams(master, netdev_idx);
    }

    exec_ns = ec_timestamp_get_time_ns() - start_time;
    if (master->perf_enable) {
        master->min_send_exec_ns = MIN(exec_ns, master->min_send_exec_ns);
        master->max_send_exec_ns = MAX(exec_ns, master->max_send_exec_ns);
        master->total_send_exec_ns += exec_ns;
        master->send_exec_count++;
    }
}

EC_FAST_CODE_SECTION void ec_master_receive(ec_master_t *master)
{
    uint64_t start_time;
    uint32_t exec_ns;

    start_time = ec_timestamp_get_time_ns();

    for (uint8_t netdev_idx = EC_NETDEV_MAIN; netdev_idx < CONFIG_EC_MAX_NETDEVS; netdev_idx++) {
        if (!master->netdev[netdev_idx] || !master->netdev[netdev_idx]->link_state) {
            continue;
        }

        ec_netdev_receive(master->netdev[netdev_idx]);
    }

    exec_ns = ec_timestamp_get_time_ns() - start_time;
    if (master->perf_enable) {
        master->min_recv_exec_ns = MIN(exec_ns, master->min_recv_exec_ns);
        master->max_recv_exec_ns = MAX(exec_ns, master->max_recv_exec_ns);
        master->total_recv_exec_ns += exec_ns;
        master->recv_exec_count++;
    }
}

static void ec_netdev_linkpoll_timer(void *argument)
{
    ec_master_t *master = (ec_master_t *)argument;
    uint8_t netdev_idx;

    for (netdev_idx = EC_NETDEV_MAIN; netdev_idx < CONFIG_EC_MAX_NETDEVS; netdev_idx++) {
        if (master->netdev[netdev_idx]) {
            ec_netdev_poll_link_state(master->netdev[netdev_idx]);
        }
    }
}

static int ec_master_enter_idle(ec_master_t *master)
{
    master->phase = EC_IDLE;
    master->nonperiod_suspend = false;

    EC_LOG_INFO("Master %u entering idle phase.\n", master->index);
    ec_osal_thread_resume(master->nonperiod_thread);

    return 0;
}

static void ec_master_exit_idle(ec_master_t *master)
{
    EC_LOG_INFO("Master %u exiting idle phase.\n", master->index);
    master->nonperiod_suspend = false;
    ec_osal_thread_suspend(master->nonperiod_thread);
}

static void ec_master_nonperiod_thread(void *argument)
{
    ec_master_t *master = (ec_master_t *)argument;
    uintptr_t flags;
    uint64_t poll_start;
    bool queue_pending;

    while (!ec_osal_thread_should_stop()) {
        ec_osal_sem_take(master->nonperiod_sem, EC_OSAL_WAITING_FOREVER);
        poll_start = ec_jiffies;

        do {
            flags = ec_osal_enter_critical_section();
            ec_master_receive(master);
            ec_master_send(master);
            queue_pending = !ec_dlist_isempty(&master->datagram_queue);
            ec_osal_leave_critical_section(flags);

            if (queue_pending && (ec_jiffies - poll_start >= EC_NONPERIOD_POLL_BUDGET_NS)) {
                // Block briefly so link polling and lower-priority threads can run.
                ec_osal_msleep(1);
                poll_start = ec_jiffies;
            }
        } while (queue_pending);

        if (master->nonperiod_suspend) {
            ec_master_exit_idle(master);
        }
    }
}

static void ec_master_scan_thread(void *argument)
{
    ec_master_t *master = (ec_master_t *)argument;

    while (!ec_osal_thread_should_stop()) {
        ec_slaves_scanning(master);
        ec_osal_msleep(CONFIG_EC_SCAN_INTERVAL_MS);
    }
}

int ec_master_init(ec_master_t *master, uint8_t master_index)
{
    uint8_t netdev_idx;

    memset(master, 0, sizeof(ec_master_t));
    master->index = master_index;
    master->datagram_index = 1; // start with index 1

    ec_dlist_init(&master->datagram_queue);

    ec_timestamp_init();

    for (netdev_idx = EC_NETDEV_MAIN; netdev_idx < CONFIG_EC_MAX_NETDEVS; netdev_idx++) {
        master->netdev[netdev_idx] = ec_netdev_init(netdev_idx);
        if (!master->netdev[netdev_idx]) {
            return -1;
        }
        master->netdev[netdev_idx]->master = master;
    }

    ec_datagram_init(&master->main_datagram, EC_MAX_DATA_SIZE);
    ec_datagram_init(&master->dc_ref_sync_datagram, 8);
    ec_datagram_init(&master->dc_all_sync_datagram, 8);

    if (!master->main_datagram.data || !master->dc_ref_sync_datagram.data || !master->dc_all_sync_datagram.data) {
        return -EC_ERR_NOMEM;
    }
    master->scan_lock = ec_osal_mutex_create();
    if (!master->scan_lock) {
        return -1;
    }

    master->nonperiod_sem = ec_osal_sem_create(CONFIG_EC_NONPERIOD_WAITERS, 0);
    if (!master->nonperiod_sem) {
        return -1;
    }

    master->nonperiod_thread = ec_osal_thread_create("ec_nonperiod", CONFIG_EC_NONPERIOD_STACKSIZE, CONFIG_EC_NONPERIOD_PRIO, ec_master_nonperiod_thread, master);
    if (!master->nonperiod_thread) {
        return -1;
    }

    ec_master_enter_idle(master);

    master->scan_thread = ec_osal_thread_create("ec_scan", CONFIG_EC_SCAN_STACKSIZE, CONFIG_EC_SCAN_PRIO, ec_master_scan_thread, master);
    if (!master->scan_thread) {
        return -1;
    }

    master->linkdetect_timer = ec_osal_timer_create("ec_linkdetect", EC_LINK_POLL_INTERVAL_MS, ec_netdev_linkpoll_timer, master, true);
    if (!master->linkdetect_timer) {
        return -1;
    }

    ec_osal_timer_start(master->linkdetect_timer);

    return 0;
}

int ec_master_start(ec_master_t *master, ec_master_config_t *config)
{
    ec_slave_t *slave;
    uint32_t bitlen;
    uint8_t sm_idx;
    volatile uint32_t timeout = 0;
    int ret = 0;

    ec_osal_mutex_take(master->scan_lock);
    if (master->started) {
        goto out;
    }

    EC_ASSERT_MSG(config->cycle_time >= (125 * 1000), "Cycle time %u ns is too small. Minimum is 125000 ns.\n", config->cycle_time);
    EC_ASSERT_MSG((int64_t)config->shift_time >= -(int64_t)config->cycle_time &&
                      (int64_t)config->shift_time <= config->cycle_time,
                  "Shift time %d ns is outside +/- cycle time %u ns.\n", config->shift_time, config->cycle_time);

    if (!ec_master_link_up(master)) {
        ret = -EC_ERR_INVAL;
        goto out;
    }

    if (master->rescan_request || !master->scan_done || !master->slave_count) {
        ret = -EC_ERR_INVAL;
        goto out;
    }
    for (uint32_t i = 0; i < master->slave_count; i++) {
        if (!master->slaves[i].online || !master->slaves[i].config) {
            ret = -EC_ERR_INVAL;
            goto out;
        }
    }
    master->cycle_time = config->cycle_time;
    master->shift_time = config->shift_time;
    master->dc_sync_with_dc_ref_enable = config->dc_sync_with_dc_ref_enable;

    master->actual_working_counter = 0;
    master->expected_working_counter = 0;
    master->actual_pdo_size = 0;
    master->phase = EC_OPERATION;
    master->nonperiod_suspend = true;
    master->interval = 0;
    master->dc_sync_integral = 0;
    master->dc_start_time = 0;
    master->dc_sync0_start_time = 0;
    master->dc_sync0_valid = false;

    // wait for non-periodic thread to suspend
    ec_osal_sem_give(master->nonperiod_sem);
    while (master->nonperiod_suspend) {
        ec_osal_msleep(10);
        if (++timeout > 300) {
            EC_LOG_ERR("Timeout waiting for non-periodic thread to suspend\n");
            master->phase = EC_IDLE;
            master->nonperiod_suspend = false;
            ret = -EC_ERR_TIMEOUT;
            goto out;
        }
    }

    for (uint32_t slave_idx = 0; slave_idx < master->slave_count; slave_idx++) {
        slave = &master->slaves[slave_idx];

        EC_ASSERT_MSG(slave->config != NULL, "Slave %u has no configuration\n", slave_idx);

        slave->logical_start_address = master->actual_pdo_size;
        slave->odata_size = 0;
        slave->idata_size = 0;
        for (uint8_t i = 0; i < slave->config->sync_count; i++) {
            bitlen = 0;

            sm_idx = slave->config->sync[i].index;
            EC_ASSERT_MSG(sm_idx < slave->sm_count, "Slave %u: Invalid sync manager index %u\n",
                          slave_idx, sm_idx);

            slave->sm_info[sm_idx].pdo_assign.count = slave->config->sync[i].n_pdos;

            EC_ASSERT_MSG(slave->sm_info[sm_idx].pdo_assign.count <= CONFIG_EC_PER_SM_MAX_PDOS,
                          "Slave %u: Too many PDOs %u for SM %u\n",
                          slave_idx, slave->sm_info[sm_idx].pdo_assign.count, sm_idx);

            for (uint32_t j = 0; j < slave->config->sync[i].n_pdos; j++) {
                slave->sm_info[sm_idx].pdo_assign.entry[j] = slave->config->sync[i].pdos[j].index;

                slave->sm_info[sm_idx].pdo_mapping[j].count = slave->config->sync[i].pdos[j].n_entries;

                EC_ASSERT_MSG(slave->sm_info[sm_idx].pdo_mapping[j].count <= CONFIG_EC_PER_PDO_MAX_PDO_ENTRIES,
                              "Slave %u: Too many entries %u for PDO 0x%04X\n",
                              slave_idx, slave->sm_info[sm_idx].pdo_mapping[j].count,
                              slave->config->sync[i].pdos[j].index);

                for (uint32_t k = 0; k < slave->config->sync[i].pdos[j].n_entries; k++) {
                    uint32_t entry = (slave->config->sync[i].pdos[j].entries[k].index << 16) |
                                     (slave->config->sync[i].pdos[j].entries[k].subindex & 0xFF) << 8 |
                                     (slave->config->sync[i].pdos[j].entries[k].bit_length & 0xFF);
                    slave->sm_info[sm_idx].pdo_mapping[j].entry[k] = entry;

                    bitlen += slave->config->sync[i].pdos[j].entries[k].bit_length;
                }
            }

            // update SM
            slave->sm_info[sm_idx].length = (bitlen + 7) / 8;
            slave->sm_info[sm_idx].enable = true;

            // update FMMU
            slave->sm_info[sm_idx].fmmu.data_size = (bitlen + 7) / 8;
            slave->sm_info[sm_idx].fmmu.logical_start_address = master->actual_pdo_size;
            slave->sm_info[sm_idx].fmmu.dir = slave->config->sync[i].dir;
            slave->sm_info[sm_idx].fmmu_enable = true;
            master->actual_pdo_size += (bitlen + 7) / 8;

            if (slave->config->sync[i].dir == EC_DIR_INPUT) {
                slave->idata_size += (bitlen + 7) / 8;
            }
            if (slave->config->sync[i].dir == EC_DIR_OUTPUT) {
                slave->odata_size += (bitlen + 7) / 8;
            }
        }
#ifdef CONFIG_EC_PDO_MULTI_DOMAIN
        ec_datagram_init_static(&slave->pdo_datagram,
                                &master->pdo_buffer[EC_NETDEV_MAIN][slave->logical_start_address],
                                slave->odata_size + slave->idata_size);
        ec_datagram_lrw(&slave->pdo_datagram, slave->logical_start_address, slave->odata_size + slave->idata_size);
        ec_datagram_zero(&slave->pdo_datagram);
#endif
        slave->expected_working_counter = (slave->odata_size ? 2 : 0) + (slave->idata_size ? 1 : 0);
        master->expected_working_counter += slave->expected_working_counter;

        EC_SLAVE_LOG_INFO("Slave %u: Logical address 0x%08x, obyte %u, ibyte %u, expected working counter %u\n",
                          slave->index,
                          slave->logical_start_address, slave->odata_size, slave->idata_size,
                          slave->expected_working_counter);
    }
#ifndef CONFIG_EC_PDO_MULTI_DOMAIN
    ec_datagram_init_static(&master->pdo_datagram,
                            &master->pdo_buffer[EC_NETDEV_MAIN][0],
                            master->actual_pdo_size);
    ec_datagram_lrw(&master->pdo_datagram, 0, master->actual_pdo_size);
    ec_datagram_zero(&master->pdo_datagram);
#endif
    ec_htimer_start(master->cycle_time / 1000, ec_master_period_process, master);

    for (uint32_t i = 0; i < master->slave_count; i++) {
        master->slaves[i].requested_state = EC_SLAVE_STATE_OP;
        master->slaves[i].alstatus_code = 0;
        master->slaves[i].force_update = true;
    }
    master->started = true;

out:
    ec_osal_mutex_give(master->scan_lock);
    return ret;
}

int ec_master_stop(ec_master_t *master)
{
    volatile uint32_t timeout = 0;
    bool need_lock = !master->rescan_request;

    if (need_lock) {
        ec_osal_mutex_take(master->scan_lock);
    }

    if (!master->started) {
        goto out;
    }

    master->started = false;

    for (uint32_t i = 0; i < master->slave_count; i++) {
        master->slaves[i].requested_state = EC_SLAVE_STATE_PREOP;
        master->slaves[i].alstatus_code = 0;
        master->slaves[i].force_update = true;
    }

    if (!master->rescan_request) {
        while (1) {
            bool pending = false;
            for (uint32_t i = 0; i < master->slave_count; i++) {
                ec_slave_t *slave = &master->slaves[i];
                if (slave->online && ec_master_link_up(master) &&
                    slave->current_state != EC_SLAVE_STATE_PREOP) {
                    pending = true;
                    break;
                }
            }
            if (!pending || master->rescan_request) {
                break;
            }
            ec_osal_msleep(10);
            if (++timeout > 300) {
                EC_LOG_ERR("Timeout waiting for slaves to reach PRE-OP state\n");
                break;
            }
        }
    }

    ec_htimer_stop();
    ec_datagram_unqueue(&master->dc_ref_sync_datagram);
    ec_datagram_unqueue(&master->dc_all_sync_datagram);
    master->dc_sync0_valid = false;
#ifndef CONFIG_EC_PDO_MULTI_DOMAIN
    ec_datagram_clear(&master->pdo_datagram);
#else
    for (uint32_t i = 0; i < master->slave_count; i++) {
        ec_datagram_clear(&master->slaves[i].pdo_datagram);
    }
#endif

    ec_master_enter_idle(master);

out:
    if (need_lock) {
        ec_osal_mutex_give(master->scan_lock);
    }
    return 0;
}

int ec_master_queue_ext_datagram(ec_master_t *master, ec_datagram_t *datagram, bool wakep_poll, bool waiter)
{
    uintptr_t flags;
    int ret;

    flags = ec_osal_enter_critical_section();
    datagram->waiter = waiter;
    ec_master_queue_datagram(master, datagram);

    if (wakep_poll && master->nonperiod_sem) {
        ec_osal_sem_give(master->nonperiod_sem);
    }
    ec_osal_leave_critical_section(flags);

    if (waiter) {
        ret = ec_osal_sem_take(datagram->wait, EC_OSAL_WAITING_FOREVER);
        if (ret < 0) {
            return ret;
        }

        if (datagram->state == EC_DATAGRAM_RECEIVED) {
            if (datagram->working_counter == 0) {
                return -EC_ERR_WC;
            }
            return 0;
        } else if (datagram->state == EC_DATAGRAM_TIMED_OUT) {
            return -EC_ERR_TIMEOUT;
        } else if (datagram->state == EC_DATAGRAM_ERROR) {
            return -EC_ERR_IO;
        } else {
            return -EC_ERR_UNKNOWN;
        }
    }

    return 0;
}

EC_FAST_CODE_SECTION void ec_master_dc_sync_with_pi(ec_master_t *master, uint64_t dc_ref_time, int32_t *offsettime)
{
    int64_t delta;

    delta = (int64_t)(dc_ref_time % master->cycle_time) -
            (int64_t)(master->dc_sync0_start_time % master->cycle_time) + master->shift_time;

    delta %= master->cycle_time;
    if (delta > (int64_t)(master->cycle_time / 2)) {
        delta -= master->cycle_time;
    } else if (delta < -(int64_t)(master->cycle_time / 2)) {
        delta += master->cycle_time;
    }
    if (delta > 0) {
        master->dc_sync_integral++;
    }
    if (delta < 0) {
        master->dc_sync_integral--;
    }
    *offsettime = -(delta / 100) - (master->dc_sync_integral / 20); // Kp = 0.01f, Ki = 0.05f
}

static inline void ec_master_process_slave_pdo(ec_master_t *master, ec_slave_t *slave)
{
    if (!slave->online || slave->force_update || slave->current_state != EC_SLAVE_STATE_OP || !slave->config) {
        return;
    }

    uint8_t *output = master->pdo_buffer[EC_NETDEV_MAIN] + slave->logical_start_address;
    uint8_t *input = output + slave->odata_size;
    if (slave->config->pdo_callback) {
        slave->config->pdo_callback(slave, output, input);
    }
}

EC_FAST_CODE_SECTION void ec_master_period_process(void *arg)
{
    ec_master_t *master = (ec_master_t *)arg;
    uint64_t start_time;
    uint32_t period_ns;
    int32_t offsettime = 0;

    if (master->phase != EC_OPERATION) {
        return;
    }

    start_time = ec_timestamp_get_time_ns();

    if (master->dc_start_time == 0) {
        master->dc_start_time = start_time;
    }

    ec_master_receive(master);

    uint32_t period = master->cycle_time;
    if (master->dc_ref_clock &&
        master->dc_sync_with_dc_ref_enable &&
        master->dc_sync0_valid &&
        master->dc_all_sync_datagram.state == EC_DATAGRAM_RECEIVED &&
        master->dc_all_sync_datagram.working_counter > 0) {
        uint64_t dc_ref_systime = EC_READ_U64(master->dc_all_sync_datagram.data) - master->dc_ref_clock->transmission_delay;

        ec_master_dc_sync_with_pi(master, dc_ref_systime, &offsettime);

        int64_t timer_period_ns = (int64_t)master->cycle_time + offsettime;
        if (timer_period_ns < 1) {
            timer_period_ns = 1;
        } else if (timer_period_ns > UINT32_MAX) {
            timer_period_ns = UINT32_MAX;
        }
        period = (uint32_t)timer_period_ns;
    }
    ec_htimer_update(period);

    master->actual_working_counter = 0;
#ifndef CONFIG_EC_PDO_MULTI_DOMAIN
    if (master->pdo_datagram.state == EC_DATAGRAM_RECEIVED &&
        master->pdo_datagram.working_counter > 0) {
        for (uint32_t i = 0; i < master->slave_count; i++) {
            ec_master_process_slave_pdo(master, &master->slaves[i]);
        }
        master->actual_working_counter = master->pdo_datagram.working_counter;
    }
#else
    for (uint32_t i = 0; i < master->slave_count; i++) {
        ec_slave_t *slave = &master->slaves[i];

        slave->actual_working_counter = 0;
        if (slave->pdo_datagram.state == EC_DATAGRAM_RECEIVED) {
            if (slave->pdo_datagram.working_counter == slave->expected_working_counter) {
                ec_master_process_slave_pdo(master, slave);
            }
            master->actual_working_counter += slave->pdo_datagram.working_counter;
            slave->actual_working_counter = slave->pdo_datagram.working_counter;
        }
    }
#endif

    if (master->dc_ref_clock && master->dc_ref_clock->online) {
        if (!master->dc_sync_with_dc_ref_enable) {
            ec_master_queue_datagram(master, &master->dc_ref_sync_datagram);
        }
        ec_datagram_zero(&master->dc_all_sync_datagram);
        ec_master_queue_datagram(master, &master->dc_all_sync_datagram);
    }

#ifndef CONFIG_EC_PDO_MULTI_DOMAIN
    ec_master_queue_datagram(master, &master->pdo_datagram);
#else
    for (uint32_t i = 0; i < master->slave_count; i++) {
        ec_master_queue_datagram(master, &master->slaves[i].pdo_datagram);
    }
#endif
    ec_master_send(master);

    period_ns = start_time - master->last_start_time;
    master->last_start_time = start_time;

    // The first callback after start has no previous period to measure.
    if (master->perf_enable && master->interval != 0) {
        master->min_period_ns = MIN(period_ns, master->min_period_ns);
        master->max_period_ns = MAX(period_ns, master->max_period_ns);
        master->total_period_ns += period_ns;
        master->period_count++;

        master->min_offset_ns = MIN(offsettime, master->min_offset_ns);
        master->max_offset_ns = MAX(offsettime, master->max_offset_ns);
    }

    master->interval++;
}
