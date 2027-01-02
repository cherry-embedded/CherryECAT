/*
 * Copyright (c) 2026, sakumisu
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <windows.h>
#include <process.h>
#include <stdatomic.h>
#include "ec_master.h"

static uint32_t period_ns;

#ifndef EC_TIMER_BENCH
#include <winsock2.h>
#include <ws2tcpip.h>
#include <objbase.h>
#include <iphlpapi.h>
#include <netioapi.h>
#include <pcap.h>
#include "netdev_windows.h"

static ec_netdev_t device;
static NET_LUID adapter;
static pcap_t *capture;
static uint8_t tx[ETH_FRAME_LEN];

/* Keep a single Npcap handle for NOCAPTURE_LOCAL. The PDO thread never
 * waits for the TX worker to release it. */
static SRWLOCK pcap_lock = SRWLOCK_INIT;

#ifdef CONFIG_EC_WINDOWS_ASYNC_TX
#define TX_SLOTS (CONFIG_EC_MAX_ENET_TXBUF_COUNT + 1U)

struct tx_frame {
    uint8_t data[ETH_FRAME_LEN];
    uint32_t size;
    uint64_t queued_ns;
    uint64_t deadline_ns;
};

static struct tx_frame tx_ring[TX_SLOTS];
static atomic_uint tx_head, tx_tail;
static atomic_bool tx_quit, tx_link_down;
static HANDLE tx_ready, tx_worker;
static uint64_t cycle_start_ns;
static struct {
    atomic_ullong sent, errors, full, expired, rx_busy, missed;
    atomic_ullong max_queue_ns, max_send_ns, total_send_ns;
} tx_stats;

void ec_windows_tx_stats(void)
{
    uint64_t sent = tx_stats.sent;
    uint64_t errors = tx_stats.errors;
    uint64_t calls = sent + errors;
    printf("TX sent %llu, errors %llu, full %llu, expired %llu, RX busy %llu, missed cycles %llu\n",
           sent, errors, atomic_load(&tx_stats.full), atomic_load(&tx_stats.expired),
           atomic_load(&tx_stats.rx_busy), atomic_load(&tx_stats.missed));
    printf("Queue max %llu ns, pcap_sendpacket max %llu ns, avg %llu ns\n",
           atomic_load(&tx_stats.max_queue_ns), atomic_load(&tx_stats.max_send_ns),
           calls ? tx_stats.total_send_ns / calls : 0ULL);
}

// One producer (PDO) and one consumer (TX). Release the slot only after
// pcap_sendpacket returns, even if several cycle deadlines have passed.
static unsigned __stdcall tx_thread(void *unused)
{
    (void)unused;
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);
    unsigned tail = 0;
    while (!atomic_load(&tx_quit)) {
        if (tail == atomic_load_explicit(&tx_head, memory_order_acquire)) {
            WaitForSingleObject(tx_ready, INFINITE);
            continue;
        }

        struct tx_frame *frame = &tx_ring[tail];
        AcquireSRWLockExclusive(&pcap_lock);
        uint64_t start = ec_jiffies;
        uint64_t delay = start - frame->queued_ns;
        if (delay > tx_stats.max_queue_ns)
            tx_stats.max_queue_ns = delay;
        if (atomic_load(&tx_quit) || atomic_load(&tx_link_down) || start >= frame->deadline_ns) {
            ReleaseSRWLockExclusive(&pcap_lock);
            tx_stats.expired++;
        } else {
            int ret = pcap_sendpacket(capture, frame->data, frame->size);
            uint64_t elapsed = ec_jiffies - start;
            ReleaseSRWLockExclusive(&pcap_lock);
            if (elapsed > tx_stats.max_send_ns)
                tx_stats.max_send_ns = elapsed;
            tx_stats.total_send_ns += elapsed;
            if (ret)
                tx_stats.errors++;
            else
                tx_stats.sent++;
        }
        tail = (tail + 1) % TX_SLOTS;
        atomic_store_explicit(&tx_tail, tail, memory_order_release);
    }
    // Stop discards queued frames. An in-flight send must finish before close.
    tx_stats.expired += (atomic_load(&tx_head) + TX_SLOTS - tail) % TX_SLOTS;
    return 0;
}

static void start_tx(void)
{
    tx_head = tx_tail = 0;
    tx_quit = false;
    tx_link_down = !device.link_state;
    tx_stats.sent = tx_stats.errors = tx_stats.full = tx_stats.expired = 0;
    tx_stats.rx_busy = tx_stats.missed = 0;
    tx_stats.max_queue_ns = tx_stats.max_send_ns = tx_stats.total_send_ns = 0;
    tx_ready = CreateEvent(NULL, FALSE, FALSE, NULL);
    if (tx_ready)
        tx_worker = (HANDLE)_beginthreadex(NULL, 0, tx_thread, NULL, 0, NULL);
    if (!tx_worker) {
        if (tx_ready)
            CloseHandle(tx_ready);
        fprintf(stderr, "Cannot start TX worker, using synchronous TX\n");
    }
}

static void stop_tx(void)
{
    if (!tx_worker)
        return;
    tx_quit = true;
    SetEvent(tx_ready);
    WaitForSingleObject(tx_worker, INFINITE);
    CloseHandle(tx_worker);
    CloseHandle(tx_ready);
    tx_worker = NULL;
}

static int enqueue_tx(uint32_t size)
{
    unsigned head = atomic_load_explicit(&tx_head, memory_order_relaxed);
    unsigned next = (head + 1) % TX_SLOTS;
    if (next == atomic_load_explicit(&tx_tail, memory_order_acquire)) {
        tx_stats.full++;
        return -1;
    }
    struct tx_frame *frame = &tx_ring[head];
    memcpy(frame->data, tx, size);
    frame->size = size;
    frame->queued_ns = ec_jiffies;
    frame->deadline_ns = cycle_start_ns + period_ns;
    atomic_store_explicit(&tx_head, next, memory_order_release);
    SetEvent(tx_ready);
    return 0;
}
#endif

static bool is_ethernet(const MIB_IF_ROW2 *row)
{
    return row->Type == IF_TYPE_ETHERNET_CSMACD && row->PhysicalAddressLength == ETH_ALEN &&
           !row->InterfaceAndOperStatusFlags.FilterInterface &&
           row->InterfaceAndOperStatusFlags.HardwareInterface;
}

int ec_windows_list_adapters(void)
{
    MIB_IF_TABLE2 *table;
    DWORD err = GetIfTable2(&table);
    if (err != NO_ERROR) {
        fprintf(stderr, "GetIfTable2 failed (%lu)\n", err);
        return -1;
    }
    puts("Index  Link  MAC                Adapter");
    for (ULONG i = 0; i < table->NumEntries; i++) {
        MIB_IF_ROW2 *row = &table->Table[i];
        if (!is_ethernet(row))
            continue;
        const BYTE *mac = row->PhysicalAddress;
        printf("%5lu  %-4s  %02X:%02X:%02X:%02X:%02X:%02X  %ls (%ls)\n",
               row->InterfaceIndex, row->OperStatus == IfOperStatusUp ? "UP" : "DOWN",
               mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], row->Alias, row->Description);
    }
    FreeMibTable(table);
    return 0;
}

int ec_windows_open_adapter(uint32_t index)
{
    MIB_IF_ROW2 row = { 0 };
    row.InterfaceIndex = index;
    if (GetIfEntry2(&row) != NO_ERROR || !is_ethernet(&row)) {
        fprintf(stderr, "Invalid Ethernet interface %u. Use --list.\n", index);
        return -1;
    }

    WCHAR guid[39];
    char name[64], error[PCAP_ERRBUF_SIZE] = { 0 };
    if (!StringFromGUID2(&row.InterfaceGuid, guid, 39))
        return -1;
    snprintf(name, sizeof(name), "\\Device\\NPF_%ls", guid);
    int flags = PCAP_OPENFLAG_PROMISCUOUS | PCAP_OPENFLAG_MAX_RESPONSIVENESS |
                PCAP_OPENFLAG_NOCAPTURE_LOCAL;
    pcap_t *handle = pcap_open(name, 65536, flags, -1, NULL, error);
    if (!handle) {
        fprintf(stderr, "Cannot open %s: %s\n", name, error);
        return -1;
    }
    struct bpf_program filter;
    if (pcap_datalink(handle) != DLT_EN10MB ||
        pcap_compile(handle, &filter, "ether proto 0x88a4", 1, PCAP_NETMASK_UNKNOWN) < 0)
        goto fail;
    int ret = pcap_setfilter(handle, &filter);
    pcap_freecode(&filter);
    if (ret < 0 || pcap_setnonblock(handle, 1, error) < 0)
        goto fail;

    adapter = row.InterfaceLuid;
    memcpy(device.mac_addr, row.PhysicalAddress, ETH_ALEN);
    memset(tx, 0xff, ETH_ALEN);
    memcpy(tx + ETH_ALEN, device.mac_addr, ETH_ALEN);
    tx[12] = 0x88;
    tx[13] = 0xa4;
    capture = handle;
    printf("Using interface %u (%ls)\n", index, row.Alias);
    return 0;

fail:
    fprintf(stderr, "Cannot configure %s: %s %s\n", name, pcap_geterr(handle), error);
    pcap_close(handle);
    return -1;
}

void ec_windows_close_adapter(void)
{
    size_t flags = ec_osal_enter_critical_section();
#ifdef CONFIG_EC_WINDOWS_ASYNC_TX
    stop_tx();
#endif
    pcap_t *handle = capture;
    capture = NULL;
    device.link_state = false;
    ec_osal_leave_critical_section(flags);
    if (handle)
        pcap_close(handle);
}

ec_netdev_t *ec_netdev_low_level_init(uint8_t index)
{
    return index == 0 && capture ? &device : NULL;
}

void ec_netdev_low_level_poll_link_state(ec_netdev_t *netdev)
{
    MIB_IF_ROW2 row = { 0 };
    row.InterfaceLuid = adapter;
    bool up = GetIfEntry2(&row) == NO_ERROR && row.OperStatus == IfOperStatusUp;
    size_t flags = ec_osal_enter_critical_section();
    netdev->link_state = capture && up;
#ifdef CONFIG_EC_WINDOWS_ASYNC_TX
    tx_link_down = !netdev->link_state;
#endif
    ec_osal_leave_critical_section(flags);
}

uint8_t *ec_netdev_low_level_get_txbuf(ec_netdev_t *netdev)
{
    (void)netdev;
    return tx;
}

int ec_netdev_low_level_output(ec_netdev_t *netdev, uint32_t size)
{
    (void)netdev;
    if (!capture || size > sizeof(tx))
        return -1;
#ifdef CONFIG_EC_WINDOWS_ASYNC_TX
    if (tx_worker)
        return enqueue_tx(size);
#endif
    return pcap_sendpacket(capture, tx, size);
}

int ec_netdev_low_level_get_rxbuf(ec_netdev_t *netdev, uint8_t **buffer, uint32_t *size)
{
    (void)netdev;
    struct pcap_pkthdr *header;
    const u_char *data;
    if (!capture)
        return -1;
    if (!TryAcquireSRWLockExclusive(&pcap_lock)) {
#ifdef CONFIG_EC_WINDOWS_ASYNC_TX
        tx_stats.rx_busy++;
#endif
        return -1;
    }
    int ret = pcap_next_ex(capture, &header, &data);
    if (ret != 1 || header->caplen != header->len) {
        if (ret < 0) {
#ifdef CONFIG_EC_WINDOWS_ASYNC_TX
            tx_quit = true;
#endif
            EC_LOG_ERR("Npcap receive failed: %s\n", pcap_geterr(capture));
        }
        ReleaseSRWLockExclusive(&pcap_lock);
        if (ret < 0)
            ec_windows_close_adapter();
        return -1;
    }
    *buffer = (uint8_t *)data;
    *size = header->caplen;
    return 0;
}

void ec_netdev_low_level_release_rxbuf(ec_netdev_t *netdev)
{
    (void)netdev;
    ReleaseSRWLockExclusive(&pcap_lock);
}
#endif /* EC_TIMER_BENCH */

/* High-resolution timestamp and PDO cycle timer. */
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif

static uint64_t frequency, ns_per_tick;
static atomic_bool stopping;
static HANDLE worker, stop_event;
static ec_htimer_cb callback;
static void *callback_arg;

void ec_timestamp_init(void)
{
    LARGE_INTEGER freq;
    QueryPerformanceFrequency(&freq);
    frequency = freq.QuadPart;
    ns_per_tick = 1000000000ULL % frequency == 0 ? 1000000000ULL / frequency : 0;
}

uint64_t ec_timestamp_get_time_ns(void)
{
    LARGE_INTEGER counter;
    QueryPerformanceCounter(&counter);
    uint64_t ticks = counter.QuadPart;
    if (ns_per_tick)
        return ticks * ns_per_tick;
    return ticks / frequency * 1000000000ULL + ticks % frequency * 1000000000ULL / frequency;
}

static unsigned timer_option(const char *name, unsigned fallback, unsigned limit)
{
    const char *value = getenv(name);
    if (!value)
        return fallback;
    char *end;
    unsigned long n = strtoul(value, &end, 10);
    if (*value >= '0' && *value <= '9' && !*end && n <= limit)
        return n;
    fprintf(stderr, "Invalid %s, using %u\n", name, fallback);
    return fallback;
}

static uint64_t configure_worker(void)
{
    DWORD_PTR allowed, system;
    HANDLE thread = GetCurrentThread();
    // Leave room for scan, shell and shutdown on single-CPU systems.
    if (!GetProcessAffinityMask(GetCurrentProcess(), &allowed, &system) || !(allowed & (allowed - 1)))
        return 50000;

    unsigned last = 63U - __builtin_clzll(allowed);
    unsigned cpu = timer_option("CHERRYECAT_CPU", last, 63);
    DWORD_PTR mask = (DWORD_PTR)1 << cpu;
    if (!(allowed & mask) || !SetThreadAffinityMask(thread, mask))
        fprintf(stderr, "Cannot pin PDO thread to CPU %u\n", cpu);
#ifdef CONFIG_EC_WINDOWS_ASYNC_TX
    if (tx_worker && !SetThreadAffinityMask(tx_worker, allowed & ~mask))
        fprintf(stderr, "Cannot set TX thread affinity\n");
#endif
    if (!SetThreadPriority(thread, THREAD_PRIORITY_TIME_CRITICAL))
        fprintf(stderr, "Cannot raise PDO thread priority\n");
    return timer_option("CHERRYECAT_SPIN_US", 5000, 10000) * 1000ULL;
}

static unsigned __stdcall cycle_thread(void *unused)
{
    (void)unused;
#ifdef CONFIG_EC_WINDOWS_ASYNC_TX
    size_t init_flags = ec_osal_enter_critical_section();
    if (capture)
        start_tx();
    uint64_t spin_ns = configure_worker();
    ec_osal_leave_critical_section(init_flags);
#else
    uint64_t spin_ns = configure_worker();
#endif
    HANDLE timer = CreateWaitableTimerEx(NULL, NULL, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    if (!timer)
        timer = CreateWaitableTimer(NULL, FALSE, NULL);
    HANDLE events[] = { stop_event, timer };
    uint64_t deadline = ec_jiffies + period_ns;
    for (;;) {
        uint64_t now = ec_jiffies;
        // Avoid scheduler wakeups entirely for short cycles.
        if (timer && deadline > now + spin_ns) {
            LARGE_INTEGER due;
            due.QuadPart = -(LONGLONG)((deadline - now - spin_ns) / 100 + 1);
            if (SetWaitableTimer(timer, &due, 0, NULL, NULL, FALSE) &&
                WaitForMultipleObjects(2, events, FALSE, INFINITE) == WAIT_OBJECT_0)
                break;
        }
        while (!atomic_load_explicit(&stopping, memory_order_relaxed) && ec_jiffies < deadline)
            YieldProcessor();
        if (atomic_load_explicit(&stopping, memory_order_relaxed))
            break;

        // Serialize the simulated interrupt against the stack's critical sections.
        size_t flags = ec_osal_enter_critical_section();
#ifdef CONFIG_EC_WINDOWS_ASYNC_TX
        cycle_start_ns = deadline;
#endif
        callback(callback_arg);
        ec_osal_leave_critical_section(flags);

        // Apply DC correction and skip missed slots instead of sending bursts.
        deadline += period_ns;
        now = ec_jiffies;
        if (now >= deadline) {
            uint64_t missed = (now - deadline) / period_ns + 1;
            deadline += missed * period_ns;
#ifdef CONFIG_EC_WINDOWS_ASYNC_TX
            tx_stats.missed += missed;
#endif
        }
    }
#ifdef CONFIG_EC_WINDOWS_ASYNC_TX
    size_t exit_flags = ec_osal_enter_critical_section();
    stop_tx();
    ec_osal_leave_critical_section(exit_flags);
#endif
    if (timer)
        CloseHandle(timer);
    return 0;
}

void ec_htimer_start(uint32_t us, ec_htimer_cb cb, void *arg)
{
    callback = cb;
    callback_arg = arg;
    period_ns = us * 1000U;
    atomic_store(&stopping, false);
    stop_event = CreateEvent(NULL, TRUE, FALSE, NULL);
    if (stop_event)
        worker = (HANDLE)_beginthreadex(NULL, 0, cycle_thread, NULL, 0, NULL);
    if (!worker) {
        // The port API cannot return an error. Never enter OP without a timer.
        fprintf(stderr, "Cannot create PDO thread\n");
        exit(EXIT_FAILURE);
    }
}

void ec_htimer_stop(void)
{
    if (!worker)
        return;
    atomic_store(&stopping, true);
    SetEvent(stop_event);
    WaitForSingleObject(worker, INFINITE);
    CloseHandle(worker);
    CloseHandle(stop_event);
    worker = NULL;
}

void ec_htimer_update(uint32_t ns)
{
    // Called from ec_master_period_process on the cycle thread.
    period_ns = ns ? ns : 1;
}
