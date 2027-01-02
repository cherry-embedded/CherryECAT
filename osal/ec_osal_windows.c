/*
 * Copyright (c) 2026, sakumisu
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <windows.h>
#include <process.h>
#include "ec_master.h"

struct win_thread {
    HANDLE handle;
    HANDLE resume;
    ec_thread_entry_t entry;
    void *arg;
};

static unsigned __stdcall thread_main(void *arg)
{
    struct win_thread *thread = arg;
    thread->entry(thread->arg);
    return 0;
}

ec_osal_thread_t ec_osal_thread_create(const char *name, uint32_t stack_size, uint32_t prio,
                                      ec_thread_entry_t entry, void *args)
{
    (void)name;
    (void)stack_size; // Use the executable's default Windows stack.
    struct win_thread *thread = calloc(1, sizeof(*thread));
    if (!thread)
        return NULL;
    thread->entry = entry;
    thread->arg = args;
    thread->resume = CreateEvent(NULL, TRUE, FALSE, NULL);
    if (thread->resume) {
        thread->handle = (HANDLE)_beginthreadex(NULL, 0, thread_main, thread, 0, NULL);
        if (thread->handle) {
            if (prio <= CONFIG_EC_NONPERIOD_PRIO)
                SetThreadPriority(thread->handle, THREAD_PRIORITY_ABOVE_NORMAL);
            return thread;
        }
        CloseHandle(thread->resume);
    }
    free(thread);
    return NULL;
}

void ec_osal_thread_delete(ec_osal_thread_t handle)
{
    struct win_thread *thread = handle;
    bool self = GetThreadId(thread->handle) == GetCurrentThreadId();
    if (!self)
        WaitForSingleObject(thread->handle, INFINITE);
    CloseHandle(thread->handle);
    CloseHandle(thread->resume);
    free(thread);
    if (self)
        _endthreadex(0);
}

// Only the nonperiod worker suspends itself, after draining the queue.
void ec_osal_thread_suspend(ec_osal_thread_t handle)
{
    struct win_thread *thread = handle;
    ResetEvent(thread->resume);
    WaitForSingleObject(thread->resume, INFINITE);
}

void ec_osal_thread_resume(ec_osal_thread_t handle)
{
    struct win_thread *thread = handle;
    SetEvent(thread->resume);
}

ec_osal_sem_t ec_osal_sem_create(uint32_t max_count, uint32_t initial_count)
{
    return CreateSemaphore(NULL, initial_count, max_count, NULL);
}

void ec_osal_sem_delete(ec_osal_sem_t sem)
{
    CloseHandle(sem);
}

int ec_osal_sem_take(ec_osal_sem_t sem, uint32_t timeout)
{
    return WaitForSingleObject(sem, timeout) == WAIT_OBJECT_0 ? 0 : -EC_ERR_TIMEOUT;
}

int ec_osal_sem_give(ec_osal_sem_t sem)
{
    return ReleaseSemaphore(sem, 1, NULL) ? 0 : -EC_ERR_TIMEOUT;
}

void ec_osal_sem_reset(ec_osal_sem_t sem)
{
    while (WaitForSingleObject(sem, 0) == WAIT_OBJECT_0) {
    }
}

ec_osal_mutex_t ec_osal_mutex_create(void)
{
    return CreateMutex(NULL, FALSE, NULL);
}

void ec_osal_mutex_delete(ec_osal_mutex_t mutex)
{
    CloseHandle(mutex);
}

int ec_osal_mutex_take(ec_osal_mutex_t mutex)
{
    return WaitForSingleObject(mutex, INFINITE) == WAIT_OBJECT_0 ? 0 : -EC_ERR_IO;
}

int ec_osal_mutex_give(ec_osal_mutex_t mutex)
{
    return ReleaseMutex(mutex) ? 0 : -EC_ERR_IO;
}

struct win_queue {
    CRITICAL_SECTION lock;
    HANDLE items;
    uint32_t head, count, capacity;
    uintptr_t data[];
};

ec_osal_mq_t ec_osal_mq_create(uint32_t max_msgs)
{
    struct win_queue *q = calloc(1, sizeof(*q) + max_msgs * sizeof(uintptr_t));
    if (!q)
        return NULL;
    q->items = ec_osal_sem_create(max_msgs, 0);
    if (!q->items) {
        free(q);
        return NULL;
    }
    InitializeCriticalSection(&q->lock);
    q->capacity = max_msgs;
    return q;
}

void ec_osal_mq_delete(ec_osal_mq_t mq)
{
    struct win_queue *q = mq;
    DeleteCriticalSection(&q->lock);
    CloseHandle(q->items);
    free(q);
}

int ec_osal_mq_send(ec_osal_mq_t mq, uintptr_t addr)
{
    struct win_queue *q = mq;
    int ret = -EC_ERR_TIMEOUT;
    EnterCriticalSection(&q->lock);
    if (q->count < q->capacity) {
        q->data[(q->head + q->count) % q->capacity] = addr;
        q->count++;
        ret = ec_osal_sem_give(q->items);
    }
    LeaveCriticalSection(&q->lock);
    return ret;
}

int ec_osal_mq_recv(ec_osal_mq_t mq, uintptr_t *addr, uint32_t timeout)
{
    struct win_queue *q = mq;
    if (ec_osal_sem_take(q->items, timeout))
        return -EC_ERR_TIMEOUT;
    EnterCriticalSection(&q->lock);
    *addr = q->data[q->head];
    q->head = (q->head + 1) % q->capacity;
    q->count--;
    LeaveCriticalSection(&q->lock);
    return 0;
}

static void CALLBACK timer_callback(void *arg, BOOLEAN fired)
{
    (void)fired;
    struct ec_osal_timer *timer = arg;
    timer->handler(timer->argument);
}

struct ec_osal_timer *ec_osal_timer_create(const char *name, uint32_t timeout_ms,
                                          ec_timer_handler_t handler, void *argument, bool is_period)
{
    (void)name;
    struct ec_osal_timer *timer = calloc(1, sizeof(*timer));
    if (timer) {
        timer->handler = handler;
        timer->argument = argument;
        timer->timeout_ms = timeout_ms;
        timer->is_period = is_period;
    }
    return timer;
}

void ec_osal_timer_stop(struct ec_osal_timer *timer)
{
    if (timer->timer) {
        DeleteTimerQueueTimer(NULL, timer->timer, INVALID_HANDLE_VALUE);
        timer->timer = NULL;
    }
}

void ec_osal_timer_delete(struct ec_osal_timer *timer)
{
    ec_osal_timer_stop(timer);
    free(timer);
}

void ec_osal_timer_start(struct ec_osal_timer *timer)
{
    ec_osal_timer_stop(timer);
    if (!CreateTimerQueueTimer(&timer->timer, NULL, timer_callback, timer, timer->timeout_ms,
                               timer->is_period ? timer->timeout_ms : 0, WT_EXECUTEDEFAULT))
        EC_LOG_ERR("Cannot start Windows timer (%lu)\n", GetLastError());
}

static INIT_ONCE once = INIT_ONCE_STATIC_INIT;
static CRITICAL_SECTION critical;

static BOOL CALLBACK init_critical(PINIT_ONCE init, void *param, void **ctx)
{
    (void)init;
    (void)param;
    (void)ctx;
    InitializeCriticalSection(&critical);
    return TRUE;
}

size_t ec_osal_enter_critical_section(void)
{
    InitOnceExecuteOnce(&once, init_critical, NULL, NULL);
    EnterCriticalSection(&critical);
    return 0;
}

void ec_osal_leave_critical_section(size_t flag)
{
    (void)flag;
    LeaveCriticalSection(&critical);
}

void ec_osal_msleep(uint32_t delay)
{
    Sleep(delay);
}

void *ec_osal_malloc(size_t size)
{
    return malloc(size);
}

void ec_osal_free(void *ptr)
{
    free(ptr);
}
