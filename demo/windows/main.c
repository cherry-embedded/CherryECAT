/*
 * Copyright (c) 2026, sakumisu
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <locale.h>
#include <errno.h>
#include "ec_master.h"
#include "netdev_windows.h"
#include "hpm_slave_demo.h"

static ec_master_t master;

static void shell_help(void)
{
    puts("ethercat help                       Master commands\n"
         "motor_control -p <idx> <0|1>        Disable or enable drive\n"
         "speed_control -p <idx> <velocity>   CSV target velocity\n"
         "position_control -p <idx> <position> CSP target position\n"
#ifdef CONFIG_EC_WINDOWS_ASYNC_TX
         "txstat                              PDO transmit statistics\n"
#endif
         "exit                                Stop and quit");
}

static void shell(void)
{
    char line[4096];
    shell_help();
    for (;;) {
        const char *args[16] = { 0 };
        int count = 0;
        printf("CherryECAT> ");
        fflush(stdout);
        if (!fgets(line, sizeof(line), stdin))
            break;
        if (!strchr(line, '\n') && !feof(stdin)) {
            int ch;
            while ((ch = getchar()) != '\n' && ch != EOF) {
            }
            puts("Command too long");
            continue;
        }
        char *word = strtok(line, " \t\r\n");
        while (word && count < 15) {
            args[count++] = word;
            word = strtok(NULL, " \t\r\n");
        }
        if (word) {
            puts("Too many arguments");
            continue;
        }
        if (!count)
            continue;
        if (!strcmp(args[0], "exit") || !strcmp(args[0], "quit"))
            break;
        if (!strcmp(args[0], "ethercat")) {
            // A new bus session must not inherit drive commands from a previous scan.
            if (count >= 3 && !strcmp(args[1], "start") && !master.started)
                hpm_motor_reset_all();
            ethercat(count, args);
        } else if (!strcmp(args[0], "motor_control"))
            motor_control(count, args);
        else if (!strcmp(args[0], "speed_control"))
            speed_control(count, args);
        else if (!strcmp(args[0], "position_control"))
            position_control(count, args);
#ifdef CONFIG_EC_WINDOWS_ASYNC_TX
        else if (!strcmp(args[0], "txstat"))
            ec_windows_tx_stats();
#endif
        else if (!strcmp(args[0], "help"))
            shell_help();
        else
            puts("Use 'help' for commands or 'exit' to quit.");
    }
}

int main(int argc, char **argv)
{
    setlocale(LC_CTYPE, "");
    if (argc == 1 || (argc == 2 && !strcmp(argv[1], "--list")))
        return ec_windows_list_adapters() ? EXIT_FAILURE : EXIT_SUCCESS;

    if (argc != 3 || strcmp(argv[1], "--adapter") != 0) {
        fprintf(stderr, "Usage: cherryecat.exe [--list | --adapter <interface index>]\n");
        return EXIT_FAILURE;
    }
    char *end;
    errno = 0;
    unsigned long index = strtoul(argv[2], &end, 10);
    if (errno || argv[2][0] < '0' || argv[2][0] > '9' || *end || !index) {
        fprintf(stderr, "Invalid interface index\n");
        return EXIT_FAILURE;
    }
    if (ec_windows_open_adapter(index))
        return EXIT_FAILURE;

    int ret = ec_master_init(&master, 0);
    if (!ret) {
        ec_master_cmd_init(&master);
        shell();
        ec_master_stop(&master);
        ec_osal_timer_delete(master.linkdetect_timer);
    } else {
        fprintf(stderr, "Master initialization failed\n");
    }
    ec_windows_close_adapter();
    return ret ? EXIT_FAILURE : EXIT_SUCCESS;
}
