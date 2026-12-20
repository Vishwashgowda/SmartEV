#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include "controller.h"
#include "scenario.h"
#include "sensor_simulator.h"
#include "v2v.h"

#define DEFAULT_SCENARIO "config/scenario.conf"
#define DEFAULT_GPS_FILE "gps.csv"

typedef struct
{
    const char *scenario_path;
    const char *gps_path;
    int initial_soc; /* -1 = use the value from the scenario file */

} Options;

static bool parse_options(int argc, char *argv[], Options *options)
{
    int option;

    while ((option = getopt(argc, argv, "c:g:")) != -1)
    {
        if (option == 'c')
            options->scenario_path = optarg;
        else if (option == 'g')
            options->gps_path = optarg;
        else
            return false;
    }

    if (optind < argc)
    {
        char *end;
        long soc = strtol(argv[optind], &end, 10);

        if (end == argv[optind] || *end != '\0' || soc < 0 || soc > 100)
        {
            fprintf(stderr, "Initial SOC must be a whole number, 0..100\n");
            return false;
        }

        options->initial_soc = (int)soc;
        optind++;
    }

    return optind == argc;
}

/* Wait for the child and report whether it ended normally. */
static bool wait_for_child(pid_t pid)
{
    int status;

    while (waitpid(pid, &status, 0) < 0)
    {
        if (errno != EINTR)
        {
            perror("waitpid");
            return false;
        }
    }

    return WIFEXITED(status) && WEXITSTATUS(status) == EXIT_SUCCESS;
}

int main(int argc, char *argv[])
{
    Options options = {DEFAULT_SCENARIO, DEFAULT_GPS_FILE, -1};
    Scenario scenario;

    if (!parse_options(argc, argv, &options))
    {
        fprintf(stderr, "Usage: %s [-c scenario] [-g gps.csv] [initial SOC]\n",
                argv[0]);
        return EXIT_FAILURE;
    }

    if (!scenario_load(options.scenario_path, &scenario))
        return EXIT_FAILURE;

    if (options.initial_soc >= 0)
        scenario.initial_soc = (uint8_t)options.initial_soc;

    printf("\n====================================\n");
    printf("       SmartEV Vehicle Controller\n");
    printf("       The 70-Second Drive\n");
    printf("====================================\n");

    /* If one process dies, write() must return an error, not kill the other. */
    signal(SIGPIPE, SIG_IGN);

    /* Bind before fork() so that the socket is ready before anyone sends. */
    uint16_t v2v_port = scenario.v2v_port;
    int v2v_socket = v2v_open(&v2v_port);

    if (v2v_socket < 0)
        return EXIT_FAILURE;

    int frames[2];   /* sensor simulator -> controller */
    int commands[2]; /* controller -> sensor simulator */

    if (pipe(frames) < 0 || pipe(commands) < 0)
    {
        perror("Pipe creation failed");
        return EXIT_FAILURE;
    }

    printf("V2V receiver     : UDP 127.0.0.1:%u\n", (unsigned)v2v_port);

    /* Otherwise the child would inherit, and print again, buffered text. */
    fflush(NULL);

    pid_t pid = fork();

    if (pid < 0)
    {
        perror("Fork failed");
        return EXIT_FAILURE;
    }

    if (pid == 0)
    {
        /* Child: close the ends that belong to the controller. */
        close(frames[0]);
        close(commands[1]);
        close(v2v_socket);

        bool ok = sensor_simulator(frames[1], commands[0], &scenario,
                                   v2v_port);

        close(frames[1]);
        close(commands[0]);
        exit(ok ? EXIT_SUCCESS : EXIT_FAILURE);
    }

    /*
     * Parent. Closing the unused write end matters: read() only reports
     * end-of-file once every copy of the write end is closed.
     */
    close(frames[1]);
    close(commands[0]);

    bool controller_ok = controller_run(frames[0], commands[1], v2v_socket,
                                        &scenario, options.gps_path);

    close(frames[0]);
    close(commands[1]);
    close(v2v_socket);

    bool child_ok = wait_for_child(pid);

    printf("Controller       : %s (parent, PID %d)\n",
           controller_ok ? "finished" : "FAILED", (int)getpid());
    printf("Sensor process   : %s (child, PID %d)\n",
           child_ok ? "finished" : "FAILED", (int)pid);

    return controller_ok && child_ok ? EXIT_SUCCESS : EXIT_FAILURE;
}
