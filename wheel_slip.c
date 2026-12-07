/* RWD wheel-slip simulation. No real sensors or vehicle controls. */
#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double PI = 3.141592653589793;
static const double WHEEL_RADIUS_M = 0.31;
static const double SAMPLE_SECONDS = 0.10;
static const int PULSES_PER_REV = 48;
static const double MIN_REFERENCE_SPEED_MPS = 2.0;
static const double SLIP_LIMIT = 0.15;
static const int REQUIRED_WINDOWS = 2;

typedef enum {
    STOPPED, LOW_SPEED, NORMAL, PENDING, WHEEL_SLIP, SENSOR_INVALID
} Status;

typedef struct {
    const char *scenario;
    int front_pulses;
    int rear_pulses;
    Status expected;
} Sample;

typedef struct {
    double front_mps;
    double rear_mps;
    double rear_degrees;
    double slip_ratio;
    Status status;
} Reading;

/* The pulses count the wheel rotation during one sample, not its
   absolute position. Each pulse represents 1/48 of a turn. */
static double degrees_rotated(int pulses)
{
    return 360.0 * pulses / PULSES_PER_REV;
}

static double wheel_speed_mps(int pulses)
{
    double revolutions = (double)pulses / PULSES_PER_REV;
    double circumference_m = 2.0 * PI * WHEEL_RADIUS_M;
    return revolutions * circumference_m / SAMPLE_SECONDS;
}

static Reading evaluate(Sample sample, int *high_slip_windows)
{
    Reading result = {0};
    if (sample.front_pulses < 0 || sample.rear_pulses < 0) {
        *high_slip_windows = 0;
        result.status = SENSOR_INVALID;
        return result;
    }

    result.front_mps = wheel_speed_mps(sample.front_pulses);
    result.rear_mps = wheel_speed_mps(sample.rear_pulses);
    result.rear_degrees = degrees_rotated(sample.rear_pulses);

    /* In this straight-line demo, use the non-driven front wheel as
       the reference. Skip the ratio near zero, where it is unreliable. */

    if (result.front_mps == 0.0 && result.rear_mps == 0.0) {
        *high_slip_windows = 0;
        result.status = STOPPED;
        return result;
    }
    if (result.front_mps < MIN_REFERENCE_SPEED_MPS) {
        *high_slip_windows = 0;
        result.status = LOW_SPEED;
        return result;
    }

    result.slip_ratio = (result.rear_mps - result.front_mps)
                       / result.front_mps;

    if (result.slip_ratio >= SLIP_LIMIT) {
        if (*high_slip_windows < REQUIRED_WINDOWS) {
            ++*high_slip_windows;
        }
        result.status = *high_slip_windows >= REQUIRED_WINDOWS
                        ? WHEEL_SLIP : PENDING;
    } else {
        *high_slip_windows = 0;
        result.status = NORMAL;
    }
    return result;
}

static const char *status_name(Status status)
{
    switch (status) {
        case STOPPED: return "STOPPED";
        case LOW_SPEED: return "LOW SPEED";
        case NORMAL: return "OK";
        case PENDING: return "POTENTIAL SLIP";
        case WHEEL_SLIP: return "* SLIPPING *";
        case SENSOR_INVALID: return "SENSOR INVALID";
    }
    return "UNKNOWN";
}

static void print_reading(Sample sample, Reading result)
{
    printf("%-20s %5d %7d", sample.scenario,
           sample.front_pulses, sample.rear_pulses);

    if (result.status == SENSOR_INVALID) {
        printf(" %9s %9s %10s %8s", "-", "-", "-", "-");
    } else {
        printf("| %9.2f| %9.2f| %10.1f|", result.front_mps,
               result.rear_mps, result.rear_degrees);
        if (result.status == LOW_SPEED || result.status == STOPPED) {
            printf(" %8s", "-");
        } else {
            printf(" %7.1f%%", 100.0 * result.slip_ratio);
        }
    }
    printf("  %s\n", status_name(result.status));
}

/* Read exactly two whitespace-separated integer pulse counts. */
static int parse_pulses(char *line, int *front, int *rear)
{
    char *end;
    errno = 0;
    long first = strtol(line, &end, 10);
    if (line == end || errno == ERANGE || first < -1 || first > INT_MAX
        || !isspace((unsigned char)*end)) {
        return 0;
    }

    char *second_start = end;
    errno = 0;
    long second = strtol(second_start, &end, 10);
    if (second_start == end || errno == ERANGE || second < -1 || second > INT_MAX) {
        return 0;
    }
    while (isspace((unsigned char)*end)) {
        ++end;
    }
    if (*end != '\0') {
        return 0;
    }
    *front = (int)first;
    *rear = (int)second;
    return 1;
}

static void print_heading(void)
{
    printf("%-20s %5s %7s| %9s| %9s| %10s| %8s %7s\n",
           "Scenario", "F pls", "R pls", "Front m/s", "Rear m/s",
           "Rear deg", "Slip %", "Status");
}

static int run_live(void)
{
    char line[128];
    size_t sample_number = 0;
    /* Keep this outside the loop so readings build on each other. */
    int high_slip_windows = 0;

    print_heading();
    
    fflush(stdout);
    while (fgets(line, sizeof line, stdin) != NULL) {
        ++sample_number;
        char label[32];
        snprintf(label, sizeof label, "Sample %zu", sample_number);
        Sample sample = {label, -1, -1, NORMAL};

        /* Discard the rest of an oversized row instead of reading it
           as a second sample. A final line without a newline is fine. */
        int too_long = strchr(line, '\n') == NULL
                       && strlen(line) == sizeof line - 1;
        if (too_long) {
            int next;
            while ((next = getchar()) != '\n' && next != EOF) {
                /* Discard until the end of this row. */
            }
        }

        if (too_long || !parse_pulses(line, &sample.front_pulses,
                                      &sample.rear_pulses)) {
            fprintf(stderr, "Sample %zu: expected two pulse counts\n",
                    sample_number);
        }
        Reading result = evaluate(sample, &high_slip_windows);
        print_reading(sample, result);
        fflush(stdout);
    }

    if (ferror(stdin)) {
        perror("Reading live feed");
        return 1;
    }
    return 0;
}

int main(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "--live") == 0) {
        return run_live();
    }

    int self_test = argc == 2 && strcmp(argv[1], "--self-test") == 0;
    if (argc > 2 || (argc == 2 && !self_test)) {
        fprintf(stderr, "Usage: %s [--self-test | --live]\n", argv[0]);
        return 2;
    }

    /* -1 represents an explicitly missing sample in this simulation.
       Zero pulses are valid and can represent a stopped wheel. */
    const Sample samples[] = {
        {"Parked",                  0,  0, STOPPED},
        {"Creeping",                2,  4, LOW_SPEED},
        {"Steady grip",            24, 24, NORMAL},
        {"Small speed mismatch",   24, 26, NORMAL},
        {"One-window spike",       24, 32, PENDING},
        {"Spike clears",           24, 24, NORMAL},
        {"Slip starts",            24, 30, PENDING},
        {"Slip continues",         24, 32, WHEEL_SLIP},
        {"Rear sample missing",    24, -1, SENSOR_INVALID},
        {"Slip after dropout",     24, 32, PENDING},
        {"Slip confirmed again",   24, 32, WHEEL_SLIP},
        {"Traction recovers",      24, 24, NORMAL},
        {"Front sample missing",   -1, 24, SENSOR_INVALID}
    };

    int high_slip_windows = 0;
    int failures = 0;
    size_t count = sizeof samples / sizeof samples[0];

    if (!self_test) {
        print_heading();
    }

    for (size_t i = 0; i < count; ++i) {
        Reading result = evaluate(samples[i], &high_slip_windows);
        if (!self_test) {
            print_reading(samples[i], result);
        }
        if (result.status != samples[i].expected) {
            fprintf(stderr, "%s: expected %s, got %s\n",
                    samples[i].scenario, status_name(samples[i].expected),
                    status_name(result.status));
            ++failures;
        }
    }

    /* Independent conversion sanity checks: half a turn and one pulse. */
    double one_pulse_mps = wheel_speed_mps(1);
    if (degrees_rotated(24) != 180.0 ||
        one_pulse_mps < 0.405 || one_pulse_mps > 0.407) {
        fprintf(stderr, "Pulse conversion check failed.\n");
        ++failures;
    }
    if (self_test && failures == 0) {
        printf("PASS: %zu replay cases and 2 pulse conversion checks.\n", count);
    }
    return failures != 0;
}
