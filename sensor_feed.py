"""Stream synthetic front/rear pulse counts. No real sensors are used."""
import argparse
import math
import time

# Match the constants in wheel_slip.c.
SAMPLE_SECONDS = 0.10
TIRE_RADIUS_M = 0.31
PULSES_PER_REV = 48
PULSES_PER_METER = PULSES_PER_REV / (2 * math.pi * TIRE_RADIUS_M)


def wheel_speeds(step):
    """Return front and rear speeds in meters per second."""
    if step < 30:  # Accelerate from a stop to about 11 m/s.
        front_speed = step * 0.38
        slip = 0.0
    elif step < 50:  # Cruise with normal grip.
        front_speed = 11.0
        slip = 0.0
    elif step < 70:  # Slip rises for 1 s, then holds for 1 s.
        front_speed = 11.0
        slip = 0.30 * min((step - 50) / 10, 1.0)
    elif step < 90:  # Rear speed gradually returns to front speed.
        front_speed = 11.0
        slip = 0.30 * max(0, 1 - (step - 70) / 20)
    else:  # Slow back to a stop.
        front_speed = 11.0 * max(0, 1 - (step - 90) / 29)
        slip = 0.0
    return front_speed, front_speed * (1 + slip)


def count_pulses(speed, remainder):
    """Count whole pulses in this window, carrying the fraction forward."""
    total = speed * SAMPLE_SECONDS * PULSES_PER_METER + remainder
    pulses = int(total)
    return pulses, total - pulses


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--once", action="store_true", help="Run one 12-second scenario.")
    parser.add_argument("--fast", action="store_true", help="Skip the wait between rows.")
    args = parser.parse_args()
    if args.fast and not args.once:
        parser.error("--fast requires --once")

    step = 0
    front_remainder = rear_remainder = 0.0
    next_sample = time.monotonic()
    while True:
        front_speed, rear_speed = wheel_speeds(step)
        front, front_remainder = count_pulses(front_speed, front_remainder)
        rear, rear_remainder = count_pulses(rear_speed, rear_remainder)
        print(front, rear, flush=True)

        step += 1
        if step == 120:
            if args.once:
                return
            step = 0

        if not args.fast:
            next_sample += SAMPLE_SECONDS
            time.sleep(max(0, next_sample - time.monotonic()))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass  # Ctrl+C stops the demo without a traceback.
