# Wheel Speed & Slip Detector

A C and Python simulator that estimates wheel speed and detects sustained rear-wheel slip from simulated sensor pulses. It can replay a fixed set of readings or process a live stream as Python generates it.

This is a straight-line, rear-wheel-drive simulation. It does not connect to a vehicle or control the brakes or throttle.

## How it works

```text
Python sensor feed → front/rear pulse counts → C detector → terminal output
```

`sensor_feed.py` simulates acceleration, cruising, rear-wheel slip, recovery, and a stop. It sends one pair of pulse counts per 100 ms window. `wheel_slip.c` converts those counts into front and rear wheel speeds, rear-wheel rotation for that window, and a slip percentage when the front wheel is moving fast enough to use as a reference.

The model assumes 48 pulses per revolution and a 0.31 m wheel radius. Each pulse represents 7.5° of rotation. The slip calculation is `(rear speed - front speed) / front speed`, displayed as a percentage.

|           Status | What it means 
|              --- | --- 
|        `STOPPED` | Neither wheel reported a pulse in this window. 
|      `LOW SPEED` | The front wheel is below 2 m/s, so the slip percentage is skipped. 
|             `OK` | The front speed is usable and rear-wheel slip is below 15%. 
| `POTENTIAL SLIP` | Rear-wheel slip is at or above 15% for the first consecutive window. 
|   `* SLIPPING *` | Rear-wheel slip is at or above 15% for at least two consecutive windows. 
| `SENSOR INVALID` | A sensor reading is missing or the input row is invalid. 

Waiting for two consecutive readings filters out a single high reading. A stopped, low-speed, invalid, or below-threshold reading clears the streak. `STOPPED` describes the simulated sensor reading; on a real vehicle, a very slow wheel can also produce no pulses in a short window.

## Build and run

**Requirements:** GCC and Python 3. The commands below work in Linux or WSL. No third-party Python packages are needed.

```bash
gcc -std=c11 -Wall -Wextra -Wpedantic wheel_slip.c -o wheel_slip
./wheel_slip --self-test
```

Run one simulated drive:

```bash
python3 sensor_feed.py --once | ./wheel_slip --live
```

The run takes about 12 seconds. The terminal displays the readings as they arrive. Remove `--once` to repeat the scenario; press **Ctrl+C** to stop it.

Run `./wheel_slip` without flags to replay the built-in cases. See [expected_output.txt](expected_output.txt) for the full replay output.

## Example output

```text
Scenario             F pls   R pls| Front m/s|  Rear m/s|   Rear deg|   Slip %  Status
Sample 1                 0       0|      0.00|      0.00|        0.0|        -  STOPPED
Sample 2                20      20|      8,12|      8.12|      150.0|        0  OK
Sample 3                20      26|      8.12|     10.55|      195.0|    30.0%  POTENTIAL SLIP
Sample 4                20      26|      8.12|     10.55|      195.0|    30.0%  * SLIPPING *
```

## Verify the slip and stop behavior

The built-in self-test checks the replay cases and verifies the pulse-to-speed and pulse-to-angle conversions. The four rows above come from this command. The `|` sends the four input pairs into the C program:

```bash
printf '20 26\n0 0\n20 26\n20 26\n' | ./wheel_slip --live
```

| Front pulses | Rear pulses | Expected status |
|         ---: |        ---: |             --- |
|           20 |          26 |`POTENTIAL SLIP` |
|            0 |           0 |       `STOPPED` |
|           20 |          26 |`POTENTIAL SLIP` |
|           20 |          26 |  `* SLIPPING *` |

The first slip reading after the stop is `POTENTIAL SLIP`, not `* SLIPPING *`, because the stop cleared the previous streak.
