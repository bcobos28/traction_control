# Wheel Speed & Slip Detector (C)

An offline simulation of a rear-wheel-drive car accelerating in a straight line. It reads **synthetic** pulse counts from one front wheel and one rear wheel, estimates speed, and flags sustained rear wheelspin. It does not control brakes, cut torque, or connect to a vehicle.

## Run it

Open this folder in a terminal with GCC installed. In WSL or Linux:

```sh
gcc -std=c11 -Wall -Wextra -Wpedantic -Werror wheel_slip.c -o wheel_slip
./wheel_slip
./wheel_slip --self-test
```

With GCC on Windows, build with `-o wheel_slip.exe` and run `.\wheel_slip.exe` or `.\wheel_slip.exe --self-test` in PowerShell.

## What the program measures

1. Each sample covers 100 ms. In the demo, 48 pulses mean one complete wheel revolution, so 24 pulses mean 180 degrees of rotation during that sample.
2. Wheel speed is **revolutions × circumference ÷ sample time**. Both simulated tires have the same 0.31 m rolling radius.
3. The front, non-driven wheel approximates road speed in this straight-line model. The program estimates driven-wheel slip as **(rear speed − front speed) ÷ front speed**. So 10 m/s at the front and 12 m/s at the rear would give 20% slip.
4. A front speed below 2 m/s gets a LOW SPEED status instead of a slip percentage. The program marks 15% or more slip as PENDING for one window and WHEEL SLIP from the second consecutive window. Negative counts are a demo marker for a missing sensor sample, not reverse motion.

These numbers are for the demonstration, not vehicle calibration. Real systems need more inputs, including ways to account for cornering, differences in tire rolling radius, timing, and sensor faults. For the underlying math, see [MathWorks' roll and slip explanation](https://www.mathworks.com/help/sdl/ref/tireroadinteractionmagicformula.html).