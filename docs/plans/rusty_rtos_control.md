# rusty_rtos_control: package plan

**One sentence:** the control laws of a joint servo, to run inside a Kairos
task, so that Kairos owns the CPU and this owns the maths.

Written 2026-12-25. Status: **host only**. Nothing has run on a chip.

## 1. Where it came from

The laws were taken from an Apache-2.0 library of about 133,000 lines, version
0.1.1. What a servo needs is a few hundred. The rest was left behind.
[NOTICE](../../NOTICE) has the credit.

**Later versions of that library are under the Business Source License. No code
may be taken from them**, fixes included. If a fault is found here, fix it here
from the physics.

## 2. What was changed

| Part | Before | Now |
|---|---|---|
| Space-vector PWM | applied half the voltage asked for | applies what was asked for, up to bus / sqrt(3) |
| Rate divider | added `f32` seconds; every 10th wake fired on 11, 21, 31 | counts wakes |
| PI law | one not-a-number sample stayed in the integral for good | the sample is refused and the state kept |
| PI law | a step with `dt` of zero answered 0 | answers the last output again |
| PI integral | could grow past the output limit | held to the output limit |
| Current loop | each axis limited alone, together more than the bus can make | the vector is shortened and keeps its direction |
| Overrun monitor | float seconds | whole counts of whatever the caller measures |
| Schedulability | float sum | whole numbers, never says yes to an overfull set |
| Sine and cosine | twice a step | once a step |
| Numbers | generic over `f32` and `f64` | `f32` |

## 3. Milestones

| | Adds | Kill test |
|---|---|---|
| C0 | the laws on the host | **done**: a simulated motor reaches its target and holds a load |
| C1 | a servo demo on QEMU, where instructions take time | the two faults below are told apart |
| C2 | instruction counts | a ledger row per law on rv32 and Cortex-M4F |
| C3 | a board | a real motor holds position |

**The two faults in C1.** A slow law trips `Budget` while the kernel trace shows
the task ran on time. A stolen CPU leaves `Budget` clear while the trace shows
the task ready and not running. The simulator port cannot show the first: its
clock moves on kernel events, so arithmetic takes no time there.

## 4. Not covered

- When the voltage vector is shortened the two integrals are not told. Keep each
  axis's limit at or below `linear_limit(bus)`.
- No decoupling of the two axes, field weakening or sensorless angle.
- No encoder, ADC or PWM driver.
