# rusty_rtos_control — the ledger

Every number this package claims, with the run that produced it. A row
without a method is not a number. Counters before clocks; an external oracle
before a self-metric; the method line names the machine, the pinning, the arm
order and the null-arm floor for anything timed.

## 2026-12-25: the laws, on the host

| what | result | how |
|---|---|---|
| Tests | 19 of 19 pass, and the README example | `cargo test --workspace` |
| Tests notice a broken law | 17 of 17 | one line of the source broken at a time, in a copy, and the tests run again |
| Bare metal | builds, not flashed | `cargo check -p rusty_rtos_control-core --no-default-features`, with and without `alloc`, on the four targets in the README |
| Frames against the code they came from | within 7.7e-6 A | 200,000 random currents up to 20 A, `f32` |
| Loops against the code they came from, away from their limits | the same bits | 20,000 random steps of each loop |
| Voltage at the motor against the voltage asked for | within 2.9e-6 V | 200,000 random vectors inside the linear range, 24 V bus |
| The same, for the code it came from | **half** of what was asked | same vectors |

No speed or size number: neither has been measured.
