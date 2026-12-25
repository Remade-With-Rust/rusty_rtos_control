//! Which loop is due, what each may cost, and whether they fit.
//!
//! Everything here counts in whole numbers. Adding a period such as 50 us
//! to a float again and again drifts, and a divider built that way fires on
//! wakes 11, 21, 31 where 10, 20, 30 were meant.

// Derived from Apache-2.0 code and changed. See NOTICE.

use core::num::NonZeroU32;

use rusty_rtos_core::config::Config;

/// Runs a slower loop inside a faster task: true on every `every`th wake.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Divider {
    every: NonZeroU32,
    left: u32,
}

impl Divider {
    /// Due on wake `every`, then `2 * every`, and so on.
    #[must_use]
    pub const fn new(every: NonZeroU32) -> Self {
        Self {
            every,
            left: every.get(),
        }
    }

    /// Count one wake. Answers whether the slower loop is due on it.
    pub fn wake(&mut self) -> bool {
        self.left = self.left.saturating_sub(1);
        let due = self.left == 0;
        if due {
            self.left = self.every.get();
        }
        due
    }

    /// Start counting again from the first wake.
    pub fn reset(&mut self) {
        self.left = self.every.get();
    }
}

/// Watches what a law costs against its budget.
///
/// The unit is the caller's: CPU cycles, timer counts or instructions. This
/// says whether the *law* was slow. Whether its *task* got the CPU in time
/// is the kernel trace's question, and the two are worth asking apart.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Budget {
    budget: u32,
    allowed: u32,
    run: u32,
    total: u32,
    worst: u32,
    tripped: bool,
}

impl Budget {
    /// Trips once more than `allowed` steps in a row cost over `budget`.
    #[must_use]
    pub const fn new(budget: u32, allowed: u32) -> Self {
        Self {
            budget,
            allowed,
            run: 0,
            total: 0,
            worst: 0,
            tripped: false,
        }
    }

    /// Report what one step cost. Answers whether it was within budget.
    pub fn report(&mut self, cost: u32) -> bool {
        self.worst = self.worst.max(cost);
        if cost <= self.budget {
            self.run = 0;
            return true;
        }
        self.run = self.run.saturating_add(1);
        self.total = self.total.saturating_add(1);
        self.tripped |= self.run > self.allowed;
        false
    }

    /// Whether it has tripped. It stays so until [`Budget::reset`].
    #[must_use]
    pub const fn is_tripped(&self) -> bool {
        self.tripped
    }

    /// How many steps have been over budget.
    #[must_use]
    pub const fn overruns(&self) -> u32 {
        self.total
    }

    /// The dearest step so far.
    #[must_use]
    pub const fn worst(&self) -> u32 {
        self.worst
    }

    /// Start again with the same budget.
    pub fn reset(&mut self) {
        *self = Self::new(self.budget, self.allowed);
    }
}

/// One piece of periodic work, for [`fits`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Work {
    /// The most one run may cost.
    pub cost: u32,
    /// How often it runs, in the same unit as `cost`.
    pub period: NonZeroU32,
}

/// Whether the work asks for no more than the whole CPU.
///
/// A design-time check: `false` means no choice of priorities can work.
/// `true` does not promise that every fixed-priority choice does.
///
/// Each share is rounded up by less than one part in 2^32, so a set that
/// fills the CPU to the last cycle may be refused and one that overfills it
/// never passes.
#[must_use]
pub fn fits(work: &[Work]) -> bool {
    const WHOLE: u64 = 1 << 32;
    let mut used: u64 = 0;
    for w in work {
        let share = (u64::from(w.cost) << 32).div_ceil(u64::from(w.period.get()));
        used = used.saturating_add(share);
    }
    used <= WHOLE
}

/// The length of one tick of `C` in seconds: `dt` for a loop that runs on
/// every tick.
///
/// Both clocks then come from `TICK_RATE_HZ`, so they cannot disagree. For
/// a loop on every `n`th tick, multiply by `n`.
#[must_use]
#[allow(clippy::cast_precision_loss)] // a tick rate past 2^24 Hz is not one
pub fn seconds_per_tick<C: Config>() -> f32 {
    1.0 / C::TICK_RATE_HZ as f32
}
