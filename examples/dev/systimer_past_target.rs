#![no_std]
#![no_main]

//! Minimal reproduction: the P4 SYSTIMER comparator does not reliably fire
//! for an alarm target that is at or behind the counter when it is armed,
//! and arming takes long enough that "just ahead" targets land behind it.
//!
//! No IRQs are involved. Each trial arms alarm 0 at `now_ticks() + offset`
//! through the same `systimer::arm_alarm0` the time drivers use, busy-waits
//! 2 ms, then reads `INT_RAW.target0`. If the comparator fired on
//! "counter >= target", every row would say `fired=1`. The output repeats
//! every 3 s.
//!
//! Recorded on a Waveshare ESP32-P4-ETH, rev v1.3 (first two rounds):
//!
//! ```text
//! offset  -1600 ticks ( -100 us): fired=0      (fired=1 in later rounds)
//! offset    -16 ticks (   -1 us): fired=0
//! offset     +0 ticks (   +0 us): fired=0
//! offset    +16 ticks (   +1 us): fired=0
//! offset  +1600 ticks ( +100 us): fired=1
//! offset +16000 ticks (+1000 us): fired=1
//! sweep: offset fired/50 ahead_after_arm/50 lost
//!    +16 ticks: fired= 0 ahead= 0 lost=0
//!    ...
//!    +48 ticks: fired= 0 ahead= 0 lost=0
//!    +64 ticks: fired=50 ahead= 1 lost=0
//!    +96 ticks: fired=50 ahead=50 lost=0
//! max now_ticks()+arm_alarm0() latency: 73 ticks
//! lost (ahead after arm, never fired): 0
//! ```
//!
//! So a time driver that arms "the next deadline" without making sure it is
//! still ahead of the counter once armed can lose its only wakeup. A target
//! that is still ahead of the counter right after arming always fired
//! (`lost=0`), which is the invariant `time_driver_irq::arm_next_locked`
//! re-checks.

use core::fmt::{self, Write};
use core::hint::spin_loop;
use core::ptr::{read_volatile, write_volatile};

use esp_p4_eth::systimer;
use panic_halt as _;
use riscv_rt::entry;

const UART0_BASE: usize = 0x500C_A000;
const UART_FIFO_REG: *mut u32 = UART0_BASE as *mut u32;
const UART_STATUS_REG: *const u32 = (UART0_BASE + 0x1C) as *const u32;
const UART_TXFIFO_CNT_SHIFT: u32 = 16;
const UART_TXFIFO_CNT_MASK: u32 = 0xFF << UART_TXFIFO_CNT_SHIFT;
const UART_TXFIFO_CAPACITY: u32 = 128;

struct Uart0;

impl Uart0 {
    fn write_byte(&mut self, byte: u8) {
        while txfifo_count() >= UART_TXFIFO_CAPACITY {
            spin_loop();
        }
        unsafe { write_volatile(UART_FIFO_REG, byte as u32) };
    }
}

impl Write for Uart0 {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        for byte in s.bytes() {
            if byte == b'\n' {
                self.write_byte(b'\r');
            }
            self.write_byte(byte);
        }
        Ok(())
    }
}

fn txfifo_count() -> u32 {
    let status = unsafe { read_volatile(UART_STATUS_REG) };
    (status & UART_TXFIFO_CNT_MASK) >> UART_TXFIFO_CNT_SHIFT
}

fn spin_ticks(ticks: u64) {
    let end = systimer::now_ticks() + ticks;
    while systimer::now_ticks() < end {
        spin_loop();
    }
}

/// Arm alarm 0 at `now + offset`, wait 2 ms, and report
/// `(fired, armed_ahead, arm_ticks)`: whether `INT_RAW.target0` latched,
/// whether a counter read taken right after arming was still behind the
/// target, and how many ticks `now_ticks()` + `arm_alarm0()` took.
fn trial(offset: i64) -> (bool, bool, u64) {
    systimer::disarm_alarm0();
    systimer::clear_alarm0();
    let now = systimer::now_ticks();
    let target = (now as i64 + offset) as u64;
    systimer::arm_alarm0(target);
    let after = systimer::now_ticks();
    spin_ticks(2 * systimer::TICK_RATE_HZ / 1000); // 2 ms
    let fired = systimer::alarm0_pending();
    systimer::disarm_alarm0();
    systimer::clear_alarm0();
    (fired, after < target, after - now)
}

#[entry]
fn main() -> ! {
    systimer::init_alarm0();
    // Repeat every 3 s so a monitor attached after `espflash flash --ram`
    // still sees complete rounds.
    loop {
        run_round();
        spin_ticks(3 * systimer::TICK_RATE_HZ);
    }
}

fn run_round() {
    let mut uart = Uart0;
    let _ = writeln!(uart, "\n=== systimer_past_target ===");

    // Part 1: one trial per headline offset.
    let mut past_fired = 0u32;
    for offset in [-1600i64, -16, 0, 16, 1600, 16_000] {
        let (fired, _, _) = trial(offset);
        let _ = writeln!(
            uart,
            "offset {:+6} ticks ({:+5} us): fired={}",
            offset,
            offset / systimer::TICKS_PER_US as i64,
            fired as u8
        );
        past_fired += (offset <= 0 && fired) as u32;
    }

    // Part 2: near-future offsets, 50 trials each. Counts how often the alarm
    // fired, how often the counter was still behind the target right after
    // arming, and the worst-case read+arm latency. A "lost" trial is one that
    // did not fire although the post-arm counter read was still behind the
    // target; a driver that re-checks `now < target` after arming cannot
    // detect those.
    const TRIALS: u32 = 50;
    let mut lost_total = 0;
    let mut max_arm_ticks = 0;
    let _ = writeln!(
        uart,
        "sweep: offset fired/{0} ahead_after_arm/{0} lost",
        TRIALS
    );
    for offset in [16i64, 24, 32, 40, 48, 64, 96, 128, 160] {
        let (mut fired_n, mut ahead_n, mut lost_n) = (0, 0, 0);
        for _ in 0..TRIALS {
            let (fired, ahead, arm_ticks) = trial(offset);
            fired_n += fired as u32;
            ahead_n += ahead as u32;
            lost_n += (ahead && !fired) as u32;
            max_arm_ticks = max_arm_ticks.max(arm_ticks);
        }
        lost_total += lost_n;
        let _ = writeln!(
            uart,
            "  {:+4} ticks: fired={:2} ahead={:2} lost={}",
            offset, fired_n, ahead_n, lost_n
        );
    }
    let _ = writeln!(
        uart,
        "max now_ticks()+arm_alarm0() latency: {} ticks",
        max_arm_ticks
    );

    let _ = writeln!(
        uart,
        "targets at/behind the counter: {}/3 fired",
        past_fired
    );
    let _ = writeln!(uart, "lost (ahead after arm, never fired): {}", lost_total);
    let _ = writeln!(uart, "=== systimer_past_target done ===");
}
