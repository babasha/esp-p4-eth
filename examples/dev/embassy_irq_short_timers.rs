#![no_std]
#![no_main]

//! Stress test for the IRQ-driven embassy-time driver with short, colliding
//! timers.
//!
//! Four tasks each loop on a ~1 ms `Timer::after` with slightly different
//! periods (997, 1000, 1001, 1003 µs), so deadlines keep landing right next to
//! the moment the driver re-arms SYSTIMER alarm 0. A heartbeat task prints
//! the per-task iteration counts once per second and reports OK after 60 s.
//!
//! Before the fix in `time_driver_irq::arm_next_locked`, a deadline that was
//! due, or only a few µs ahead, when the driver re-armed SYSTIMER alarm 0 was
//! programmed behind the counter by the time `COMP0_LOAD` landed (reading the
//! counter and arming takes ~4.5 µs). The comparator does not reliably fire
//! for such a target (see `systimer_past_target`), so the executor slept in
//! `wfi` with no wakeup and **all output stopped**. Nothing inside the
//! firmware can report that, so a stall shows up as the heartbeat going
//! silent before the OK line.
//!
//! The existing `embassy_irq_smoke` passes with either driver; its 1 s and
//! 100 ms timers never put a deadline that close to a re-arm.
//!
//! Recorded on a Waveshare ESP32-P4-ETH (rev v1.3), loaded with
//! `espflash flash --ram --no-stub --after no-reset --no-reset --monitor`:
//! - esp-p4-eth 0.1.0 driver: stalled before the first heartbeat in 3/3 runs
//!   (0 heartbeats in 10 s)
//! - with the fix: 60/60 heartbeats, then `=== embassy_irq_short_timers OK (60 s) ===`

use core::fmt::{self, Write};
use core::hint::spin_loop;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_executor::Executor;
use embassy_time::{Duration, Timer};
use esp_p4_eth::time_driver_irq;
use panic_halt as _;
use riscv_rt::entry;
use static_cell::StaticCell;

const UART0_BASE: usize = 0x500C_A000;
const UART_FIFO_REG: *mut u32 = UART0_BASE as *mut u32;
const UART_STATUS_REG: *const u32 = (UART0_BASE + 0x1C) as *const u32;
const UART_TXFIFO_CNT_SHIFT: u32 = 16;
const UART_TXFIFO_CNT_MASK: u32 = 0xFF << UART_TXFIFO_CNT_SHIFT;
const UART_TXFIFO_CAPACITY: u32 = 128;

const PERIODS_US: [u64; 4] = [997, 1000, 1001, 1003];
const RUN_SECS: u32 = 60;

static EXECUTOR: StaticCell<Executor> = StaticCell::new();
static COUNTS: [AtomicU32; 4] = [
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
];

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

#[embassy_executor::task(pool_size = 4)]
async fn ticker(idx: usize) {
    let period = Duration::from_micros(PERIODS_US[idx]);
    loop {
        Timer::after(period).await;
        COUNTS[idx].fetch_add(1, Ordering::Relaxed);
    }
}

#[embassy_executor::task]
async fn heartbeat() {
    let mut uart = Uart0;
    for sec in 1..=RUN_SECS {
        Timer::after(Duration::from_secs(1)).await;
        let _ = writeln!(
            uart,
            "t={:2}s counts={} {} {} {}",
            sec,
            COUNTS[0].load(Ordering::Relaxed),
            COUNTS[1].load(Ordering::Relaxed),
            COUNTS[2].load(Ordering::Relaxed),
            COUNTS[3].load(Ordering::Relaxed),
        );
    }
    let _ = writeln!(uart, "=== embassy_irq_short_timers OK ({} s) ===", RUN_SECS);
    loop {
        Timer::after(Duration::from_secs(60)).await;
    }
}

#[entry]
fn main() -> ! {
    let mut uart = Uart0;
    let _ = writeln!(uart, "\n=== embassy_irq_short_timers alive ===");

    time_driver_irq::init();

    let executor = EXECUTOR.init(Executor::new());
    executor.run(|spawner| {
        for idx in 0..PERIODS_US.len() {
            spawner.spawn(ticker(idx)).unwrap();
        }
        spawner.spawn(heartbeat()).unwrap();
    });
}
