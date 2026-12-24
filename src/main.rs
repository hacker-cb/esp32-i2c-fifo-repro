//! An ESP32 I2C master read loses a byte when an interrupt arrives during the read.
//!
//! Hardware: an ESP32 with an MCP4725 on I2C0, SDA on GPIO32 and SCL on GPIO33, as on the
//! `esp32-jtag` HIL runner. For another I2C device, change `ADDRESS`, `SETUP`, `PREFIX` and `LEN`:
//! the device must return the same bytes on each read.
//!
//! The firmware reads the same bytes from the device again and again, while a timer interrupt at
//! priority 1 fires every few microseconds. It compares each read with a reference read made
//! without the timer interrupt, and prints the counts about once per second.

#![no_std]
#![no_main]

use core::cell::RefCell;

use critical_section::Mutex;
use esp_backtrace as _;
use esp_hal::{
    Blocking,
    clock::CpuClock,
    handler,
    i2c::master::{Config as I2cConfig, Error, I2c},
    main,
    time::{Duration, Instant, Rate},
    timer::{PeriodicTimer, timg::TimerGroup},
};

esp_bootloader_esp_idf::esp_app_desc!();

/// The 7-bit address of the device.
const ADDRESS: u8 = 0x60;
/// Bytes written once before the test. For the MCP4725: a fast-mode write of DAC code 0x800.
const SETUP: &[u8] = &[0x08, 0x00];
/// Bytes written before each read, for example a register address. Empty: a plain read.
const PREFIX: &[u8] = &[];
/// The number of bytes in each read. The MCP4725 returns 5 bytes.
const LEN: usize = 5;
const FREQUENCY: Rate = Rate::from_khz(400);
/// Print the bytes of the reference read and of bad reads. Turn off for a device that holds data
/// that must not appear in the log.
const PRINT_BYTES: bool = true;

/// Periods of the timer interrupt, in microseconds. The defect depends on where the interrupt
/// lands in the read, so the period changes after each block of reads.
const PERIODS_US: &[u64] = &[10, 13, 17, 20, 23, 29, 31, 37];
const READS_PER_BLOCK: u32 = 1000;

static TIMER: Mutex<RefCell<Option<PeriodicTimer<'static, Blocking>>>> =
    Mutex::new(RefCell::new(None));

#[handler]
fn on_timer() {
    critical_section::with(|cs| {
        if let Some(timer) = TIMER.borrow_ref_mut(cs).as_mut() {
            timer.clear_interrupt();
        }
    });
}

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    esp_log::init_uart!(peripherals);

    let mut i2c = I2c::new(
        peripherals.I2C0,
        I2cConfig::default().with_frequency(FREQUENCY),
    )
    .unwrap()
    .with_sda(peripherals.GPIO32)
    .with_scl(peripherals.GPIO33);

    if !SETUP.is_empty() {
        i2c.write(ADDRESS, SETUP).unwrap();
    }

    // The first transaction after a reset sometimes times out on our board, so retry it.
    let mut reference = [0u8; LEN];
    let mut attempts = 0;
    while let Err(error) = read(&mut i2c, &mut reference) {
        attempts += 1;
        log::warn!("reference read failed: {:?}", error);
        assert!(attempts < 10, "the device does not answer");
    }
    for _ in 0..100 {
        let mut buf = [0u8; LEN];
        read(&mut i2c, &mut buf).unwrap();
        assert!(
            buf == reference,
            "the device must return the same bytes on each read"
        );
    }
    if PRINT_BYTES {
        log::info!("reference read: {:02x?}", reference);
    }

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let mut timer = PeriodicTimer::new(timg0.timer0);
    timer.set_interrupt_handler(on_timer);
    timer.listen();
    critical_section::with(|cs| TIMER.borrow_ref_mut(cs).replace(timer));

    let start = Instant::now();
    let mut counts = Counts::default();
    let mut block = 0usize;
    loop {
        let period = Duration::from_micros(PERIODS_US[block % PERIODS_US.len()]);
        critical_section::with(|cs| {
            let mut timer = TIMER.borrow_ref_mut(cs);
            timer.as_mut().unwrap().start(period).unwrap();
        });

        for _ in 0..READS_PER_BLOCK {
            let mut buf = [0u8; LEN];
            counts.reads += 1;
            match read(&mut i2c, &mut buf) {
                Ok(()) if buf == reference => {}
                Ok(()) => {
                    counts.bad += 1;
                    let kind = classify(&reference, &buf);
                    if counts.bad <= 10 {
                        log::warn!("bad read: {:?}, timer period {:?}", kind, period);
                        if PRINT_BYTES {
                            log::warn!("  {:02x?}", buf);
                        }
                    }
                }
                Err(error) => {
                    counts.errors += 1;
                    if counts.errors <= 10 {
                        log::warn!("bus error: {:?}", error);
                    }
                }
            }
        }

        block += 1;
        if block % PERIODS_US.len() == 0 {
            log::info!(
                "{} s: {} reads, {} bad, {} bus errors",
                start.elapsed().as_secs(),
                counts.reads,
                counts.bad,
                counts.errors
            );
        }
    }
}

#[derive(Default)]
struct Counts {
    reads: u64,
    bad: u64,
    errors: u64,
}

// The fields are only printed.
#[allow(dead_code)]
#[derive(Debug)]
enum Kind {
    /// The read is the reference with `lost` bytes missing and `repeated` bytes read twice. The
    /// bytes after each change moved, and the last bytes of the read are stale. `first_at` is the
    /// position in the read of the first change.
    Shifted {
        lost: usize,
        repeated: usize,
        first_at: usize,
    },
    /// Any other difference. `differing` is the number of positions that differ. `offsets` has
    /// bit `d + 4` set if the first differing byte of the read equals the reference byte `d`
    /// positions away, for `d` in -4..=4.
    Other {
        first_difference: usize,
        differing: usize,
        offsets: u16,
    },
}

/// Aligns the read with the reference, allowing skipped and repeated bytes.
fn classify(reference: &[u8], read: &[u8]) -> Kind {
    let n = reference.len();
    let (mut i, mut j) = (0, 0);
    let (mut lost, mut repeated) = (0, 0);
    let mut first_at = None;
    // Two bytes must match after a skip or a repeat, so that a single equal byte does not decide.
    let matches_at = |i: usize, j: usize| {
        j < n
            && read[i] == reference[j]
            && (i + 1 >= n || j + 1 >= n || read[i + 1] == reference[j + 1])
    };
    while i < n && j < n {
        if read[i] == reference[j] {
            i += 1;
            j += 1;
        } else if let Some(k) = (1..=3).find(|&k| matches_at(i, j + k)) {
            lost += k;
            j += k;
            first_at.get_or_insert(i);
        } else if j > 0 && read[i] == reference[j - 1] {
            repeated += 1;
            i += 1;
            first_at.get_or_insert(i - 1);
        } else {
            let first_difference = reference
                .iter()
                .zip(read)
                .position(|(a, b)| a != b)
                .unwrap_or(0);
            let differing = reference.iter().zip(read).filter(|(a, b)| a != b).count();
            let mut offsets = 0u16;
            for d in -4isize..=4 {
                let q = first_difference as isize + d;
                if q >= 0 && (q as usize) < n && reference[q as usize] == read[first_difference] {
                    offsets |= 1 << (d + 4);
                }
            }
            return Kind::Other {
                first_difference,
                differing,
                offsets,
            };
        }
    }
    Kind::Shifted {
        lost,
        repeated,
        first_at: first_at.unwrap_or(i),
    }
}

fn read(i2c: &mut I2c<'_, Blocking>, buf: &mut [u8]) -> Result<(), Error> {
    if PREFIX.is_empty() {
        i2c.read(ADDRESS, buf)
    } else {
        i2c.write_read(ADDRESS, PREFIX, buf)
    }
}
