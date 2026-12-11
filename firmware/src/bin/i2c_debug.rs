//! Crude bench test for the WSEN-PDUS pressure sensor on the fin board.
//!
//! Flash with: cargo run --bin i2c_debug
//!
//! Scans I2C1 (PB6 = SCL, PB7 = SDA) once, then reads the sensor at 0x78
//! every 200 ms and prints raw and converted values over defmt/RTT.
//! No CAN, no LEDs, no watchdog.

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_stm32::dma::NoDma;
use embassy_stm32::i2c::{self, I2c};
use embassy_stm32::peripherals::I2C1;
use embassy_stm32::time::Hertz;
use embassy_stm32::Config;
use embassy_time::{block_for, Duration};

use {defmt_rtt as _, panic_probe as _};

embassy_stm32::bind_interrupts!(struct Irqs {
    I2C1_EV => i2c::EventInterruptHandler<I2C1>;
    I2C1_ER => i2c::ErrorInterruptHandler<I2C1>;
});

const SENSOR_ADDR: u8 = 0x78;

// WSEN-PDUS 2513130810301: 0..100 kPa.
// For 2513130810402 use P_MIN_KPA = -100.0, P_MAX_KPA = 1000.0.
const P_MIN_KPA: f32 = 0.0;
const P_MAX_KPA: f32 = 100.0;

// Raw output spans 10 %..90 % of the 15-bit range (from Würth's sensor SDK).
const P_RAW_MIN: f32 = 3277.0;
const P_RAW_SPAN: f32 = 26214.0;
const T_RAW_OFFSET: f32 = 8192.0;
const T_DEG_PER_LSB: f32 = 4.272e-3; // datasheet SENT

/// embassy-stm32 0.1's I2C v1 driver returns Nack without sending STOP, which
/// leaves the peripheral as bus master holding SCL low. Send the STOP ourselves.
fn release_bus() {
    let regs = embassy_stm32::pac::I2C1;
    regs.cr1().modify(|w| w.set_stop(true));
    let mut spins = 0u32;
    while regs.sr2().read().busy() && spins < 100_000 {
        spins += 1;
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = Config::default();
    config.rcc.hse = Some(Hertz::mhz(8));
    config.rcc.sys_ck = Some(Hertz::mhz(72));
    config.rcc.hclk = Some(Hertz::mhz(72));
    config.rcc.pclk1 = Some(Hertz::mhz(36));
    config.rcc.pclk2 = Some(Hertz::mhz(72));
    let p = embassy_stm32::init(config);

    defmt::info!("i2c_debug startup");

    let mut i2c = I2c::new(
        p.I2C1,
        p.PB6,
        p.PB7,
        Irqs,
        NoDma,
        NoDma,
        Hertz::khz(10),
        Default::default(),
    );

    // Bus scan: a 1-byte read gets ACKed only by a present device.
    let mut found = 0;
    let mut byte = [0u8; 1];
    for addr in 0x01..=0x7Fu8 {
        if i2c.blocking_read(addr, &mut byte).is_ok() {
            defmt::info!("scan: device at {=u8:#04x}", addr);
            found += 1;
        } else {
            release_bus();
        }
    }
    if found == 0 {
        defmt::warn!("scan: no devices found (check wiring, pull-ups, sensor power)");
    }

    let mut buf = [0u8; 4];
    loop {
        match i2c.blocking_read(SENSOR_ADDR, &mut buf) {
            Ok(()) => {
                let p_raw = (u16::from(buf[0] & 0x7F) << 8) | u16::from(buf[1]);
                let t_raw = (u16::from(buf[2]) << 8) | u16::from(buf[3]);

                let kpa = (p_raw as f32 - P_RAW_MIN) * (P_MAX_KPA - P_MIN_KPA) / P_RAW_SPAN + P_MIN_KPA;
                let deg_c = (t_raw as f32 - T_RAW_OFFSET) * T_DEG_PER_LSB;

                defmt::info!(
                    "raw {=[u8]:02x}  p_raw={=u16} t_raw={=u16}  p={=f32} kPa  t={=f32} C",
                    buf, p_raw, t_raw, kpa, deg_c
                );
            }
            Err(e) => {
                defmt::error!("read 0x78 failed: {}", defmt::Debug2Format(&e));
                release_bus();
            }
        }

        // Busy-wait instead of Timer::after: the core never enters WFE sleep,
        // which keeps SWD attach reliable on this board.
        block_for(Duration::from_millis(200));
    }
}
