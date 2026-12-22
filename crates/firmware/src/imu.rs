//! The MPU-6050 on I2C2: bus recovery, driver and the 200 Hz sampling task.

use defmt::{info, warn};
use embassy_stm32::Peri;
use embassy_stm32::gpio::{Level, OutputOpenDrain, Speed};
use embassy_stm32::i2c::{self, I2c, Master};
use embassy_stm32::mode::Async;
use embassy_stm32::peripherals::{DMA1_CH2, DMA1_CH7, I2C2, PB10, PB11};
use embassy_stm32::time::Hertz;
use embassy_time::{Duration, Instant, Ticker, Timer, block_for, with_timeout};
use r550_core::attitude::Attitude;
use r550_core::imu::{GyroCalibrator, RawImu};

use crate::board::Irqs;
use crate::state::{CALIBRATE, IMU, ImuSnapshot};

const ADDRESS: u8 = 0x68;
const WHO_AM_I: u8 = 0x68;
const REG_SAMPLE_RATE_DIV: u8 = 0x19;
const REG_CONFIG: u8 = 0x1A;
const REG_GYRO_CONFIG: u8 = 0x1B;
const REG_ACCEL_CONFIG: u8 = 0x1C;
const REG_INT_ENABLE: u8 = 0x38;
const REG_ACCEL_XOUT_H: u8 = 0x3B;
const REG_PWR_MGMT_1: u8 = 0x6B;
const REG_PWR_MGMT_2: u8 = 0x6C;
const REG_WHO_AM_I: u8 = 0x75;
/// The 10 kOhm pull-ups on the board are too weak for 400 kHz.
const BUS_FREQUENCY: Hertz = Hertz(200_000);
const TRANSFER_TIMEOUT: Duration = Duration::from_millis(5);
const SAMPLE_PERIOD: Duration = Duration::from_millis(5);
const MAX_READ_ERRORS: u8 = 10;

#[derive(Clone, Copy, defmt::Format)]
pub enum Error {
    Bus(i2c::Error),
    Timeout,
    WrongId(u8),
}

pub struct Mpu6050<'d> {
    i2c: I2c<'d, Async, Master>,
}

impl<'d> Mpu6050<'d> {
    pub fn new(
        i2c: Peri<'d, I2C2>,
        mut scl: Peri<'d, PB10>,
        mut sda: Peri<'d, PB11>,
        tx_dma: Peri<'d, DMA1_CH7>,
        rx_dma: Peri<'d, DMA1_CH2>,
    ) -> Self {
        recover_bus(scl.reborrow(), sda.reborrow());
        let mut config = i2c::Config::default();
        config.frequency = BUS_FREQUENCY;
        config.scl_pullup = true;
        config.sda_pullup = true;
        Self {
            i2c: I2c::new(i2c, scl, sda, tx_dma, rx_dma, Irqs, config),
        }
    }

    /// Resets the sensor and configures 200 Hz, 44 Hz filtering, +/-500 deg/s and +/-2 g.
    pub async fn init(&mut self) -> Result<(), Error> {
        self.write(REG_PWR_MGMT_1, 0x80).await?;
        Timer::after_millis(100).await;
        self.write(REG_PWR_MGMT_1, 0x01).await?;
        Timer::after_millis(10).await;
        let mut id = [0];
        self.read_registers(REG_WHO_AM_I, &mut id).await?;
        if id[0] != WHO_AM_I {
            return Err(Error::WrongId(id[0]));
        }
        for (register, value) in [
            (REG_PWR_MGMT_2, 0x00),
            (REG_SAMPLE_RATE_DIV, 4),
            (REG_CONFIG, 3),
            (REG_GYRO_CONFIG, 0x08),
            (REG_ACCEL_CONFIG, 0x00),
            (REG_INT_ENABLE, 0x00),
        ] {
            self.write(register, value).await?;
        }
        Ok(())
    }

    pub async fn read(&mut self) -> Result<RawImu, Error> {
        let mut registers = [0; 14];
        self.read_registers(REG_ACCEL_XOUT_H, &mut registers)
            .await?;
        Ok(RawImu::from_registers(&registers))
    }

    async fn write(&mut self, register: u8, value: u8) -> Result<(), Error> {
        with_timeout(
            TRANSFER_TIMEOUT,
            self.i2c.write(ADDRESS, &[register, value]),
        )
        .await
        .map_err(|_| Error::Timeout)?
        .map_err(Error::Bus)
    }

    async fn read_registers(&mut self, first: u8, buffer: &mut [u8]) -> Result<(), Error> {
        with_timeout(
            TRANSFER_TIMEOUT,
            self.i2c.write_read(ADDRESS, &[first], buffer),
        )
        .await
        .map_err(|_| Error::Timeout)?
        .map_err(Error::Bus)
    }
}

/// A reset during a read leaves the sensor in the middle of a transfer. Nine clocks with SDA
/// released end the byte without an acknowledge, and a STOP returns the sensor to idle.
fn recover_bus(scl: Peri<'_, PB10>, sda: Peri<'_, PB11>) {
    let half_period = Duration::from_micros(5);
    let mut scl = OutputOpenDrain::new(scl, Level::High, Speed::Medium);
    let mut sda = OutputOpenDrain::new(sda, Level::High, Speed::Medium);
    for _ in 0..9 {
        scl.set_low();
        block_for(half_period);
        scl.set_high();
        block_for(half_period);
    }
    scl.set_low();
    sda.set_low();
    block_for(half_period);
    scl.set_high();
    block_for(half_period);
    sda.set_high();
    block_for(half_period);
}

/// Calibrates the gyro at boot and on request, then tracks the attitude.
#[embassy_executor::task]
pub async fn imu_task(mut imu: Mpu6050<'static>) {
    let mut calibrator = GyroCalibrator::new();
    let mut attitude = Attitude::new();
    let mut bias = None;
    let mut calibrating = true;
    let mut snapshot = IMU.get();
    let mut failing = false;
    loop {
        if let Err(error) = imu.init().await {
            if !failing {
                warn!("IMU init failed: {}", error);
                failing = true;
            }
            publish_fault(&mut snapshot);
            Timer::after_secs(1).await;
            continue;
        }
        failing = false;

        let mut errors = 0;
        let mut ticker = Ticker::every(SAMPLE_PERIOD);
        let mut last = Instant::now();
        while errors < MAX_READ_ERRORS {
            ticker.next().await;
            if CALIBRATE.try_take().is_some() {
                calibrating = true;
                calibrator = GyroCalibrator::new();
            }
            let sample = match imu.read().await {
                Ok(sample) => sample,
                Err(error) => {
                    errors += 1;
                    if errors == MAX_READ_ERRORS {
                        warn!("IMU read failed: {}", error);
                        publish_fault(&mut snapshot);
                        Timer::after_secs(1).await;
                    }
                    continue;
                }
            };
            errors = 0;
            if calibrating && let Some(new_bias) = calibrator.push(&sample) {
                info!("gyro calibrated");
                bias = Some(new_bias);
                calibrating = false;
            }

            let now = Instant::now();
            let dt_s = (now - last).as_micros() as f32 / 1_000_000.0;
            last = now;
            let mut gyro_rad_s = sample.gyro_rad_s();
            let accel_m_s2 = sample.accel_m_s2();
            if let Some(bias) = bias {
                for (rate, bias) in gyro_rad_s.iter_mut().zip(bias) {
                    *rate -= bias;
                }
                attitude.update(gyro_rad_s, accel_m_s2, dt_s);
            }
            snapshot = ImuSnapshot {
                calibrating,
                fault: false,
                gyro_rad_s,
                accel_m_s2,
                quaternion: attitude.quaternion(),
            };
            IMU.set(snapshot);
        }
    }
}

/// An IMU fault does not block driving, so it also ends the calibration hold.
fn publish_fault(snapshot: &mut ImuSnapshot) {
    snapshot.fault = true;
    snapshot.calibrating = false;
    IMU.set(*snapshot);
}
