//! Blinks the LED on a Pico board
//!
//! This will blink an LED attached to GP25, which is the pin the Pico uses for the on-board LED.
#![no_std]
#![no_main]

use core::f32;

use bsp::entry;
use defmt::*;
use defmt_rtt as _;
use fugit::RateExtU32;
use panic_probe as _;
use usb_device::{class_prelude::*, prelude::*};
use usbd_hid::{
    descriptor::{generator_prelude::*, MouseReport},
    hid_class::HIDClass,
};

// Provide an alias for our BSP so we can switch targets quickly.
// Uncomment the BSP you included in Cargo.toml, the rest of the code does not need to change.
use rp_pico::{self as bsp, hal::i2c};
// use sparkfun_pro_micro_rp2040 as bsp;

use bsp::hal::{
    clocks::{init_clocks_and_plls, Clock},
    pac,
    sio::Sio,
    watchdog::Watchdog,
};

pub mod mpu6886 {

    use embedded_hal::i2c::I2c;
    const REG_SMPLAT_DIV: u8 = 0x19;
    const REG_CONFIG: u8 = 0x1A;
    const REG_GYRO_CONFIG: u8 = 0x1B;
    const REG_ACCEL_CONFIG: u8 = 0x1C;
    const REG_ACCEL_CONFIG2: u8 = 0x1D;
    const REG_PWR_MGMT_1: u8 = 0x6B;
    const REG_PWR_MGMT_2: u8 = 0x6C;
    const REG_WHO_AM_I: u8 = 0x75;

    const REG_ACCEL_XOUT_H: u8 = 0x3B;
    const REG_TEMP_H: u8 = 0x41;
    const REG_GYRO_X_HIGH: u8 = 0x43;

    #[derive(Debug, Clone, Copy)]
    pub enum AccelScale {
        G2,
        G4,
        G8,
        G16,
    }

    impl AccelScale {
        const fn reg_bits(self) -> u8 {
            match self {
                AccelScale::G2 => 0b00 << 3,
                AccelScale::G4 => 0b01 << 3,
                AccelScale::G8 => 0b10 << 3,
                AccelScale::G16 => 0b11 << 3,
            }
        }
        const fn lsb_per_g(self) -> f32 {
            match self {
                AccelScale::G2 => 16_384.0,
                AccelScale::G4 => 8_192.0,
                AccelScale::G8 => 4_096.0,
                AccelScale::G16 => 2_048.0,
            }
        }
        const fn raw_to_g(self, raw: i16) -> f32 {
            raw as f32 / self.lsb_per_g()
        }
    }
    #[derive(Debug, Clone, Copy)]
    pub enum GyroScale {
        Dps250,
        Dps500,
        Dps1000,
        Dps2000,
    }

    impl GyroScale {
        const fn reg_bits(self) -> u8 {
            match self {
                GyroScale::Dps250 => 0b00 << 3,
                GyroScale::Dps500 => 0b01 << 3,
                GyroScale::Dps1000 => 0b10 << 3,
                GyroScale::Dps2000 => 0b11 << 3,
            }
        }

        const fn lsb_per_dps(self) -> f32 {
            match self {
                GyroScale::Dps250 => 131.0,
                GyroScale::Dps500 => 65.5,
                GyroScale::Dps1000 => 32.8,
                GyroScale::Dps2000 => 16.4,
            }
        }

        const fn raw_to_dps(self, raw: i16) -> f32 {
            raw as f32 / self.lsb_per_dps()
        }
    }
    #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
    pub struct RawVec3 {
        pub x: i16,
        pub y: i16,
        pub z: i16,
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
    pub struct RawSample {
        pub accel: RawVec3,
        pub temperature: i16,
        pub gyro: RawVec3,
    }
    #[derive(Debug, Clone, Copy, PartialEq, PartialOrd, Default)]
    pub struct Vec3f {
        pub x: f32,
        pub y: f32,
        pub z: f32,
    }

    #[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
    pub struct Sample {
        pub accel_g: Vec3f,
        pub temperature_c: f32,
        pub gyro_dps: Vec3f,
    }

    #[derive(Clone, Copy, Debug)]
    pub enum Error<E> {
        UnexpectedWhoAmI(u8),
        Io(E),
    }

    impl<E> From<E> for Error<E> {
        fn from(value: E) -> Self {
            Self::Io(value)
        }
    }

    #[derive(Debug)]
    pub struct Mpu6886<Addr, I2C> {
        i2c: I2C,
        addr: Addr,
        accel_scale: AccelScale,
        gyro_scale: GyroScale,
    }

    impl<Addr, I2C> Mpu6886<Addr, I2C>
    where
        Addr: embedded_hal::i2c::AddressMode + Copy,
        I2C: I2c<Addr>,
    {
        pub const fn new(i2c: I2C, addr: Addr) -> Self {
            Self {
                i2c,
                addr,
                accel_scale: AccelScale::G4,
                gyro_scale: GyroScale::Dps500,
            }
        }

        pub fn init<D>(&mut self, delay: &mut D) -> Result<(), Error<I2C::Error>>
        where
            D: embedded_hal::delay::DelayNs,
        {
            // check identity
            let mut identity = [0u8];
            self.read(REG_WHO_AM_I, &mut identity)?;

            if identity[0] != 0x19 {
                return Err(Error::UnexpectedWhoAmI(identity[0]));
            }

            //  device reset
            self.write(REG_PWR_MGMT_1, 0x80)?;
            delay.delay_ms(100);

            // select clock
            self.write(REG_PWR_MGMT_1, 0x01)?;

            // enable accel/gyro all axis
            self.write(REG_PWR_MGMT_2, 0x00)?;

            self.write(REG_CONFIG, 0x01)?;
            self.write(REG_SMPLAT_DIV, 0x09)?;
            self.write(REG_ACCEL_CONFIG2, 0x02)?;

            // apply scale
            self.apply_scale().map_err(Error::Io)?;

            delay.delay_ms(100);
            defmt::info!(
    "CONFIG={=u8:#04x}, SMPLRT_DIV={=u8:#04x}, ACCEL_CONFIG={=u8:#04x}, ACCEL_CONFIG2={=u8:#04x}, GYRO_CONFIG={=u8:#04x}, PWR1={=u8:#04x}",
    self.read_reg(0x1A).unwrap(),
    self.read_reg(0x19).unwrap(),
    self.read_reg(0x1C).unwrap(),
    self.read_reg(0x1D).unwrap(),
    self.read_reg(0x1B).unwrap(),
    self.read_reg(0x6B).unwrap(),
);
            Ok(())
        }

        pub fn configure_scale(&mut self, accel_scale: AccelScale, gyro_scale: GyroScale) {
            self.gyro_scale = gyro_scale;
            self.accel_scale = accel_scale;
        }

        pub fn apply_scale(&mut self) -> Result<(), I2C::Error> {
            self.write(REG_ACCEL_CONFIG, self.accel_scale.reg_bits())?;
            self.write(REG_GYRO_CONFIG, self.gyro_scale.reg_bits())?;
            Ok(())
        }

        pub fn read_accel_raw(&mut self) -> Result<RawVec3, I2C::Error> {
            let mut buf = [0u8; 6];
            self.read(REG_ACCEL_XOUT_H, &mut buf)?;
            let accel_x = i16::from_be_bytes([buf[0], buf[1]]);
            let accel_y = i16::from_be_bytes([buf[2], buf[3]]);
            let accel_z = i16::from_be_bytes([buf[4], buf[5]]);
            Ok(RawVec3 {
                x: accel_x,
                y: accel_y,
                z: accel_z,
            })
        }

        pub fn read_temp_raw(&mut self) -> Result<i16, I2C::Error> {
            let mut buf = [0u8; 2];
            self.read(REG_TEMP_H, &mut buf)?;
            let temp = i16::from_be_bytes(buf);
            Ok(temp)
        }

        pub fn read_gyro_raw(&mut self) -> Result<RawVec3, I2C::Error> {
            let mut buf = [0u8; 6];
            self.read(REG_GYRO_X_HIGH, &mut buf)?;
            let gyro_x = i16::from_be_bytes([buf[0], buf[1]]);
            let gyro_y = i16::from_be_bytes([buf[2], buf[3]]);
            let gyro_z = i16::from_be_bytes([buf[4], buf[5]]);
            Ok(RawVec3 {
                x: gyro_x,
                y: gyro_y,
                z: gyro_z,
            })
        }

        pub fn read_raw_sample(&mut self) -> Result<RawSample, I2C::Error> {
            let mut buf = [0u8; 14];
            self.read(REG_ACCEL_XOUT_H, &mut buf)?;
            let accel_x = i16::from_be_bytes([buf[0], buf[1]]);
            let accel_y = i16::from_be_bytes([buf[2], buf[3]]);
            let accel_z = i16::from_be_bytes([buf[4], buf[5]]);
            let accel_raw = RawVec3 {
                x: accel_x,
                y: accel_y,
                z: accel_z,
            };

            let temp = i16::from_be_bytes([buf[6], buf[7]]);
            let gyro_x = i16::from_be_bytes([buf[8], buf[9]]);
            let gyro_y = i16::from_be_bytes([buf[10], buf[11]]);
            let gyro_z = i16::from_be_bytes([buf[12], buf[13]]);
            let gyro_raw = RawVec3 {
                x: gyro_x,
                y: gyro_y,
                z: gyro_z,
            };

            Ok(RawSample {
                accel: accel_raw,
                temperature: temp,
                gyro: gyro_raw,
            })
        }

        pub fn read_sample(&mut self) -> Result<Sample, I2C::Error> {
            let raw = self.read_raw_sample()?;

            let accel_g = Vec3f {
                x: self.accel_scale.raw_to_g(raw.accel.x),
                y: self.accel_scale.raw_to_g(raw.accel.y),
                z: self.accel_scale.raw_to_g(raw.accel.z),
            };

            let gyro_dps = Vec3f {
                x: self.gyro_scale.raw_to_dps(raw.gyro.x),
                y: self.gyro_scale.raw_to_dps(raw.gyro.y),
                z: self.gyro_scale.raw_to_dps(raw.gyro.z),
            };

            let temperature_c = raw.temperature as f32 / 326.8 + 25.0;

            Ok(Sample {
                accel_g,
                gyro_dps,
                temperature_c,
            })
        }

        pub fn release(self) -> (Addr, I2C) {
            (self.addr, self.i2c)
        }

        fn write(&mut self, register: u8, val: u8) -> Result<(), I2C::Error> {
            self.i2c.write(self.addr, &[register, val])?;
            Ok(())
        }

        fn read(&mut self, register: u8, buf: &mut [u8]) -> Result<(), I2C::Error> {
            self.i2c.write_read(self.addr, &[register], buf)?;
            Ok(())
        }

        fn read_reg(&mut self, register: u8) -> Result<u8, I2C::Error> {
            let mut buf = [0u8; 1];
            self.read(register, &mut buf)?;
            Ok(buf[0])
        }
    }
}

trait Imu6Axis {
    type Error: core::fmt::Debug;
    fn sample(&mut self) -> Result<(mpu6886::Vec3f, mpu6886::Vec3f), Self::Error>;
}

impl<Addr, I2C> Imu6Axis for mpu6886::Mpu6886<Addr, I2C>
where
    Addr: embedded_hal::i2c::AddressMode + Copy,
    I2C: embedded_hal::i2c::I2c<Addr>,
{
    type Error = I2C::Error;

    fn sample(&mut self) -> Result<(mpu6886::Vec3f, mpu6886::Vec3f), Self::Error> {
        let s = self.read_sample()?;
        Ok((s.accel_g, s.gyro_dps))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct Attitude {
    /// X軸回り [rad]
    roll_rad: f32,
    /// Y軸回り [rad]
    pitch_rad: f32,
    /// Z軸回り [rad]
    ///
    /// 6軸IMUだけでは絶対方位で補正できない。
    yaw_rad: f32,
}

impl Attitude {
    const DEG_TO_RAD: f32 = f32::consts::PI / 180.0;
}

#[derive(Debug)]
struct ComplementaryFilter {
    attitude: Attitude,
    gyro_bias: mpu6886::Vec3f,
}

impl ComplementaryFilter {
    const TAU_S: f32 = 0.5;

    const ACCEL_MIN_G: f32 = 0.75;
    const ACCEL_MAX_G: f32 = 1.25;
    pub fn new<D, Imu>(delay: &mut D, imu: &mut Imu) -> Result<Self, Imu::Error>
    where
        D: embedded_hal::delay::DelayNs,
        Imu: Imu6Axis,
    {
        const NUM_SAMPLE: usize = 50;
        const INTERVAL: u32 = 10;
        let mut accel_sum = mpu6886::Vec3f::default();
        let mut gyro_sum = mpu6886::Vec3f::default();
        for _ in 0..NUM_SAMPLE {
            let (accel, gyro) = imu.sample()?;
            accel_sum.x += accel.x;
            accel_sum.y += accel.y;
            accel_sum.z += accel.z;
            gyro_sum.x += gyro.x;
            gyro_sum.y += gyro.y;
            gyro_sum.z += gyro.z;
            delay.delay_ms(INTERVAL);
        }

        let n = NUM_SAMPLE as f32;
        let accel_avg = mpu6886::Vec3f {
            x: accel_sum.x / n,
            y: accel_sum.y / n,
            z: accel_sum.z / n,
        };
        let gyro_bias = mpu6886::Vec3f {
            x: gyro_sum.x / n,
            y: gyro_sum.y / n,
            z: gyro_sum.z / n,
        };

        let accel_roll_rad = libm::atan2f(accel_avg.y, accel_avg.z);
        let sq = libm::sqrtf(accel_avg.y * accel_avg.y + accel_avg.z * accel_avg.z);
        let accel_pitch_rad = libm::atan2f(-accel_avg.x, sq);

        Ok(Self {
            gyro_bias,
            attitude: Attitude {
                roll_rad: accel_roll_rad,
                pitch_rad: accel_pitch_rad,
                ..Default::default()
            },
        })
    }

    pub fn update(&mut self, dt_s: f32, sample: (mpu6886::Vec3f, mpu6886::Vec3f)) -> Attitude {
        let (accel_g, gyro_dps) = sample;
        let accel_roll_rad = libm::atan2f(accel_g.y, accel_g.z);
        let sq = libm::sqrtf(accel_g.y * accel_g.y + accel_g.z * accel_g.z);
        let accel_pitch_rad = libm::atan2f(-accel_g.x, sq);

        let dt_s = if dt_s.is_finite() && dt_s.is_sign_positive() {
            dt_s
        } else {
            0.0
        };

        // gyro[dps] -> angular velocity[rad/s]
        let gyro_x_rad_s = (gyro_dps.x - self.gyro_bias.x) * Attitude::DEG_TO_RAD;
        let gyro_y_rad_s = (gyro_dps.y - self.gyro_bias.y) * Attitude::DEG_TO_RAD;
        let gyro_z_rad_s = (gyro_dps.z - self.gyro_bias.z) * Attitude::DEG_TO_RAD;

        self.attitude.roll_rad += gyro_x_rad_s * dt_s;
        self.attitude.pitch_rad += gyro_y_rad_s * dt_s;
        self.attitude.yaw_rad += gyro_z_rad_s * dt_s;

        let accel_norm_g =
            libm::sqrtf(accel_g.x * accel_g.x + accel_g.y * accel_g.y + accel_g.z * accel_g.z);
        if accel_norm_g >= Self::ACCEL_MIN_G && accel_norm_g <= Self::ACCEL_MAX_G {
            let alpha = Self::TAU_S / (Self::TAU_S + dt_s);
            self.attitude.roll_rad =
                Self::blend_angle(self.attitude.roll_rad, accel_roll_rad, alpha);

            self.attitude.pitch_rad =
                Self::blend_angle(self.attitude.pitch_rad, accel_pitch_rad, alpha);
            self.attitude.yaw_rad = Self::wrap_pi(self.attitude.yaw_rad);
        }

        self.attitude.clone()
    }

    const TAU: f32 = core::f32::consts::PI * 2.0;

    fn wrap_pi(mut angle: f32) -> f32 {
        while angle > f32::consts::PI {
            angle -= Self::TAU;
        }
        while angle < -f32::consts::PI {
            angle += Self::TAU;
        }
        angle
    }

    fn blend_angle(current: f32, target: f32, alpha: f32) -> f32 {
        let delta = Self::wrap_pi(target - current);
        Self::wrap_pi(current + (1.0 - alpha) * delta)
    }
}

static mut USB_ALLOCATOR: Option<UsbBusAllocator<bsp::hal::usb::UsbBus>> = None;

#[entry]
fn main() -> ! {
    info!("Program start");
    let mut pac = pac::Peripherals::take().unwrap();
    let mut _core = pac::CorePeripherals::take().unwrap();
    let mut watchdog = Watchdog::new(pac.WATCHDOG);
    let sio = Sio::new(pac.SIO);

    // External high-speed crystal on the pico board is 12Mhz
    let external_xtal_freq_hz = 12_000_000u32;
    let clocks = init_clocks_and_plls(
        external_xtal_freq_hz,
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut pac.RESETS,
        &mut watchdog,
    )
    .ok()
    .unwrap();

    let mut timer = bsp::hal::timer::Timer::new(pac.TIMER, &mut pac.RESETS, &clocks);

    let usb_allocator = unsafe {
        let bus = UsbBusAllocator::new(bsp::hal::usb::UsbBus::new(
            pac.USBCTRL_REGS,
            pac.USBCTRL_DPRAM,
            clocks.usb_clock,
            true,
            &mut pac.RESETS,
        ));
        USB_ALLOCATOR = Some(bus);
        USB_ALLOCATOR.as_ref().unwrap()
    };
    let mut hid_class = HIDClass::new(usb_allocator, MouseReport::desc(), 60);
    let mut usb_bus = UsbDeviceBuilder::new(usb_allocator, UsbVidPid(0x16c0, 0x001))
        .strings(&[StringDescriptors::default()
            .manufacturer("tunamaguro")
            .product("Gyro mouse")
            .serial_number("TEST")])
        .unwrap()
        .build();

    let pins = bsp::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );

    let i2c = i2c::I2C::i2c1(
        pac.I2C1,
        pins.gpio26.reconfigure(),
        pins.gpio27.reconfigure(),
        100.kHz(),
        &mut pac.RESETS,
        clocks.system_clock.freq(),
    );

    let mut mpu = mpu6886::Mpu6886::new(i2c, 0x68_u8);
    info!("init mpu6886");
    if let Err(e) = mpu.init(&mut timer) {
        error!("mpu6886 initialization failed. {:?}", Debug2Format(&e));
    }

    let mut comp_filter = ComplementaryFilter::new(&mut timer, &mut mpu).unwrap();
    let mut last_us = timer.get_counter().duration_since_epoch().ticks();
    loop {
        usb_bus.poll(&mut [&mut hid_class]);

        let now_us = timer.get_counter().duration_since_epoch().ticks();
        let dt_us = now_us.saturating_sub(last_us);

        if dt_us > 10000 {
            last_us = now_us;
            let dt_s = dt_us as f32 * 1.0e-6;

            match mpu.sample() {
                Ok(sample) => {
                    let attitude = comp_filter.update(dt_s, sample);
                    info!(
                        "attitude rad: roll={=f32}, pitch={=f32}, yaw={=f32}, dt_us={=u64}",
                        attitude.roll_rad, attitude.pitch_rad, attitude.yaw_rad, dt_us,
                    );

                    const GAIN: f32 = 10.0;

                    let report = MouseReport {
                        buttons: 0,
                        x: (attitude.pitch_rad * GAIN) as i8,
                        y: (attitude.roll_rad * GAIN) as i8,
                        wheel: 0,
                        pan: 0,
                    };
                    let _res = hid_class.push_input(&report).inspect_err(|e| match e {
                        UsbError::WouldBlock => {}
                        e => {
                            error!("hid push_input failed: {:?}", defmt::Debug2Format(&e));
                        }
                    });
                }
                Err(err) => {
                    error!("mpu6886 read failed, ({})", defmt::Debug2Format(&err));
                }
            }
        }
    }
}

// End of file
