// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! The STM32G5 boards: FDCAN, driven by `can-hal-fdcan`, whose registers and
//! message RAM are laid out as on the STM32G4.

use can_hal::SamplePoint;
use can_hal_fdcan::{BitTiming, Can, Config, Peripheral, State};
use embassy_stm32::Peri;
use embassy_stm32::gpio::{Flex, Level, Output, Speed};
use embassy_stm32::interrupt::typelevel::{FDCAN1_IT0, Handler, Interrupt};
use embassy_stm32::peripherals::{FDCAN1, USB};
use embassy_stm32::rcc::{self, AHBPrescaler, Hsi48Config, Pll, PllDiv, PllMul, PllPreDiv, PllSource, Sysclk};
use embassy_stm32::usb;

use super::{CAN_EVENTS, EmbassyClock, Led, Leds};

/// The start of system memory, where the ROM bootloader is (RM0514, table
/// 74). Not yet tried as the bootloader's entry: the boards so far have a
/// debug probe and are flashed through it.
pub const BOOTLOADER: usize = 0x0BF8_0000;

/// FDCAN1's kernel clock: PLL1 Q, 80 MHz.
pub const CAN_CLOCK_HZ: u32 = 80_000_000;

/// The USB product string: the G4's, as the CAN controller is the same.
pub const PRODUCT: &str = "ferrocan gs_usb adapter (FDCAN)";

/// The CAN channel, as this firmware makes it.
pub type CanChannel = Can<EmbassyClock, CAN_EVENTS>;

/// The CAN channel's shared state.
pub static CAN_STATE: State<EmbassyClock, CAN_EVENTS> = State::new();

/// FDCAN1's interrupt line 0, where the channel routes all its interrupts.
pub struct CanInterrupt;

impl Handler<FDCAN1_IT0> for CanInterrupt {
    unsafe fn on_interrupt() {
        CAN_STATE.on_interrupt();
    }
}

embassy_stm32::bind_interrupts!(struct Irqs {
    FDCAN1_IT0 => CanInterrupt;
    USB_DRD_FS => usb::InterruptHandler<USB>;
});

/// The board's peripherals, as the firmware uses them.
pub struct Board {
    /// The LEDs.
    pub leds: Leds,
    /// The CAN channel, stopped, its interrupt unmasked.
    pub can: CanChannel,
    /// The USB device controller, on PA11 and PA12.
    pub usb: usb::Driver<'static, USB>,
    /// Held so that nothing else takes the controller or its pins, which
    /// return to analog when dropped: FDCAN1, its RX and TX pins, and the
    /// transceiver's standby pin, held low.
    _can_parts: (Peri<'static, FDCAN1>, (Flex<'static>, Flex<'static>), Output<'static>),
}

impl Board {
    /// Set up the clocks and take the pins.
    ///
    /// The 64 MHz internal oscillator drives PLL1 (/4, x20: 320 MHz): 160 MHz
    /// for the system, and 80 MHz for FDCAN, as on the G4, whose bit timings
    /// then divide evenly from 125 kbit/s to 8 Mbit/s. USB runs from the
    /// 48 MHz internal oscillator, trimmed from its start-of-frame packets.
    #[must_use]
    pub fn init() -> Self {
        let mut config = embassy_stm32::Config::default();
        config.rcc.pll1 = Some(Pll {
            source: PllSource::Hsi,
            prediv: PllPreDiv::Div4,
            mul: PllMul::Mul20,
            divp: Some(PllDiv::Div2),
            divq: Some(PllDiv::Div4),
            divr: None,
        });
        config.rcc.sys = Sysclk::Pll1P;
        // Embassy's default halves the system clock for the core and buses.
        config.rcc.ahb_pre = AHBPrescaler::Div1;
        config.rcc.hsi48 = Some(Hsi48Config { sync_from_usb: true });
        config.rcc.mux.usbsel = rcc::mux::Usbsel::Hsi48;
        config.rcc.mux.fdcansel = rcc::mux::Fdcansel::Pll1Q;
        let p = embassy_stm32::init(config);

        Self::take(p)
    }

    /// NUCLEO-G564RE (MB2067, ST's UM3659): user LED LD1 on PG3, lit high;
    /// USB on CN13 (PA11, PA12); FDCAN1 on PB12 (RX) and PB13 (TX) to the
    /// on-board transceiver, whose standby pin is PB5 (low for normal
    /// operation), and on to CN18 (CANH, CANL and ground; 120 Ω by JP6).
    #[cfg(feature = "nucleo-g564re")]
    fn take(p: embassy_stm32::Peripherals) -> Self {
        use embassy_stm32::gpio::{AfType, OutputType, Pull};

        // FDCAN1 on alternate function 13. RX has no pull: the transceiver
        // drives it.
        let mut rx = Flex::new(p.PB12);
        let mut tx = Flex::new(p.PB13);
        rx.set_as_af_unchecked(13, AfType::input(Pull::None));
        tx.set_as_af_unchecked(13, AfType::output(OutputType::PushPull, Speed::VeryHigh));
        let standby = Output::new(p.PB5, Level::Low, Speed::Low);
        Self {
            leds: Leds {
                rx: Led::new(Output::new(p.PG3, Level::Low, Speed::Low), Level::High),
                tx: None,
            },
            can: channel(),
            usb: usb::Driver::new(p.USB, p.PA12, p.PA11, Irqs),
            _can_parts: (p.FDCAN1, (rx, tx), standby),
        }
    }
}

/// Turns FDCAN1's clock on and makes the channel, stopped until the host
/// starts it, its interrupt unmasked.
fn channel() -> CanChannel {
    rcc::enable_and_reset::<FDCAN1>();
    // SAFETY: FDCAN1's registers and message RAM; the board holds the
    // controller, so nothing else uses it.
    let peripheral = unsafe { Peripheral::new(embassy_stm32::pac::FDCAN1.as_ptr() as usize, embassy_stm32::pac::FDCANRAM1.as_ptr() as usize) };
    let timing = BitTiming::solve_nominal(CAN_CLOCK_HZ, 500_000, SamplePoint::from_per_mille(875)).expect("500 kbit/s from 80 MHz");
    let can = Can::new(peripheral, &CAN_STATE, Config::new(timing)).expect("the controller enters initialisation");
    FDCAN1_IT0::unpend();
    // SAFETY: the handler only touches CAN_STATE, which is ready now that
    // the channel is made.
    unsafe { FDCAN1_IT0::enable() };
    can
}

/// Resets FDCAN through RCC, its clock left on, so that every register goes
/// back to its reset value, the error counters among them, as on the G4
/// (see there for why not embassy's `enable_and_reset`).
pub fn reset_can() {
    embassy_stm32::pac::RCC.apb1hrstr().modify(|w| w.set_fdcanrst(true));
    embassy_stm32::pac::RCC.apb1hrstr().modify(|w| w.set_fdcanrst(false));
}

/// Nothing to map before jumping to the bootloader: the G5's SYSCFG has no
/// memory remap, and the Cortex-M33 has a vector table offset register for
/// the bootloader to set.
pub fn map_system_memory() {}
