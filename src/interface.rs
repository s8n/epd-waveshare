use crate::traits::Command;
use core::marker::PhantomData;
use embedded_hal::{delay::*, digital::*, spi::SpiDevice};

/// The Connection Interface of all (?) Waveshare EPD-Devices
///
/// SINGLE_BYTE_WRITE defines if a data block is written bytewise
/// or blockwise to the spi device
pub(crate) struct DisplayInterface<SPI, BUSY, DC, RST, DELAY, const SINGLE_BYTE_WRITE: bool> {
    /// SPI
    _spi: PhantomData<SPI>,
    /// DELAY
    _delay: PhantomData<DELAY>,
    /// Low for busy, Wait until display is ready!
    busy: BUSY,
    /// Data/Command Control Pin (High for data, Low for command)
    dc: DC,
    /// Pin for Resetting
    rst: RST,
    /// number of ms the idle loop should sleep on
    delay_us: u32,
    /// Give up a single busy wait after this much accumulated delay (0: wait
    /// forever). Only counts time spent in `delay_us` steps, so it has no
    /// effect with a zero `delay_us`.
    busy_timeout_us: u32,
    /// Set when a busy wait gave up. Every further wait returns immediately
    /// until the flag is taken, so one stuck controller costs one timeout
    /// rather than one per wait in the command sequence.
    busy_timed_out: bool,
}

impl<SPI, BUSY, DC, RST, DELAY, const SINGLE_BYTE_WRITE: bool>
    DisplayInterface<SPI, BUSY, DC, RST, DELAY, SINGLE_BYTE_WRITE>
where
    SPI: SpiDevice,
    BUSY: InputPin,
    DC: OutputPin,
    RST: OutputPin,
    DELAY: DelayNs,
{
    /// Creates a new `DisplayInterface` struct
    ///
    /// If no delay is given, a default delay of 10ms is used.
    pub fn new(busy: BUSY, dc: DC, rst: RST, delay_us: Option<u32>) -> Self {
        // default delay of 10ms
        let delay_us = delay_us.unwrap_or(10_000);
        DisplayInterface {
            _spi: PhantomData,
            _delay: PhantomData,
            busy,
            dc,
            rst,
            delay_us,
            busy_timeout_us: 0,
            busy_timed_out: false,
        }
    }

    /// Bound every busy wait to `timeout_us` of accumulated delay, or wait
    /// forever with `None` (the default).
    ///
    /// A controller that never releases BUSY (a glitched state machine, a
    /// panel without a wired reset line) otherwise hangs the caller for good.
    /// A timed out wait does not fail the operation: the driver has no error
    /// of its own to return, so the command sequence carries on against the
    /// busy controller, and the caller checks [`Self::take_busy_timed_out`]
    /// afterwards.
    pub(crate) fn set_busy_timeout(&mut self, timeout_us: Option<u32>) {
        self.busy_timeout_us = timeout_us.unwrap_or(0);
    }

    /// Whether a busy wait timed out since the last call, clearing the flag.
    pub(crate) fn take_busy_timed_out(&mut self) -> bool {
        core::mem::take(&mut self.busy_timed_out)
    }

    /// One busy wait step. Returns false once the wait should stop polling.
    fn busy_wait_step(&mut self, delay: &mut DELAY, waited_us: &mut u32) -> bool {
        if self.busy_timeout_us > 0 && *waited_us >= self.busy_timeout_us {
            self.busy_timed_out = true;
            return false;
        }
        if self.delay_us > 0 {
            delay.delay_us(self.delay_us);
            *waited_us = waited_us.saturating_add(self.delay_us);
        }
        true
    }

    /// Basic function for sending [Commands](Command).
    ///
    /// Enables direct interaction with the device with the help of [data()](DisplayInterface::data())
    pub(crate) fn cmd<T: Command>(&mut self, spi: &mut SPI, command: T) -> Result<(), SPI::Error> {
        // low for commands
        let _ = self.dc.set_low();

        // Transfer the command over spi
        self.write(spi, &[command.address()])
    }

    /// Basic function for sending an array of u8-values of data over spi
    ///
    /// Enables direct interaction with the device with the help of [command()](Epd4in2::command())
    pub(crate) fn data(&mut self, spi: &mut SPI, data: &[u8]) -> Result<(), SPI::Error> {
        // high for data
        let _ = self.dc.set_high();

        if SINGLE_BYTE_WRITE {
            for val in data.iter().copied() {
                // Transfer data one u8 at a time over spi
                self.write(spi, &[val])?;
            }
        } else {
            self.write(spi, data)?;
        }

        Ok(())
    }

    /// Basic function for sending [Commands](Command) and the data belonging to it.
    ///
    /// TODO: directly use ::write? cs wouldn't needed to be changed twice than
    pub(crate) fn cmd_with_data<T: Command>(
        &mut self,
        spi: &mut SPI,
        command: T,
        data: &[u8],
    ) -> Result<(), SPI::Error> {
        self.cmd(spi, command)?;
        self.data(spi, data)
    }

    /// Basic function for sending the same byte of data (one u8) multiple times over spi
    ///
    /// Enables direct interaction with the device with the help of [command()](ConnectionInterface::command())
    pub(crate) fn data_x_times(
        &mut self,
        spi: &mut SPI,
        val: u8,
        repetitions: u32,
    ) -> Result<(), SPI::Error> {
        // high for data
        let _ = self.dc.set_high();
        // Transfer data (u8) over spi
        for _ in 0..repetitions {
            self.write(spi, &[val])?;
        }
        Ok(())
    }

    // spi write helper/abstraction function
    fn write(&mut self, spi: &mut SPI, data: &[u8]) -> Result<(), SPI::Error> {
        // transfer spi data
        // Be careful!! Linux has a default limit of 4096 bytes per spi transfer
        // see https://raspberrypi.stackexchange.com/questions/65595/spi-transfer-fails-with-buffer-size-greater-than-4096
        if cfg!(target_os = "linux") {
            for data_chunk in data.chunks(4096) {
                spi.write(data_chunk)?;
            }
            Ok(())
        } else {
            spi.write(data)
        }
    }

    /// Waits until device isn't busy anymore (busy == HIGH)
    ///
    /// This is normally handled by the more complicated commands themselves,
    /// but in the case you send data and commands directly you might need to check
    /// if the device is still busy
    ///
    /// is_busy_low
    ///
    ///  - TRUE for epd4in2, epd2in13, epd2in7, epd5in83, epd7in5
    ///  - FALSE for epd2in9, epd1in54 (for all Display Type A ones?)
    ///
    /// Most likely there was a mistake with the 2in9 busy connection
    ///
    /// Gives up after the busy timeout, if one is set (see
    /// [`Self::set_busy_timeout`]).
    pub(crate) fn wait_until_idle(&mut self, delay: &mut DELAY, is_busy_low: bool) {
        if self.busy_timed_out {
            return;
        }
        let mut waited_us = 0;
        while self.is_busy(is_busy_low) {
            // This has been removed and added many time :
            // - it is faster to not have it
            // - it is complicated to pass the delay everywhere all the time
            // - busy waiting can consume more power that delaying
            // - delay waiting enables task switching on realtime OS
            // -> keep it and leave the decision to the user
            if !self.busy_wait_step(delay, &mut waited_us) {
                return;
            }
        }
    }

    /// Same as `wait_until_idle` for device needing a command to probe Busy pin
    pub(crate) fn wait_until_idle_with_cmd<T: Command>(
        &mut self,
        spi: &mut SPI,
        delay: &mut DELAY,
        is_busy_low: bool,
        status_command: T,
    ) -> Result<(), SPI::Error> {
        if self.busy_timed_out {
            return Ok(());
        }
        self.cmd(spi, status_command)?;
        if self.delay_us > 0 {
            delay.delay_us(self.delay_us);
        }
        let mut waited_us = self.delay_us;
        while self.is_busy(is_busy_low) {
            self.cmd(spi, status_command)?;
            if !self.busy_wait_step(delay, &mut waited_us) {
                return Ok(());
            }
        }
        Ok(())
    }

    /// Checks if device is still busy
    ///
    /// This is normally handled by the more complicated commands themselves,
    /// but in the case you send data and commands directly you might need to check
    /// if the device is still busy
    ///
    /// is_busy_low
    ///
    ///  - TRUE for epd4in2, epd2in13, epd2in7, epd5in83, epd7in5
    ///  - FALSE for epd2in9, epd1in54 (for all Display Type A ones?)
    ///
    /// Most likely there was a mistake with the 2in9 busy connection
    /// //TODO: use the #cfg feature to make this compile the right way for the certain types
    pub(crate) fn is_busy(&mut self, is_busy_low: bool) -> bool {
        (is_busy_low && self.busy.is_low().unwrap_or(false))
            || (!is_busy_low && self.busy.is_high().unwrap_or(false))
    }

    /// Resets the device.
    ///
    /// Often used to awake the module from deep sleep. See [Epd4in2::sleep()](Epd4in2::sleep())
    ///
    /// The timing of keeping the reset pin low seems to be important and different per device.
    /// Most displays seem to require keeping it low for 10ms, but the 7in5_v2 only seems to reset
    /// properly with 2ms
    pub(crate) fn reset(&mut self, delay: &mut DELAY, initial_delay: u32, duration: u32) {
        let _ = self.rst.set_high();
        delay.delay_us(initial_delay);

        let _ = self.rst.set_low();
        delay.delay_us(duration);
        let _ = self.rst.set_high();
        //TODO: the upstream libraries always sleep for 200ms here
        // 10ms works fine with just for the 7in5_v2 but this needs to be validated for other devices
        delay.delay_us(200_000);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embedded_hal_mock::eh1::delay::NoopDelay;
    use embedded_hal_mock::eh1::digital::{Mock as PinMock, State, Transaction as PinTransaction};
    use embedded_hal_mock::eh1::spi::Mock as SpiMock;

    type Interface = DisplayInterface<SpiMock<u8>, PinMock, PinMock, PinMock, NoopDelay, false>;

    #[test]
    fn busy_wait_gives_up_after_timeout() {
        // busy is active low here; 10ms steps against a 30ms timeout poll
        // BUSY four times before giving up
        let busy = PinMock::new(&[
            PinTransaction::get(State::Low),
            PinTransaction::get(State::Low),
            PinTransaction::get(State::Low),
            PinTransaction::get(State::Low),
            // the wait after taking the flag polls again
            PinTransaction::get(State::High),
        ]);
        let mut interface: Interface =
            DisplayInterface::new(busy, PinMock::new(&[]), PinMock::new(&[]), None);
        interface.set_busy_timeout(Some(30_000));

        interface.wait_until_idle(&mut NoopDelay, true);
        // waits are skipped (no BUSY reads) until the flag is taken
        interface.wait_until_idle(&mut NoopDelay, true);
        assert!(interface.take_busy_timed_out());
        assert!(!interface.take_busy_timed_out());
        interface.wait_until_idle(&mut NoopDelay, true);

        interface.busy.done();
        interface.dc.done();
        interface.rst.done();
    }
}
