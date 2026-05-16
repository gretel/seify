//! IIO (libiio) backend for seify.
//!
//! Supports AD936x-based devices (PlutoSDR, FMCOMMS) via libiio.
//! Connects via URI: "local:" (Linux only), "ip:HOST", "usb:BUS.DEV".

use crate::{Args, DeviceTrait, Direction as SeifyDir, Driver, Error, Range, RangeItem};

use industrial_io::Direction as IioDir;
use industrial_io::{Buffer, Channel, Context, Device as IioDevice};
use num_complex::Complex32;
use std::any::Any;
use std::sync::{Arc, Mutex};

// Default IIO device names for PlutoSDR
const DEV_PHY: &str = "ad9361-phy";
const DEV_LPC_RX: &str = "cf-ad9361-lpc";
const DEV_LPC_TX: &str = "cf-ad9361-dds-core-lpc";

// Default buffer size (samples)
const DEFAULT_BUFFER_SIZE: usize = 32_768;

// AD9361 12-bit ADC full-scale
const AD9361_FULLSCALE: f32 = 2048.0;

// AD9361 TX gain offset: tx_gain 0-89 → hardwaregain = tx_gain - 89
const TX_GAIN_OFFSET: f64 = 89.0;

/// IIO device state shared between RX and TX streamers.
///
/// Device and Channel are Clone (they hold refs to underlying C objects).
/// Context is Arc-based (Clone + Send + Sync).
/// Buffer is !Clone/!Send/!Sync — owned by streamers, not stored here.
#[allow(dead_code)]
#[derive(Clone)]
pub struct Iio {
    ctx: Context,
    phy: IioDevice,
    rxadc: IioDevice,
    txdac: IioDevice,
    uri: String,
    /// Shared TX LO frequency (for TX streamer to read)
    tx_freq: Arc<Mutex<f64>>,
    /// Shared TX sample rate (for TX streamer to read)
    tx_sample_rate: Arc<Mutex<f64>>,
    /// Shared TX gain (for TX streamer to read)
    tx_gain: Arc<Mutex<f64>>,
    /// Number of RX channels detected (1 for 1R1T, 2 for 2R2T)
    rx_channels: u32,
}

// Device is !Sync but libiio Context is thread-safe at C level (Arc-based).
// All operations go through the shared Context which serializes access.
unsafe impl Send for Iio {}
unsafe impl Sync for Iio {}

impl Iio {
    pub fn probe(args: &Args) -> Result<Vec<Args>, Error> {
        // Only attempt IIO connection when driver=iio is explicitly requested
        // to avoid slow network I/O during general enumeration
        let driver = match args.get::<String>("driver") {
            Ok(d) => d,
            Err(_) => return Ok(vec![]),
        };
        if driver != "iio" {
            return Ok(vec![]);
        }

        let uri = args
            .get::<String>("uri")
            .unwrap_or_else(|_| "ip:192.168.2.1".to_string());

        // Try to create context
        match Context::from_uri(&uri) {
            Ok(ctx) => {
                // Verify it has AD9361 PHY
                if ctx.find_device(DEV_PHY).is_some() {
                    let mut dev_args = Args::new();
                    dev_args.set("driver", "iio");
                    dev_args.set("uri", &uri);
                    Ok(vec![dev_args])
                } else {
                    Ok(vec![])
                }
            }
            Err(e) => Err(Error::Iio(e)),
        }
    }

    pub fn open<A: TryInto<Args>>(args: A) -> Result<Self, Error> {
        let args = args.try_into().map_err(|_| Error::ValueError)?;
        let uri = args
            .get::<String>("uri")
            .unwrap_or_else(|_| "ip:192.168.2.1".to_string());

        let ctx = Context::from_uri(&uri).map_err(Error::Iio)?;
        let phy = ctx.find_device(DEV_PHY).ok_or(Error::NotFound)?;
        let rxadc = ctx.find_device(DEV_LPC_RX).ok_or(Error::NotFound)?;
        let txdac = ctx.find_device(DEV_LPC_TX).ok_or(Error::NotFound)?;

        // Detect RX channel count: voltage2 exists in 2R2T mode
        let rx_channels: u32 = if rxadc.find_channel("voltage2", IioDir::Input).is_some() {
            2
        } else {
            1
        };

        Ok(Self {
            ctx,
            phy,
            rxadc,
            txdac,
            uri,
            rx_channels,
            tx_freq: Arc::new(Mutex::new(868_100_000.0)),
            tx_sample_rate: Arc::new(Mutex::new(1_000_000.0)),
            tx_gain: Arc::new(Mutex::new(20.0)),
        })
    }

    // --- AD9361 attribute helpers ---

    fn phy_output_channel(&self, name: &str) -> Result<Channel, Error> {
        self.phy
            .find_channel(name, IioDir::Output)
            .ok_or(Error::NotFound)
    }

    fn phy_input_channel(&self, name: &str) -> Result<Channel, Error> {
        self.phy
            .find_channel(name, IioDir::Input)
            .ok_or(Error::NotFound)
    }

    fn set_lo_rx(&self, freq_hz: i64) -> Result<(), Error> {
        let ch = self.phy_output_channel("altvoltage0")?;
        ch.attr_write_int("frequency", freq_hz).map_err(Error::Iio)
    }

    fn set_lo_tx(&self, freq_hz: i64) -> Result<(), Error> {
        let ch = self.phy_output_channel("altvoltage1")?;
        ch.attr_write_int("frequency", freq_hz).map_err(Error::Iio)
    }

    fn set_sample_rate(&self, rate: i64) -> Result<(), Error> {
        let ch = self.phy_input_channel("voltage0")?;
        ch.attr_write_int("sampling_frequency", rate)
            .map_err(Error::Iio)
    }

    fn set_rf_bandwidth(&self, bw: i64, tx: bool) -> Result<(), Error> {
        let ch = if tx {
            self.phy_output_channel("voltage0")?
        } else {
            self.phy_input_channel("voltage0")?
        };
        ch.attr_write_int("rf_bandwidth", bw).map_err(Error::Iio)
    }

    fn set_hwgain_rx(&self, gain_db: f64) -> Result<(), Error> {
        let ch = self.phy_input_channel("voltage0")?;
        ch.attr_write_str("gain_control_mode", "manual")
            .map_err(Error::Iio)?;
        ch.attr_write_float("hardwaregain", gain_db)
            .map_err(Error::Iio)
    }

    fn set_hwgain_tx(&self, gain_db: f64) -> Result<(), Error> {
        let ch = self.phy_output_channel("voltage0")?;
        let hw_gain = (gain_db - TX_GAIN_OFFSET).clamp(-89.0, 0.0);
        ch.attr_write_float("hardwaregain", hw_gain)
            .map_err(Error::Iio)
    }

    fn set_gain_control_mode(&self, mode: &str) -> Result<(), Error> {
        let ch = self.phy_input_channel("voltage0")?;
        ch.attr_write_str("gain_control_mode", mode)
            .map_err(Error::Iio)
    }

    fn tx_lo_powerdown(&self, powerdown: bool) -> Result<(), Error> {
        let ch = self.phy_output_channel("altvoltage1")?;
        ch.attr_write_int("powerdown", if powerdown { 1 } else { 0 })
            .map_err(Error::Iio)
    }
}

impl DeviceTrait for Iio {
    type RxStreamer = RxStreamer;
    type TxStreamer = TxStreamer;

    fn as_any(&self) -> &dyn Any {
        self
    }
    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }

    fn driver(&self) -> Driver {
        Driver::Iio
    }

    fn id(&self) -> Result<String, Error> {
        Ok(format!("iio:{}", self.uri))
    }

    fn info(&self) -> Result<Args, Error> {
        let mut args = Args::new();
        args.set("driver", "iio");
        args.set("uri", &self.uri);
        Ok(args)
    }

    fn num_channels(&self, direction: SeifyDir) -> Result<usize, Error> {
        match direction {
            SeifyDir::Rx => Ok(self.rx_channels as usize),
            SeifyDir::Tx => Ok(1),
        }
    }

    fn full_duplex(&self, _direction: SeifyDir, _channel: usize) -> Result<bool, Error> {
        Ok(true)
    }

    fn rx_streamer(&self, channels: &[usize], args: Args) -> Result<Self::RxStreamer, Error> {
        if channels.len() != 1 {
            return Err(Error::NotSupported);
        }
        if channels.len() != 1 {
            return Err(Error::NotSupported);
        }
        let _ch = channels[0]; // validated by num_channels
        let buffer_size = match args.get::<usize>("buffer_size") {
            Ok(v) => v,
            Err(Error::NotFound) => DEFAULT_BUFFER_SIZE,
            Err(_) => return Err(Error::ValueError),
        };
        Ok(RxStreamer::new(self.clone(), buffer_size, self.rx_channels as usize))
    }

    fn tx_streamer(&self, channels: &[usize], args: Args) -> Result<Self::TxStreamer, Error> {
        if channels.len() != 1 || channels[0] != 0 {
            return Err(Error::NotSupported);
        }
        let buffer_size = match args.get::<usize>("buffer_size") {
            Ok(v) => v,
            Err(Error::NotFound) => DEFAULT_BUFFER_SIZE,
            Err(_) => return Err(Error::ValueError),
        };
        Ok(TxStreamer::new(self.clone(), buffer_size))
    }

    // --- Antenna ---
    fn antennas(&self, direction: SeifyDir, _channel: usize) -> Result<Vec<String>, Error> {
        match direction {
            SeifyDir::Rx => Ok(vec!["A_BALANCED".to_string()]),
            SeifyDir::Tx => Ok(vec!["A".to_string()]),
        }
    }

    fn antenna(&self, direction: SeifyDir, channel: usize) -> Result<String, Error> {
        self.antennas(direction, channel)?
            .first()
            .cloned()
            .ok_or(Error::NotFound)
    }

    fn set_antenna(&self, direction: SeifyDir, channel: usize, name: &str) -> Result<(), Error> {
        let valid = self.antennas(direction, channel)?;
        if !valid.iter().any(|a| a == name) {
            return Err(Error::ValueError);
        }
        // Try to set rf_port_select — non-fatal on failure (tezuka_fw may not expose it)
        let ch = if direction == SeifyDir::Tx {
            self.phy_output_channel("voltage0")
        } else {
            self.phy_input_channel("voltage0")
        };
        if let Ok(ch) = ch {
            let _ = ch.attr_write_str("rf_port_select", name);
        }
        Ok(())
    }

    // --- AGC ---
    fn supports_agc(&self, direction: SeifyDir, _channel: usize) -> Result<bool, Error> {
        match direction {
            SeifyDir::Rx => Ok(true),
            SeifyDir::Tx => Ok(false),
        }
    }

    fn enable_agc(&self, _direction: SeifyDir, _channel: usize, agc: bool) -> Result<(), Error> {
        if agc {
            self.set_gain_control_mode("slow_attack")
        } else {
            self.set_gain_control_mode("manual")
        }
    }

    fn agc(&self, _direction: SeifyDir, _channel: usize) -> Result<bool, Error> {
        let ch = self.phy_input_channel("voltage0")?;
        let mode = ch.attr_read_str("gain_control_mode").map_err(Error::Iio)?;
        Ok(mode == "slow_attack" || mode == "fast_attack")
    }

    // --- Gain ---
    fn gain_elements(&self, direction: SeifyDir, _channel: usize) -> Result<Vec<String>, Error> {
        match direction {
            SeifyDir::Rx => Ok(vec!["hardwaregain".to_string()]),
            SeifyDir::Tx => Ok(vec!["hardwaregain".to_string()]),
        }
    }

    fn set_gain(&self, direction: SeifyDir, _channel: usize, gain: f64) -> Result<(), Error> {
        match direction {
            SeifyDir::Rx => self.set_hwgain_rx(gain),
            SeifyDir::Tx => {
                *self.tx_gain.lock().unwrap() = gain;
                self.set_hwgain_tx(gain)
            }
        }
    }

    fn gain(&self, direction: SeifyDir, _channel: usize) -> Result<Option<f64>, Error> {
        let ch = if direction == SeifyDir::Tx {
            self.phy_output_channel("voltage0")?
        } else {
            self.phy_input_channel("voltage0")?
        };
        let val = ch.attr_read_float("hardwaregain").map_err(Error::Iio)?;
        match direction {
            SeifyDir::Rx => Ok(Some(val)),
            SeifyDir::Tx => Ok(Some(val + TX_GAIN_OFFSET)),
        }
    }

    fn gain_range(&self, direction: SeifyDir, _channel: usize) -> Result<Range, Error> {
        match direction {
            SeifyDir::Rx => Ok(Range::new(vec![RangeItem::Interval(0.0, 71.0)])),
            SeifyDir::Tx => Ok(Range::new(vec![RangeItem::Interval(0.0, 89.0)])),
        }
    }

    fn set_gain_element(
        &self,
        direction: SeifyDir,
        channel: usize,
        _name: &str,
        gain: f64,
    ) -> Result<(), Error> {
        self.set_gain(direction, channel, gain)
    }

    fn gain_element(
        &self,
        direction: SeifyDir,
        channel: usize,
        _name: &str,
    ) -> Result<Option<f64>, Error> {
        self.gain(direction, channel)
    }

    fn gain_element_range(
        &self,
        direction: SeifyDir,
        channel: usize,
        _name: &str,
    ) -> Result<Range, Error> {
        self.gain_range(direction, channel)
    }

    // --- Frequency ---
    fn frequency_range(&self, direction: SeifyDir, _channel: usize) -> Result<Range, Error> {
        match direction {
            // AD9363 (Pluto): 325 MHz - 3.8 GHz
            SeifyDir::Rx => Ok(Range::new(vec![RangeItem::Interval(
                325_000_000.0,
                3_800_000_000.0,
            )])),
            SeifyDir::Tx => Ok(Range::new(vec![RangeItem::Interval(
                325_000_000.0,
                3_800_000_000.0,
            )])),
        }
    }

    fn frequency(&self, direction: SeifyDir, _channel: usize) -> Result<f64, Error> {
        let name = if direction == SeifyDir::Rx {
            "altvoltage0"
        } else {
            "altvoltage1"
        };
        let ch = self.phy_output_channel(name)?;
        let freq = ch.attr_read_int("frequency").map_err(Error::Iio)?;
        Ok(freq as f64)
    }

    fn set_frequency(
        &self,
        direction: SeifyDir,
        _channel: usize,
        frequency: f64,
        _args: Args,
    ) -> Result<(), Error> {
        let freq_hz = frequency as i64;
        match direction {
            SeifyDir::Rx => {
                self.set_lo_rx(freq_hz)?;
                Ok(())
            }
            SeifyDir::Tx => {
                *self.tx_freq.lock().unwrap() = frequency;
                self.set_lo_tx(freq_hz)
            }
        }
    }

    fn frequency_components(
        &self,
        _direction: SeifyDir,
        _channel: usize,
    ) -> Result<Vec<String>, Error> {
        Ok(vec![])
    }

    fn component_frequency_range(
        &self,
        _direction: SeifyDir,
        _channel: usize,
        _name: &str,
    ) -> Result<Range, Error> {
        Err(Error::NotSupported)
    }

    fn component_frequency(
        &self,
        _direction: SeifyDir,
        _channel: usize,
        _name: &str,
    ) -> Result<f64, Error> {
        Err(Error::NotSupported)
    }

    fn set_component_frequency(
        &self,
        _direction: SeifyDir,
        _channel: usize,
        _name: &str,
        _frequency: f64,
    ) -> Result<(), Error> {
        Err(Error::NotSupported)
    }

    // --- Sample Rate ---
    fn sample_rate(&self, direction: SeifyDir, _channel: usize) -> Result<f64, Error> {
        let ch = if direction == SeifyDir::Tx {
            self.phy_output_channel("voltage0")?
        } else {
            self.phy_input_channel("voltage0")?
        };
        let rate = ch.attr_read_int("sampling_frequency").map_err(Error::Iio)?;
        Ok(rate as f64)
    }

    fn set_sample_rate(
        &self,
        direction: SeifyDir,
        _channel: usize,
        rate: f64,
    ) -> Result<(), Error> {
        let rate_hz = rate as i64;
        if rate_hz < 520_000 {
            return Err(Error::OutOfRange(
                Range::new(vec![RangeItem::Interval(520_000.0, 61_440_000.0)]),
                rate,
            ));
        }
        self.set_sample_rate(rate_hz)?;
        if direction == SeifyDir::Tx {
            *self.tx_sample_rate.lock().unwrap() = rate;
        }
        Ok(())
    }

    fn get_sample_rate_range(&self, _direction: SeifyDir, _channel: usize) -> Result<Range, Error> {
        Ok(Range::new(vec![RangeItem::Interval(
            520_000.0,
            61_440_000.0,
        )]))
    }

    // --- Bandwidth ---
    fn bandwidth(&self, direction: SeifyDir, _channel: usize) -> Result<f64, Error> {
        let ch = if direction == SeifyDir::Tx {
            self.phy_output_channel("voltage0")?
        } else {
            self.phy_input_channel("voltage0")?
        };
        let bw = ch.attr_read_int("rf_bandwidth").map_err(Error::Iio)?;
        Ok(bw as f64)
    }

    fn set_bandwidth(&self, direction: SeifyDir, _channel: usize, bw: f64) -> Result<(), Error> {
        let bw_hz = bw as i64;
        if bw_hz < 200_000 {
            return Err(Error::OutOfRange(
                Range::new(vec![RangeItem::Interval(200_000.0, 56_000_000.0)]),
                bw,
            ));
        }
        self.set_rf_bandwidth(bw_hz, direction == SeifyDir::Tx)
    }

    fn get_bandwidth_range(&self, _direction: SeifyDir, _channel: usize) -> Result<Range, Error> {
        Ok(Range::new(vec![RangeItem::Interval(
            200_000.0,
            56_000_000.0,
        )]))
    }

    // --- DC Offset ---
    fn has_dc_offset_mode(&self, _direction: SeifyDir, _channel: usize) -> Result<bool, Error> {
        Ok(false)
    }

    fn set_dc_offset_mode(
        &self,
        _direction: SeifyDir,
        _channel: usize,
        _automatic: bool,
    ) -> Result<(), Error> {
        Err(Error::NotSupported)
    }

    fn dc_offset_mode(&self, _direction: SeifyDir, _channel: usize) -> Result<bool, Error> {
        Ok(false)
    }
}

// =========================================================================
// RX Streamer
// =========================================================================

/// IIO receive streamer.
///
/// Each streamer handles one I/Q channel pair:
/// - channel 0: voltage0 (I) + voltage1 (Q) -- primary RX
/// - channel 1: voltage2 (I) + voltage3 (Q) -- diversity RX (2R2T mode)
///
/// Owns the IIO buffer and channels -- must stay in one thread
/// (Buffer is !Send/!Sync in industrial-io).
pub struct RxStreamer {
    #[allow(dead_code)]
    dev: Iio,
    buffer: Buffer,
    rx_i: Channel,
    rx_q: Channel,
    rx2_i: Option<Channel>,
    rx2_q: Option<Channel>,
    i_samples: Vec<i16>,
    q_samples: Vec<i16>,
    i2_samples: Vec<i16>,
    q2_samples: Vec<i16>,
    pos: usize,
    buffer_size: usize,
    overflow_count: usize,
    n_channels: usize,
}

// Buffer is !Send but we manage it in single-thread usage.
// The underlying C libiio buffer is thread-safe for sequential operations.
unsafe impl Send for RxStreamer {}

impl RxStreamer {
    fn new(dev: Iio, buffer_size: usize, n_channels: usize) -> Self {
        // Primary RX pair: voltage0 (I) + voltage1 (Q)
        let rx_i = dev
            .rxadc
            .find_channel("voltage0", IioDir::Input)
            .expect("voltage0 input channel");
        let rx_q = dev
            .rxadc
            .find_channel("voltage1", IioDir::Input)
            .expect("voltage1 input channel");
        rx_i.enable();
        rx_q.enable();

        // Diversity RX pair: voltage2 (I) + voltage3 (Q) (only in 2R2T mode)
        let (rx2_i, rx2_q) = if n_channels >= 2 {
            let rxi = dev
                .rxadc
                .find_channel("voltage2", IioDir::Input)
                .expect("voltage2 input channel for 2R2T");
            let rxq = dev
                .rxadc
                .find_channel("voltage3", IioDir::Input)
                .expect("voltage3 input channel for 2R2T");
            rxi.enable();
            rxq.enable();
            (Some(rxi), Some(rxq))
        } else {
            (None, None)
        };

        // Create DMA buffer — one buffer for all enabled channels
        let buffer = dev
            .rxadc
            .create_buffer(buffer_size, false)
            .expect("RX DMA buffer");

        Self {
            dev,
            buffer,
            rx_i,
            rx_q,
            rx2_i,
            rx2_q,
            i_samples: Vec::with_capacity(buffer_size),
            q_samples: Vec::with_capacity(buffer_size),
            i2_samples: Vec::new(),
            q2_samples: Vec::new(),
            pos: 0,
            buffer_size,
            overflow_count: 0,
            n_channels,
        }
    }

    fn refill_buffer(&mut self) -> Result<usize, Error> {
        match self.buffer.refill() {
            Ok(n) => {
                if n == 0 {
                    return Ok(0);
                }
                self.i_samples = self.rx_i.read::<i16>(&self.buffer).map_err(Error::Iio)?;
                self.q_samples = self.rx_q.read::<i16>(&self.buffer).map_err(Error::Iio)?;
                // Read diversity pair if available
                if let (Some(rx2i), Some(rx2q)) = (self.rx2_i.as_ref(), self.rx2_q.as_ref()) {
                    self.i2_samples = rx2i.read::<i16>(&self.buffer).map_err(Error::Iio)?;
                    self.q2_samples = rx2q.read::<i16>(&self.buffer).map_err(Error::Iio)?;
                }
                self.pos = 0;
                Ok(self.i_samples.len())
            }
            Err(industrial_io::Error::Io(io_err)) => {
                let errno = io_err.raw_os_error();
                if errno == Some(libc::ETIMEDOUT) {
                    return Ok(0); // no data available, not an error
                }
                if errno == Some(libc::EBADF) {
                    return Err(Error::Inactive); // buffer cancelled
                }
                // Other I/O errors → count as overflow
                self.overflow_count += 1;
                if self.overflow_count == 1
                    || self.overflow_count == 10
                    || self.overflow_count == 100
                {
                    eprintln!("[IIO RX] overflow #{}", self.overflow_count);
                }
                Ok(0)
            }
            Err(_) => {
                // Non-I/O errors (Nix, General, etc.) → count as overflow
                self.overflow_count += 1;
                if self.overflow_count == 1
                    || self.overflow_count == 10
                    || self.overflow_count == 100
                {
                    eprintln!("[IIO RX] overflow #{}", self.overflow_count);
                }
                Ok(0)
            }
        }
    }
}

impl crate::RxStreamer for RxStreamer {
    fn mtu(&self) -> Result<usize, Error> {
        Ok(self.buffer_size)
    }

    fn activate_at(&mut self, _time_ns: Option<i64>) -> Result<(), Error> {
        self.pos = 0;
        self.overflow_count = 0;
        self.i_samples.clear();
        self.q_samples.clear();
        Ok(())
    }

    fn deactivate_at(&mut self, _time_ns: Option<i64>) -> Result<(), Error> {
        self.buffer.cancel();
        Ok(())
    }

    fn read(&mut self, buffers: &mut [&mut [Complex32]], _timeout_us: i64) -> Result<usize, Error> {
        if buffers.is_empty() {
            return Err(Error::ValueError);
        }
        let dual = buffers.len() >= 2 && self.n_channels >= 2;
        let mut total = 0;

        while total < buffers[0].len() {
            // Refill buffer if we've consumed all samples
            if self.pos >= self.i_samples.len() {
                let n = self.refill_buffer()?;
                if n == 0 {
                    if total > 0 {
                        return Ok(total);
                    }
                    return Ok(0);
                }
            }

            // Convert i16 → Complex32 with 12-bit scaling
            let remaining = buffers[0].len() - total;
            let available = self.i_samples.len().min(self.q_samples.len()) - self.pos;
            let n = remaining.min(available);

            for i in 0..n {
                let idx = self.pos + i;
                let i_val = self.i_samples[idx] as f32 / AD9361_FULLSCALE;
                let q_val = self.q_samples[idx] as f32 / AD9361_FULLSCALE;
                buffers[0][total + i] = Complex32::new(i_val, q_val);
            }

            if dual {
                let avail2 = self.i2_samples.len().min(self.q2_samples.len()) - self.pos;
                let n2 = n.min(avail2);
                for i in 0..n2 {
                    let idx = self.pos + i;
                    let i_val = self.i2_samples[idx] as f32 / AD9361_FULLSCALE;
                    let q_val = self.q2_samples[idx] as f32 / AD9361_FULLSCALE;
                    buffers[1][total + i] = Complex32::new(i_val, q_val);
                }
            }

            self.pos += n;
            total += n;
        }

        Ok(total)
    }
}

// =========================================================================
// TX Streamer
// =========================================================================

/// IIO transmit streamer.
///
/// Owns the IIO TX buffer and channels. Supports partial fills
/// with zero-padding to prevent stale data radiation.
pub struct TxStreamer {
    dev: Iio,
    buffer: Option<Buffer>,
    tx_i: Channel,
    tx_q: Channel,
    buffer_size: usize,
    pending: Vec<Complex32>,
}

unsafe impl Send for TxStreamer {}

impl TxStreamer {
    fn new(dev: Iio, buffer_size: usize) -> Self {
        let tx_i = dev
            .txdac
            .find_channel("voltage0", IioDir::Output)
            .expect("voltage0 output channel");
        let tx_q = dev
            .txdac
            .find_channel("voltage1", IioDir::Output)
            .expect("voltage1 output channel");

        Self {
            dev,
            buffer: None,
            tx_i,
            tx_q,
            buffer_size,
            pending: Vec::with_capacity(buffer_size),
        }
    }

    /// Push pending samples to IIO TX buffer with zero-padding.
    fn push_pending(&mut self) -> Result<(), Error> {
        if self.pending.is_empty() {
            return Ok(());
        }

        let buffer = self.buffer.as_ref().ok_or(Error::Inactive)?;
        let n = self.pending.len().min(self.buffer_size);

        // Enable TX channels (first activation)
        self.tx_i.enable();
        self.tx_q.enable();

        // Write samples: Complex32 → i16 (12-bit DAC scaling)
        let samples: Vec<i16> = self.pending[..n]
            .iter()
            .flat_map(|c| {
                let i_val = (c.re * 32768.0).clamp(-32768.0, 32767.0) as i16;
                let q_val = (c.im * 32768.0).clamp(-32768.0, 32767.0) as i16;
                [i_val, q_val]
            })
            .collect();

        // Write I samples
        let i_data: Vec<i16> = samples.iter().step_by(2).copied().collect();
        self.tx_i
            .write::<i16>(buffer, &i_data)
            .map_err(Error::Iio)?;

        // Write Q samples
        let q_data: Vec<i16> = samples.iter().skip(1).step_by(2).copied().collect();
        self.tx_q
            .write::<i16>(buffer, &q_data)
            .map_err(Error::Iio)?;

        // Zero-pad remainder of DMA buffer
        if n < self.buffer_size {
            let zeros = vec![0i16; self.buffer_size - n];
            let _ = self.tx_i.write::<i16>(buffer, &zeros);
            let _ = self.tx_q.write::<i16>(buffer, &zeros);
        }

        // Push to DMA
        buffer.push().map_err(Error::Iio)?;

        self.pending.clear();
        Ok(())
    }

    /// Push zeros to flush TX pipeline before canceling.
    fn tail_pad(&mut self, num_samples: usize) -> Result<(), Error> {
        let buffer = self.buffer.as_ref().ok_or(Error::Inactive)?;
        let rounds = num_samples.div_ceil(self.buffer_size);

        for _ in 0..rounds {
            self.tx_i.enable();
            self.tx_q.enable();
            let zeros = vec![0i16; self.buffer_size];
            let _ = self.tx_i.write::<i16>(buffer, &zeros);
            let _ = self.tx_q.write::<i16>(buffer, &zeros);
            if buffer.push().is_err() {
                break;
            }
        }

        Ok(())
    }
}

impl crate::TxStreamer for TxStreamer {
    fn mtu(&self) -> Result<usize, Error> {
        Ok(self.buffer_size)
    }

    fn activate_at(&mut self, _time_ns: Option<i64>) -> Result<(), Error> {
        // Enable TX channels first — create_buffer() requires at least
        // one enabled channel (dev->words > 0) or libiio returns EINVAL.
        // RxStreamer does this in new(); Tx must do it before buffer creation.
        self.tx_i.enable();
        self.tx_q.enable();

        // Ensure TX LO is powered up before creating DMA buffer.
        self.dev.tx_lo_powerdown(false)?;

        self.buffer = Some(
            self.dev
                .txdac
                .create_buffer(self.buffer_size, false)
                .map_err(Error::Iio)?,
        );
        self.pending.clear();
        Ok(())
    }

    fn deactivate_at(&mut self, _time_ns: Option<i64>) -> Result<(), Error> {
        // Push any pending samples
        let _ = self.push_pending();

        // Power down TX LO BEFORE canceling buffer
        let _ = self.dev.tx_lo_powerdown(true);

        // Tail pad: push 32K zeros to flush pipeline
        let _ = self.tail_pad(DEFAULT_BUFFER_SIZE);

        // Cancel buffer
        if let Some(ref buf) = self.buffer {
            buf.cancel();
        }

        self.buffer = None;
        self.pending.clear();
        Ok(())
    }

    fn write(
        &mut self,
        buffers: &[&[Complex32]],
        _at_ns: Option<i64>,
        _end_burst: bool,
        _timeout_us: i64,
    ) -> Result<usize, Error> {
        if buffers.is_empty() || buffers[0].is_empty() {
            return Ok(0);
        }

        let input = buffers[0];
        self.pending.extend_from_slice(input);

        if self.pending.len() >= self.buffer_size {
            self.push_pending()?;
        }

        Ok(input.len())
    }

    fn write_all(
        &mut self,
        buffers: &[&[Complex32]],
        _at_ns: Option<i64>,
        end_burst: bool,
        _timeout_us: i64,
    ) -> Result<(), Error> {
        if buffers.is_empty() || buffers[0].is_empty() {
            return Ok(());
        }

        // Accumulate all input into pending
        for buf in buffers {
            self.pending.extend_from_slice(buf);
        }

        // Flush: push full buffers until only partial remains
        while self.pending.len() >= self.buffer_size {
            self.push_pending()?;
        }

        // If end_burst, push the remaining partial buffer
        if end_burst && !self.pending.is_empty() {
            self.push_pending()?;
        }

        Ok(())
    }
}
