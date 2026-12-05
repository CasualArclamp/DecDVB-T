// made by CasualArclamp
//! What to transmit and where to send it. Plain data: building a
//! [`TxConfig`] never touches ffmpeg or the radio.

use std::path::PathBuf;

use decdvbt_core::dvbc::{Qam, ROLL_OFF};
use decdvbt_core::dvbt::{Bandwidth, Mode, Modulation, Rate};
use decdvbt_core::{Error, Result};
use decdvbt_mod::t2::T2Config;

/// The HackRF's lowest sample rate, Hz.
pub const RADIO_MIN_HZ: u32 = 2_000_000;

/// The IQ sample rate the radio is run at.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TxRate {
    /// The modulator's own rate (64/7 MS/s for 8 MHz): no resampler, the
    /// cheapest. Whole hertz for the radio: 9 142 857 Hz, 0.016 ppm off.
    /// The narrow channels' own rates (8/7 MS/s for 1 MHz, 131/71 for 1.7 MHz)
    /// are under the radio's lowest, so for them this is 2 MS/s, reached by
    /// the resampler (7/4 and 142/131).
    Native,
    /// A fixed rate, 2 to 20 MS/s (10 or 20 are exact ratios of native), by
    /// an interpolating polyphase filter. Costs CPU; moves the DAC images
    /// further from the channel.
    Fixed(u32),
}

impl TxRate {
    /// The rate in whole hertz for a channel `bandwidth` wide.
    pub fn hz(self, bandwidth: Bandwidth) -> u32 {
        match self {
            TxRate::Native => (bandwidth.sample_rate_hz().round() as u32).max(RADIO_MIN_HZ),
            TxRate::Fixed(hz) => hz,
        }
    }
}

/// A DVB-C transmission (EN 300 429): one QAM carrier, made at the radio's
/// rate itself (no resampler).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DvbcTx {
    pub qam: Qam,
    /// Symbol rate, Bd (6.9 MBd is a cable network's usual).
    pub symbol_rate: f64,
}

impl DvbcTx {
    /// The width the carrier fills, Hz: the symbol rate times 1 + α.
    pub fn occupied_hz(&self) -> f64 {
        self.symbol_rate * (1.0 + ROLL_OFF)
    }

    /// The radio rate `TxRate::Native` means: the lowest of the usual ones
    /// with a quarter to spare over the occupied width (10 MS/s for 6.9 MBd,
    /// 5 for 3.45, 4 for 1.74), so the DAC's images sit clear of it.
    pub fn native_hz(&self) -> u32 {
        const RATES: [u32; 7] = [
            2_000_000, 4_000_000, 5_000_000, 8_000_000, 10_000_000, 16_000_000, 20_000_000,
        ];
        let need = self.occupied_hz() * 1.25;
        RATES
            .into_iter()
            .find(|&r| f64::from(r) >= need)
            .unwrap_or(20_000_000)
    }
}

/// How the radio is driven.
#[derive(Debug, Clone, PartialEq)]
pub enum TxSink {
    /// Generate the signal and throw it away: tests and benchmarks. `paced`
    /// drains at the sample clock (a fake radio, to see underruns), else as
    /// fast as the modulator can go (the speed test).
    Null { paced: bool },
    /// Write cs8 IQ to a file (a name like `tx_546.000MHz_9.142857Msps.cs8`
    /// is what the receiver reads the tuning from). `paced` as for `Null`;
    /// `seconds` ends the session after that much signal.
    IqFile {
        path: PathBuf,
        paced: bool,
        seconds: Option<f64>,
    },
    /// The HackRF One. Reachable only through [`crate::arm::Arm`].
    HackRf(HackRfTxConfig),
    /// An ADALM-PLUTO / Pluto+. Reachable only through [`crate::arm::Arm`].
    Pluto(PlutoTxConfig),
}

impl TxSink {
    /// Whether this sink radiates.
    pub fn is_radio(&self) -> bool {
        matches!(self, TxSink::HackRf(_) | TxSink::Pluto(_))
    }
}

/// The Pluto's transmit settings. The defaults are the safe ones.
#[derive(Debug, Clone, PartialEq)]
pub struct PlutoTxConfig {
    /// `auto`, `usb` or `ip:ADDRESS` (as the receiver's `--pluto-uri`).
    pub uri: String,
    /// TX attenuation, 0 (full power, about +7 dBm) to 89.75 dB. Starts at
    /// 89.75.
    pub attenuation_db: f32,
    /// The TX analogue filter, Hz; `None` follows the sample rate.
    pub bandwidth_hz: Option<u32>,
}

/// The Pluto's most attenuation, dB.
pub const PLUTO_ATTEN_MAX_DB: f32 = 89.75;

impl Default for PlutoTxConfig {
    fn default() -> Self {
        PlutoTxConfig {
            uri: "auto".into(),
            attenuation_db: PLUTO_ATTEN_MAX_DB,
            bandwidth_hz: None,
        }
    }
}

/// The HackRF's transmit settings. The defaults are the safe ones.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HackRfTxConfig {
    /// TX VGA, 0 to 47 dB. Starts at 0.
    pub txvga_db: u16,
    /// The +14 dB RF amplifier. Starts off.
    pub amp: bool,
    /// The radio's baseband filter, Hz; `None` leaves the driver's automatic
    /// choice (75 % of the rate, which cuts the edges of a 7.61 MHz signal at
    /// 9.14 MS/s). The default is 8 MHz; [`crate::modes::baseband_filter_hz`]
    /// gives the one for a bandwidth (1.75 MHz, the radio's narrowest, for 1
    /// and 1.7 MHz).
    pub baseband_filter_hz: Option<u32>,
}

impl Default for HackRfTxConfig {
    fn default() -> Self {
        HackRfTxConfig {
            txvga_db: 0,
            amp: false,
            baseband_filter_hz: Some(8_000_000),
        }
    }
}

/// Which engine encodes the video.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum EncoderChoice {
    /// A graphics card's encoder if a test encode works (NVENC, AMF, Quick
    /// Sync, in that order), else the CPU.
    #[default]
    Auto,
    /// The CPU (libx264, libx265, libvvenc, SVT-AV1, mpeg2video). Works anywhere.
    Cpu,
    /// NVIDIA's encoder (fails if it does not work).
    Nvenc,
    /// AMD's.
    Amf,
    /// Intel's.
    Qsv,
}

impl EncoderChoice {
    /// The engine asked for, `None` for automatic.
    pub fn engine(self) -> Option<crate::encode::Engine> {
        use crate::encode::Engine;
        match self {
            EncoderChoice::Auto => None,
            EncoderChoice::Cpu => Some(Engine::Cpu),
            EncoderChoice::Nvenc => Some(Engine::Nvenc),
            EncoderChoice::Amf => Some(Engine::Amf),
            EncoderChoice::Qsv => Some(Engine::Qsv),
        }
    }
}

/// A video codec. H.264 and MPEG-2 are what DVB-T receivers decode; H.265 is
/// in the standard's service types (0x1F) and plays on newer sets; H.266 and
/// AV1 are for software receivers (DecDVB-T's own, VLC, ffplay).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum VideoCodec {
    #[default]
    H264,
    H265,
    H266,
    Av1,
    /// MPEG-2 video: what the oldest receivers want (pairs with MP2 audio).
    Mpeg2,
}

impl VideoCodec {
    pub const ALL: [VideoCodec; 5] = [
        VideoCodec::H264,
        VideoCodec::H265,
        VideoCodec::H266,
        VideoCodec::Av1,
        VideoCodec::Mpeg2,
    ];

    pub fn label(self) -> &'static str {
        match self {
            VideoCodec::H264 => "H.264",
            VideoCodec::H265 => "H.265",
            VideoCodec::H266 => "H.266",
            VideoCodec::Av1 => "AV1",
            VideoCodec::Mpeg2 => "MPEG-2",
        }
    }

    /// For prefs and the command line.
    pub fn key(self) -> &'static str {
        match self {
            VideoCodec::H264 => "h264",
            VideoCodec::H265 => "h265",
            VideoCodec::H266 => "h266",
            VideoCodec::Av1 => "av1",
            VideoCodec::Mpeg2 => "mpeg2",
        }
    }

    pub fn from_key(s: &str) -> Option<VideoCodec> {
        let s = s.to_ascii_lowercase();
        Self::ALL.into_iter().find(|c| {
            c.key() == s
                || matches!(
                    (c, s.as_str()),
                    (VideoCodec::H265, "hevc")
                        | (VideoCodec::H266, "vvc")
                        | (VideoCodec::H264, "avc")
                )
        })
    }
}

/// Where the programme comes from.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub enum Source {
    /// A video file, encoded (`TxConfig::input`, looped by `loop_input`).
    #[default]
    File,
    /// A camera and microphone, by the names the system gives them. `mode`
    /// is a capture mode from [`crate::encode::camera_modes`], or `None` for
    /// the camera's default.
    Camera {
        video: String,
        audio: Option<String>,
        mode: Option<crate::encode::CameraMode>,
    },
    /// ffmpeg's test picture and a 1 kHz tone (no camera needed).
    Test,
    /// A transport stream file (`TxConfig::input`), remultiplexed to the
    /// channel's rate without re-encoding.
    TsFile,
    /// A transport stream arriving on UDP (OBS, ffmpeg elsewhere), likewise.
    Udp(std::net::SocketAddr),
}

impl Source {
    /// Whether ffmpeg encodes it (everything but a transport stream).
    pub fn encodes(&self) -> bool {
        !matches!(self, Source::TsFile | Source::Udp(_))
    }

    /// Whether it is live (paced by the world, not by the pipe).
    pub fn is_live(&self) -> bool {
        matches!(self, Source::Camera { .. } | Source::Udp(_) | Source::Test)
    }

    /// Whether `TxConfig::input` names its file.
    pub fn uses_file(&self) -> bool {
        matches!(self, Source::File | Source::TsFile)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AudioCodec {
    /// AAC-LC in LATM (PMT stream type 0x11), what UK receivers expect.
    #[default]
    AacLatm,
    /// AAC-LC in ADTS (stream type 0x0F).
    AacAdts,
    /// MPEG-1 layer II: the safest for hardware receivers.
    Mp2,
    /// No sound.
    None,
}

/// What ffmpeg is asked for. Sizes and bitrates come from the mode
/// ([`crate::modes::VideoProfile::for_rate`]) unless overridden.
#[derive(Debug, Clone, PartialEq)]
pub struct VideoSettings {
    pub encoder: EncoderChoice,
    pub video_codec: VideoCodec,
    pub audio_codec: AudioCodec,
    /// Output frame rate (UK: 25).
    pub fps: u32,
    /// Output picture size; `None` picks 720x576, 1280x720 or 1920x1080 by
    /// the mode's bitrate.
    pub size: Option<(u32, u32)>,
    /// Keyframe interval, seconds (receivers join on one): 1.
    pub gop_seconds: u32,
}

impl Default for VideoSettings {
    fn default() -> Self {
        VideoSettings {
            encoder: EncoderChoice::Auto,
            video_codec: VideoCodec::H264,
            audio_codec: AudioCodec::AacLatm,
            fps: 25,
            size: None,
            gop_seconds: 1,
        }
    }
}

/// The service we announce. The defaults use the "private use" id ranges
/// (original_network_id 0xFF00 to 0xFFFF) so nothing here can be mistaken for
/// a real broadcaster's mux.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ServiceInfo {
    pub service_id: u16,
    pub original_network_id: u16,
    pub network_id: u16,
    pub transport_stream_id: u16,
    pub provider: String,
    /// Shown by the receiver; the GUI defaults it to the file's name.
    pub name: String,
    pub network_name: String,
}

impl Default for ServiceInfo {
    fn default() -> Self {
        ServiceInfo {
            service_id: 1,
            original_network_id: 0xFF01,
            network_id: 0xFF01,
            transport_stream_id: 1,
            provider: "DecDVB-T".into(),
            name: "DecDVB-T TX".into(),
            network_name: "DecDVB-T".into(),
        }
    }
}

/// Everything a [`crate::session::TxSession`] needs.
#[derive(Debug, Clone, PartialEq)]
pub struct TxConfig {
    /// The video file (anything ffmpeg reads) for `Source::File`, the
    /// transport stream for `Source::TsFile`.
    pub input: PathBuf,
    /// What is sent.
    pub source: Source,
    /// Draw the service name (the call sign) on the picture.
    pub overlay: bool,
    /// Start again at the end of the file (inside ffmpeg, so counters and PCR
    /// stay continuous). Off: the session finishes when the file does.
    pub loop_input: bool,
    /// The DVB-T mode. Non-hierarchical only. Unused while `t2` is set.
    pub mode: Mode,
    /// Send DVB-T2 with this configuration instead (the app offers it at
    /// 1.7 MHz: [`crate::modes::t2_mode`]); `None` is DVB-T in `mode`.
    pub t2: Option<T2Config>,
    /// Send DVB-C instead (before `t2` and `mode`).
    pub dvbc: Option<DvbcTx>,
    /// RF centre frequency, Hz.
    pub centre_hz: f64,
    pub rate: TxRate,
    /// The signal's rms level in dBFS (of |c|), before the radio's gain.
    /// -12 keeps 37.9 dB of 8-bit quantisation SNR with no clipping.
    pub level_dbfs: f32,
    pub video: VideoSettings,
    pub service: ServiceInfo,
    pub sink: TxSink,
    /// Where ffmpeg is, if the user said; else it is looked for.
    pub ffmpeg_path: Option<PathBuf>,
    /// Null packets sent before the programme starts, so a receiver can lock
    /// first. Milliseconds of signal.
    pub lead_in_ms: u32,
    /// Compute spectrum rows of the signal for the GUI.
    pub preview: bool,
}

impl TxConfig {
    /// A sensible start: the UK mode (64-QAM 2/3 8k 1/32), C30's centre,
    /// native rate, -12 dBFS, and the `Null` sink (never the radio).
    pub fn new(input: PathBuf) -> TxConfig {
        TxConfig {
            input,
            source: Source::File,
            overlay: false,
            loop_input: true,
            mode: Mode::uk(Modulation::Qam64, Rate::R2_3),
            t2: None,
            dvbc: None,
            centre_hz: 546_000_000.0,
            rate: TxRate::Native,
            level_dbfs: -12.0,
            video: VideoSettings::default(),
            service: ServiceInfo::default(),
            sink: TxSink::Null { paced: true },
            ffmpeg_path: None,
            lead_in_ms: 600,
            preview: true,
        }
    }

    /// The radio rate, whole hertz.
    pub fn sample_rate_hz(&self) -> u32 {
        match (self.dvbc, self.rate) {
            (Some(c), TxRate::Native) => c.native_hz(),
            _ => self.rate.hz(self.bandwidth()),
        }
    }

    /// The channel's width.
    pub fn bandwidth(&self) -> Bandwidth {
        if self.dvbc.is_some() {
            // A cable channel is 8 MHz (the radio's filter follows it).
            return Bandwidth::Mhz8;
        }
        self.t2
            .as_ref()
            .map_or(self.mode.bandwidth, |t| t.bandwidth)
    }

    /// The signal's own sample rate 1/T, Hz.
    pub fn native_rate_hz(&self) -> f64 {
        if self.dvbc.is_some() {
            // The DVB-C modulator makes the radio's rate itself.
            return f64::from(self.sample_rate_hz());
        }
        self.bandwidth().sample_rate_hz()
    }

    /// The transport stream rate the signal carries, bit/s (exact): EN 300
    /// 744 Table 17's for DVB-T, the PLP's for T2 ([`T2Config::ts_rate_bps`]).
    pub fn ts_rate_bps(&self) -> f64 {
        if let Some(c) = self.dvbc {
            return c.qam.useful_bitrate(c.symbol_rate);
        }
        self.t2
            .as_ref()
            .map_or_else(|| self.mode.bitrate_hp(), |t| t.ts_rate_bps())
    }

    /// The rate ffmpeg muxes at (`-muxrate`), whole bit/s, rounded down so
    /// its stream is never faster than the modulator drains it.
    pub fn mux_rate_bps(&self) -> u64 {
        self.ts_rate_bps().floor() as u64
    }

    /// The span the carriers fill, Hz (7.61 MHz for 8 MHz DVB-T, 0.95 MHz
    /// for 1 MHz, 1.54 MHz for 1.7 MHz T2 8K).
    pub fn occupied_hz(&self) -> f64 {
        if let Some(c) = self.dvbc {
            return c.occupied_hz();
        }
        match &self.t2 {
            Some(t) => t.mode.c_ps() as f64 * t.sample_rate_hz() / t.mode.fft.n() as f64,
            None => {
                let f = self.mode.fft;
                f.active_carriers() as f64 * self.native_rate_hz() / f.n() as f64
            }
        }
    }

    /// Check the settings against what the modulator and the radio accept.
    pub fn validate(&self) -> Result<()> {
        match &self.t2 {
            _ if self.dvbc.is_some() => {
                let c = self.dvbc.expect("checked");
                if !(0.5e6..=7.2e6).contains(&c.symbol_rate) {
                    return Err(Error::Other(
                        "the DVB-C symbol rate must be 0.5 to 7.2 MBd".into(),
                    ));
                }
                if f64::from(self.sample_rate_hz()) < c.occupied_hz() * 1.1 {
                    return Err(Error::Other(format!(
                        "{} MS/s does not hold a {:.2} MHz wide carrier",
                        f64::from(self.sample_rate_hz()) / 1e6,
                        c.occupied_hz() / 1e6
                    )));
                }
            }
            None if self.mode.hierarchical() => {
                return Err(Error::Other("hierarchical modes are not supported".into()));
            }
            None if !self.mode.bandwidth.dvbt() => {
                return Err(Error::Other(format!(
                    "DVB-T is not sent in {}",
                    self.mode.bandwidth
                )));
            }
            Some(t) if !t.bandwidth.t2() => {
                return Err(Error::Other(format!(
                    "DVB-T2 is not sent in {}",
                    t.bandwidth
                )));
            }
            Some(t) if t.max_blocks().is_err() => {
                return Err(Error::Other(
                    "that DVB-T2 mode does not make a frame".into(),
                ));
            }
            _ => {}
        }
        let hz = self.sample_rate_hz();
        if !(2_000_000..=20_000_000).contains(&hz) {
            return Err(Error::Other(format!(
                "sample rate {hz} Hz is outside the radios' 2 to 20 MS/s"
            )));
        }
        if (hz as f64) < self.native_rate_hz() * 0.999 {
            return Err(Error::Other(
                "sample rate is below the signal's own (it would alias)".into(),
            ));
        }
        if !(1_000_000.0..=6_000_000_000.0).contains(&self.centre_hz) {
            return Err(Error::Other("centre is outside 1 MHz to 6 GHz".into()));
        }
        if let TxSink::Pluto(p) = &self.sink {
            // The AD9361's synthesiser (an AD9363 Pluto that was not unlocked
            // refuses outside 325-3800 MHz when it is opened).
            if !(70_000_000.0..=6_000_000_000.0).contains(&self.centre_hz) {
                return Err(Error::Other("the Pluto tunes 70 MHz to 6 GHz".into()));
            }
            if !(0.0..=PLUTO_ATTEN_MAX_DB).contains(&p.attenuation_db) {
                return Err(Error::Other("Pluto attenuation is 0 to 89.75 dB".into()));
            }
        }
        if !(-30.0..=-6.0).contains(&self.level_dbfs) {
            return Err(Error::Other("level must be -30 to -6 dBFS".into()));
        }
        if self.video.fps == 0 || self.video.fps > 60 {
            return Err(Error::Other("frame rate must be 1 to 60".into()));
        }
        if self.source.uses_file() && self.input.as_os_str().is_empty() {
            return Err(Error::Other("no input file".into()));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_default_config_never_reaches_the_radio() {
        let c = TxConfig::new("x.mp4".into());
        assert!(!c.sink.is_radio());
        assert!(c.validate().is_ok());
        assert_eq!(c.sample_rate_hz(), 9_142_857);
    }

    #[test]
    fn hackrf_defaults_are_the_safe_ones() {
        let h = HackRfTxConfig::default();
        assert_eq!((h.txvga_db, h.amp), (0, false));
    }

    #[test]
    fn the_narrow_channels_run_the_radio_at_2_msps() {
        let mut c = TxConfig::new("x.mp4".into());
        c.mode.bandwidth = Bandwidth::Mhz1;
        assert_eq!(c.sample_rate_hz(), 2_000_000);
        assert!(c.validate().is_ok());
        assert!(
            (c.occupied_hz() - 0.951e6).abs() < 2e3,
            "{}",
            c.occupied_hz()
        );
        assert!((c.ts_rate_bps() * 8.0 - 24_128_342.25).abs() < 1.0);
        // 1.7 MHz is DVB-T2's only.
        c.mode.bandwidth = Bandwidth::Mhz1_7;
        assert!(c.validate().is_err());
        c.t2 = Some(T2Config::parse("8k-1/16-pp4-16qam-3/4-1.7mhz").unwrap());
        assert!(c.validate().is_ok());
        assert_eq!(c.sample_rate_hz(), 2_000_000);
        assert_eq!(c.bandwidth(), Bandwidth::Mhz1_7);
    }

    #[test]
    fn dvbc_runs_at_its_own_rate() {
        let mut c = TxConfig::new("x.mp4".into());
        c.dvbc = Some(DvbcTx {
            qam: Qam::Qam64,
            symbol_rate: 6.9e6,
        });
        assert!(c.validate().is_ok());
        assert_eq!(c.sample_rate_hz(), 10_000_000);
        assert_eq!(c.native_rate_hz(), 10e6);
        assert!((c.ts_rate_bps() - 6.9e6 * 6.0 * 188.0 / 204.0).abs() < 1e-6);
        assert!((c.occupied_hz() - 7.935e6).abs() < 1.0);
        c.dvbc = Some(DvbcTx {
            qam: Qam::Qam16,
            symbol_rate: 1.74e6,
        });
        assert_eq!(c.sample_rate_hz(), 4_000_000);
        // 1.74 MBd fills 2.0 MHz: 2 MS/s leaves it no room.
        c.rate = TxRate::Fixed(2_000_000);
        assert!(c.validate().is_err());
        c.dvbc = Some(DvbcTx {
            qam: Qam::Qam16,
            symbol_rate: 1.5e6,
        });
        assert!(c.validate().is_ok());
        c.dvbc = Some(DvbcTx {
            qam: Qam::Qam256,
            symbol_rate: 6.9e6,
        });
        assert!(c.validate().is_err(), "2 MS/s cannot hold 7.9 MHz");
    }

    #[test]
    fn rejects_a_rate_the_signal_would_alias_in() {
        let mut c = TxConfig::new("x.mp4".into());
        c.rate = TxRate::Fixed(8_000_000);
        assert!(c.validate().is_err());
    }
}
