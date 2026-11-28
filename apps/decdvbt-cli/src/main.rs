// made by CasualArclamp
//! DecDVB-T command line.
//!
//! - `channels`, `channel`: the UHF channel plan.
//! - `scan`: step the radio (`--radio hackrf|airspy`) over the UK channels and say which look like
//!   digital TV (a flat 7.6 MHz block with steep shoulders).
//! - `modulate`: a DVB-T test signal as an IQ file, through a channel with
//!   multipath, fading, noise and the radio's faults.
//! - `sound`: lock to a DVB-T signal in a capture or on the HackRF and list
//!   its paths (delay, Doppler, strength).
//! - `decode`: run the receiver over a capture (or the HackRF): the transport
//!   stream, the signal's quality and the services in it.
//! - `capture`: run the receive engine on the HackRF (or replay a file) for a
//!   few seconds, print level, drops and CPU, and optionally record the IQ.
//!   The headless check of the front end, and the first CPU benchmark.
//!
//! T2 arrives with M6.

mod decode;
mod modulate;
mod sound;
mod source;

use std::path::PathBuf;
use std::time::{Duration, Instant};

use anyhow::{Context, Result, bail};
use clap::{Parser, Subcommand};
use decdvbt_core::SampleFormat;
use decdvbt_core::channel::{
    all_channels, bandwidth_hz, centre_hz, channel_at, channel_label, parse_channel,
};
use decdvbt_core::dvbt::Bandwidth;
use decdvbt_engine::{Command as RxCommand, CpuGauge, Rx, RxOptions, Stage, spectral_cn_db};
use decdvbt_io::{IqFileReader, IqSource, format_from_path, name_hint};

#[derive(Parser)]
#[command(name = "decdvbt", version, about = "DVB-T / DVB-T2 receiver")]
struct Cli {
    /// Country whose channel plan names the channels: eu (default), uk or au.
    #[arg(long, global = true, default_value = "eu", value_parser = parse_country)]
    country: decdvbt_core::channel::Plan,
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// List the country's channels (--country eu|uk|au) and their centre frequencies.
    Channels,
    /// One channel's centre frequency ("C34", "34"), or the channel holding a
    /// frequency in MHz ("578").
    Channel { which: String },
    /// Step the radio over the channels of the plan (`--country eu|uk|au|cable`)
    /// and report each one's level and whether it looks like a DVB-T/T2 (or,
    /// on cable, a DVB-C) block.
    Scan {
        #[arg(long, default_value_t = 24)]
        lna: u16,
        #[arg(long, default_value_t = 20)]
        vga: u16,
        #[arg(long)]
        amp: bool,
        #[command(flatten)]
        radio: source::RadioArgs,
        /// Dwell on each channel, seconds.
        #[arg(long, default_value_t = 0.6)]
        dwell: f64,
        /// Then tune each channel that looks like digital TV and say whether
        /// it is DVB-T or DVB-T2 (and the mode), listening for this many
        /// seconds at most (0: do not).
        #[arg(long, default_value_t = 0.0)]
        classify: f64,
    },
    /// Run the channel sounder: lock to a DVB-T signal and list its paths.
    Sound(Box<sound::SoundArgs>),
    /// Decode a DVB-T or DVB-T2 signal to a transport stream and report on it.
    Decode(Box<decode::DecodeArgs>),
    /// Make a DVB-T test signal as an IQ file, optionally through a channel.
    Modulate(Box<modulate::ModulateArgs>),
    /// Run the receive engine for a few seconds and report what it sees.
    Capture {
        /// A UHF channel ("C34") for the radio, or an IQ file to replay.
        source: String,
        /// Sample rate, MS/s (10 holds one 8 MHz channel; an Airspy takes its nearest: 10 or 2.5 on an R2, 6 or 3 on a Mini).
        #[arg(long, default_value_t = 10.0)]
        rate: f64,
        /// Seconds to run.
        #[arg(long, default_value_t = 5.0)]
        seconds: f64,
        /// Record the IQ (cs8) to this file.
        #[arg(long)]
        record: Option<PathBuf>,
        /// HackRF LNA gain, dB (0-40, steps of 8).
        #[arg(long, default_value_t = 24)]
        lna: u16,
        /// HackRF VGA gain, dB (0-62, steps of 2).
        #[arg(long, default_value_t = 20)]
        vga: u16,
        /// HackRF RF amplifier (+14 dB).
        #[arg(long)]
        amp: bool,
        #[command(flatten)]
        radio: source::RadioArgs,
        /// Sample rate of a raw IQ file, MS/s, when its name does not say.
        #[arg(long, default_value_t = 10.0)]
        file_rate: f64,
    },
}

fn parse_country(s: &str) -> Result<decdvbt_core::channel::Plan, String> {
    decdvbt_core::channel::Plan::parse(s)
        .ok_or_else(|| format!("unknown country {s:?} (eu, uk, au)"))
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    decdvbt_core::channel::set_plan(cli.country);
    match cli.command {
        Command::Channels => {
            for n in all_channels() {
                println!(
                    "{:<4} {:>7.3} MHz",
                    channel_label(n),
                    centre_hz(n).unwrap() / 1e6
                );
            }
        }
        Command::Channel { which } => {
            if let Some(n) = parse_channel(&which) {
                println!(
                    "{} {:.3} MHz",
                    channel_label(n),
                    centre_hz(n).unwrap() / 1e6
                );
            } else if let Ok(mhz) = which.parse::<f64>() {
                match channel_at(mhz * 1e6) {
                    Some(n) => println!(
                        "{} {:.3} MHz",
                        channel_label(n),
                        centre_hz(n).unwrap() / 1e6
                    ),
                    None => bail!("{mhz} MHz is not in a channel (E5–E12, 21–69)"),
                }
            } else {
                bail!("not a channel or a frequency: {which}");
            }
        }
        Command::Modulate(a) => modulate::run(*a)?,
        Command::Sound(a) => sound::run(*a)?,
        Command::Decode(a) => decode::run(*a)?,
        Command::Scan {
            lna,
            vga,
            amp,
            radio,
            dwell,
            classify,
        } => scan(lna, vga, amp, &radio, dwell, classify)?,
        Command::Capture {
            source,
            rate,
            seconds,
            record,
            lna,
            vga,
            amp,
            radio,
            file_rate,
        } => capture(
            &source, rate, seconds, record, lna, vga, amp, &radio, file_rate,
        )?,
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn capture(
    source: &str,
    rate: f64,
    seconds: f64,
    record: Option<PathBuf>,
    lna: u16,
    vga: u16,
    amp: bool,
    radio: &source::RadioArgs,
    file_rate: f64,
) -> Result<()> {
    let (src, drops): (Box<dyn IqSource>, Option<decdvbt_engine::DropProbe>) =
        match parse_channel(source) {
            Some(n) => live(n, rate, lna, vga, amp, radio)?,
            None => {
                let path = PathBuf::from(source);
                let fmt = format_from_path(&path).unwrap_or(SampleFormat::Cs8);
                let hint = name_hint(&path);
                let r = IqFileReader::open(
                    &path,
                    fmt,
                    hint.sample_rate.unwrap_or(file_rate * 1e6),
                    1 << 17,
                )
                .with_context(|| format!("cannot open {source}"))?
                .with_center_freq(hint.center_hz.unwrap_or(0.0));
                (Box::new(r), None)
            }
        };
    println!("{}", src.describe());
    let rx = Rx::start(src, RxOptions::default(), drops);
    if let Some(p) = record {
        rx.send(RxCommand::Record(Some(p)));
    }
    let mut cpu = CpuGauge::default();
    let t0 = Instant::now();
    let mut rows = 0usize;
    // The spectral C/N of the channel under the centre, smoothed over rows.
    let mut cn: Option<f32> = None;
    while t0.elapsed().as_secs_f64() < seconds && rx.running() {
        std::thread::sleep(Duration::from_millis(500));
        for r in rx.take_rows() {
            rows += 1;
            let ch = channel_at(r.center_hz);
            let bw = if ch.and_then(bandwidth_hz) == Some(7e6) {
                Bandwidth::Mhz7
            } else {
                Bandwidth::Mhz8
            };
            if let Some(e) = ch
                .and_then(centre_hz)
                .and_then(|v| spectral_cn_db(&r.db, r.center_hz, r.sample_rate, v, bw))
            {
                cn = Some(cn.map_or(e, |c| c + 0.1 * (e - c)));
            }
        }
        let s = rx.stats();
        let [src_load, rec_load, spec_load, ..] = s.load.percent;
        println!(
            "{:5.1} s  rms {:6.1} dBFS  peak {:.2}  clip {:4.2}%  dropped {}  rows {}  \
             C/N {}  CPU {:5.1}%  [{}: {:.1}%  {}: {:.1}%  {}: {:.1}%]{}",
            t0.elapsed().as_secs_f64(),
            s.rms_dbfs,
            s.peak,
            s.clip_percent,
            s.dropped,
            rows,
            cn.map_or("  - ".into(), |c| format!("{c:4.1}")),
            cpu.poll(),
            Stage::Source.name(),
            src_load,
            Stage::Record.name(),
            rec_load,
            Stage::Spectrum.name(),
            spec_load,
            s.error.map(|e| format!("  ERROR {e}")).unwrap_or_default()
        );
    }
    Ok(())
}

/// What one channel's averaged spectrum says (10 MS/s, 4096 bins).
struct ChannelLook {
    /// Mean power over the middle 7.0 MHz, dBFS per bin.
    inband_db: f32,
    /// Spread of the in-band bins after smoothing over 100 kHz, dB (a
    /// DVB-T/T2 block is flat; a band of narrow carriers is not).
    ripple_db: f32,
    /// In-band mean less the mean of the gaps either side of the 7.61 MHz
    /// occupied band, dB: steep shoulders mean a block.
    shoulder_db: f32,
}

fn look(db: &[f32], rate: f64) -> ChannelLook {
    let bin_hz = rate / db.len() as f64;
    let at = |hz: f64| (db.len() as f64 / 2.0 + hz / bin_hz).round() as usize;
    let mean_db = |r: std::ops::Range<usize>| {
        // Average in power, report in dB.
        let p = r.clone().map(|i| 10f32.powf(db[i] / 10.0)).sum::<f32>() / r.len() as f32;
        10.0 * p.log10()
    };
    let inband = at(-3.4e6)..at(3.4e6);
    // The gap between this block (to ±3.805 MHz) and a neighbour's (from
    // ±4.195 MHz), either side.
    let edges = (mean_db(at(-4.1e6)..at(-3.9e6)) + mean_db(at(3.9e6)..at(4.1e6))) / 2.0;
    let k = (100e3 / bin_hz).round().max(1.0) as usize;
    let smooth: Vec<f32> = db[inband.clone()]
        .chunks(k)
        .map(|c| c.iter().sum::<f32>() / c.len() as f32)
        .collect();
    let (lo, hi) = smooth
        .iter()
        .fold((f32::MAX, f32::MIN), |(l, h), &v| (l.min(v), h.max(v)));
    let inband_db = mean_db(inband);
    ChannelLook {
        inband_db,
        ripple_db: hi - lo,
        shoulder_db: inband_db - edges,
    }
}

fn scan(
    lna: u16,
    vga: u16,
    amp: bool,
    radio: &source::RadioArgs,
    dwell: f64,
    classify: f64,
) -> Result<()> {
    let first = all_channels().next().unwrap();
    // On cable: 20 MS/s (at 10 the HackRF's filter cuts a 6.9 MBd channel's
    // edges) and the cable receiver for --classify.
    let cable = decdvbt_core::channel::plan().is_cable();
    let (src, drops) = live(first, if cable { 20.0 } else { 10.0 }, lna, vga, amp, radio)?;
    let rx = Rx::start(src, RxOptions::default(), drops);
    if cable {
        rx.send(RxCommand::Cable(Some(decdvbt_engine::CableAsk::default())));
    }
    println!("chan   MHz     inband   ripple  shoulder  over floor");
    let mut looks = Vec::new();
    for n in all_channels() {
        rx.send(RxCommand::Retune(centre_hz(n).unwrap()));
        std::thread::sleep(Duration::from_millis(150));
        rx.take_rows();
        // Rows keep coming at 20 a second; average what the dwell gives.
        std::thread::sleep(Duration::from_secs_f64(dwell));
        let rows = rx.take_rows();
        let Some(rate) = rows.first().map(|r| r.sample_rate) else {
            bail!("no data from the HackRF");
        };
        let bins = rows[0].db.len();
        let mut avg = vec![0f32; bins];
        for r in &rows {
            for (a, v) in avg.iter_mut().zip(&r.db) {
                *a += 10f32.powf(v / 10.0) / rows.len() as f32;
            }
        }
        let avg: Vec<f32> = avg.iter().map(|p| 10.0 * p.log10()).collect();
        looks.push((n, look(&avg, rate)));
    }
    // The floor: the quietest quarter of the channels (their mean).
    let mut levels: Vec<f32> = looks.iter().map(|(_, l)| l.inband_db).collect();
    levels.sort_by(|a, b| a.total_cmp(b));
    let floor =
        levels[..levels.len().div_ceil(4)].iter().sum::<f32>() / levels.len().div_ceil(4) as f32;
    for (n, l) in looks {
        let over = l.inband_db - floor;
        // Well over the floor with a step at the edges: a block of OFDM.
        let tv = over > 8.0 && l.shoulder_db > 6.0;
        let what = if tv && classify > 0.0 {
            classify_channel(&rx, n, classify)
        } else if tv {
            "<- digital TV?".to_string()
        } else {
            String::new()
        };
        println!(
            "{:<5} {:6.1}  {:6.1}  {:6.1}  {:7.1}  {:9.1}  {what}",
            channel_label(n),
            centre_hz(n).unwrap() / 1e6,
            l.inband_db,
            l.ripple_db,
            l.shoulder_db,
            over,
        );
    }
    Ok(())
}

/// Tune channel `n` and let the receiver say what the signal is: DVB-T or
/// DVB-T2, and its mode, within `seconds`.
fn classify_channel(rx: &Rx, n: u8, seconds: f64) -> String {
    use decdvbt_rx::auto::Standard;
    let centre = centre_hz(n).unwrap();
    rx.send(RxCommand::Retune(centre));
    std::thread::sleep(Duration::from_millis(300));
    rx.send(RxCommand::Decode(Some(centre)));
    let t0 = Instant::now();
    let mut verdict = format!("digital TV? (no lock in {seconds:.0} s)");
    while t0.elapsed().as_secs_f64() < seconds {
        std::thread::sleep(Duration::from_millis(200));
        let u = rx.take_decoder();
        if let Some(c) = &u.dvbc {
            use decdvbt_rx::dvbc::DvbcState;
            if c.state == DvbcState::Locked {
                verdict = format!(
                    "DVB-C {} {:.4} MBd, MER {:.1} dB, RS {} of {} blocks lost",
                    c.qam.map_or("?", |q| q.name()),
                    c.symbol_rate / 1e6,
                    c.mer_db,
                    c.outer.uncorrectable,
                    c.outer.blocks
                );
                break;
            }
            if c.symbol_rate > 0.0 {
                verdict = format!(
                    "DVB-C? {:.4} MBd carrier, no lock in {seconds:.0} s{}",
                    c.symbol_rate / 1e6,
                    c.qam
                        .map_or(String::new(), |q| format!(" (best guess {})", q.name()))
                );
            }
            continue;
        }
        match u.standard {
            Standard::Dvbt2 => {
                if let Some(t2) = &u.t2
                    && let (Some(m), Some(p)) = (&t2.mode, &t2.plp)
                    && t2.decoding
                {
                    verdict = format!(
                        "DVB-T2 {} {}{}, {} {} GI {}, MER {:.1} dB",
                        p.qam.name(),
                        p.rate,
                        if p.rotated { " rotated" } else { "" },
                        m.fft.name(),
                        m.pp,
                        m.guard,
                        t2.snr_db
                    );
                    break;
                }
            }
            Standard::Dvbt => {
                if let Some(t) = u.status.tps.filter(|_| u.status.decoding) {
                    verdict = format!(
                        "DVB-T {} {}, {} guard {}, MER {:.1} dB",
                        t.modulation.name(),
                        t.rate_hp.name(),
                        t.fft.name(),
                        t.guard.name(),
                        u.status.snr_db
                    );
                    break;
                }
            }
            Standard::Searching => {}
        }
    }
    rx.send(RxCommand::Decode(None));
    verdict
}

/// A live radio at channel `n` with the HackRF's `lna/vga/amp` (the Airspy
/// uses its own flags in `radio`).
fn live(
    n: u8,
    rate: f64,
    lna: u16,
    vga: u16,
    amp: bool,
    radio: &source::RadioArgs,
) -> Result<(Box<dyn IqSource>, Option<decdvbt_engine::DropProbe>)> {
    source::open_live(n, rate, Some(source::Gains { amp, lna, vga }), radio)
}
