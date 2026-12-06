// made by CasualArclamp
//! Record the HackRF at any centre to a cs8 file named so the decoder knows
//! its centre and rate (`…_306.000MHz_10Msps.cs8`).
//!
//! `cargo run --release -p decdvbt-cli --example hackrf_record -- MHZ SECONDS DIR [lna vga] [rate_msps] [filter_mhz] [amp]`
//!
//! `filter_mhz` sets the baseband filter (0: the driver's own, 0.75 of the
//! rate); a wider one lets an off-centre channel through whole.
//!
//! Receive only.

use std::io::Write;

use decdvbt_io::{HackRfGains, HackRfSettings, HackRfSource, IqSource};

fn main() -> anyhow::Result<()> {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let num = |i: usize, d: f64| a.get(i).and_then(|s| s.parse().ok()).unwrap_or(d);
    let (mhz, secs) = (num(0, 306.0), num(1, 3.0));
    let dir = a.get(2).cloned().unwrap_or_else(|| "captures".into());
    let (lna, vga, rate) = (num(3, 16.0) as u16, num(4, 30.0) as u16, num(5, 10.0));
    let amp = a.iter().any(|s| s == "amp");
    let mut src = HackRfSource::open(HackRfSettings {
        center_hz: (mhz * 1e6).round() as u64,
        sample_rate: (rate * 1e6) as u32,
        gains: HackRfGains {
            amp,
            lna_db: lna,
            vga_db: vga,
        },
    })?;
    let path = format!("{dir}/cable_{mhz:.3}MHz_{rate}Msps_lna{lna}_vga{vga}.cs8");
    let mut f = std::io::BufWriter::new(std::fs::File::create(&path)?);
    let ctl = src.control();
    let filter = num(6, 0.0);
    if filter > 0.0 {
        ctl.set_filter_bandwidth(Some((filter * 1e6) as u32))?;
    }
    let mut block = Vec::new();
    // A moment for the radio to settle.
    for _ in 0..8 {
        src.read(&mut block)?;
    }
    let (mut n, mut peak, mut pow) = (0usize, 0f32, 0f64);
    while (n as f64) < secs * rate * 1e6 {
        src.read(&mut block)?;
        for s in &block {
            peak = peak.max(s.re.abs()).max(s.im.abs());
            pow += f64::from(s.norm_sqr());
            let q = |v: f32| (v * 128.0).round().clamp(-128.0, 127.0) as i8 as u8;
            f.write_all(&[q(s.re), q(s.im)])?;
        }
        n += block.len();
    }
    f.flush()?;
    println!(
        "{path}: {n} samples, rms {:.1} dBFS, peak {peak:.2}, {} buffers dropped",
        10.0 * (pow / n as f64).log10(),
        ctl.overflows()
    );
    Ok(())
}
