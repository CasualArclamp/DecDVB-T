// made by CasualArclamp
//! Sweep the HackRF over the cable band and print the power spectral density
//! in 1 MHz steps, with each step's ADC level: where the cable network's
//! QAM carriers are (8 MHz flat blocks) and whether the gains suit them.
//!
//! `cargo run --release -p decdvbt-cli --example cable_survey -- [from_mhz to_mhz] [lna vga] [amp]`
//!
//! Receive only.

use std::time::Duration;

use decdvbt_core::Iq;
use decdvbt_io::{HackRfGains, HackRfSettings, HackRfSource, IqSource};
use rustfft::FftPlanner;

const RATE: f64 = 20e6;
const NFFT: usize = 1024;
/// MHz of each 20 MS/s capture used: the middle, clear of the filter's edges.
const USE_MHZ: f64 = 16.0;

fn main() -> anyhow::Result<()> {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let num = |i: usize, d: f64| a.get(i).and_then(|s| s.parse().ok()).unwrap_or(d);
    let (from, to) = (num(0, 106.0), num(1, 866.0));
    let (lna, vga) = (num(2, 16.0) as u16, num(3, 16.0) as u16);
    let amp = a.iter().any(|s| s == "amp");
    let mut src = HackRfSource::open(HackRfSettings {
        center_hz: ((from + USE_MHZ / 2.0) * 1e6) as u64,
        sample_rate: RATE as u32,
        gains: HackRfGains {
            amp,
            lna_db: lna,
            vga_db: vga,
        },
    })?;
    let fft = FftPlanner::<f32>::new().plan_fft_forward(NFFT);
    let win: Vec<f32> = (0..NFFT)
        .map(|i| 0.5 - 0.5 * (std::f32::consts::TAU * i as f32 / NFFT as f32).cos())
        .collect();
    let mut block = Vec::new();
    let mut centre = from + USE_MHZ / 2.0;
    eprintln!("lna {lna} vga {vga} amp {amp}");
    while centre - USE_MHZ / 2.0 < to {
        src.retune(centre * 1e6)?;
        std::thread::sleep(Duration::from_millis(20));
        let mut psd = vec![0f64; NFFT];
        let (mut frames, mut peak, mut pow) = (0, 0f32, 0f64);
        let mut n = 0usize;
        while frames < 200 {
            src.read(&mut block)?;
            for c in block.as_chunks::<NFFT>().0 {
                let mut buf: Vec<Iq> = c.iter().zip(&win).map(|(s, w)| *s * *w).collect();
                for s in c {
                    peak = peak.max(s.re.abs()).max(s.im.abs());
                    pow += f64::from(s.norm_sqr());
                    n += 1;
                }
                fft.process(&mut buf);
                for (p, v) in psd.iter_mut().zip(&buf) {
                    *p += f64::from(v.norm_sqr());
                }
                frames += 1;
            }
        }
        let bin_hz = RATE / NFFT as f64;
        // 1 MHz cells across the used span, skipping the DC spike's cell.
        let cells = USE_MHZ as i32;
        let mut line = Vec::new();
        for c in 0..cells {
            let lo = -USE_MHZ / 2.0 + c as f64;
            let mut acc = 0.0;
            let mut k = 0;
            let mut f = lo * 1e6;
            while f < (lo + 1.0) * 1e6 {
                if f.abs() > 150e3 {
                    let b = ((f / bin_hz).round() as i64).rem_euclid(NFFT as i64) as usize;
                    acc += psd[b];
                    k += 1;
                }
                f += bin_hz;
            }
            let db = 10.0 * (acc / k.max(1) as f64 / frames as f64).log10();
            line.push((centre + lo + 0.5, db));
        }
        println!(
            "# centre {centre:.0} MHz: ADC rms {:.1} dBFS, peak {:.2}",
            10.0 * (pow / n as f64).log10(),
            peak
        );
        for (f, db) in line {
            if f < to {
                println!("{f:.1} {db:.1}");
            }
        }
        centre += USE_MHZ;
    }
    Ok(())
}
