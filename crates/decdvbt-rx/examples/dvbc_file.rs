// made by CasualArclamp
//! Run the DVB-C receiver over a cs8 capture and dump the last scope
//! symbols (carrier-corrected, as f32 pairs) for a look offline.
//!
//! `cargo run --release -p decdvbt-rx --example dvbc_file -- FILE RATE_MSPS QAM SECONDS OUT.f32 [MBD]`

use std::io::{Read, Write};

use decdvbt_core::Iq;
use decdvbt_core::dvbc::Qam;
use decdvbt_rx::dvbc::{DvbcConfig, DvbcReceiver};

fn main() -> anyhow::Result<()> {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let fs: f64 = a[1].parse::<f64>()? * 1e6;
    let qam = Qam::parse(&a[2]);
    let secs: f64 = a[3].parse()?;
    let mut f = std::fs::File::open(&a[0])?;
    let mut rx = DvbcReceiver::new(
        fs,
        0.0,
        DvbcConfig {
            qam,
            symbol_rate: a.get(5).map_or(Ok(6.9), |s| s.parse::<f64>())? * 1e6,
            ..DvbcConfig::default()
        },
    );
    let mut raw = vec![0u8; 2 * 262_144];
    let mut done = 0.0;
    let mut ts = Vec::new();
    while done < secs * fs {
        let n = f.read(&mut raw)?;
        if n < 2 {
            break;
        }
        let block: Vec<Iq> = raw[..n]
            .as_chunks::<2>()
            .0
            .iter()
            .map(|&[i, q]| Iq::new(i as i8 as f32 / 128.0, q as i8 as f32 / 128.0))
            .collect();
        rx.push(&block);
        rx.take_ts(&mut ts);
        done += block.len() as f64;
    }
    let s = rx.status();
    eprintln!("{:?} {:?} MER {:.1}", s.state, s.qam, s.mer_db);
    let mut o = std::fs::File::create(&a[4])?;
    for z in rx.scope() {
        o.write_all(&z.re.to_le_bytes())?;
        o.write_all(&z.im.to_le_bytes())?;
    }
    let taps = rx.eq_taps();
    eprintln!(
        "taps |w|: {}",
        taps.iter()
            .map(|t| format!("{:.2}", t.norm()))
            .collect::<Vec<_>>()
            .join(" ")
    );
    Ok(())
}
