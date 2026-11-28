// made by CasualArclamp
//! DVB-C end to end: the modulator, a cable channel (echoes, noise, the
//! radio's carrier and clock offsets), the receiver, and the test stream's
//! packets counted at the far end.

use decdvbt_core::Iq;
use decdvbt_core::dvbc::Qam;
use decdvbt_mod::channel::{Channel, ChannelSim, Path, RadioSim};
use decdvbt_mod::dvbc::DvbcModulator;
use decdvbt_mod::ts::{TS_LEN, TestStream, check_test_payload};
use decdvbt_rx::dvbc::{DvbcConfig, DvbcReceiver, DvbcState, DvbcStatus};

struct Run {
    status: DvbcStatus,
    good: usize,
    /// Packets the test stream sent while the receiver was locked, roughly:
    /// the counter's span over the good packets.
    span: usize,
}

fn run(qam: Qam, rs: f64, fs: f64, ch: &Channel, seconds: f64, given: Option<Qam>) -> Run {
    let mut m = DvbcModulator::new(qam, rs, fs, Box::new(TestStream::default()));
    let mut prop = ChannelSim::new(ch, fs, 1.0);
    // C/N against the symbol rate: Es/N0.
    let mut radio = RadioSim::new(ch, fs, prop.carrier_power(), rs);
    let mut rx = DvbcReceiver::new(
        fs,
        0.0,
        DvbcConfig {
            symbol_rate: rs,
            qam: given,
            eq_taps: std::env::var("DVBC_TAPS")
                .ok()
                .and_then(|t| t.parse().ok())
                .unwrap_or(32),
        },
    );
    let total = (seconds * fs) as usize;
    let block = 65_536;
    let (mut a, mut b, mut c) = (Vec::new(), Vec::new(), Vec::new());
    let mut ts = Vec::new();
    let mut done = 0;
    let mut busy = std::time::Duration::ZERO;
    while done < total {
        a.clear();
        b.clear();
        c.clear();
        m.generate(block, &mut a);
        prop.process(&a, &mut b);
        radio.process(&b, &mut c);
        let t0 = std::time::Instant::now();
        rx.push(&c);
        busy += t0.elapsed();
        rx.take_ts(&mut ts);
        done += block;
    }
    let mut good = 0;
    let (mut first, mut last) = (None, 0);
    for p in ts.as_chunks::<TS_LEN>().0 {
        if let Some(n) = check_test_payload(p) {
            good += 1;
            first.get_or_insert(n);
            last = n;
        }
    }
    let span = first.map_or(0, |f| (last - f + 1) as usize);
    let status = rx.status();
    eprintln!(
        "receiver: {:.0} % of one core ({:?})",
        100.0 * busy.as_secs_f64() / seconds,
        rx.status().profile
    );
    eprintln!(
        "{} {:.3} MBd @ {:.1} MS/s: {:?} {:?} MER {:.1} dB, CFO {:.0} Hz, SCO {:.1} ppm, acq {}, \
         good {good} of {span}, RS {}/{}/{} (clean/corr/bad)",
        qam.name(),
        rs / 1e6,
        fs / 1e6,
        status.state,
        status.qam.map(|q| q.name()),
        status.mer_db,
        status.cfo_hz,
        status.sco_ppm,
        status.acquisitions,
        status.outer.clean,
        status.outer.corrected,
        status.outer.uncorrectable,
    );
    Run { status, good, span }
}

fn cable() -> Vec<Path> {
    vec![
        Path::echo(0.0, 0.0),
        Path {
            phase_deg: 70.0,
            ..Path::echo(0.35, -14.0)
        },
        Path {
            phase_deg: -130.0,
            ..Path::echo(1.1, -22.0)
        },
    ]
}

fn assert_clean(r: &Run) {
    assert_eq!(r.status.state, DvbcState::Locked);
    assert!(r.good > 1000, "only {} good packets", r.good);
    // Every packet after lock arrives intact.
    assert!(
        r.span - r.good <= 2,
        "{} of {} lost",
        r.span - r.good,
        r.span
    );
}

#[test]
fn qam64_clean_with_offsets() {
    let ch = Channel {
        cfo_hz: 37_000.0,
        sco_ppm: 25.0,
        cn_db: Some(35.0),
        seed: 3,
        ..Channel::default()
    };
    let r = run(Qam::Qam64, 6.9e6, 10e6, &ch, 0.12, Some(Qam::Qam64));
    assert_clean(&r);
}

#[test]
fn qam256_through_cable_echoes() {
    let ch = Channel {
        paths: cable(),
        cfo_hz: -12_000.0,
        sco_ppm: -18.0,
        cn_db: Some(36.0),
        seed: 5,
        ..Channel::default()
    };
    let r = run(Qam::Qam256, 6.9e6, 10e6, &ch, 0.15, Some(Qam::Qam256));
    assert_clean(&r);
}

#[test]
fn every_constellation_is_found_blind() {
    for qam in Qam::ALL {
        let ch = Channel {
            paths: cable(),
            cfo_hz: 5_000.0,
            sco_ppm: 10.0,
            cn_db: Some(qam.required_es_n0_db() + 10.0),
            seed: 7,
            ..Channel::default()
        };
        let r = run(qam, 6.875e6, 10e6, &ch, 0.12, None);
        assert_eq!(r.status.qam, Some(qam));
        assert_clean(&r);
    }
}

#[test]
fn a_radio_at_twenty_ms_s_with_a_neighbour() {
    // HackRF at 20 MS/s: the front filters and the interpolator reads
    // downwards. A second channel 8 MHz up must not get in.
    let fs = 20e6;
    let ch = Channel {
        cfo_hz: 2_000.0,
        cn_db: Some(32.0),
        seed: 9,
        ..Channel::default()
    };
    let rs = 6.9e6;
    let mut m = DvbcModulator::new(Qam::Qam64, rs, fs, Box::new(TestStream::default()));
    let mut n = DvbcModulator::new(Qam::Qam256, rs, fs, Box::new(TestStream::default()));
    let mut radio = RadioSim::new(&ch, fs, 1.0, rs);
    let mut rx = DvbcReceiver::new(
        fs,
        0.0,
        DvbcConfig {
            symbol_rate: rs,
            ..DvbcConfig::default()
        },
    );
    let (mut a, mut b, mut c) = (Vec::new(), Vec::new(), Vec::new());
    let mut ts = Vec::new();
    let mut k = 0u64;
    for _ in 0..(0.12 * fs) as usize / 65_536 {
        a.clear();
        b.clear();
        c.clear();
        m.generate(65_536, &mut a);
        n.generate(65_536, &mut b);
        for (x, y) in a.iter_mut().zip(&b) {
            let ph = std::f64::consts::TAU * 8e6 / fs * k as f64;
            *x += *y * Iq::from_polar(1.0, ph as f32);
            k += 1;
        }
        radio.process(&a, &mut c);
        rx.push(&c);
        rx.take_ts(&mut ts);
    }
    let good = ts
        .as_chunks::<TS_LEN>()
        .0
        .iter()
        .filter(|p| check_test_payload(p.as_slice()).is_some())
        .count();
    let s = rx.status();
    eprintln!(
        "20 MS/s: {:?} {:?} MER {:.1} good {good}",
        s.state, s.qam, s.mer_db
    );
    assert_eq!(s.state, DvbcState::Locked);
    assert_eq!(s.qam, Some(Qam::Qam64));
    assert!(good > 1000);
}

/// For exploring: `DVBC_QAM=256 DVBC_CN=36 DVBC_ECHO=1 cargo test -p
/// decdvbt-rx --test dvbc_loopback explore -- --ignored --nocapture`.
#[test]
#[ignore = "exploration"]
fn explore() {
    let env = |k: &str, d: &str| std::env::var(k).unwrap_or_else(|_| d.to_string());
    let qam = Qam::parse(&env("DVBC_QAM", "256")).unwrap();
    let ch = Channel {
        paths: if env("DVBC_ECHO", "1") == "1" {
            cable()
        } else {
            Vec::new()
        },
        cfo_hz: env("DVBC_CFO", "0").parse().unwrap(),
        sco_ppm: env("DVBC_SCO", "0").parse().unwrap(),
        cn_db: env("DVBC_CN", "36").parse().ok(),
        seed: 5,
        ..Channel::default()
    };
    let fs: f64 = env("DVBC_FS", "10e6").parse().unwrap();
    run(
        qam,
        6.9e6,
        fs,
        &ch,
        env("DVBC_SECONDS", "0.1").parse().unwrap(),
        Some(qam),
    );
}
