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

/// A cable channel at `rs` with neighbours 8 MHz either side (a loaded cable
/// band), as a radio at `fs` gives it: made at 20 MS/s and, for a slower
/// radio, filtered and resampled to its rate (its filter keeps the
/// neighbours from folding in). C/N `cn` dB.
fn loaded(rs: f64, fs: f64, qam: Qam, seconds: f64, cn: f64) -> Vec<Iq> {
    let wide = 20e6;
    let n = (seconds * wide) as usize;
    let mut me = DvbcModulator::new(qam, rs, wide, Box::new(TestStream::default()));
    let mut up = DvbcModulator::new(Qam::Qam256, 6.9e6, wide, Box::new(TestStream::default()));
    let mut down = DvbcModulator::new(Qam::Qam256, 6.9e6, wide, Box::new(TestStream::default()));
    let (mut a, mut b, mut c) = (Vec::new(), Vec::new(), Vec::new());
    me.generate(n, &mut a);
    up.generate(n, &mut b);
    down.generate(n, &mut c);
    let w = std::f64::consts::TAU * 8e6 / wide;
    let mixed: Vec<Iq> = (0..n)
        .map(|k| {
            let p = (w * k as f64) as f32;
            a[k] + b[k] * Iq::from_polar(1.0, p) + c[k] * Iq::from_polar(1.0, -p)
        })
        .collect();
    let at_fs = if (fs - wide).abs() < 1.0 {
        mixed
    } else {
        let mut r = decdvbt_dsp::Resampler::for_rates(wide, fs, 0.9 * fs).expect("resampler");
        let mut o = Vec::new();
        r.process(&mixed, &mut o);
        o
    };
    let ch = Channel {
        cn_db: Some(cn),
        seed: 11,
        ..Channel::default()
    };
    let mut out = Vec::new();
    RadioSim::new(&ch, fs, 1.0, rs).process(&at_fs, &mut out);
    out
}

#[test]
fn the_symbol_rate_is_found_next_to_neighbours() {
    use decdvbt_rx::dvbc::estimate_symbol_rate;
    for fs in [10e6, 20e6] {
        for rs in [6.9e6, 6.875e6, 6.111e6] {
            let x = loaded(rs, fs, Qam::Qam64, 0.06, 30.0);
            let e = estimate_symbol_rate(&x, fs).expect("a rate");
            eprintln!(
                "{:.0} MS/s, {:.3} MBd: found {:.1} Bd, line {:.0}x, width {:.2} MHz",
                fs / 1e6,
                rs / 1e6,
                e.rate,
                e.strength,
                e.width / 1e6
            );
            assert!((e.rate - rs).abs() < 100.0, "{} for {rs}", e.rate);
        }
    }
    // Noise has no clock.
    let mut noise = Vec::new();
    let ch = Channel {
        cn_db: Some(0.0),
        seed: 3,
        ..Channel::default()
    };
    RadioSim::new(&ch, 10e6, 1e-6, 1e6).process(&vec![Iq::new(0.0, 0.0); 600_000], &mut noise);
    assert!(estimate_symbol_rate(&noise, 10e6).is_none());
}

#[test]
fn the_receiver_finds_the_rate_and_decodes() {
    use decdvbt_rx::dvbc::DvbcAuto;
    let fs = 10e6;
    let x = loaded(6.875e6, fs, Qam::Qam64, 0.12, 32.0);
    let mut rx = DvbcAuto::new(fs, 0.0, None, None);
    let mut ts = Vec::new();
    for b in x.chunks(65_536) {
        rx.push(b);
        rx.take_ts(&mut ts);
    }
    let s = rx.status();
    let good = ts
        .as_chunks::<TS_LEN>()
        .0
        .iter()
        .filter(|p| check_test_payload(p.as_slice()).is_some())
        .count();
    eprintln!(
        "auto: {:?} {:?} {:.1} Bd, MER {:.1}, good {good}",
        s.state,
        s.qam,
        rx.estimate().map_or(0.0, |e| e.rate),
        s.mer_db
    );
    assert_eq!(s.state, DvbcState::Locked);
    assert_eq!(s.qam, Some(Qam::Qam64));
    assert!(good > 1000);
}

#[test]
fn the_scopes_and_the_channel_come_from_the_equaliser() {
    let fs = 10e6;
    let ch = Channel {
        paths: cable(),
        cn_db: Some(36.0),
        seed: 4,
        ..Channel::default()
    };
    let rs = 6.9e6;
    let mut m = DvbcModulator::new(Qam::Qam64, rs, fs, Box::new(TestStream::default()));
    let mut prop = ChannelSim::new(&ch, fs, 1.0);
    let mut radio = RadioSim::new(&ch, fs, prop.carrier_power(), rs);
    let mut rx = DvbcReceiver::new(
        fs,
        0.0,
        DvbcConfig {
            qam: Some(Qam::Qam64),
            ..DvbcConfig::default()
        },
    );
    let (mut a, mut b, mut c) = (Vec::new(), Vec::new(), Vec::new());
    let mut scopes = None;
    for _ in 0..16 {
        a.clear();
        b.clear();
        c.clear();
        m.generate(65_536, &mut a);
        prop.process(&a, &mut b);
        radio.process(&b, &mut c);
        rx.request_scopes();
        rx.push(&c);
        scopes = rx.take_scopes().or(scopes);
    }
    let s = scopes.expect("scopes");
    assert_eq!(s.dvbc, Some(Qam::Qam64));
    assert!(s.data.len() > 1000 && s.tps.len() == s.data.len());
    let m = rx.measure().expect("measurements");
    // The 0.35 µs echo at −14 dB and the 1.1 µs one at −22.
    eprintln!("echoes: {:?}", m.echoes);
    let near = |d: f32, db: f32| {
        m.echoes
            .iter()
            .any(|e| (e.delay_us - d).abs() < 0.08 && (e.db - db).abs() < 3.0)
    };
    assert!(near(0.35, -14.0) && near(1.1, -22.0));
    let ripple = m.gain_db.iter().cloned().fold(f32::MIN, f32::max)
        - m.gain_db.iter().cloned().fold(f32::MAX, f32::min);
    assert!(
        ripple > 2.0,
        "an echo at −14 dB ripples the response: {ripple}"
    );
}

#[test]
fn a_mirrored_spectrum_is_found() {
    use decdvbt_rx::dvbc::DvbcAuto;
    for qam in [Qam::Qam64, Qam::Qam256] {
        let fs = 10e6;
        let ch = Channel {
            cfo_hz: 15_000.0,
            cn_db: Some(qam.required_es_n0_db() + 9.0),
            seed: 6,
            ..Channel::default()
        };
        let rs = 6.9e6;
        let mut m = DvbcModulator::new(qam, rs, fs, Box::new(TestStream::default()));
        let mut radio = RadioSim::new(&ch, fs, 1.0, rs);
        let mut rx = DvbcAuto::new(fs, 0.0, None, None);
        let (mut a, mut c) = (Vec::new(), Vec::new());
        let mut ts = Vec::new();
        for _ in 0..(0.25 * fs) as usize / 65_536 {
            a.clear();
            c.clear();
            m.generate(65_536, &mut a);
            radio.process(&a, &mut c);
            // I and Q swapped: the spectrum mirrored.
            for v in &mut c {
                *v = Iq::new(v.im, v.re);
            }
            rx.push(&c);
            rx.take_ts(&mut ts);
        }
        let s = rx.status();
        let good = ts
            .as_chunks::<TS_LEN>()
            .0
            .iter()
            .filter(|p| check_test_payload(p.as_slice()).is_some())
            .count();
        eprintln!(
            "mirrored {}: {:?} {:?} inverted {} acq {} MER {:.1} good {good}",
            qam.name(),
            s.state,
            s.qam,
            s.inverted,
            s.acquisitions,
            s.mer_db
        );
        assert_eq!(s.state, DvbcState::Locked);
        assert!(s.inverted);
        assert_eq!(s.qam, Some(qam));
        assert!(good > 500);
    }
}

#[test]
fn narrow_channels_have_their_rate_found_and_decode() {
    use decdvbt_rx::dvbc::{DvbcAuto, estimate_symbol_rate};
    // EN 300 429 annex B's narrow examples: 3.42–3.48 and 1.74 MBd, on a
    // 10 MS/s radio and on a HackRF's lowest, 2 MS/s.
    for (rs, fs) in [(3.48e6, 10e6), (1.74e6, 10e6), (1.74e6, 2e6), (0.5e6, 2e6)] {
        let ch = Channel {
            cn_db: Some(30.0),
            cfo_hz: 3_000.0,
            seed: 8,
            ..Channel::default()
        };
        let mut m = DvbcModulator::new(Qam::Qam64, rs, fs, Box::new(TestStream::default()));
        let mut radio = RadioSim::new(&ch, fs, 1.0, rs);
        let (mut a, mut x) = (Vec::new(), Vec::new());
        // 0.6 s: a narrow channel's symbols come slowly.
        m.generate((0.6 * fs) as usize, &mut a);
        radio.process(&a, &mut x);
        let e = estimate_symbol_rate(&x[..(1 << 19).min(x.len())], fs).expect("a rate");
        assert!((e.rate - rs).abs() < 30.0, "{} for {rs} at {fs}", e.rate);
        let mut rx = DvbcAuto::new(fs, 0.0, None, None);
        let mut ts = Vec::new();
        for b in x.chunks(65_536) {
            rx.push(b);
            rx.take_ts(&mut ts);
        }
        let s = rx.status();
        let good = ts
            .as_chunks::<TS_LEN>()
            .0
            .iter()
            .filter(|p| check_test_payload(p.as_slice()).is_some())
            .count();
        eprintln!(
            "{:.3} MBd at {:.0} MS/s: found {:.1}, {:?}, MER {:.1}, good {good}",
            rs / 1e6,
            fs / 1e6,
            e.rate,
            s.state,
            s.mer_db
        );
        assert_eq!(s.state, DvbcState::Locked);
        assert!(good > 100);
    }
}

#[test]
fn a_channel_off_the_radios_centre() {
    use decdvbt_rx::dvbc::DvbcAuto;
    // 20 MS/s with the channel 2.5 MHz up (the half-band path, shifted
    // first) and 10 MS/s with it 0.6 MHz down (the shift-only path).
    for (fs, off, rs) in [(20e6, 2.5e6, 6.111e6), (10e6, -0.6e6, 6.875e6)] {
        let ch = Channel {
            cn_db: Some(32.0),
            seed: 12,
            ..Channel::default()
        };
        let mut m = DvbcModulator::new(Qam::Qam64, rs, fs, Box::new(TestStream::default()));
        let mut radio = RadioSim::new(&ch, fs, 1.0, rs);
        let (mut a, mut c) = (Vec::new(), Vec::new());
        m.generate((0.12 * fs) as usize, &mut a);
        let w = std::f64::consts::TAU * off / fs;
        for (k, v) in a.iter_mut().enumerate() {
            *v *= Iq::from_polar(1.0, (w * k as f64).rem_euclid(std::f64::consts::TAU) as f32);
        }
        radio.process(&a, &mut c);
        let mut rx = DvbcAuto::new(fs, off, None, None);
        let mut ts = Vec::new();
        for b in c.chunks(65_536) {
            rx.push(b);
            rx.take_ts(&mut ts);
        }
        let s = rx.status();
        let good = ts
            .as_chunks::<TS_LEN>()
            .0
            .iter()
            .filter(|p| check_test_payload(p.as_slice()).is_some())
            .count();
        eprintln!(
            "{:.0} MS/s, {:+.1} MHz off: {:?} {:.4} MBd MER {:.1} good {good}",
            fs / 1e6,
            off / 1e6,
            s.state,
            s.symbol_rate / 1e6,
            s.mer_db
        );
        assert_eq!(s.state, DvbcState::Locked);
        assert!(good > 1000);
    }
}
