// made by CasualArclamp
//! The DVB-C modulator (EN 300 429): transport packets through the outer
//! chain DVB-T shares (energy dispersal, RS(204,188), the I = 12 byte
//! interleaver, §7), cut into m-bit symbols MSB first (§8), the two most
//! significant bits of each differentially coded, mapped (§9) and shaped by
//! the square-root raised-cosine pulse at α = 0.15.
//!
//! The pulse is read at each output sample's own time, so the output can be
//! at any rate (a radio's 10 MS/s for a 6.9 MBd signal, say) with no
//! resampler after it: a table of the pulse at 512 phases of a symbol, the
//! nearest phase's 25 taps against the 25 symbols around (the timing then
//! jitters by at most 1/1024 of a symbol: an error 55 dB down). Unit mean
//! power per sample. About 30 % of a core at 10 MS/s, 50 % at 20 (256-QAM
//! 6.9 MBd; the test `dvbc_speed`).

use decdvbt_core::Iq;
use decdvbt_core::dvbc::{Differential, Qam, ROLL_OFF, rrc};
use decdvbt_dsp::dot::dot_cr;

use crate::outer::OuterEncoder;
use crate::ts::{TS_LEN, TsSource};

/// Symbols each side of the pulse's centre.
const SPAN: usize = 12;
/// Taps of each phase: the symbols an output sample is made of (2·SPAN + 1),
/// padded with zeros to a multiple of eight for the vector dot product.
const TAPS: usize = 32;
/// Phases a symbol period.
const PHASES: usize = 512;

pub struct DvbcModulator {
    qam: Qam,
    ts: Box<dyn TsSource>,
    outer: OuterEncoder,
    diff: Differential,
    bytes: Vec<u8>,
    /// Bits not yet cut into a symbol, MSB first in the low `nbits`.
    acc: u32,
    nbits: usize,
    /// Symbols, `base` the index of `syms[0]`.
    syms: Vec<Iq>,
    base: u64,
    /// For each phase p (the sample p/PHASES of a symbol after symbol k),
    /// the taps for symbols k − SPAN … k + SPAN, in that order.
    phases: Vec<[f32; TAPS]>,
    /// Output samples a symbol, and the next output sample's index.
    ratio: f64,
    n: u64,
    symbol_rate: f64,
}

impl DvbcModulator {
    /// `qam` at `symbol_rate` Bd, sampled at `fs` Hz, carrying `ts`.
    pub fn new(qam: Qam, symbol_rate: f64, fs: f64, ts: Box<dyn TsSource>) -> DvbcModulator {
        // Phase p of symbol k: t = k + p/PHASES; symbol k − SPAN + i is
        // t − (k − SPAN + i) = p/PHASES + SPAN − i symbols from it.
        let phases = (0..=PHASES)
            .map(|p| {
                std::array::from_fn(|i| {
                    if i <= 2 * SPAN {
                        rrc(p as f64 / PHASES as f64 + SPAN as f64 - i as f64, ROLL_OFF) as f32
                    } else {
                        0.0
                    }
                })
            })
            .collect();
        DvbcModulator {
            qam,
            ts,
            outer: OuterEncoder::default(),
            diff: Differential::default(),
            bytes: Vec::new(),
            acc: 0,
            nbits: 0,
            syms: Vec::new(),
            base: 0,
            phases,
            ratio: fs / symbol_rate,
            n: 0,
            symbol_rate,
        }
    }

    pub fn qam(&self) -> Qam {
        self.qam
    }

    /// Symbol rate, Bd.
    pub fn symbol_rate(&self) -> f64 {
        self.symbol_rate
    }

    /// Make symbols until there are at least `upto` (counted from the start).
    fn fill_to(&mut self, upto: u64) {
        let c = self.qam.constellation();
        let m = self.qam.bits();
        let mut pkt = [0u8; TS_LEN];
        while self.base + (self.syms.len() as u64) < upto {
            if self.bytes.is_empty() {
                self.ts.next_packet(&mut pkt);
                self.outer.push_packet(&pkt, &mut self.bytes);
                self.bytes.reverse();
            }
            let b = self.bytes.pop().unwrap();
            self.acc = (self.acc << 8) | u32::from(b);
            self.nbits += 8;
            while self.nbits >= m {
                self.nbits -= m;
                let v = (self.acc >> self.nbits) as usize & ((1 << m) - 1);
                let label = self.diff.encode(v >> (m - 2)) << (m - 2) | (v & ((1 << (m - 2)) - 1));
                self.syms.push(c.points[label]);
            }
            self.acc &= (1 << self.nbits) - 1;
        }
    }

    /// The next `n` output samples, appended to `out`.
    pub fn generate(&mut self, n: usize, out: &mut Vec<Iq>) {
        out.reserve(n);
        let step = 1.0 / self.ratio;
        // The sample's time in symbols, as a whole symbol and a fraction,
        // stepped (and put right from the sample count now and then, so it
        // does not drift).
        let ratio = self.ratio;
        let exact = |n: u64| {
            let t = n as f64 / ratio + SPAN as f64;
            (t as u64, t - t.floor())
        };
        let (mut k, mut frac) = exact(self.n);
        for _ in 0..n {
            if self.n.is_multiple_of(65_536) {
                (k, frac) = exact(self.n);
            }
            self.n += 1;
            // The nearest phase (the last one is the next symbol's first).
            let p = (frac * PHASES as f64 + 0.5) as usize;
            if k + (TAPS - SPAN) as u64 >= self.base + self.syms.len() as u64 {
                self.fill_to(k + (TAPS - SPAN) as u64 + 64);
            }
            let first = (k - SPAN as u64 - self.base) as usize;
            out.push(dot_cr(&self.syms[first..first + TAPS], &self.phases[p]));
            frac += step;
            if frac >= 1.0 {
                let w = frac as u64;
                k += w;
                frac -= w as f64;
            }
        }
        // Drop the symbols no output reaches any more.
        let t = self.n as f64 / self.ratio + SPAN as f64;
        let keep_from = (t as u64).saturating_sub(SPAN as u64 + 1);
        if keep_from > self.base + 4096 {
            let drop = (keep_from - self.base) as usize;
            self.syms.drain(..drop);
            self.base += drop as u64;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ts::TestStream;

    #[test]
    fn unit_power_at_any_rate() {
        for (fs, rs) in [(10e6, 6.9e6), (8e6, 6.875e6), (2e6, 1.74e6)] {
            let mut m = DvbcModulator::new(Qam::Qam64, rs, fs, Box::new(TestStream::default()));
            let mut out = Vec::new();
            m.generate(200_000, &mut out);
            let p: f64 = out[1000..]
                .iter()
                .map(|s| f64::from(s.norm_sqr()))
                .sum::<f64>()
                / (out.len() - 1000) as f64;
            assert!((p - 1.0).abs() < 0.03, "{fs} {rs}: {p}");
        }
    }

    #[test]
    fn at_two_samples_a_symbol_the_even_samples_after_a_matched_filter_are_the_points() {
        use decdvbt_core::dvbc::rrc_taps;
        let mut m = DvbcModulator::new(Qam::Qam16, 1.0, 4.0, Box::new(TestStream::default()));
        let mut x = Vec::new();
        m.generate(40_000, &mut x);
        let h = rrc_taps(4.0, 12, ROLL_OFF);
        let c = Qam::Qam16.constellation();
        let gain = (4.0f32).sqrt();
        let mut worst = 0f32;
        for k in 200..2000usize {
            let centre = 4 * k;
            let mut y = Iq::new(0.0, 0.0);
            for (i, &t) in h.iter().enumerate() {
                y += x[centre + i - h.len() / 2] * t;
            }
            let y = y / gain;
            let p = c.points[c.slice(y)];
            worst = worst.max((y - p).norm());
        }
        assert!(worst < 0.02, "{worst}");
    }
}

#[cfg(test)]
mod bench {
    use super::*;
    use crate::ts::TestStream;
    #[test]
    #[ignore = "benchmark: cargo test --release -p decdvbt-mod dvbc_speed -- --ignored --nocapture"]
    fn dvbc_speed() {
        for fs in [10e6, 20e6] {
            let mut m = DvbcModulator::new(Qam::Qam256, 6.9e6, fs, Box::new(TestStream::default()));
            let mut out = Vec::new();
            m.generate(100_000, &mut out);
            let t0 = std::time::Instant::now();
            for _ in 0..20 {
                out.clear();
                m.generate(500_000, &mut out);
            }
            let s = t0.elapsed().as_secs_f64();
            eprintln!(
                "{:.0} MS/s: {:.0} % of a core",
                fs / 1e6,
                100.0 * s / (1e7 / fs)
            );
        }
    }
}
