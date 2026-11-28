// made by CasualArclamp
//! The DVB-C modulator (EN 300 429): transport packets through the outer
//! chain DVB-T shares (energy dispersal, RS(204,188), the I = 12 byte
//! interleaver, §7), cut into m-bit symbols MSB first (§8), the two most
//! significant bits of each differentially coded, mapped (§9) and shaped by
//! the square-root raised-cosine pulse at α = 0.15.
//!
//! The pulse is evaluated at each output sample's own time, from a fine
//! table, so the output can be at any rate (a radio's 10 MS/s for a 6.9 MBd
//! signal, say) with no resampler after it. Unit mean power per sample.

use decdvbt_core::Iq;
use decdvbt_core::dvbc::{Differential, Qam, ROLL_OFF, rrc};

use crate::outer::OuterEncoder;
use crate::ts::{TS_LEN, TsSource};

/// Symbols each side of the pulse's centre.
const SPAN: usize = 12;
/// Table points a symbol period.
const RES: usize = 2048;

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
    /// The pulse from −SPAN−1 to SPAN+1 symbols, RES points a symbol.
    pulse: Vec<f32>,
    /// Output samples a symbol, and the next output sample's index.
    ratio: f64,
    n: u64,
}

impl DvbcModulator {
    /// `qam` at `symbol_rate` Bd, sampled at `fs` Hz, carrying `ts`.
    pub fn new(qam: Qam, symbol_rate: f64, fs: f64, ts: Box<dyn TsSource>) -> DvbcModulator {
        let pulse = (0..=(2 * (SPAN + 1) * RES))
            .map(|i| rrc(i as f64 / RES as f64 - (SPAN + 1) as f64, ROLL_OFF) as f32)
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
            pulse,
            ratio: fs / symbol_rate,
            n: 0,
        }
    }

    pub fn qam(&self) -> Qam {
        self.qam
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

    #[inline]
    fn h(&self, t: f64) -> f32 {
        // t in symbols, |t| ≤ SPAN + 1: linear interpolation in the table.
        let x = (t + (SPAN + 1) as f64) * RES as f64;
        let i = x as usize;
        let f = (x - i as f64) as f32;
        self.pulse[i] + f * (self.pulse[i + 1] - self.pulse[i])
    }

    /// The next `n` output samples, appended to `out`.
    pub fn generate(&mut self, n: usize, out: &mut Vec<Iq>) {
        out.reserve(n);
        for _ in 0..n {
            let t = self.n as f64 / self.ratio + SPAN as f64;
            self.n += 1;
            let k = t as u64;
            let frac = t - k as f64;
            self.fill_to(k + SPAN as u64 + 1);
            let mut y = Iq::new(0.0, 0.0);
            for j in -(SPAN as i64)..=SPAN as i64 {
                let idx = (k as i64 - j) as u64 - self.base;
                y += self.syms[idx as usize] * self.h(frac + j as f64);
            }
            out.push(y);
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
