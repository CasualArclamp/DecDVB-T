// made by CasualArclamp
//! A half-band decimator: halves the rate of a complex stream whose signal
//! fills less than half the band, for the cost of a quarter of its taps.
//!
//! A half-band low-pass (cut-off at a quarter of the input rate) has every
//! other tap zero but the centre one, and is symmetric: an output needs the
//! centre tap and one multiply per pair of the odd taps. A signal up to `pass`
//! of the input rate comes through, and what lies from `0.5 − pass` up — what
//! would fold onto it at half the rate — is taken out first. A cable channel
//! (±3.97 MHz) in a 20 MS/s stream is `pass` = 0.199: 23 taps that are not
//! zero (11 pairs) for 68 dB where it would fold.

use decdvbt_core::Iq;

use crate::resample::bessel_i0;

pub struct HalfBand {
    /// The odd taps h[1], h[3], … from the centre outwards (each used twice).
    odd: Vec<f32>,
    /// Samples not yet done with, and the index in it of the next output's
    /// centre (every other input sample).
    buf: Vec<Iq>,
    next: usize,
}

impl HalfBand {
    /// For a signal filling ±`pass` of the input rate (0 < pass < 0.25),
    /// with about `atten_db` of rejection where it would fold.
    pub fn new(pass: f64, atten_db: f64) -> HalfBand {
        let transition = (0.5 - 2.0 * pass).max(0.02);
        // Kaiser's estimate of the length, made 4k + 3 (a half-band's odd
        // taps then reach the ends).
        let n = ((atten_db - 8.0) / (2.285 * std::f64::consts::TAU * transition)).ceil() as usize;
        let k = n.saturating_sub(3).div_ceil(4).max(1);
        let len = 4 * k + 3;
        let beta = if atten_db > 50.0 {
            0.1102 * (atten_db - 8.7)
        } else {
            0.5842 * (atten_db - 21.0).max(0.0).powf(0.4) + 0.07886 * (atten_db - 21.0).max(0.0)
        };
        let mid = (len / 2) as f64;
        let i0b = bessel_i0(beta);
        let tap = |i: usize| -> f64 {
            let t = i as f64 - mid;
            let sinc = if t == 0.0 {
                0.5
            } else {
                (std::f64::consts::PI * t / 2.0).sin() / (std::f64::consts::PI * t)
            };
            let r = t / mid;
            sinc * bessel_i0(beta * (1.0 - r * r).max(0.0).sqrt()) / i0b
        };
        // The centre is 0.5; the odd taps sum to 0.5 so DC passes at 1.
        let mut odd: Vec<f64> = (0..=k).map(|j| tap(len / 2 + 2 * j + 1)).collect();
        let s: f64 = odd.iter().sum::<f64>() * 2.0;
        for v in &mut odd {
            *v *= 0.5 / s;
        }
        let reach = 2 * odd.len() - 1;
        HalfBand {
            odd: odd.iter().map(|&v| v as f32).collect(),
            // Zeros before the stream: its first sample is the first centre.
            buf: vec![Iq::new(0.0, 0.0); reach],
            next: reach,
        }
    }

    /// Taps that are not zero, for the record.
    pub fn taps(&self) -> usize {
        2 * self.odd.len() + 1
    }

    /// Half as many samples out as in, appended to `out`.
    pub fn process(&mut self, x: &[Iq], out: &mut Vec<Iq>) {
        self.buf.extend_from_slice(x);
        let reach = 2 * self.odd.len() - 1;
        out.reserve(x.len() / 2 + 1);
        let mut c = self.next;
        while c + reach < self.buf.len() {
            let mut acc = self.buf[c] * 0.5;
            for (j, &h) in self.odd.iter().enumerate() {
                let d = 2 * j + 1;
                acc += (self.buf[c - d] + self.buf[c + d]) * h;
            }
            out.push(acc);
            c += 2;
        }
        // Keep what the next outputs reach back to.
        let drop = c - reach;
        self.buf.drain(..drop);
        self.next = c - drop;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(f: f64, n: usize) -> Vec<Iq> {
        (0..n)
            .map(|k| Iq::from_polar(1.0, (std::f64::consts::TAU * (f * k as f64).fract()) as f32))
            .collect()
    }

    fn power(x: &[Iq]) -> f64 {
        x.iter().map(|v| f64::from(v.norm_sqr())).sum::<f64>() / x.len() as f64
    }

    #[test]
    fn the_channel_passes_and_what_would_fold_is_gone() {
        let pass = 3.97 / 20.0;
        let hb = HalfBand::new(pass, 70.0);
        assert!(hb.taps() < 30, "{} taps", hb.taps());
        for (f, want) in [(0.0, 0.0), (0.1, 0.0), (pass, 0.0), (-pass, 0.0)] {
            let mut h = HalfBand::new(pass, 70.0);
            let mut out = Vec::new();
            h.process(&tone(f, 40_000), &mut out);
            let db = 10.0 * power(&out[100..]).log10();
            assert!((db - want).abs() < 0.1, "{f}: {db:.2} dB");
        }
        for f in [0.5 - pass, 0.35, 0.45, -0.32] {
            let mut out = Vec::new();
            let mut h = HalfBand::new(pass, 70.0);
            h.process(&tone(f, 40_000), &mut out);
            let db = 10.0 * power(&out[100..]).log10();
            assert!(db < -65.0, "{f}: {db:.1} dB");
        }
    }

    #[test]
    fn blocks_of_any_size_give_the_same_stream() {
        let x = tone(0.07, 10_001);
        let mut whole = Vec::new();
        HalfBand::new(0.2, 70.0).process(&x, &mut whole);
        let mut h = HalfBand::new(0.2, 70.0);
        let mut parts = Vec::new();
        let mut at = 0;
        for n in [1, 2, 3, 7, 100, 999, 1, 4096, 5000] {
            let e = (at + n).min(x.len());
            h.process(&x[at..e], &mut parts);
            at = e;
        }
        h.process(&x[at..], &mut parts);
        let n = whole.len().min(parts.len());
        assert!(n > 4900);
        for i in 0..n {
            assert!((whole[i] - parts[i]).norm() < 1e-5, "{i}");
        }
    }
}
