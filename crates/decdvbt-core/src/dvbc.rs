// made by CasualArclamp
//! DVB-C (EN 300 429) parameters the modulator and the receiver share: the
//! constellations with their bit labels (§9, figures 7 and 8), the
//! differential coding of the two most significant bits (§8), the
//! square-root raised-cosine pulse (§9, α = 0.15) and the bit rates.
//!
//! **Labels.** A symbol's m bits are numbered as the standard writes them:
//! bit m−1 is I_k, bit m−2 is Q_k (the quadrant), the q = m − 2 low bits
//! place the point inside the quadrant. The low bits of quadrant 1 are laid
//! out by figures 7 and 8; the other quadrants are quadrant 1 turned by π/2,
//! π and 3π/2 (table 1), so turning the whole constellation by a multiple of
//! π/2 changes only the quadrant bits. With the quadrant bits differentially
//! coded, the receiver needs no absolute phase.
//!
//! In quadrant 1 the square constellations (16, 64, 256) are Gray-coded per
//! axis with the axes' bits interleaved: bit 2j holds bit j of the Gray code
//! of the column, bit 2j + 1 bit j of that of the row (figure 8's 256-QAM
//! sub-quadrants are this pattern, mirrored). The cross constellations (32,
//! 128) are tabulated from the figures.

use std::sync::OnceLock;

use crate::Iq;

/// The roll-off of the square-root raised-cosine pulse (§9).
pub const ROLL_OFF: f64 = 0.15;

/// The symbol rate most cable networks use, Bd (6.9 MBd in an 8 MHz
/// channel; annex B's maximum is 6.96).
pub const DEFAULT_SYMBOL_RATE: f64 = 6.9e6;

/// A DVB-C constellation (§9).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Qam {
    Qam16,
    Qam32,
    Qam64,
    Qam128,
    Qam256,
}

impl Qam {
    pub const ALL: [Qam; 5] = [Qam::Qam16, Qam::Qam32, Qam::Qam64, Qam::Qam128, Qam::Qam256];

    pub fn name(self) -> &'static str {
        match self {
            Qam::Qam16 => "16-QAM",
            Qam::Qam32 => "32-QAM",
            Qam::Qam64 => "64-QAM",
            Qam::Qam128 => "128-QAM",
            Qam::Qam256 => "256-QAM",
        }
    }

    /// Bits a symbol carries, m.
    pub fn bits(self) -> usize {
        match self {
            Qam::Qam16 => 4,
            Qam::Qam32 => 5,
            Qam::Qam64 => 6,
            Qam::Qam128 => 7,
            Qam::Qam256 => 8,
        }
    }

    pub fn points(self) -> usize {
        1 << self.bits()
    }

    /// `16`, `64qam`, `QAM256`, `256-QAM`, …
    pub fn parse(s: &str) -> Option<Qam> {
        let digits: String = s.chars().filter(|c| c.is_ascii_digit()).collect();
        Some(match digits.as_str() {
            "16" => Qam::Qam16,
            "32" => Qam::Qam32,
            "64" => Qam::Qam64,
            "128" => Qam::Qam128,
            "256" => Qam::Qam256,
            _ => return None,
        })
    }

    /// The NIT's cable delivery descriptor's modulation field (EN 300 468
    /// table 33: 1 = 16-QAM … 5 = 256-QAM).
    pub fn from_descriptor(code: u8) -> Option<Qam> {
        Qam::ALL.get(usize::from(code).checked_sub(1)?).copied()
    }

    /// The constellation, its labels and its slicer.
    pub fn constellation(self) -> &'static Constellation {
        static C: [OnceLock<Constellation>; 5] = [const { OnceLock::new() }; 5];
        let i = Qam::ALL.iter().position(|&q| q == self).unwrap();
        C[i].get_or_init(|| Constellation::new(self))
    }

    /// Useful (transport stream) bit rate at `symbol_rate` Bd: m bits a
    /// symbol, less the RS parity (188/204).
    pub fn useful_bitrate(self, symbol_rate: f64) -> f64 {
        symbol_rate * self.bits() as f64 * 188.0 / 204.0
    }

    /// The MER (dB) that points spread evenly over the decision cells give
    /// — what an unlocked receiver reads: no MER at or near it shows a lock.
    /// 11.8 dB for 16-QAM up to 24.1 for 256-QAM.
    pub fn random_mer_db(self) -> f64 {
        let s = f64::from(self.constellation().scale);
        // Cells 2s wide: each axis's error uniform over ±s, variance s²/3.
        -10.0 * (2.0 * s * s / 3.0).log10()
    }

    /// Es/N0 (dB) for a pre-RS BER of 2·10⁻⁴ (quasi-error-free after the
    /// RS code), on an ideal channel. EN 300 429 gives no table; these are
    /// the usual figures for the uncoded constellations (ETR 290 / receiver
    /// data sheets).
    pub fn required_es_n0_db(self) -> f64 {
        match self {
            Qam::Qam16 => 15.0,
            Qam::Qam32 => 18.0,
            Qam::Qam64 => 21.0,
            Qam::Qam128 => 24.0,
            Qam::Qam256 => 27.0,
        }
    }
}

/// Quadrant k (0 = I_kQ_k 00, 1 = 10, 2 = 11, 3 = 01): turned k·π/2
/// counter-clockwise from quadrant 1. The quadrant bits (I_k Q_k) of each.
const QUADRANT_BITS: [usize; 4] = [0b00, 0b10, 0b11, 0b01];

/// The quadrant (0…3, counter-clockwise from the first) of a label's two
/// most significant bits I_k Q_k.
#[inline]
pub fn quadrant_of(msbs: usize) -> usize {
    // 00 → 0, 10 → 1, 11 → 2, 01 → 3
    [0, 3, 1, 2][msbs & 3]
}

/// Odd grid coordinates of quadrant 1's points (1, 3, 5, …), indexed by
/// the low bits of the label.
fn quadrant1(qam: Qam) -> Vec<(i32, i32)> {
    let q = qam.bits() - 2;
    let mut out = vec![(0, 0); 1 << q];
    match qam {
        Qam::Qam16 | Qam::Qam64 | Qam::Qam256 => {
            let n = q / 2;
            let side = 1usize << n;
            for ix in 0..side {
                for iy in 0..side {
                    let (gx, gy) = (ix ^ (ix >> 1), iy ^ (iy >> 1));
                    let mut lsb = 0;
                    for j in 0..n {
                        lsb |= ((gx >> j) & 1) << (2 * j);
                        lsb |= ((gy >> j) & 1) << (2 * j + 1);
                    }
                    out[lsb] = (2 * ix as i32 + 1, 2 * iy as i32 + 1);
                }
            }
        }
        Qam::Qam32 => {
            // Figure 7, quadrant 1: rows from the bottom (y = 1, 3, 5).
            const T: [(i32, i32, usize); 8] = [
                (1, 1, 0b000),
                (3, 1, 0b001),
                (5, 1, 0b011),
                (1, 3, 0b100),
                (3, 3, 0b101),
                (5, 3, 0b111),
                (1, 5, 0b110),
                (3, 5, 0b010),
            ];
            for (x, y, l) in T {
                out[l] = (x, y);
            }
        }
        Qam::Qam128 => {
            // Figure 8, quadrant 1: rows from the bottom (y = 1 … 11), the
            // labels left to right (x = 1, 3, …).
            const ROWS: [&[usize]; 6] = [
                &[0b00000, 0b00001, 0b00101, 0b00100, 0b01100, 0b01101],
                &[0b00010, 0b00011, 0b00111, 0b00110, 0b01110, 0b01111],
                &[0b10010, 0b10011, 0b10111, 0b10110, 0b11110, 0b11111],
                &[0b10000, 0b10001, 0b10101, 0b10100, 0b11100, 0b11101],
                &[0b11000, 0b11001, 0b01001, 0b01000],
                &[0b11010, 0b11011, 0b01011, 0b01010],
            ];
            for (r, row) in ROWS.iter().enumerate() {
                for (c, &l) in row.iter().enumerate() {
                    out[l] = (2 * c as i32 + 1, 2 * r as i32 + 1);
                }
            }
        }
    }
    out
}

/// Turn (x, y) by k·π/2 counter-clockwise.
fn turn(x: i32, y: i32, k: usize) -> (i32, i32) {
    match k & 3 {
        0 => (x, y),
        1 => (-y, x),
        2 => (-x, -y),
        _ => (y, -x),
    }
}

/// A constellation: the point of each label, at unit mean energy, and a
/// slicer that finds the nearest point from a grid table.
#[derive(Debug, Clone)]
pub struct Constellation {
    pub qam: Qam,
    /// Point of each label.
    pub points: Vec<Iq>,
    /// Grid coordinates of each label (odd integers).
    pub grid: Vec<(i32, i32)>,
    /// Points per axis of the bounding square (4, 6, 8, 12, 16).
    pub side: usize,
    /// The unit of the grid: a grid coordinate times this is the point.
    pub scale: f32,
    /// Mean of |a|⁴ over mean of |a|² (the constant modulus equaliser's
    /// radius²), at unit mean energy.
    pub cma_r2: f32,
    /// Label of the nearest point for each cell of the side × side grid
    /// (row-major from the bottom left); the cross constellations' empty
    /// corners hold the nearest point there is.
    cells: Vec<u16>,
}

impl Constellation {
    fn new(qam: Qam) -> Constellation {
        let m = qam.bits();
        let q1 = quadrant1(qam);
        let mut grid = vec![(0, 0); 1 << m];
        for (k, &msbs) in QUADRANT_BITS.iter().enumerate() {
            for (lsb, &(x, y)) in q1.iter().enumerate() {
                let label = msbs << (m - 2) | lsb;
                grid[label] = turn(x, y, k);
            }
        }
        let e: f64 = grid
            .iter()
            .map(|&(x, y)| f64::from(x * x + y * y))
            .sum::<f64>()
            / grid.len() as f64;
        let scale = (1.0 / e.sqrt()) as f32;
        let points: Vec<Iq> = grid
            .iter()
            .map(|&(x, y)| Iq::new(x as f32 * scale, y as f32 * scale))
            .collect();
        let m4: f64 = points
            .iter()
            .map(|p| f64::from(p.norm_sqr()).powi(2))
            .sum::<f64>()
            / points.len() as f64;
        let max = grid.iter().map(|&(x, _)| x).max().unwrap();
        let side = (max + 1) as usize;
        let mut cells = vec![0u16; side * side];
        for cy in 0..side {
            for cx in 0..side {
                let (x, y) = (
                    2 * cx as i32 - (side as i32 - 1),
                    2 * cy as i32 - (side as i32 - 1),
                );
                let best = (0..grid.len())
                    .min_by_key(|&l| {
                        let (gx, gy) = grid[l];
                        (gx - x).pow(2) + (gy - y).pow(2)
                    })
                    .unwrap();
                cells[cy * side + cx] = best as u16;
            }
        }
        Constellation {
            qam,
            points,
            grid,
            side,
            scale,
            cma_r2: m4 as f32,
            cells,
        }
    }

    /// The label of the point nearest `z` (z at unit mean energy).
    #[inline]
    pub fn slice(&self, z: Iq) -> usize {
        // The cell, counted from the bottom left. Offset so the value is
        // positive and truncation is floor: no `floor` call, which without
        // SSE4.1 is a libm call costing more than the rest of the slicer.
        let h = (self.side as f32 - 1.0) * 0.5 + 0.5 + 64.0;
        let s = 0.5 / self.scale;
        let top = self.side as i32 - 1;
        let cell =
            |v: f32| -> usize { (((v * s + h).max(0.0) as i32) - 64).clamp(0, top) as usize };
        usize::from(self.cells[cell(z.im) * self.side + cell(z.re)])
    }
}

/// Differential coding of the quadrant bits (§8): the encoder turns the
/// previous symbol's quadrant by the step its two bits A_k B_k name, the
/// decoder reads the step back from the change of quadrant. A_k B_k = 00
/// keeps the quadrant, 10 turns by π/2, 11 by π, 01 by 3π/2 — the Boolean
/// expressions of §8, written as quadrant arithmetic.
#[derive(Debug, Clone, Copy, Default)]
pub struct Differential {
    quadrant: usize,
}

impl Differential {
    /// The symbol's quadrant bits I_k Q_k for the data bits A_k B_k.
    #[inline]
    pub fn encode(&mut self, ab: usize) -> usize {
        self.quadrant = (self.quadrant + quadrant_of(ab)) & 3;
        QUADRANT_BITS[self.quadrant]
    }

    /// The data bits A_k B_k from a received symbol's quadrant bits.
    #[inline]
    pub fn decode(&mut self, ik_qk: usize) -> usize {
        let q = quadrant_of(ik_qk);
        let step = (q + 4 - self.quadrant) & 3;
        self.quadrant = q;
        QUADRANT_BITS[step]
    }
}

/// The square-root raised-cosine pulse with roll-off `alpha`, at t symbol
/// periods from its centre, normalised to h(0) = 1 + α(4/π − 1).
pub fn rrc(t: f64, alpha: f64) -> f64 {
    use std::f64::consts::PI;
    if t.abs() < 1e-9 {
        return 1.0 + alpha * (4.0 / PI - 1.0);
    }
    let x = 4.0 * alpha * t;
    if (x.abs() - 1.0).abs() < 1e-9 {
        let a = PI / (4.0 * alpha);
        return alpha / 2f64.sqrt() * ((1.0 + 2.0 / PI) * a.sin() + (1.0 - 2.0 / PI) * a.cos());
    }
    let num = (PI * t * (1.0 - alpha)).sin() + x * (PI * t * (1.0 + alpha)).cos();
    num / (PI * t * (1.0 - x * x))
}

/// Matched-filter taps at `sps` samples a symbol, `span` symbols each side,
/// scaled to unit energy (so the filter passes noise at its own power and a
/// unit-energy symbol stream comes out at unit energy per symbol).
pub fn rrc_taps(sps: f64, span: usize, alpha: f64) -> Vec<f32> {
    let half = (span as f64 * sps).round() as i64;
    let t: Vec<f64> = (-half..=half).map(|n| rrc(n as f64 / sps, alpha)).collect();
    let e: f64 = t.iter().map(|v| v * v).sum::<f64>().sqrt();
    t.iter().map(|v| (v / e) as f32).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_constellation_has_distinct_points_at_unit_energy() {
        for qam in Qam::ALL {
            let c = qam.constellation();
            assert_eq!(c.points.len(), qam.points());
            let mut g = c.grid.clone();
            g.sort();
            g.dedup();
            assert_eq!(g.len(), qam.points(), "{}", qam.name());
            let e: f32 = c.points.iter().map(|p| p.norm_sqr()).sum::<f32>() / c.points.len() as f32;
            assert!((e - 1.0).abs() < 1e-4);
            // Cross constellations: no point where the corners were cut.
            for &(x, y) in &c.grid {
                assert!(x.abs() < c.side as i32 && y.abs() < c.side as i32);
            }
        }
    }

    #[test]
    fn random_mer_is_what_unlocked_symbols_read() {
        let want = [(Qam::Qam16, 11.8), (Qam::Qam64, 18.0), (Qam::Qam256, 24.1)];
        for (q, db) in want {
            assert!((q.random_mer_db() - db).abs() < 0.1, "{}", q.name());
        }
    }

    #[test]
    fn labels_match_the_figures() {
        // A few points read off figures 7 and 8, as (x, y, label).
        let check = |qam: Qam, x: i32, y: i32, label: usize| {
            assert_eq!(
                qam.constellation().grid[label],
                (x, y),
                "{} {label:b}",
                qam.name()
            );
        };
        check(Qam::Qam16, 1, 3, 0b0010);
        check(Qam::Qam16, -3, 3, 0b1011);
        check(Qam::Qam16, -3, -1, 0b1101);
        check(Qam::Qam16, 3, -1, 0b0110);
        check(Qam::Qam32, 3, 5, 0b00010);
        check(Qam::Qam32, -5, 3, 0b10010);
        check(Qam::Qam32, 5, -1, 0b01110);
        check(Qam::Qam64, 5, 7, 0b001101);
        check(Qam::Qam64, -7, 7, 0b101100);
        check(Qam::Qam128, 11, 1, 0b0001101);
        check(Qam::Qam128, 7, 11, 0b0001010);
        // 256-QAM: the boxed sub-quadrant prefixes of figure 8 are the
        // third and fourth bits from the top.
        check(Qam::Qam256, 1, 1, 0b0000_0000);
        check(Qam::Qam256, 9, 1, 0b0001_0100);
        check(Qam::Qam256, 1, 9, 0b0010_1000);
        check(Qam::Qam256, 9, 9, 0b0011_1100);
        check(Qam::Qam256, 15, 15, 0b0011_0000);
        check(Qam::Qam256, 7, 13, 0b0010_0110);
    }

    #[test]
    fn a_quarter_turn_changes_only_the_quadrant_bits() {
        for qam in Qam::ALL {
            let c = qam.constellation();
            let m = qam.bits();
            for (l, &p) in c.points.iter().enumerate() {
                let turned = Iq::new(-p.im, p.re);
                let l2 = c.slice(turned);
                assert_eq!(l2 & ((1 << (m - 2)) - 1), l & ((1 << (m - 2)) - 1));
                assert_eq!(
                    quadrant_of(l2 >> (m - 2)),
                    (quadrant_of(l >> (m - 2)) + 1) & 3
                );
            }
        }
    }

    #[test]
    fn the_slicer_finds_every_point_and_its_neighbourhood() {
        for qam in Qam::ALL {
            let c = qam.constellation();
            let d = c.scale * 0.9;
            for (l, &p) in c.points.iter().enumerate() {
                for off in [
                    Iq::new(0.0, 0.0),
                    Iq::new(d, 0.0),
                    Iq::new(-d, d * 0.5),
                    Iq::new(0.3 * d, -d),
                ] {
                    assert_eq!(c.slice(p + off), l, "{}", qam.name());
                }
            }
        }
    }

    #[test]
    fn differential_coding_survives_any_quarter_turn() {
        let data = [0b00, 0b10, 0b11, 0b01, 0b01, 0b11, 0b10, 0b00, 0b10];
        for turn in 0..4 {
            let mut enc = Differential::default();
            let mut dec = Differential::default();
            let mut out = Vec::new();
            for &ab in &data {
                let q = quadrant_of(enc.encode(ab));
                out.push(dec.decode(QUADRANT_BITS[(q + turn) & 3]));
            }
            // The first symbol carries the unknown turn; the rest are exact.
            assert_eq!(out[1..], data[1..]);
        }
    }

    #[test]
    fn the_boolean_expressions_of_section_8_agree() {
        // I_k = ¬(A⊕B)·(A⊕I_{k−1}) + (A⊕B)·(A⊕Q_{k−1}),
        // Q_k = ¬(A⊕B)·(B⊕Q_{k−1}) + (A⊕B)·(B⊕I_{k−1}).
        for (prev, &bits) in QUADRANT_BITS.iter().enumerate() {
            for ab in 0..4usize {
                let (a, b) = (ab >> 1, ab & 1);
                let (ip, qp) = (bits >> 1, bits & 1);
                let x = a ^ b;
                let i = if x == 0 { a ^ ip } else { a ^ qp };
                let q = if x == 0 { b ^ qp } else { b ^ ip };
                let mut enc = Differential { quadrant: prev };
                assert_eq!(enc.encode(ab), i << 1 | q, "prev {prev} ab {ab:02b}");
            }
        }
    }

    #[test]
    fn rrc_is_a_nyquist_pulse_squared() {
        // The pulse convolved with itself is zero at every other symbol.
        let sps = 8.0;
        let h = rrc_taps(sps, 16, ROLL_OFF);
        let n = h.len();
        let conv = |lag: usize| -> f64 {
            (0..n)
                .filter(|&i| i + lag < n)
                .map(|i| f64::from(h[i]) * f64::from(h[i + lag]))
                .sum()
        };
        assert!((conv(0) - 1.0).abs() < 1e-5);
        for k in 1..6 {
            assert!(conv(k * sps as usize).abs() < 2e-3, "{k} {}", conv(k * 8));
        }
    }
}
