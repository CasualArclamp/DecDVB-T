// made by CasualArclamp
//! The DVB-C receiver (EN 300 429): a single QAM carrier, from the radio's
//! samples to transport packets.
//!
//! 1. **Front.** The radio's DC offset is taken out (it would sit in the
//!    middle of the channel, under the constellation), the channel is
//!    shifted to DC; a radio faster than two
//!    samples a symbol is filtered first (`Ddc`), so nothing folds in when
//!    the interpolator reads it at the slower rate.
//! 2. **Interpolation** to two samples a symbol, at positions the timing
//!    loop sets (the Kaiser-sinc [`Interpolator`] the OFDM receivers use),
//!    a chunk of 64 symbols at a time.
//! 3. **Matched filter** (square-root raised cosine, α = 0.15) and AGC.
//! 4. **Timing**: Gardner's detector over the chunk, a proportional-integral
//!    loop on the interpolator's position and step. At α = 0.15 the detector
//!    is weak and noisy, so the loop is slow: it only has to hold the
//!    sampling clock; the equaliser takes the timing phase.
//! 5. **Equaliser**: a fractionally spaced (T/2) FIR, blind at first (the
//!    constant modulus algorithm, which needs neither the carrier nor the
//!    constellation), then decision directed (LMS) once the carrier is in.
//!    Cable networks' echoes are short and strong — mismatched taps and
//!    amplifiers — and 256-QAM does not decode without it.
//! 6. **Carrier**: from the blind equaliser's output, the fourth power of
//!    the symbols (a line at four times the offset whatever the QAM) gives
//!    the frequency, fourth-power phases over windows refine it and set the
//!    phase; the constellation is then chosen (if not given) as the one the
//!    symbols sit on best, and a decision-directed PLL takes over.
//! 7. **Decisions**: the nearest point, the quadrant bits differentially
//!    decoded (so the π/2 ambiguity of the carrier does not matter), m bits
//!    a symbol MSB first into bytes, and the outer chain DVB-T shares
//!    ([`OuterDecoder`]: sync hunt at any bit alignment, deinterleaver, RS,
//!    descrambling).
//!
//! A carrier that will not settle, or a transport stream that does not
//! come, sends the receiver back to the blind equaliser.

use std::f64::consts::{PI, TAU};
use std::time::{Duration, Instant};

use decdvbt_core::Iq;
use decdvbt_core::dvbc::{Constellation, Differential, Qam, ROLL_OFF, rrc_taps};
use decdvbt_dsp::dc::DcBlocker;
use decdvbt_dsp::ddc::Ddc;
use decdvbt_dsp::dot::fir_cr;
use rustfft::FftPlanner;

use crate::interp::{AFTER, BEFORE, Interpolator, Planar};
use crate::outer::{OuterDecoder, OuterStats};

/// Output samples (two a symbol) worked out at a time.
const CHUNK: usize = 128;
const CHUNK_SYMS: usize = CHUNK / 2;
/// Matched filter half-length, symbols.
const MF_SPAN: usize = 10;
/// Gardner's detector slope for a raised-cosine pulse at α = 0.15, per
/// symbol of timing error, at unit power.
const GARDNER_K: f64 = 0.47;
/// Timing loop gains, per chunk: wide while the blind equaliser converges,
/// narrow once decisions are made (Gardner's self-noise at α = 0.15 is the
/// MER limit of a wide loop).
const TIMING_KP: [f64; 2] = [0.05, 0.01];
const TIMING_KI: [f64; 2] = [0.0008, 0.00004];
/// Carrier loop gains, per symbol.
const PLL_KP: f64 = 0.004;
const PLL_KI: f64 = 4e-6;
/// Pre-cursor taps of the equaliser (samples after the centre).
const EQ_PRE: usize = 8;
/// Symbols the blind equaliser runs before the carrier is looked for.
const CMA_SYMBOLS: u64 = 50_000;
/// The blind equaliser's step (times the taps) as it goes: coarse to fine.
fn cma_mu(count: u64) -> f32 {
    match count {
        0..10_000 => 2e-3,
        10_000..30_000 => 6e-4,
        _ => 2e-4,
    }
}
/// Symbols the carrier and the constellation are found from.
const ACQ_LEN: usize = 8192;
/// Symbols over which a fourth-power phase is taken.
const PHASE_WIN: usize = 128;
/// Symbols without a transport stream lock after which the carrier is
/// looked for again.
const TS_TIMEOUT: u64 = 2_000_000;
/// MER (dB) under which the carrier counts as lost (this far under what the
/// constellation needs, and at least this far over what unlocked symbols
/// read: 24 dB on 256-QAM's grid, where "needs less 6" would be under it),
/// and for how long.
const LOST_MER_MARGIN_DB: f64 = 6.0;
const LOST_OVER_RANDOM_DB: f64 = 3.0;
const LOST_SYMBOLS: u64 = 200_000;
/// Chunks the AGC settles over before the equaliser starts.
const WARM_CHUNKS: u32 = 32;
/// Symbols kept for the constellation scope.
const SCOPE_LEN: usize = 4096;

/// What the receiver is told.
#[derive(Debug, Clone, Copy)]
pub struct DvbcConfig {
    /// Symbol rate, Bd.
    pub symbol_rate: f64,
    /// The constellation; `None` finds it.
    pub qam: Option<Qam>,
    /// Equaliser taps (at T/2).
    pub eq_taps: usize,
}

impl Default for DvbcConfig {
    fn default() -> Self {
        DvbcConfig {
            symbol_rate: decdvbt_core::dvbc::DEFAULT_SYMBOL_RATE,
            qam: None,
            eq_taps: 32,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DvbcState {
    /// The blind equaliser is converging.
    #[default]
    Equalising,
    /// The carrier is locked and decisions are made; the transport stream
    /// may not be locked yet.
    Carrier,
    /// Transport packets are coming.
    Locked,
}

impl DvbcState {
    pub fn name(self) -> &'static str {
        match self {
            DvbcState::Equalising => "equalising",
            DvbcState::Carrier => "carrier",
            DvbcState::Locked => "locked",
        }
    }
}

/// Time spent in each stage (the project measures CPU per stage).
#[derive(Debug, Clone, Copy, Default)]
pub struct DvbcProfile {
    /// Shift, filter, the planar copy.
    pub front: Duration,
    /// Interpolation to two samples a symbol.
    pub interp: Duration,
    /// Matched filter, AGC and the timing detector.
    pub mf: Duration,
    /// Equaliser, carrier, decisions and bits.
    pub symbols: Duration,
    /// Deinterleaver, RS, descrambling.
    pub outer: Duration,
}

#[derive(Debug, Clone, Default)]
pub struct DvbcStatus {
    pub state: DvbcState,
    pub qam: Option<Qam>,
    pub symbol_rate: f64,
    /// Modulation error ratio of the decisions, dB.
    pub mer_db: f32,
    /// Carrier offset from the tuned frequency, Hz.
    pub cfo_hz: f64,
    /// The signal's symbol clock against the radio's, ppm.
    pub sco_ppm: f64,
    pub symbols: u64,
    /// Times the carrier was (re)acquired.
    pub acquisitions: u32,
    pub outer: OuterStats,
    pub profile: DvbcProfile,
}

enum Front {
    /// Shift only: the interpolator reads the radio's rate upwards.
    Nco {
        phasor: (f64, f64),
        step: (f64, f64),
        n: u32,
    },
    /// Shift, filter and (perhaps) decimate.
    Ddc(Ddc),
}

impl Front {
    fn new(fs_in: f64, offset_hz: f64, symbol_rate: f64) -> (Front, f64) {
        if fs_in < 2.0 * symbol_rate * 1.02 {
            let w = -TAU * offset_hz / fs_in;
            (
                Front::Nco {
                    phasor: (1.0, 0.0),
                    step: (w.cos(), w.sin()),
                    n: 0,
                },
                fs_in,
            )
        } else {
            let bw = (symbol_rate * (1.0 + ROLL_OFF) * 1.04).min(fs_in);
            let d = Ddc::new(fs_in, offset_hz, bw);
            let r = d.out_rate();
            (Front::Ddc(d), r)
        }
    }

    fn process(&mut self, x: &[Iq], out: &mut Vec<Iq>) {
        match self {
            Front::Ddc(d) => d.process(x, out),
            Front::Nco { phasor, step, n } => {
                out.reserve(x.len());
                if *step == (1.0, 0.0) {
                    out.extend_from_slice(x);
                    return;
                }
                for &s in x {
                    let p = Iq::new(phasor.0 as f32, phasor.1 as f32);
                    out.push(s * p);
                    *phasor = (
                        phasor.0 * step.0 - phasor.1 * step.1,
                        phasor.0 * step.1 + phasor.1 * step.0,
                    );
                    *n += 1;
                    if n.is_multiple_of(1024) {
                        let m = phasor.0.hypot(phasor.1);
                        *phasor = (phasor.0 / m, phasor.1 / m);
                    }
                }
            }
        }
    }
}

enum Mode {
    Cma { count: u64 },
    Track { since: u64, bad: u64 },
}

pub struct DvbcReceiver {
    cfg: DvbcConfig,
    /// The radio's DC offset (a HackRF's centre spike) taken out first.
    dc: DcBlocker,
    dc_buf: Vec<Iq>,
    front: Front,
    interp: Interpolator,
    /// The front's output (planar, for the interpolator's SIMD), and the
    /// next interpolation position in it.
    front_out: Vec<Iq>,
    buf: Planar,
    pos: f64,
    /// Front samples per output sample, nominal, and the loop's correction.
    step0: f64,
    integ: f64,
    chunk: Vec<Iq>,
    mf_rev: Vec<f32>,
    mf_in: Vec<Iq>,
    mf_out: Vec<Iq>,
    power: f64,
    warm: u32,
    /// The last strobe of the previous chunk (Gardner).
    last_strobe: Iq,
    /// Equaliser input history (planar); `next` is the next strobe's index.
    eq_re: Vec<f32>,
    eq_im: Vec<f32>,
    next: usize,
    eq: Fse,
    /// The constellation decisions are made against.
    qam: Qam,
    mode: Mode,
    acq: Vec<Iq>,
    /// The carrier taken out (e^{−jφ}), and its frequency in radians a
    /// symbol.
    rot: Iq,
    freq: f64,
    mer_acc: f64,
    diff: Differential,
    bits: u32,
    nbits: usize,
    bytes: Vec<u8>,
    outer: OuterDecoder,
    ts: Vec<u8>,
    scope: Vec<Iq>,
    scope_at: usize,
    /// Constellations not to try in the next search (each failed one is
    /// struck off until all have been).
    struck: Vec<Qam>,
    status: DvbcStatus,
}

impl DvbcReceiver {
    /// A receiver for samples at `fs_in` Hz whose channel sits at
    /// `vfo_offset_hz` from the centre.
    pub fn new(fs_in: f64, vfo_offset_hz: f64, cfg: DvbcConfig) -> DvbcReceiver {
        let (front, fs) = Front::new(fs_in, vfo_offset_hz, cfg.symbol_rate);
        let mf = rrc_taps(2.0, MF_SPAN, ROLL_OFF);
        let mf_rev: Vec<f32> = mf.iter().rev().copied().collect();
        let n = cfg.eq_taps.max(EQ_PRE + 4);
        let mut rx = DvbcReceiver {
            cfg: DvbcConfig { eq_taps: n, ..cfg },
            dc: DcBlocker::new(fs_in),
            dc_buf: Vec::new(),
            front,
            interp: Interpolator::new(),
            front_out: Vec::new(),
            buf: Planar::default(),
            pos: BEFORE as f64 + 1.0,
            step0: fs / (2.0 * cfg.symbol_rate),
            integ: 0.0,
            chunk: Vec::new(),
            mf_in: vec![Iq::new(0.0, 0.0); mf_rev.len() - 1],
            mf_rev,
            mf_out: Vec::new(),
            power: 0.0,
            warm: 0,
            last_strobe: Iq::new(0.0, 0.0),
            eq_re: Vec::new(),
            eq_im: Vec::new(),
            next: 0,
            eq: Fse::default(),
            qam: cfg.qam.unwrap_or(Qam::Qam64),
            mode: Mode::Cma { count: 0 },
            acq: Vec::with_capacity(ACQ_LEN),
            rot: Iq::new(1.0, 0.0),
            freq: 0.0,
            mer_acc: 1.0,
            diff: Differential::default(),
            bits: 0,
            nbits: 0,
            bytes: Vec::new(),
            outer: OuterDecoder::new(),
            ts: Vec::new(),
            scope: Vec::with_capacity(SCOPE_LEN),
            scope_at: 0,
            struck: Vec::new(),
            status: DvbcStatus {
                symbol_rate: cfg.symbol_rate,
                ..DvbcStatus::default()
            },
        };
        rx.restart();
        rx
    }

    /// Back to the blind equaliser, the taps a single spike.
    fn restart(&mut self) {
        let n = self.cfg.eq_taps;
        self.eq = Fse::spike(n, n - 1 - EQ_PRE);
        self.mode = Mode::Cma { count: 0 };
        self.acq.clear();
        self.status.state = DvbcState::Equalising;
        self.status.qam = self.cfg.qam;
        self.qam = self.cfg.qam.unwrap_or(Qam::Qam64);
        self.outer.reset();
    }

    pub fn status(&self) -> DvbcStatus {
        let mut s = self.status.clone();
        s.outer = self.outer.stats;
        s.sco_ppm = -self.integ * 1e6;
        s
    }

    /// Transport packets decoded since the last call, appended to `out`.
    pub fn take_ts(&mut self, out: &mut Vec<u8>) {
        out.append(&mut self.ts);
    }

    /// The last symbols decided on, carrier-corrected (unit mean energy).
    pub fn scope(&self) -> Vec<Iq> {
        let mut v = self.scope[self.scope_at..].to_vec();
        v.extend_from_slice(&self.scope[..self.scope_at]);
        v
    }

    /// The equaliser's taps (T/2 apart, the centre `eq_centre()`).
    pub fn eq_taps(&self) -> Vec<Iq> {
        self.eq.taps()
    }

    pub fn eq_centre(&self) -> usize {
        self.cfg.eq_taps - 1 - EQ_PRE
    }

    /// Feed the radio's samples.
    pub fn push(&mut self, block: &[Iq]) {
        let t0 = Instant::now();
        self.dc_buf.clear();
        self.dc_buf.extend_from_slice(block);
        self.dc.process(&mut self.dc_buf);
        self.front_out.clear();
        self.front.process(&self.dc_buf, &mut self.front_out);
        self.buf.re.extend(self.front_out.iter().map(|c| c.re));
        self.buf.im.extend(self.front_out.iter().map(|c| c.im));
        self.status.profile.front += t0.elapsed();
        loop {
            let step = self.step0 * (1.0 + self.integ);
            let last = self.pos + CHUNK as f64 * step;
            if last + AFTER as f64 + 2.0 >= self.buf.len() as f64 {
                break;
            }
            let t0 = Instant::now();
            self.chunk.clear();
            self.interp
                .resample_planar(&self.buf, self.pos, step, CHUNK, &mut self.chunk);
            self.pos += CHUNK as f64 * step;
            self.status.profile.interp += t0.elapsed();
            self.process_chunk();
        }
        let drop = (self.pos as usize).saturating_sub(BEFORE + 2);
        if drop > 0 {
            self.buf.re.drain(..drop);
            self.buf.im.drain(..drop);
            self.pos -= drop as f64;
        }
    }

    fn process_chunk(&mut self) {
        let t0 = Instant::now();
        // Matched filter.
        self.mf_in.extend_from_slice(&self.chunk);
        self.mf_out.clear();
        fir_cr(&self.mf_in, &self.mf_rev, &mut self.mf_out);
        let keep = self.mf_rev.len() - 1;
        self.mf_in.drain(..self.mf_in.len() - keep);

        // AGC to unit power a sample: quick while it settles (the matched
        // filter starts on zeros), slow after.
        let p = self
            .mf_out
            .iter()
            .map(|s| f64::from(s.norm_sqr()))
            .sum::<f64>()
            / CHUNK as f64;
        let a = if self.warm < WARM_CHUNKS { 0.3 } else { 0.02 };
        self.power = if self.power == 0.0 {
            p
        } else {
            self.power + a * (p - self.power)
        };
        let g = (1.0 / self.power.max(1e-20)).sqrt() as f32;
        for s in &mut self.mf_out {
            *s *= g;
        }

        // Gardner: strobes on the odd samples, the even ones between.
        let mut e = 0.0f64;
        let mut prev = self.last_strobe;
        for &[mid, strobe] in self.mf_out.as_chunks::<2>().0 {
            e += f64::from(((strobe - prev) * mid.conj()).re);
            prev = strobe;
        }
        self.last_strobe = prev;
        let tau = (e / CHUNK_SYMS as f64 / GARDNER_K).clamp(-0.5, 0.5);
        let narrow = usize::from(matches!(self.mode, Mode::Track { .. }));
        self.pos -= TIMING_KP[narrow] * tau * 2.0 * self.step0;
        self.integ -= TIMING_KI[narrow] * tau / CHUNK_SYMS as f64;
        self.integ = self.integ.clamp(-500e-6, 500e-6);
        if self.warm < WARM_CHUNKS {
            // Nothing for the equaliser until the level has settled.
            self.warm += 1;
            self.status.profile.mf += t0.elapsed();
            return;
        }

        let t1 = Instant::now();
        self.status.profile.mf += t1 - t0;
        // Equaliser and decisions, symbol by symbol, as far as the
        // pre-cursor taps have their samples.
        let n = self.cfg.eq_taps;
        if self.eq_re.is_empty() {
            // Zeros before the first chunk; its odd samples are strobes.
            self.eq_re.resize(n, 0.0);
            self.eq_im.resize(n, 0.0);
            self.next = n + 1;
        }
        self.eq_re.extend(self.mf_out.iter().map(|c| c.re));
        self.eq_im.extend(self.mf_out.iter().map(|c| c.im));
        while self.next + EQ_PRE < self.eq_re.len() {
            let start = self.next + EQ_PRE + 1 - n;
            self.symbol(start);
            self.next += 2;
        }
        let drop = (self.next + EQ_PRE + 1 - n) & !1;
        if drop > 0 {
            self.eq_re.drain(..drop);
            self.eq_im.drain(..drop);
            self.next -= drop;
        }
        let t2 = Instant::now();
        self.status.profile.symbols += t2 - t1;
        if !self.bytes.is_empty() {
            self.outer.push(&self.bytes, &mut self.ts);
            self.bytes.clear();
        }
        self.status.profile.outer += t2.elapsed();
    }

    fn symbol(&mut self, start: usize) {
        let n = self.cfg.eq_taps;
        let (xr, xi) = (&self.eq_re[start..start + n], &self.eq_im[start..start + n]);
        let y = self.eq.output(xr, xi);
        self.status.symbols += 1;
        match &mut self.mode {
            Mode::Cma { count } => {
                *count += 1;
                let r2 = self.qam.constellation().cma_r2;
                let err = y * (r2 - y.norm_sqr());
                let mu = cma_mu(*count) / n as f32;
                self.eq.update(err * mu, xr, xi);
                if *count > CMA_SYMBOLS {
                    self.acq.push(y);
                    if self.acq.len() == ACQ_LEN {
                        self.acquire();
                    }
                }
            }
            Mode::Track { since, bad } => {
                *since += 1;
                let c: &Constellation = self.qam.constellation();
                let rot = self.rot;
                let r = y * rot;
                let label = c.slice(r);
                let d = c.points[label];
                let pe = f64::from((r * d.conj()).im / d.norm_sqr().max(1e-6));
                // Decision-directed PLL, a noise bandwidth of about 1/1000
                // of the symbol rate (7 kHz at 6.9 MBd).
                let dphi = (self.freq + PLL_KP * pe) as f32;
                // e^{−j·dφ} for a small angle, to third order.
                let d2 = dphi * dphi;
                self.rot = rot * Iq::new(1.0 - 0.5 * d2, -dphi * (1.0 - d2 / 6.0));
                self.freq += PLL_KI * pe;
                if since.is_multiple_of(256) {
                    self.rot /= self.rot.norm();
                }
                let err = d - r;
                let mu = if *since < 100_000 { 3e-3 } else { 1e-3 } / n as f32;
                self.eq.update(err * rot.conj() * mu, xr, xi);
                self.mer_acc += 2e-4 * (f64::from(err.norm_sqr()) - self.mer_acc);
                if self.scope.len() < SCOPE_LEN {
                    self.scope.push(r);
                } else {
                    self.scope[self.scope_at] = r;
                    self.scope_at = (self.scope_at + 1) % SCOPE_LEN;
                }

                // Bits.
                let m = self.qam.bits();
                let ab = self.diff.decode(label >> (m - 2));
                let v = (ab << (m - 2)) | (label & ((1 << (m - 2)) - 1));
                self.bits = (self.bits << m) | v as u32;
                self.nbits += m;
                while self.nbits >= 8 {
                    self.nbits -= 8;
                    self.bytes.push((self.bits >> self.nbits) as u8);
                }
                self.bits &= (1 << self.nbits) - 1;

                // Lock bookkeeping, once a chunk's worth.
                if *since % CHUNK_SYMS as u64 == 0 {
                    let mer = (-10.0 * self.mer_acc.max(1e-12).log10()) as f32;
                    self.status.mer_db = mer;
                    self.status.cfo_hz = self.freq / TAU * self.cfg.symbol_rate;
                    let locked = self.outer.locked();
                    self.status.state = if locked {
                        DvbcState::Locked
                    } else {
                        DvbcState::Carrier
                    };
                    if locked {
                        self.struck.clear();
                    }
                    let floor = (self.qam.required_es_n0_db() - LOST_MER_MARGIN_DB)
                        .max(self.qam.random_mer_db() + LOST_OVER_RANDOM_DB);
                    if f64::from(mer) < floor {
                        *bad += CHUNK_SYMS as u64;
                    } else {
                        *bad = 0;
                    }
                    let timeout = !locked && *since > TS_TIMEOUT;
                    if *bad > LOST_SYMBOLS || timeout {
                        if self.cfg.qam.is_none() && !self.struck.contains(&self.qam) {
                            self.struck.push(self.qam);
                        }
                        if self.struck.len() >= Qam::ALL.len() {
                            self.struck.clear();
                        }
                        self.restart();
                    }
                }
            }
        }
    }

    /// From the blind equaliser's symbols: carrier frequency and phase, the
    /// constellation, then decision-directed tracking.
    fn acquire(&mut self) {
        let n = self.acq.len();
        // Frequency: the fourth power's line.
        let mut s: Vec<rustfft::num_complex::Complex<f32>> =
            self.acq.iter().map(|&y| (y * y) * (y * y)).collect();
        FftPlanner::new().plan_fft_forward(n).process(&mut s);
        let mag = |i: usize| s[i % n].norm_sqr();
        let k = (0..n).max_by(|&a, &b| mag(a).total_cmp(&mag(b))).unwrap();
        let (a, b, c) = (mag(k + n - 1), mag(k), mag(k + 1));
        let den = a - 2.0 * b + c;
        let delta = if den.abs() > 0.0 {
            f64::from(0.5 * (a - c) / den)
        } else {
            0.0
        };
        let bin = if k > n / 2 {
            k as f64 - n as f64
        } else {
            k as f64
        } + delta;
        let mut w = TAU * bin / n as f64 / 4.0;

        // Phase: the fourth power's angle over windows, unwrapped in
        // quarter turns, fitted with a line (which refines the frequency).
        let wins = n / PHASE_WIN;
        let mut th = Vec::with_capacity(wins);
        let mut prev = 0.0f64;
        for i in 0..wins {
            let mut acc = Iq::new(0.0, 0.0);
            for (j, &y) in self
                .acq
                .iter()
                .enumerate()
                .skip(i * PHASE_WIN)
                .take(PHASE_WIN)
            {
                let r = y * Iq::from_polar(1.0, (-w * j as f64) as f32);
                acc += (r * r) * (r * r);
            }
            let mut t = f64::from((-acc).arg()) / 4.0;
            if i > 0 {
                while t - prev > PI / 4.0 {
                    t -= PI / 2.0;
                }
                while t - prev < -PI / 4.0 {
                    t += PI / 2.0;
                }
            }
            prev = t;
            th.push(t);
        }
        let xs: Vec<f64> = (0..wins)
            .map(|i| (i * PHASE_WIN) as f64 + PHASE_WIN as f64 / 2.0)
            .collect();
        let (mx, my) = (
            xs.iter().sum::<f64>() / wins as f64,
            th.iter().sum::<f64>() / wins as f64,
        );
        let sxy: f64 = xs.iter().zip(&th).map(|(x, y)| (x - mx) * (y - my)).sum();
        let sxx: f64 = xs.iter().map(|x| (x - mx).powi(2)).sum();
        let slope = sxy / sxx;
        let w0 = w;
        let at = |j: f64| w0 * j + my + slope * (j - mx);
        w += slope;

        // The symbols with the carrier taken out, at unit energy.
        let mut r: Vec<Iq> = (0..n)
            .map(|j| self.acq[j] * Iq::from_polar(1.0, -at(j as f64) as f32))
            .collect();
        let rms = (r.iter().map(|z| f64::from(z.norm_sqr())).sum::<f64>() / n as f64).sqrt();
        for z in &mut r {
            *z /= rms as f32;
        }

        // The constellation: the one the symbols sit on best.
        self.qam = match self.cfg.qam {
            Some(q) => q,
            None => {
                let mut best = (f64::MIN, Qam::Qam64);
                for q in Qam::ALL {
                    if self.struck.contains(&q) {
                        continue;
                    }
                    let c = q.constellation();
                    let e: f64 = r
                        .iter()
                        .map(|&z| f64::from((z - c.points[c.slice(z)]).norm_sqr()))
                        .sum::<f64>()
                        / n as f64;
                    let mer = -10.0 * e.max(1e-12).log10();
                    // Denser constellations fit anything better (points
                    // spread evenly read 11.8 dB on 16-QAM, 24 on 256): judge
                    // each by how far it stands over that.
                    let score = mer - q.random_mer_db();
                    if score > best.0 {
                        best = (score, q);
                    }
                }
                best.1
            }
        };
        self.status.qam = Some(self.qam);
        // The equaliser rescaled to unit-energy output; the loops seeded.
        self.eq.scale(1.0 / rms as f32);
        self.rot = Iq::from_polar(1.0, -at(n as f64).rem_euclid(TAU) as f32);
        self.freq = w;
        self.mer_acc = 0.1;
        self.diff = Differential::default();
        self.bits = 0;
        self.nbits = 0;
        self.outer.reset();
        self.acq.clear();
        self.mode = Mode::Track { since: 0, bad: 0 };
        self.status.state = DvbcState::Carrier;
        self.status.acquisitions += 1;
    }
}

/// The fractionally spaced equaliser's taps, planar: the dot product and
/// the update run eight lanes at a time (an interleaved complex loop does
/// not vectorise), and with AVX2 and FMA where the CPU has them (the
/// workspace is built for plain x86-64; the same choice as the LDPC kernel
/// and the interpolator).
#[derive(Default)]
struct Fse {
    wr: Vec<f32>,
    wi: Vec<f32>,
    avx2: bool,
}

/// Σ w·x, eight lanes at a time.
#[inline(always)]
fn fse_output(wr: &[f32], wi: &[f32], xr: &[f32], xi: &[f32]) -> Iq {
    let n = wr.len();
    let (xr, xi, wi) = (&xr[..n], &xi[..n], &wi[..n]);
    let (mut re, mut im) = ([0f32; 8], [0f32; 8]);
    let (a, ar) = xr.as_chunks::<8>();
    let (b, br) = xi.as_chunks::<8>();
    let (c, cr) = wr.as_chunks::<8>();
    let (d, dr) = wi.as_chunks::<8>();
    for (((xr, xi), wr), wi) in a.iter().zip(b).zip(c).zip(d) {
        for l in 0..8 {
            re[l] += wr[l] * xr[l] - wi[l] * xi[l];
            im[l] += wr[l] * xi[l] + wi[l] * xr[l];
        }
    }
    let mut y = Iq::new(re.iter().sum(), im.iter().sum());
    for (((xr, xi), wr), wi) in ar.iter().zip(br).zip(cr).zip(dr) {
        y += Iq::new(wr * xr - wi * xi, wr * xi + wi * xr);
    }
    y
}

/// w += k·conj(x), eight lanes at a time.
#[inline(always)]
fn fse_update(wr: &mut [f32], wi: &mut [f32], k: Iq, xr: &[f32], xi: &[f32]) {
    let n = wr.len();
    let (xr, xi, wi) = (&xr[..n], &xi[..n], &mut wi[..n]);
    let (a, ar) = xr.as_chunks::<8>();
    let (b, br) = xi.as_chunks::<8>();
    let (c, cr) = wr.as_chunks_mut::<8>();
    let (d, dr) = wi.as_chunks_mut::<8>();
    for (((xr, xi), wr), wi) in a.iter().zip(b).zip(c.iter_mut()).zip(d.iter_mut()) {
        for l in 0..8 {
            wr[l] += k.re * xr[l] + k.im * xi[l];
            wi[l] += k.im * xr[l] - k.re * xi[l];
        }
    }
    for (((xr, xi), wr), wi) in ar.iter().zip(br).zip(cr.iter_mut()).zip(dr.iter_mut()) {
        *wr += k.re * xr + k.im * xi;
        *wi += k.im * xr - k.re * xi;
    }
}

/// The same two, compiled for AVX2 and FMA.
///
/// # Safety
/// The CPU must have AVX2 and FMA.
#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "avx2,fma")]
unsafe fn fse_output_avx2(wr: &[f32], wi: &[f32], xr: &[f32], xi: &[f32]) -> Iq {
    fse_output(wr, wi, xr, xi)
}

/// # Safety
/// The CPU must have AVX2 and FMA.
#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "avx2,fma")]
unsafe fn fse_update_avx2(wr: &mut [f32], wi: &mut [f32], k: Iq, xr: &[f32], xi: &[f32]) {
    fse_update(wr, wi, k, xr, xi)
}

impl Fse {
    fn spike(n: usize, at: usize) -> Fse {
        #[cfg(target_arch = "x86_64")]
        let avx2 = is_x86_feature_detected!("avx2") && is_x86_feature_detected!("fma");
        #[cfg(not(target_arch = "x86_64"))]
        let avx2 = false;
        let mut f = Fse {
            wr: vec![0.0; n],
            wi: vec![0.0; n],
            avx2,
        };
        f.wr[at] = 1.0;
        f
    }

    fn taps(&self) -> Vec<Iq> {
        self.wr
            .iter()
            .zip(&self.wi)
            .map(|(&r, &i)| Iq::new(r, i))
            .collect()
    }

    fn scale(&mut self, s: f32) {
        for v in self.wr.iter_mut().chain(self.wi.iter_mut()) {
            *v *= s;
        }
    }

    #[inline]
    fn output(&self, xr: &[f32], xi: &[f32]) -> Iq {
        #[cfg(target_arch = "x86_64")]
        if self.avx2 {
            // SAFETY: `avx2` is set only where the CPU has AVX2 and FMA.
            return unsafe { fse_output_avx2(&self.wr, &self.wi, xr, xi) };
        }
        fse_output(&self.wr, &self.wi, xr, xi)
    }

    #[inline]
    fn update(&mut self, k: Iq, xr: &[f32], xi: &[f32]) {
        #[cfg(target_arch = "x86_64")]
        if self.avx2 {
            // SAFETY: as for `output`.
            unsafe { fse_update_avx2(&mut self.wr, &mut self.wi, k, xr, xi) };
            return;
        }
        fse_update(&mut self.wr, &mut self.wi, k, xr, xi)
    }
}
