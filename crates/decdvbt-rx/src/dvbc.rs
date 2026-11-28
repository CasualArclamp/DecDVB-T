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
use decdvbt_dsp::ddc::Ddc;
use decdvbt_dsp::dot::fir_cr;
use rustfft::FftPlanner;

use crate::interp::{AFTER, BEFORE, Interpolator, Planar};
use crate::outer::{OuterDecoder, OuterStats};
use crate::scope::{Echo, Measurements, Scopes};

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
/// The same with the symbols clean on the grid and no RS block ever good:
/// the spectrum is likely mirrored.
const TS_TIMEOUT_CLEAN: u64 = 300_000;
/// MER (dB) under which the carrier counts as lost (this far under what the
/// constellation needs, and at least this far over what unlocked symbols
/// read: 24 dB on 256-QAM's grid, where "needs less 6" would be under it),
/// and for how long.
const LOST_MER_MARGIN_DB: f64 = 6.0;
const LOST_OVER_RANDOM_DB: f64 = 3.0;
const LOST_SYMBOLS: u64 = 200_000;
/// Chunks the AGC settles over before the equaliser starts.
const WARM_CHUNKS: u32 = 32;
/// A good RS block within this many symbols keeps the state `Locked` (a
/// block is 204 bytes: 220 symbols at 256-QAM, 330 at 16-QAM).
const GOOD_WITHIN: u64 = 20_000;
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
    /// The symbol rate is being found (see [`DvbcAuto`]).
    Searching,
    /// The blind equaliser is converging.
    #[default]
    Equalising,
    /// The carrier is locked and decisions are made; the transport stream
    /// may not be locked yet.
    Carrier,
    /// Transport packets are coming: the outer decoder has the sync bytes and
    /// its RS code has corrected blocks lately (sync bytes alone are found
    /// at error rates the code cannot undo).
    Locked,
}

impl DvbcState {
    pub fn name(self) -> &'static str {
        match self {
            DvbcState::Searching => "finding the symbol rate",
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
    /// The signal's spectrum is mirrored (I and Q swapped: a tuner that
    /// mixes from the other side): the receiver conjugates it.
    pub inverted: bool,
    pub outer: OuterStats,
    pub profile: DvbcProfile,
}

/// The shift of the channel to 0 Hz: a phasor turned a step a sample (in
/// f64, made unit length again now and then so it does not drift).
struct Nco {
    phasor: (f64, f64),
    step: (f64, f64),
    n: u32,
}

impl Nco {
    /// `None` where there is nothing to shift.
    fn new(fs: f64, offset_hz: f64) -> Option<Nco> {
        let w = -TAU * offset_hz / fs;
        (offset_hz != 0.0).then_some(Nco {
            phasor: (1.0, 0.0),
            step: (w.cos(), w.sin()),
            n: 0,
        })
    }

    fn mix(&mut self, x: &[Iq], out: &mut Vec<Iq>) {
        out.reserve(x.len());
        for &s in x {
            out.push(s * Iq::new(self.phasor.0 as f32, self.phasor.1 as f32));
            let (p, q) = (self.phasor, self.step);
            self.phasor = (p.0 * q.0 - p.1 * q.1, p.0 * q.1 + p.1 * q.0);
            self.n += 1;
            if self.n.is_multiple_of(1024) {
                let m = self.phasor.0.hypot(self.phasor.1);
                self.phasor = (self.phasor.0 / m, self.phasor.1 / m);
            }
        }
    }
}

enum Front {
    /// Shift (where the channel is off the radio's centre) and halve the
    /// rate with a half-band filter: a radio at more than twice what the
    /// channel needs (a HackRF at 20 MS/s for 6.9 MBd), for a quarter of a
    /// `Ddc`'s cost there. The interpolator then reads the half rate upwards.
    Half {
        nco: Option<Nco>,
        mixed: Vec<Iq>,
        hb: decdvbt_dsp::halfband::HalfBand,
    },
    /// Shift only: the interpolator reads the radio's rate upwards.
    Shift(Option<Nco>),
    /// Shift, filter and (perhaps) decimate.
    Ddc(Ddc),
}

impl Front {
    fn new(fs_in: f64, offset_hz: f64, symbol_rate: f64) -> (Front, f64) {
        if fs_in < 2.0 * symbol_rate * 1.02 {
            (Front::Shift(Nco::new(fs_in, offset_hz)), fs_in)
        } else if (symbol_rate * (1.0 + ROLL_OFF) * 1.1..2.0 * symbol_rate * 1.02)
            .contains(&(fs_in / 2.0))
        {
            // Half the rate still holds the channel, with room for the
            // half-band's transition (what lies past fs/2 − edge is gone
            // before it folds), and is under two samples a symbol: the
            // interpolator reads it upwards, as from a radio at that rate.
            let edge = symbol_rate * (1.0 + ROLL_OFF) / 2.0;
            (
                Front::Half {
                    nco: Nco::new(fs_in, offset_hz),
                    mixed: Vec::new(),
                    hb: decdvbt_dsp::halfband::HalfBand::new((edge / fs_in).min(0.24), 70.0),
                },
                fs_in / 2.0,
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
            Front::Half { nco: None, hb, .. } => hb.process(x, out),
            Front::Half {
                nco: Some(nco),
                mixed,
                hb,
            } => {
                mixed.clear();
                nco.mix(x, mixed);
                hb.process(mixed, out);
            }
            Front::Shift(None) => out.extend_from_slice(x),
            Front::Shift(Some(nco)) => nco.mix(x, out),
        }
    }
}

enum Mode {
    Cma { count: u64 },
    Track { since: u64, bad: u64 },
}

pub struct DvbcReceiver {
    cfg: DvbcConfig,
    /// The radio's DC offset (a HackRF's centre spike) taken out first: a
    /// block's mean, smoothed over blocks, subtracted (it drifts over
    /// seconds; a per-sample filter cost a tenth of a core at 20 MS/s).
    dc: Option<Iq>,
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
    /// The spectrum is taken as mirrored, and whether the other way has been
    /// tried for the constellation in hand (see `symbol`).
    inverted: bool,
    flip_tried: bool,
    /// RS blocks that came out good, at the last look, and the symbol count
    /// when one last did.
    good_blocks: u64,
    good_at: u64,
    /// The scopes' symbols being gathered, and the last set made.
    grab: Option<Grab>,
    scopes: Option<Scopes>,
    status: DvbcStatus,
}

/// Symbols gathered for one set of scopes.
#[derive(Default)]
struct Grab {
    /// The matched filter's output at the strobes (the equaliser's centre).
    raw: Vec<Iq>,
    /// The equaliser's output, before the carrier is taken out.
    eq: Vec<Iq>,
    /// The symbols decided on (only once the carrier is in).
    data: Vec<Iq>,
}

/// Symbols in a set of scopes.
const GRAB_LEN: usize = 2000;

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
            dc: None,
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
            inverted: false,
            flip_tried: false,
            good_blocks: 0,
            good_at: 0,
            grab: None,
            scopes: None,
            status: DvbcStatus {
                symbol_rate: cfg.symbol_rate,
                ..DvbcStatus::default()
            },
        };
        rx.restart();
        rx
    }

    /// The constellation in hand is not the signal's: leave it out of the next
    /// search (until every one has been).
    fn strike(&mut self) {
        if self.cfg.qam.is_none() && !self.struck.contains(&self.qam) {
            self.struck.push(self.qam);
        }
        if self.struck.len() >= Qam::ALL.len() {
            self.struck.clear();
        }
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

    pub fn symbol_rate(&self) -> f64 {
        self.cfg.symbol_rate
    }

    /// Gather the next symbols for the scopes (a set is ready a third of a
    /// millisecond later; nothing is gathered unless asked).
    pub fn request_scopes(&mut self) {
        if self.grab.is_none() {
            self.grab = Some(Grab::default());
        }
    }

    /// The scopes' last set, if a new one has been made.
    pub fn take_scopes(&mut self) -> Option<Scopes> {
        self.scopes.take()
    }

    /// The channel as the equaliser sees it, while the carrier is in: its
    /// response is the inverse of the equaliser's, read across the occupied
    /// band, and its impulse response that transformed back. The "guard" is
    /// how far after the main path the equaliser reaches (an echo beyond it
    /// cannot be undone). `None` while the equaliser is still blind.
    pub fn measure(&self) -> Option<Measurements> {
        if !matches!(self.mode, Mode::Track { .. }) {
            return None;
        }
        Some(channel_from_taps(
            &self.eq.taps(),
            self.eq_centre(),
            self.cfg.symbol_rate,
            self.status.mer_db,
        ))
    }

    /// Feed the radio's samples.
    pub fn push(&mut self, block: &[Iq]) {
        let t0 = Instant::now();
        self.dc_buf.clear();
        self.dc_buf.extend_from_slice(block);
        if !block.is_empty() {
            // The sum in eight lanes (it vectorises), in f64 at the end.
            let mut acc = [Iq::new(0.0, 0.0); 8];
            let (chunks, rest) = block.as_chunks::<8>();
            for c in chunks {
                for (a, v) in acc.iter_mut().zip(c) {
                    *a += v;
                }
            }
            let (mut re, mut im) = (0f64, 0f64);
            for v in acc.iter().chain(rest) {
                re += f64::from(v.re);
                im += f64::from(v.im);
            }
            let mean = Iq::new(
                (re / block.len() as f64) as f32,
                (im / block.len() as f64) as f32,
            );
            let dc = match self.dc {
                None => mean,
                Some(d) => d + (mean - d) * 0.2,
            };
            self.dc = Some(dc);
            for v in &mut self.dc_buf {
                *v -= dc;
            }
        }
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
        // A mirrored spectrum is put right here, after the shift to 0 Hz:
        // everything after sees the signal as sent.
        if self.inverted {
            for v in &mut self.chunk {
                *v = v.conj();
            }
        }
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
        let c = n - 1 - EQ_PRE;
        let raw = Iq::new(xr[c], xi[c]);
        self.status.symbols += 1;
        let mut decided = None;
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
                decided = Some(r);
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
                    let o = &self.outer.stats;
                    let good = o.clean + o.corrected;
                    if good > self.good_blocks {
                        self.good_blocks = good;
                        self.good_at = self.status.symbols;
                    }
                    let locked = self.outer.locked()
                        && self.status.symbols.saturating_sub(self.good_at) < GOOD_WITHIN;
                    self.status.state = if locked {
                        DvbcState::Locked
                    } else {
                        DvbcState::Carrier
                    };
                    if locked {
                        self.struck.clear();
                        self.flip_tried = false;
                    }
                    let floor = (self.qam.required_es_n0_db() - LOST_MER_MARGIN_DB)
                        .max(self.qam.random_mer_db() + LOST_OVER_RANDOM_DB);
                    if f64::from(mer) < floor {
                        *bad += CHUNK_SYMS as u64;
                    } else {
                        *bad = 0;
                    }
                    // No packets: at last, or sooner where the symbols sit
                    // well on the grid (a clean carrier whose sync bytes do
                    // not come is a mirrored spectrum, not too much noise).
                    let clean = f64::from(mer) >= self.qam.required_es_n0_db();
                    let timeout = !locked
                        && (*since > TS_TIMEOUT
                            || (clean && *since > TS_TIMEOUT_CLEAN && self.good_blocks == 0));
                    if *bad > LOST_SYMBOLS {
                        self.strike();
                        self.restart();
                    } else if timeout {
                        // The other spectrum first, then another constellation.
                        if self.flip_tried {
                            self.strike();
                            self.flip_tried = false;
                        } else {
                            self.flip_tried = true;
                        }
                        self.inverted = !self.inverted;
                        self.status.inverted = self.inverted;
                        self.restart();
                    }
                }
            }
        }
        if let Some(g) = &mut self.grab {
            g.raw.push(raw);
            g.eq.push(y);
            g.data.extend(decided);
            if g.raw.len() >= GRAB_LEN {
                let g = self.grab.take().expect("checked");
                let tracking = matches!(self.mode, Mode::Track { .. });
                self.scopes = Some(Scopes {
                    raw: g.raw.clone(),
                    tps: g.raw,
                    pilots: g.eq,
                    data: if tracking { g.data } else { Vec::new() },
                    dvbc: tracking.then_some(self.qam),
                    symbol: self.status.symbols,
                    ..Scopes::default()
                });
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

/// The channel from an equaliser's taps (`taps` T/2 apart, the main path at
/// `centre`): it is what the taps undo, so its response is 1/W(f) across the
/// occupied band, normalised to its mean; its group delay the slope of that
/// response's phase; its impulse response the response transformed back, from
/// half a microsecond before the main path to the equaliser's reach after it.
pub fn channel_from_taps(
    taps: &[Iq],
    centre: usize,
    symbol_rate: f64,
    mer_db: f32,
) -> Measurements {
    use std::f64::consts::TAU;
    const POINTS: usize = 401;
    let t2 = 0.5 / symbol_rate; // tap spacing, s
    // To the Nyquist frequency (Rs/2): in the roll-off beyond it there is
    // too little signal for 1/W to mean anything (it would show the noise the
    // equaliser leaves alone there as a peak of gain).
    let half = symbol_rate / 2.0;
    // Tap j is applied (centre − j)·T/2 after the strobe's sample: the
    // filter is Σ w_j·x(t − (centre − j)·T/2)... with later samples at higher
    // j, so delay d_j = (centre − j)·T/2.
    let delays: Vec<f64> = (0..taps.len())
        .map(|j| (centre as f64 - j as f64) * t2)
        .collect();
    let freqs: Vec<f64> = (0..POINTS)
        .map(|k| -half + 2.0 * half * k as f64 / (POINTS - 1) as f64)
        .collect();
    let h: Vec<num_complex::Complex<f64>> = freqs
        .iter()
        .map(|&f| {
            let w: num_complex::Complex<f64> = taps
                .iter()
                .zip(&delays)
                .map(|(t, &d)| {
                    num_complex::Complex::new(f64::from(t.re), f64::from(t.im))
                        * num_complex::Complex::from_polar(1.0, -TAU * f * d)
                })
                .sum();
            if w.norm() > 1e-6 {
                w.inv()
            } else {
                num_complex::Complex::new(0.0, 0.0)
            }
        })
        .collect();
    let gain: Vec<f64> = h
        .iter()
        .map(|z| 20.0 * z.norm().max(1e-9).log10())
        .collect();
    let mean = gain.iter().sum::<f64>() / gain.len() as f64;
    // Group delay: −dφ/dω, the phase unwrapped along the band.
    let mut phase: Vec<f64> = h.iter().map(|z| z.arg()).collect();
    for k in 1..phase.len() {
        let mut d = phase[k] - phase[k - 1];
        while d > std::f64::consts::PI {
            d -= TAU;
        }
        while d < -std::f64::consts::PI {
            d += TAU;
        }
        phase[k] = phase[k - 1] + d;
    }
    let df = freqs[1] - freqs[0];
    let gd: Vec<f32> = (0..POINTS)
        .map(|k| {
            let (a, b) = (k.saturating_sub(1), (k + 1).min(POINTS - 1));
            (-(phase[b] - phase[a]) / (TAU * df * (b - a) as f64) * 1e6) as f32
        })
        .collect();
    let gd_mean = gd.iter().sum::<f32>() / gd.len() as f32;
    // Impulse response: the response over the band, back to time, under a
    // Hann window (the band's hard edges would ring: sidelobes at −13 dB,
    // which would read as echoes).
    let window: Vec<f64> = (0..POINTS)
        .map(|k| 0.5 - 0.5 * (TAU * k as f64 / (POINTS - 1) as f64).cos())
        .collect();
    let reach_us = (centre as f64 * t2) * 1e6;
    let (t0, t1) = (-0.5, reach_us + 0.5);
    let steps = 240;
    let times: Vec<f64> = (0..=steps)
        .map(|i| t0 + (t1 - t0) * i as f64 / steps as f64)
        .collect();
    let amp: Vec<f64> = times
        .iter()
        .map(|&t| {
            let v: num_complex::Complex<f64> = freqs
                .iter()
                .zip(&h)
                .zip(&window)
                .map(|((&f, z), &wv)| {
                    z * wv * num_complex::Complex::from_polar(1.0, TAU * f * t * 1e-6)
                })
                .sum();
            v.norm()
        })
        .collect();
    let peak = amp.iter().cloned().fold(1e-12, f64::max);
    let peak_at = times[amp.iter().position(|&a| a == peak).unwrap_or(0)];
    let impulse_db: Vec<f32> = amp
        .iter()
        .map(|a| (20.0 * (a / peak).max(1e-3).log10()) as f32)
        .collect();
    // Echoes: the strongest local peaks away from the main path's own lobe.
    // The windowed main lobe reaches about 2 symbols either side.
    let lobe_us = 2.0 / symbol_rate * 1e6;
    let mut echoes: Vec<Echo> = (1..steps)
        .filter(|&i| amp[i] > amp[i - 1] && amp[i] >= amp[i + 1])
        .filter(|&i| (times[i] - peak_at).abs() > lobe_us)
        .map(|i| Echo {
            delay_us: (times[i] - peak_at) as f32,
            db: impulse_db[i],
        })
        .filter(|e| e.db > -35.0)
        .collect();
    echoes.sort_by(|a, b| b.db.total_cmp(&a.db));
    echoes.truncate(8);
    Measurements {
        freq_mhz: freqs.iter().map(|f| (f / 1e6) as f32).collect(),
        gain_db: gain.iter().map(|g| (g - mean) as f32).collect(),
        snr_db: vec![mer_db; POINTS],
        group_delay_us: gd.iter().map(|g| g - gd_mean).collect(),
        delay_us: times.iter().map(|t| (t - peak_at) as f32).collect(),
        impulse_db,
        echoes,
        guard_us: (reach_us - peak_at) as f32,
        mean_snr_db: mer_db,
    }
}

// ---- the symbol rate, found ------------------------------------------------

/// What [`estimate_symbol_rate`] found.
#[derive(Debug, Clone, Copy)]
pub struct RateEstimate {
    /// Symbol rate, Bd.
    pub rate: f64,
    /// The clock line over the median of its search window: 10 is a clear
    /// line, a live cable channel gives 50 to 100.
    pub strength: f64,
    /// The channel's width 10 dB down from its middle, Hz.
    pub width: f64,
}

/// The line weaker than this is not taken for a symbol clock.
const MIN_LINE: f64 = 10.0;

/// A single carrier's symbol rate, from the samples `x` at `fs` with the
/// channel centred on 0 Hz: the squared magnitude of a linearly modulated
/// signal has a line at the symbol rate (from its excess band: weak at α =
/// 0.15, but clear over a few hundred thousand symbols). The channel is cut
/// out first (its width read off its spectrum) so a neighbour's line does not
/// win, and a line folded by a sample rate under twice the width is put back
/// (the width says which of f and fs − f it is).
pub fn estimate_symbol_rate(x: &[Iq], fs: f64) -> Option<RateEstimate> {
    let n = 1usize << (usize::BITS - 1 - x.len().max(2).leading_zeros());
    if n < 1 << 14 {
        return None;
    }
    let mut planner = FftPlanner::<f32>::new();
    let fft = planner.plan_fft_forward(n);
    let ifft = planner.plan_fft_inverse(n);
    let mean = x[..n].iter().sum::<Iq>() / n as f32;
    let mut s: Vec<Iq> = x[..n].iter().map(|&v| v - mean).collect();
    fft.process(&mut s);
    let bin = fs / n as f64;
    let freq = |k: usize| if k < n / 2 { k as f64 } else { k as f64 - n as f64 } * bin;
    // The spectrum in 50 kHz cells, by frequency.
    let cell = ((50e3 / bin).round() as usize).max(1);
    let cells = n / cell;
    let mut psd = vec![0f64; cells];
    for (k, v) in s.iter().enumerate() {
        let i = ((freq(k) + fs / 2.0) / bin) as usize / cell;
        psd[i.min(cells - 1)] += f64::from(v.norm_sqr());
    }
    let mid = cells / 2;
    // The channel's level: the highest of the spectrum smoothed over five
    // cells, near the middle (a median over a fixed span would be the
    // noise's for a channel narrower than the span).
    let around = ((1e6f64).min(fs / 4.0) / (cell as f64 * bin)) as usize;
    let smooth = |i: usize| -> f64 {
        let (a, b) = (i.saturating_sub(2), (i + 3).min(cells));
        psd[a..b].iter().sum::<f64>() / (b - a) as f64
    };
    let level = (mid.saturating_sub(around)..(mid + around).min(cells))
        .map(smooth)
        .fold(0.0, f64::max);
    // Out from the middle until three cells running are 10 dB under it.
    let edge = |dir: isize| -> f64 {
        let (mut i, mut under) = (mid as isize, 0);
        while i > 0 && (i as usize) < cells - 1 {
            i += dir;
            under = if psd[i as usize] < level * 0.1 {
                under + 1
            } else {
                0
            };
            if under == 3 {
                i -= 2 * dir;
                break;
            }
        }
        (i as f64 - mid as f64) * cell as f64 * bin
    };
    let (lo, hi) = (edge(-1), edge(1));
    let width = hi - lo;
    if width < 0.2e6 {
        return None;
    }
    let keep = (width / 2.0 * 1.06).min(0.49 * fs);
    for (k, v) in s.iter_mut().enumerate() {
        if freq(k).abs() > keep {
            *v = Iq::new(0.0, 0.0);
        }
    }
    ifft.process(&mut s);
    let p = s.iter().map(|v| v.norm_sqr()).sum::<f32>() / n as f32;
    for v in s.iter_mut() {
        *v = Iq::new(v.norm_sqr() - p, 0.0);
    }
    fft.process(&mut s);
    // Rates the width allows: the −10 dB width is the rate times about
    // 1 + 0.6α, more where the edges are soft.
    let (rmin, rmax) = (0.70 * width, 1.05 * width);
    let mut cand: Vec<(usize, f64, bool)> = Vec::new();
    for k in 1..n / 2 {
        let f = k as f64 * bin;
        if (rmin..=rmax).contains(&f) {
            cand.push((k, f, false));
        } else if (rmin..=rmax).contains(&(fs - f)) {
            cand.push((k, fs - f, true));
        }
    }
    if cand.len() < 16 {
        return None;
    }
    let mag = |k: usize| f64::from(s[k].norm());
    let mut mags: Vec<f64> = cand.iter().map(|c| mag(c.0)).collect();
    let &(k, _, folded) = cand
        .iter()
        .max_by(|a, b| mag(a.0).total_cmp(&mag(b.0)))
        .expect("non-empty");
    mags.sort_by(f64::total_cmp);
    let median = mags[mags.len() / 2].max(1e-30);
    let strength = mag(k) / median;
    if strength < MIN_LINE {
        return None;
    }
    let (a, b, c) = (mag(k - 1), mag(k), mag(k + 1));
    let den = a - 2.0 * b + c;
    let delta = if den.abs() > 0.0 {
        0.5 * (a - c) / den
    } else {
        0.0
    };
    let f = (k as f64 + delta.clamp(-0.5, 0.5)) * bin;
    Some(RateEstimate {
        rate: if folded { fs - f } else { f },
        strength,
        width,
    })
}

/// Samples the symbol rate is found from: 2^19 (26 ms at 20 MS/s, 52 at 10).
const RATE_SAMPLES: usize = 1 << 19;
/// Acquisitions with a found rate and no packet after which it is found again.
const RATE_RETRY_ACQ: u32 = 6;

/// The DVB-C receiver with the symbol rate found from the signal when it is
/// not given: the first samples are kept, the rate read from them
/// ([`estimate_symbol_rate`]), and the receiver started for it on those same
/// samples. A rate that never gives a transport stream is looked for again.
pub struct DvbcAuto {
    fs_in: f64,
    offset_hz: f64,
    /// The rate as given; `None` finds it.
    given: Option<f64>,
    qam: Option<Qam>,
    pending: Vec<Iq>,
    rx: Option<DvbcReceiver>,
    last: Option<RateEstimate>,
    status: DvbcStatus,
}

impl DvbcAuto {
    pub fn new(fs_in: f64, offset_hz: f64, symbol_rate: Option<f64>, qam: Option<Qam>) -> DvbcAuto {
        let mut a = DvbcAuto {
            fs_in,
            offset_hz,
            given: symbol_rate,
            qam,
            pending: Vec::new(),
            rx: None,
            last: None,
            status: DvbcStatus {
                state: DvbcState::Searching,
                ..DvbcStatus::default()
            },
        };
        if let Some(r) = symbol_rate {
            a.start(r);
        }
        a
    }

    fn start(&mut self, rate: f64) {
        self.rx = Some(DvbcReceiver::new(
            self.fs_in,
            self.offset_hz,
            DvbcConfig {
                symbol_rate: rate,
                qam: self.qam,
                ..DvbcConfig::default()
            },
        ));
    }

    /// The rate last found (`None` when it was given or is not found yet).
    pub fn estimate(&self) -> Option<RateEstimate> {
        self.last
    }

    pub fn receiver(&self) -> Option<&DvbcReceiver> {
        self.rx.as_ref()
    }

    pub fn push(&mut self, block: &[Iq]) {
        if let Some(rx) = &mut self.rx {
            rx.push(block);
            let s = rx.status();
            if self.given.is_none()
                && s.acquisitions >= RATE_RETRY_ACQ
                && s.outer.packets == 0
                && s.state != DvbcState::Locked
            {
                // Not this rate after all (or the signal has gone): look again.
                self.rx = None;
                self.status.acquisitions += s.acquisitions;
            }
            return;
        }
        self.pending.extend_from_slice(block);
        if self.pending.len() < RATE_SAMPLES {
            return;
        }
        // The channel to 0 Hz for the estimate (the receiver does its own).
        let w = -TAU * self.offset_hz / self.fs_in;
        let x: Vec<Iq> = self.pending[..RATE_SAMPLES]
            .iter()
            .enumerate()
            .map(|(k, &v)| v * Iq::from_polar(1.0, (w * k as f64).rem_euclid(TAU) as f32))
            .collect();
        match estimate_symbol_rate(&x, self.fs_in) {
            Some(e) => {
                self.last = Some(e);
                self.start(e.rate);
                let pending = std::mem::take(&mut self.pending);
                if let Some(rx) = &mut self.rx {
                    rx.push(&pending);
                }
            }
            None => {
                self.last = None;
                self.pending.drain(..RATE_SAMPLES / 2);
            }
        }
    }

    pub fn status(&self) -> DvbcStatus {
        match &self.rx {
            Some(rx) => {
                let mut s = rx.status();
                s.acquisitions += self.status.acquisitions;
                s
            }
            None => self.status.clone(),
        }
    }

    pub fn take_ts(&mut self, out: &mut Vec<u8>) {
        if let Some(rx) = &mut self.rx {
            rx.take_ts(out);
        }
    }

    pub fn request_scopes(&mut self) {
        if let Some(rx) = &mut self.rx {
            rx.request_scopes();
        }
    }

    pub fn take_scopes(&mut self) -> Option<Scopes> {
        self.rx.as_mut().and_then(|rx| rx.take_scopes())
    }

    pub fn measure(&self) -> Option<Measurements> {
        self.rx.as_ref().and_then(|rx| rx.measure())
    }
}
