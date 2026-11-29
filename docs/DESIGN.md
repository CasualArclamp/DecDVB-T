<!-- made by CasualArclamp -->
# DecDVB-T — Design

A Rust **DVB-T / DVB-T2** receiver (and matching modulator) for a **HackRF One**
or **Airspy R2/Mini**, with IQ-file replay. Started from the DecSAT (ex-DecDVB)
code base.

Status date: 2026-10-23 (kickoff). This document holds the scope and the
milestone plan, and it is the source of truth for both. The decisions below come
from the kickoff Q&A with Rory.

---

## 0. The main requirement: CPU efficiency

Rory's top priority: **it must be CPU-efficient**. OnAir's DVB-T receiver uses
too much (the reference screenshot shows CPU 182 %, load 133 % and an 8.5 s
ring overflow on one DVB-T mux). Every design choice is weighed against this:

- Decimate to the OFDM sample rate (64/7 MHz for 8 MHz channels) as early and
  cheaply as possible. Run the HackRF at the lowest rate that holds the
  channel, not 20 MS/s.
- Track time and frequency from pilots once locked. Leave blind search (P1/TPS
  hunting, FFT/GI detection) running only until lock.
- Scopes, the waterfall and measurements run on decimated snapshots at display
  rate, never on every symbol. Nothing runs for a scope that is not shown.
- FEC (Viterbi, LDPC) uses SIMD (AVX2 on this machine), stops early on
  converged LDPC frames, and spreads across a thread pool only when one
  thread cannot keep up.
- Use fixed-size buffers with no allocation per symbol or frame.
- Measure CPU per stage from M1 onward (a per-stage meter in the GUI and a
  `bench` CLI command on captures). A regression counts as a bug.

## 1. Kickoff decisions

| Topic | Decision |
|---|---|
| Relation to DecSAT | **Fresh workspace**, crates copied from DecSAT where useful and renamed; no dependency on DecSAT afterwards. |
| Relation to OnAir | **Standalone.** OnAir (adswill/OnAir, GPL-3, Rory contributes) may be read and borrowed from: its DVB-T/T2 receiver and its Rust crates (`onair_ts`, `onair_dvbsi`, `onair_fec`). Credit it in comments. |
| Standards (first release) | **DVB-T** (EN 300 744) and **DVB-T2 base** (EN 302 755). T2-Lite, MISO, FEF and full multi-PLP are not in the first release. |
| Order | **DVB-T first**, then T2 on the proven OFDM front end. |
| Region / targets | **UK Freeview**, 8 MHz channels, UHF. Transmitter unknown; a band scan and the NIT will tell us which. Since 2026-10-27 also the **narrow channels** (§8): DVB-T scaled to 1 MHz and DVB-T2 at 1.7 MHz, anywhere from 1 MHz to 6 GHz. |
| Front ends | **HackRF One** (live; plugged into this PC), **Airspy R2** (live, 10 MS/s; Mini not supported), IQ files. |
| Antenna | Rooftop aerial with a TV-band band-pass filter. **Heavy multipath on some channels.** |
| Robustness | **Robust from the start**: SFN and long echoes (beyond the guard), Doppler and impulsive noise taken into account in the first design. |
| Real time | **Real-time DVB-T2 HD mux** (~40 Mbit/s, 256-QAM, 32k, LDPC 64800). |
| Test signals | Build a **DVB-T/T2 modulator** (IQ file; no over-the-air transmit) with channel models, and use live HackRF captures. |
| References | gr-dtv (DecSAT `reference/`), Ron Economos's DVB-T2 receiver work, DecDRM's OFDM code, OnAir, ETSI specs (EN 300 744, EN 302 755, TS 102 831). |
| Licence | GPL-3.0-or-later, `made by CasualArclamp` file headers. |
| Repo | Local git; GitHub **CasualArclamp/DecDVB-T, private**, with CI + release workflows copied from DecSAT. |

## 2. Application shape

- **Waterfall and tuning as in DecSAT**: a spectrum and waterfall over the span,
  with a VFO dropped or dragged on it. **One VFO at a time** (one mux).
- **From OnAir's DVB-T view, only two parts**:
  - the **bottom strip of scopes** (TPS/L1 carriers, pilots equalised, data
    cells equalised, raw OFDM cells), next to the receiver statistics
    (state, SNR/MER, CFO, FFT/GI, TPS/L1, modulation, packets, FEC counters);
  - the **right-side service panel** (services with bitrate, type tags,
    now/next EPG, click to play, small preview, file/UDP outputs).
- **Bottom panel**: scopes | channel (fading waterfall and delay–Doppler) |
  maps (no time axis: delay–Doppler, frequency–Doppler, the data cells' error
  cloud and the MER per constellation point) | history (gain, SNR and echoes
  over 25 s) | none. A frequency dial heads the control bar and an SDR window
  holds the front-end settings and the gain optimiser.
- **Discovery**: automatic T vs T2 detection (P1 symbol → T2, else T with TPS
  sync; FFT size and guard interval found blind), a **band scan** (the European
  plan: VHF E5–E12, UHF 21–69; NIT network name and services listed), and
  **channel-number tuning** (`C34`, `E7`; VHF channels are 7 MHz wide and the width
  follows the channel).

## 3. Outputs

- MPEG-TS to a file or UDP (the whole mux, or one PLP on T2).
- In-app player (ffmpeg via the DecSAT `video` crate): H.264/MPEG-2 video,
  **E-AC-3 / AC-3**, HE-AAC and MPEG-1 L2 audio, **DVB bitmap subtitles**
  (EN 300 743), and **radio services** (no video).
- PSI/SI viewer: NIT/SDT/EIT now/next, PMT tree, bitrate per PID.
- **Red Button** (added 2026-10-24): the UK's MHEG-5 interactive services
  (UK Engine Profile, ETSI ES 202 184 / D-Book 7) from the service's DSM-CC
  object carousel (`decdvbt-ts::dsmcc`), run by `decdvbt-mheg` and drawn over
  the player's picture. The carousel is received only while the application
  is open. Not in it: MPEG-2 I-frame bitmaps, the interaction channel (IP),
  stream events to the application, HD graphics.
- Measurements: MER per carrier, channel frequency and impulse response, echo
  profile, pre- and post-FEC BER, LDPC iterations. (Pre-FEC here is the BER
  into the Reed–Solomon code; a BER before the Viterbi decoder would need the
  decoded bits re-encoded and was left out for the CPU it costs.)
- Transport stream plumbing: the receive thread hands decoded packets to a
  thread of its own (`decdvbt-engine::hub`) that runs the analyser and feeds
  the outputs and the player's tap, so none of it can make a HackRF read late.
  The GUI polls its view; the guide is copied out only while its window is
  open.

## 4. What carries over from DecSAT

| DecSAT crate | Use here |
|---|---|
| `decsat-io` | HackRF RX/TX, IQ files, extension sniffing. Airspy R2 added as `airspy.rs` (pure Rust over `nusb`, host-side real-to-IQ; 2026-10-27). |
| `decsat-dsp` | AGC, DC, FIR, DDC. |
| `decsat-fec` | DVB-S2 LDPC + BCH: **T2 uses the same codes** (64800/16200), plus the bit interleaver ideas. The AVX2 kernels matter here (see §6). |
| `decsat-modem` (`conv`, `rs`, `dvbs`) | K = 7 Viterbi and RS(204,188) for DVB-T. |
| `decsat-ts` | TS deframing, PSI/SI, sinks, UDP. |
| `decsat-audio`, `decsat-video` | Player. |
| `decsat-gui` | Waterfall, spectrum, tuning, top bar, prefs (cut down). |

New: the OFDM core (sync, FFT, pilots, channel estimation and equalisation),
DVB-T TPS and inner interleavers, T2 P1/P2/L1, cell/time/frequency
interleavers, rotated-constellation demapping, and the T/T2 modulator.

## 5. Milestones (draft)

- **M0** — workspace skeleton, copied crates renamed, CI green. *(done)*
- **M1** — HackRF/Airspy/file front end, spectrum and waterfall, channel tuning,
  IQ recorder; first captures of the local muxes. *(done, 2026-10-23, except
  Airspy; the band scan CLI and the signal card came with it)*
- **M2** — DVB-T modulator plus channel models (multipath, Doppler, noise). *(done, 2026-10-23)*
- **M3a** — OFDM front end and channel sounder: acquisition, tracking, channel
  estimate, fading waterfall and delay–Doppler map. *(done, 2026-10-23)*
- **M3b** — the rest of the DVB-T receiver: equaliser, TPS, demapping, inner
  deinterleavers, Viterbi, RS → TS. Live Freeview DVB-T. *(done, 2026-10-23;
  five muxes decode from the HackRF with the RF amp on, two error-free)*
- **M4** — player, PSI/SI, service panel, scopes, measurements. *(done,
  2026-10-23; the player runs live with sound and DVB subtitles, see
  STATUS.md)*
- **M4b** — the frequency dial, SDR settings (DC removal, I/Q balance, filter,
  ppm), automatic centring of carriers that sit off their channel, the gain
  optimiser, the non-time maps (delay–Doppler, frequency–Doppler, error cloud,
  MER per constellation point) and a 60 fps mode. *(done, 2026-10-23, see
  STATUS.md)*
- **M5** — DVB-T2 modulator. *(done, 2026-10-23, see STATUS.md)*
- **M6** — DVB-T2 receiver: P1, P2/L1, LDPC/BCH, TI, rotated QAM → TS.
  Live Freeview HD. *(done, 2026-10-23: C30 decodes live from the HackRF, 13
  services, in real time; the LDPC runs on a hand-written AVX2 kernel)*
- **M7** — band scan with T2, the UK EPG's Huffman text, Airspy, release; the
  CPU work that is left (resampling, LDPC). *(Airspy R2 front end in, 2026-10-27:
  `decdvbt-io` feature `airspy`, `--radio airspy` in the CLI, "Airspy R2" in the
  GUI's source list; unit-tested offline, still to be checked on the radio, see
  STATUS.md.)*

## 6. Constraints found at kickoff

- Rust was not installed; rustup + stable MSVC were installed for M0.
- CPU is a **Ryzen 7 4800H** (Zen 2, 8 cores, **AVX2, no AVX-512**). DecSAT's
  AVX-512 LDPC path will not run here, so real-time T2 rests on the AVX2/portable
  kernel and the thread pool; this needs measuring early (M6 at the latest).
- HackRF tools (`hackrf_info` etc.) are not on PATH; the HackRF One is
  enumerated by Windows. DecSAT loads `libhackrf` at run time (DecDVB-T uses
  the pure-Rust `seify-hackrfone` driver).
- **The HackRF needs its RF amplifier on for DVB-T** (`--amp`, LNA 32, VGA 8
  on this roof): off, the noise figure leaves 24 dB of C/N and 64-QAM does not
  decode; on, 32–33 dB. The amp is a receive-side stage, not the antenna-port
  power, which stays off.
- At 10 MS/s the HackRF's default baseband filter and the neighbouring muxes'
  aliases cost the band edges some SNR; 20 MS/s with a decimating filter is
  the clean answer (the front end must then decimate before interpolating).

## 7. Open questions

- Ron Economos's DVB-T2 receiver: which repository exactly.
- ~~Airspy R2 real-IF mode (10 MS/s real) or IQ only.~~ Resolved (2026-10-27):
  the R2 streams a real 20 MS/s signal on a 5 MHz IF; the **host** turns it into
  10 MS/s IQ (`decdvbt-io::airspy::convert`, after libairspy: fs/4 translate and
  a half-band filter, ~4 % of a core), in the reader thread so the receive
  thread pays nothing. 10 MS/s is the only rate; the Mini is not supported.
- Automatic gain (LNA/VGA) from ADC level and MER: wanted?

## 8. Narrow channels: 1 MHz DVB-T and 1.7 MHz DVB-T2 (2026-10-27)

Added end to end (modulator, transmitter, receiver, both apps). The decisions:

- **One `Bandwidth` for both standards** (`decdvbt_core::dvbt::Bandwidth`: 1,
  1.7, 6, 7, 8 MHz) with `dvbt()` / `t2()` saying which standard is sent in
  it. It sets only the elementary period T; the signals' samples at 1/T are
  the same at every width, so the modulators and the receivers work in
  samples and carriers and take the width for the clock alone.
- **1 MHz DVB-T is not a standard**: the 8 MHz mode with every clock divided
  by 8 (T = 7/8 µs, 8/7 MS/s, 0.95 MHz occupied, an eighth of the 8 MHz
  rates: 0.62 to 3.96 Mbit/s), as narrowband amateur DATV does. All FFT
  sizes, guards, constellations and rates. DVB-T only (`Mode::parse` takes
  `-1mhz`; 1.7 MHz is refused).
- **1.7 MHz DVB-T2 is EN 302 755's** (T = 71/131 µs, Table 66; 1.712 MHz in
  the delivery descriptor). Nothing in P1 or L1 says the width (L1-pre's
  BWT_EXT is the extended carrier mode), so a receiver must be told it, and a
  network says it in the NIT. The TX offers 1K to 8K, normal carriers,
  rotated constellations, 64800-bit LDPC, the pilot pattern following the
  guard (`decdvbt_tx::modes::t2_mode`).
- **The radio runs at 2 MS/s** (its lowest) for both, and the **baseband
  filter at 1.75 MHz** (its narrowest). TX: `TxRate::Native` means 2 MS/s
  for them, reached by the polyphase resampler (7/4 and 142/131). RX: the
  receiver reads the radio's samples directly where the symbol is a whole
  number of them (1 MHz: rho = 7/4, a 14336-point transform for 8k) and
  interpolates otherwise (1.7 MHz: rho = 142/131).
- **The receiver is told the width** (`AutoReceiver::with_bandwidth`, the
  engine's `Command::Bandwidth`, `decode --bandwidth`, the GUI's width box):
  1 MHz runs the DVB-T receiver alone, 1.7 MHz the T2 receiver alone, 6 to 8
  MHz both. What was in Hz and assumed 8 MHz now scales with the width: the
  CW detector's band, the spectral C/N zones and block edges, T2's
  acquisition window (time-based: 0.27 s), the band view's brackets. What was
  in samples, carriers or symbols (acquisition, the offset search in
  carriers, guard and mode detection, the Doppler estimator, the notch) is
  already the same at every width: the Doppler a symbol is what the
  estimators fit, so a given Hz of Doppler is eight times harder at 1 MHz,
  as it should be. The lock's health and quality looks are in symbols, so
  they take eight times longer in seconds at 1 MHz (a dead 8k lock is given
  up after about 15 s instead of 2).
- **SI**: the terrestrial_delivery_system_descriptor has no code for 1 MHz
  (EN 300 468 Table 46: 4 to 7 reserved): DecDVB-T sends **7**, the last
  reserved value, and reads 7 back as 1 MHz. T2 goes in the
  T2_delivery_system_descriptor (bandwidth 0101, 1.712 MHz). Below 1.5
  Mbit/s the TX sends CIF (352x288, 64k audio) and its budget allows the
  tables' fixed 39 kbit/s.

## 9. Passive radar (2026-11-05)

- **Reference:** the received DVB-T signal, decided (OFDM reciprocal filter); one
  receiver, so no direction (interferometry) and no separate surveillance aerial.
  DVB-T2 is out: its rotated constellations' cells cannot be decided alone.
- **Range:** the inverse FFT over the active carriers, delays summed in fours: 131 m
  bins in 8 MHz, 32 before the delay window's start and 1536 after (201 km; less in
  2K, whose delays repeat after 224 µs). Range 0 is the strongest path.
- **Doppler:** an FFT over 0.5, 1 or 2 s of symbols (the nearest power of two):
  ±541 Hz in 8K 1/32 at UHF covers most aircraft (an airliner's bistatic Doppler can
  exceed it near the baseline; it then aliases).
- **Clutter and lines:** rows turned and scaled by the direct path; each bin's mean
  taken out (per pilot-cycle symbol in strong bins); the floor per Doppler column.
- **Cost** only while the panel shows: the profiles in the decoder's stage (~4 % of
  a core in 8K), the maps in their own (`radar`, ~4 % at 100 km; they are made only
  out to the range shown).
- **The panel:** Doppler ±50/±100/±200/all, range 25–150 km, CPI, colour 0–15 or
  0–25 dB over the floor, trails (points 12 dB over the floor, fading over 10 or
  60 s); echoes 16 dB over the floor beyond ±15 Hz and 0.4 km, lettered on the map
  and listed with range, Doppler and bistatic speed.

## 10. DVB-C (2026-11-28)

Cable (EN 300 429): one QAM carrier, no inner code. The outer chain (energy
dispersal, RS(204,188), the I = 12 byte interleaver) is DVB-T's, so
`decdvbt-fec::outer`, the modulator's `OuterEncoder` and the receiver's
`OuterDecoder` are used as they are. New:

- **`decdvbt-core::dvbc`**: the five constellations (16 to 256) with their bit
  labels, quadrant 1 tabulated (32, 128) or Gray per axis with the axes' bits
  interleaved (16, 64, 256; figure 8's 256-QAM sub-quadrants are that pattern),
  the other quadrants turned by π/2 (table 1); a grid-table slicer; the
  differential coding of I_k Q_k (§8) as quadrant arithmetic, checked against
  the Boolean expressions; the RRC pulse at α = 0.15.
- **`decdvbt-mod::dvbc`**: the modulator, the pulse evaluated at each output
  sample's time from a fine table, so any output rate with no resampler.
  `decdvbt modulate --dvbc 256 --symbol-rate 6.9` (C/N then against the symbol
  rate, Es/N0); `sim::generate_dvbc`.
- **`decdvbt-rx::dvbc`**: the receiver. Front (DDC only when the radio is
  faster than two samples a symbol), the Kaiser-sinc interpolator to 2 samples a
  symbol, matched filter, AGC, Gardner timing (a slow loop: at α = 0.15 the
  detector is weak and noisy), a T/2 equaliser (32 taps, 8 of them pre-cursor:
  echoes to ~1.6 µs at 6.9 MBd), blind (CMA, a coarse-to-fine step) and then
  decision-directed; carrier from the fourth power (a line at 4·Δf for any QAM;
  windowed phases refine it), the constellation chosen by MER margin over what
  each needs; a decision-directed PLL. No lock or no transport stream sends it
  back to the blind equaliser (a failed constellation is struck off the next
  search). `decdvbt decode --dvbc [--symbol-rate 6.9] [--qam 256]`.

What was learnt tuning it on the loopback tests (`crates/decdvbt-rx/tests/
dvbc_loopback.rs`: every constellation blind through a cable echo profile,
64-QAM at 20 MS/s with a neighbour channel):

- The equaliser must not start before the AGC has settled: the matched filter
  starts on zeros, the AGC then over-amplifies, and the CMA's coarse step bends
  the taps so far that 256-QAM came out at 21 dB instead of 27 and the
  decision-directed stage could not recover.
- The loops are wide while the blind equaliser converges and narrow once
  decisions are made; wide Gardner and PLL loops capped 256-QAM's MER at 24 dB.

CPU (Ryzen, release, 256-QAM 6.9 MBd at 10 MS/s): ~50 % of a core, of which the
symbol loop (equaliser, carrier, decisions) ~28, interpolator ~8, matched filter
~7, outer ~5. The equaliser runs planar with an AVX2/FMA build chosen at run
time; the rest of the symbol loop is the serial decision→PLL→next-symbol chain.

**Live test (2026-11-28, HackRF One on a house cable feed).** The band, from
`examples/cable_survey` (a sweep at 20 MS/s) and the clock line of |x|² per
channel: EuroDOCSIS at 6.952 MBd on 162–250 MHz, DVB-C on 306–570 MHz in an 8
MHz raster at 6.900 MBd (256-QAM), 6.875 and 6.111 MBd (64-QAM). Every 64-QAM
multiplex decodes (314, 370, 378, 402, 434, 442, 466 MHz; MER 22–24 dB, a few
per cent of RS blocks uncorrectable); 370 MHz is an Axing head-end's network
with 10 services (TELE 5, DMAX, SPORT1, …). The 256-QAM multiplexes do not:
24–25 dB is what arrives, 256-QAM wants 27–28. What was found on the way:

- **The HackRF's DC offset** sits in the middle of a centre-tuned channel and
  passes the matched filter and the equaliser untouched; a running DC blocker
  in front took 370 MHz from MER 18.7 (no packets) to 23.3 dB (decoding).
- **The gains**: the C/N between a channel and the empty 254–302 MHz gap grows
  with the front-end gain up to the RF amp on and LNA 24–32 (~31 dB) and gets
  worse past it (LNA 40 lifts the gap: intermodulation). `--amp --lna 32 --vga
  8` at 20 MS/s. With the whole cable band at its input the HackRF's own
  dynamic range is the limit; a channel filter or a better radio is the way to
  256-QAM.
- **What unlocked symbols read**: points spread over the decision cells give
  a MER of 11.8 (16-QAM) to 24.1 dB (256-QAM). The first version took 24 dB on
  256-QAM's grid as a carrier (its loss threshold, 27 − 6, was under it) and
  chose the constellation by margin over need, which favours the dense ones on
  noise. Both now count from `Qam::random_mer_db`.
- Not the cause (each measured on captures): phase noise (the fourth-power line
  of the equalised symbols is as sharp as on a simulated signal; the error is
  isotropic and does not grow with the radius), I/Q imbalance (a widely linear
  equaliser's conjugate taps stay at zero), long echoes (nothing above −44 dB
  past 1.5 µs), dropped USB buffers (none).
- The transport stream lock is given 2 M symbols (0.3 s): a real channel's
  decision-directed equaliser takes far longer than the loopback tests'.

Tools: `decdvbt-cli` examples `cable_survey` (PSD of a band in 1 MHz cells
with the ADC level) and `hackrf_record` (a cs8 capture at any centre, gains,
rate and baseband filter, with dropped buffers counted); `decdvbt-rx` example
`dvbc_file` (the receiver over a capture, the scope symbols and taps dumped).

**Engine and GUI (2026-11-28).**

- **The cable raster** is a channel plan, `Plan::Cable` (`--country cable`,
  "Cable (DVB-C)" in the GUI's country box): 8 MHz from 114 to 858 MHz,
  channel n at 106 + 8·n MHz; S21–S41 (306–466) and C21–C69 (474–858) named,
  the slots under 306 MHz by their frequency ("162"). Picking it is what puts
  the receiver on cable; the band scan, the channel box and `scan` follow the
  plan. The terrestrial plans' learnt channel offsets and the automatic
  centring are left out on cable (its channels sit exactly on the raster and
  touch: no block edge to find; and its channel numbers are not theirs).
- **The symbol rate is found** (`dvbc::estimate_symbol_rate`, `DvbcAuto`):
  the channel cut out at its −10 dB width, the clock line of |x|² looked for
  between 0.70 and 1.05 of that width (folded back where the radio's rate is
  under twice it), parabolic to a few baud; 2^19 samples. On the live feed
  every DVB-C channel's rate came out right (6.900, 6.875, 6.111 MBd; the
  line 40 to 190 times its window's median), and EuroDOCSIS's 6.952. A rate
  that gives no packets in six acquisitions is looked for again.
- **The engine** has `Command::Cable(Option<CableAsk>)` (rate and QAM, each
  found when `None`); `Decode` then runs `DvbcAuto` instead of the
  `AutoReceiver`, and `DecoderUpdate::dvbc` carries its status. The DVB-T
  sounder rests on cable.
- **Scopes**: the matched filter's symbols before the equaliser, the
  equaliser's output before the carrier is taken out, and the symbols decided
  on with the constellation's points (`Scopes::dvbc`; the error maps take the
  square ones). **The channel plots** come from the equaliser's taps
  (`channel_from_taps`): the response is 1/W(f) to ±Rs/2 (in the roll-off
  beyond, 1/W is noise), its group delay, and the impulse response under a
  Hann window (the band's hard edges ring at −13 dB otherwise), with the
  strongest echoes and the equaliser's reach as the "guard".
- **The card**: DVB-C, the QAM, the rate (found or set), the receiver's state,
  carrier and clock offsets, the RS figures, and the MER as the C/N.
- `Locked` means the RS code has corrected blocks in the last 20 000 symbols,
  not only that the sync bytes are there (they are found at error rates the
  code cannot undo: 256-QAM on the live feed read "locked" with every block
  lost).
- **20 MS/s on cable** for a HackRF (the GUI switches to it with the cable
  plan, `decode --dvbc` and `scan --country cable` use it): at 10 MS/s its
  filter cuts a 6.9 MBd channel's edges, the equaliser lifts them with the
  noise, and S29 lost 53 % of its RS blocks against 4 % at 20 MS/s.
- **The band scan** pauses the cable receiver (it would start again on every
  channel, the rate found anew each time, and take the time the scan's
  spectrum rows need: 2 s a channel instead of 1). The strip names every
  slot that fits ("S21", "C34", "162").

**The open points, done (2026-11-29).**

- **Spectral inversion**: a mirrored spectrum (I and Q swapped) gives the
  conjugate constellation, on which timing, the blind equaliser and the
  carrier all work and the grid looks clean; only the labels are mirrored,
  so no sync byte comes. When the carrier is clean and no RS block has ever
  been good, the receiver tries the other spectrum after 300 000 symbols (2 M
  otherwise), before it strikes the constellation off (`DvbcStatus::inverted`,
  "spectrum inverted" on the card and in `decode`). On the live feed the
  EuroDOCSIS downstream at 162 MHz is sent mirrored: it now locks (64-QAM
  6.952 MBd, PID 0x1FFE: DOCSIS MAC frames, not decoded further).
- **The cable delivery descriptor (0x44)** is read from the NIT
  (`psi::CableDelivery`: centre and symbol rate in BCD, the constellation,
  FEC outer/inner). The live network's NIT (Axing) lists every multiplex with
  what the receiver had found on its own (370 MHz 64-QAM 6.875 MBd, 402 MHz
  6.111, 338 MHz 256-QAM 6.9, …). `decode` prints the list (by frequency,
  forty at most), the TS analyser shows it, and the GUI keeps what every NIT
  says: tuning a cable channel it describes, with rate and QAM on auto, gives
  the receiver its values (no search); a hint that does not lock in six tries
  is dropped. It is chosen once a tuning, so a NIT arriving on the channel in
  hand does not restart the receiver.
- **The front at 20 MS/s**: a half-band decimator (`decdvbt_dsp::halfband`,
  23 taps not zero, 68 dB where it would fold) to 10 MS/s where that still
  holds the channel, and the DC offset taken out as a block's mean (smoothed
  over blocks) instead of a per-sample filter: 21.6 → 8.2 % of a core on the
  370 MHz capture, the whole receiver 82 → 67 %, MER and RS figures the same.
- **The symbol rate's search** takes its level from the spectrum's smoothed
  peak near the middle (a median over a fixed ±1 MHz was the noise's for a
  narrow channel): 0.5 to 6.952 MBd are found at 2, 10 and 20 MS/s (tests at
  0.5, 1.74, 3.48, 6.111, 6.875, 6.9; live 6.111 to 6.952).
- **The transmitter sends DVB-C** (`TxConfig::dvbc`, the TX app's Standard
  box, `decdvbt-tx --dvbc 256 --symbol-rate 6.9`): the modulator makes the
  radio's rate itself (native: the lowest of 2–20 MS/s with a quarter to
  spare: 10 MS/s for 6.9 MBd), the NIT carries the cable delivery descriptor,
  the safety model is the TX's (arm, licence, cable and attenuator). The
  modulator is a polyphase table now (512 phases × 25 taps, the vector dot
  product): 99 → 29 % of a core at 10 MS/s. A test decodes the TX's own cs8
  bytes with the receiver.

**DOCSIS metadata (2026-11-29).** A DOCSIS downstream (cable internet) is
J.83 Annex A like DVB-C, so the receiver decodes its transport stream; PID
0x1FFE carries its MAC frames (`decdvbt-ts::docsis`, read by `TsAnalyser`,
`TsReport::docsis`). **Network metadata only**: the user data is never opened,
and what identifies a modem (its MAC address in RNG-RSP, the service ids in
MAP) is only ever counted. Read: SYNC, UCD (each upstream's frequency,
symbol rate, mini-slot, burst modulations), MAP (the share of an upstream
granted for data, and how many service ids were), MDD (the MAC domain's
downstream list with frequency, QAM, annex and primary capability, its
upstreams, the IP provisioning mode, early authentication), and of the
user data only how many frames and bytes there were, how many carry the
privacy element (BPI+) and a DSID. The load is the share of the channel's
clean payload bytes that are not stuffing (whole frames would undercount: a
long data frame spans eight packets, and one bad packet loses it).

Checked on the live feed's 162 MHz downstream: the HCS is CRC-16/X.25 (it
matched 4917 of 5086 headers; the rest were in RS blocks that did not
correct), the LLC length is the management body's length less 18 bytes in
every one of 8645 messages (a second check besides the HCS: the search a
byte at a time through damaged stretches passes the HCS by chance once in
65 536). What it says: DOCSIS 3.0, 12 downstreams 162–250 MHz (64-QAM, annex
A, all primary capable), 8 upstreams 31.4–57 MHz at 2.56 MBd QPSK, 5–15 % of
their mini-slots granted for data, IPv4 only, about 30 % downstream load, a
third of the data frames encrypted. `decode` prints it; the GUI's transport
stream window has a DOCSIS tab (and shows it in place of the empty service
list), and the card says the channel is cable internet.

**DOCSIS 3.1 OCD/DPD (2026-11-29).** An OFDM downstream is announced on the
SC-QAM channels of its MAC domain too: the MDD marks it (its list entry has
OFDM PLC parameters, sub-TLV 7, and its frequency is the PLC's), the OCD
gives its layout and each DPD one profile's bit loading. Read (the encodings
as Wireshark's DOCSIS dissector has them, MULPI 3.1 not at hand): the OCD's
FFT size (4K at 50 kHz, 8K at 25 kHz), cyclic prefix and roll-off (as
samples at 204.8 MHz), subcarrier 0's frequency, the interleaving depth, the
subcarrier assignments (ranges, every-other ranges and lists) of the
excluded subcarriers, the continuous pilots and the PLC, primary
capability. From these: the occupied band (lowest to highest subcarrier
not excluded), the notches inside it, the PLC's frequency. A DPD's
assignments (TLV 5, a default or specific ranges and lists) and vectors (TLV
6, a 16-bit length, a nibble a subcarrier) give each data subcarrier its
modulation code, which is its bits (2 QPSK … 14 16384-QAM); a profile's
loading, mean bits and gross rate (bits a symbol over the symbol with its
prefix, before LDPC and the scattered pilots) follow. Version 5 messages in
parts (the multipart byte: last part's number high, this part's low) are put
together; an OCD or DPD of an older version is taken for a misread header
and dropped. Tested on constructed messages only: the live network carries
no OFDM channel (its MDD lists 12 SC-QAM downstreams, management version 4).

Not yet: the GUI's NIT hint only from NITs seen in this run (not kept
between runs).