// made by CasualArclamp
//! What a DOCSIS downstream (cable internet, carried like DVB-C: J.83 Annex
//! A, EuroDOCSIS) says about its network, from the MAC frames on PID 0x1FFE:
//! the downstream and upstream channels, how the upstreams are used, and how
//! much of the traffic is encrypted. **Network metadata only**: the user data
//! is never opened, and what identifies a modem (its MAC address in RNG-RSP,
//! the service ids in MAP) is only ever counted, never kept or shown.
//!
//! The stream (DOCSIS 3.0 MULPI §6.2 and the PHY's MPEG framing): MAC frames
//! back to back across the packets' payloads, a pointer field where a frame
//! starts in a packet, 0xFF stuffing between frames. A frame is
//!
//! ```text
//! FC(1) MAC_PARM(1) LEN(2) [EHDR(MAC_PARM bytes, if FC's EHDR_ON)] HCS(2) …LEN−EHDR bytes
//! ```
//!
//! HCS is CRC-16/X.25 over the header: a frame that fails it (an RS block
//! that could not be corrected, or a misplaced start) is skipped a byte at a
//! time until a header checks again. FC's type: 0 a user data PDU (Ethernet),
//! 3 MAC-specific (FC_PARM 0 timing, 1 management, 3 fragmentation, 28
//! concatenation). A management message is an LLC frame: DA SA LEN DSAP(0)
//! SSAP(0) control(3) version type reserved, its payload, a CRC-32.
//!
//! Read: SYNC (counted), UCD (types 2, 29, 35, 51: an upstream's frequency,
//! symbol rate, mini-slot and burst profiles), MAP (the upstream's use: the
//! mini-slots granted for data over those mapped, and how many distinct
//! service ids were granted), MDD (DOCSIS 3.0: the downstream channel list,
//! the upstream channels, the IP provisioning mode), and DOCSIS 3.1's OCD and
//! DPD: an OFDM downstream's layout (FFT size, cyclic prefix, where its
//! subcarriers lie, which are excluded, pilots or the PLC) and the bit loading
//! of each of its profiles, from which the profile's gross rate follows. A
//! version 5 message may come in parts (the header's multipart byte: the
//! last part's number high, this part's low); the parts are put together.

use std::collections::{BTreeMap, BTreeSet};

/// The PID DOCSIS MAC frames are carried on.
pub const PID_DOCSIS: u16 = 0x1FFE;

/// A longer frame than this is a misread length.
const MAX_FRAME: usize = 4096;

/// CRC-16/X.25 (reflected 0x1021, initial and final 0xFFFF): the HCS.
pub fn crc16_x25(data: &[u8]) -> u16 {
    let mut c = 0xFFFFu16;
    for &b in data {
        c ^= u16::from(b);
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    !c
}

/// A management message type's name (MULPI table 6-21; 49–51 DOCSIS 3.1).
pub fn message_name(t: u8) -> &'static str {
    match t {
        1 => "SYNC",
        2 => "UCD",
        3 => "MAP",
        4 => "RNG-REQ",
        5 => "RNG-RSP",
        6 => "REG-REQ",
        7 => "REG-RSP",
        8 => "UCC-REQ",
        9 => "UCC-RSP",
        10 => "TRI-TCD",
        11 => "TRI-TSI",
        12 => "BPKM-REQ",
        13 => "BPKM-RSP",
        14 => "REG-ACK",
        15 => "DSA-REQ",
        16 => "DSA-RSP",
        17 => "DSA-ACK",
        18 => "DSC-REQ",
        19 => "DSC-RSP",
        20 => "DSC-ACK",
        21 => "DSD-REQ",
        22 => "DSD-RSP",
        23 => "DCC-REQ",
        24 => "DCC-RSP",
        25 => "DCC-ACK",
        26 => "DCI-REQ",
        27 => "DCI-RSP",
        28 => "UP-DIS",
        29 => "UCD (2.0)",
        30 => "INIT-RNG-REQ",
        31 => "TST-REQ",
        32 => "DCD",
        33 => "MDD",
        34 => "B-INIT-RNG-REQ",
        35 => "UCD (3.0)",
        49 => "OCD",
        50 => "DPD",
        51 => "UCD (3.1)",
        _ => "?",
    }
}

/// An upstream burst profile's modulation (UCD burst descriptor sub-TLV 1).
fn burst_modulation(code: u8) -> &'static str {
    match code {
        1 => "QPSK",
        2 => "16-QAM",
        3 => "8-QAM",
        4 => "32-QAM",
        5 => "64-QAM",
        6 => "128-QAM",
        7 => "256-QAM",
        _ => "?",
    }
}

/// An upstream channel: what its UCD says and how its MAPs use it.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Upstream {
    pub id: u8,
    /// Centre, Hz (0: no UCD seen yet).
    pub freq_hz: u32,
    /// Symbol rate, Bd.
    pub symbol_rate: u32,
    /// Mini-slot size, in 6.25 µs ticks.
    pub mini_slot_ticks: u8,
    /// The UCD's message type (2, 29, 35 or 51).
    pub ucd_type: u8,
    /// (interval usage code, modulation) of each burst profile.
    pub bursts: Vec<(u8, &'static str)>,
    pub maps: u64,
    /// Mini-slots the MAPs laid out, and those granted for data.
    pub minislots: u64,
    pub data_minislots: u64,
    /// Distinct service ids granted data since the start (a count only).
    pub sids_granted: usize,
}

impl Upstream {
    /// The share of the upstream granted for data, 0 to 1.
    pub fn utilisation(&self) -> f64 {
        if self.minislots == 0 {
            0.0
        } else {
            self.data_minislots as f64 / self.minislots as f64
        }
    }
}

/// A downstream channel of the MDD's list.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DsChannel {
    pub id: u8,
    pub freq_hz: u32,
    pub qam: &'static str,
    /// J.83 annex: 'A' (EuroDOCSIS), 'B' (North America), 'C' (Japan).
    pub annex: char,
    /// A modem may make this its primary channel.
    pub primary: bool,
}

/// What the MAC domain descriptor (MDD, DOCSIS 3.0) says.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Mdd {
    /// The id of the downstream channel this stream is.
    pub this_channel: u8,
    pub downstreams: Vec<DsChannel>,
    pub upstream_ids: Vec<u8>,
    pub ip_mode: Option<&'static str>,
    pub early_auth: Option<bool>,
}

/// What a subcarrier of an OFDM channel is used for (the OCD).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Use {
    Data,
    Pilot,
    Excluded,
    Plc,
}

/// OFDM's sample rate, Hz (MULPI 3.1, PHY 3.1 §7.5): 4096 or 8192 samples a
/// symbol before the cyclic prefix.
const OFDM_FS: f64 = 204.8e6;

/// An OFDM subcarrier's loading by its bits: "zero", "QPSK", "4096-QAM", ….
pub fn loading_name(bits: u8) -> String {
    match bits {
        0 => "zero".into(),
        2 => "QPSK".into(),
        b => format!("{}-QAM", 1u32 << b),
    }
}

/// One profile of an OFDM channel (the DPD), as bit loading over the
/// channel's data subcarriers.
#[derive(Debug, Clone, PartialEq)]
pub struct OfdmProfile {
    /// 0–15 the data profiles A, B, …; 255 the NCP's.
    pub id: u8,
    pub ccc: u8,
    /// (bits a subcarrier, subcarriers), most bits first; 0 is zero-bit loaded.
    pub loading: Vec<(u8, usize)>,
    /// Mean bits a data subcarrier.
    pub mean_bits: f64,
    /// Bits a second over all data subcarriers, before the FEC (and the
    /// scattered pilots, which the OCD does not list), b/s.
    pub gross_bps: f64,
}

impl OfdmProfile {
    /// "A", "B", … or "NCP".
    pub fn name(&self) -> String {
        match self.id {
            255 => "NCP".into(),
            i @ 0..=25 => char::from(b'A' + i).to_string(),
            i => i.to_string(),
        }
    }
}

/// A DOCSIS 3.1 OFDM downstream, from its OCD and DPDs.
#[derive(Debug, Clone, PartialEq)]
pub struct OfdmChannel {
    pub id: u8,
    pub ccc: u8,
    /// 4096 (50 kHz) or 8192 (25 kHz).
    pub fft: u16,
    pub spacing_hz: u32,
    /// Cyclic prefix and roll-off, samples at 204.8 MHz.
    pub cyclic_prefix: Option<u16>,
    pub roll_off: Option<u16>,
    pub interleaving_depth: Option<u8>,
    /// Subcarrier 0's centre, Hz.
    pub zero_hz: u32,
    /// The lowest and highest subcarrier not excluded, Hz (centres).
    pub low_hz: u32,
    pub high_hz: u32,
    /// Subcarriers not excluded; those excluded between the edges (notches);
    /// continuous pilots.
    pub active: usize,
    pub notched: usize,
    pub pilots: usize,
    /// The PLC's lowest subcarrier, Hz.
    pub plc_hz: Option<u32>,
    pub primary: Option<bool>,
    pub profiles: Vec<OfdmProfile>,
}

impl OfdmChannel {
    /// The occupied width, Hz (edge subcarrier to edge subcarrier).
    pub fn width_hz(&self) -> u32 {
        self.high_hz.saturating_sub(self.low_hz) + self.spacing_hz
    }

    /// The symbol's length with its cyclic prefix, s.
    pub fn symbol_s(&self) -> f64 {
        (f64::from(self.fft) + f64::from(self.cyclic_prefix.unwrap_or(0))) / OFDM_FS
    }
}

/// An OCD as read.
#[derive(Debug, Clone)]
struct Ocd {
    ccc: u8,
    fft: u16,
    cyclic_prefix: Option<u16>,
    roll_off: Option<u16>,
    interleaving_depth: Option<u8>,
    zero_hz: u32,
    uses: Vec<Use>,
    primary: Option<bool>,
}

/// A DPD as read: each subcarrier's modulation code (0xFF: the default's),
/// and the default.
#[derive(Debug, Clone)]
struct Dpd {
    ccc: u8,
    codes: Vec<u8>,
    default: Option<u8>,
}

/// The subcarriers a subcarrier assignment (OCD and DPD TLV 5) names: its
/// first byte's top two bits the kind (0 a range, 1 a range taking every
/// other, 2 a list), then two 16-bit indices or the list.
fn assigned(v: &[u8]) -> Vec<usize> {
    let ix = |i: usize| usize::from(u16::from_be_bytes([v[i], v[i + 1]]) & 0x1FFF);
    match v[0] >> 6 {
        0 | 1 if v.len() >= 5 => {
            let step = if v[0] >> 6 == 1 { 2 } else { 1 };
            (ix(1)..=ix(3)).step_by(step).collect()
        }
        2 => (1..v.len().saturating_sub(1)).step_by(2).map(ix).collect(),
        _ => Vec::new(),
    }
}

/// A snapshot of what has been read.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DocsisReport {
    /// Frames whose header checked, and the times the stream was lost and
    /// found again (a header that did not check).
    pub frames: u64,
    pub resyncs: u64,
    /// User data frames (not opened), their bytes, and how many carry the
    /// baseline privacy element (BPI+: encrypted) or a DSID (DOCSIS 3.0).
    pub data_frames: u64,
    pub data_bytes: u64,
    pub encrypted_frames: u64,
    pub dsid_frames: u64,
    /// (type, name, count) of the management messages.
    pub messages: Vec<(u8, &'static str, u64)>,
    /// The highest management message version seen (1: DOCSIS 1.x style,
    /// 4: DOCSIS 3.0, 5: 3.1).
    pub max_version: u8,
    pub upstreams: Vec<Upstream>,
    pub mdd: Option<Mdd>,
    /// DOCSIS 3.1 OFDM downstreams (OCD, with their DPDs), by id.
    pub ofdm: Vec<OfdmChannel>,
    /// The share of the channel's bytes that are MAC frames, not stuffing
    /// (or null packets): the downstream's load, 0 to 1.
    pub load: f64,
}

/// The parts of a multipart message in hand, by number.
type Parts = Vec<Option<Vec<u8>>>;

/// The reader: fed PID 0x1FFE's payloads.
#[derive(Default)]
pub struct Docsis {
    buf: Vec<u8>,
    synced: bool,
    /// The last header checked (for counting resyncs, not bad bytes).
    in_step: bool,
    /// Payload bytes taken in, and the stuffing among them: the load is
    /// what is not stuffing, whether or not its frames came whole (a long
    /// data frame spans eight packets; one lost and it is gone).
    payload_bytes: u64,
    stuffing: u64,
    r: DocsisReport,
    messages: BTreeMap<u8, u64>,
    upstreams: BTreeMap<u8, Upstream>,
    sids: BTreeMap<u8, BTreeSet<u16>>,
    ocd: BTreeMap<u8, Ocd>,
    dpd: BTreeMap<(u8, u8), Dpd>,
    /// Parts of multipart messages: (type, the fixed bytes) to the parts' TLVs.
    parts: BTreeMap<(u8, Vec<u8>), Parts>,
}

/// Reads a run of TLVs: (type, value).
fn tlvs(b: &[u8]) -> impl Iterator<Item = (u8, &[u8])> {
    let mut i = 0;
    std::iter::from_fn(move || {
        if i + 2 > b.len() {
            return None;
        }
        let (t, l) = (b[i], usize::from(b[i + 1]));
        let v = &b[i + 2..(i + 2 + l).min(b.len())];
        i += 2 + l;
        Some((t, v))
    })
}

fn be32(v: &[u8]) -> u32 {
    v.iter().take(4).fold(0, |a, &b| a << 8 | u32::from(b))
}

impl Docsis {
    pub fn new() -> Docsis {
        Docsis::default()
    }

    /// A packet of the PID was lost (its RS block not corrected): the
    /// frame in hand is broken; wait for the next pointer field.
    pub fn lost(&mut self) {
        self.synced = false;
        self.buf.clear();
    }

    /// One packet's payload (after the header and any adaptation field);
    /// `pusi` says it holds a pointer field.
    pub fn push(&mut self, pusi: bool, payload: &[u8]) {
        let body = if pusi {
            let Some(&ptr) = payload.first() else { return };
            let rest = &payload[1..];
            if !self.synced {
                self.synced = true;
                self.buf.clear();
                rest.get(usize::from(ptr)..).unwrap_or(&[])
            } else {
                rest
            }
        } else if self.synced {
            payload
        } else {
            return;
        };
        self.payload_bytes += body.len() as u64;
        self.buf.extend_from_slice(body);
        self.frames();
    }

    fn frames(&mut self) {
        let mut p = 0;
        let buf = std::mem::take(&mut self.buf);
        loop {
            while p < buf.len() && buf[p] == 0xFF {
                p += 1;
                self.stuffing += u64::from(self.in_step);
            }
            if p + 6 > buf.len() {
                break;
            }
            let fc = buf[p];
            let ehl = if fc & 1 != 0 {
                usize::from(buf[p + 1])
            } else {
                0
            };
            if p + 6 + ehl > buf.len() {
                break;
            }
            let hcs = u16::from_le_bytes([buf[p + 4 + ehl], buf[p + 5 + ehl]]);
            let len = usize::from(u16::from_be_bytes([buf[p + 2], buf[p + 3]]));
            let concatenation = fc >> 1 == 0b111_1100;
            if crc16_x25(&buf[p..p + 4 + ehl]) != hcs || (!concatenation && len > MAX_FRAME) {
                if self.in_step {
                    self.r.resyncs += 1;
                    self.in_step = false;
                }
                p += 1;
                continue;
            }
            self.in_step = true;
            // A concatenation header is followed by its frames, each read
            // as itself.
            let total = if concatenation { 6 + ehl } else { 4 + len + 2 };
            if p + total > buf.len() {
                break;
            }
            self.frame(&buf[p..p + total], ehl);
            p += total;
        }
        self.buf = buf;
        self.buf.drain(..p);
    }

    fn frame(&mut self, f: &[u8], ehl: usize) {
        self.r.frames += 1;
        let fc = f[0];
        match (fc >> 6, (fc >> 1) & 0x1F) {
            (0, _) => {
                self.r.data_frames += 1;
                self.r.data_bytes += f.len() as u64;
                // The extended header's elements: type 4 is BP_DOWN (the
                // privacy element of an encrypted frame), 8 the DSID.
                let e = &f[4..4 + ehl];
                let (mut i, mut enc, mut dsid) = (0, false, false);
                while i < e.len() {
                    let (t, l) = (e[i] >> 4, usize::from(e[i] & 0x0F));
                    enc |= t == 4;
                    dsid |= t == 8;
                    i += 1 + l;
                }
                self.r.encrypted_frames += u64::from(enc);
                self.r.dsid_frames += u64::from(dsid);
            }
            (3, 0 | 1) => self.management(&f[6 + ehl..]),
            _ => {}
        }
    }

    fn management(&mut self, b: &[u8]) {
        // DA SA LEN DSAP SSAP control version type reserved … CRC-32. The
        // LLC length runs from DSAP to the payload's end: a second check
        // besides the HCS, which a search a byte at a time through a damaged
        // stretch passes by chance once in 65 536 tries.
        if b.len() < 24
            || b[14] != 0
            || b[15] != 0
            || b[16] != 3
            || !(1..=5).contains(&b[17])
            || usize::from(u16::from_be_bytes([b[12], b[13]])) != b.len() - 18
        {
            return;
        }
        let t = b[18];
        *self.messages.entry(t).or_default() += 1;
        self.r.max_version = self.r.max_version.max(b[17]);
        let pl = &b[20..b.len() - 4];
        match t {
            2 | 29 | 35 | 51 => self.ucd(t, pl),
            3 => self.map(pl),
            33 => self.mdd(pl),
            49 => {
                if let Some((fixed, t)) = self.whole(t, b[17], b[19], pl, 2) {
                    self.ocd(&fixed, &t);
                }
            }
            50 => {
                if let Some((fixed, t)) = self.whole(t, b[17], b[19], pl, 3) {
                    self.dpd(&fixed, &t);
                }
            }
            _ => {}
        }
    }

    /// A message's fixed bytes and its TLVs, once all its parts are in: a
    /// version 5 message's multipart byte holds the last part's number (high
    /// four bits) and this part's (low).
    fn whole(
        &mut self,
        t: u8,
        version: u8,
        multipart: u8,
        pl: &[u8],
        fixed: usize,
    ) -> Option<(Vec<u8>, Vec<u8>)> {
        // OCD and DPD are DOCSIS 3.1's, always version 5: an older version
        // is a misread header.
        if pl.len() < fixed || version < 5 {
            return None;
        }
        let (head, tlv) = pl.split_at(fixed);
        let (last, this) = (usize::from(multipart >> 4), usize::from(multipart & 0x0F));
        if multipart == 0 {
            return Some((head.to_vec(), tlv.to_vec()));
        }
        if this > last {
            return None;
        }
        let slot = self.parts.entry((t, head.to_vec())).or_default();
        if slot.len() != last + 1 {
            *slot = vec![None; last + 1];
        }
        slot[this] = Some(tlv.to_vec());
        if slot.iter().all(Option::is_some) {
            let all = self.parts.remove(&(t, head.to_vec()))?;
            Some((head.to_vec(), all.into_iter().flatten().flatten().collect()))
        } else {
            None
        }
    }

    /// Channel id, configuration change count, then TLVs: 0 the FFT size (0
    /// 4K, 1 8K), 1 the cyclic prefix and 2 the roll-off (codes, below), 3
    /// subcarrier 0's frequency (Hz), 4 the time interleaving depth, 5 a
    /// subcarrier assignment (its first byte's low five bits the use: 1
    /// continuous pilots, 16 excluded, 20 the PLC), 6 primary capable.
    fn ocd(&mut self, head: &[u8], tlv: &[u8]) {
        let (id, ccc) = (head[0], head[1]);
        let mut o = Ocd {
            ccc,
            fft: 4096,
            cyclic_prefix: None,
            roll_off: None,
            interleaving_depth: None,
            zero_hz: 0,
            uses: Vec::new(),
            primary: None,
        };
        let mut marks = Vec::new();
        for (t, v) in tlvs(tlv) {
            match (t, v.first()) {
                (0, Some(&x)) => o.fft = if x == 1 { 8192 } else { 4096 },
                (1, Some(&x)) => {
                    o.cyclic_prefix = [192, 256, 512, 768, 1024].get(usize::from(x)).copied()
                }
                (2, Some(&x)) => o.roll_off = [0, 64, 128, 192, 256].get(usize::from(x)).copied(),
                (3, Some(_)) if v.len() == 4 => o.zero_hz = be32(v),
                (4, Some(&x)) => o.interleaving_depth = Some(x),
                (5, Some(&x)) => {
                    let u = match x & 0x1F {
                        1 => Use::Pilot,
                        16 => Use::Excluded,
                        20 => Use::Plc,
                        _ => continue,
                    };
                    marks.push((u, assigned(v)));
                }
                (6, Some(&x)) => o.primary = Some(x == 1),
                _ => {}
            }
        }
        o.uses = vec![Use::Data; usize::from(o.fft)];
        for (u, ix) in marks {
            for i in ix {
                if let Some(s) = o.uses.get_mut(i) {
                    *s = u;
                }
            }
        }
        self.ocd.insert(id, o);
    }

    /// Channel id, profile id, configuration change count, then TLVs: 5 a
    /// subcarrier assignment (first byte: bit 5 set for the default, the low
    /// four bits the modulation code), 6 (a 16-bit length) a vector: a
    /// 13-bit first subcarrier, then a code a nibble, high nibble first.
    fn dpd(&mut self, head: &[u8], tlv: &[u8]) {
        let (id, profile, ccc) = (head[0], head[1], head[2]);
        let mut d = Dpd {
            ccc,
            codes: vec![0xFF; 8192],
            default: None,
        };
        let mut i = 0;
        while i + 2 <= tlv.len() {
            let t = tlv[i];
            let (l, at) = if t == 6 {
                if i + 3 > tlv.len() {
                    break;
                }
                (
                    usize::from(u16::from_be_bytes([tlv[i + 1], tlv[i + 2]])),
                    i + 3,
                )
            } else {
                (usize::from(tlv[i + 1]), i + 2)
            };
            let v = &tlv[at..(at + l).min(tlv.len())];
            i = at + l;
            match t {
                5 if !v.is_empty() => {
                    let code = v[0] & 0x0F;
                    if v[0] & 0x20 != 0 {
                        d.default = Some(code);
                    } else {
                        for k in assigned(v) {
                            if let Some(c) = d.codes.get_mut(k) {
                                *c = code;
                            }
                        }
                    }
                }
                6 if v.len() >= 2 => {
                    let start = usize::from(u16::from_be_bytes([v[0], v[1]]) & 0x1FFF);
                    let odd = v[0] & 0x80 != 0;
                    let n = 2 * (v.len() - 2) - usize::from(odd);
                    for k in 0..n {
                        let byte = v[2 + k / 2];
                        let code = if k % 2 == 0 { byte >> 4 } else { byte & 0x0F };
                        if let Some(c) = d.codes.get_mut(start + k) {
                            *c = code;
                        }
                    }
                }
                _ => {}
            }
        }
        self.dpd.insert((id, profile), d);
    }

    /// The OFDM channels known, with their profiles evaluated over the OCD's
    /// data subcarriers.
    fn ofdm(&self) -> Vec<OfdmChannel> {
        self.ocd
            .iter()
            .map(|(&id, o)| {
                let spacing_hz = if o.fft == 8192 { 25_000 } else { 50_000 };
                let at = |i: usize| o.zero_hz + spacing_hz * i as u32;
                let on: Vec<usize> = (0..o.uses.len())
                    .filter(|&i| o.uses[i] != Use::Excluded)
                    .collect();
                let (lo, hi) = (
                    on.first().copied().unwrap_or(0),
                    on.last().copied().unwrap_or(0),
                );
                let count = |u: Use| o.uses.iter().filter(|&&x| x == u).count();
                let notched = (lo..=hi).filter(|&i| o.uses[i] == Use::Excluded).count();
                let mut c = OfdmChannel {
                    id,
                    ccc: o.ccc,
                    fft: o.fft,
                    spacing_hz,
                    cyclic_prefix: o.cyclic_prefix,
                    roll_off: o.roll_off,
                    interleaving_depth: o.interleaving_depth,
                    zero_hz: o.zero_hz,
                    low_hz: at(lo),
                    high_hz: at(hi),
                    active: on.len(),
                    notched: if on.is_empty() { 0 } else { notched },
                    pilots: count(Use::Pilot),
                    plc_hz: o.uses.iter().position(|&u| u == Use::Plc).map(at),
                    primary: o.primary,
                    profiles: Vec::new(),
                };
                for (&(_, p), d) in self.dpd.range((id, 0)..=(id, 255)) {
                    let mut hist = BTreeMap::<u8, usize>::new();
                    for (i, &u) in o.uses.iter().enumerate() {
                        if u != Use::Data {
                            continue;
                        }
                        let code = match d.codes[i] {
                            0xFF => d.default,
                            x => Some(x),
                        };
                        // Codes 2, 4, 6, … are QPSK, 16-QAM, 64-QAM, …: the
                        // code is the bits; 1 (a pilot in a vector) and the
                        // reserved odd codes below 7 carry none.
                        if let Some(x @ (0 | 2 | 4 | 6..=14)) = code {
                            *hist.entry(x).or_default() += 1;
                        }
                    }
                    let n: usize = hist.values().sum();
                    let bits: usize = hist.iter().map(|(&b, &k)| usize::from(b) * k).sum();
                    c.profiles.push(OfdmProfile {
                        id: p,
                        ccc: d.ccc,
                        loading: hist.into_iter().rev().collect(),
                        mean_bits: if n > 0 { bits as f64 / n as f64 } else { 0.0 },
                        gross_bps: bits as f64 / c.symbol_s(),
                    });
                }
                c
            })
            .collect()
    }

    fn upstream(&mut self, id: u8) -> &mut Upstream {
        self.upstreams.entry(id).or_insert_with(|| Upstream {
            id,
            ..Upstream::default()
        })
    }

    /// Upstream channel id, configuration change count, mini-slot size,
    /// downstream channel id, then TLVs: 1 symbol rate (×160 kBd), 2
    /// frequency (Hz), 4 and 5 burst descriptors (IUC, then sub-TLVs: 1 the
    /// modulation).
    fn ucd(&mut self, t: u8, pl: &[u8]) {
        if pl.len() < 4 {
            return;
        }
        let (id, slot) = (pl[0], pl[2]);
        let mut freq = None;
        let mut rate = None;
        let mut bursts = Vec::new();
        for (tt, v) in tlvs(&pl[4..]) {
            match tt {
                1 if !v.is_empty() => rate = Some(u32::from(v[0]) * 160_000),
                2 if v.len() == 4 => freq = Some(be32(v)),
                4 | 5 if !v.is_empty() => {
                    if let Some((_, m)) = tlvs(&v[1..]).find(|(st, sv)| *st == 1 && !sv.is_empty())
                    {
                        bursts.push((v[0], burst_modulation(m[0])));
                    }
                }
                _ => {}
            }
        }
        let u = self.upstream(id);
        u.ucd_type = t;
        u.mini_slot_ticks = slot;
        if let Some(f) = freq {
            u.freq_hz = f;
        }
        if let Some(r) = rate {
            u.symbol_rate = r;
        }
        if !bursts.is_empty() {
            bursts.sort_unstable();
            u.bursts = bursts;
        }
    }

    /// Upstream id, UCD count, elements, reserved, alloc start, ack time,
    /// backoffs (4), then 4-byte elements: SID (14 bits), IUC (4), offset
    /// (14). Each element runs to the next one's offset; data grants are IUC
    /// 5 and 6 (short and long data) and 9–11 (advanced PHY).
    fn map(&mut self, pl: &[u8]) {
        if pl.len() < 16 {
            return;
        }
        let (id, n) = (pl[0], usize::from(pl[2]));
        let ies: Vec<(u16, u8, u16)> = pl[16..]
            .as_chunks::<4>()
            .0
            .iter()
            .take(n)
            .map(|c| {
                let x = u32::from_be_bytes(*c);
                (
                    (x >> 18) as u16,
                    ((x >> 14) & 0x0F) as u8,
                    (x & 0x3FFF) as u16,
                )
            })
            .collect();
        let (mut total, mut data) = (0u64, 0u64);
        let mut granted = Vec::new();
        for w in ies.windows(2) {
            let ((sid, iuc, off), (_, _, next)) = (w[0], w[1]);
            let len = u64::from(next.saturating_sub(off));
            total += len;
            if matches!(iuc, 5 | 6 | 9 | 10 | 11) && len > 0 {
                data += len;
                granted.push(sid);
            }
        }
        let u = self.upstream(id);
        u.maps += 1;
        u.minislots += total;
        u.data_minislots += data;
        let set = self.sids.entry(id).or_default();
        set.extend(granted);
        let count = set.len();
        self.upstream(id).sids_granted = count;
    }

    /// Configuration change count, fragments, fragment number, this
    /// channel's id, then TLVs: 1 a downstream channel (1 id, 2 frequency, 3
    /// modulation and annex, 4 primary capable), 5 IP initialisation (1 the
    /// provisioning mode), 6 early authentication, 7 an upstream channel (1
    /// its id).
    fn mdd(&mut self, pl: &[u8]) {
        if pl.len() < 4 {
            return;
        }
        let first = pl[2] <= 1;
        let mut m = match (&self.r.mdd, first) {
            // A later fragment adds to the first.
            (Some(m), false) => m.clone(),
            _ => Mdd::default(),
        };
        m.this_channel = pl[3];
        for (t, v) in tlvs(&pl[4..]) {
            match t {
                1 => {
                    let mut c = DsChannel {
                        id: 0,
                        freq_hz: 0,
                        qam: "?",
                        annex: '?',
                        primary: false,
                    };
                    for (st, sv) in tlvs(v) {
                        match (st, sv.first()) {
                            (1, Some(&id)) => c.id = id,
                            (2, Some(_)) => c.freq_hz = be32(sv),
                            (3, Some(&x)) => {
                                c.qam = match x & 0x0F {
                                    0 => "64-QAM",
                                    1 => "256-QAM",
                                    _ => "?",
                                };
                                c.annex = match x >> 4 {
                                    0 => 'A',
                                    1 => 'B',
                                    2 => 'C',
                                    _ => '?',
                                };
                            }
                            (4, Some(&x)) => c.primary = x & 1 != 0,
                            // OFDM PLC parameters: an OFDM channel, whose
                            // frequency is its PLC's.
                            (7, Some(_)) => c.qam = "OFDM",
                            _ => {}
                        }
                    }
                    if !m.downstreams.iter().any(|d| d.id == c.id) {
                        m.downstreams.push(c);
                    }
                }
                5 => {
                    if let Some((_, sv)) = tlvs(v).find(|(st, sv)| *st == 1 && !sv.is_empty()) {
                        m.ip_mode = Some(match sv[0] {
                            0 => "IPv4 only",
                            1 => "IPv6 only",
                            2 => "alternate",
                            3 => "dual stack",
                            _ => "?",
                        });
                    }
                }
                6 if !v.is_empty() => m.early_auth = Some(v[0] != 0),
                7 => {
                    if let Some((_, sv)) = tlvs(v).find(|(st, sv)| *st == 1 && !sv.is_empty())
                        && !m.upstream_ids.contains(&sv[0])
                    {
                        m.upstream_ids.push(sv[0]);
                    }
                }
                _ => {}
            }
        }
        m.downstreams.sort_by_key(|d| d.freq_hz);
        m.upstream_ids.sort_unstable();
        self.r.mdd = Some(m);
    }

    /// What has been read; `channel_packets` is the packets the channel's
    /// load is counted against (PID 0x1FFE's and the null packets, error-free).
    pub fn report(&self, channel_packets: u64) -> DocsisReport {
        let mut r = self.r.clone();
        r.messages = self
            .messages
            .iter()
            .map(|(&t, &n)| (t, message_name(t), n))
            .collect();
        r.upstreams = self.upstreams.values().cloned().collect();
        r.ofdm = self.ofdm();
        r.upstreams
            .sort_by_key(|u| (u.freq_hz == 0, u.freq_hz, u.id));
        let capacity = channel_packets as f64 * 184.0;
        let used = self.payload_bytes.saturating_sub(self.stuffing);
        r.load = if capacity > 0.0 {
            (used as f64 / capacity).min(1.0)
        } else {
            0.0
        };
        r
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_hcs_is_crc16_x25() {
        // The CRC catalogue's check value for "123456789".
        assert_eq!(crc16_x25(b"123456789"), 0x906E);
    }

    /// A MAC frame: `fc`, an extended header, the body; LEN and HCS filled.
    fn frame(fc: u8, ehdr: &[u8], body: &[u8]) -> Vec<u8> {
        let fc = if ehdr.is_empty() { fc } else { fc | 1 };
        let len = ehdr.len() + body.len();
        let mut f = vec![fc, ehdr.len() as u8, (len >> 8) as u8, len as u8];
        f.extend_from_slice(ehdr);
        let hcs = crc16_x25(&f);
        f.extend_from_slice(&hcs.to_le_bytes());
        f.extend_from_slice(body);
        f
    }

    /// A management message of `t` with `payload`, as a MAC frame.
    fn mgmt(t: u8, version: u8, payload: &[u8]) -> Vec<u8> {
        mgmt_part(t, version, 0, payload)
    }

    /// … with the multipart byte (version 5) `mp`.
    fn mgmt_part(t: u8, version: u8, mp: u8, payload: &[u8]) -> Vec<u8> {
        let mut b = vec![0x01, 0xE0, 0x2F, 0, 0, 1]; // a DOCSIS multicast DA
        b.extend_from_slice(&[0x00, 0x11, 0x22, 0x33, 0x44, 0x55]); // the CMTS
        // The LLC length: from DSAP to the end of the payload.
        b.extend_from_slice(&(6 + payload.len() as u16).to_be_bytes());
        b.extend_from_slice(&[0, 0, 3, version, t, mp]);
        b.extend_from_slice(payload);
        b.extend_from_slice(&[0; 4]); // CRC-32 (not checked)
        frame(0xC2, &[], &b)
    }

    fn tlv(t: u8, v: &[u8]) -> Vec<u8> {
        let mut x = vec![t, v.len() as u8];
        x.extend_from_slice(v);
        x
    }

    /// `stream` in packets of PID 0x1FFE (the pointer field on each that
    /// starts a frame where `starts` says), stuffed with 0xFF.
    fn packets(stream: &[u8], starts: &[usize]) -> Vec<(bool, Vec<u8>)> {
        let mut out = Vec::new();
        let mut at = 0;
        while at < stream.len() {
            let next = starts.iter().copied().find(|&s| s >= at && s < at + 183);
            let (pusi, mut p) = match next {
                Some(s) => (true, vec![(s - at) as u8]),
                None => (false, Vec::new()),
            };
            let room = 184 - p.len();
            let end = (at + room).min(stream.len());
            p.extend_from_slice(&stream[at..end]);
            p.resize(184, 0xFF);
            out.push((pusi, p));
            at = end;
        }
        out
    }

    #[test]
    fn a_downstream_is_read_and_nothing_personal_is_kept() {
        let mut ucd = vec![3, 7, 2, 1];
        ucd.extend(tlv(1, &[16]));
        ucd.extend(tlv(2, &53_800_000u32.to_be_bytes()));
        let mut b1 = vec![1];
        b1.extend(tlv(1, &[1]));
        ucd.extend(tlv(4, &b1));
        let mut b5 = vec![5];
        b5.extend(tlv(1, &[2]));
        ucd.extend(tlv(4, &b5));
        // A MAP of upstream 3: 100 mini-slots of request contention, a data
        // grant of 30 to SID 0x123, one of 20 to SID 0x124, the null element.
        let mut map = vec![3, 7, 4, 0];
        map.extend_from_slice(&[0; 12]);
        for (sid, iuc, off) in [
            (0x3FFFu32, 1u32, 0u32),
            (0x123, 6, 100),
            (0x124, 5, 130),
            (0, 7, 150),
        ] {
            map.extend_from_slice(&(sid << 18 | iuc << 14 | off).to_be_bytes());
        }
        let mut mdd = vec![9, 1, 1, 2];
        for (id, mhz) in [(1u8, 162u32), (2, 170)] {
            let mut c = tlv(1, &[id]);
            c.extend(tlv(2, &(mhz * 1_000_000).to_be_bytes()));
            c.extend(tlv(3, &[0x00]));
            c.extend(tlv(4, &[1]));
            mdd.extend(tlv(1, &c));
        }
        // An OFDM channel: its PLC's frequency and the PLC parameters.
        let mut c = tlv(1, &[33]);
        c.extend(tlv(2, &790_000_000u32.to_be_bytes()));
        c.extend(tlv(7, &[0x11]));
        mdd.extend(tlv(1, &c));
        mdd.extend(tlv(5, &tlv(1, &[3])));
        mdd.extend(tlv(6, &[0]));
        mdd.extend(tlv(7, &tlv(1, &[3])));
        let mut stream = Vec::new();
        let mut starts = Vec::new();
        let mut add = |f: Vec<u8>, stream: &mut Vec<u8>| {
            starts.push(stream.len());
            stream.extend(f);
            stream.extend_from_slice(&[0xFF; 3]);
        };
        add(mgmt(1, 1, &[0, 0, 0, 1]), &mut stream);
        add(mgmt(2, 1, &ucd), &mut stream);
        add(mgmt(3, 1, &map), &mut stream);
        add(mgmt(33, 4, &mdd), &mut stream);
        // An encrypted data frame (BP_DOWN element, 4 bytes) and a clear one.
        add(frame(0x00, &[0x44, 1, 2, 3, 4], &[0xAB; 64]), &mut stream);
        add(frame(0x00, &[], &[0xCD; 100]), &mut stream);
        // A broken header (the HCS will not check), then the stream again.
        stream.extend_from_slice(&[0x00, 0x00, 0x00, 0x10, 0x12, 0x34]);
        add(mgmt(1, 1, &[0, 0, 0, 2]), &mut stream);
        let pk = packets(&stream, &starts);
        let mut d = Docsis::new();
        for (pusi, p) in &pk {
            d.push(*pusi, p);
        }
        let r = d.report(pk.len() as u64 * 2);
        assert_eq!(r.frames, 7);
        assert_eq!(r.resyncs, 1);
        assert_eq!((r.data_frames, r.encrypted_frames), (2, 1));
        let names: Vec<_> = r.messages.iter().map(|m| (m.1, m.2)).collect();
        assert_eq!(names, [("SYNC", 2), ("UCD", 1), ("MAP", 1), ("MDD", 1)]);
        assert_eq!(r.max_version, 4);
        let u = &r.upstreams[0];
        assert_eq!((u.id, u.freq_hz, u.symbol_rate), (3, 53_800_000, 2_560_000));
        assert_eq!(u.bursts, [(1, "QPSK"), (5, "16-QAM")]);
        assert_eq!((u.maps, u.minislots, u.data_minislots), (1, 150, 50));
        assert_eq!(u.sids_granted, 2);
        let m = r.mdd.unwrap();
        assert_eq!(m.this_channel, 2);
        assert_eq!(m.downstreams.len(), 3);
        assert_eq!(m.downstreams[1].freq_hz, 170_000_000);
        assert_eq!((m.downstreams[2].id, m.downstreams[2].qam), (33, "OFDM"));
        assert_eq!(
            (m.downstreams[0].qam, m.downstreams[0].annex),
            ("64-QAM", 'A')
        );
        assert!(m.downstreams[0].primary);
        assert_eq!(m.ip_mode, Some("dual stack"));
        assert_eq!(m.early_auth, Some(false));
        assert_eq!(m.upstream_ids, [3]);
        // Half the packets were null packets: the load is under a half.
        assert!(r.load > 0.2 && r.load < 0.5, "{}", r.load);
    }

    #[test]
    fn an_ofdm_channel_and_its_profiles_are_read() {
        let range = |first: u8, a: u16, b: u16| {
            let mut v = vec![first];
            v.extend_from_slice(&a.to_be_bytes());
            v.extend_from_slice(&b.to_be_bytes());
            v
        };
        let list = |first: u8, ix: &[u16]| {
            let mut v = vec![first];
            for i in ix {
                v.extend_from_slice(&i.to_be_bytes());
            }
            v
        };
        // OCD of channel 33: 4K, a 256-sample prefix, the edges and a notch
        // of three excluded, four continuous pilots, the PLC at 1800–1807.
        let mut ocd = Vec::new();
        ocd.extend(tlv(0, &[0]));
        ocd.extend(tlv(1, &[1]));
        ocd.extend(tlv(2, &[1]));
        ocd.extend(tlv(3, &700_000_000u32.to_be_bytes()));
        ocd.extend(tlv(4, &[16]));
        ocd.extend(tlv(5, &range(16, 0, 147)));
        ocd.extend(tlv(5, &range(16, 3948, 4095)));
        ocd.extend(tlv(5, &list(0x80 | 16, &[2000, 2001, 2002])));
        ocd.extend(tlv(5, &list(0x80 | 1, &[200, 1000, 3000, 3900])));
        ocd.extend(tlv(5, &range(20, 1800, 1807)));
        ocd.extend(tlv(6, &[1]));
        // Profile A: 4096-QAM by default, 1024-QAM over 148–500, and a
        // vector of three from 3900 (a pilot, then two at 256-QAM).
        let mut dpd = vec![33, 0, 4];
        dpd.extend(tlv(5, &range(0x20 | 12, 0, 4095)));
        dpd.extend(tlv(5, &range(10, 148, 500)));
        dpd.extend_from_slice(&[6, 0, 4, 0x80 | (3900 >> 8) as u8, (3900 & 0xFF) as u8]);
        dpd.extend_from_slice(&[0x18, 0x80]);
        // The OCD in two parts (version 5, multipart 0x10 and 0x11).
        let cut = ocd.len() / 2;
        let mut p0 = vec![33, 7];
        p0.extend_from_slice(&ocd[..cut]);
        let mut p1 = vec![33, 7];
        p1.extend_from_slice(&ocd[cut..]);
        let mut stream = Vec::new();
        let mut starts = Vec::new();
        for f in [
            mgmt_part(49, 5, 0x10, &p0),
            mgmt_part(50, 5, 0, &dpd),
            mgmt_part(49, 5, 0x11, &p1),
        ] {
            starts.push(stream.len());
            stream.extend(f);
        }
        let pk = packets(&stream, &starts);
        let mut d = Docsis::new();
        for (pusi, p) in &pk {
            d.push(*pusi, p);
        }
        let r = d.report(pk.len() as u64);
        assert_eq!(r.max_version, 5);
        let [c] = &r.ofdm[..] else {
            panic!("{:?}", r.ofdm)
        };
        assert_eq!((c.id, c.ccc, c.fft, c.spacing_hz), (33, 7, 4096, 50_000));
        assert_eq!((c.cyclic_prefix, c.roll_off), (Some(256), Some(64)));
        assert_eq!(c.interleaving_depth, Some(16));
        assert_eq!((c.low_hz, c.high_hz), (707_400_000, 897_350_000));
        assert_eq!(c.width_hz(), 190_000_000);
        assert_eq!((c.active, c.notched, c.pilots), (3797, 3, 4));
        assert_eq!(c.plc_hz, Some(790_000_000));
        assert_eq!(c.primary, Some(true));
        let [a] = &c.profiles[..] else {
            panic!("{:?}", c.profiles)
        };
        assert_eq!(a.name(), "A");
        assert_eq!(a.loading, [(12, 3431), (10, 352), (8, 2)]);
        let bits = 3431.0 * 12.0 + 352.0 * 10.0 + 16.0;
        assert!(
            (a.gross_bps - bits / 21.25e-6).abs() < 1.0,
            "{}",
            a.gross_bps
        );
        assert!((a.mean_bits - bits / 3785.0).abs() < 1e-9);
    }

    #[test]
    fn a_lost_packet_waits_for_the_next_frame_start() {
        let f = mgmt(1, 1, &[0, 0, 0, 1]);
        let mut d = Docsis::new();
        // The middle of a frame, with no pointer field yet: ignored.
        d.push(false, &f[10..]);
        assert_eq!(d.report(1).frames, 0);
        let mut p = vec![0u8];
        p.extend_from_slice(&f);
        p.resize(184, 0xFF);
        d.push(true, &p);
        assert_eq!(d.report(2).frames, 1);
        d.lost();
        d.push(false, &p[1..]);
        assert_eq!(d.report(3).frames, 1);
    }
}

#[cfg(test)]
mod analyser {
    use crate::TsAnalyser;

    #[test]
    fn the_analyser_reads_pid_0x1ffe() {
        let mut a = TsAnalyser::new();
        // A SYNC frame on PID 0x1FFE (made as the module's tests make one),
        // then a null packet.
        let body = {
            let mut b = vec![
                0x01, 0xE0, 0x2F, 0, 0, 1, 0, 0x11, 0x22, 0x33, 0x44, 0x55, 0, 10,
            ];
            b.extend_from_slice(&[0, 0, 3, 1, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0]);
            b
        };
        let mut f = vec![0xC2, 0, 0, body.len() as u8];
        let hcs = super::crc16_x25(&f);
        f.extend_from_slice(&hcs.to_le_bytes());
        f.extend_from_slice(&body);
        let mut p = [0xFFu8; 188];
        p[..5].copy_from_slice(&[0x47, 0x5F, 0xFE, 0x10, 0]);
        p[5..5 + f.len()].copy_from_slice(&f);
        a.packet(&p);
        a.packet(&crate::null_packet());
        let r = a.report();
        let d = r.docsis.expect("a DOCSIS report");
        assert_eq!(d.messages, [(1, "SYNC", 1)]);
        assert!(
            r.pids
                .iter()
                .any(|p| p.pid == 0x1FFE && p.kind == "DOCSIS MAC frames")
        );
    }
}
