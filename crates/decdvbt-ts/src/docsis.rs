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
//! the upstream channels, the IP provisioning mode).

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
    /// The share of the channel's bytes that are MAC frames, not stuffing
    /// (or null packets): the downstream's load, 0 to 1.
    pub load: f64,
}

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
            _ => {}
        }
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
        let mut b = vec![0x01, 0xE0, 0x2F, 0, 0, 1]; // a DOCSIS multicast DA
        b.extend_from_slice(&[0x00, 0x11, 0x22, 0x33, 0x44, 0x55]); // the CMTS
        // The LLC length: from DSAP to the end of the payload.
        b.extend_from_slice(&(6 + payload.len() as u16).to_be_bytes());
        b.extend_from_slice(&[0, 0, 3, version, t, 0]);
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
        assert_eq!(m.downstreams.len(), 2);
        assert_eq!(m.downstreams[1].freq_hz, 170_000_000);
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
