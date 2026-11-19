//! Byte formats shared with the vehicle: tierlink frames and acks (tierlink `wire.hpp`), the
//! teleop control messages (`src/messages.cpp`), fleet_telemetry commands (`command_gate.cpp`),
//! and the few CDR fields the screen shows.

pub struct Header {
    pub seq: u64,
    pub stream_seq: u64,
    /// The vehicle's CLOCK_MONOTONIC: comparable with this host's only on the same host.
    pub sent_ns: i64,
    pub keyframe: bool,
    pub chunk: u16,
    pub chunks: u16,
    /// One XOR parity piece per this many pieces; a chunk at or past `chunks` is a parity piece.
    pub fec_group: u8,
}

fn u64_at(b: &[u8], at: usize) -> u64 {
    u64::from_le_bytes(b[at..at + 8].try_into().unwrap())
}

fn u16_at(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}

pub fn decode_header(b: &[u8]) -> Option<Header> {
    if b.len() != 30 {
        return None;
    }
    let h = Header {
        seq: u64_at(b, 0),
        stream_seq: u64_at(b, 8),
        sent_ns: u64_at(b, 16) as i64,
        keyframe: b[24] != 0,
        chunk: u16_at(b, 25),
        chunks: u16_at(b, 27),
        fec_group: b[29],
    };
    (h.chunks > 0 && h.chunk < h.chunks + parity_count(h.chunks, h.fec_group)).then_some(h)
}

/// Parity pieces of an item: one per group of `fec_group` data pieces (tierlink `parity_count`).
pub fn parity_count(chunks: u16, fec_group: u8) -> u16 {
    if fec_group == 0 { 0 } else { chunks.div_ceil(fec_group as u16) }
}

/// One stream's pieces back into items (tierlink `Reassembler`), rebuilding one lost piece per
/// FEC group from its XOR parity: a newer item drops an unfinished older one, and a late piece of
/// an older item is ignored.
#[derive(Default)]
pub struct Reassembler {
    newest: Option<u64>,
    fec_group: u8,
    pieces: Vec<Option<Vec<u8>>>,
    parity: Vec<Option<Vec<u8>>>,
    received: usize,
    done: bool,
}

impl Reassembler {
    pub fn add(&mut self, h: &Header, piece: Vec<u8>) -> Option<Vec<u8>> {
        if self.newest.is_some_and(|n| h.stream_seq < n) {
            return None;
        }
        if h.chunks == 1 && h.fec_group == 0 {
            self.newest = Some(h.stream_seq);
            self.done = true;
            return Some(piece);
        }
        if self.newest != Some(h.stream_seq) || self.pieces.len() != h.chunks as usize || self.fec_group != h.fec_group {
            self.newest = Some(h.stream_seq);
            self.fec_group = h.fec_group;
            self.pieces = vec![None; h.chunks as usize];
            self.parity = vec![None; parity_count(h.chunks, h.fec_group) as usize];
            self.received = 0;
            self.done = false;
        }
        if self.done || piece.is_empty() {
            return None;
        }
        let group = if h.chunk >= h.chunks {
            let g = (h.chunk - h.chunks) as usize;
            if self.parity[g].is_some() {
                return None;
            }
            self.parity[g] = Some(piece);
            g
        } else {
            let slot = &mut self.pieces[h.chunk as usize];
            if slot.is_some() {
                return None;
            }
            *slot = Some(piece);
            self.received += 1;
            if self.fec_group == 0 { 0 } else { h.chunk as usize / self.fec_group as usize }
        };
        if self.fec_group != 0 {
            self.recover(group);
        }
        if self.received < self.pieces.len() {
            return None;
        }
        self.done = true;
        self.parity.clear();
        Some(std::mem::take(&mut self.pieces).into_iter().flatten().flatten().collect())
    }

    /// The parity holds the XOR of the group's sizes (2 bytes) and of its bytes padded to the
    /// longest, so with one piece missing the others give it back.
    fn recover(&mut self, group: usize) {
        let Some(parity) = &self.parity[group] else { return };
        if parity.len() < 2 {
            return;
        }
        let first = group * self.fec_group as usize;
        let last = (first + self.fec_group as usize).min(self.pieces.len());
        let missing: Vec<usize> = (first..last).filter(|&i| self.pieces[i].is_none()).collect();
        if missing.len() != 1 {
            return;
        }
        let mut size = u16::from_le_bytes([parity[0], parity[1]]) as usize;
        let mut out = parity[2..].to_vec();
        for p in self.pieces[first..last].iter().flatten() {
            size ^= p.len();
            for (o, b) in out.iter_mut().zip(p) {
                *o ^= b;
            }
        }
        if size > out.len() {
            return;
        }
        out.truncate(size);
        self.pieces[missing[0]] = Some(out);
        self.received += 1;
    }
}

/// fleetd's history reply: per message its receive time (Unix ns, u64 LE), length (u32 LE) and
/// bytes. A truncated tail is dropped.
pub fn decode_history(b: &[u8]) -> Vec<(u64, Vec<u8>)> {
    let mut out = Vec::new();
    let mut at = 0;
    while at + 12 <= b.len() {
        let t = u64_at(b, at);
        let n = u32::from_le_bytes(b[at + 8..at + 12].try_into().unwrap()) as usize;
        if at + 12 + n > b.len() {
            break;
        }
        out.push((t, b[at + 12..at + 12 + n].to_vec()));
        at += 12 + n;
    }
    out
}

pub fn encode_ack(seq: u64, received_ns: u64) -> Vec<u8> {
    let mut out = seq.to_le_bytes().to_vec();
    out.extend_from_slice(&received_ns.to_le_bytes());
    out
}

const MESSAGE_VERSION: u8 = 1;

// Teleop control messages: version byte, u16-length strings.
struct Writer(Vec<u8>);

impl Writer {
    fn new() -> Self {
        Writer(vec![MESSAGE_VERSION])
    }
    fn str(mut self, s: &str) -> Self {
        self.0.extend_from_slice(&(s.len() as u16).to_le_bytes());
        self.0.extend_from_slice(s.as_bytes());
        self
    }
    fn u64(mut self, v: u64) -> Self {
        self.0.extend_from_slice(&v.to_le_bytes());
        self
    }
    fn f64(self, v: f64) -> Self {
        self.u64(v.to_bits())
    }
    fn u8(mut self, v: u8) -> Self {
        self.0.push(v);
        self
    }
}

pub fn encode_arm(robot: &str, session: &str, epoch: u64) -> Vec<u8> {
    Writer::new().str(robot).str(session).u64(epoch).0
}

pub fn encode_stop(robot: &str, session: &str, epoch: u64) -> Vec<u8> {
    Writer::new().str(robot).str(session).u64(epoch).0
}

pub struct Motion<'a> {
    pub robot: &'a str,
    pub session: &'a str,
    pub epoch: u64,
    pub sequence: u64,
    pub sent_unix_ns: u64,
    pub valid_for_ns: u64,
    pub linear_mps: f64,
    pub angular_rps: f64,
    pub deadman: bool,
}

pub fn encode_motion(m: &Motion) -> Vec<u8> {
    Writer::new()
        .str(m.robot)
        .str(m.session)
        .u64(m.epoch)
        .u64(m.sequence)
        .u64(m.sent_unix_ns)
        .u64(m.valid_for_ns)
        .f64(m.linear_mps)
        .f64(m.angular_rps)
        .u8(m.deadman as u8)
        .0
}

pub struct ArmState {
    pub epoch: u64,
    pub armed: bool,
    pub reason: String,
}

struct Reader<'a> {
    b: &'a [u8],
    at: usize,
    ok: bool,
}

impl<'a> Reader<'a> {
    fn new(b: &'a [u8], version: u8) -> Self {
        Reader { b, at: 1, ok: b.first() == Some(&version) }
    }
    fn take(&mut self, n: usize) -> &'a [u8] {
        self.ok = self.ok && self.at + n <= self.b.len();
        if !self.ok {
            return &[];
        }
        self.at += n;
        &self.b[self.at - n..self.at]
    }
    fn u8(&mut self) -> u8 {
        self.take(1).first().copied().unwrap_or(0)
    }
    fn u64(&mut self) -> u64 {
        let b = self.take(8);
        if b.len() == 8 { u64::from_le_bytes(b.try_into().unwrap()) } else { 0 }
    }
    fn str16(&mut self) -> String {
        let n = self.take(2);
        let n = if n.len() == 2 { u16::from_le_bytes([n[0], n[1]]) as usize } else { 0 };
        String::from_utf8_lossy(self.take(n)).into_owned()
    }
    fn str64(&mut self) -> String {
        let n = self.u64() as usize;
        String::from_utf8_lossy(self.take(n)).into_owned()
    }
    fn done(&self) -> bool {
        self.ok && self.at == self.b.len()
    }
}

/// The vehicle's round trip to the server in nanoseconds (`encode_hop`).
pub fn decode_hop(b: &[u8]) -> Option<u64> {
    let mut r = Reader::new(b, MESSAGE_VERSION);
    let rtt = r.u64();
    r.done().then_some(rtt)
}

pub fn decode_state(b: &[u8]) -> Option<ArmState> {
    let mut r = Reader::new(b, MESSAGE_VERSION);
    let _robot = r.str16();
    let _session = r.str16();
    let s = ArmState { epoch: r.u64(), armed: r.u8() != 0, reason: r.str16() };
    r.done().then_some(s)
}

// fleet_telemetry commands: version byte, u64-length strings and payload.
pub fn encode_command(cmd_id: &str, interface: &str, issued_unix_ms: u64, ttl_ms: u64, payload: &[u8]) -> Vec<u8> {
    let mut out = vec![MESSAGE_VERSION];
    for s in [cmd_id.as_bytes(), interface.as_bytes()] {
        out.extend_from_slice(&(s.len() as u64).to_le_bytes());
        out.extend_from_slice(s);
    }
    out.extend_from_slice(&issued_unix_ms.to_le_bytes());
    out.extend_from_slice(&ttl_ms.to_le_bytes());
    out.extend_from_slice(&(payload.len() as u64).to_le_bytes());
    out.extend_from_slice(payload);
    out
}

pub fn decode_result(b: &[u8]) -> Option<(String, &'static str)> {
    let mut r = Reader::new(b, MESSAGE_VERSION);
    let id = r.str64();
    let status = match r.u8() {
        0 => "done",
        1 => "unknown",
        2 => "expired",
        3 => "duplicate",
        _ => "invalid",
    };
    r.done().then_some((id, status))
}

/// Catalog line: name, type, topic, delivery, tab separated.
pub fn decode_catalog(b: &[u8]) -> Vec<(String, String)> {
    String::from_utf8_lossy(b)
        .lines()
        .filter_map(|l| {
            let f: Vec<&str> = l.split('\t').collect();
            (f.len() == 4).then(|| (f[0].to_string(), f[1].to_string()))
        })
        .collect()
}

// CDR (little endian), aligned from the end of the 4-byte encapsulation header.
struct Cdr<'a> {
    b: &'a [u8],
    at: usize,
}

impl<'a> Cdr<'a> {
    fn new(b: &'a [u8]) -> Option<Self> {
        (b.len() >= 4 && b[1] == 1).then_some(Cdr { b, at: 4 })
    }
    fn align(&mut self, n: usize) {
        self.at = 4 + (self.at - 4).div_ceil(n) * n;
    }
    fn skip(&mut self, n: usize) -> Option<()> {
        (self.at + n <= self.b.len()).then(|| self.at += n)
    }
    fn u32(&mut self) -> Option<u32> {
        self.align(4);
        let v = u32::from_le_bytes(self.b.get(self.at..self.at + 4)?.try_into().ok()?);
        self.at += 4;
        Some(v)
    }
    fn f64(&mut self) -> Option<f64> {
        self.align(8);
        let v = f64::from_le_bytes(self.b.get(self.at..self.at + 8)?.try_into().ok()?);
        self.at += 8;
        Some(v)
    }
    fn string(&mut self) -> Option<()> {
        let n = self.u32()? as usize;
        self.skip(n)
    }
    fn header(&mut self) -> Option<()> {
        self.u32()?;
        self.u32()?;
        self.string()
    }
}

/// twist.twist.linear.x of nav_msgs/msg/Odometry.
pub fn odometry_speed(b: &[u8]) -> Option<f64> {
    let mut c = Cdr::new(b)?;
    c.header()?;
    c.string()?;
    for _ in 0..(7 + 36) {
        c.f64()?;
    }
    c.f64()
}

/// latitude and longitude of sensor_msgs/msg/NavSatFix.
pub fn navsatfix(b: &[u8]) -> Option<(f64, f64)> {
    let mut c = Cdr::new(b)?;
    c.header()?;
    c.skip(1)?;
    c.align(2);
    c.skip(2)?;
    Some((c.f64()?, c.f64()?))
}

/// hunter_mux_msgs/msg/CmdMode in CDR: the source hunter_mux selects (1 navigation, 2 remote).
pub fn cmd_mode_cdr(mode: i8) -> Vec<u8> {
    vec![0, 1, 0, 0, mode as u8]
}

#[derive(Clone, Copy)]
pub struct MuxStatus {
    pub mode: i8,
    pub source: i8,
    pub remote_allowed: bool,
}

/// hunter_mux_msgs/msg/MuxStatus: mode, cmd_source, remote_status and three activity flags.
pub fn mux_status(b: &[u8]) -> Option<MuxStatus> {
    let f = b.get(4..10)?;
    (b[1] == 1).then(|| MuxStatus { mode: f[0] as i8, source: f[1] as i8, remote_allowed: f[2] != 0 })
}

/// is_estop of hunter_mux_msgs/msg/EStopStatus: true while the e-stop is latched.
pub fn estop_latched(b: &[u8]) -> Option<bool> {
    let f = b.get(4..7)?;
    (b[1] == 1).then_some(f[0] != 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn state_round_trips_the_vehicle_layout() {
        let mut b = vec![1u8];
        for s in ["r01", "s"] {
            b.extend_from_slice(&(s.len() as u16).to_le_bytes());
            b.extend_from_slice(s.as_bytes());
        }
        b.extend_from_slice(&7u64.to_le_bytes());
        b.push(1);
        b.extend_from_slice(&0u16.to_le_bytes());
        let s = decode_state(&b).unwrap();
        assert!(s.armed && s.epoch == 7 && s.reason.is_empty());
        assert!(decode_state(&b[..b.len() - 1]).is_none());
    }

    #[test]
    fn header_and_ack_layout() {
        let mut b = 3u64.to_le_bytes().to_vec();
        b.extend_from_slice(&9u64.to_le_bytes());
        b.extend_from_slice(&5u64.to_le_bytes());
        b.push(1);
        b.extend_from_slice(&0u16.to_le_bytes());
        b.extend_from_slice(&2u16.to_le_bytes());
        b.push(0);
        let h = decode_header(&b).unwrap();
        assert!(h.seq == 3 && h.stream_seq == 9 && h.keyframe && h.chunks == 2 && h.fec_group == 0);
        assert!(decode_header(&b[..29]).is_none());
        let mut r = Reassembler::default();
        assert!(r.add(&h, vec![1]).is_none());
        let second = Header { chunk: 1, ..h };
        assert_eq!(r.add(&second, vec![2]), Some(vec![1, 2]));
        assert_eq!(encode_ack(3, 4)[8], 4);
    }

    #[test]
    fn history_layout() {
        let mut b = 5u64.to_le_bytes().to_vec();
        b.extend_from_slice(&2u32.to_le_bytes());
        b.extend_from_slice(&[7, 8]);
        b.extend_from_slice(&6u64.to_le_bytes());
        b.extend_from_slice(&9u32.to_le_bytes());
        assert_eq!(decode_history(&b), vec![(5, vec![7, 8])]);
    }

    #[test]
    fn hop_and_mux_layouts() {
        let mut b = vec![1u8];
        b.extend_from_slice(&42_000_000u64.to_le_bytes());
        assert_eq!(decode_hop(&b), Some(42_000_000));
        assert!(decode_hop(&b[..8]).is_none());
        let s = mux_status(&[0, 1, 0, 0, 2, 1, 1, 0, 1, 1]).unwrap();
        assert!(s.mode == 2 && s.source == 1 && s.remote_allowed);
        assert_eq!(estop_latched(&[0, 1, 0, 0, 1, 0, 0]), Some(true));
        assert!(estop_latched(&[0, 1, 0, 0, 1]).is_none());
    }
}
