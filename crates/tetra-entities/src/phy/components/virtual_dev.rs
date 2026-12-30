//! Software air interface: exchanges burst bits with virtual mobiles instead of an SDR.

use std::collections::HashMap;
use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::time::{Duration, Instant};

use tetra_core::{TdmaTime, TrainingSequence};
use tetra_pdus::phy::traits::rxtx_dev::{RxBurstBits, RxSlotBits, RxTxDev, RxTxDevError, TxSlotBits};

use super::burst_consts::{CUB_BITS, NUB_BITS};
use super::train_consts::TIMESLOT_TYPE4_BITS;

/// RSSI reported for every virtual burst.
const VIRTUAL_RSSI_DBFS: f32 = -40.0;

/// One uplink burst from a mobile.
#[derive(Debug, Clone, PartialEq)]
pub enum UlBurst {
    /// Control burst in subslot 1 or 2 (`CUB_BITS` bits)
    Half(u8, Vec<u8>),
    /// Normal burst filling the slot (`NUB_BITS` bits)
    Full(TrainingSequence, Vec<u8>),
}

/// Everything transmitted in one uplink slot. Overlapping transmissions destroy each other.
#[derive(Default)]
pub struct UlSlot {
    full: Option<(TrainingSequence, Vec<u8>)>,
    half: [Option<Vec<u8>>; 2],
}

impl UlSlot {
    /// Combine all bursts sent in one slot. Returns the surviving signal and whether any collided.
    pub fn combine(bursts: impl IntoIterator<Item = UlBurst>) -> (Self, bool) {
        let mut out = Self::default();
        let mut users = [0usize; 2];
        for burst in bursts {
            match burst {
                UlBurst::Full(train, bits) => {
                    users[0] += 1;
                    users[1] += 1;
                    out.full = Some((train, bits));
                }
                UlBurst::Half(sub, bits) => {
                    let i = usize::from(sub != 1);
                    users[i] += 1;
                    out.half[i] = Some(bits);
                }
            }
        }
        if users.iter().any(|&n| n > 1) {
            // A full-slot burst is lost if either half was hit.
            out.full = None;
        }
        for i in 0..2 {
            if users[i] > 1 {
                out.half[i] = None;
            }
        }
        (out, users.iter().any(|&n| n > 1))
    }

    pub fn as_rx(&self, carrier_num: u16, time: TdmaTime) -> RxSlotBits<'_> {
        let mut rx = RxSlotBits {
            carrier_num,
            time,
            ..Default::default()
        };
        let burst = |train_type, bits| RxBurstBits {
            train_type,
            bits,
            rssi_dbfs: VIRTUAL_RSSI_DBFS,
        };
        if let Some((train, bits)) = &self.full {
            rx.slot = burst(*train, bits);
        }
        if let Some(bits) = &self.half[0] {
            rx.subslot1 = burst(TrainingSequence::ExtendedTrainSeq, bits);
        }
        if let Some(bits) = &self.half[1] {
            rx.subslot2 = burst(TrainingSequence::ExtendedTrainSeq, bits);
        }
        rx
    }

    /// Apply channel errors to the surviving bits.
    pub fn for_each_bit(&mut self, mut f: impl FnMut(&mut u8)) {
        let full = self.full.iter_mut().map(|(_, b)| b);
        full.chain(self.half.iter_mut().flatten()).flatten().for_each(&mut f);
    }
}

// ───── UDP wire format ─────
//
// Downlink: "TVD1" | seq u32 BE | 510 packed bits
// Uplink:   "TVU1" | slot u16 BE (slot number within the hyperframe) | kind u8 | packed bits
//   kind: 0 keep-alive, 1/2 control burst in subslot 1/2, 3/4 normal burst with training sequence 1/2

const DL_MAGIC: &[u8; 4] = b"TVD1";
const UL_MAGIC: &[u8; 4] = b"TVU1";
const SLOTS_PER_HYPERFRAME: i32 = 4 * 18 * 60;

fn pack(bits: &[u8], out: &mut Vec<u8>) {
    out.extend(
        bits.chunks(8)
            .map(|c| c.iter().enumerate().fold(0, |b, (i, x)| b | (x & 1) << (7 - i))),
    );
}

fn unpack(bytes: &[u8], len: usize) -> Option<Vec<u8>> {
    (bytes.len() == len.div_ceil(8)).then(|| (0..len).map(|i| bytes[i / 8] >> (7 - i % 8) & 1).collect())
}

pub fn encode_downlink(seq: u32, bits: &[u8]) -> Vec<u8> {
    let mut p = DL_MAGIC.to_vec();
    p.extend(seq.to_be_bytes());
    pack(bits, &mut p);
    p
}

pub fn decode_downlink(p: &[u8]) -> Option<(u32, Vec<u8>)> {
    let p = p.strip_prefix(DL_MAGIC)?;
    let (seq, bits) = p.split_first_chunk::<4>()?;
    Some((u32::from_be_bytes(*seq), unpack(bits, TIMESLOT_TYPE4_BITS)?))
}

/// `None` encodes a keep-alive, which also subscribes the sender to the downlink.
pub fn encode_uplink(burst: Option<(TdmaTime, &UlBurst)>) -> Vec<u8> {
    let mut p = UL_MAGIC.to_vec();
    let Some((time, burst)) = burst else {
        p.extend([0, 0, 0]);
        return p;
    };
    p.extend((time.to_int().rem_euclid(SLOTS_PER_HYPERFRAME) as u16).to_be_bytes());
    let (kind, bits) = match burst {
        UlBurst::Half(sub, bits) => (*sub, bits),
        UlBurst::Full(TrainingSequence::NormalTrainSeq2, bits) => (4, bits),
        UlBurst::Full(_, bits) => (3, bits),
    };
    p.push(kind);
    pack(bits, &mut p);
    p
}

/// Outer None: not ours / malformed. Inner None: keep-alive.
fn decode_uplink(p: &[u8]) -> Option<Option<(i32, UlBurst)>> {
    let p = p.strip_prefix(UL_MAGIC)?;
    let (&[s0, s1, kind], bits) = p.split_first_chunk::<3>()?;
    let burst = match kind {
        0 => return Some(None),
        1 | 2 => UlBurst::Half(kind, unpack(bits, CUB_BITS)?),
        3 => UlBurst::Full(TrainingSequence::NormalTrainSeq1, unpack(bits, NUB_BITS)?),
        4 => UlBurst::Full(TrainingSequence::NormalTrainSeq2, unpack(bits, NUB_BITS)?),
        _ => return None,
    };
    let slot = u16::from_be_bytes([s0, s1]) as i32;
    (slot < SLOTS_PER_HYPERFRAME).then_some(Some((slot, burst)))
}

// ───── UDP device ─────

/// The BS sends downlink slot D+1 and receives uplink slot D-2 in the same tick.
const UL_LAG: i32 = 3;
const CLIENT_TIMEOUT: Duration = Duration::from_secs(5);
const MAX_CLIENTS: usize = 64;
/// Furthest ahead a mobile may schedule a burst (13 granting-delay opportunities, plus frame 18).
const MAX_AHEAD: i32 = 80;
/// After a stall longer than this, restart the slot clock instead of racing to catch up.
const MAX_BEHIND: Duration = Duration::from_millis(200);

/// Real-time PHY backend for virtual mobiles over UDP.
pub struct RxTxDevVirtual {
    socket: UdpSocket,
    clients: HashMap<SocketAddr, Instant>,
    pending: HashMap<i32, HashMap<SocketAddr, UlBurst>>,
    rx: UlSlot,
    seq: u32,
    epoch: Instant,
    ticks: u32,
}

impl RxTxDevVirtual {
    pub fn bind(addr: &str) -> io::Result<Self> {
        let socket = UdpSocket::bind(addr)?;
        socket.set_nonblocking(true)?;
        Ok(Self {
            socket,
            clients: HashMap::new(),
            pending: HashMap::new(),
            rx: UlSlot::default(),
            seq: 0,
            epoch: Instant::now(),
            ticks: 0,
        })
    }

    pub fn local_addr(&self) -> io::Result<SocketAddr> {
        self.socket.local_addr()
    }

    /// Sleep until the next timeslot boundary (a timeslot is 85/6 ms).
    fn wait_for_slot(&mut self) {
        self.ticks += 1;
        let due = self.epoch + Duration::from_micros(self.ticks as u64 * 85_000 / 6);
        let now = Instant::now();
        if due > now {
            std::thread::sleep(due - now);
        } else if now - due > MAX_BEHIND {
            tracing::warn!(
                "virtual PHY: {} ms behind real time, restarting slot clock",
                (now - due).as_millis()
            );
            self.epoch = now;
            self.ticks = 0;
        }
        if self.ticks == 6_000 {
            // 85 s exactly: rebase so the counter never overflows
            self.epoch += Duration::from_secs(85);
            self.ticks = 0;
        }
    }

    fn receive(&mut self, ul_slot: i32) {
        let mut buf = [0u8; 256];
        // Bounded so a flood cannot stall the core loop
        for _ in 0..MAX_CLIENTS * 8 {
            let (len, from) = match self.socket.recv_from(&mut buf) {
                Ok(r) => r,
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(_) => continue, // e.g. ICMP unreachable from a client that went away
            };
            let Some(msg) = decode_uplink(&buf[..len]) else { continue };
            if !self.clients.contains_key(&from) {
                if self.clients.len() >= MAX_CLIENTS {
                    continue;
                }
                tracing::info!("virtual PHY: mobile connected from {}", from);
            }
            self.clients.insert(from, Instant::now());
            if let Some((slot, burst)) = msg {
                if (slot - ul_slot).rem_euclid(SLOTS_PER_HYPERFRAME) > MAX_AHEAD {
                    tracing::warn!("virtual PHY: uplink burst from {} arrived too late, dropped", from);
                } else {
                    self.pending.entry(slot).or_default().insert(from, burst);
                }
            }
        }
        self.clients.retain(|addr, seen| {
            let alive = seen.elapsed() < CLIENT_TIMEOUT;
            if !alive {
                tracing::info!("virtual PHY: mobile {} timed out", addr);
            }
            alive
        });
    }
}

impl RxTxDev for RxTxDevVirtual {
    fn rxtx_timeslot(&mut self, tx: &[TxSlotBits]) -> Result<Vec<Option<RxSlotBits<'_>>>, RxTxDevError> {
        self.wait_for_slot();
        let Some(slot) = tx.first() else { return Ok(vec![]) };
        let ul_time = slot.time.add_timeslots(-UL_LAG);
        let ul_slot = ul_time.to_int().rem_euclid(SLOTS_PER_HYPERFRAME);
        self.receive(ul_slot);

        if let Some(bits) = slot.slot {
            let packet = encode_downlink(self.seq, bits);
            for addr in self.clients.keys() {
                let _ = self.socket.send_to(&packet, addr);
            }
        }
        self.seq = self.seq.wrapping_add(1);

        let (rx, collided) = UlSlot::combine(self.pending.remove(&ul_slot).unwrap_or_default().into_values());
        if collided {
            tracing::debug!("virtual PHY: uplink collision at {}", ul_time);
        }
        self.rx = rx;
        Ok(vec![Some(self.rx.as_rx(slot.carrier_num, ul_time))])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wire_roundtrip_and_malformed() {
        let dl: Vec<u8> = (0..TIMESLOT_TYPE4_BITS).map(|i| (i % 3 == 0) as u8).collect();
        assert_eq!(decode_downlink(&encode_downlink(7, &dl)), Some((7, dl)));

        let t = TdmaTime { h: 3, m: 60, f: 18, t: 4 };
        for burst in [
            UlBurst::Half(2, vec![1; CUB_BITS]),
            UlBurst::Full(TrainingSequence::NormalTrainSeq2, vec![1; NUB_BITS]),
        ] {
            let p = encode_uplink(Some((t, &burst)));
            assert_eq!(decode_uplink(&p), Some(Some((SLOTS_PER_HYPERFRAME - 1, burst))));
            assert_eq!(decode_uplink(&p[..p.len() - 1]), None);
        }
        assert_eq!(decode_uplink(&encode_uplink(None)), Some(None));
        assert_eq!(decode_uplink(b"TVU1"), None);
        assert_eq!(decode_uplink(b"junk"), None);
    }

    #[test]
    fn overlap_destroys_only_overlapping_bursts() {
        let (s, hit) = UlSlot::combine([UlBurst::Half(1, vec![1]), UlBurst::Half(2, vec![0])]);
        assert!(!hit && s.half.iter().all(Option::is_some));

        let (s, hit) = UlSlot::combine([UlBurst::Half(1, vec![1]), UlBurst::Half(1, vec![0]), UlBurst::Half(2, vec![0])]);
        assert!(hit && s.half[0].is_none() && s.half[1].is_some());

        let full = UlBurst::Full(TrainingSequence::NormalTrainSeq1, vec![1]);
        let (s, hit) = UlSlot::combine([full, UlBurst::Half(2, vec![0])]);
        assert!(hit && s.full.is_none() && s.half[1].is_none());
    }
}
