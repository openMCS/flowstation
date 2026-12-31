//! A software TETRA mobile (MS), independent of the BS code paths it exercises.
//!
//! [`Ms::on_downlink`] takes one 510-bit downlink burst per timeslot; [`Ms::take_uplink`] returns the
//! burst, if any, to send in the uplink slot of the same number. Channel coding and PDU codecs are
//! shared with the BS crates; everything stateful (sync, random access, calls, floor) is here.
//!
//! Not modelled: encryption, calls to telephone numbers, SDS, cell reselection, energy economy.

#[cfg(feature = "codec")]
pub mod codec;

use std::collections::{BTreeMap, VecDeque};

use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use tetra_core::{BitBuffer, BurstType, PhyBlockNum, PhyBlockType, SsiType, TdmaTime, TetraAddress, TrainingSequence};
use tetra_entities::lmac::components::{errorcontrol as ec, scrambler};
use tetra_entities::phy::components::burst_consts::*;
use tetra_entities::phy::components::train_consts::*;
use tetra_entities::phy::components::virtual_dev::UlBurst;
use tetra_pdus::cmce::enums::cmce_pdu_type_dl::CmcePduTypeDl;
use tetra_pdus::cmce::enums::disconnect_cause::DisconnectCause;
use tetra_pdus::cmce::enums::party_type_identifier::PartyTypeIdentifier;
use tetra_pdus::cmce::enums::transmission_grant::TransmissionGrant;
use tetra_pdus::cmce::fields::basic_service_information::BasicServiceInformation;
use tetra_pdus::cmce::pdus::{
    d_call_proceeding::DCallProceeding, d_connect::DConnect, d_connect_acknowledge::DConnectAcknowledge, d_release::DRelease,
    d_setup::DSetup, d_tx_granted::DTxGranted, u_alert::UAlert, u_connect::UConnect, u_disconnect::UDisconnect, u_setup::USetup,
    u_tx_ceased::UTxCeased, u_tx_demand::UTxDemand,
};
use tetra_pdus::mle::pdus::d_mle_sync::DMleSync;
use tetra_pdus::mm::enums::location_update_type::LocationUpdateType;
use tetra_pdus::mm::enums::mm_pdu_type_dl::MmPduTypeDl;
use tetra_pdus::mm::fields::group_identity_location_demand::GroupIdentityLocationDemand;
use tetra_pdus::mm::fields::group_identity_uplink::GroupIdentityUplink;
use tetra_pdus::mm::pdus::u_location_update_demand::ULocationUpdateDemand;
use tetra_pdus::umac::enums::access_assign_dl_usage::AccessAssignDlUsage as DlUse;
use tetra_pdus::umac::enums::access_assign_ul_usage::AccessAssignUlUsage as UlUse;
use tetra_pdus::umac::enums::basic_slotgrant_cap_alloc::BasicSlotgrantCapAlloc as Cap;
use tetra_pdus::umac::enums::reservation_requirement::ReservationRequirement;
use tetra_pdus::umac::fields::channel_allocation::ChanAllocElement;
use tetra_pdus::umac::pdus::{
    access_assign::AccessAssign, mac_access::MacAccess, mac_data::MacData, mac_end_dl::MacEndDl, mac_end_hu::MacEndHu,
    mac_resource::MacResource, mac_sync::MacSync,
};
use tetra_saps::control::enums::{circuit_mode_type::CircuitModeType, communication_type::CommunicationType};
use tetra_saps::tmv::TmvUnitdataReq;
use tetra_saps::tmv::enums::logical_chans::LogicalChannel;
use tetra_saps::tp::TpUnitdataInd;

/// One TCH/S block: two 137-bit ACELP frames (60 ms), one bit per byte.
pub type Speech = [u8; 274];

const CARRIER: u16 = 0; // only labels internal primitives

fn bits_of(mut b: BitBuffer) -> Vec<u8> {
    b.seek(0);
    let mut v = vec![0u8; b.get_len()];
    b.to_bitarr(&mut v);
    v
}
fn pdu_bits(f: impl FnOnce(&mut BitBuffer)) -> Vec<u8> {
    let mut b = BitBuffer::new_autoexpand(300);
    f(&mut b);
    let n = b.get_pos();
    let mut v = bits_of(b);
    v.truncate(n);
    v
}
/// Append fill bits (1 then 0s) up to `len`.
fn fill(mut v: Vec<u8>, len: usize) -> Vec<u8> {
    assert!(v.len() <= len);
    if v.len() < len {
        v.push(1);
        v.resize(len, 0);
    }
    v
}
fn enc_cp(bits: &[u8], ch: LogicalChannel, sc: u32) -> Vec<u8> {
    bits_of(ec::encode_cp(TmvUnitdataReq {
        mac_block: BitBuffer::from_bitarr(bits),
        logical_channel: ch,
        scrambling_code: sc,
    }))
}
fn enc_tch(s: &Speech, blk: u8, sc: u32) -> Vec<u8> {
    let r = TmvUnitdataReq {
        mac_block: BitBuffer::from_bitarr(s),
        logical_channel: LogicalChannel::TchS,
        scrambling_code: sc,
    };
    bits_of(ec::encode_tp(r, blk))
}
fn dec_cp(bits: &[u8], ch: LogicalChannel, sync: bool, sc: Option<u32>) -> Option<Vec<u8>> {
    let ind = TpUnitdataInd {
        carrier_num: CARRIER,
        train_type: TrainingSequence::NotFound,
        burst_type: BurstType::NDB,
        block_type: if sync { PhyBlockType::SB1 } else { PhyBlockType::NDB },
        block_num: PhyBlockNum::Both,
        block: BitBuffer::from_bitarr(bits),
        rssi_dbfs: 0.0,
    };
    match ec::decode_cp(ch, ind, sc) {
        (Some(b), true) => Some(bits_of(b)),
        _ => None,
    }
}

#[derive(PartialEq, Clone, Debug)]
enum Acc {
    Idle,
    WaitAck { deadline: i32, rest: Option<Vec<u8>> },
    WaitGrant { deadline: i32, rest: Vec<u8> },
}

/// How far a one-to-one call has come.
#[derive(PartialEq, Eq, Clone, Copy, Debug)]
pub enum CallState {
    /// Dialled; the other party's telephone does not ring yet.
    Calling,
    /// The other party's telephone rings.
    RingingThere,
    /// This mobile rings: [`Ms::answer`] or [`Ms::hangup`].
    RingingHere,
    /// Answered; the network connects the call.
    Answered,
    Connected,
}

/// How long to wait for the answer to the registration before sending it again, in slots: 10 s. (T351 of EN 300 392-2
/// is 30 s; half a message lost on the air would keep the user waiting that long.)
const ATTACH_RETRY_SLOTS: i32 = 10_000 * 72 / 1020;

/// A one-to-one call (EN 300 392-2 clause 14.5.1).
#[derive(PartialEq, Eq, Clone, Copy, Debug)]
pub struct Individual {
    /// The other party; 0 when the network does not tell who calls.
    pub peer: u32,
    pub duplex: bool,
    hook: bool,
    pub state: CallState,
}

/// State of one mobile.
pub struct Ms {
    name: String,
    pub issi: u32,
    gssi: u32,
    rng: StdRng,
    pub clock: Option<TdmaTime>,
    sc: Option<u32>,
    pub chan: Option<u8>, // assigned traffic timeslot
    pub registered: bool,
    attach_due: Option<i32>,
    pub call_id: Option<u16>,
    /// The one-to-one call, if the call is one.
    pub individual: Option<Individual>,
    /// Why the last call ended.
    pub release_cause: Option<DisconnectCause>,
    pub floor: bool,
    ptt: bool,
    release_after_speech: bool,
    ceased: bool,           // U-TX CEASED sent, the floor not yet taken back
    txq: VecDeque<Vec<u8>>, // LLC PDUs awaiting uplink
    acc: Acc,
    plan: BTreeMap<i32, UlBurst>,
    ns: u8,
    frag: Option<(u32, Option<ChanAllocElement>, Vec<u8>)>,
    pub speech_out: VecDeque<Speech>,
    pub heard: Vec<Speech>,
    pub bad_frames: usize,
    pub ra_retries: usize,
    pub resyncs: usize,
    pub log: Vec<String>,
}

impl Ms {
    pub fn new(name: &str, issi: u32, gssi: u32) -> Self {
        Ms {
            name: name.to_string(),
            issi,
            gssi,
            rng: StdRng::seed_from_u64(issi as u64),
            clock: None,
            sc: None,
            chan: None,
            registered: false,
            attach_due: None,
            call_id: None,
            individual: None,
            release_cause: None,
            floor: false,
            ptt: false,
            release_after_speech: false,
            ceased: false,
            txq: VecDeque::new(),
            acc: Acc::Idle,
            plan: BTreeMap::new(),
            ns: 0,
            frag: None,
            speech_out: VecDeque::new(),
            heard: vec![],
            bad_frames: 0,
            ra_retries: 0,
            resyncs: 0,
            log: vec![],
        }
    }
    fn note(&mut self, s: impl std::fmt::Display) {
        let t = self.clock.map(|t| t.to_string()).unwrap_or_default();
        println!("[MS {} {:>10}] {}", self.name, t, s);
        self.log.push(s.to_string());
    }

    // ── layer 3 uplink ──
    fn send_l3(&mut self, pd: u64, f: impl FnOnce(&mut BitBuffer)) {
        let ns = self.ns;
        self.ns ^= 1;
        self.txq.push_back(pdu_bits(|b| {
            b.write_bits(0b0001, 4); // BL-DATA, no FCS
            b.write_bits(ns as u64, 1);
            b.write_bits(pd, 3);
            f(b);
        }));
    }
    fn attach(&mut self) {
        let d = ULocationUpdateDemand {
            location_update_type: LocationUpdateType::ItsiAttach,
            request_to_append_la: false,
            cipher_control: false,
            ciphering_parameters: None,
            class_of_ms: None,
            energy_saving_mode: None,
            la_information: None,
            ssi: None,
            address_extension: None,
            group_identity_location_demand: Some(GroupIdentityLocationDemand {
                group_identity_attach_detach_mode: 1,
                group_identity_uplink: Some(vec![GroupIdentityUplink {
                    class_of_usage: Some(4),
                    group_identity_detachment_uplink: None,
                    gssi: Some(self.gssi),
                    address_extension: None,
                    vgssi: None,
                }]),
            }),
            group_report_response: None,
            authentication_uplink: None,
            extended_capabilities: None,
            proprietary: None,
        };
        self.send_l3(1, |b| d.to_bitbuf(b).unwrap());
        self.note(format!("-> U-LOCATION UPDATE DEMAND (ITSI attach + group {})", self.gssi));
    }
    /// The call is one-to-one with both parties talking at once.
    fn duplex_up(&self) -> bool {
        self.individual.is_some_and(|c| c.duplex && c.state == CallState::Connected)
    }
    /// Press PTT: start a group call, or ask for the floor in the current call.
    pub fn ptt_press(&mut self) {
        self.release_after_speech = false;
        self.ptt = true;
        // The floor comes with a one-to-one call's connection; a duplex call has none.
        if (self.floor && !self.ceased) || self.individual.is_some_and(|c| c.duplex || c.state != CallState::Connected) {
            return;
        }
        if self.call_id.is_some() {
            self.ptt_demand()
        } else {
            self.ptt_new_call()
        }
    }
    /// Release PTT: give up the floor once queued speech has been sent.
    pub fn ptt_release(&mut self) {
        self.ptt = false;
        self.release_after_speech = true;
    }
    /// Burst to send in the uplink slot with the same number as the last downlink slot.
    pub fn take_uplink(&mut self) -> Option<(TdmaTime, UlBurst)> {
        let now = self.clock?;
        self.plan.remove(&now.to_int()).map(|b| (now, b))
    }
    /// Account for a downlink slot that never arrived.
    pub fn missed_slot(&mut self) {
        self.clock = self.clock.map(|c| c.add_timeslots(1));
        self.frag = None;
    }

    /// Press PTT with no call up: start a group call.
    fn ptt_new_call(&mut self) {
        self.setup(self.gssi, CommunicationType::P2Mp, false, false);
        self.note(format!("-> U-SETUP (PTT, group {})", self.gssi));
    }
    /// Call one other subscriber; the call is simplex (PTT) or duplex. Nothing happens during another call.
    pub fn dial(&mut self, issi: u32, duplex: bool) {
        if self.call_id.is_some() || self.individual.is_some() || self.chan.is_some() {
            self.note("cannot dial during a call");
            return;
        }
        self.release_cause = None;
        self.individual = Some(Individual {
            peer: issi,
            duplex,
            hook: true,
            state: CallState::Calling,
        });
        self.setup(issi, CommunicationType::P2p, true, duplex);
        self.note(format!(
            "-> U-SETUP (call to {issi}, {})",
            if duplex { "duplex" } else { "simplex" }
        ));
    }
    /// Answer the call this mobile rings for.
    pub fn answer(&mut self) {
        let (Some(call_identifier), Some(call)) = (self.call_id, &mut self.individual) else {
            return;
        };
        if call.state != CallState::RingingHere {
            return;
        }
        call.state = CallState::Answered;
        let u = UConnect {
            call_identifier,
            hook_method_selection: call.hook,
            simplex_duplex_selection: call.duplex,
            basic_service_information: None,
            facility: None,
            proprietary: None,
        };
        self.send_l3(2, |b| u.to_bitbuf(b).unwrap());
        self.note("-> U-CONNECT (answered)");
    }
    fn setup(&mut self, called: u32, communication_type: CommunicationType, hook: bool, duplex: bool) {
        let u = USetup {
            area_selection: 0,
            hook_method_selection: hook,
            simplex_duplex_selection: duplex,
            basic_service_information: BasicServiceInformation {
                circuit_mode_type: CircuitModeType::TchS,
                encryption_flag: false,
                communication_type,
                slots_per_frame: None,
                speech_service: Some(0),
            },
            request_to_transmit_send_data: true,
            call_priority: 0,
            clir_control: 0,
            called_party_type_identifier: PartyTypeIdentifier::Ssi,
            called_party_ssi: Some(called as u64),
            called_party_short_number_address: None,
            called_party_extension: None,
            external_subscriber_number: None,
            facility: None,
            dm_ms_address: None,
            proprietary: None,
        };
        self.send_l3(2, |b| u.to_bitbuf(b).unwrap());
    }
    /// Press PTT inside an existing call.
    fn ptt_demand(&mut self) {
        let u = UTxDemand {
            call_identifier: self.call_id.expect("in call"),
            tx_demand_priority: 0,
            encryption_control: false,
            reserved: false,
            facility: None,
            dm_ms_address: None,
            proprietary: None,
        };
        self.send_l3(2, |b| u.to_bitbuf(b).unwrap());
        self.note("-> U-TX DEMAND (PTT)");
    }
    /// Hang up, or refuse the call this mobile rings for. Nothing happens before the network has named the call.
    pub fn hangup(&mut self) {
        let Some(call_identifier) = self.call_id else { return };
        let u = UDisconnect {
            call_identifier,
            disconnect_cause: if self.individual.is_some_and(|c| c.state == CallState::RingingHere) {
                DisconnectCause::CallRejectedByTheCalledParty
            } else {
                DisconnectCause::UserRequestedDisconnection
            },
            facility: None,
            proprietary: None,
        };
        self.send_l3(2, |b| u.to_bitbuf(b).unwrap());
        self.note("-> U-DISCONNECT");
    }

    // ── downlink ──
    /// Process the next downlink slot.
    pub fn on_downlink(&mut self, b: &[u8]) {
        if let Some(c) = self.clock {
            self.clock = Some(c.add_timeslots(1));
        }
        let is_sync = b[SEQ_SYNC_OFFSET..SEQ_SYNC_OFFSET + 38] == SEQ_SYNC_AS_ARR;
        if is_sync && let Some(t1) = dec_cp(&b[SB_BLK1_OFFSET..SB_BLK1_OFFSET + 120], LogicalChannel::Bsch, true, None) {
            let mut bb = BitBuffer::from_bitarr(&t1);
            let (Ok(s), Ok(m)) = (MacSync::from_bitbuf(&mut bb), DMleSync::from_bitbuf(&mut bb)) else {
                return;
            };
            match self.clock {
                None => {
                    self.clock = Some(s.time);
                    self.sc = Some(scrambler::tetra_scramb_get_init(m.mcc, m.mnc, s.colour_code));
                    self.note(format!("camped on cell mcc={} mnc={} cc={}", m.mcc, m.mnc, s.colour_code));
                }
                Some(c) if (c.t, c.f, c.m) != (s.time.t, s.time.f, s.time.m) => {
                    self.resyncs += 1;
                    self.clock = Some(TdmaTime { h: c.h, ..s.time });
                    self.plan.clear();
                    self.acc = Acc::Idle;
                    self.note("clock drifted from BSCH, resynchronised");
                }
                Some(_) => {}
            }
        }
        let (Some(now), Some(sc)) = (self.clock, self.sc) else { return };

        // AACH: what is this DL slot, and who may use the UL slot with the same number?
        let bbk: Vec<u8> = if is_sync {
            b[SB_BBK_OFFSET..SB_BBK_OFFSET + 30].to_vec()
        } else {
            [&b[NDB_BBK1_OFFSET..NDB_BBK1_OFFSET + 14], &b[NDB_BBK2_OFFSET..NDB_BBK2_OFFSET + 16]].concat()
        };
        let mut a = ec::decode_aach(BitBuffer::from_bitarr(&bbk), sc);
        a.seek(0);
        let aach = if now.f == 18 {
            None
        } else {
            AccessAssign::from_bitbuf(&mut a).ok()
        };

        if now.t == self.chan.unwrap_or(1) {
            let traffic = matches!(aach.as_ref().map(|a| a.dl_usage), Some(DlUse::Traffic(_)));
            let (b1, b2) = (
                &b[NDB_BLK1_OFFSET..NDB_BLK1_OFFSET + 216],
                &b[NDB_BLK2_OFFSET..NDB_BLK2_OFFSET + 216],
            );
            let train = &b[SEQ_NORM_DL_OFFSET..SEQ_NORM_DL_OFFSET + 22];
            if self.chan.is_some() && matches!(aach.as_ref().map(|a| a.dl_usage), Some(DlUse::Unallocated)) {
                // Assigned channel is gone: call over, back to the control channel.
                self.note("channel deallocated, back to MCCH");
                self.call_over();
                return;
            }
            if is_sync {
                self.rx_sig(
                    dec_cp(&b[SB_BLK2_OFFSET..SB_BLK2_OFFSET + 216], LogicalChannel::SchHd, false, Some(sc)),
                    now,
                );
            } else if train == SEQ_NORM1_AS_ARR {
                let both = [b1, b2].concat();
                if traffic {
                    if !self.floor || self.duplex_up() {
                        let (s, ok) = ec::decode_tp(LogicalChannel::TchS, BitBuffer::from_bitarr(&both), sc);
                        let s: Speech = bits_of(s.unwrap()).try_into().unwrap();
                        if !ok {
                            self.bad_frames += 1;
                        } else if s.contains(&1) {
                            self.heard.push(s); // non-silence speech frame
                        }
                    }
                } else {
                    self.rx_sig(dec_cp(&both, LogicalChannel::SchF, false, Some(sc)), now);
                }
            } else if train == SEQ_NORM2_AS_ARR {
                let ch = if traffic { LogicalChannel::Stch } else { LogicalChannel::SchHd };
                self.rx_sig(dec_cp(b1, ch, false, Some(sc)), now);
                if !traffic {
                    self.rx_sig(dec_cp(b2, ch, false, Some(sc)), now);
                }
            }
        }
        // Channel may have changed while processing; only act on the slot we are tuned to.
        if now.t == self.chan.unwrap_or(1)
            && let Some(a) = aach
        {
            self.plan_ul(now, a.ul_usage, sc);
        }
    }

    /// Walk all MAC PDUs in one signalling block.
    fn rx_sig(&mut self, block: Option<Vec<u8>>, now: TdmaTime) {
        let Some(block) = block else { return };
        let mut rest = &block[..];
        while rest.len() >= 16 {
            let mut bb = BitBuffer::from_bitarr(rest);
            let strip = |mut v: Vec<u8>, fb: bool| {
                if fb {
                    while v.pop() == Some(0) {}
                }
                v
            };
            match (rest[0], rest[1], rest[2]) {
                (0, 0, _) => {
                    let Ok(r) = MacResource::from_bitbuf(&mut bb) else { return };
                    let Some(addr) = r.addr else { return }; // null PDU: end of block
                    let hdr = bb.get_pos();
                    let frag = r.length_ind == 63;
                    // 62 = second half slot also stolen (not modelled): take what is in this block
                    let end = if frag {
                        rest.len()
                    } else {
                        (r.length_ind as usize * 8).min(rest.len())
                    };
                    if end < hdr {
                        return; // malformed length
                    }
                    let sdu = strip(rest[hdr..end].to_vec(), r.fill_bits);
                    if addr.ssi == self.issi {
                        if r.random_access_flag {
                            self.on_ra_ack(now);
                        }
                        if let Some(g) = &r.slot_granting_element {
                            self.on_grant(now, g.capacity_allocation, g.granting_delay.into_raw() as i32);
                        }
                    }
                    if addr.ssi == self.issi || addr.ssi == self.gssi {
                        if frag {
                            self.frag = Some((addr.ssi, r.chan_alloc_element, sdu));
                        } else {
                            self.rx_llc(addr.ssi, sdu, r.chan_alloc_element);
                        }
                    }
                    rest = &rest[end..];
                }
                (0, 1, 0) => {
                    let s = strip(rest[4..].to_vec(), rest[3] == 1);
                    if let Some(f) = &mut self.frag {
                        f.2.extend(s);
                    }
                    return;
                }
                (0, 1, 1) => {
                    let Ok(e) = MacEndDl::from_bitbuf(&mut bb) else { return };
                    let end = (e.length_ind as usize * 8).min(rest.len());
                    if end < bb.get_pos() {
                        return;
                    }
                    let s = strip(rest[bb.get_pos()..end].to_vec(), e.fill_bits);
                    if let Some((ssi, ca, mut v)) = self.frag.take() {
                        v.extend(s);
                        self.rx_llc(ssi, v, e.chan_alloc_element.or(ca));
                    }
                    rest = &rest[end..];
                }
                _ => return, // broadcast (SYSINFO etc.)
            }
        }
    }

    fn rx_llc(&mut self, ssi: u32, mut v: Vec<u8>, ca: Option<ChanAllocElement>) {
        if v.len() >= 4 && v[0] == 0 {
            if v[1] == 1 && v.len() >= 36 {
                v.truncate(v.len() - 32); // FCS
            }
            let bit = |i: usize| v.get(i).copied();
            let (hdr, ns) = match (v[2], v[3]) {
                (0, 0) => (6, bit(5)), // BL-ADATA nr,ns
                (0, 1) => (5, bit(4)), // BL-DATA
                (1, 0) => (4, None),   // BL-UDATA
                _ => (5, None),        // BL-ACK
            };
            if let (Some(ns), true) = (ns, ssi == self.issi) {
                self.txq.push_front(vec![0, 0, 1, 1, ns]); // BL-ACK
            }
            if v.len() >= hdr + 3 {
                let pd = v[hdr] << 2 | v[hdr + 1] << 1 | v[hdr + 2];
                if self.announces_own_call(ssi, pd, &v[hdr + 3..]) {
                    return;
                }
                self.rx_l3(ssi, pd, &v[hdr + 3..]);
            }
        }
        if let Some(ca) = ca {
            let ts = ca.ts_assigned.iter().position(|&x| x).map(|i| i as u8 + 1);
            if ts != self.chan {
                self.chan = ts.filter(|&t| t != 1);
                self.note(format!("tuned to timeslot {}", ts.unwrap_or(1)));
            }
        }
    }

    /// The group's D-SETUP of the call this mobile is setting up. The base station may send it before the caller's
    /// D-CONNECT, which follows on the control channel: going to the assigned channel now would miss it, and the floor.
    fn announces_own_call(&self, ssi: u32, pd: u8, sdu: &[u8]) -> bool {
        let mut bb = BitBuffer::from_bitarr(sdu);
        pd == 2
            && ssi == self.gssi
            && self.call_id.is_none()
            && matches!(bb.peek_bits(5).map(CmcePduTypeDl::try_from), Some(Ok(CmcePduTypeDl::DSetup)))
            && DSetup::from_bitbuf(&mut bb).is_ok_and(|p| p.calling_party_address_ssi == Some(self.issi))
    }
    fn call_over(&mut self) {
        (self.chan, self.call_id, self.individual) = (None, None, None);
        (self.floor, self.ceased, self.acc) = (false, false, Acc::Idle);
        self.txq.clear();
    }
    /// The network connected a one-to-one call, perhaps told twice (on the control and the traffic channel).
    fn connected(&mut self, granted: bool) {
        let Some(call) = &mut self.individual else { return };
        if call.state == CallState::Connected {
            return;
        }
        call.state = CallState::Connected;
        self.floor = granted && !call.duplex;
        // The floor comes unasked for: without PTT pressed it is given back at once.
        self.release_after_speech = !self.ptt;
    }
    /// A call to this mobile: ring, or take it at once if the caller did not choose on/off hook signalling.
    fn called(&mut self, p: &DSetup) {
        let duplex = p.simplex_duplex_selection;
        self.release_cause = None;
        self.call_id = Some(p.call_identifier);
        self.individual = Some(Individual {
            peer: p.calling_party_address_ssi.unwrap_or(0),
            duplex,
            hook: p.hook_method_selection,
            state: CallState::RingingHere,
        });
        if !p.hook_method_selection {
            self.answer();
            return;
        }
        let u = UAlert {
            call_identifier: p.call_identifier,
            reserved: true,
            simplex_duplex_selection: duplex,
            basic_service_information: None,
            facility: None,
            proprietary: None,
        };
        self.send_l3(2, |b| u.to_bitbuf(b).unwrap());
        self.note("-> U-ALERT (ringing)");
    }

    fn rx_l3(&mut self, ssi: u32, pd: u8, sdu: &[u8]) {
        let mut bb = BitBuffer::from_bitarr(sdu);
        if pd == 1 {
            let Some(Ok(t)) = bb.peek_bits(4).map(MmPduTypeDl::try_from) else {
                return;
            };
            self.note(format!("<- MM {:?}", t));
            if t == MmPduTypeDl::DLocationUpdateAccept {
                self.registered = true;
            }
        } else if pd == 2 {
            let Some(Ok(t)) = bb.peek_bits(5).map(CmcePduTypeDl::try_from) else {
                return;
            };
            match t {
                CmcePduTypeDl::DSetup => {
                    let Ok(p) = DSetup::from_bitbuf(&mut bb) else { return };
                    if self.call_id != Some(p.call_identifier) {
                        self.note(format!(
                            "<- D-SETUP call {} from {:?}",
                            p.call_identifier, p.calling_party_address_ssi
                        ));
                    } else if self.individual.is_some() {
                        return; // told again
                    }
                    if ssi == self.issi {
                        if self.call_id.is_none() && self.individual.is_none() {
                            self.called(&p);
                        }
                    } else if self.individual.is_none() {
                        self.call_id = Some(p.call_identifier);
                    }
                }
                CmcePduTypeDl::DCallProceeding => {
                    let Ok(p) = DCallProceeding::from_bitbuf(&mut bb) else { return };
                    self.note(format!("<- D-CALL PROCEEDING call {}", p.call_identifier));
                    if self.individual.is_some() {
                        self.call_id = Some(p.call_identifier);
                    }
                }
                CmcePduTypeDl::DAlert => {
                    self.note("<- D-ALERT (ringing there)");
                    if let Some(c) = &mut self.individual
                        && c.state == CallState::Calling
                    {
                        c.state = CallState::RingingThere;
                    }
                }
                CmcePduTypeDl::DConnect => {
                    let Ok(p) = DConnect::from_bitbuf(&mut bb) else { return };
                    self.note(format!("<- D-CONNECT call {} grant {:?}", p.call_identifier, p.transmission_grant));
                    self.call_id = Some(p.call_identifier);
                    let granted = p.transmission_grant == TransmissionGrant::Granted;
                    if self.individual.is_some() {
                        self.connected(granted);
                    } else {
                        (self.floor, self.ceased) = (granted, false);
                    }
                }
                CmcePduTypeDl::DConnectAcknowledge => {
                    let Ok(p) = DConnectAcknowledge::from_bitbuf(&mut bb) else { return };
                    self.note(format!(
                        "<- D-CONNECT ACKNOWLEDGE call {} grant {}",
                        p.call_identifier, p.transmission_grant
                    ));
                    self.connected(p.transmission_grant == TransmissionGrant::Granted.into_raw() as u8);
                }
                CmcePduTypeDl::DTxGranted => {
                    let Ok(p) = DTxGranted::from_bitbuf(&mut bb) else { return };
                    self.note(format!(
                        "<- D-TX GRANTED grant={} speaker={:?}",
                        p.transmission_grant, p.transmitting_party_address_ssi
                    ));
                    if p.transmission_grant == 0 {
                        self.txq.retain(|l| l.len() <= 5); // demand answered; keep LLC acks only
                        self.acc = Acc::Idle;
                    }
                    self.ceased = false;
                    self.floor = p.transmission_grant == 0 || (self.floor && p.transmitting_party_address_ssi == Some(self.issi as u64));
                }
                CmcePduTypeDl::DTxCeased => {
                    self.note("<- D-TX CEASED");
                    (self.floor, self.ceased) = (false, false);
                }
                CmcePduTypeDl::DRelease => {
                    let cause = DRelease::from_bitbuf(&mut bb).ok().map(|p| p.disconnect_cause);
                    self.note(format!("<- D-RELEASE {cause:?}"));
                    self.release_cause = cause;
                    self.call_over();
                }
                o => self.note(format!("<- CMCE {:?}", o)),
            }
        }
    }

    // ── uplink MAC ──
    fn on_ra_ack(&mut self, now: TdmaTime) {
        if let Acc::WaitAck { rest, .. } = std::mem::replace(&mut self.acc, Acc::Idle) {
            if let Some(rest) = rest {
                self.acc = Acc::WaitGrant {
                    deadline: now.to_int() + 4 * 10,
                    rest,
                };
            } else {
                self.txq.pop_front();
            }
        }
    }
    fn on_grant(&mut self, now: TdmaTime, cap: Cap, delay: i32) {
        if let Acc::WaitGrant { rest, .. } = self.acc.clone() {
            let sub = match cap {
                Cap::FirstSubslotGranted => 1,
                Cap::SecondSubslotGranted => 2,
                _ => return, // we only ever ask for a subslot
            };
            // "Next opportunity" skips frame 18, as the BS scheduler does.
            let (mut t, mut left) = (now, delay);
            while t.f == 18 || left > 0 {
                if t.f != 18 {
                    left -= 1;
                }
                t = t.add_timeslots(4);
            }
            let hdr = MacEndHu {
                fill_bits: 7 + rest.len() < 92,
                length_ind: Some(12),
                reservation_req: None,
            };
            let v = fill([pdu_bits(|b| hdr.to_bitbuf(b)), rest].concat(), 92);
            self.plan.insert(t.to_int(), UlBurst::Half(sub, self.cub(&v)));
            self.acc = Acc::Idle;
            self.txq.pop_front();
        }
    }
    fn cub(&self, type1: &[u8]) -> Vec<u8> {
        let c = enc_cp(type1, LogicalChannel::SchHu, self.sc.unwrap());
        [&[1, 1, 0, 0], &c[..84], &SEQ_EXT_AS_ARR, &c[84..], &[1, 1, 0, 0]].concat()
    }
    fn plan_ul(&mut self, now: TdmaTime, ul: UlUse, sc: u32) {
        let t = now.to_int();
        // Attach once camped, and again if the network has not answered
        if self.attach_due.is_none_or(|due| t > due) && !self.registered {
            self.attach_due = Some(t + ATTACH_RETRY_SLOTS);
            self.attach();
        }
        let duplex = self.duplex_up();
        if (self.floor || duplex) && matches!(ul, UlUse::Traffic(_)) && self.chan.is_some() {
            if self.floor && !self.ceased && self.speech_out.is_empty() && self.release_after_speech {
                self.release_after_speech = false;
                self.ceased = true;
                let u = UTxCeased {
                    call_identifier: self.call_id.unwrap(),
                    facility: None,
                    dm_ms_address: None,
                    proprietary: None,
                };
                self.send_l3(2, |b| u.to_bitbuf(b).unwrap());
                self.note("-> U-TX CEASED (PTT released)");
            }
            self.acc = Acc::Idle;
            let nub = |train: &[u8; 22], b: &[u8]| [&[1u8, 1, 0, 0][..], &b[..216], &train[..], &b[216..], &[1, 1, 0, 0]].concat();
            if let Some(llc) = self.txq.pop_front() {
                // Steal first half slot (STCH) for signalling
                let h = MacData {
                    fill_bits: true,
                    encrypted: false,
                    addr: Some(TetraAddress::new(self.issi, SsiType::Issi)),
                    event_label: None,
                    length_ind: Some(16),
                    frag_flag: None,
                    reservation_req: None,
                };
                let blk = fill([pdu_bits(|b| h.to_bitbuf(b)), llc].concat(), 124);
                let c = [enc_cp(&blk, LogicalChannel::Stch, sc), enc_tch(&[0; 274], 2, sc)].concat();
                self.plan
                    .insert(t, UlBurst::Full(TrainingSequence::NormalTrainSeq2, nub(&SEQ_NORM2_AS_ARR, &c)));
            } else if !self.ceased
                && let Some(s) = self.speech_out.pop_front().or(duplex.then_some([0; 274]))
            {
                self.plan.insert(
                    t,
                    UlBurst::Full(TrainingSequence::NormalTrainSeq1, nub(&SEQ_NORM1_AS_ARR, &enc_tch(&s, 1, sc))),
                );
            }
            return;
        }
        // Random access (slotted ALOHA) where the AACH permits it
        match &self.acc {
            Acc::WaitAck { deadline, .. } | Acc::WaitGrant { deadline, .. } if t > *deadline => {
                self.ra_retries += 1;
                self.acc = Acc::Idle;
            }
            _ => {}
        }
        let allowed = match self.chan {
            None => matches!(ul, UlUse::CommonOnly | UlUse::CommonAndAssigned),
            Some(_) => matches!(ul, UlUse::AssignedOnly | UlUse::CommonAndAssigned),
        };
        if self.acc != Acc::Idle || !allowed || self.plan.contains_key(&t) {
            return;
        }
        let Some(llc) = self.txq.front().cloned() else { return };
        let frag = 36 + llc.len() > 92;
        let h = MacAccess {
            fill_bits: !frag && 36 + llc.len() < 92,
            encrypted: false,
            addr: Some(TetraAddress::new(self.issi, SsiType::Issi)),
            event_label: None,
            length_ind: (!frag).then_some(12),
            frag_flag: frag.then_some(true),
            reservation_req: frag.then_some(ReservationRequirement::Req1Subslot),
        };
        let n = llc.len().min(56);
        let v = fill([pdu_bits(|b| h.to_bitbuf(b)), llc[..n].to_vec()].concat(), 92);
        let sub = self.rng.random_range(1..=2);
        self.plan.insert(t, UlBurst::Half(sub, self.cub(&v)));
        let deadline = t + 4 * self.rng.random_range(4..12);
        self.acc = Acc::WaitAck {
            deadline,
            rest: frag.then(|| llc[n..].to_vec()),
        };
    }
}
