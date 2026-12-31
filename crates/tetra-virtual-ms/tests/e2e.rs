//! End-to-end: two virtual mobiles against the full, unmodified BS stack
//! (PHY slotter -> LMAC -> UMAC -> LLC -> MLE -> MM/CMCE) over an in-memory air interface.
#[path = "../../tetra-entities/tests/common/mod.rs"]
mod common;

use std::sync::{Arc, Mutex};
use std::time::Duration;

use common::ComponentTest;
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use tetra_config::bluestation::{CfgBrew, StackMode};
use tetra_core::tetra_entities::TetraEntity;
use tetra_core::{Sap, TdmaTime};
use tetra_entities::phy::components::virtual_dev::UlSlot;
use tetra_entities::phy::phy_bs::PhyBs;
use tetra_pdus::cmce::enums::disconnect_cause::DisconnectCause;
use tetra_pdus::phy::traits::rxtx_dev::{RxSlotBits, RxTxDev, RxTxDevError, TxSlotBits};
use tetra_saps::control::call_control::{CallControl, NetworkCircuitCall};
use tetra_saps::sapmsg::{SapMsg, SapMsgInner};
use tetra_saps::tmd::TmdCircuitDataReq;
use tetra_virtual_ms::{CallState, Ms, Speech};

const GSSI: u32 = 91;
const ISSI_A: u32 = 1000001;
const ISSI_B: u32 = 1000002;

/// The BS sends downlink slot D+1 and receives uplink slot D-2 in the same tick.
const UL_LAG: usize = 3;

struct Air {
    ms: Vec<Arc<Mutex<Ms>>>,
    ber: f64,
    rng: StdRng,
    in_flight: std::collections::VecDeque<UlSlot>,
    rx: UlSlot,
    collisions: Arc<Mutex<usize>>,
    lose: Arc<Mutex<Option<usize>>>,
}
impl RxTxDev for Air {
    fn rxtx_timeslot(&mut self, tx: &[TxSlotBits]) -> Result<Vec<Option<RxSlotBits<'_>>>, RxTxDevError> {
        let slot = &tx[0];
        let mut sent = vec![];
        for ms in &self.ms {
            let mut bits = slot.slot.unwrap().to_vec();
            bits.iter_mut().for_each(|b| *b ^= self.rng.random_bool(self.ber) as u8);
            let mut ms = ms.lock().unwrap();
            ms.on_downlink(&bits);
            let Some((_, burst)) = ms.take_uplink() else { continue };
            let mut lose = self.lose.lock().unwrap();
            let lost = ms.issi == ISSI_A && *lose == Some(0);
            if ms.issi == ISSI_A {
                *lose = lose.and_then(|n| n.checked_sub(1));
            }
            if !lost {
                sent.push(burst);
            }
        }
        let (mut ul, collided) = UlSlot::combine(sent);
        *self.collisions.lock().unwrap() += collided as usize;
        ul.for_each_bit(|b| *b ^= self.rng.random_bool(self.ber) as u8);
        self.in_flight.push_back(ul);
        self.rx = if self.in_flight.len() > UL_LAG {
            self.in_flight.pop_front().unwrap()
        } else {
            UlSlot::default()
        };
        Ok(vec![Some(
            self.rx.as_rx(slot.carrier_num, slot.time.add_timeslots(-(UL_LAG as i32))),
        )])
    }
}

// ───────────────────────────── scenarios ─────────────────────────────
struct World {
    t: ComponentTest,
    a: Arc<Mutex<Ms>>,
    b: Arc<Mutex<Ms>>,
    collisions: Arc<Mutex<usize>>,
    /// Lose A's uplink burst after this many more.
    lose: Arc<Mutex<Option<usize>>>,
}
fn world(ber: f64, brew: bool) -> World {
    let mut cfg = ComponentTest::get_default_test_config(StackMode::Bs);
    if brew {
        cfg.brew = Some(CfgBrew {
            host: "test.local".into(),
            port: 3000,
            tls: false,
            username: None,
            password: None,
            reconnect_delay: Duration::from_secs(1),
            jitter_initial_latency_frames: 0,
            feature_sds_enabled: true,
            whitelisted_ssis: None,
            feature_rssi_export: false,
            pbx_gateway_issis: None,
        });
    }
    let mut t = ComponentTest::from_config(cfg, Some(TdmaTime { h: 0, m: 1, f: 1, t: 1 }));
    let a = Arc::new(Mutex::new(Ms::new("A", ISSI_A, GSSI)));
    let b = Arc::new(Mutex::new(Ms::new("B", ISSI_B, GSSI)));
    let collisions = Arc::new(Mutex::new(0));
    let lose = Arc::new(Mutex::new(None));
    let air = Air {
        ms: vec![a.clone(), b.clone()],
        ber,
        rng: StdRng::seed_from_u64(7),
        in_flight: Default::default(),
        rx: UlSlot::default(),
        collisions: collisions.clone(),
        lose: lose.clone(),
    };
    t.register_entity(PhyBs::new(t.get_shared_config(), air));
    use TetraEntity::*;
    t.populate_entities(vec![Lmac, Umac, Llc, Mle, Mm, Sndcp, Cmce], if brew { vec![Brew] } else { vec![] });
    World { t, a, b, collisions, lose }
}
impl World {
    fn until(&mut self, what: &str, max: usize, f: impl Fn(&Ms, &Ms) -> bool) {
        for _ in 0..max {
            if f(&self.a.lock().unwrap(), &self.b.lock().unwrap()) {
                return;
            }
            self.t.run_stack(Some(1));
        }
        panic!(
            "timeout waiting for: {what}\nA: {:?}\nB: {:?}",
            self.a.lock().unwrap().log,
            self.b.lock().unwrap().log
        );
    }
}
fn speech(seed: u64, n: usize) -> Vec<Speech> {
    let mut r = StdRng::seed_from_u64(seed);
    (0..n).map(|_| std::array::from_fn(|_| r.random_range(0..=1u8))).collect()
}
/// Bit-exact, in-order delivery count.
fn delivered(sent: &[Speech], got: &[Speech]) -> usize {
    let mut it = got.iter();
    sent.iter()
        .filter(|s| it.clone().position(|g| g == *s).map(|i| it.nth(i)).is_some())
        .count()
}
const N: usize = 100; // 100 TCH/S blocks = ~6 s of speech

#[test]
fn two_mobiles_talk_to_each_other() {
    let mut w = world(0.0, false);
    w.until("both registered", 3000, |a, b| a.registered && b.registered);
    w.t.run_stack(Some(200));

    let (sa, sb) = (speech(1, N), speech(2, N));
    {
        let mut a = w.a.lock().unwrap();
        a.speech_out = sa.clone().into();
        a.ptt_press();
        a.ptt_release();
    }
    w.until("A finished talking", 2000, |a, _| {
        a.speech_out.is_empty() && !a.floor && a.call_id.is_some()
    });
    let at_b = delivered(&sa, &w.b.lock().unwrap().heard);

    {
        let mut b = w.b.lock().unwrap();
        b.speech_out = sb.clone().into();
        b.ptt_press();
        b.ptt_release();
    }
    w.until("B finished talking", 2000, |_, b| b.speech_out.is_empty() && !b.floor);
    let at_a = delivered(&sb, &w.a.lock().unwrap().heard);

    w.b.lock().unwrap().hangup(); // BS treats the last speaker as call owner
    w.until("call released", 1500, |a, b| a.call_id.is_none() && b.call_id.is_none());
    println!(
        "RESULT A->B {at_b}/{N} bit-exact, B->A {at_a}/{N} bit-exact, collisions {}, RA retries A={} B={}",
        w.collisions.lock().unwrap(),
        w.a.lock().unwrap().ra_retries,
        w.b.lock().unwrap().ra_retries
    );
    assert!(at_b >= N - 2 && at_a >= N - 2, "A->B {at_b} B->A {at_a}");
}

/// Base station side originates voice to both mobiles, then a mobile's voice reaches the BS network port.
/// Each of the first uplink bursts lost in turn. The first half of a registration is acknowledged and repeated by random
/// access; nothing acknowledges the second half, so the whole registration is sent again.
#[test]
fn lost_registration_is_repeated() {
    let mut sent_again = 0;
    for burst in 0..4 {
        let mut w = world(0.0, false);
        *w.lose.lock().unwrap() = Some(burst);
        w.until("both registered", 3000, |a, b| a.registered && b.registered);
        let a = w.a.lock().unwrap();
        sent_again += (a.log.iter().filter(|l| l.starts_with("-> U-LOCATION UPDATE")).count() > 1) as usize;
    }
    assert!(sent_again > 0, "no registration was lost");
}

/// The caller gets the floor whenever it presses PTT: the base station announces the call to the group before it
/// answers the caller when the two do not fit in one slot.
#[test]
fn caller_gets_the_floor_at_every_point_of_the_multiframe() {
    let mut w = world(0.0, false);
    w.until("both registered", 3000, |a, b| a.registered && b.registered);
    for slot in 0..72 {
        w.until("no call, the next slot", 1500, |a, b| {
            a.call_id.is_none() && b.call_id.is_none() && a.clock.is_some_and(|t| t.to_int() % 72 == slot)
        });
        w.a.lock().unwrap().ptt_press();
        w.until("A has the floor, B hears of the call", 400, |a, b| a.floor && b.call_id.is_some());
        w.a.lock().unwrap().ptt_release();
        w.until("A gave the floor back", 400, |a, _| !a.floor);
    }
}

#[test]
fn base_station_and_mobiles_talk() {
    network_then_reply(N);
}
/// Same, but the mobile answers for ~12 s (longer than the BS's 10 s network-media watchdog).
#[test]
fn long_reply_in_network_call() {
    network_then_reply(2 * N);
}
fn network_then_reply(reply: usize) {
    let mut w = world(0.0, true);
    w.until("both registered", 3000, |a, b| a.registered && b.registered);
    w.t.run_stack(Some(200));
    w.t.dump_sinks();
    let ctl = |c| SapMsg {
        sap: Sap::Control,
        src: TetraEntity::Brew,
        dest: TetraEntity::Cmce,
        msg: SapMsgInner::CmceCallControl(c),
    };
    let brew_uuid = uuid::Uuid::new_v4();
    w.t.submit_message(ctl(CallControl::NetworkCallStart {
        brew_uuid,
        source_issi: 2000001,
        dest_gssi: GSSI,
        priority: 0,
    }));
    w.until("both joined", 1000, |a, b| a.chan.is_some() && b.chan.is_some());
    let (carrier_num, ts) =
        w.t.dump_sinks()
            .iter()
            .find_map(|m| match &m.msg {
                SapMsgInner::CmceCallControl(CallControl::NetworkCallReady { carrier_num, ts, .. }) => Some((*carrier_num, *ts)),
                _ => None,
            })
            .expect("NetworkCallReady");

    let sn = speech(3, N);
    for s in &sn {
        let mut data = vec![0u8; 35];
        s.iter().enumerate().for_each(|(i, b)| data[i / 8] |= b << (7 - i % 8));
        w.t.submit_message(SapMsg {
            sap: Sap::TmdSap,
            src: TetraEntity::Brew,
            dest: TetraEntity::Umac,
            msg: SapMsgInner::TmdCircuitDataReq(TmdCircuitDataReq { carrier_num, ts, data }),
        });
        w.t.submit_message(ctl(CallControl::NetworkCallMediaActivity { brew_uuid }));
        w.t.run_stack(Some(4));
    }
    w.t.run_stack(Some(60));
    let (na, nb) = (
        delivered(&sn, &w.a.lock().unwrap().heard),
        delivered(&sn, &w.b.lock().unwrap().heard),
    );
    w.t.submit_message(ctl(CallControl::NetworkCallEnd { brew_uuid }));
    w.t.run_stack(Some(40));
    w.t.dump_sinks();

    let sa = speech(4, reply);
    {
        let mut a = w.a.lock().unwrap();
        a.speech_out = sa.clone().into();
        a.ptt_press();
        a.ptt_release();
    }
    w.until("A finished talking", 2000, |a, _| a.speech_out.is_empty() && !a.floor);
    let at_bs: Vec<Speech> =
        w.t.dump_sinks()
            .into_iter()
            .filter_map(|m| match m.msg {
                SapMsgInner::TmdCircuitDataInd(p) => p.data.try_into().ok(),
                _ => None,
            })
            .collect();
    let nbs = delivered(&sa, &at_bs);
    println!("RESULT BS->A {na}/{N}, BS->B {nb}/{N}, A->BS network port {nbs}/{reply} (all bit-exact)");
    assert!(na >= N - 6 && nb >= N - 6 && nbs >= reply - 2, "A->BS {nbs}/{reply}");
}

/// A mobile that vanishes while holding the floor in a network call must not keep the channel busy:
/// the network-media watchdog ignores local speakers, so UMAC's UL-inactivity timer has to act.
#[test]
fn vanished_speaker_in_network_call_loses_floor() {
    let mut w = world(0.0, true);
    w.until("both registered", 3000, |a, b| a.registered && b.registered);
    w.t.run_stack(Some(200));
    let brew_uuid = uuid::Uuid::new_v4();
    w.t.submit_message(SapMsg {
        sap: Sap::Control,
        src: TetraEntity::Brew,
        dest: TetraEntity::Cmce,
        msg: SapMsgInner::CmceCallControl(CallControl::NetworkCallStart {
            brew_uuid,
            source_issi: 2000001,
            dest_gssi: GSSI,
            priority: 0,
        }),
    });
    w.until("both joined", 1000, |a, b| a.chan.is_some() && b.chan.is_some());
    w.t.submit_message(SapMsg {
        sap: Sap::Control,
        src: TetraEntity::Brew,
        dest: TetraEntity::Cmce,
        msg: SapMsgInner::CmceCallControl(CallControl::NetworkCallEnd { brew_uuid }),
    });
    w.until("network speaker stopped", 300, |a, _| {
        a.log.iter().any(|l| l.contains("D-TX CEASED"))
    });
    {
        let mut a = w.a.lock().unwrap();
        a.speech_out = speech(5, 20).into();
        a.ptt_press(); // never released, and nothing more to send after 20 frames
    }
    w.until("A has the floor", 500, |a, _| a.floor);
    w.until("floor reclaimed", 20 * 5 + 5 * 72, |a, _| !a.floor);
}

// ───────────────────────────── one-to-one calls ─────────────────────────────
fn state(ms: &Ms) -> Option<CallState> {
    ms.individual.map(|c| c.state)
}
fn is(ms: &Ms, state: CallState) -> bool {
    ms.individual.is_some_and(|c| c.state == state)
}
fn ctl(c: CallControl) -> SapMsg {
    SapMsg {
        sap: Sap::Control,
        src: TetraEntity::Brew,
        dest: TetraEntity::Cmce,
        msg: SapMsgInner::CmceCallControl(c),
    }
}
fn registered(brew: bool) -> World {
    let mut w = world(0.0, brew);
    // The Brew entity, a sink here, would tell that it is connected.
    w.t.get_shared_config().state_write().network_connected = brew;
    w.until("both registered", 3000, |a, b| a.registered && b.registered);
    w.t.run_stack(Some(200));
    w.t.dump_sinks();
    w
}
impl World {
    /// Run until the base station tells its network side something `f` recognises.
    fn network_told<T>(&mut self, what: &str, f: impl Fn(&CallControl) -> Option<T>) -> T {
        for _ in 0..1000 {
            self.t.run_stack(Some(1));
            for m in self.t.dump_sinks() {
                if let SapMsgInner::CmceCallControl(c) = &m.msg
                    && let Some(found) = f(c)
                {
                    return found;
                }
            }
        }
        panic!("the network is not told: {what}\nA: {:?}", self.a.lock().unwrap().log);
    }
    /// The network's speech into a channel, at the speed of the air interface.
    fn network_speaks(&mut self, (carrier_num, ts): (u16, u8), speech: &[Speech]) {
        for s in speech {
            let mut data = vec![0u8; 35];
            s.iter().enumerate().for_each(|(i, b)| data[i / 8] |= b << (7 - i % 8));
            self.t.submit_message(SapMsg {
                sap: Sap::TmdSap,
                src: TetraEntity::Brew,
                dest: TetraEntity::Umac,
                msg: SapMsgInner::TmdCircuitDataReq(TmdCircuitDataReq { carrier_num, ts, data }),
            });
            self.t.run_stack(Some(4));
        }
        self.t.run_stack(Some(60));
    }
    fn at_network(&mut self) -> Vec<Speech> {
        self.t
            .dump_sinks()
            .into_iter()
            .filter_map(|m| match m.msg {
                SapMsgInner::TmdCircuitDataInd(p) => p.data.try_into().ok(),
                _ => None,
            })
            .collect()
    }
}
fn say(ms: &Mutex<Ms>, speech: &[Speech]) {
    let mut ms = ms.lock().unwrap();
    ms.speech_out = speech.to_vec().into();
    ms.ptt_press();
    ms.ptt_release();
}
fn network_call(source_issi: u32, destination: u32, duplex: bool) -> NetworkCircuitCall {
    NetworkCircuitCall {
        source_issi,
        destination,
        number: String::new(),
        priority: 0,
        service: 0,
        mode: 0,
        duplex: duplex as u8,
        method: 1,
        communication: 0,
        grant: 0,
        permission: 0,
        timeout: 0,
        ownership: 0,
        queued: 0,
    }
}
fn media_ready(c: &CallControl) -> Option<(u16, u8)> {
    match c {
        CallControl::NetworkCircuitMediaReady { carrier_num, ts, .. } => Some((*carrier_num, *ts)),
        _ => None,
    }
}

#[test]
fn mobile_calls_mobile() {
    let mut w = registered(false);
    w.a.lock().unwrap().dial(ISSI_B, false);
    w.until("B rings", 1000, |a, b| {
        is(a, CallState::RingingThere) && is(b, CallState::RingingHere)
    });
    assert_eq!(w.b.lock().unwrap().individual.unwrap().peer, ISSI_A);
    w.b.lock().unwrap().answer();
    w.until("connected", 1000, |a, b| is(a, CallState::Connected) && is(b, CallState::Connected));
    w.until("nobody has the floor", 500, |a, b| !a.floor && !b.floor);
    let (sa, sb) = (speech(11, 50), speech(12, 50));
    say(&w.a, &sa);
    w.until("A finished talking", 1500, |a, _| a.speech_out.is_empty() && !a.floor);
    w.t.run_stack(Some(60));
    say(&w.b, &sb);
    w.until("B finished talking", 1500, |_, b| b.speech_out.is_empty() && !b.floor);
    w.t.run_stack(Some(60));
    let at_b = delivered(&sa, &w.b.lock().unwrap().heard);
    let at_a = delivered(&sb, &w.a.lock().unwrap().heard);
    w.b.lock().unwrap().hangup();
    w.until("call released", 1500, |a, b| state(a).is_none() && state(b).is_none());
    println!("RESULT A->B {at_b}/50, B->A {at_a}/50");
    assert!(at_b >= 48 && at_a >= 48, "A->B {at_b} B->A {at_a}");
    // Neither is stuck: the group works again.
    say(&w.a, &sa);
    w.until("group call after the one-to-one call", 1500, |_, b| b.heard.len() >= 80);
}

#[test]
fn mobile_calls_network() {
    let mut w = registered(true);
    w.a.lock().unwrap().dial(2001, false);
    let brew_uuid = w.network_told("set-up", |c| match c {
        CallControl::NetworkCircuitSetupRequest { brew_uuid, call } => {
            assert_eq!((call.source_issi, call.destination, call.duplex), (ISSI_A, 2001, 0));
            Some(*brew_uuid)
        }
        _ => None,
    });
    w.t.submit_message(ctl(CallControl::NetworkCircuitAlert { brew_uuid }));
    w.until("ringing there", 500, |a, _| is(a, CallState::RingingThere));
    w.t.submit_message(ctl(CallControl::NetworkCircuitConnectRequest {
        brew_uuid,
        call: network_call(ISSI_A, 2001, false),
    }));
    let channel = w.network_told("media", media_ready);
    w.until("connected", 500, |a, _| is(a, CallState::Connected));
    // PTT is not pressed: the floor that comes with the connection is given back.
    w.network_told("floor given back", |c| {
        matches!(c, CallControl::NetworkCircuitSimplexIdle { .. }).then_some(())
    });
    let sa = speech(13, 50);
    say(&w.a, &sa);
    w.until("A finished talking", 1500, |a, _| a.speech_out.is_empty() && !a.floor);
    let up = delivered(&sa, &w.at_network());
    w.t.submit_message(ctl(CallControl::NetworkCircuitSimplexGranted {
        brew_uuid,
        grant: 0,
        permission: 0,
    }));
    w.t.run_stack(Some(40));
    let sn = speech(14, 50);
    w.network_speaks(channel, &sn);
    let down = delivered(&sn, &w.a.lock().unwrap().heard);
    w.t.submit_message(ctl(CallControl::NetworkCircuitRelease { brew_uuid, cause: 1 }));
    w.until("released", 500, |a, _| state(a).is_none());
    assert_eq!(w.a.lock().unwrap().release_cause, Some(DisconnectCause::UserRequestedDisconnection));
    println!("RESULT A->network {up}/50, network->A {down}/50");
    assert!(up >= 48 && down >= 45, "A->network {up} network->A {down}");
}

#[test]
fn network_calls_mobile() {
    let mut w = registered(true);
    let brew_uuid = uuid::Uuid::new_v4();
    w.t.submit_message(ctl(CallControl::NetworkCircuitSetupRequest {
        brew_uuid,
        call: network_call(2001, ISSI_B, false),
    }));
    w.until("B rings", 1000, |_, b| is(b, CallState::RingingHere));
    assert!(w.a.lock().unwrap().individual.is_none());
    w.network_told("alerting", |c| matches!(c, CallControl::NetworkCircuitAlert { .. }).then_some(()));
    w.b.lock().unwrap().answer();
    w.network_told("answer", |c| {
        matches!(c, CallControl::NetworkCircuitConnectRequest { .. }).then_some(())
    });
    w.t.submit_message(ctl(CallControl::NetworkCircuitConnectConfirm {
        brew_uuid,
        grant: 0, // the caller talks first
        permission: 0,
    }));
    let channel = w.network_told("media", media_ready);
    w.until("connected", 500, |_, b| is(b, CallState::Connected) && b.chan.is_some());
    assert!(!w.b.lock().unwrap().floor);
    let sn = speech(15, 50);
    w.network_speaks(channel, &sn);
    let down = delivered(&sn, &w.b.lock().unwrap().heard);
    w.t.submit_message(ctl(CallControl::NetworkCircuitSimplexIdle {
        brew_uuid,
        grant: 1,
        permission: 0,
    }));
    w.t.run_stack(Some(40));
    let sb = speech(16, 50);
    say(&w.b, &sb);
    w.until("B finished talking", 1500, |_, b| b.speech_out.is_empty() && !b.floor);
    let up = delivered(&sb, &w.at_network());
    w.b.lock().unwrap().hangup();
    w.network_told("release", |c| matches!(c, CallControl::NetworkCircuitRelease { .. }).then_some(()));
    w.until("released", 500, |_, b| state(b).is_none());
    println!("RESULT network->B {down}/50, B->network {up}/50");
    assert!(up >= 48 && down >= 45, "B->network {up} network->B {down}");
}

#[test]
fn duplex_call_carries_both_voices_at_once() {
    let mut w = registered(true);
    w.a.lock().unwrap().dial(2001, true);
    let brew_uuid = w.network_told("set-up", |c| match c {
        CallControl::NetworkCircuitSetupRequest { brew_uuid, call } if call.duplex == 1 => Some(*brew_uuid),
        _ => None,
    });
    w.t.submit_message(ctl(CallControl::NetworkCircuitConnectRequest {
        brew_uuid,
        call: network_call(ISSI_A, 2001, true),
    }));
    let channel = w.network_told("media", media_ready);
    w.until("connected", 500, |a, _| is(a, CallState::Connected) && a.chan.is_some());
    let (sa, sn) = (speech(17, 50), speech(18, 50));
    w.a.lock().unwrap().speech_out = sa.clone().into();
    w.network_speaks(channel, &sn);
    let (up, down) = (delivered(&sa, &w.at_network()), delivered(&sn, &w.a.lock().unwrap().heard));
    // Silence is transmitted too: the base station does not take the mobile for gone.
    w.t.run_stack(Some(2000));
    assert!(is(&w.a.lock().unwrap(), CallState::Connected));
    println!("RESULT duplex A->network {up}/50, network->A {down}/50");
    assert!(up >= 48 && down >= 45, "A->network {up} network->A {down}");
}

#[test]
fn refused_and_unanswered_calls() {
    let mut w = registered(true);
    let brew_uuid = uuid::Uuid::new_v4();
    w.t.submit_message(ctl(CallControl::NetworkCircuitSetupRequest {
        brew_uuid,
        call: network_call(2001, ISSI_B, false),
    }));
    w.until("B rings", 1000, |_, b| is(b, CallState::RingingHere));
    w.b.lock().unwrap().hangup();
    let cause = w.network_told("refusal", |c| match c {
        CallControl::NetworkCircuitRelease { cause, .. } | CallControl::NetworkCircuitSetupReject { cause, .. } => Some(*cause),
        _ => None,
    });
    assert_eq!(cause as u64, DisconnectCause::CallRejectedByTheCalledParty.into_raw());
    w.until("B is free", 500, |_, b| state(b).is_none());

    w.a.lock().unwrap().dial(2001, false);
    let brew_uuid = w.network_told("set-up", |c| match c {
        CallControl::NetworkCircuitSetupRequest { brew_uuid, .. } => Some(*brew_uuid),
        _ => None,
    });
    w.t.submit_message(ctl(CallControl::NetworkCircuitAlert { brew_uuid }));
    w.t.run_stack(Some(100));
    w.t.submit_message(ctl(CallControl::NetworkCircuitSetupReject { brew_uuid, cause: 2 }));
    w.until("A is told", 500, |a, _| state(a).is_none());
    assert_eq!(w.a.lock().unwrap().release_cause, Some(DisconnectCause::CalledPartyBusy));
}

/// Negative control: with a destroyed channel nothing may get through, so success above is really the air path.
#[test]
fn jammed_channel_delivers_nothing() {
    let mut w = world(0.4, false);
    w.t.run_stack(Some(3000));
    assert!(!w.a.lock().unwrap().registered && !w.b.lock().unwrap().registered);
}
