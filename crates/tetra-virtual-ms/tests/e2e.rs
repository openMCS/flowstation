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
use tetra_pdus::phy::traits::rxtx_dev::{RxSlotBits, RxTxDev, RxTxDevError, TxSlotBits};
use tetra_saps::control::call_control::CallControl;
use tetra_saps::sapmsg::{SapMsg, SapMsgInner};
use tetra_saps::tmd::TmdCircuitDataReq;
use tetra_virtual_ms::{Ms, Speech};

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
            sent.extend(ms.take_uplink().map(|(_, b)| b));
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
    let air = Air {
        ms: vec![a.clone(), b.clone()],
        ber,
        rng: StdRng::seed_from_u64(7),
        in_flight: Default::default(),
        rx: UlSlot::default(),
        collisions: collisions.clone(),
    };
    t.register_entity(PhyBs::new(t.get_shared_config(), air));
    use TetraEntity::*;
    t.populate_entities(vec![Lmac, Umac, Llc, Mle, Mm, Sndcp, Cmce], if brew { vec![Brew] } else { vec![] });
    World { t, a, b, collisions }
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

/// Negative control: with a destroyed channel nothing may get through, so success above is really the air path.
#[test]
fn jammed_channel_delivers_nothing() {
    let mut w = world(0.4, false);
    w.t.run_stack(Some(3000));
    assert!(!w.a.lock().unwrap().registered && !w.b.lock().unwrap().registered);
}
