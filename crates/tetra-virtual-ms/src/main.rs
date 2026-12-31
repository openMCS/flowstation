//! Interactive push-to-talk client for a base station running the `Virtual` PHY backend.

use std::fs::File;
use std::io::{self, BufRead, Read, Seek, SeekFrom, Write};
use std::net::UdpSocket;
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::sync::mpsc::{Receiver, channel, sync_channel};
use std::time::{Duration, Instant};

use clap::Parser;
use tetra_entities::phy::components::virtual_dev::{decode_downlink, encode_uplink};
use tetra_virtual_ms::codec::{Codec, PCM_BLOCK};
use tetra_virtual_ms::{CallState, Individual, Ms};

const KEYS: &str = "Keys, each followed by Enter: nothing = press/release PTT, c ISSI = call one subscriber (PTT to talk), \
d ISSI = the same in duplex (like a telephone), a = answer, h = hang up or refuse, q = quit";

type Pcm = [i16; PCM_BLOCK];
const KEEPALIVE: Duration = Duration::from_secs(1);
/// Silence after which the cell is considered lost and the mobile starts over.
const LINK_LOST: Duration = Duration::from_secs(3);

#[derive(Parser, Debug)]
#[command(about = "Virtual TETRA mobile.", after_help = KEYS)]
struct Args {
    /// Base station's virtual_bind address
    #[arg(long, default_value = "127.0.0.1:4700")]
    server: String,
    /// This mobile's ISSI
    #[arg(long)]
    issi: u32,
    /// Talkgroup to join and call
    #[arg(long, default_value_t = 91)]
    gssi: u32,
    /// Talk from an audio file (needs ffmpeg) instead of the microphone (arecord)
    #[arg(long)]
    file: Option<PathBuf>,
    /// Save received speech as WAV
    #[arg(long)]
    record: Option<PathBuf>,
    /// Do not play received speech (aplay)
    #[arg(long)]
    mute: bool,
    /// Scripted use: call this ISSI after registering
    #[arg(long, value_name = "ISSI")]
    call: Option<u32>,
    /// With --call: a duplex call
    #[arg(long, requires = "call")]
    duplex: bool,
    /// Answer calls at once
    #[arg(long)]
    answer: bool,
    /// Scripted use: press PTT this many seconds after registering, or with --call or --answer after
    /// the call is connected (needs --file)
    #[arg(long, requires = "file")]
    ptt_after: Option<f64>,
    /// Scripted use: quit after this many seconds
    #[arg(long)]
    exit_after: Option<f64>,
}

fn read_block(r: &mut impl Read) -> Option<Pcm> {
    let mut raw = [0u8; PCM_BLOCK * 2];
    let mut n = 0;
    while n < raw.len() {
        match r.read(&mut raw[n..]) {
            Ok(0) | Err(_) => break,
            Ok(k) => n += k,
        }
    }
    // A short final block is padded with silence
    (n > 0).then(|| std::array::from_fn(|i| i16::from_le_bytes([raw[2 * i], raw[2 * i + 1]])))
}

fn load_file(path: &PathBuf) -> io::Result<Vec<Pcm>> {
    let out = Command::new("ffmpeg")
        .args(["-v", "error", "-nostdin", "-i"])
        .arg(path)
        .args(["-f", "s16le", "-ar", "8000", "-ac", "1", "-"])
        .stderr(Stdio::inherit())
        .output()?;
    let mut r = &out.stdout[..];
    let blocks: Vec<Pcm> = std::iter::from_fn(|| read_block(&mut r)).collect();
    if blocks.is_empty() {
        return Err(io::Error::other(format!("no audio in {}", path.display())));
    }
    Ok(blocks)
}

fn spawn_mic() -> io::Result<Receiver<Pcm>> {
    let mut child = Command::new("arecord")
        .args(["-q", "-t", "raw", "-f", "S16_LE", "-r", "8000", "-c", "1", "-"])
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .spawn()?;
    let mut out = child.stdout.take().expect("piped");
    let (tx, rx) = channel();
    std::thread::spawn(move || {
        while let Some(b) = read_block(&mut out) {
            if tx.send(b).is_err() {
                break;
            }
        }
        let _ = child.kill();
        let _ = child.wait();
    });
    Ok(rx)
}

fn spawn_speaker() -> io::Result<std::sync::mpsc::SyncSender<Pcm>> {
    let mut child = Command::new("aplay")
        .args(["-q", "-t", "raw", "-f", "S16_LE", "-r", "8000", "-c", "1", "--buffer-time=200000", "-"])
        .stdin(Stdio::piped())
        .stderr(Stdio::null()) // underruns between overs are normal
        .spawn()?;
    let mut sink = child.stdin.take().expect("piped");
    let (tx, rx) = sync_channel::<Pcm>(16);
    std::thread::spawn(move || {
        for b in rx {
            let raw: Vec<u8> = b.iter().flat_map(|s| s.to_le_bytes()).collect();
            if sink.write_all(&raw).is_err() {
                eprintln!("aplay stopped; received speech is no longer played");
                break;
            }
        }
        drop(sink);
        let _ = child.wait();
    });
    Ok(tx)
}

/// 8 kHz mono WAV whose header is valid after every write.
struct Wav(File, u32);
impl Wav {
    fn create(path: &PathBuf) -> io::Result<Self> {
        let mut w = Wav(File::create(path)?, 0);
        w.write(&[])?;
        Ok(w)
    }
    fn write(&mut self, pcm: &[i16]) -> io::Result<()> {
        self.0.seek(SeekFrom::Start(0))?;
        let len = self.1 + pcm.len() as u32 * 2;
        let mut h = b"RIFF".to_vec();
        h.extend((36 + len).to_le_bytes());
        h.extend(b"WAVEfmt \x10\0\0\0\x01\0\x01\0");
        h.extend(8000u32.to_le_bytes());
        h.extend(16000u32.to_le_bytes());
        h.extend(b"\x02\0\x10\0data");
        h.extend(len.to_le_bytes());
        self.0.write_all(&h)?;
        self.0.seek(SeekFrom::End(0))?;
        self.0.write_all(&pcm.iter().flat_map(|s| s.to_le_bytes()).collect::<Vec<_>>())?;
        self.1 = len;
        Ok(())
    }
}

/// What the user needs to know when a one-to-one call changes.
fn announce(before: Option<Individual>, ms: &Ms) {
    let (was, is) = (before.map(|c| c.state), ms.individual.map(|c| c.state));
    if was == is {
        return;
    }
    match ms.individual {
        Some(c) if c.state == CallState::RingingHere => {
            let kind = if c.duplex { "duplex" } else { "simplex" };
            println!("*** {} is calling ({kind}): a = answer, h = refuse", c.peer);
        }
        Some(c) if c.state == CallState::RingingThere => println!("*** ringing at {}", c.peer),
        Some(c) if c.state == CallState::Connected && c.duplex => println!("*** connected to {}, talk", c.peer),
        Some(c) if c.state == CallState::Connected => println!("*** connected to {}, Enter = PTT", c.peer),
        Some(_) => {}
        None => println!("*** call ended ({:?})", ms.release_cause),
    }
}

fn main() -> io::Result<()> {
    let args = Args::parse();
    let mut codec = Codec::new().ok_or_else(|| io::Error::other("TETRA codec failed to initialise"))?;
    let clip = args.file.as_ref().map(load_file).transpose()?;
    let mic = if clip.is_none() { Some(spawn_mic()?) } else { None };
    let speaker = if args.mute { None } else { Some(spawn_speaker()?) };
    let mut wav = args.record.as_ref().map(Wav::create).transpose()?;

    let (key_tx, keys) = channel();
    std::thread::spawn(move || {
        for line in io::stdin().lock().lines().map_while(Result::ok) {
            if key_tx.send(line).is_err() {
                break;
            }
        }
    });

    let socket = UdpSocket::bind(if args.server.starts_with('[') { "[::]:0" } else { "0.0.0.0:0" })?;
    socket.connect(&args.server)?;
    socket.set_read_timeout(Some(Duration::from_millis(10)))?;

    let name = args.issi.to_string();
    let new_ms = || Ms::new(&name, args.issi, args.gssi);
    let mut ms = new_ms();
    let start = Instant::now();
    let (mut next_hello, mut last_rx) = (start, start);
    let mut last_seq: Option<u32> = None;
    let mut registered_at: Option<Instant> = None;
    let mut auto_ptt = args.ptt_after;
    let mut talking = false;
    let mut buf = [0u8; 256];
    let mut call = args.call;
    let scripted_call = args.call.is_some() || args.answer;
    let mut connected_at: Option<Instant> = None;
    println!("Waiting for {}. {KEYS}", args.server);

    loop {
        if Instant::now() >= next_hello {
            let _ = socket.send(&encode_uplink(None));
            next_hello = Instant::now() + KEEPALIVE;
        }
        let before = ms.individual;
        // Refused/timeout just means nothing arrived
        if let Ok(n) = socket.recv(&mut buf)
            && let Some((seq, bits)) = decode_downlink(&buf[..n])
        {
            last_rx = Instant::now();
            let gap = last_seq.map_or(0, |l| seq.wrapping_sub(l).wrapping_sub(1));
            if gap > 1000 {
                println!("Base station restarted");
                (ms, registered_at, talking) = (new_ms(), None, false);
                call = args.call;
            } else {
                (0..gap).for_each(|_| ms.missed_slot());
            }
            last_seq = Some(seq);
            ms.on_downlink(&bits);
            if let Some((time, burst)) = ms.take_uplink() {
                let _ = socket.send(&encode_uplink(Some((time, &burst))));
            }
        } else if last_seq.is_some() && last_rx.elapsed() > LINK_LOST {
            println!("Lost the base station, searching...");
            (ms, last_seq, registered_at, talking) = (new_ms(), None, None, false);
            call = args.call;
        }

        for s in std::mem::take(&mut ms.heard) {
            let pcm = codec.decode(&s);
            if let Some(sp) = &speaker {
                let _ = sp.try_send(pcm); // drop rather than build up delay
            }
            if let Some(w) = &mut wav {
                w.write(&pcm)?;
            }
        }
        if ms.registered && registered_at.is_none() {
            registered_at = Some(Instant::now());
            println!("Registered. Ready.");
        }
        announce(before, &ms);
        let up = ms.individual.filter(|c| c.state == CallState::Connected);
        match (up, connected_at) {
            (Some(c), None) => {
                connected_at = Some(Instant::now());
                talking = c.duplex && mic.is_some(); // nobody presses PTT in a duplex call
            }
            (None, Some(_)) => (connected_at, talking) = (None, false),
            _ => {}
        }
        if args.answer {
            ms.answer();
        }
        if registered_at.is_some()
            && let Some(issi) = call.take()
        {
            ms.dial(issi, args.duplex);
        }

        let mut toggle = false;
        while let Ok(k) = keys.try_recv() {
            let mut words = k.split_whitespace();
            match (words.next(), words.next().map(str::parse::<u32>)) {
                (None, _) => toggle = true,
                (Some("q"), None) => return Ok(()),
                (Some("h"), None) => ms.hangup(),
                (Some("a"), None) => ms.answer(),
                (Some("c"), Some(Ok(_))) | (Some("d"), Some(Ok(_))) if registered_at.is_none() => println!("Not registered yet"),
                (Some("c"), Some(Ok(issi))) => ms.dial(issi, false),
                (Some("d"), Some(Ok(issi))) => ms.dial(issi, true),
                _ => println!("{KEYS}"),
            }
        }
        if let (Some(t), Some(at)) = (auto_ptt, if scripted_call { connected_at } else { registered_at })
            && at.elapsed().as_secs_f64() >= t
        {
            auto_ptt = None;
            toggle = true;
        }
        if toggle && registered_at.is_none() {
            println!("Not registered yet");
        } else if toggle && mic.is_some() && up.is_some_and(|c| c.duplex) {
            println!("Duplex call: just talk");
        } else if toggle && talking {
            talking = false;
            ms.ptt_release();
        } else if toggle {
            ms.speech_out.clear();
            ms.ptt_press();
            if let Some(clip) = &clip {
                ms.speech_out.extend(clip.iter().map(|b| codec.encode(b)));
                ms.ptt_release(); // released automatically at the end of the clip
            } else {
                talking = true;
            }
        }
        while let Some(b) = mic.as_ref().and_then(|m| m.try_recv().ok()) {
            if talking {
                ms.speech_out.push_back(codec.encode(&b));
            }
        }
        if args.exit_after.is_some_and(|t| start.elapsed().as_secs_f64() > t) {
            return Ok(());
        }
    }
}
