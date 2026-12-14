//! Local MCP authority + child viewport. There is no discoverable service.
//! Neither stdout nor a user-supplied TCP endpoint is trusted as a human.
use forge_agent::{mcp, sha256, Session};
use forge_core::*;
use forge_viewer::live::{now_us, preview_client, Bridge, Event};
use serde_json::{json, Value};
use std::{
    io::{self, BufRead, Read, Write},
    path::Path,
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};

fn err(s: &str) -> ForgeError {
    ForgeError(s.into())
}
fn wait(b: &mut Bridge) -> Result<Event> {
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(60) {
        if let Some(e) = b.try_recv()? {
            return Ok(e);
        }
        thread::sleep(Duration::from_micros(100));
    }
    Err(err("viewport timeout"))
}
fn start(
    path: &Path,
    headless: bool,
    history: &[LiveSceneSyncDelta],
    digest: &str,
) -> Result<Bridge> {
    if sha256(std::fs::File::open(path)?)? != digest {
        return Err(err("live source changed; refusing divergent replay"));
    }
    let mut b = Bridge::spawn(path, headless)?;
    if !matches!(wait(&mut b)?, Event::Ready) {
        return Err(err("expected viewport ready"));
    }
    if sha256(std::fs::File::open(path)?)? != digest {
        return Err(err("live source changed while opening viewport"));
    }
    for d in history {
        b.replay(d)?;
        if !matches!(wait(&mut b)?,Event::Applied{revision,started_us:0,..} if revision==d.revision.0)
        {
            return Err(err("viewport resync failed"));
        }
    }
    Ok(b)
}

pub fn entry(mode: &str, path: &Path) -> Result<()> {
    match mode {
        "--live-headless-client" => return preview_client(path, true),
        "--live-client" => return preview_client(path, false),
        "--live" | "--live-headless" | "--live-bench" => (),
        _ => return Err(err("expected --live, --live-headless or --live-bench")),
    }
    let digest = sha256(std::fs::File::open(path)?)?;
    let mut session = Session::open_live(path)?;
    let headless = mode != "--live";
    let mut bridge = start(path, headless, &[], &digest)?;
    if mode == "--live-bench" {
        return benchmark(&mut session, &mut bridge, &digest);
    }
    let (sender, receiver) = mpsc::sync_channel(32);
    thread::spawn(move || {
        let stdin = io::stdin();
        let mut input = stdin.lock();
        loop {
            let mut packet = Vec::new();
            match (&mut input)
                .take(MAX_LIVE_PACKET_BYTES as u64 + 1)
                .read_until(b'\n', &mut packet)
            {
                Ok(0) => break,
                Ok(n) if n <= MAX_LIVE_PACKET_BYTES => {
                    if sender.send(Ok(packet)).is_err() {
                        break;
                    }
                }
                _ => {
                    let _ =
                        sender.send(Err(err("live MCP frame exceeds 4096 bytes or read failed")));
                    break;
                }
            }
        }
    });
    // Restrict unacknowledged commits so a busy peer cannot exhaust its
    // outbound queue. Replay the journal before serving another writer if
    // sequence validation fails. A closed UI never spontaneously reopens.
    let mut ack = 0;
    let mut eof = false;
    let mut last = Instant::now();
    let mut stdout = io::stdout().lock();
    let root = std::env::current_dir()?;
    loop {
        if eof && ack == session.revision() {
            return Ok(());
        }
        if ack < session.revision() && last.elapsed() > Duration::from_secs(60) {
            return Err(err("unacknowledged viewport commit"));
        }
        let event = bridge.try_recv()?;
        let mut restart = false;
        if let Some(event) = event {
            match event {
                Event::Ready => return Err(err("unexpected repeated ready")),
                Event::Applied { revision, .. } => {
                    if revision != ack + 1 || revision > session.revision() {
                        restart = true
                    } else {
                        ack = revision;
                        last = Instant::now()
                    }
                }
                Event::Human(d) => {
                    let begin = now_us();
                    match session.apply_viewport(&d) {
                        Ok(()) => {
                            restart = bridge.send(&d, begin).is_err();
                            last = Instant::now()
                        }
                        Err(_) => bridge.reject(d.base.0)?,
                    }
                }
            }
        } else if eof || session.revision() - ack >= 16 {
            thread::sleep(Duration::from_millis(1));
        } else {
            match receiver.recv_timeout(Duration::from_millis(1)) {
                Ok(input) => {
                    let start_us = now_us();
                    let prev = session.revision();
                    let mut out = Vec::new();
                    mcp::serve(io::Cursor::new(input?), &mut out, &mut session, &root)?;
                    if prev != session.revision() {
                        let d = session
                            .journal()
                            .last()
                            .ok_or_else(|| err("no live delta"))?;
                        restart = bridge.send(d, start_us).is_err();
                        last = Instant::now();
                    }
                    if restart {
                        bridge = start(path, headless, session.journal(), &digest)?;
                        ack = session.revision();
                        restart = false;
                    }
                    stdout.write_all(&out)?;
                    stdout.flush()?;
                }
                Err(mpsc::RecvTimeoutError::Timeout) => (),
                Err(mpsc::RecvTimeoutError::Disconnected) => eof = true,
            }
        }
        if restart {
            bridge = start(path, headless, session.journal(), &digest)?;
            ack = session.revision()
        }
    }
}

fn distribution(samples: &[u64]) -> Value {
    let mut v = samples.to_vec();
    v.sort_unstable();
    let pct = |p: usize| v[(v.len() * p).div_ceil(100) - 1];
    json!({"min":v[0],"p50":pct(50),"p95":pct(95),"p99":pct(99),"max":v.last()})
}
fn benchmark(s: &mut Session, b: &mut Bridge, digest: &str) -> Result<()> {
    const N: u64 = 128;
    let (part, p) = s
        .scene()
        .parts
        .iter()
        .enumerate()
        .find(|(_, p)| !p.mesh.faces.is_empty())
        .ok_or_else(|| err("empty live source"))?;
    let rest = p.transform;
    let root = std::env::current_dir()?;
    let mut samples = Vec::new();
    let mut rtt = Vec::new();
    for base in 0..N {
        let mut transform = rest;
        if base % 2 == 0 {
            transform.translation.x += 0.001;
        }
        let d = LiveSceneSyncDelta {
            scene: LiveSceneId(1),
            base: LiveRevision(base),
            revision: LiveRevision(base + 1),
            origin: SyncOrigin::AiCore,
            edit: SyncEdit::SetPart {
                part: LivePartId(part as u32),
                transform,
            },
        };
        let packet = format!(
            "{}\n",
            json!({"jsonrpc":"2.0","method":"tools/call","id":base+1,"params":{"name":"apply_live_delta","arguments":{"delta":d}}})
        );
        let mut out = Vec::new();
        let t = now_us();
        mcp::serve(io::Cursor::new(packet), &mut out, s, &root)?;
        let committed = s
            .journal()
            .get(base as usize)
            .ok_or_else(|| ForgeError(String::from_utf8_lossy(&out).into_owned()))?;
        if committed != &d {
            return Err(err("live MCP did not commit the requested delta"));
        }
        b.send(committed, t)?;
        match wait(b)? {
            Event::Applied {
                revision,
                started_us,
                applied_us,
            } if revision == base + 1 && started_us == t && applied_us >= t => {
                let end = now_us();
                if end < applied_us {
                    return Err(err("host clock reversed"));
                }
                samples.push(applied_us - t);
                rtt.push(end - t);
            }
            _ => return Err(err("viewport ack missing, stale, or out of sequence")),
        }
        let response: Value =
            serde_json::from_slice(&out).map_err(|e| ForgeError(e.to_string()))?;
        if response["result"]["structuredContent"]["result"]["revision"] != base + 1 {
            return Err(err("MCP revision mismatch"));
        }
    }
    let passed = samples.iter().all(|v| *v < LIVE_SYNC_TARGET_US);
    println!(
        "{}",
        json!({"input_sha256":digest,"part":part,"samples":samples.len(),"dropped":N-samples.len() as u64,
        "method":"same-host UNIX microseconds; pre-MCP JSON decode to child headless viewport apply; serial SetPart +/-1 mm; excludes draw/present & model load",
        "mcp_to_apply_us":distribution(&samples),"round_trip_us":distribution(&rtt),"raw_apply_us":samples,"raw_round_trip_us":rtt,
        "target_us_exclusive":LIVE_SYNC_TARGET_US,"passed":passed})
    );
    if !passed {
        return Err(err("live target missed"));
    }
    Ok(())
}
