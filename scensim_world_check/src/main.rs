//! Probe or check a world server over the world protocol (roadmap 046), whatever its
//! simulator and language.
//!
//!     scensim_world_check hello <endpoint> [--wait SECONDS] [--quiet]
//!     scensim_world_check conformance <endpoint> [--map <lanelet2_map.osm or map dir>]
//!         [--slope X,Y,Z,YAW_DEG,PITCH_DEG] [--tracked X,Y,Z,YAW_DEG]
//!     scensim_world_check rtt <endpoint> [--n 2000] [--gap-us 0]
//!
//! `hello`: one probe `Hello` (changes nothing on the server: no ownership, no lease). Exit 0
//! with the server's description when it answers within 2 s, 1 when it does not (not
//! started, still starting, wedged); `--wait` retries that long. Safe beside a running
//! scenario.
//!
//! `conformance`: take the server over, as a bridge would, and run what every world server
//! must do -- the core (load, spawn, apply, step, despawn, the clock), the owner lease, and
//! each capability the server declares -- then release it. Exit 0 when every check passed.
//! It moves bodies in the server's world: run it between scenarios, never during one (a
//! bridge that owns the server makes it refuse, which is itself checked). `--map` is the map
//! to load (a CARLA town needs one); without it the server loads its default world. With
//! `SIGNALS` and a map whose directory has `traffic_lights.yaml`, one lamp of it is set red,
//! then green, and read back from the world each time (`GetSignals`).
//!
//! Orientation (scensim_world.proto, "Orientation": ROS REP-103, positive pitch nose down): a
//! kinematic body posed at roll +5, pitch -10, yaw 30 deg must read back within 1 deg. That
//! catches a server whose two directions disagree, not one that mirrors both alike. For the
//! absolute sign, `--slope` puts the ego, level, on a known slope of the map (world frame, m;
//! its heading and the road's pitch along it, deg, ROS's sense: facing uphill is negative)
//! and lets it settle under the simulator's own gravity for 3 s: its read-back pitch must
//! have the road's sign and be within 3 deg of it. Only the world's geometry decides that.
//!
//! `--tracked` puts the tracked-motion case's body on a known open lane (world frame, m, and its
//! heading, deg), driven along that heading; without it the body starts at (60, 0, 0.5) from the
//! map origin, open road on Town01 but not on every map (scensim issue 209). Under
//! `TRACKS_TARGETS` the start-and-stop case (scensim issue 246, `start_stop`) uses the same spot
//! and drives 12 m along the heading: held, started at 8 m/s, braked at 4 m/s2 to a stop; its
//! measured speed must be within 0.01 m/s of SSv2's on every frame, its pose within 0.05 m.
//!
//! `rtt`: the round trip of a probe `Hello`, N times: the protocol's own cost per request on
//! this host (p50, p95, max), changing nothing on the server. `--gap-us`: a pause before
//! each, as a frame's idle time between requests (a sleeping server wakes slower).

mod start_stop;

use std::collections::BTreeSet;
use std::process::ExitCode;
use std::time::{Duration, Instant};

use scensim_core::coordinate_conversion;
use scensim_core::proto::scensim_world as wire;
use scensim_core::world_client::{self, CallError, Client, PROTOCOL_VERSION};
use scensim_core::world_file;
use wire::request::Request as Q;

const TIMEOUT: Duration = Duration::from_secs(2);
const LOAD_TIMEOUT: Duration = Duration::from_secs(300);
/// A spawn's bound: the bridge's (`load_timeout_seconds`' default), since an ego waits for its
/// sensors' first frames and a body's first render compiles its materials (a first Isaac
/// ego spawn took 27 s, 077 item 56).
const SPAWN_TIMEOUT: Duration =
    Duration::from_secs(scensim_core::config::DEFAULT_LOAD_TIMEOUT_SECONDS);
const STEP: f64 = 0.05;
/// The run seed the conformance load carries (scensim #29); any value a config is unlikely to hold.
const CONFORMANCE_SEED: u64 = 290_029;

fn usage() -> ExitCode {
    eprintln!(
        "usage: scensim_world_check hello <endpoint> [--wait SECONDS] [--quiet]\n       \
         scensim_world_check conformance <endpoint> [--map <lanelet2 map>] \
         [--slope X,Y,Z,YAW_DEG,PITCH_DEG] [--tracked X,Y,Z,YAW_DEG]\n       \
         scensim_world_check rtt <endpoint> [--n N] [--gap-us US]"
    );
    ExitCode::from(2)
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (Some(cmd), Some(endpoint)) = (args.first(), args.get(1)) else {
        return usage();
    };
    let opt = |name: &str| {
        args.iter()
            .position(|a| a == name)
            .and_then(|i| args.get(i + 1))
            .cloned()
    };
    match cmd.as_str() {
        "hello" => hello(
            endpoint,
            opt("--wait").and_then(|w| w.parse().ok()).unwrap_or(0.0),
            args.iter().any(|a| a == "--quiet"),
        ),
        "conformance" => {
            let slope = match opt("--slope").map(|v| {
                v.split(',')
                    .map(|x| x.trim().parse::<f64>())
                    .collect::<Result<Vec<_>, _>>()
            }) {
                None => None,
                Some(Ok(v)) if v.len() == 5 => Some([v[0], v[1], v[2], v[3], v[4]]),
                Some(_) => return usage(),
            };
            let tracked = match opt("--tracked").map(|v| parse_numbers(&v, 4)) {
                None => TrackedSpot::default(),
                Some(Some(v)) => TrackedSpot {
                    x: v[0],
                    y: v[1],
                    z: v[2],
                    yaw_deg: v[3],
                    given: true,
                },
                Some(None) => return usage(),
            };
            conformance(endpoint, opt("--map"), slope, tracked)
        }
        "rtt" => rtt(
            endpoint,
            opt("--n").and_then(|n| n.parse().ok()).unwrap_or(2000),
            Duration::from_micros(opt("--gap-us").and_then(|n| n.parse().ok()).unwrap_or(0)),
        ),
        _ => usage(),
    }
}

fn describe(h: &wire::HelloReply) -> String {
    let caps: Vec<&str> = h
        .capabilities
        .iter()
        .filter_map(|c| wire::Capability::try_from(*c).ok())
        .map(world_client::capability_name)
        .collect();
    format!(
        "{} ({}), protocol {}, capabilities {}, owner {}, {}",
        h.simulator_name,
        h.simulator_version,
        h.protocol_version,
        if caps.is_empty() {
            "core only".to_string()
        } else {
            caps.join(", ")
        },
        h.owner
            .as_ref()
            .map(world_client::describe)
            .unwrap_or_else(|| "none".into()),
        if h.ready {
            "ready".to_string()
        } else {
            format!("not ready: {}", h.not_ready_reason)
        }
    )
}

fn hello(endpoint: &str, wait: f64, quiet: bool) -> ExitCode {
    let deadline = Instant::now() + Duration::from_secs_f64(wait.max(0.0));
    let mut client = match Client::connect(endpoint) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("{endpoint}: {e}");
            return ExitCode::from(1);
        }
    };
    let start = Instant::now();
    let mut tries = 0u32;
    loop {
        tries += 1;
        match client.hello(true, TIMEOUT) {
            Ok(h) => {
                if !quiet {
                    println!("world server at {endpoint}: up, {}", describe(&h));
                }
                return ExitCode::SUCCESS;
            }
            Err(e) => {
                if Instant::now() >= deadline {
                    if !quiet {
                        // the last try's error, and how long it was waited for in all: a
                        // reader seeing only "within 2 s" took a full --wait for none
                        if tries > 1 {
                            println!(
                                "world server at {endpoint}: {e} (the last of {tries} tries over {:.0} s)",
                                start.elapsed().as_secs_f64()
                            );
                        } else {
                            println!("world server at {endpoint}: {e}");
                        }
                    }
                    return ExitCode::from(1);
                }
                client.reset();
                std::thread::sleep(Duration::from_secs(1));
            }
        }
    }
}

/// The checks' bookkeeping.
struct Report {
    passed: u32,
    failed: u32,
}

impl Report {
    fn check(&mut self, what: &str, result: Result<String, String>) {
        match result {
            Ok(note) => {
                self.passed += 1;
                println!(
                    "  PASS  {what}{}",
                    if note.is_empty() {
                        note
                    } else {
                        format!(": {note}")
                    }
                );
            }
            Err(why) => {
                self.failed += 1;
                println!("  FAIL  {what}: {why}");
            }
        }
    }

    fn skip(&mut self, what: &str, why: &str) {
        println!("  skip  {what}: {why}");
    }
}

fn v3(x: f64, y: f64, z: f64) -> Option<wire::Vec3> {
    Some(wire::Vec3 { x, y, z })
}

fn pose(x: f64, y: f64, z: f64) -> wire::Pose {
    wire::Pose {
        position: v3(x, y, z),
        orientation: Some(wire::Quat {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        }),
        rpy: None,
    }
}

fn call(c: &mut Client, q: Q, timeout: Duration) -> Result<wire::Reply, String> {
    c.call(q, timeout).map_err(|e| match e {
        CallError::Refused { error, .. } => format!("refused: {error}"),
        other => other.to_string(),
    })
}

fn spawn(
    c: &mut Client,
    name: &str,
    kind: wire::Kind,
    motion: wire::Motion,
    at: wire::Pose,
) -> Result<wire::SpawnReply, String> {
    let reply = call(
        c,
        Q::Spawn(wire::Spawn {
            name: name.into(),
            kind: kind as i32,
            subtype: if kind == wire::Kind::Pedestrian {
                "pedestrian".into()
            } else {
                "car".into()
            },
            // The Model 3's measured box from its rear axle (roadmap 050).
            box_center: v3(1.415, 0.0, 0.744),
            box_dimensions: v3(4.792, 2.163, 1.488),
            pose: Some(at),
            model: "vehicle.tesla.model3".into(),
            motion: motion as i32,
            asset_key: "vehicle.tesla.model3".into(),
            box_declared: true,
            ..Default::default()
        }),
        SPAWN_TIMEOUT,
    )?;
    match reply.reply {
        Some(wire::reply::Reply::Spawn(s)) if s.handle != 0 => Ok(s),
        other => Err(format!("answered with {other:?}")),
    }
}

/// One lamp of the map's signal table, as `LoadWorld` carries it.
#[derive(serde::Deserialize)]
struct TableEntry {
    way_id: u64,
    #[serde(default)]
    regulatory_element_ids: Vec<u64>,
    opendrive_id: String,
    /// CARLA frame (left-handed), m.
    #[serde(default)]
    carla_position: Option<[f64; 3]>,
}

#[derive(serde::Deserialize)]
struct TableFile {
    #[serde(default)]
    signals: Vec<TableEntry>,
}

/// `<map dir>/traffic_lights.yaml` as `LoadWorld.signals`, the map's origin at the world's
/// (as this check loads it); empty when the map has none.
fn signal_table(map_dir: &std::path::Path) -> Result<Vec<wire::Signal>, String> {
    let path = scensim_core::map_resolver::signal_table(map_dir);
    if !path.exists() {
        return Ok(Vec::new());
    }
    let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    let table: TableFile =
        serde_yaml::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(table
        .signals
        .into_iter()
        .map(|e| wire::Signal {
            way_id: e.way_id,
            regulatory_element_ids: e.regulatory_element_ids,
            opendrive_id: e.opendrive_id,
            position: e.carla_position.and_then(|p| v3(p[0], -p[1], p[2])),
        })
        .collect())
}

/// The `LoadWorld` a bridge sends for the map at `map_path` (scensim issue 210): the world,
/// ground paths and origin of its world file (`world_file::WorldFile::for_map`, the bridge's
/// own rule), and the signal table at that origin, as the bridge's `SignalTable::wire`.
fn load_request(
    map_path: &str,
    map_dir: &str,
    world: &world_file::WorldFile,
    signals: &[wire::Signal],
) -> wire::LoadWorld {
    let [ox, oy, oz] = world.map_origin;
    wire::LoadWorld {
        world: world.world.clone(),
        ground_paths: world.ground_paths.clone(),
        lanelet2_map_path: map_path.to_string(),
        map_dir: map_dir.to_string(),
        signals: signals
            .iter()
            .map(|s| wire::Signal {
                position: s
                    .position
                    .as_ref()
                    .and_then(|p| v3(p.x - ox, p.y - oy, p.z - oz)),
                ..s.clone()
            })
            .collect(),
        map_origin: v3(ox, oy, oz),
        step_time: STEP,
        realtime_factor: 1.0,
        seed: CONFORMANCE_SEED,
        has_seed: true,
    }
}

/// What the server says it seeded from after a load that carried `sent` (scensim #29): the
/// run's seed (`run`, the same value: it wins over the server's config), or `none` (it draws
/// nothing at random). `config` means it ignored the run's; an empty source, that it does not
/// report.
fn seed_check(sent: u64, l: &wire::LoadWorldReply) -> Result<String, String> {
    match l.seed_source.as_str() {
        "run" if l.seed == sent => Ok(format!("seed {sent} from the run")),
        "run" => Err(format!(
            "sent seed {sent}, but the server applied {}",
            l.seed
        )),
        "none" => Ok("draws nothing at random".to_string()),
        "config" => Err(format!(
            "the server seeded from its config ({}), but the run's seed {sent} must win",
            l.seed
        )),
        "" => Err(
            "the server does not report the seed it applied (LoadWorldReply.seed_source)"
                .to_string(),
        ),
        other => Err(format!("seed_source {other:?}: one of run, config, none")),
    }
}

/// Why the lamp check is skipped, or None, decided by the server's own answer and never by
/// its name (scensim issue 210). An empty `world` is, in scensim_world.proto's words,
/// "Empty: the server's default for the map (a flat ground plane; CARLA: the town named by the
/// map directory)". Whether that default has the table's lamp `opendrive_id` is what `read`,
/// the server's answer to reading it, says: refused, it has none, and there is nothing to read
/// back. A named world that refuses it fails the check instead, and so does a read that failed
/// some other way.
fn no_lamps_reason<T>(world: &str, opendrive_id: &str, read: &Result<T, String>) -> Option<String> {
    match read {
        Err(e) if world.is_empty() && e.contains("refused") => Some(format!(
            "the server's default world (no world file beside the map) has no lamp for \
             OpenDRIVE id {opendrive_id}: {e}"
        )),
        _ => None,
    }
}

/// Set one lamp, step a frame (colours take effect from the next step), and read back what
/// the world shows.
fn set_and_read(
    c: &mut Client,
    opendrive_id: &str,
    colour: wire::Colour,
    steps: (u32, f64),
) -> Result<wire::Colour, String> {
    call(
        c,
        Q::SetSignals(wire::SetSignals {
            states: vec![wire::SignalState {
                opendrive_id: opendrive_id.into(),
                colour: colour as i32,
            }],
        }),
        TIMEOUT,
    )?;
    frame(c, vec![], steps)?;
    match call(
        c,
        Q::GetSignals(wire::GetSignals {
            opendrive_ids: vec![opendrive_id.into()],
        }),
        TIMEOUT,
    )?
    .reply
    {
        Some(wire::reply::Reply::Signals(s)) => s
            .states
            .iter()
            .find(|s| s.opendrive_id == opendrive_id)
            .map(|s| wire::Colour::try_from(s.colour).unwrap_or(wire::Colour::Off))
            .ok_or_else(|| "GetSignals left it out".to_string()),
        other => Err(format!("GetSignals answered with {other:?}")),
    }
}

/// One SSv2 frame: Apply `poses`, then Step. The step's reply.
fn frame(
    c: &mut Client,
    poses: Vec<wire::EntityPose>,
    steps: (u32, f64),
) -> Result<(wire::ApplyReply, wire::StepReply), String> {
    frame_started(c, poses, steps, true)
}

/// A frame before SSv2's NPC logic has started (`started` false), or after.
fn frame_started(
    c: &mut Client,
    poses: Vec<wire::EntityPose>,
    steps: (u32, f64),
    started: bool,
) -> Result<(wire::ApplyReply, wire::StepReply), String> {
    let a = match call(
        c,
        Q::Apply(wire::Apply {
            poses,
            npc_logic_started: started,
            overwrite_ego_status: false,
        }),
        TIMEOUT * 5,
    )?
    .reply
    {
        Some(wire::reply::Reply::Apply(a)) => a,
        other => return Err(format!("Apply answered with {other:?}")),
    };
    let s = match call(
        c,
        Q::Step(wire::Step {
            substeps: steps.0,
            dt: steps.1,
            want_states: true,
            ..Default::default()
        }),
        TIMEOUT * 30,
    )?
    .reply
    {
        Some(wire::reply::Reply::Step(s)) => s,
        other => return Err(format!("Step answered with {other:?}")),
    };
    Ok((a, s))
}

/// One step of 0.05 s, its reply (scensim issue 161's read-back after the step).
fn one_step(c: &mut Client) -> Result<wire::StepReply, String> {
    match call(
        c,
        Q::Step(wire::Step {
            substeps: 1,
            dt: 0.05,
            ..Default::default()
        }),
        TIMEOUT * 30,
    )?
    .reply
    {
        Some(wire::reply::Reply::Step(s)) => Ok(s),
        other => Err(format!("Step answered with {other:?}")),
    }
}

fn state_x(s: &wire::StepReply, handle: u32) -> Option<f64> {
    state_xy(s, handle).map(|(x, _)| x)
}

/// A pose at (x, y, z), level, heading `yaw_deg` (world frame).
fn yawed(x: f64, y: f64, z: f64, yaw_deg: f64) -> wire::Pose {
    let (qx, qy, qz, qw) =
        coordinate_conversion::euler_to_quaternion(0.0, 0.0, yaw_deg.to_radians());
    let mut p = pose(x, y, z);
    p.orientation = Some(wire::Quat {
        x: qx,
        y: qy,
        z: qz,
        w: qw,
    });
    p
}

fn state_xy(s: &wire::StepReply, handle: u32) -> Option<(f64, f64)> {
    s.states
        .iter()
        .find(|e| e.handle == handle)
        .and_then(|e| e.pose.as_ref())
        .and_then(|p| p.position)
        .map(|p| (p.x, p.y))
}

/// `n` comma-separated numbers, or None (a malformed option is refused by the usage).
fn parse_numbers(v: &str, n: usize) -> Option<Vec<f64>> {
    let xs = v
        .split(',')
        .map(|x| x.trim().parse::<f64>())
        .collect::<Result<Vec<_>, _>>()
        .ok()?;
    (xs.len() == n).then_some(xs)
}

/// Where the tracked-motion case spawns its body and which way it drives it (scensim issue 209):
/// `--tracked X,Y,Z,YAW_DEG` in the world frame, or (60, 0, 0.5) from the map origin, yaw 0,
/// which is open road on Town01 but not on every map (Town03's collides).
#[derive(Debug, Clone, Copy, PartialEq)]
struct TrackedSpot {
    x: f64,
    y: f64,
    z: f64,
    yaw_deg: f64,
    given: bool,
}

impl Default for TrackedSpot {
    fn default() -> Self {
        TrackedSpot {
            x: 60.0,
            y: 0.0,
            z: 0.5,
            yaw_deg: 0.0,
            given: false,
        }
    }
}

/// How far a body went from `a` to `b` along `yaw_deg`, m.
fn along_yaw(yaw_deg: f64, a: (f64, f64), b: (f64, f64)) -> f64 {
    let (s, c) = yaw_deg.to_radians().sin_cos();
    (b.0 - a.0) * c + (b.1 - a.1) * s
}

/// A failed tracked spawn, naming the spot, where it came from, and the way out.
fn tracked_spawn_error(spot: &TrackedSpot, err: &str) -> String {
    let at = format!(
        "({:.1}, {:.1}, {:.1}), yaw {:.1}",
        spot.x, spot.y, spot.z, spot.yaw_deg
    );
    if spot.given {
        format!("at --tracked {at}: {err}; give --tracked X,Y,Z,YAW_DEG at an open lane")
    } else {
        format!(
            "at {at} from the map origin (the default): {err}; give --tracked X,Y,Z,YAW_DEG at \
             an open lane of this map (docs/world-server.md lists one per town)"
        )
    }
}

fn conformance(
    endpoint: &str,
    map: Option<String>,
    slope: Option<[f64; 5]>,
    tracked: TrackedSpot,
) -> ExitCode {
    let mut r = Report {
        passed: 0,
        failed: 0,
    };
    let mut c = match Client::connect(endpoint) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("{endpoint}: {e}");
            return ExitCode::from(1);
        }
    };
    println!("World protocol {PROTOCOL_VERSION} conformance of {endpoint}");

    // --- Hello and the lease ------------------------------------------------------------
    let probe = match c.hello(true, TIMEOUT) {
        Ok(h) => h,
        Err(e) => {
            println!("  FAIL  hello: {e}");
            return ExitCode::from(1);
        }
    };
    println!("  {}", describe(&probe));
    if let Some(owner) = &probe.owner {
        println!(
            "  FAIL  the server is owned by {}: stop that bridge first (a conformance run moves \
             bodies in the world)",
            world_client::describe(owner)
        );
        return ExitCode::from(1);
    }
    let caps: BTreeSet<i32> = probe.capabilities.iter().copied().collect();
    let has = |c: wire::Capability| caps.contains(&(c as i32));
    r.check(
        "a wrong protocol version is refused",
        match c.call(
            Q::Hello(wire::Hello {
                protocol_version: PROTOCOL_VERSION + 1,
                probe: true,
            }),
            TIMEOUT,
        ) {
            Err(CallError::Refused { .. }) => Ok(String::new()),
            other => Err(format!("answered {other:?}")),
        },
    );
    r.check(
        "a request before hello is refused",
        match c.call(Q::Step(wire::Step::default()), TIMEOUT) {
            Err(CallError::Refused { error, .. }) => Ok(error),
            other => Err(format!("answered {other:?}")),
        },
    );
    let owned = c.hello(false, TIMEOUT);
    r.check(
        "hello takes ownership",
        match &owned {
            Ok(h) if h.owner.as_ref() == Some(c.id()) => Ok(String::new()),
            Ok(h) => Err(format!("owner is {:?}", h.owner)),
            Err(e) => Err(e.to_string()),
        },
    );
    if owned.is_err() {
        return ExitCode::from(1);
    }
    let instance = owned
        .as_ref()
        .map(|h| h.instance.clone())
        .unwrap_or_default();
    let mut other = Client::connect_as(
        endpoint,
        wire::ClientId {
            host: "scensim-world-check-elsewhere".into(),
            pid: 4242,
            start_time: 1,
        },
    )
    .expect("connect");
    r.check(
        "a second bridge is refused while the owner lives",
        match other.hello(false, TIMEOUT) {
            Err(CallError::Refused { error, .. }) if error.contains("owned by") => Ok(error),
            other => Err(format!("answered {other:?}")),
        },
    );
    r.check(
        "a second bridge's requests are refused",
        match other.call(Q::Step(wire::Step::default()), TIMEOUT) {
            Err(CallError::Refused { .. }) => Ok(String::new()),
            other => Err(format!("answered {other:?}")),
        },
    );
    r.check(
        "a probe changes nothing",
        match other.hello(true, TIMEOUT) {
            Ok(h) if h.owner.as_ref() == Some(c.id()) && h.instance == instance => {
                Ok(String::new())
            }
            other => Err(format!("answered {other:?}")),
        },
    );

    // --- The core -----------------------------------------------------------------------
    if !owned.as_ref().is_ok_and(|h| h.ready) {
        let mut ready = false;
        for _ in 0..30 {
            if c.hello(false, TIMEOUT).is_ok_and(|h| h.ready) {
                ready = true;
                break;
            }
            std::thread::sleep(Duration::from_secs(2));
        }
        if !ready {
            r.check(
                "the server becomes ready",
                Err("not ready after 60 s".into()),
            );
            return finish(c, r);
        }
    }
    let max_dt = owned.as_ref().map(|h| h.max_physics_dt).unwrap_or(0.0);
    let steps = if max_dt > 0.0 {
        let n = ((STEP / max_dt) - 1e-9).ceil().max(1.0) as u32;
        (n, STEP / f64::from(n))
    } else {
        (1, STEP)
    };
    let (map_path, map_dir) = match &map {
        Some(m) if m.ends_with(".osm") => (
            m.clone(),
            std::path::Path::new(m)
                .parent()
                .map(|p| p.to_string_lossy().into_owned())
                .unwrap_or_default(),
        ),
        Some(m) => (format!("{m}/lanelet2_map.osm"), m.clone()),
        None => (String::new(), String::new()),
    };
    // The map's signal table, handed over at the load as a bridge would: the lamps the
    // signals check reads back.
    let signals = if has(wire::Capability::Signals) && !map_dir.is_empty() {
        match signal_table(std::path::Path::new(&map_dir)) {
            Ok(s) => s,
            Err(e) => {
                r.check("read the map's signal table", Err(e));
                Vec::new()
            }
        }
    } else {
        Vec::new()
    };
    // The world a bridge would load for the map on this server (issue 210: without it, an
    // Isaac server stood on its flat ground plane and refused the map's lamps).
    let server = owned
        .as_ref()
        .map(|h| h.simulator_name.clone())
        .unwrap_or_default();
    let world = if map_path.is_empty() || server.is_empty() {
        world_file::WorldFile::default()
    } else {
        match world_file::WorldFile::for_map(&server, &map_path) {
            Ok((w, _)) => w,
            Err(e) => {
                r.check("read the map's world file", Err(format!("{e:#}")));
                world_file::WorldFile::default()
            }
        }
    };
    let load_world = load_request(&map_path, &map_dir, &world, &signals);
    let load = || Q::LoadWorld(load_world.clone());
    let (t0, episode0) = match call(&mut c, load(), LOAD_TIMEOUT) {
        Ok(wire::Reply {
            reply: Some(wire::reply::Reply::LoadWorld(l)),
            ..
        }) => {
            r.check(
                "load a world",
                Ok(format!(
                    "time {:.3} s, episode {}",
                    l.sim_time_ns as f64 / 1e9,
                    l.episode_id
                )),
            );
            // Roadmap 051: sim_time_ns = nanos(elapsed) + BASE_NS, and a load names its
            // episode.
            r.check(
                "the time is past BASE_NS and the episode named",
                if l.sim_time_ns >= scensim_core::sim_time::BASE_NS && l.episode_id != 0 {
                    Ok(String::new())
                } else {
                    Err(format!(
                        "time {} ns, episode {}",
                        l.sim_time_ns, l.episode_id
                    ))
                },
            );
            r.check(
                "the run's seed is applied and reported",
                seed_check(CONFORMANCE_SEED, &l),
            );
            (l.sim_time_ns, l.episode_id)
        }
        Ok(other) => {
            r.check("load a world", Err(format!("answered {other:?}")));
            return finish(c, r);
        }
        Err(e) => {
            r.check("load a world", Err(e));
            return finish(c, r);
        }
    };
    // Where to put bodies: the map origin's surroundings are not drivable everywhere, so
    // only relative motion is checked.
    let (x0, y0, z0) = (0.0, 0.0, 0.5);
    // With --slope the ego goes, level, onto the given slope (the absolute sign check below).
    let ego_at = match slope {
        Some([x, y, z, yaw_deg, _]) => {
            let (qx, qy, qz, qw) =
                coordinate_conversion::euler_to_quaternion(0.0, 0.0, yaw_deg.to_radians());
            let mut p = pose(x, y, z);
            p.orientation = Some(wire::Quat {
                x: qx,
                y: qy,
                z: qz,
                w: qw,
            });
            p
        }
        None => pose(x0, y0, z0),
    };
    let ego = match spawn(
        &mut c,
        "conformance_ego",
        wire::Kind::Ego,
        wire::Motion::External,
        ego_at,
    ) {
        Ok(s) => {
            r.check(
                "spawn the ego",
                Ok(format!(
                    "handle {}, {}",
                    s.handle,
                    s.body.map(|b| b.model).unwrap_or_default()
                )),
            );
            Some(s.handle)
        }
        Err(e) => {
            r.check("spawn the ego", Err(e));
            None
        }
    };
    let npc = spawn(
        &mut c,
        "conformance_npc",
        wire::Kind::Vehicle,
        wire::Motion::Kinematic,
        pose(x0 + 20.0, y0, z0),
    );
    r.check(
        "spawn a kinematic vehicle",
        npc.as_ref()
            .map(|s| format!("handle {}", s.handle))
            .map_err(Clone::clone),
    );
    r.check(
        "a second entity of one name is refused",
        match spawn(
            &mut c,
            "conformance_npc",
            wire::Kind::Vehicle,
            wire::Motion::Kinematic,
            pose(x0 + 40.0, y0, z0),
        ) {
            Err(e) if e.contains("refused") => Ok(e),
            other => Err(format!("answered {other:?}")),
        },
    );
    let mut last_ns = t0;
    if let Ok(npc) = &npc {
        let h = npc.handle;
        let mut moved = Vec::new();
        let mut times_ok = true;
        let mut failure = None;
        for k in 1..=5 {
            let mut poses = vec![wire::EntityPose {
                handle: h,
                pose: Some(pose(x0 + 20.0 + f64::from(k), y0, z0)),
                ..Default::default()
            }];
            if let Some(e) = ego {
                poses.push(wire::EntityPose {
                    handle: e,
                    ..Default::default()
                });
            }
            match frame(&mut c, poses, steps) {
                Ok((_, s)) => {
                    let ns = if s.sim_time_ns != 0 {
                        s.sim_time_ns
                    } else {
                        (s.sim_time * 1e9).round() as i64
                    };
                    times_ok &= ns > last_ns;
                    last_ns = ns;
                    moved.push(state_x(&s, h));
                }
                Err(e) => {
                    failure = Some(e);
                    break;
                }
            }
        }
        r.check(
            "five frames of Apply and Step",
            failure.map_or(Ok(String::new()), Err),
        );
        r.check(
            "time advances every step",
            if times_ok {
                Ok(format!("{:.3} s", last_ns as f64 / 1e9))
            } else {
                Err("it did not".into())
            },
        );
        let xs: Vec<f64> = moved.iter().flatten().copied().collect();
        r.check(
            "a kinematic body goes where it is posed",
            match xs.as_slice() {
                [first, .., last] if (last - first - 4.0).abs() < 0.5 => {
                    Ok(format!("{:.2} m in 4 frames", last - first))
                }
                [] => Err("no state for it in the step replies".into()),
                other => Err(format!("its x went {other:?}")),
            },
        );
        // The orientation convention (ROS REP-103, ENU): pose the body nose up and tilted,
        // read it back. A server that converts frames at its edge must give the same
        // quaternion back; a sign slip in pitch or roll shows here as a 20 or 10 deg miss.
        let (roll, pitch, yaw) = (5f64.to_radians(), (-10f64).to_radians(), 30f64.to_radians());
        let (qx, qy, qz, qw) = coordinate_conversion::euler_to_quaternion(roll, pitch, yaw);
        let mut tilted = pose(x0 + 30.0, y0, z0 + 1.0);
        tilted.orientation = Some(wire::Quat {
            x: qx,
            y: qy,
            z: qz,
            w: qw,
        });
        let mut poses = vec![wire::EntityPose {
            handle: h,
            pose: Some(tilted),
            ..Default::default()
        }];
        if let Some(e) = ego {
            poses.push(wire::EntityPose {
                handle: e,
                ..Default::default()
            });
        }
        r.check(
            "a pose's orientation reads back as posed (roll +5, pitch -10 = nose up, yaw 30 deg)",
            match frame(&mut c, poses, steps) {
                Err(e) => Err(e),
                Ok((_, s)) => match s
                    .states
                    .iter()
                    .find(|e| e.handle == h)
                    .and_then(|e| e.pose.as_ref())
                    .and_then(|p| p.orientation.as_ref())
                {
                    None => Err("no orientation for it in the step reply".into()),
                    Some(q) => {
                        let dot = (q.x * qx + q.y * qy + q.z * qz + q.w * qw).abs().min(1.0);
                        let miss = (2.0 * dot.acos()).to_degrees();
                        let (r2, p2, y2) =
                            coordinate_conversion::quaternion_to_euler(q.x, q.y, q.z, q.w);
                        let got = format!(
                            "read back roll {:.1}, pitch {:.1}, yaw {:.1} deg",
                            r2.to_degrees(),
                            p2.to_degrees(),
                            y2.to_degrees()
                        );
                        if miss < 1.0 {
                            Ok(format!("{got} ({miss:.2} deg off)"))
                        } else {
                            Err(format!("{got}: {miss:.1} deg off"))
                        }
                    }
                },
            },
        );
        match (slope, ego) {
            (None, _) => r.skip(
                "the ego settles with the road's pitch sign",
                "no --slope (a known slope of the map)",
            ),
            (Some(_), None) => r.skip("the ego settles with the road's pitch sign", "no ego"),
            (Some([.., road_deg]), Some(e)) => {
                let mut last = None;
                let mut failure = None;
                for _ in 0..60 {
                    let poses = vec![wire::EntityPose {
                        handle: e,
                        ..Default::default()
                    }];
                    match frame(&mut c, poses, steps) {
                        Ok((_, s)) => {
                            last = s
                                .states
                                .iter()
                                .find(|st| st.handle == e)
                                .and_then(|st| st.pose.as_ref())
                                .and_then(|p| p.orientation.as_ref())
                                .map(|q| {
                                    coordinate_conversion::quaternion_to_euler(q.x, q.y, q.z, q.w)
                                        .1
                                        .to_degrees()
                                })
                        }
                        Err(e) => {
                            failure = Some(e);
                            break;
                        }
                    }
                }
                r.check(
                    "the ego settles with the road's pitch sign (--slope)",
                    match (failure, last) {
                        (Some(e), _) => Err(e),
                        (None, None) => {
                            Err("no orientation for the ego in the step replies".into())
                        }
                        (None, Some(p))
                            if p.signum() == road_deg.signum() && (p - road_deg).abs() < 3.0 =>
                        {
                            Ok(format!(
                                "pitch {p:.1} deg after 3 s, the road {road_deg:.1}"
                            ))
                        }
                        (None, Some(p)) => Err(format!(
                            "pitch {p:.1} deg after 3 s, the road {road_deg:.1}: the server's \
                             pitch is not ROS's (positive nose down)"
                        )),
                    },
                );
            }
        }
    }
    r.check(
        "despawning an unknown handle is refused",
        match call(
            &mut c,
            Q::Despawn(wire::Despawn { handle: 999_999 }),
            TIMEOUT,
        ) {
            Err(e) if e.contains("refused") => Ok(String::new()),
            other => Err(format!("answered {other:?}")),
        },
    );

    // --- Capabilities --------------------------------------------------------------------
    let tracked_kind = if has(wire::Capability::TracksTargets) {
        Some("TRACKS_TARGETS")
    } else if has(wire::Capability::TrackedMotion) {
        Some("TRACKED_MOTION")
    } else {
        None
    };
    match tracked_kind {
        None => r.skip(
            "tracked motion",
            "neither TRACKED_MOTION nor TRACKS_TARGETS",
        ),
        Some(how) => {
            match spawn(
                &mut c,
                "conformance_tracked",
                wire::Kind::Vehicle,
                wire::Motion::Tracked,
                yawed(tracked.x, tracked.y, tracked.z, tracked.yaw_deg),
            ) {
                Err(e) => r.check(
                    &format!("spawn a tracked body ({how})"),
                    Err(tracked_spawn_error(&tracked, &e)),
                ),
                Ok(s) => {
                    let mut xs = Vec::new();
                    let mut failure = None;
                    let (sy, cy) = tracked.yaw_deg.to_radians().sin_cos();
                    // the twist is the body's own (x forward), as SSv2 reports it
                    for k in 1..=20 {
                        let d = 5.0 * STEP * f64::from(k);
                        let p = if how == "TRACKS_TARGETS" {
                            wire::EntityPose {
                                handle: s.handle,
                                pose: Some(yawed(
                                    tracked.x + d * cy,
                                    tracked.y + d * sy,
                                    tracked.z,
                                    tracked.yaw_deg,
                                )),
                                ssv2_twist: Some(wire::Twist {
                                    linear: v3(5.0, 0.0, 0.0),
                                    angular: v3(0.0, 0.0, 0.0),
                                }),
                                ..Default::default()
                            }
                        } else {
                            wire::EntityPose {
                                handle: s.handle,
                                twist: Some(wire::Twist {
                                    linear: v3(5.0, 0.0, 0.0),
                                    angular: v3(0.0, 0.0, 0.0),
                                }),
                                ..Default::default()
                            }
                        };
                        match frame(&mut c, vec![p], steps) {
                            Ok((a, st)) => {
                                if how == "TRACKS_TARGETS"
                                    && k == 20
                                    && !a.tracking.iter().any(|t| t.handle == s.handle)
                                {
                                    failure = Some("no TrackingSample for it".to_string());
                                }
                                xs.push(state_xy(&st, s.handle));
                            }
                            Err(e) => {
                                failure = Some(e);
                                break;
                            }
                        }
                    }
                    let xs: Vec<(f64, f64)> = xs.into_iter().flatten().collect();
                    r.check(
                        &format!("a tracked body follows at 5 m/s ({how})"),
                        match (failure, xs.first(), xs.last()) {
                            (Some(e), _, _) => Err(e),
                            (None, Some(a), Some(b))
                                if along_yaw(tracked.yaw_deg, *a, *b) > 2.5 =>
                            {
                                Ok(format!(
                                    "{:.2} m along its yaw in {} frames",
                                    along_yaw(tracked.yaw_deg, *a, *b),
                                    xs.len() - 1
                                ))
                            }
                            (None, a, b) => Err(format!("it went from {a:?} to {b:?}")),
                        },
                    );
                    despawn_after(
                        &mut c,
                        &mut r,
                        &format!("a tracked body follows at 5 m/s ({how})"),
                        s.handle,
                        TIMEOUT * 5,
                    );
                }
            }
        }
    }
    if has(wire::Capability::TracksTargets) {
        tracked_start_stop(&mut c, &mut r, &tracked, steps);
    } else {
        r.skip("a tracked start and stop", "no TRACKS_TARGETS");
    }
    if has(wire::Capability::Signals) {
        r.check(
            "signal colours are taken (SIGNALS)",
            call(
                &mut c,
                Q::SetSignals(wire::SetSignals { states: vec![] }),
                TIMEOUT,
            )
            .map(|_| String::new()),
        );
        // A server can take every colour and show none: read the lamp back from the world.
        // An empty world's lamp, read first: the server says whether its default has it.
        let no_lamps = signals.first().and_then(|lamp| {
            let read = call(
                &mut c,
                Q::GetSignals(wire::GetSignals {
                    opendrive_ids: vec![lamp.opendrive_id.clone()],
                }),
                TIMEOUT,
            );
            no_lamps_reason(&world.world, &lamp.opendrive_id, &read)
        });
        match signals.first() {
            None => r.skip(
                "a lamp shows the colour it was set to",
                "no signal table (--map a map dir with traffic_lights.yaml)",
            ),
            Some(_) if no_lamps.is_some() => r.skip(
                "a lamp shows the colour it was set to",
                no_lamps.as_deref().unwrap_or_default(),
            ),
            Some(lamp) => {
                let od = lamp.opendrive_id.clone();
                let mut shown = Vec::new();
                let mut failure = None;
                for colour in [wire::Colour::Red, wire::Colour::Green] {
                    match set_and_read(&mut c, &od, colour, steps) {
                        Ok(got) if got == colour => shown.push(format!("{colour:?}")),
                        Ok(got) => {
                            failure = Some(format!("set {colour:?}, it shows {got:?}"));
                            break;
                        }
                        Err(e) => {
                            failure = Some(e);
                            break;
                        }
                    }
                }
                r.check(
                    "a lamp shows the colour it was set to",
                    match failure {
                        Some(e) => Err(format!("OpenDRIVE id {od}: {e}")),
                        None => Ok(format!("OpenDRIVE id {od}: {}", shown.join(", then "))),
                    },
                );
                r.check(
                    "a lamp the server does not have is refused",
                    match call(
                        &mut c,
                        Q::GetSignals(wire::GetSignals {
                            opendrive_ids: vec!["scensim-no-such-lamp".into()],
                        }),
                        TIMEOUT,
                    ) {
                        Err(e) if e.contains("refused") => Ok(String::new()),
                        other => Err(format!("answered {other:?}")),
                    },
                );
            }
        }
    } else {
        r.skip("signals", "no SIGNALS");
        r.check(
            "signals are refused without SIGNALS",
            match (
                call(&mut c, Q::SetSignals(wire::SetSignals::default()), TIMEOUT),
                call(&mut c, Q::GetSignals(wire::GetSignals::default()), TIMEOUT),
            ) {
                (Err(a), Err(b)) if a.contains("refused") && b.contains("refused") => {
                    Ok(String::new())
                }
                other => Err(format!("answered {other:?}")),
            },
        );
    }
    if has(wire::Capability::Weather) {
        // Simulator-neutral: read the weather, change one of its own parameters, read it back
        // (the names and presets are the server's), then put the original back.
        let get = |c: &mut _| match call(c, Q::GetWeather(wire::GetWeather {}), TIMEOUT * 5) {
            Ok(wire::Reply {
                reply: Some(wire::reply::Reply::Weather(w)),
                ..
            }) if w.success => w
                .weather
                .ok_or_else(|| "no weather in the reply".to_string()),
            other => Err(format!("get_weather answered {other:?}")),
        };
        let set = |c: &mut _, parameters: std::collections::HashMap<String, f64>| {
            call(
                c,
                Q::SetWeather(wire::SetWeather {
                    weather: Some(wire::Weather {
                        parameters,
                        use_parameters: true,
                        ..Default::default()
                    }),
                }),
                LOAD_TIMEOUT,
            )
        };
        let result = get(&mut c).and_then(|before| {
            let mut names: Vec<&String> = before.parameters.keys().collect();
            names.sort();
            let name = names
                .first()
                .map(|n| (*n).clone())
                .ok_or_else(|| "get_weather names no parameter".to_string())?;
            let changed = before.parameters[&name] + 1.0;
            set(&mut c, [(name.clone(), changed)].into_iter().collect())
                .map_err(|e| format!("set_weather: {e}"))?;
            let after = get(&mut c)?;
            set(&mut c, before.parameters.clone()).map_err(|e| format!("restoring: {e}"))?;
            match after.parameters.get(&name) {
                Some(v) if (v - changed).abs() <= 1e-3 * changed.abs().max(1.0) => {
                    Ok(format!("{name} {} -> {v}", before.parameters[&name]))
                }
                other => Err(format!("set {name} to {changed}, read back {other:?}")),
            }
        });
        r.check(
            "the weather is set and read back by parameter (WEATHER)",
            result,
        );
    } else {
        r.skip("weather", "no WEATHER");
    }
    if has(wire::Capability::RoadCondition) {
        let road = |f: f64, wetness: &str, props: &[(&str, &str)]| {
            Q::SetRoadCondition(wire::SetRoadCondition {
                road_condition: Some(wire::RoadCondition {
                    friction_scale_factor: f,
                    wetness: wetness.into(),
                    properties: props
                        .iter()
                        .map(|(k, v)| (k.to_string(), v.to_string()))
                        .collect(),
                }),
            })
        };
        let applied = has(wire::Capability::RoadConditionApplied);
        let zones = has(wire::Capability::RoadZones);
        r.check(
            "a world-wide road condition is taken (ROAD_CONDITION)",
            match call(&mut c, road(0.7, "wetWithPuddles", &[]), TIMEOUT * 5) {
                // ROAD_CONDITION_APPLIED (092 K9f-a, 086 C7): the road state read back
                Ok(reply) if applied => match reply.reply {
                    Some(wire::reply::Reply::RoadCondition(a))
                        if (a.friction_scale_factor - 0.7).abs() < 1e-5
                            && a.wetness == "wetWithPuddles"
                            && (zones || a.zones.is_empty()) =>
                    {
                        Ok(format!(
                            "read back {} {}",
                            a.friction_scale_factor, a.wetness
                        ))
                    }
                    other => Err(format!(
                        "ROAD_CONDITION_APPLIED, but the reply is {other:?}"
                    )),
                },
                Ok(reply) => match reply.reply {
                    None => Ok(String::new()),
                    other => Err(format!("no ROAD_CONDITION_APPLIED, but a reply {other:?}")),
                },
                Err(e) => Err(e),
            },
        );
        if applied && has(wire::Capability::SurfaceMapApplied) {
            r.check(
                "a condition naming no map reads back no map (SURFACE_MAP_APPLIED)",
                match call(&mut c, road(1.0, "dry", &[]), TIMEOUT * 5).map(|x| x.reply) {
                    Ok(Some(wire::reply::Reply::RoadCondition(a))) => surface_map_unnamed(&a),
                    other => Err(format!("SURFACE_MAP_APPLIED, but the reply is {other:?}")),
                },
            );
        }
        if applied {
            // every wetness level at scale 1, and 0.8 at wetWithPuddles: read back, not echoed
            // (086 C7's acceptance)
            let levels = [
                (1.0, "dry"),
                (1.0, "moist"),
                (1.0, "wetWithPuddles"),
                (1.0, "lowFlooded"),
                (1.0, "highFlooded"),
                (0.8, "wetWithPuddles"),
            ];
            let mut bad = Vec::new();
            let mut seen = Vec::new();
            for (f, w) in levels {
                match call(&mut c, road(f, w, &[]), TIMEOUT * 5).map(|x| x.reply) {
                    Ok(Some(wire::reply::Reply::RoadCondition(a)))
                        if (a.friction_scale_factor - f).abs() < 1e-5 && a.wetness == w =>
                    {
                        seen.push(format!("{w} {:.6}", a.friction_scale_factor))
                    }
                    other => bad.push(format!("{f} {w}: {other:?}")),
                }
            }
            r.check(
                "every wetness level is read back (ROAD_CONDITION_APPLIED)",
                if bad.is_empty() {
                    Ok(seen.join(", "))
                } else {
                    Err(bad.join("; "))
                },
            );
        }
        r.check(
            "a zone the map does not have is refused, by name (ROAD_CONDITION)",
            match call(
                &mut c,
                road(
                    1.0,
                    "dry",
                    &[("scensim.zone.scensim_check_no_such_zone.class", "ice")],
                ),
                TIMEOUT * 5,
            ) {
                Err(e) if e.contains("scensim_check_no_such_zone") => Ok(String::new()),
                other => Err(format!("answered {other:?}")),
            },
        );
        r.check(
            "the default road condition is taken (ROAD_CONDITION)",
            call(&mut c, road(1.0, "dry", &[]), TIMEOUT * 5).map(|_| String::new()),
        );
        if applied && has(wire::Capability::ReadbackAfterStep) {
            // scensim issue 161: the step after the send carries its read-back, after the tick
            r.check(
                "the step after a road condition carries its read-back (READBACK_AFTER_STEP)",
                match one_step(&mut c).map(|s| s.road_condition_applied) {
                    Ok(Some(a))
                        if (a.friction_scale_factor - 1.0).abs() < 1e-5 && a.wetness == "dry" =>
                    {
                        Ok(format!(
                            "read back {} {}",
                            a.friction_scale_factor, a.wetness
                        ))
                    }
                    Ok(other) => Err(format!(
                        "READBACK_AFTER_STEP, but the step's road_condition_applied is {other:?}"
                    )),
                    Err(e) => Err(e),
                },
            );
        }
    } else {
        r.skip("road condition", "no ROAD_CONDITION");
    }
    r.check(
        "the road capabilities come with what they need",
        road_capabilities(has),
    );
    if has(wire::Capability::Environment) {
        use wire::scenario_weather as sw;
        // A clear noon with no fog and no rain: what every server can show.
        let clear = wire::SetEnvironment {
            weather: Some(wire::ScenarioWeather {
                cloud_cover: Some(sw::CloudCover { oktas: 0 }),
                fog: Some(sw::Fog {
                    visual_range: 100_000.0,
                }),
                precipitation: Some(sw::Precipitation {
                    r#type: sw::PrecipitationType::Dry as i32,
                    intensity: 0.0,
                }),
                ..Default::default()
            }),
            time_of_day: Some(wire::TimeOfDay {
                hours: 12.0,
                day_of_year: 172,
                animation: false,
                date_time: "2026-06-21T12:00:00".into(),
            }),
        };
        r.check(
            "a clear noon is taken (ENVIRONMENT)",
            call(&mut c, Q::SetEnvironment(clear.clone()), TIMEOUT * 5).map(|_| String::new()),
        );
        // scensim issue 161: a value out of range is refused by name and unit (092 K9e's 60,
        // meant as degrees, sent as an elevation in radians)
        let k9e = wire::SetEnvironment {
            weather: Some(wire::ScenarioWeather {
                sun: Some(sw::Sun {
                    azimuth: 0.0,
                    elevation: 60.0,
                    illuminance: 0.0,
                }),
                ..Default::default()
            }),
            time_of_day: None,
        };
        r.check(
            "an elevation of 60 rad is refused, saying rad (ENVIRONMENT)",
            match call(&mut c, Q::SetEnvironment(k9e), TIMEOUT * 5) {
                Err(e) if e.contains("sun_elevation 60 rad") => Ok(String::new()),
                other => Err(format!("answered {other:?}")),
            },
        );
        if has(wire::Capability::EnvironmentApplied) && has(wire::Capability::ReadbackAfterStep) {
            let fog = wire::SetEnvironment {
                weather: Some(wire::ScenarioWeather {
                    fog: Some(sw::Fog {
                        visual_range: 500.0,
                    }),
                    ..Default::default()
                }),
                time_of_day: None,
            };
            r.check(
                "the step after a SetEnvironment carries its read-back (READBACK_AFTER_STEP)",
                match call(&mut c, Q::SetEnvironment(fog), TIMEOUT * 5)
                    .and_then(|_| one_step(&mut c))
                    .map(|s| s.environment_applied.and_then(|w| w.fog))
                {
                    Ok(Some(f)) if (f.visual_range - 500.0).abs() < 1.0 => {
                        Ok(format!("fog read back {} m", f.visual_range))
                    }
                    Ok(other) => Err(format!(
                        "READBACK_AFTER_STEP, but the step's environment_applied fog is {other:?}"
                    )),
                    Err(e) => Err(e),
                },
            );
            let _ = call(&mut c, Q::SetEnvironment(clear), TIMEOUT * 5);
        }
    } else {
        r.skip("weather and time of day", "no ENVIRONMENT");
    }
    if has(wire::Capability::Autopilot) {
        r.skip("autopilot", "needs a road; the scenario suite checks it");
    }
    initial_speed_cases(
        &mut c,
        &mut r,
        has(wire::Capability::InitialSpeed),
        ego,
        ego_at,
        steps,
    );
    door_cases(&mut c, &mut r, has(wire::Capability::Doors), ego, ego_at);

    // --- The world again, and the end ---------------------------------------------------------
    match call(&mut c, load(), LOAD_TIMEOUT) {
        Ok(wire::Reply {
            reply: Some(wire::reply::Reply::LoadWorld(l)),
            ..
        }) => r.check(
            // The same world again is the same episode, and its time goes on; another
            // episode may start its time again (roadmap 051).
            "the same world again: the same episode, time going on",
            if l.episode_id == episode0 && l.sim_time_ns >= last_ns {
                Ok(String::new())
            } else {
                Err(format!(
                    "episode {} after {episode0}, time {} after {last_ns}",
                    l.episode_id, l.sim_time_ns
                ))
            },
        ),
        other => r.check("load the world again", Err(format!("{other:?}"))),
    }
    finish(c, r)
}

/// The tracked start-and-stop case (scensim issue 246, `start_stop`), under TRACKS_TARGETS: a
/// body spawned at the tracked spot, held still by SSv2 for `HELD_FRAMES` (no twist, NPC logic
/// not started), then driven as SSv2 drives a lead car: its Init speed on the logic start's
/// frame with the pose not yet moved, a cruise, a 4 m/s2 stop, and standing. Its measured speed
/// is within `SPEED_TOL` of SSv2's on every frame from the logic start, and its pose within
/// `POSE_TOL` of SSv2's (as distances from where it stood when held, along and across the
/// heading): a follower reading its measured velocity sees what SSv2 says.
fn tracked_start_stop(c: &mut Client, r: &mut Report, spot: &TrackedSpot, steps: (u32, f64)) {
    use start_stop::{profile, verdict, Seen, HELD_FRAMES};
    let what = "a tracked body starts, brakes and stops as SSv2 drives it (TRACKS_TARGETS)";
    let s = match spawn(
        c,
        "conformance_start_stop",
        wire::Kind::Vehicle,
        wire::Motion::Tracked,
        yawed(spot.x, spot.y, spot.z, spot.yaw_deg),
    ) {
        Err(e) => {
            r.check(what, Err(tracked_spawn_error(spot, &e)));
            return;
        }
        Ok(s) => s,
    };
    let (sy, cy) = spot.yaw_deg.to_radians().sin_cos();
    let at = |d: f64, twist: Option<f64>| wire::EntityPose {
        handle: s.handle,
        pose: Some(yawed(
            spot.x + d * cy,
            spot.y + d * sy,
            spot.z,
            spot.yaw_deg,
        )),
        ssv2_twist: twist.map(|v| wire::Twist {
            linear: v3(v, 0.0, 0.0),
            angular: v3(0.0, 0.0, 0.0),
        }),
        ..Default::default()
    };
    let result = (|| {
        let mut origin = None;
        for _ in 0..HELD_FRAMES {
            let (_, st) = frame_started(c, vec![at(0.0, None)], steps, false)?;
            origin = state_xy(&st, s.handle);
        }
        let (ox, oy) = origin.ok_or("the held body was not reported")?;
        let ssv2 = profile(STEP);
        let mut seen = Vec::with_capacity(ssv2.len());
        for &(v, x) in &ssv2 {
            let (_, st) = frame(c, vec![at(x, Some(v))], steps)?;
            let (speed, _, p, _) = state_motion(&st, s.handle)
                .ok_or_else(|| format!("frame {} not reported", seen.len()))?;
            let (dx, dy) = (p[0] - ox, p[1] - oy);
            seen.push(Seen {
                speed,
                along: dx * cy + dy * sy,
                across: -dx * sy + dy * cy,
            });
        }
        verdict(&ssv2, &seen)
    })();
    r.check(what, result);
    despawn_after(c, r, what, s.handle, TIMEOUT * 5);
}

/// The body's speed in a step reply (3D, m/s), its heading in the plane (deg, world frame), its
/// position, and its pitch (deg, ROS's sense: nose up is negative).
fn state_motion(s: &wire::StepReply, handle: u32) -> Option<(f64, f64, [f64; 3], f64)> {
    let e = s.states.iter().find(|e| e.handle == handle)?;
    let v = e.twist.as_ref().and_then(|t| t.linear)?;
    let pose = e.pose.as_ref()?;
    let p = pose.position?;
    let pitch = pose.orientation.as_ref().map_or(0.0, |q| {
        coordinate_conversion::quaternion_to_euler(q.x, q.y, q.z, q.w)
            .1
            .to_degrees()
    });
    let speed = (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
    Some((speed, v.y.atan2(v.x).to_degrees(), [p.x, p.y, p.z], pitch))
}

/// Frames between a SetInitialSpeed and the start, as SSv2 gives an ego that waits for its
/// engagement (seconds of them; 2 s here). A world may need them: CARLA's brakes take two to
/// let a parked car go, and its car drops 0.3 m onto its suspension after the spawn (0.35 s);
/// Isaac's PhysX suspension rings for 1.5 s after the check's 0.5 m drop, and its sticky tyres
/// catch a 1.25 cm sideways slide at 1.2 s (2026-11-29). The hold window ends the 2 s.
const PRE_START_FRAMES: usize = 40;

/// The last frames before the start, over which the pose must hold: the body has settled.
const HOLD_FRAMES: usize = 5;

/// What a car coasting with no command loses in 1 s on the flat, beyond the grade's share, at
/// most: CARLA 0.9.16 measured 0.05 m/s at 10 m/s (rolling and drag), Isaac 6.2's aib Model 3
/// 0.114 at 5 m/s and 0.146 at 10 (its road load; 2026-11-29). 0.2 holds both.
const COAST_LOSS_1S: f64 = 0.2;

/// The speed, m/s, a car started at `v` may read after 1 s with no command: v less the grade's
/// share, less at most `COAST_LOSS_1S`, plus 0.05.
fn coast_bounds(v: f64, grade_share: f64) -> (f64, f64) {
    (v - grade_share - COAST_LOSS_1S, v - grade_share + 0.05)
}

/// `INITIAL_SPEED` (scensim issue 204), on a fresh ego for each of 5 and 10 m/s, spawned where
/// the check's ego was (on `--slope`'s slope when given): one frame after the spawn (SSv2's
/// first update), then SetInitialSpeed, then `PRE_START_FRAMES` frames before SSv2's NPC logic
/// starts, over the last `HOLD_FRAMES` of which it is at rest and its pose holds within 1 cm (it
/// has settled from its spawn by then); on the start frame it is at v
/// within 0.05 m/s along its heading (2 deg), less the grade's g sin(pitch) over that frame;
/// after 1 s with no command it is at v less the grade's share and at most `COAST_LOSS_1S`.
/// The grade is the body's own pitch: as it stood settled before the start for the start frame
/// (on its suspension, steeper than the road: 4.7 deg on Town03's 3.3 deg spawn), and frame by
/// frame over the second after it, since a hill need not be one slope. A late or posed initial speed is refused.
/// Without the capability, the request is refused by name. The check's ego is replaced for it.
fn initial_speed_cases(
    c: &mut Client,
    r: &mut Report,
    offered: bool,
    ego: Option<u32>,
    at: wire::Pose,
    steps: (u32, f64),
) {
    let set = |c: &mut Client, handle: u32, speed: f64| {
        call(
            c,
            Q::SetInitialSpeed(wire::SetInitialSpeed { handle, speed }),
            TIMEOUT,
        )
    };
    if !offered {
        r.check(
            "an initial speed is refused without INITIAL_SPEED",
            match ego.map(|e| set(c, e, 5.0)) {
                Some(Err(e)) if e.contains("not offered") => Ok(String::new()),
                None => Ok("no ego".into()),
                other => Err(format!("answered {other:?}")),
            },
        );
        r.skip("an ego given a start speed", "no INITIAL_SPEED");
        return;
    }
    if let Some(e) = ego {
        despawn_after(
            c,
            r,
            "the check's ego, before the INITIAL_SPEED cases",
            e,
            TIMEOUT,
        );
    }
    let heading = at.orientation.as_ref().map_or(0.0, |q| {
        coordinate_conversion::quaternion_to_euler(q.x, q.y, q.z, q.w)
            .2
            .to_degrees()
    });
    let frame_s = f64::from(steps.0) * steps.1;
    let second = (1.0 / frame_s).round().max(1.0) as usize;
    let only = |h| {
        vec![wire::EntityPose {
            handle: h,
            ..Default::default()
        }]
    };
    for v in [5.0, 10.0] {
        let what = format!("an ego given {v} m/s is at it on the start frame (INITIAL_SPEED)");
        let name = format!("conformance_ego_v{v}");
        let e = match spawn(c, &name, wire::Kind::Ego, wire::Motion::External, at) {
            Ok(s) => s.handle,
            Err(e) => {
                r.check(&what, Err(e));
                continue;
            }
        };
        let _ = frame_started(c, only(e), steps, false);
        if let Err(err) = set(c, e, v) {
            r.check(&what, with_despawn(Err(err), despawn(c, e, TIMEOUT)));
            continue;
        }
        let mut before = Vec::new();
        let mut failure = None;
        for _ in 0..PRE_START_FRAMES {
            match frame_started(c, only(e), steps, false) {
                Ok((_, s)) => before.push(state_motion(&s, e)),
                Err(err) => {
                    failure = Some(err);
                    break;
                }
            }
        }
        r.check(
            &format!(
                "an ego given {v} m/s stays at rest, its pose within 1 cm, before SSv2's NPC \
                 logic starts"
            ),
            match (
                failure,
                before.get(PRE_START_FRAMES - HOLD_FRAMES),
                before.last(),
            ) {
                (Some(err), ..) => Err(err),
                (None, Some(Some((_, _, p0, _))), Some(Some((vl, _, p1, _)))) => {
                    let drift = ((p1[0] - p0[0]).powi(2)
                        + (p1[1] - p0[1]).powi(2)
                        + (p1[2] - p0[2]).powi(2))
                    .sqrt();
                    let fastest = before[PRE_START_FRAMES - HOLD_FRAMES..]
                        .iter()
                        .flatten()
                        .map(|(x, ..)| *x)
                        .fold(*vl, f64::max);
                    if fastest > 0.05 || drift > 0.01 {
                        Err(format!(
                            "{fastest:.3} m/s at most, the pose moved {drift:.4} m over the \
                             last {HOLD_FRAMES} of {PRE_START_FRAMES} frames before the start"
                        ))
                    } else {
                        Ok(format!(
                            "{drift:.4} m over the last {HOLD_FRAMES} of {PRE_START_FRAMES} frames"
                        ))
                    }
                }
                _ => Err("no velocity or pose for it in the step replies".into()),
            },
        );
        // ROS's pitch: nose up is negative, so an uphill start loses g sin(-pitch) per s
        let grade_loss = before
            .last()
            .copied()
            .flatten()
            .map_or(0.0, |(.., pitch)| 9.81 * (-pitch).to_radians().sin());
        let want = v - grade_loss * frame_s;
        let first = frame(c, only(e), steps).map(|(_, s)| state_motion(&s, e));
        r.check(
            &what,
            match first {
                Err(err) => Err(err),
                Ok(None) => Err("no velocity for it in the step reply".into()),
                Ok(Some((got, yaw, ..))) => {
                    let off = ((yaw - heading + 540.0) % 360.0) - 180.0;
                    if (got - want).abs() <= 0.05 && off.abs() <= 2.0 {
                        Ok(format!("{got:.3} m/s, {off:.2} deg off its heading"))
                    } else {
                        Err(format!(
                            "{got:.3} m/s, {off:.2} deg off its heading: want {want:.3} (the \
                             grade's share {:.3}) within 0.05 m/s and 2 deg",
                            v - want
                        ))
                    }
                }
            },
        );
        r.check(
            &format!("an initial speed after the start is refused ({v} m/s ego)"),
            match set(c, e, v) {
                Err(err) if err.contains("after its start") => Ok(String::new()),
                other => Err(format!("answered {other:?}")),
            },
        );
        let mut last = None;
        let mut failure = None;
        let mut trail = Vec::new();
        // the grade's share over the second, frame by frame from the body's own pitch: a hill
        // need not be one slope (Town03's steepens from 4.7 to 6.6 deg over 5 m)
        let mut grade_share = grade_loss * frame_s;
        for _ in 1..second {
            match frame(c, only(e), steps) {
                Ok((_, s)) => {
                    last = state_motion(&s, e);
                    trail.push(last.map_or(f64::NAN, |(x, ..)| x));
                    if let Some((.., pitch)) = last {
                        grade_share += 9.81 * (-pitch).to_radians().sin() * frame_s;
                    }
                }
                Err(err) => {
                    failure = Some(err);
                    break;
                }
            }
        }
        let (lo, hi) = coast_bounds(v, grade_share);
        r.check(
            &format!("an ego given {v} m/s coasts on from it, not from rest, for 1 s"),
            match (failure, last) {
                (Some(err), _) => Err(err),
                (None, None) => Err("no velocity for it in the step replies".into()),
                (None, Some((got, ..))) if (lo..=hi).contains(&got) => Ok(format!(
                    "{got:.3} m/s after 1 s (the grade's share {grade_share:.3})"
                )),
                (None, Some((got, ..))) => Err(format!(
                    "{got:.3} m/s after 1 s with no command: want {lo:.3} to {hi:.3} m/s \
                     (frame by frame: {})",
                    trail
                        .iter()
                        .map(|x| format!("{x:.2}"))
                        .collect::<Vec<_>>()
                        .join(" ")
                )),
            },
        );
        despawn_after(
            c,
            r,
            &format!("an ego given {v} m/s coasts on from it, not from rest, for 1 s"),
            e,
            TIMEOUT,
        );
    }
    let mut kinematic_at = at;
    if let Some(p) = kinematic_at.position.as_mut() {
        p.y += 30.0;
    }
    r.check(
        "a kinematic body takes no initial speed (INITIAL_SPEED)",
        match spawn(
            c,
            "conformance_kinematic_v",
            wire::Kind::Vehicle,
            wire::Motion::Kinematic,
            kinematic_at,
        ) {
            Err(err) => Err(err),
            Ok(s) => {
                let got = set(c, s.handle, 5.0);
                let gone = despawn(c, s.handle, TIMEOUT);
                with_despawn(
                    match got {
                        Err(err) if err.contains("posed") => Ok(String::new()),
                        other => Err(format!("answered {other:?}")),
                    },
                    gone,
                )
            }
        },
    );
}

/// Despawn a case's body: its answer, which a caller must not discard (scensim #399).
fn despawn(c: &mut Client, handle: u32, timeout: Duration) -> Result<(), String> {
    call(c, Q::Despawn(wire::Despawn { handle }), timeout).map(|_| ())
}

/// A case's result with its body's Despawn (scensim #399): the case's own failure first; a
/// passing case whose Despawn failed fails, naming it. A Despawn left unanswered keeps the
/// server busy, and the cases after it would time out behind it and take the blame.
fn with_despawn(
    result: Result<String, String>,
    despawn: Result<(), String>,
) -> Result<String, String> {
    match (result, despawn) {
        (result, Ok(())) => result,
        (Ok(_), Err(e)) => Err(format!("its Despawn: {e}")),
        (Err(r), Err(e)) => Err(format!("{r}; its Despawn: {e}")),
    }
}

/// A body's Despawn after its case was reported: a failure is a check of its own, named after
/// the case (scensim #399).
fn despawn_after(c: &mut Client, r: &mut Report, case: &str, handle: u32, timeout: Duration) {
    if let Err(e) = with_despawn(Ok(String::new()), despawn(c, handle, timeout)) {
        r.check(&format!("{case}: its body is despawned"), Err(e));
    }
}

/// A `SetDoor` and its `DoorReply` (scensim #387).
fn set_door(
    c: &mut Client,
    handle: u32,
    door: wire::Door,
    open: bool,
) -> Result<(wire::DoorResult, String), String> {
    let reply = call(
        c,
        Q::SetDoor(wire::SetDoor {
            handle,
            door: door as i32,
            open,
        }),
        TIMEOUT,
    )?;
    door_of(reply)
}

fn door_of(reply: wire::Reply) -> Result<(wire::DoorResult, String), String> {
    match reply.reply {
        Some(wire::reply::Reply::Door(d)) if d.result() != wire::DoorResult::Unspecified => {
            Ok((d.result(), d.detail))
        }
        other => Err(format!(
            "answered with {other:?}, not a DoorReply with a result"
        )),
    }
}

fn expect_door(
    got: Result<(wire::DoorResult, String), String>,
    want: &[wire::DoorResult],
) -> Result<String, String> {
    match got {
        Ok((result, detail)) if want.contains(&result) => {
            Ok(format!("{}: {detail}", result.as_str_name()))
        }
        Ok((result, detail)) => Err(format!(
            "{} ({detail}), wanted {}",
            result.as_str_name(),
            want.iter()
                .map(|w| w.as_str_name())
                .collect::<Vec<_>>()
                .join(" or ")
        )),
        Err(e) => Err(e),
    }
}

/// `SetDoor` (scensim #387), answered by every server. Without `DOORS`: unsupported_simulator,
/// for the ego too. With it: unknown_entity for a handle that is none, and a kinematic vehicle's
/// FL door opened, 1 s of steps, then closed; a model without doors answers
/// unsupported_vehicle both times. Whether the door opened in the simulator is the server's own
/// test (the CARLA world server's live check), not this one's.
fn door_cases(c: &mut Client, r: &mut Report, offered: bool, ego: Option<u32>, at: wire::Pose) {
    use wire::DoorResult as D;
    r.check(
        "a SetDoor that names no door is refused",
        match call(
            c,
            Q::SetDoor(wire::SetDoor {
                handle: 999_999,
                door: wire::Door::Unspecified as i32,
                open: true,
            }),
            TIMEOUT,
        ) {
            Err(e) if e.contains("door") => Ok(e),
            other => Err(format!("answered {other:?}")),
        },
    );
    if !offered {
        r.check(
            "SetDoor without DOORS: unsupported_simulator",
            expect_door(
                set_door(c, 999_999, wire::Door::Fl, true),
                &[D::DoorUnsupportedSimulator],
            ),
        );
        if let Some(e) = ego {
            r.check(
                "SetDoor without DOORS, for the ego: unsupported_simulator",
                expect_door(
                    set_door(c, e, wire::Door::Fl, true),
                    &[D::DoorUnsupportedSimulator],
                ),
            );
        }
        return;
    }
    r.check(
        "SetDoor for an unknown handle: unknown_entity (DOORS)",
        expect_door(
            set_door(c, 999_999, wire::Door::Fl, true),
            &[D::DoorUnknownEntity],
        ),
    );
    let mut door_at = at;
    if let Some(p) = door_at.position.as_mut() {
        p.y += 40.0;
    }
    let car = match spawn(
        c,
        "conformance_door_car",
        wire::Kind::Vehicle,
        wire::Motion::Kinematic,
        door_at,
    ) {
        Ok(s) => s.handle,
        Err(e) => {
            r.check("spawn a vehicle for the door (DOORS)", Err(e));
            return;
        }
    };
    let opened = set_door(c, car, wire::Door::Fl, true);
    let applied = matches!(opened, Ok((D::DoorApplied, _)));
    r.check(
        "open a vehicle's FL door: applied, or unsupported_vehicle for a model without doors (DOORS)",
        expect_door(opened, &[D::DoorApplied, D::DoorUnsupportedVehicle]),
    );
    let mut stepped = Ok(());
    for _ in 0..20 {
        if let Err(e) = one_step(c) {
            stepped = Err(e);
            break;
        }
    }
    r.check(
        "1 s of steps with the door open (DOORS)",
        stepped.map(|()| String::new()),
    );
    r.check(
        "close it: as the open answered (DOORS)",
        expect_door(
            set_door(c, car, wire::Door::Fl, false),
            &[if applied {
                D::DoorApplied
            } else {
                D::DoorUnsupportedVehicle
            }],
        ),
    );
    despawn_after(c, r, "close it: as the open answered (DOORS)", car, TIMEOUT);
}

fn finish(mut c: Client, mut r: Report) -> ExitCode {
    let released = call(
        &mut c,
        Q::Release(wire::Release {}),
        Duration::from_secs(60),
    );
    r.check("release", released.map(|_| String::new()));
    r.check(
        "no owner after release",
        match c.hello(true, TIMEOUT) {
            Ok(h) if h.owner.is_none() => Ok(String::new()),
            other => Err(format!("{other:?}")),
        },
    );
    println!("{} passed, {} failed", r.passed, r.failed);
    if r.failed == 0 {
        ExitCode::SUCCESS
    } else {
        ExitCode::from(1)
    }
}

fn rtt(endpoint: &str, n: usize, gap: Duration) -> ExitCode {
    let mut client = match Client::connect(endpoint) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("{endpoint}: {e}");
            return ExitCode::from(1);
        }
    };
    let mut times = Vec::with_capacity(n);
    for _ in 0..n.max(1) {
        if !gap.is_zero() {
            std::thread::sleep(gap);
        }
        let started = Instant::now();
        if let Err(e) = client.hello(true, TIMEOUT) {
            eprintln!("{endpoint}: {e}");
            return ExitCode::from(1);
        }
        times.push(started.elapsed().as_secs_f64() * 1e6);
    }
    times.sort_by(f64::total_cmp);
    let at = |q: f64| times[((q * (times.len() - 1) as f64).round() as usize).min(times.len() - 1)];
    println!(
        "{} probe hellos to {endpoint}: round trip p50 {:.0} us, p95 {:.0} us, max {:.0} us",
        times.len(),
        at(0.5),
        at(0.95),
        at(1.0)
    );
    ExitCode::SUCCESS
}

/// 092 K9f-a, 086 C7: ROAD_ZONES needs ROAD_CONDITION_APPLIED, which needs ROAD_CONDITION;
/// scensim issue 161: READBACK_AFTER_STEP needs a read-back; scensim #30: SURFACE_MAP_APPLIED
/// needs ROAD_CONDITION_APPLIED.
fn road_capabilities(has: impl Fn(wire::Capability) -> bool) -> Result<String, String> {
    use wire::Capability as C;
    if has(C::RoadZones) && !has(C::RoadConditionApplied) {
        return Err("ROAD_ZONES without ROAD_CONDITION_APPLIED".into());
    }
    if has(C::SurfaceMapApplied) && !has(C::RoadConditionApplied) {
        return Err("SURFACE_MAP_APPLIED without ROAD_CONDITION_APPLIED".into());
    }
    if has(C::RoadConditionApplied) && !has(C::RoadCondition) {
        return Err("ROAD_CONDITION_APPLIED without ROAD_CONDITION".into());
    }
    if has(C::ReadbackAfterStep) && !has(C::EnvironmentApplied) && !has(C::RoadConditionApplied) {
        return Err(
            "READBACK_AFTER_STEP without ENVIRONMENT_APPLIED or ROAD_CONDITION_APPLIED".into(),
        );
    }
    Ok(String::new())
}

/// scensim #30: a condition that names no surface map leaves a SURFACE_MAP_APPLIED server on
/// its map's own surfaces, read back as "".
fn surface_map_unnamed(a: &wire::RoadConditionReply) -> Result<String, String> {
    if a.surface_map.is_empty() {
        Ok("no map named: \"\"".into())
    } else {
        Err(format!(
            "a condition naming no map read back surface_map {:?}, not \"\"",
            a.surface_map
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scensim_core::config::WorldConfig;

    /// scensim #399: a Despawn that timed out was ignored (`let _ = call(.. Despawn ..)`), so
    /// the server, still inside it, made the next cases time out behind it and they took the
    /// blame (two SetDoor cases, after a 9.63 s despawn of the kinematic case's body). Every
    /// Despawn's answer is checked and a failure names the case whose body it was.
    #[test]
    fn no_despawn_answer_is_discarded() {
        let src = include_str!("main.rs");
        let code = &src[..src.find("#[cfg(test)]").unwrap_or(src.len())];
        let squashed: String = code.split_whitespace().collect::<Vec<_>>().join(" ");
        assert!(
            !squashed.contains("let _ = call( c, Q::Despawn")
                && !squashed.contains("let _ = call(c, Q::Despawn")
                && !squashed.contains("let _ = call( &mut c, Q::Despawn"),
            "a Despawn's answer is discarded"
        );
    }

    /// A case's result with its body's Despawn: the case's own failure first; a passing case
    /// whose Despawn failed fails, naming the Despawn.
    #[test]
    fn a_case_fails_on_its_own_despawn() {
        let ok = || Ok::<String, String>("fine".into());
        assert_eq!(with_despawn(ok(), Ok(())), Ok("fine".into()));
        let e = with_despawn(ok(), Err("no answer within 2 s".into())).unwrap_err();
        assert!(
            e.contains("its Despawn") && e.contains("no answer within 2 s"),
            "{e}"
        );
        let e = with_despawn(Err("wrong".into()), Err("no answer within 2 s".into())).unwrap_err();
        assert!(e.starts_with("wrong") && e.contains("its Despawn"), "{e}");
        assert_eq!(
            with_despawn(Err("wrong".into()), Ok(())),
            Err("wrong".into())
        );
    }

    /// scensim #29: the conformance load carries a run seed, and the server reports the seed it
    /// applied. The run's seed wins over the server's config; a server that draws nothing at
    /// random says `none`; one that says nothing fails.
    #[test]
    fn the_load_carries_a_seed_and_the_reply_must_report_it() {
        let l = load_request("m.osm", "m", &world_file::WorldFile::default(), &[]);
        assert!(l.has_seed);
        assert_eq!(l.seed, CONFORMANCE_SEED);
        let reply = |seed: u64, source: &str| wire::LoadWorldReply {
            seed,
            seed_source: source.to_string(),
            ..Default::default()
        };
        assert!(seed_check(CONFORMANCE_SEED, &reply(CONFORMANCE_SEED, "run")).is_ok());
        assert!(seed_check(CONFORMANCE_SEED, &reply(0, "none")).is_ok());
        let wrong = seed_check(CONFORMANCE_SEED, &reply(CONFORMANCE_SEED + 1, "run"));
        assert!(wrong.unwrap_err().contains("applied"));
        let config = seed_check(CONFORMANCE_SEED, &reply(42, "config"));
        assert!(config.unwrap_err().contains("the run's seed"));
        let silent = seed_check(CONFORMANCE_SEED, &reply(0, ""));
        assert!(silent.unwrap_err().contains("does not report"));
        assert!(seed_check(CONFORMANCE_SEED, &reply(1, "dice")).is_err());
    }

    /// `--tracked X,Y,Z,YAW_DEG` (scensim issue 209): four numbers, or refused as `--slope` is;
    /// without it the spot is today's, (60, 0, 0.5) from the map origin, yaw 0.
    #[test]
    fn the_tracked_spot_is_given_or_the_default() {
        assert_eq!(
            parse_numbers("1, 2.5,0.3,-90", 4),
            Some(vec![1.0, 2.5, 0.3, -90.0])
        );
        assert_eq!(parse_numbers("1,2,3", 4), None);
        assert_eq!(parse_numbers("1,2,x,4", 4), None);
        assert_eq!(
            TrackedSpot::default(),
            TrackedSpot {
                x: 60.0,
                y: 0.0,
                z: 0.5,
                yaw_deg: 0.0,
                given: false
            }
        );
    }

    /// scensim #30: SURFACE_MAP_APPLIED needs ROAD_CONDITION_APPLIED, and a server declaring it
    /// reads back "" for a condition that names no map (it runs on its map's own surfaces).
    #[test]
    fn surface_map_applied_needs_the_road_read_back_and_reads_empty_without_a_map() {
        use wire::Capability as C;
        let caps = |c: &[C]| {
            let v = c.to_vec();
            move |x: C| v.contains(&x)
        };
        let full = [
            C::RoadCondition,
            C::RoadConditionApplied,
            C::SurfaceMapApplied,
        ];
        assert!(road_capabilities(caps(&full)).is_ok());
        let e = road_capabilities(caps(&[C::RoadCondition, C::SurfaceMapApplied])).unwrap_err();
        assert!(
            e.contains("SURFACE_MAP_APPLIED without ROAD_CONDITION_APPLIED"),
            "{e}"
        );
        let e = road_capabilities(caps(&[C::RoadZones])).unwrap_err();
        assert!(
            e.contains("ROAD_ZONES without ROAD_CONDITION_APPLIED"),
            "{e}"
        );
        assert!(road_capabilities(caps(&[])).is_ok());
        let reply = |m: &str| wire::RoadConditionReply {
            surface_map: m.into(),
            ..Default::default()
        };
        assert!(surface_map_unnamed(&reply("")).is_ok());
        let e = surface_map_unnamed(&reply("mud")).unwrap_err();
        assert!(e.contains("\"mud\""), "{e}");
    }

    /// The tracked body's motion is measured along its own yaw, so a yawed spot works.
    #[test]
    fn the_tracked_motion_is_measured_along_its_yaw() {
        assert!((along_yaw(0.0, (60.0, 0.0), (65.0, 0.0)) - 5.0).abs() < 1e-9);
        assert!((along_yaw(-90.0, (10.0, 20.0), (10.0, 15.0)) - 5.0).abs() < 1e-9);
        assert!((along_yaw(90.0, (10.0, 20.0), (10.0, 15.0)) + 5.0).abs() < 1e-9);
    }

    /// A failed spawn names the spot, where it came from, and the way out.
    #[test]
    fn a_failed_tracked_spawn_names_its_spot_and_the_option() {
        let d = tracked_spawn_error(&TrackedSpot::default(), "collided");
        assert!(
            d.contains("(60.0, 0.0, 0.5)") && d.contains("map origin") && d.contains("--tracked")
        );
        let g = TrackedSpot {
            x: 1.0,
            y: 2.0,
            z: 0.3,
            yaw_deg: 45.0,
            given: true,
        };
        let m = tracked_spawn_error(&g, "collided");
        assert!(
            m.contains("(1.0, 2.0, 0.3), yaw 45.0")
                && m.contains("--tracked")
                && m.contains("collided")
        );
    }

    /// The start-speed checks' bounds hold for both servers' own physics (scensim issue 204):
    /// a car settled from the check's 0.5 m spawn drop by the hold window (CARLA 0.35 s; Isaac's
    /// PhysX suspension rings until 1.5 s, its sticky tyres catching a sideways slide at 1.2 s),
    /// and each server's coast-down after 1 s (CARLA 4.979 and 9.948 m/s, Isaac 4.886 and 9.854
    /// from 5 and 10 m/s, 2026-11-29) within the coast bound.
    #[test]
    fn the_start_speed_bounds_hold_for_both_servers_physics() {
        let window_starts = (PRE_START_FRAMES - HOLD_FRAMES) as f64 * STEP;
        assert!(
            window_starts >= 1.5,
            "the hold window starts at {window_starts} s"
        );
        for (v, got) in [(5.0, 4.979), (10.0, 9.948), (5.0, 4.886), (10.0, 9.854)] {
            let (lo, hi) = coast_bounds(v, 0.0);
            assert!((lo..=hi).contains(&got), "{got} from {v}: {lo}..{hi}");
        }
        let (lo, _) = coast_bounds(10.0, 0.5);
        assert!(
            (lo - (10.0 - 0.5 - COAST_LOSS_1S)).abs() < 1e-12,
            "the grade's share comes off"
        );
    }

    /// Conformance holds a server to the contract its client uses: a spawn gets the bridge's
    /// bound, not a shorter one of its own (077 item 56: Isaac's first ego spawn, 27 s).
    #[test]
    fn a_spawn_waits_as_long_as_the_bridge_does() {
        assert_eq!(
            SPAWN_TIMEOUT,
            Duration::from_secs(WorldConfig::default().load_timeout_seconds)
        );
        assert!(SPAWN_TIMEOUT > Duration::from_secs(27));
    }

    /// Issue 210: the load names the world a bridge would, from the map's world file.
    #[test]
    fn the_load_names_the_bridges_world() {
        let dir = std::env::temp_dir().join(format!("scensim-check-world-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("isaac")).unwrap();
        std::fs::write(
            dir.join("isaac/world.yaml"),
            "usd: /w/Town01/Town01_physics.usda\nground_paths: [/World/env/Road]\nmap_origin: [1.0, 2.0, 0.0]\n",
        )
        .unwrap();
        let map = dir.join("lanelet2_map.osm").to_string_lossy().into_owned();
        let (world, _) = world_file::WorldFile::for_map("isaac", &map).unwrap();
        let signals = vec![wire::Signal {
            opendrive_id: "362".into(),
            position: v3(11.0, 22.0, 3.0),
            ..Default::default()
        }];
        let l = load_request(&map, &dir.to_string_lossy(), &world, &signals);
        assert_eq!(l.world, "/w/Town01/Town01_physics.usda");
        assert_eq!(l.ground_paths, vec!["/World/env/Road".to_string()]);
        assert_eq!(l.map_origin, v3(1.0, 2.0, 0.0));
        // the table at the world's origin, as the bridge's SignalTable::wire
        assert_eq!(l.signals[0].position, v3(10.0, 20.0, 3.0));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Issue 210: the lamp check is skipped by the server's own answer, not its name: an empty
    /// world (the server's default) whose server refuses to read the table's lamp has none.
    #[test]
    fn the_lamp_check_skips_a_default_world_without_the_lamp() {
        let refused: Result<(), String> = Err("refused: no lamp for OpenDRIVE id(s) 362".into());
        let read: Result<(), String> = Ok(());
        assert!(no_lamps_reason("", "362", &refused).is_some_and(|r| r.contains("362")));
        // a default world that has the lamp (CARLA's town) is checked
        assert!(no_lamps_reason("", "362", &read).is_none());
        // a named world without the lamp is a failure, not a skip
        assert!(no_lamps_reason("/w/Town01/Town01_physics.usda", "362", &refused).is_none());
        // a read that failed some other way is not taken for "no lamp"
        let timeout: Result<(), String> = Err("timed out".into());
        assert!(no_lamps_reason("", "362", &timeout).is_none());
    }
}
