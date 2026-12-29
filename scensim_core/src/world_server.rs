//! The world protocol's server shell in Rust (roadmap 046): a [`World`] behind a REP socket.
//!
//! The Rust twin of the Python shell `scensim_world_server`, for a simulator with a Rust or C++
//! client (the CARLA world server). The shell owns the protocol so a world does not have to:
//! the version check, the owner lease (one bridge at a time; `proto/scensim_world.proto`,
//! "Ownership"), handles, request validation against the declared capabilities, and the
//! process's end. A [`World`] method returns a [`Refusal`] to say no; its text is what the
//! bridge passes on to SSv2.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use prost::Message;

use crate::proto::scensim_world as wire;
use crate::world_client::{describe, is_gone, PROTOCOL_VERSION};

/// How long an owner may say nothing before another client may take the server over. The
/// bridge probes every few seconds between scenarios, so a live one never lapses.
pub const LEASE: Duration = Duration::from_secs(15);

/// A world's no: the reply's error. `fatal`: the world cannot go on, and the server ends
/// after this reply.
#[derive(Debug, Clone, PartialEq)]
pub struct Refusal {
    pub message: String,
    pub fatal: bool,
}

impl Refusal {
    pub fn new(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            fatal: false,
        }
    }

    pub fn fatal(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            fatal: true,
        }
    }
}

impl<E: std::fmt::Display> From<E> for Refusal {
    fn from(e: E) -> Self {
        Self::new(e.to_string())
    }
}

pub type WorldResult<T> = Result<T, Refusal>;

/// What a simulator implements to be driven over the world protocol. Handles are the
/// shell's: unique over the process's life, checked before a world sees them.
/// What a world may report it seeded from at a `LoadWorld` (scensim #29): the request's seed,
/// its own config's, nothing drawn at random; empty, it does not say.
pub const SEED_SOURCES: [&str; 4] = ["", "run", "config", "none"];

pub trait World {
    /// `carla`, `isaac`, ...: the map directory's `<name>/world.yaml` is this server's.
    fn simulator_name(&self) -> &str;
    fn simulator_version(&self) -> String;
    /// What the world offers beyond the core.
    fn capabilities(&self) -> Vec<wire::Capability>;
    /// The longest physics step the simulator takes, s; 0: it takes SSv2's step whole.
    fn max_physics_dt(&self) -> f64 {
        0.0
    }
    /// Whether a world can be loaded now, or why not.
    fn ready(&mut self) -> Result<(), String> {
        Ok(())
    }
    fn load_world(&mut self, request: &wire::LoadWorld) -> WorldResult<wire::LoadWorldReply>;
    fn spawn(&mut self, handle: u32, request: &wire::Spawn) -> WorldResult<wire::Body>;
    fn despawn(&mut self, handle: u32) -> WorldResult<()>;
    fn apply(&mut self, request: &wire::Apply) -> WorldResult<wire::ApplyReply>;
    fn step(&mut self, request: &wire::Step) -> WorldResult<wire::StepReply>;
    /// `INITIAL_SPEED`: start the entity at `speed` (m/s, along its spawn heading) from the
    /// step that follows (scensim issue 204). The shell calls it right before the entity's start
    /// step, the first once SSv2's NPC logic has started, having checked the handle, that the
    /// simulator moves it, and that the speed is finite and >= 0; through the steps before, the
    /// body is at rest.
    /// `INITIAL_SPEED`: the shell took a start speed for the entity, before its start (scensim
    /// issue 204); `set_initial_speed` hands it over right before the start step. A world may
    /// prepare now: CARLA releases a parked car's brakes, which take frames to let go. A refusal
    /// refuses the request. Default: nothing to prepare.
    fn initial_speed_taken(&mut self, _handle: u32, _speed: f64) -> WorldResult<()> {
        Ok(())
    }
    fn set_initial_speed(&mut self, _handle: u32, _speed: f64) -> WorldResult<()> {
        Err(Refusal::new(
            "initial speeds are not offered by this server",
        ))
    }
    /// `DOORS`: open (`open`) or close a vehicle's door from the next Step (scensim #387). The
    /// shell has checked the capability, the handle, that the entity is a vehicle and that a
    /// door is named. Reply `DOOR_UNSUPPORTED_VEHICLE` for a model without doors.
    fn set_door(
        &mut self,
        _handle: u32,
        _door: wire::Door,
        _open: bool,
    ) -> WorldResult<wire::DoorReply> {
        Ok(wire::DoorReply {
            result: wire::DoorResult::DoorUnsupportedSimulator as i32,
            detail: "doors are not offered by this server".into(),
        })
    }
    fn set_step_time(&mut self, _step_time: f64) -> WorldResult<()> {
        Ok(())
    }
    fn set_signals(&mut self, _request: &wire::SetSignals) -> WorldResult<()> {
        Err(Refusal::new(
            "traffic signals are not offered by this server",
        ))
    }
    /// `SIGNALS`: the colour each named lamp shows now (every lamp held, when none is
    /// named), read from the simulator, not from what was commanded.
    fn get_signals(&mut self, _request: &wire::GetSignals) -> WorldResult<wire::SignalsReply> {
        Err(Refusal::new(
            "traffic signals are not offered by this server",
        ))
    }
    fn set_goal(&mut self, _request: &wire::SetGoal) -> WorldResult<()> {
        Err(Refusal::new(
            "goals are not offered by this server (no AUTOPILOT)",
        ))
    }
    fn set_weather(&mut self, _request: &wire::SetWeather) -> WorldResult<wire::WeatherReply> {
        Err(Refusal::new("weather is not offered by this server"))
    }
    fn get_weather(&mut self) -> WorldResult<wire::WeatherReply> {
        Err(Refusal::new("weather is not offered by this server"))
    }
    /// `ROAD_CONDITION`: the whole road state from now on; refuse what cannot be applied,
    /// every problem listed, and then change nothing.
    fn set_road_condition(&mut self, _request: &wire::RoadCondition) -> WorldResult<()> {
        Err(Refusal::new(
            "road conditions are not offered by this server",
        ))
    }
    /// `ENVIRONMENT`: the scenario's weather and time of day, each part given replacing that
    /// part; refuse what cannot be shown, every problem listed, and then change nothing.
    fn set_environment(&mut self, _request: &wire::SetEnvironment) -> WorldResult<()> {
        Err(Refusal::new(
            "the weather and time of day are not offered by this server",
        ))
    }
    /// `ENVIRONMENT_APPLIED`: the weather the world shows now, read back from the simulator in
    /// `ScenarioWeather`'s units, for the parts the scenario has set (092 K9). Asked right
    /// after each `set_environment` by a server declaring the capability.
    fn applied_environment(&mut self) -> WorldResult<wire::ScenarioWeather> {
        Err(Refusal::new(
            "the weather's read-back is not offered by this server",
        ))
    }
    /// `ROAD_CONDITION_APPLIED`: the road state the world applies now, read back from the
    /// simulator, for the world-wide part and (with `ROAD_ZONES`) every zone `request` named
    /// (092 K9f-a, 086 C7). Asked right after each `set_road_condition` by a server declaring
    /// the capability. With `SURFACE_MAP_APPLIED` (scensim #30) its `surface_map` names the
    /// map in use, "" for the map's own surfaces; without it the shell clears the field.
    fn applied_road_condition(
        &mut self,
        _request: &wire::RoadCondition,
    ) -> WorldResult<wire::RoadConditionReply> {
        Err(Refusal::new(
            "the road condition's read-back is not offered by this server",
        ))
    }
    /// A new owner: every entity of the last one goes (`handles`); the world stays.
    fn reset(&mut self, handles: &[u32]) -> WorldResult<()> {
        for h in handles {
            self.despawn(*h)?;
        }
        Ok(())
    }
    /// The owner leaves (`Release`): undo what was done for it. Default: as a reset.
    fn release(&mut self, handles: &[u32]) -> WorldResult<()> {
        self.reset(handles)
    }
    /// No request for a while (between scenarios): check the simulator. `Some(reason)`:
    /// it is gone, and the server ends (`serve` returns [`End::Lost`]).
    fn idle(&mut self) -> Option<String> {
        None
    }
    /// The server is stopping (not after a fatal end, which touches nothing).
    fn shutdown(&mut self) {}
}

/// Why [`serve`] returned.
#[derive(Debug, Clone, PartialEq)]
pub enum End {
    /// `Shutdown`, or the stop flag.
    Stopped,
    /// A world call failed fatally (a hung tick): the reason. The process should exit for a
    /// fresh one without touching the simulator again.
    Fatal(String),
    /// The idle check found the simulator gone: the reason.
    Lost(String),
}

pub struct Shell<W: World> {
    pub world: W,
    capabilities: BTreeSet<i32>,
    instance: String,
    owner: Option<wire::ClientId>,
    owner_seen: Instant,
    lease: Duration,
    next_handle: u32,
    /// Handle to entity name.
    entities: BTreeMap<u32, String>,
    /// Handle to entity kind (`wire::Kind`): a door is for a vehicle (scensim #387).
    kinds: BTreeMap<u32, i32>,
    /// Entities that have not started, by motion: only these take `SetInitialSpeed` (scensim
    /// issue 204). An entity starts at the first `Step` after its spawn once SSv2's NPC logic
    /// has started (`Apply.npc_logic_started`).
    unstarted: BTreeMap<u32, wire::Motion>,
    /// The initial speeds given, handed to the world right before the start step.
    initial_speeds: BTreeMap<u32, f64>,
    /// The last `Apply`'s `npc_logic_started`.
    npc_logic_started: bool,
    stopped: bool,
    fatal: Option<String>,
    /// When the last request other than `Hello` came: the idle check runs only when the
    /// world has been left alone (a bridge's own idle probes are hellos).
    last_world_request: Instant,
    /// Test hook: whether a client is gone (default [`is_gone`]).
    gone: fn(&wire::ClientId) -> bool,
    /// `READBACK_AFTER_STEP` (scensim issue 161): a `SetEnvironment` since the last step, whose
    /// read-back the next step's reply carries.
    environment_sent: bool,
    /// The same for a `SetRoadCondition`: the condition sent last.
    road_condition_sent: Option<wire::RoadCondition>,
}

/// Every field of `w` outside its range (scensim issue 161), one line each, naming the field,
/// the value and the range with their unit; an angle also says what the number would be as
/// degrees (092 K9e sent 60, meant as degrees, as an elevation in radians). Empty: in range.
pub fn environment_range_problems(w: &wire::ScenarioWeather) -> Vec<String> {
    use std::f64::consts::{FRAC_PI_2, PI};
    let mut out = Vec::new();
    let angle = |field: &str, v: f64, ok: bool, range: &str, out: &mut Vec<String>| {
        if !ok {
            out.push(format!(
                "{field} {v} rad is outside {range} rad ({v} deg would be {:.4} rad)",
                v.to_radians()
            ));
        }
    };
    if let Some(sun) = &w.sun {
        let a = sun.azimuth;
        angle(
            "sun_azimuth",
            a,
            (0.0..2.0 * PI).contains(&a),
            "[0, 6.2832)",
            &mut out,
        );
        let e = sun.elevation;
        angle(
            "sun_elevation",
            e,
            (-FRAC_PI_2..=FRAC_PI_2).contains(&e),
            "[-1.5708, 1.5708]",
            &mut out,
        );
    }
    if let Some(c) = &w.cloud_cover {
        if c.oktas > 9 {
            out.push(format!(
                "cloud_cover {} oktas is outside 0 to 9 oktas (9: the sky cannot be seen)",
                c.oktas
            ));
        }
    }
    if let Some(f) = &w.fog {
        if f.visual_range.is_nan() || f.visual_range <= 0.0 {
            out.push(format!(
                "fog_visual_range {} m is outside its range, above 0 m",
                f.visual_range
            ));
        }
    }
    if let Some(p) = &w.precipitation {
        if p.intensity.is_nan() || p.intensity < 0.0 {
            out.push(format!(
                "precipitation_intensity {} mm/h is outside its range, 0 or more mm/h",
                p.intensity
            ));
        }
    }
    out
}

fn same(a: &wire::ClientId, b: &wire::ClientId) -> bool {
    (a.host.as_str(), a.pid, a.start_time) == (b.host.as_str(), b.pid, b.start_time)
}

fn ok(reply: Option<wire::reply::Reply>) -> wire::Reply {
    wire::Reply {
        ok: true,
        error: String::new(),
        reply,
        fatal: false,
    }
}

fn refused(r: Refusal) -> wire::Reply {
    wire::Reply {
        ok: false,
        error: r.message,
        reply: None,
        fatal: r.fatal,
    }
}

impl<W: World> Shell<W> {
    pub fn new(world: W) -> Self {
        let capabilities = world.capabilities().into_iter().map(|c| c as i32).collect();
        let instance = format!(
            "{:x}{:x}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_nanos())
                .unwrap_or_default()
        );
        Self {
            world,
            capabilities,
            instance,
            owner: None,
            owner_seen: Instant::now(),
            lease: LEASE,
            next_handle: 1,
            entities: BTreeMap::new(),
            kinds: BTreeMap::new(),
            unstarted: BTreeMap::new(),
            initial_speeds: BTreeMap::new(),
            npc_logic_started: false,
            stopped: false,
            fatal: None,
            last_world_request: Instant::now(),
            gone: is_gone,
            environment_sent: false,
            road_condition_sent: None,
        }
    }

    pub fn with_lease(mut self, lease: Duration, gone: fn(&wire::ClientId) -> bool) -> Self {
        self.lease = lease;
        self.gone = gone;
        self
    }

    pub fn offers(&self, c: wire::Capability) -> bool {
        self.capabilities.contains(&(c as i32))
    }

    /// scensim #30: a world's named surface map reaches the bridge only from a server declaring
    /// `SURFACE_MAP_APPLIED`; without it the field is unset, whatever the world filled in.
    fn surface_map_gated(&self, mut a: wire::RoadConditionReply) -> wire::RoadConditionReply {
        if !self.offers(wire::Capability::SurfaceMapApplied) {
            a.surface_map.clear();
        }
        a
    }

    /// `READBACK_AFTER_STEP` (scensim issue 161): into a step's reply, after the simulator's
    /// tick, the read-back of a `SetEnvironment` or `SetRoadCondition` sent since the last step.
    fn read_back_after_step(&mut self, reply: &mut wire::StepReply) -> WorldResult<()> {
        if let Some(rc) = self.road_condition_sent.take() {
            if self.offers(wire::Capability::RoadConditionApplied) {
                let applied = self
                    .world
                    .applied_road_condition(&rc)
                    .map_err(|r| Refusal {
                        message: format!(
                            "the road condition's read-back after the step: {}",
                            r.message
                        ),
                        fatal: r.fatal,
                    })?;
                reply.road_condition_applied = Some(self.surface_map_gated(applied));
            }
        }
        if std::mem::take(&mut self.environment_sent)
            && self.offers(wire::Capability::EnvironmentApplied)
        {
            let applied = self.world.applied_environment().map_err(|r| Refusal {
                message: format!("the environment's read-back after the step: {}", r.message),
                fatal: r.fatal,
            })?;
            reply.environment_applied = Some(applied);
        }
        Ok(())
    }

    pub fn owner(&self) -> Option<&wire::ClientId> {
        self.owner.as_ref()
    }

    pub fn stopped(&self) -> bool {
        self.stopped
    }

    /// Why the world cannot go on, once a call failed fatally.
    pub fn fatal(&self) -> Option<&str> {
        self.fatal.as_deref()
    }

    /// One request's bytes to its reply's bytes. Never panics on the peer's input.
    pub fn handle(&mut self, data: &[u8]) -> Vec<u8> {
        let reply = match wire::Request::decode(data) {
            Err(e) => refused(Refusal::new(format!(
                "undecodable request ({} bytes): {e}",
                data.len()
            ))),
            Ok(request) => {
                let client = request.client.unwrap_or_default();
                match request.request {
                    None => refused(Refusal::new("empty request")),
                    Some(r) => match self.dispatch(r, &client) {
                        Ok(reply) => reply,
                        Err(r) => {
                            if r.fatal {
                                self.fatal = Some(r.message.clone());
                            }
                            refused(r)
                        }
                    },
                }
            }
        };
        reply.encode_to_vec()
    }

    fn check_owner(&mut self, what: &str, client: &wire::ClientId) -> WorldResult<()> {
        if let Some(reason) = &self.fatal {
            return Err(Refusal::fatal(reason.clone()));
        }
        let Some(owner) = &self.owner else {
            return Err(Refusal::new(format!(
                "{what} before hello: say hello first"
            )));
        };
        if !same(client, owner) {
            return Err(Refusal::new(format!(
                "{what} from {} refused: this world server is owned by {}",
                describe(client),
                describe(owner)
            )));
        }
        self.owner_seen = Instant::now();
        Ok(())
    }

    fn take(&mut self, client: &wire::ClientId, why: &str) -> WorldResult<()> {
        match &self.owner {
            Some(old) => tracing::info!(
                "World server owner {} replaced by {} ({why})",
                describe(old),
                describe(client)
            ),
            None => tracing::info!("World server owner: {} ({why})", describe(client)),
        }
        let handles: Vec<u32> = self.entities.keys().copied().collect();
        self.owner = Some(client.clone());
        self.owner_seen = Instant::now();
        if !handles.is_empty() {
            tracing::info!(
                "Removing the {} entit{} of the last owner",
                handles.len(),
                if handles.len() == 1 { "y" } else { "ies" }
            );
            self.entities.clear();
            self.kinds.clear();
            self.forget_starts();
            self.world.reset(&handles)?;
        }
        Ok(())
    }

    fn hello(&mut self, req: wire::Hello, client: &wire::ClientId) -> WorldResult<wire::Reply> {
        if req.protocol_version != PROTOCOL_VERSION {
            return Err(Refusal::new(format!(
                "protocol version {} refused: this world server speaks {PROTOCOL_VERSION}",
                req.protocol_version
            )));
        }
        if !req.probe {
            match self.owner.clone() {
                None => self.take(client, "first hello")?,
                Some(o) if same(&o, client) => self.owner_seen = Instant::now(),
                Some(o) if (self.gone)(&o) => self.take(client, "the owner's process is gone")?,
                Some(_) if self.owner_seen.elapsed() > self.lease => {
                    let why = format!("the owner was silent for more than {:?}", self.lease);
                    self.take(client, &why)?
                }
                Some(o) => {
                    return Err(Refusal::new(format!(
                        "owned by {} (seen {:.0} s ago): one bridge drives a world server at a \
                         time",
                        describe(&o),
                        self.owner_seen.elapsed().as_secs_f64()
                    )))
                }
            }
        }
        let ready = self.world.ready();
        Ok(ok(Some(wire::reply::Reply::Hello(wire::HelloReply {
            protocol_version: PROTOCOL_VERSION,
            simulator_version: self.world.simulator_version(),
            simulator_name: self.world.simulator_name().to_string(),
            capabilities: self.capabilities.iter().copied().collect(),
            owner: self.owner.clone(),
            instance: self.instance.clone(),
            max_physics_dt: self.world.max_physics_dt(),
            ready: ready.is_ok(),
            not_ready_reason: ready.err().unwrap_or_default(),
            // this host's boot: the step replies' CLOCK_MONOTONIC times compare only within
            // it (scensim issue 135)
            boot_id: boot_id(),
        }))))
    }

    /// Every entity is gone: no start, no initial speed is pending, and SSv2's NPC logic
    /// starts again with its next scenario.
    fn forget_starts(&mut self) {
        self.unstarted.clear();
        self.initial_speeds.clear();
        self.npc_logic_started = false;
    }

    fn need(&self, c: wire::Capability, what: &str) -> WorldResult<()> {
        if self.offers(c) {
            Ok(())
        } else {
            Err(Refusal::new(format!("{what} not offered by this server")))
        }
    }

    /// `SetDoor` (scensim #387): answered on every server, so the bridge can fail the
    /// scenario's action by name. Only a request with no door is refused.
    fn set_door(&mut self, req: &wire::SetDoor) -> WorldResult<wire::DoorReply> {
        let door = req.door();
        if door == wire::Door::Unspecified {
            return Err(Refusal::new(
                "SetDoor names no door (FL, FR, RL, RR or ALL)",
            ));
        }
        let reply = |result: wire::DoorResult, detail: String| wire::DoorReply {
            result: result as i32,
            detail,
        };
        if !self.offers(wire::Capability::Doors) {
            return Ok(reply(
                wire::DoorResult::DoorUnsupportedSimulator,
                format!(
                    "doors are not offered by this server ({})",
                    self.world.simulator_name()
                ),
            ));
        }
        let Some(name) = self.entities.get(&req.handle) else {
            return Ok(reply(
                wire::DoorResult::DoorUnknownEntity,
                format!("no entity with handle {}", req.handle),
            ));
        };
        let kind = self.kinds.get(&req.handle).copied().unwrap_or_default();
        if kind != wire::Kind::Vehicle as i32 && kind != wire::Kind::Ego as i32 {
            let kind = wire::Kind::try_from(kind).unwrap_or(wire::Kind::Unspecified);
            return Ok(reply(
                wire::DoorResult::DoorUnsupportedVehicle,
                format!("{name:?} is not a vehicle ({kind:?}): it has no doors"),
            ));
        }
        self.world.set_door(req.handle, door, req.open)
    }

    fn known(&self, handle: u32) -> WorldResult<()> {
        if self.entities.contains_key(&handle) {
            Ok(())
        } else {
            Err(Refusal::new(format!("no entity with handle {handle}")))
        }
    }

    fn dispatch(
        &mut self,
        request: wire::request::Request,
        client: &wire::ClientId,
    ) -> WorldResult<wire::Reply> {
        use wire::reply::Reply as R;
        use wire::request::Request as Q;
        if let Q::Hello(h) = request {
            return self.hello(h, client);
        }
        let what = match &request {
            Q::Hello(_) => "hello",
            Q::LoadWorld(_) => "load_world",
            Q::Spawn(_) => "spawn",
            Q::Despawn(_) => "despawn",
            Q::Step(_) => "step",
            Q::Shutdown(_) => "shutdown",
            Q::SetSignals(_) => "set_signals",
            Q::Apply(_) => "apply",
            Q::SetStepTime(_) => "set_step_time",
            Q::SetGoal(_) => "set_goal",
            Q::SetWeather(_) => "set_weather",
            Q::GetWeather(_) => "get_weather",
            Q::Release(_) => "release",
            Q::SetRoadCondition(_) => "set_road_condition",
            Q::SetEnvironment(_) => "set_environment",
            Q::GetSignals(_) => "get_signals",
            Q::SetInitialSpeed(_) => "set_initial_speed",
            Q::SetDoor(_) => "set_door",
        };
        self.check_owner(what, client)?;
        self.last_world_request = Instant::now();
        Ok(match request {
            Q::Hello(_) => unreachable!("answered above"),
            Q::LoadWorld(req) => {
                if let Err(why) = self.world.ready() {
                    return Err(Refusal::new(format!("not ready to load a world: {why}")));
                }
                let reply = self.world.load_world(&req)?;
                self.entities.clear();
                self.kinds.clear();
                self.forget_starts();
                // scensim #29: what the world seeded from; checked once the bookkeeping matches
                // the loaded world, so a bad report is refused by name, not a half-loaded shell
                if !SEED_SOURCES.contains(&reply.seed_source.as_str()) {
                    return Err(Refusal::new(format!(
                        "the world reported seed_source {:?}: one of \"\", run, config, none",
                        reply.seed_source
                    )));
                }
                ok(Some(R::LoadWorld(reply)))
            }
            Q::Spawn(req) => {
                if self.entities.values().any(|n| *n == req.name) {
                    return Err(Refusal::new(format!(
                        "an entity named {:?} exists",
                        req.name
                    )));
                }
                let motion = wire::Motion::try_from(req.motion).unwrap_or(wire::Motion::Kinematic);
                match motion {
                    wire::Motion::Tracked
                        if !self.offers(wire::Capability::TrackedMotion)
                            && !self.offers(wire::Capability::TracksTargets) =>
                    {
                        return Err(Refusal::new(format!(
                            "{:?}: TRACKED bodies are not offered by this server",
                            req.name
                        )))
                    }
                    wire::Motion::Autopilot => {
                        self.need(wire::Capability::Autopilot, "AUTOPILOT bodies are")?
                    }
                    wire::Motion::Commanded => {
                        self.need(wire::Capability::Commands, "COMMANDED bodies are")?
                    }
                    wire::Motion::External if req.kind != wire::Kind::Ego as i32 => self.need(
                        wire::Capability::AgentVehicles,
                        "externally driven vehicles other than the ego are",
                    )?,
                    _ => {}
                }
                let handle = self.next_handle;
                let body = self.world.spawn(handle, &req)?;
                self.next_handle += 1;
                self.entities.insert(handle, req.name.clone());
                self.kinds.insert(handle, req.kind);
                self.unstarted.insert(handle, motion);
                ok(Some(R::Spawn(wire::SpawnReply {
                    handle,
                    body: Some(body),
                })))
            }
            Q::Despawn(req) => {
                self.known(req.handle)?;
                self.world.despawn(req.handle)?;
                self.entities.remove(&req.handle);
                self.kinds.remove(&req.handle);
                self.unstarted.remove(&req.handle);
                self.initial_speeds.remove(&req.handle);
                ok(None)
            }
            Q::Apply(req) => {
                let unknown: Vec<u32> = req
                    .poses
                    .iter()
                    .map(|p| p.handle)
                    .filter(|h| !self.entities.contains_key(h))
                    .collect();
                if !unknown.is_empty() {
                    return Err(Refusal::new(format!(
                        "poses for unknown handle(s) {unknown:?}"
                    )));
                }
                self.npc_logic_started = req.npc_logic_started;
                ok(Some(R::Apply(self.world.apply(&req)?)))
            }
            Q::Step(req) => {
                if !req.poses.is_empty() {
                    return Err(Refusal::new(
                        "Step carries no poses since protocol 4: send them by Apply",
                    ));
                }
                if self.npc_logic_started {
                    for (handle, speed) in std::mem::take(&mut self.initial_speeds) {
                        self.world.set_initial_speed(handle, speed)?;
                    }
                }
                let mut reply = self.world.step(&req)?;
                if self.npc_logic_started {
                    self.unstarted.clear();
                }
                self.read_back_after_step(&mut reply)?;
                ok(Some(R::Step(reply)))
            }
            Q::SetInitialSpeed(req) => {
                self.need(wire::Capability::InitialSpeed, "initial speeds are")?;
                self.known(req.handle)?;
                let name = &self.entities[&req.handle];
                let Some(motion) = self.unstarted.get(&req.handle) else {
                    return Err(Refusal::new(format!(
                        "{name:?}: an initial speed after its start (its first Step once SSv2's \
                         NPC logic has started) is refused"
                    )));
                };
                if matches!(motion, wire::Motion::Kinematic | wire::Motion::Tracked) {
                    return Err(Refusal::new(format!(
                        "{name:?}: a {motion:?} body is posed, so its speed comes from its \
                         poses; no initial speed"
                    )));
                }
                if !(req.speed.is_finite() && req.speed >= 0.0) {
                    return Err(Refusal::new(format!(
                        "{name:?}: initial speed {} m/s; it must be finite and >= 0",
                        req.speed
                    )));
                }
                self.world.initial_speed_taken(req.handle, req.speed)?;
                self.initial_speeds.insert(req.handle, req.speed);
                ok(None)
            }
            Q::SetDoor(req) => ok(Some(R::Door(self.set_door(&req)?))),
            Q::SetStepTime(req) => {
                self.world.set_step_time(req.step_time)?;
                ok(None)
            }
            Q::SetSignals(req) => {
                self.need(wire::Capability::Signals, "traffic signals are")?;
                self.world.set_signals(&req)?;
                ok(None)
            }
            Q::GetSignals(req) => {
                self.need(wire::Capability::Signals, "traffic signals are")?;
                ok(Some(R::Signals(self.world.get_signals(&req)?)))
            }
            Q::SetGoal(req) => {
                self.need(wire::Capability::Autopilot, "goals are")?;
                self.known(req.handle)?;
                self.world.set_goal(&req)?;
                ok(None)
            }
            Q::SetWeather(req) => {
                self.need(wire::Capability::Weather, "weather is")?;
                ok(Some(R::Weather(self.world.set_weather(&req)?)))
            }
            Q::GetWeather(_) => {
                self.need(wire::Capability::Weather, "weather is")?;
                ok(Some(R::Weather(self.world.get_weather()?)))
            }
            Q::SetRoadCondition(req) => {
                self.need(wire::Capability::RoadCondition, "road conditions are")?;
                let rc = req.road_condition.unwrap_or_default();
                let retired: Vec<String> = rc
                    .properties
                    .keys()
                    .filter_map(|n| crate::sim::retired_property(n))
                    .collect();
                if !retired.is_empty() {
                    return Err(Refusal::new(format!(
                        "RoadCondition refused:\n{}",
                        retired.join("\n")
                    )));
                }
                self.world.set_road_condition(&rc)?;
                if self.offers(wire::Capability::ReadbackAfterStep) {
                    self.road_condition_sent = Some(rc.clone());
                }
                if self.offers(wire::Capability::RoadConditionApplied) {
                    let applied = self.world.applied_road_condition(&rc)?;
                    ok(Some(R::RoadCondition(self.surface_map_gated(applied))))
                } else {
                    ok(None)
                }
            }
            Q::SetEnvironment(req) => {
                self.need(
                    wire::Capability::Environment,
                    "the weather and time of day are",
                )?;
                let problems = req
                    .weather
                    .as_ref()
                    .map(environment_range_problems)
                    .unwrap_or_default();
                if !problems.is_empty() {
                    return Err(Refusal::new(format!(
                        "SetEnvironment refused, nothing changed:\n{}",
                        problems.join("\n")
                    )));
                }
                self.world.set_environment(&req)?;
                if self.offers(wire::Capability::ReadbackAfterStep) {
                    self.environment_sent = true;
                }
                if self.offers(wire::Capability::EnvironmentApplied) {
                    let applied = self.world.applied_environment()?;
                    ok(Some(R::Environment(wire::EnvironmentReply {
                        applied: Some(applied),
                    })))
                } else {
                    ok(None)
                }
            }
            Q::Release(_) => {
                let handles: Vec<u32> = self.entities.keys().copied().collect();
                tracing::info!(
                    "World server released by {}",
                    self.owner.as_ref().map(describe).unwrap_or_default()
                );
                self.entities.clear();
                self.kinds.clear();
                self.forget_starts();
                self.owner = None;
                self.world.release(&handles)?;
                ok(None)
            }
            Q::Shutdown(_) => {
                self.stopped = true;
                ok(None)
            }
        })
    }
}

/// The REP socket on `endpoint`, bound now. A server binds before its simulator's start, so
/// a second one on the port fails at once (`Address already in use`) and exits 1 -- which
/// its supervisor does not respawn.
pub fn bind(ctx: &zmq::Context, endpoint: &str) -> eyre::Result<zmq::Socket> {
    let socket = ctx.socket(zmq::REP)?;
    socket.set_linger(1000)?;
    socket
        .bind(endpoint)
        .map_err(|e| eyre::eyre!("cannot bind {endpoint}: {e} (another world server holds it)"))?;
    Ok(socket)
}

/// Answer requests on `socket` until `Shutdown`, `stop`, a fatal world call, or the idle
/// check finding the simulator gone. `idle_every`: how long without a request before
/// [`World::idle`] runs (and then again every so often).
pub fn serve<W: World>(
    socket: &zmq::Socket,
    shell: &mut Shell<W>,
    stop: &AtomicBool,
    idle_every: Duration,
) -> eyre::Result<End> {
    let mut last_idle = Instant::now();
    loop {
        if shell.stopped() || stop.load(Ordering::SeqCst) {
            return Ok(End::Stopped);
        }
        if let Some(reason) = shell.fatal() {
            return Ok(End::Fatal(reason.to_string()));
        }
        // A signal (the stop flag's) interrupts the wait: look at the flag again.
        let ready = match socket.poll(zmq::POLLIN, 100) {
            Ok(n) => n > 0,
            Err(zmq::Error::EINTR) => continue,
            Err(e) => return Err(e.into()),
        };
        if !ready {
            if shell.last_world_request.elapsed() >= idle_every && last_idle.elapsed() >= idle_every
            {
                last_idle = Instant::now();
                if let Some(reason) = shell.world.idle() {
                    return Ok(End::Lost(reason));
                }
            }
            continue;
        }
        let request = match socket.recv_bytes(0) {
            Ok(r) => r,
            Err(zmq::Error::EINTR) => continue,
            Err(e) => return Err(e.into()),
        };
        let reply = shell.handle(&request);
        // The reply goes out even when a signal interrupts the first try (a REP socket must
        // answer before it can take the next request).
        loop {
            match socket.send(reply.as_slice(), 0) {
                Ok(()) => break,
                Err(zmq::Error::EINTR) => continue,
                Err(e) => return Err(e.into()),
            }
        }
    }
}

/// Ask the kernel for SIGTERM when the parent dies (a supervisor killed with SIGKILL), and
/// exit 1 when it died while this was being set up. A process started detached (`setsid
/// ... &`, its parent already gone) has no supervisor to follow and runs on. Linux only.
pub fn die_with_parent() {
    // SAFETY: getppid and prctl have no memory-safety preconditions.
    unsafe {
        let parent = libc::getppid();
        libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM);
        if libc::getppid() != parent {
            eprintln!("parent process gone while starting: exiting");
            libc::_exit(1);
        }
    }
}

#[cfg(test)]
mod tests;

/// This host's boot id (`/proc/sys/kernel/random/boot_id`), empty where it cannot be read:
/// `CLOCK_MONOTONIC` times compare only between processes under the same one (scensim issue 135).
pub fn boot_id() -> String {
    std::fs::read_to_string("/proc/sys/kernel/random/boot_id")
        .map(|s| s.trim().to_string())
        .unwrap_or_default()
}
