//! The gap trace: SSv2's world and the simulator's, frame by frame, for the offline oracle
//! (roadmap 024) and as the run's truth file (roadmap 092 S4, `docs/design/truth-stream.md`).
//!
//! One JSON Lines file per `Initialize`, `<gap_trace_dir>/<UTC time>_<episode>.jsonl`, in
//! the format of `docs/design/gap-campaign.md`, appendix "Gap trace format" (schema 1). The
//! reader is `scensim_launch/scripts/gap_trace.py`; a test here writes a trace and parses it
//! with that reader.
//!
//! # What a frame line pairs
//!
//! SSv2 frame `k` is the `UpdateEntityStatus` that precedes `UpdateFrame` `k` and the tick
//! that `UpdateFrame` runs. SSv2's world for it is the poses that `UpdateEntityStatus`
//! carried (an NPC's intended pose) and returned (the ego's, read back from CARLA); CARLA's
//! is the world after the tick, which is the snapshot the *next* `UpdateEntityStatus`
//! reads its tracked NPCs from. So the coordinator stages frame `k`'s SSv2 poses
//! ([`GapTrace::stage_frame`]) and writes the line one request later, from that next
//! snapshot ([`GapTrace::emit_staged`]): one snapshot per frame, shared with the tracked
//! path. A staged frame still open when an entity despawns or the episode ends is written
//! from a snapshot taken there.
//!
//! # Cost
//!
//! Nothing here touches the disk. Lines go to one writer thread over a bounded channel; a
//! frame line that does not fit is dropped and counted (the `end` line carries the count),
//! and the rarer lines a reader cannot do without (`episode`, `entity`, `contact`, `end`)
//! wait in a local backlog, in order, until the channel has room. The ZMQ thread never
//! blocks on the writer. With `gap_trace_dir` unset nothing is built at all.

use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, SyncSender, TrySendError};

use serde::Serialize;

use crate::contact_report::{self, RawCollision};

/// The trace format version (`docs/design/truth-stream.md`). Schema 2 names the simulator's
/// values neutrally (`sim_pose`, `sim_frame`, `sim_id`, `asset`, `asset_box`) where schema 1
/// named them after CARLA, and adds the entity's `index`, `role` and `subtype`, `sim_time_ns`,
/// `angular_velocity`, `velocity_source`, the episode's `map` and `step_time`, and `signal`
/// lines. Schema 3 adds a commanded entity's `cmd_frame` (scensim roadmap 092 K12) and, optional
/// within it, a physics vehicle's applied `control` (scensim issue 135). Schema 4 adds the
/// `road_condition` line (scensim roadmap 092 K9f-a): a reader's record types are a closed set
/// per schema, so a new record type is a new schema, and a reader from before refuses the file
/// by its number. Readers read each file by its schema.
pub const SCHEMA: u32 = 4;

/// Lines the writer channel holds: about 25 s of frames at 20 Hz with a few entities, so
/// only a disk stalled for that long drops a frame.
pub const CHANNEL_LINES: usize = 512;

/// A pose in the ROS map frame: `[x, y, z, roll, pitch, yaw]`, m and rad.
pub type Pose6 = [f64; 6];

/// A `road_condition` line's `sent` (schema 4): the condition as the bridge sent it.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct RoadConditionSent {
    pub friction_scale_factor: f64,
    pub wetness: String,
    /// The `scensim.*` properties, by name.
    pub properties: BTreeMap<String, String>,
}

/// A `road_condition` line's `applied` (schema 4): the world's read-back (`RoadConditionReply`).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct RoadConditionApplied {
    pub friction_scale_factor: f64,
    pub wetness: String,
    /// The zones the condition named (`ROAD_ZONES`), by id; empty otherwise.
    pub zones: BTreeMap<String, ZoneApplied>,
    /// The named surface map in use, "" for the map's own (`SURFACE_MAP_APPLIED`, scensim #30;
    /// additive); absent from a server without the capability.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub surface_map: Option<String>,
}

/// One zone's applied road state (`ZoneApplied`): its class, wetness, water depth (null: none
/// of its own) and mu (the class's mu times its wet factor times the scale).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ZoneApplied {
    pub surface_class: String,
    pub wetness: String,
    pub water_depth: Option<f64>,
    pub mu: f64,
}

/// One record of the trace, serialized exactly as the schema names it.
#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(tag = "type", rename_all = "lowercase")]
pub enum Record {
    Episode {
        schema: u32,
        episode: u64,
        start_unix: f64,
        npc_motion: &'static str,
        map: String,
        step_time: f64,
        /// The world server host's boot id (`HelloReply.boot_id`): the frames' `tick_*_mono_ns`
        /// compare only with times taken under it (scensim issue 135). Absent when unknown.
        #[serde(skip_serializing_if = "Option::is_none")]
        world_boot_id: Option<String>,
    },
    Entity(EntityHeader),
    Frame {
        frame: u64,
        sim_time: f64,
        /// The simulation time of the snapshot, ns (`StepReply.sim_time_ns`); absent when
        /// unknown.
        #[serde(skip_serializing_if = "Option::is_none")]
        sim_time_ns: Option<i64>,
        /// The simulator frame of the snapshot the simulator's half was read from: the
        /// frame's last tick (roadmap 032 N2), so a contact's `sim_frame` can be checked
        /// against the SSv2 frame it is labelled with. Absent when unknown.
        #[serde(skip_serializing_if = "Option::is_none")]
        sim_frame: Option<u64>,
        /// The bridge's monotonic clock when the world's state for this frame arrived, ns
        /// since the episode began (scensim 092 K4, the paced clock: its lag against
        /// `sim_time_ns`). Absent when unknown.
        #[serde(skip_serializing_if = "Option::is_none")]
        wall_ns: Option<i64>,
        /// SSv2's `npc_logic_started` in the entity status that staged this frame: the
        /// first frame with it true counts the frames before `startNpcLogic` (S, scensim 092
        /// K2.4: a batch replay's `start_frames`). Absent when unknown.
        #[serde(skip_serializing_if = "Option::is_none")]
        npc_logic_started: Option<bool>,
        /// A `COMMANDS` world server's counts since its world's last load (schema 3, scensim
        /// 092 K12); absent elsewhere.
        #[serde(skip_serializing_if = "Option::is_none")]
        commands: Option<CommandCounts>,
        /// `CLOCK_MONOTONIC` on the world server just before and just after its tick that
        /// produced this frame (`StepReply.tick_start_mono_ns`, `tick_return_mono_ns`; schema
        /// 3, optional, scensim issue 135); absent when the server does not say.
        #[serde(skip_serializing_if = "Option::is_none")]
        tick_mono_ns: Option<i64>,
        #[serde(skip_serializing_if = "Option::is_none")]
        tick_return_mono_ns: Option<i64>,
        entities: BTreeMap<String, EntityState>,
    },
    Contact {
        frame: u64,
        sim_frame: u64,
        sim_time: f64,
        ego_id: u32,
        /// The tracked NPC whose own sensor saw the contact (roadmap 032 step 5); absent for
        /// the ego's sensor, so an ego line is written exactly as before.
        #[serde(skip_serializing_if = "Option::is_none")]
        subject: Option<String>,
        other_id: Option<u32>,
        name: Option<String>,
        other_type: String,
        other_kind: &'static str,
        impulse: f64,
    },
    /// A signal's colour changed (the bridge set it): an event, not repeated per frame.
    Signal {
        frame: u64,
        sim_time_ns: i64,
        opendrive_id: String,
        colour: String,
    },
    /// A knob profile's value at a frame (scensim roadmap 092 K9): what the profile asks for
    /// (`commanded`), what the world last read back (`applied`; null before the first read-back
    /// or from a server without one), and whether the bridge sent it this frame (`sent`: it
    /// moved by the profile's step since the last send). One line per profile knob per frame.
    /// `after_step` (scensim issue 161; additive, schema 3): `applied` was read back after a
    /// step's tick (`READBACK_AFTER_STEP`), not only right after the send; written only when
    /// true, so a reader that does not know it reads the line as before.
    Knob {
        frame: u64,
        sim_time_ns: i64,
        knob: String,
        commanded: f64,
        applied: Option<f64>,
        sent: bool,
        #[serde(skip_serializing_if = "std::ops::Not::not")]
        after_step: bool,
    },
    /// A road condition the bridge sent, and what the world applies after it (scensim roadmap 092
    /// K9f-a, schema 4): `sent` as sent, `applied` the world's read-back (`ROAD_CONDITION_APPLIED`;
    /// null from a server without it), `after_step` when that read-back was taken after a step's
    /// tick (`READBACK_AFTER_STEP`; absent otherwise). One line per send that has a read-back,
    /// and one more when the step after it brings the read-back after the tick.
    #[serde(rename = "road_condition")]
    RoadCondition {
        frame: u64,
        sim_time_ns: i64,
        sent: RoadConditionSent,
        applied: Option<RoadConditionApplied>,
        #[serde(skip_serializing_if = "std::ops::Not::not")]
        after_step: bool,
    },
    End {
        frame: u64,
        sim_time: f64,
        frames: u64,
        dropped_frames: u64,
        complete: bool,
    },
}

impl Record {
    pub fn to_line(&self) -> String {
        // Every field is a plain number, string or list: serialization cannot fail.
        serde_json::to_string(self).expect("trace records serialize")
    }
}

/// An entity's kind as the trace names it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Ego,
    Vehicle,
    Pedestrian,
    MiscObject,
}

impl Kind {
    pub fn as_str(self) -> &'static str {
        match self {
            Kind::Ego => "ego",
            Kind::Vehicle => "vehicle",
            Kind::Pedestrian => "pedestrian",
            Kind::MiscObject => "misc_object",
        }
    }
}

impl Serialize for Kind {
    fn serialize<S: serde::Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        s.serialize_str(self.as_str())
    }
}

/// The declared box: `bounding_box.center` and `dimensions`, entity frame.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct DeclaredBox {
    pub center: [f64; 3],
    pub dimensions: [f64; 3],
}

/// The simulator's box in the body's own frame, ROS-handed (y left).
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct AssetBox {
    pub location: [f64; 3],
    pub extent: [f64; 3],
}

/// How an entity is driven, the `entity` record's `role`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Role {
    /// The ego, driven by its stack.
    Ego,
    /// Posed or tracked from SSv2's scenario.
    Scenario,
    /// The simulator's own autopilot.
    Autopilot,
    /// A behaviour agent over the relay.
    Agent,
    /// Moved by the world server on a behaviour model's commands (schema 3, scensim 092 K12).
    Model,
}

impl Role {
    pub fn as_str(self) -> &'static str {
        match self {
            Role::Ego => "ego",
            Role::Scenario => "scenario",
            Role::Autopilot => "autopilot",
            Role::Agent => "agent",
            Role::Model => "model",
        }
    }
}

impl Serialize for Role {
    fn serialize<S: serde::Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        s.serialize_str(self.as_str())
    }
}

/// The `entity` record, written once per spawn.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct EntityHeader {
    pub frame: u64,
    pub name: String,
    /// The entity's slot in the episode: set by the recorder at each header (what the caller
    /// gives is replaced), never reused; a respawn under the same name gets a new one.
    pub index: u32,
    pub role: Role,
    pub kind: Kind,
    /// SSv2's subtype (car, truck, pedestrian, ...), lowercase.
    pub subtype: String,
    pub declared: DeclaredBox,
    /// `[x, y, yaw]`, the bridge's `OriginOffset`.
    pub origin_offset: [f64; 3],
    pub sim_id: u32,
    pub asset: String,
    pub asset_box: Option<AssetBox>,
}

/// What a world server that commands bodies could not apply, since its world's last load
/// (`StepReply.command_counts`, scensim 092 K12).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct CommandCounts {
    /// Commands naming an entity that is not commanded there, each (entity, frame) once.
    pub unknown_entity: u64,
    /// Frames its tick gate ticked on without an acknowledgement.
    pub gate_misses: u64,
    /// Datagrams it dropped whole.
    pub malformed: u64,
    /// Commands it dropped as answering a frame at or before a floor (an earlier body's or
    /// run's), each (entity, frame) once.
    pub stale: u64,
    /// Commands refused because another follower owns their entity, each (entity, frame,
    /// source) once (scensim #178).
    pub foreign: u64,
    /// Times an owned entity passed to another follower (scensim #178).
    pub owner_changes: u64,
}

/// One entity in one frame line.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct EntityState {
    pub ssv2: Pose6,
    pub sim_pose: Option<Pose6>,
    pub velocity: Option<[f64; 3]>,
    pub angular_velocity: Option<[f64; 3]>,
    /// `measured` (the world server sent the velocity) or `derived` (the bridge differenced
    /// two poses); null with `sim_pose`.
    pub velocity_source: Option<&'static str>,
    /// The command an ego's vehicle ran this frame, where the world server runs its vehicle
    /// interface (`TakenCommand` on the wire); absent otherwise (scensim roadmap 092 K2.4).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub command: Option<TakenCommand>,
    /// For an entity a behaviour model commands: the frame whose command moved it this frame
    /// (0 before its first command); absent otherwise (schema 3, scensim roadmap 092 K12).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cmd_frame: Option<u64>,
    /// A physics vehicle's actuator control as the simulator held it this frame
    /// (`AppliedControl` on the wire); absent otherwise (scensim issue 135).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub control: Option<AppliedControl>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub flags: Vec<&'static str>,
}

/// A vehicle's actuator control in the simulator's units, as it held it in a frame: throttle
/// and brake 0..1, steer -1..1 (CARLA's sign), the flags and the gear (scensim issue 135).
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct AppliedControl {
    pub throttle: f64,
    pub brake: f64,
    pub steer: f64,
    pub hand_brake: bool,
    pub reverse: bool,
    pub manual_gear_shift: bool,
    pub gear: i32,
}

/// The vehicle command an ego ran in a frame: the latest its vehicle interface took by the
/// frame's start. `stamp_ns` is the command's header stamp; `arrived`, how many arrived by
/// then (above 1: the others were superseded unrun; 0: an older one runs again).
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct TakenCommand {
    pub stamp_ns: i64,
    pub acceleration: f64,
    pub velocity: f64,
    pub tire_angle: f64,
    pub gear: i32,
    pub arrived: u32,
}

/// What the simulator says about one body after a step, map frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimState {
    pub pose: Pose6,
    /// World frame, m/s and rad/s.
    pub velocity: [f64; 3],
    pub angular_velocity: [f64; 3],
    /// Whether the world server measured the velocity (else the bridge derived it).
    pub measured: bool,
    /// The ego's command the world server reports it ran, if any.
    pub command: Option<TakenCommand>,
    /// A commanded entity's `cmd_frame`, as the world server read it back.
    pub cmd_frame: Option<u64>,
    /// A physics vehicle's actuator control as the world server held it (issue 135).
    pub control: Option<AppliedControl>,
}

/// One entity of a staged frame: what SSv2 had, before CARLA's half is known.
#[derive(Debug, Clone, PartialEq)]
pub struct StagedEntity {
    pub name: String,
    pub sim_id: u32,
    pub ssv2: Pose6,
    /// A tracked NPC within `CONTACT_HOLD_FRAMES` of an ego contact (roadmap 023).
    pub contact_hold: bool,
    /// A tracked NPC handed to kinematic after a blocked snap (roadmap 032): physics off,
    /// at SSv2's pose.
    pub kinematic: bool,
}

#[derive(Debug, Clone)]
struct Staged {
    frame: u64,
    sim_time: f64,
    entities: Vec<StagedEntity>,
    npc_logic_started: Option<bool>,
    commands: Option<CommandCounts>,
    /// The world server's tick start and return, `CLOCK_MONOTONIC` ns (issue 135).
    tick: Option<(i64, i64)>,
}

/// What the writer thread is told.
#[derive(Debug)]
enum Msg {
    Open(PathBuf),
    Line(String),
    Close,
}

/// The episode being recorded.
#[derive(Debug)]
struct Episode {
    episode: u64,
    frames: u64,
    dropped: u64,
    last_frame: u64,
    last_sim_time: f64,
    complete: bool,
    ego_id: Option<u32>,
    /// Entity name to kind, from the headers, for contact lines.
    kinds: HashMap<String, Kind>,
    /// Entities that have been in a frame line since their header: the rest get `spawn`.
    seen: HashSet<String>,
    staged: Option<Staged>,
    /// The next entity slot.
    next_index: u32,
    /// When the episode began, on the monotonic clock: frames' `wall_ns` count from it.
    t0: std::time::Instant,
}

/// The recorder as the coordinator holds it.
pub struct GapTrace {
    dir: Option<PathBuf>,
    tx: Option<SyncSender<Msg>>,
    writer: Option<std::thread::JoinHandle<()>>,
    /// Lines that must not be dropped and did not fit, oldest first.
    backlog: VecDeque<Msg>,
    episode: Option<Episode>,
    /// Set after a warning about records arriving with no episode open.
    warned_closed: bool,
    /// The world server host's boot id, for each episode line (issue 135).
    world_boot_id: Option<String>,
}

impl GapTrace {
    /// `dir`: where traces go; `None` records nothing.
    pub fn new(dir: Option<PathBuf>) -> Self {
        match &dir {
            Some(d) => tracing::info!("Gap trace on: {}", d.display()),
            None => tracing::debug!("Gap trace off (gap_trace_dir unset)"),
        }
        Self {
            dir,
            tx: None,
            writer: None,
            backlog: VecDeque::new(),
            episode: None,
            warned_closed: false,
            world_boot_id: None,
        }
    }

    /// A recorder over a channel the caller holds the other end of (tests).
    #[cfg(test)]
    fn with_channel(dir: PathBuf, tx: SyncSender<Msg>) -> Self {
        Self {
            dir: Some(dir),
            tx: Some(tx),
            writer: None,
            backlog: VecDeque::new(),
            episode: None,
            warned_closed: false,
            world_boot_id: None,
        }
    }

    pub fn is_on(&self) -> bool {
        self.dir.is_some()
    }

    /// Whether frames are being recorded now (on, and an episode open).
    pub fn recording(&self) -> bool {
        self.episode.is_some()
    }

    /// A new `Initialize`: end the previous episode if still open, open the next file.
    pub fn begin_episode(
        &mut self,
        episode: u64,
        npc_motion: &'static str,
        start_unix: f64,
        map: &str,
        step_time: f64,
    ) {
        let Some(dir) = self.dir.clone() else {
            return;
        };
        self.end_episode();
        if self.tx.is_none() {
            self.start_writer();
        }
        let path = dir.join(format!(
            "{}_{episode}.jsonl",
            contact_report::utc_stamp(start_unix)
        ));
        self.push_control(Msg::Open(path));
        self.episode = Some(Episode {
            episode,
            frames: 0,
            dropped: 0,
            last_frame: 0,
            last_sim_time: 0.0,
            complete: true,
            ego_id: None,
            kinds: HashMap::new(),
            seen: HashSet::new(),
            staged: None,
            next_index: 0,
            t0: std::time::Instant::now(),
        });
        self.warned_closed = false;
        self.push_line(Record::Episode {
            schema: SCHEMA,
            episode,
            start_unix,
            npc_motion,
            map: map.to_string(),
            step_time,
            world_boot_id: self.world_boot_id.clone(),
        });
    }

    /// An entity spawned. A respawn under the same name replaces the earlier header.
    pub fn entity(&mut self, mut header: EntityHeader) {
        let Some(ep) = self.open_episode() else {
            return;
        };
        header.index = ep.next_index;
        ep.next_index += 1;
        if header.kind == Kind::Ego {
            ep.ego_id = Some(header.sim_id);
        }
        ep.kinds.insert(header.name.clone(), header.kind);
        ep.seen.remove(&header.name);
        self.push_line(Record::Entity(header));
    }

    /// SSv2's half of frame `frame` (see the module docs). Replaces a staged frame that was
    /// never ticked.
    pub fn stage_frame(&mut self, frame: u64, entities: Vec<StagedEntity>) {
        let Some(ep) = self.episode.as_mut() else {
            return;
        };
        let sim_time = ep.last_sim_time;
        ep.staged = Some(Staged {
            frame,
            sim_time,
            entities,
            npc_logic_started: None,
            commands: None,
            tick: None,
        });
    }

    /// SSv2's `npc_logic_started` for the staged frame `frame` (from the `UpdateEntityStatus`
    /// that staged it).
    /// The world server's command counts after the step that completes the staged frame
    /// (scensim 092 K12): call before [`GapTrace::emit_staged_at`].
    pub fn command_counts(&mut self, counts: CommandCounts) {
        if let Some(staged) = self.episode.as_mut().and_then(|ep| ep.staged.as_mut()) {
            staged.commands = Some(counts);
        }
    }

    /// The world server's tick start and return for the step that completes the staged frame,
    /// `CLOCK_MONOTONIC` ns (scensim issue 135): call before [`GapTrace::emit_staged_at`]; 0s
    /// (a server that does not say) leave them out.
    pub fn tick_times(&mut self, start_ns: i64, return_ns: i64) {
        if start_ns == 0 && return_ns == 0 {
            return;
        }
        if let Some(staged) = self.episode.as_mut().and_then(|ep| ep.staged.as_mut()) {
            staged.tick = Some((start_ns, return_ns));
        }
    }

    /// The world server host's boot id (`HelloReply.boot_id`), for the next episode's line
    /// (scensim issue 135); empty for unknown.
    pub fn world_boot_id(&mut self, id: &str) {
        self.world_boot_id = (!id.is_empty()).then(|| id.to_string());
    }

    pub fn npc_logic(&mut self, frame: u64, started: bool) {
        if let Some(staged) = self
            .episode
            .as_mut()
            .and_then(|ep| ep.staged.as_mut())
            .filter(|s| s.frame == frame)
        {
            staged.npc_logic_started = Some(started);
        }
    }

    /// SSv2's simulation time for frame `frame`, from its `UpdateFrame`.
    pub fn frame_time(&mut self, frame: u64, sim_time: f64) {
        if let Some(staged) = self
            .episode
            .as_mut()
            .and_then(|ep| ep.staged.as_mut())
            .filter(|s| s.frame == frame)
        {
            staged.sim_time = if sim_time.is_finite() {
                sim_time.max(0.0)
            } else {
                0.0
            };
        }
    }

    /// Whether a staged frame has been ticked by `now` (the current SSv2 frame) and waits
    /// for CARLA's half.
    pub fn staged_due(&self, now: u64) -> bool {
        self.episode
            .as_ref()
            .and_then(|ep| ep.staged.as_ref())
            .is_some_and(|s| s.frame <= now)
    }

    /// Write the staged frame if it is due by `now`, with the simulator's state from
    /// `sim_of` (`None`: the body is not in the snapshot).
    pub fn emit_staged<F>(&mut self, now: u64, sim_of: F)
    where
        F: FnMut(u32) -> Option<SimState>,
    {
        self.emit_staged_at(now, None, None, sim_of);
    }

    /// [`GapTrace::emit_staged`] from the snapshot of simulator frame `sim_frame`, taken at
    /// `sim_time_ns`.
    pub fn emit_staged_at<F>(
        &mut self,
        now: u64,
        sim_frame: Option<u64>,
        sim_time_ns: Option<i64>,
        mut sim_of: F,
    ) where
        F: FnMut(u32) -> Option<SimState>,
    {
        if !self.staged_due(now) {
            return;
        }
        let ep = self.episode.as_mut().expect("staged_due checked it");
        let staged = ep.staged.take().expect("staged_due checked it");
        let mut entities = BTreeMap::new();
        for e in staged.entities {
            let sim = sim_of(e.sim_id);
            let mut flags = Vec::new();
            if ep.seen.insert(e.name.clone()) {
                flags.push("spawn");
            }
            if e.contact_hold {
                flags.push("contact_hold");
            }
            if e.kinematic {
                flags.push("kinematic");
            }
            entities.insert(
                e.name,
                EntityState {
                    ssv2: e.ssv2,
                    sim_pose: sim.map(|c| c.pose),
                    velocity: sim.map(|c| c.velocity),
                    angular_velocity: sim.map(|c| c.angular_velocity),
                    velocity_source: sim.map(|c| if c.measured { "measured" } else { "derived" }),
                    command: sim.and_then(|c| c.command),
                    cmd_frame: sim.and_then(|c| c.cmd_frame),
                    control: sim.and_then(|c| c.control),
                    flags,
                },
            );
        }
        let wall_ns = i64::try_from(ep.t0.elapsed().as_nanos()).ok();
        let record = Record::Frame {
            frame: staged.frame,
            sim_time: staged.sim_time,
            sim_time_ns,
            sim_frame,
            wall_ns,
            npc_logic_started: staged.npc_logic_started,
            commands: staged.commands,
            tick_mono_ns: staged.tick.map(|t| t.0),
            tick_return_mono_ns: staged.tick.map(|t| t.1),
            entities,
        };
        if self.try_frame(record.to_line()) {
            let ep = self.episode.as_mut().expect("open");
            ep.frames += 1;
            ep.last_frame = staged.frame;
            ep.last_sim_time = staged.sim_time;
        } else {
            let ep = self.episode.as_mut().expect("open");
            ep.dropped += 1;
            ep.last_frame = staged.frame;
            ep.last_sim_time = staged.sim_time;
            if ep.dropped == 1 {
                tracing::warn!(
                    "Gap trace: writer behind, frame {} dropped (the disk is slow; the count \
                     goes in the trace's end line)",
                    staged.frame
                );
            }
        }
    }

    /// Contacts `collision_monitor` drained, with the other actor's SSv2 name when known:
    /// the ego's sensor's, and tracked NPCs' own (`subject`, roadmap 032 step 5).
    pub fn contacts(&mut self, events: Vec<(RawCollision, Option<String>)>) {
        if events.is_empty() {
            return;
        }
        let Some(ep) = self.open_episode() else {
            return;
        };
        let ego_id = ep.ego_id.unwrap_or(0);
        let records: Vec<Record> = events
            .into_iter()
            .map(|(event, name)| {
                let other_kind = match (event.other_id, &name) {
                    (None, _) => "static",
                    (Some(_), Some(n)) => ep.kinds.get(n).map_or("unknown", |k| k.as_str()),
                    (Some(_), None) => "unknown",
                };
                Record::Contact {
                    frame: event.ssv2_frame,
                    sim_frame: event.carla_frame,
                    sim_time: event.sim_time.max(0.0),
                    ego_id,
                    subject: event.subject,
                    other_id: event.other_id,
                    name,
                    other_type: event.other_type,
                    other_kind,
                    impulse: event.impulse.max(0.0),
                }
            })
            .collect();
        for r in records {
            self.push_line(r);
        }
    }

    /// A signal changed colour at SSv2 frame `frame` (the bridge set it).
    pub fn signal(&mut self, frame: u64, sim_time_ns: i64, opendrive_id: &str, colour: &str) {
        if self.open_episode().is_none() {
            return;
        }
        self.push_line(Record::Signal {
            frame,
            sim_time_ns,
            opendrive_id: opendrive_id.to_string(),
            colour: colour.to_string(),
        });
    }

    /// A knob profile's value at SSv2 frame `frame` (see `Record::Knob`).
    #[allow(clippy::too_many_arguments)]
    pub fn knob(
        &mut self,
        frame: u64,
        sim_time_ns: i64,
        knob: &str,
        commanded: f64,
        applied: Option<f64>,
        sent: bool,
        after_step: bool,
    ) {
        if self.open_episode().is_none() {
            return;
        }
        self.push_line(Record::Knob {
            frame,
            sim_time_ns,
            knob: knob.to_string(),
            commanded,
            applied,
            sent,
            after_step,
        });
    }

    /// A road condition sent at SSv2 frame `frame` and the world's read-back of it (see
    /// `Record::RoadCondition`).
    pub fn road_condition(
        &mut self,
        frame: u64,
        sim_time_ns: i64,
        sent: RoadConditionSent,
        applied: Option<RoadConditionApplied>,
        after_step: bool,
    ) {
        if self.open_episode().is_none() {
            return;
        }
        self.push_line(Record::RoadCondition {
            frame,
            sim_time_ns,
            sent,
            applied,
            after_step,
        });
    }

    /// CARLA restarted: contacts after this point were not seen.
    pub fn mark_incomplete(&mut self) {
        if let Some(ep) = self.episode.as_mut() {
            ep.complete = false;
        }
    }

    /// Close the episode: the `end` line, then the file. A staged frame still unwritten is
    /// dropped silently here -- the caller writes it first when it can.
    pub fn end_episode(&mut self) {
        let Some(ep) = self.episode.take() else {
            return;
        };
        self.push_line(Record::End {
            frame: ep.last_frame,
            sim_time: ep.last_sim_time,
            frames: ep.frames,
            dropped_frames: ep.dropped,
            complete: ep.complete,
        });
        self.push_control(Msg::Close);
        tracing::info!(
            "Gap trace: episode {} ended, {} frame(s), {} dropped",
            ep.episode,
            ep.frames,
            ep.dropped
        );
    }

    /// End the open episode and wait (up to `wait`) for the writer to finish. For process
    /// shutdown, where blocking is allowed.
    pub fn shutdown(&mut self, wait: std::time::Duration) {
        self.end_episode();
        if let Some(tx) = self.tx.take() {
            for msg in self.backlog.drain(..) {
                if tx.send(msg).is_err() {
                    break;
                }
            }
            drop(tx);
        }
        if let Some(handle) = self.writer.take() {
            let deadline = std::time::Instant::now() + wait;
            while !handle.is_finished() && std::time::Instant::now() < deadline {
                std::thread::sleep(std::time::Duration::from_millis(10));
            }
            if handle.is_finished() {
                let _ = handle.join();
            } else {
                tracing::warn!(
                    "Gap trace: writer still busy at shutdown; the last lines may be lost"
                );
            }
        }
    }

    // --- channel ------------------------------------------------------------------------

    fn open_episode(&mut self) -> Option<&mut Episode> {
        if self.episode.is_none() {
            if self.dir.is_some() && !self.warned_closed {
                self.warned_closed = true;
                tracing::warn!(
                    "Gap trace: a record arrived after the episode's end line (an entity \
                     spawned after every entity was despawned?); not recorded"
                );
            }
            return None;
        }
        self.episode.as_mut()
    }

    fn start_writer(&mut self) {
        let (tx, rx) = std::sync::mpsc::sync_channel(CHANNEL_LINES);
        match std::thread::Builder::new()
            .name("gap-trace".into())
            .spawn(move || writer_loop(rx))
        {
            Ok(handle) => {
                self.tx = Some(tx);
                self.writer = Some(handle);
            }
            Err(e) => {
                tracing::warn!("Gap trace: could not start the writer thread ({e}); off");
                self.dir = None;
            }
        }
    }

    /// Send what waits in the backlog; true when it is empty.
    fn flush_backlog(&mut self) -> bool {
        let Some(tx) = self.tx.as_ref() else {
            self.backlog.clear();
            return true;
        };
        while let Some(msg) = self.backlog.pop_front() {
            match tx.try_send(msg) {
                Ok(()) => {}
                Err(TrySendError::Full(msg)) => {
                    self.backlog.push_front(msg);
                    return false;
                }
                Err(TrySendError::Disconnected(_)) => {
                    self.backlog.clear();
                    return true;
                }
            }
        }
        true
    }

    /// A line that must arrive: sent now, or kept in order for later.
    fn push_control(&mut self, msg: Msg) {
        self.backlog.push_back(msg);
        self.flush_backlog();
    }

    fn push_line(&mut self, record: Record) {
        self.push_control(Msg::Line(record.to_line()));
    }

    /// A frame line: sent now, behind the backlog, or dropped. True when sent.
    fn try_frame(&mut self, line: String) -> bool {
        if !self.flush_backlog() {
            return false;
        }
        match self.tx.as_ref().map(|tx| tx.try_send(Msg::Line(line))) {
            Some(Ok(())) => true,
            Some(Err(_)) | None => false,
        }
    }
}

impl Drop for GapTrace {
    fn drop(&mut self) {
        if self.is_on() {
            self.shutdown(std::time::Duration::from_secs(2));
        }
    }
}

/// The writer thread: one file open at a time, flushed whenever the channel runs dry.
fn writer_loop(rx: Receiver<Msg>) {
    let mut file: Option<(PathBuf, std::io::BufWriter<std::fs::File>)> = None;
    let mut failed: Option<PathBuf> = None;
    let close = |file: &mut Option<(PathBuf, std::io::BufWriter<std::fs::File>)>| {
        if let Some((path, mut w)) = file.take() {
            match w.flush() {
                Ok(()) => tracing::info!("Gap trace written: {}", path.display()),
                Err(e) => tracing::warn!("Gap trace {}: {e}", path.display()),
            }
        }
    };
    while let Ok(mut msg) = rx.recv() {
        loop {
            match msg {
                Msg::Open(path) => {
                    close(&mut file);
                    failed = None;
                    match open(&path) {
                        Ok(w) => file = Some((path, w)),
                        Err(e) => {
                            tracing::warn!("Gap trace: cannot create {} ({e})", path.display());
                            failed = Some(path);
                        }
                    }
                }
                Msg::Line(line) => {
                    if let Some((path, w)) = file.as_mut() {
                        if let Err(e) = writeln!(w, "{line}") {
                            tracing::warn!(
                                "Gap trace {}: {e}; rest of episode lost",
                                path.display()
                            );
                            failed = file.take().map(|(p, _)| p);
                        }
                    } else if failed.is_none() {
                        tracing::debug!("Gap trace: line with no file open");
                    }
                }
                Msg::Close => close(&mut file),
            }
            match rx.try_recv() {
                Ok(next) => msg = next,
                Err(_) => break,
            }
        }
        if let Some((_, w)) = file.as_mut() {
            let _ = w.flush();
        }
    }
    close(&mut file);
}

fn open(path: &Path) -> std::io::Result<std::io::BufWriter<std::fs::File>> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    Ok(std::io::BufWriter::new(std::fs::File::create(path)?))
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::{json, Value};

    fn parse(r: &Record) -> Value {
        serde_json::from_str(&r.to_line()).expect("valid JSON")
    }

    fn header(name: &str, kind: Kind, sim_id: u32) -> EntityHeader {
        EntityHeader {
            frame: 0,
            name: name.into(),
            index: 99, // the recorder sets it
            role: if kind == Kind::Ego {
                Role::Ego
            } else {
                Role::Scenario
            },
            kind,
            subtype: "car".into(),
            declared: DeclaredBox {
                center: [1.5, 0.0, 0.75],
                dimensions: [4.5, 2.0, 1.5],
            },
            origin_offset: [1.5, 0.0, 0.0],
            sim_id,
            asset: "vehicle.tesla.model3".into(),
            asset_box: Some(AssetBox {
                location: [0.0, 0.0, 0.72],
                extent: [2.35, 1.05, 0.72],
            }),
        }
    }

    fn hit(frame: u64, other: Option<u32>) -> RawCollision {
        RawCollision {
            ssv2_frame: frame,
            carla_frame: 100 + frame,
            sim_time: 0.05 * frame as f64,
            other_id: other,
            other_type: if other.is_some() {
                "vehicle.tesla.model3".into()
            } else {
                "static.pole".into()
            },
            impulse: 30.0,
            subject: None,
        }
    }

    /// Roadmap 032 step 5: a tracked NPC's own sensor. `subject` names it; a line without
    /// one is the ego's, written exactly as before.
    #[test]
    fn an_npc_sensor_contact_names_its_subject() {
        let (tx, rx) = std::sync::mpsc::sync_channel(100);
        let mut t = GapTrace::with_channel(PathBuf::from("/nonexistent"), tx);
        t.begin_episode(1, "tracked", 0.0, "Town01", 0.05);
        t.entity(header("ego", Kind::Ego, 10));
        t.entity(header("npc_05", Kind::Vehicle, 11));
        t.entity(header("npc_09", Kind::Vehicle, 12));
        let npc = |other: Option<u32>| RawCollision {
            subject: Some("npc_05".into()),
            ..hit(25, other)
        };
        t.contacts(vec![
            (npc(None), None),
            (npc(Some(12)), Some("npc_09".into())),
            (npc(Some(10)), Some("ego".into())),
            (hit(25, None), None),
        ]);
        let v = lines(&rx);
        let contacts: Vec<&Value> = v.iter().filter(|l| l["type"] == "contact").collect();
        assert_eq!(contacts.len(), 4);
        assert_eq!(contacts[0]["subject"], "npc_05");
        assert_eq!(contacts[0]["other_kind"], "static");
        assert_eq!(contacts[0]["ego_id"], 10);
        assert_eq!(contacts[1]["other_kind"], "vehicle");
        assert_eq!(contacts[2]["other_kind"], "ego");
        assert!(contacts[3].get("subject").is_none());
    }

    #[test]
    fn episode_record() {
        let r = Record::Episode {
            schema: SCHEMA,
            episode: 3,
            start_unix: 1_760_000_000.25,
            npc_motion: "tracked",
            map: "Town01".into(),
            step_time: 0.05,
            world_boot_id: None,
        };
        assert_eq!(
            parse(&r),
            json!({"type": "episode", "schema": 4, "episode": 3,
                   "start_unix": 1_760_000_000.25, "npc_motion": "tracked",
                   "map": "Town01", "step_time": 0.05})
        );
        // with the world server's boot id (issue 135)
        let r = Record::Episode {
            schema: SCHEMA,
            episode: 3,
            start_unix: 1_760_000_000.25,
            npc_motion: "tracked",
            map: "Town01".into(),
            step_time: 0.05,
            world_boot_id: Some("0f3c".into()),
        };
        assert_eq!(parse(&r)["world_boot_id"], "0f3c");
    }

    #[test]
    fn entity_record() {
        let mut h = header("truck", Kind::Vehicle, 212);
        assert_eq!(
            parse(&Record::Entity(h.clone())),
            json!({"type": "entity", "frame": 0, "name": "truck", "index": 99,
                   "role": "scenario", "kind": "vehicle", "subtype": "car",
                   "declared": {"center": [1.5, 0.0, 0.75], "dimensions": [4.5, 2.0, 1.5]},
                   "origin_offset": [1.5, 0.0, 0.0], "sim_id": 212,
                   "asset": "vehicle.tesla.model3",
                   "asset_box": {"location": [0.0, 0.0, 0.72], "extent": [2.35, 1.05, 0.72]}})
        );
        h.kind = Kind::MiscObject;
        h.role = Role::Agent;
        h.asset_box = None;
        let v = parse(&Record::Entity(h));
        assert_eq!(v["kind"], "misc_object");
        assert_eq!(v["role"], "agent");
        assert_eq!(v["asset_box"], Value::Null);
    }

    #[test]
    fn frame_record_omits_empty_flags_and_nulls_a_missing_actor() {
        let mut entities = BTreeMap::new();
        entities.insert(
            "ego".to_string(),
            EntityState {
                ssv2: [1.0, 2.0, 0.0, 0.0, 0.0, 0.5],
                sim_pose: Some([1.1, 2.0, 0.03, 0.0, 0.0, 0.5]),
                velocity: Some([4.0, 0.0, 0.0]),
                angular_velocity: Some([0.0, 0.0, 0.2]),
                velocity_source: Some("measured"),
                command: Some(TakenCommand {
                    stamp_ns: 1_000_300_000_000,
                    acceleration: 1.0,
                    velocity: 3.0,
                    tire_angle: 0.0,
                    gear: 2,
                    arrived: 2,
                }),
                cmd_frame: None,
                control: Some(AppliedControl {
                    throttle: 0.25,
                    brake: 0.0,
                    steer: -0.5,
                    hand_brake: false,
                    reverse: false,
                    manual_gear_shift: false,
                    gear: 0,
                }),
                flags: vec![],
            },
        );
        entities.insert(
            "npc".to_string(),
            EntityState {
                ssv2: [5.0, 2.0, 0.0, 0.0, 0.0, 0.0],
                sim_pose: None,
                velocity: None,
                angular_velocity: None,
                velocity_source: None,
                command: None,
                cmd_frame: Some(6),
                control: None,
                flags: vec!["spawn", "contact_hold"],
            },
        );
        let r = Record::Frame {
            frame: 7,
            sim_time: 0.35,
            sim_time_ns: Some(1_000_350_000_000),
            sim_frame: None,
            wall_ns: Some(351_000_000),
            npc_logic_started: Some(true),
            commands: Some(CommandCounts {
                unknown_entity: 1,
                gate_misses: 2,
                malformed: 0,
                stale: 3,
                foreign: 4,
                owner_changes: 1,
            }),
            tick_mono_ns: Some(5_000_000_000),
            tick_return_mono_ns: Some(5_001_200_000),
            entities,
        };
        assert_eq!(
            parse(&r),
            json!({"type": "frame", "frame": 7, "sim_time": 0.35,
                "sim_time_ns": 1_000_350_000_000_i64, "wall_ns": 351_000_000_i64,
                "npc_logic_started": true,
                "commands": {"unknown_entity": 1, "gate_misses": 2, "malformed": 0,
                    "stale": 3, "foreign": 4, "owner_changes": 1}, "tick_mono_ns": 5_000_000_000_i64,
                "tick_return_mono_ns": 5_001_200_000_i64, "entities": {
                "ego": {"ssv2": [1.0, 2.0, 0.0, 0.0, 0.0, 0.5],
                        "sim_pose": [1.1, 2.0, 0.03, 0.0, 0.0, 0.5], "velocity": [4.0, 0.0, 0.0],
                        "angular_velocity": [0.0, 0.0, 0.2], "velocity_source": "measured",
                        "command": {"stamp_ns": 1_000_300_000_000_i64, "acceleration": 1.0,
                                    "velocity": 3.0, "tire_angle": 0.0, "gear": 2,
                                    "arrived": 2},
                        "control": {"throttle": 0.25, "brake": 0.0, "steer": -0.5,
                                    "hand_brake": false, "reverse": false,
                                    "manual_gear_shift": false, "gear": 0}},
                "npc": {"ssv2": [5.0, 2.0, 0.0, 0.0, 0.0, 0.0], "sim_pose": null,
                        "velocity": null, "angular_velocity": null, "velocity_source": null,
                        "cmd_frame": 6, "flags": ["spawn", "contact_hold"]}}})
        );
    }

    #[test]
    fn contact_and_end_records() {
        let r = Record::Contact {
            frame: 1,
            sim_frame: 5021,
            sim_time: 0.05,
            ego_id: 211,
            other_id: None,
            name: None,
            other_type: "static.pole".into(),
            other_kind: "static",
            impulse: 30.0,
            subject: None,
        };
        assert_eq!(
            parse(&r),
            json!({"type": "contact", "frame": 1, "sim_frame": 5021, "sim_time": 0.05,
                   "ego_id": 211, "other_id": null, "name": null, "other_type": "static.pole",
                   "other_kind": "static", "impulse": 30.0})
        );
        let r = Record::Signal {
            frame: 4,
            sim_time_ns: 1_000_200_000_000,
            opendrive_id: "12".into(),
            colour: "red".into(),
        };
        assert_eq!(
            parse(&r),
            json!({"type": "signal", "frame": 4, "sim_time_ns": 1_000_200_000_000_i64,
                   "opendrive_id": "12", "colour": "red"})
        );
        let r = Record::End {
            frame: 9,
            sim_time: 0.45,
            frames: 9,
            dropped_frames: 1,
            complete: false,
        };
        assert_eq!(
            parse(&r),
            json!({"type": "end", "frame": 9, "sim_time": 0.45, "frames": 9,
                   "dropped_frames": 1, "complete": false})
        );
    }

    fn lines(rx: &Receiver<Msg>) -> Vec<Value> {
        let mut out = Vec::new();
        while let Ok(msg) = rx.try_recv() {
            if let Msg::Line(l) = msg {
                out.push(serde_json::from_str(&l).unwrap());
            }
        }
        out
    }

    fn sim(x: f64, vx: f64, measured: bool) -> SimState {
        SimState {
            pose: [x, 0.0, 0.0, 0.0, 0.0, 0.0],
            velocity: [vx, 0.0, 0.0],
            angular_velocity: [0.0, 0.0, 0.0],
            measured,
            command: None,
            cmd_frame: None,
            control: None,
        }
    }

    fn staged(name: &str, sim_id: u32, x: f64, hold: bool) -> StagedEntity {
        StagedEntity {
            name: name.into(),
            sim_id,
            ssv2: [x, 0.0, 0.0, 0.0, 0.0, 0.0],
            contact_hold: hold,
            kinematic: false,
        }
    }

    #[test]
    fn frames_are_paired_one_request_later_flag_spawn_once_and_name_contacts() {
        let (tx, rx) = std::sync::mpsc::sync_channel(100);
        let mut t = GapTrace::with_channel(PathBuf::from("/nonexistent"), tx);
        t.begin_episode(1, "tracked", 1_760_000_000.0, "Town01", 0.05);
        t.entity(header("ego", Kind::Ego, 10));
        t.entity(header("npc", Kind::Vehicle, 11));
        // UpdateEntityStatus 1 stages frame 1; UpdateFrame 1 stamps its time.
        t.stage_frame(
            1,
            vec![staged("ego", 10, 0.0, false), staged("npc", 11, 5.0, false)],
        );
        t.frame_time(1, 0.05);
        // Not due before its tick.
        t.emit_staged(0, |_| panic!("not due"));
        t.emit_staged(1, |id| (id == 10).then_some(sim(0.1, 1.0, true)));
        t.stage_frame(
            2,
            vec![
                staged("ego", 10, 0.1, false),
                StagedEntity {
                    kinematic: true,
                    ..staged("npc", 11, 5.2, true)
                },
            ],
        );
        t.frame_time(2, 0.10);
        t.npc_logic(2, true);
        t.npc_logic(9, false); // not the staged frame: ignored
        t.contacts(vec![
            (hit(2, Some(11)), Some("npc".into())),
            (hit(2, None), None),
            (hit(2, Some(99)), None),
        ]);
        t.emit_staged_at(2, Some(5021), Some(1_000_100_000_000), |_| {
            Some(sim(0.0, 0.0, false))
        });
        t.signal(2, 1_000_100_000_000, "12", "green");
        t.knob(
            2,
            1_000_100_000_000,
            "visibility",
            840.0,
            Some(838.0),
            true,
            false,
        );
        // issue 161: a read-back after the step is marked; the mark is absent when false
        t.knob(2, 1_000_100_000_000, "fog", 500.0, Some(500.0), false, true);
        // 092 K9f-a (schema 4): a road condition sent and read back, then after the step
        let sent = RoadConditionSent {
            friction_scale_factor: 1.0,
            wetness: "dry".into(),
            properties: [("scensim.zone.goal.class".to_string(), "ice".to_string())].into(),
        };
        let applied = RoadConditionApplied {
            friction_scale_factor: 1.0,
            wetness: "dry".into(),
            zones: [(
                "goal".to_string(),
                ZoneApplied {
                    surface_class: "ice".into(),
                    wetness: "dry".into(),
                    water_depth: None,
                    mu: 0.265,
                },
            )]
            .into(),
            // a server without SURFACE_MAP_APPLIED: no key (scensim #30)
            surface_map: None,
        };
        t.road_condition(
            2,
            1_000_100_000_000,
            sent.clone(),
            Some(applied.clone()),
            false,
        );
        // scensim #30: with SURFACE_MAP_APPLIED, the named map in use
        let named = RoadConditionApplied {
            surface_map: Some("mud".into()),
            ..applied
        };
        t.road_condition(2, 1_000_100_000_000, sent, Some(named), true);
        // Staged but never ticked: replaced, then left at the end.
        t.stage_frame(3, vec![]);
        t.end_episode();

        let v = lines(&rx);
        let types: Vec<&str> = v.iter().map(|l| l["type"].as_str().unwrap()).collect();
        assert_eq!(
            types,
            [
                "episode",
                "entity",
                "entity",
                "frame",
                "contact",
                "contact",
                "contact",
                "frame",
                "signal",
                "knob",
                "knob",
                "road_condition",
                "road_condition",
                "end"
            ]
        );
        assert_eq!(
            v[9],
            json!({"type": "knob", "frame": 2, "sim_time_ns": 1_000_100_000_000_i64,
                   "knob": "visibility", "commanded": 840.0, "applied": 838.0, "sent": true})
        );
        assert!(v[9].get("after_step").is_none(), "{}", v[9]);
        assert_eq!(
            v[10],
            json!({"type": "knob", "frame": 2, "sim_time_ns": 1_000_100_000_000_i64,
                   "knob": "fog", "commanded": 500.0, "applied": 500.0, "sent": false,
                   "after_step": true})
        );
        assert_eq!(
            v[11],
            json!({"type": "road_condition", "frame": 2, "sim_time_ns": 1_000_100_000_000_i64,
                   "sent": {"friction_scale_factor": 1.0, "wetness": "dry",
                            "properties": {"scensim.zone.goal.class": "ice"}},
                   "applied": {"friction_scale_factor": 1.0, "wetness": "dry",
                               "zones": {"goal": {"surface_class": "ice", "wetness": "dry",
                                                  "water_depth": null, "mu": 0.265}}}})
        );
        assert_eq!(v[12]["after_step"], true);
        assert_eq!(v[12]["applied"]["surface_map"], "mud");
        // Slots in header order.
        assert_eq!(v[1]["index"], 0);
        assert_eq!(v[2]["index"], 1);
        assert_eq!(v[3]["entities"]["ego"]["velocity_source"], "measured");
        assert_eq!(v[7]["entities"]["ego"]["velocity_source"], "derived");
        assert_eq!(v[7]["sim_time_ns"], 1_000_100_000_000_i64);
        assert_eq!(v[8]["colour"], "green");
        assert_eq!(v[3]["frame"], 1);
        assert_eq!(v[3]["sim_time"], 0.05);
        assert_eq!(v[3]["entities"]["ego"]["flags"], json!(["spawn"]));
        assert_eq!(v[3]["entities"]["npc"]["sim_pose"], Value::Null);
        // The snapshot's simulator frame when known (032 N2), and no key otherwise.
        assert!(v[3].get("sim_frame").is_none());
        assert_eq!(v[7]["sim_frame"], 5021);
        // The bridge's monotonic clock, from the episode's start, never going back (092 K4).
        let (w1, w2) = (
            v[3]["wall_ns"].as_i64().unwrap(),
            v[7]["wall_ns"].as_i64().unwrap(),
        );
        assert!(0 <= w1 && w1 <= w2, "{w1} {w2}");
        // npc_logic_started as the staging status said (092 K2.4), and no key when not told.
        assert!(v[3].get("npc_logic_started").is_none());
        assert_eq!(v[7]["npc_logic_started"], true);
        assert_eq!(v[4]["other_kind"], "vehicle");
        assert_eq!(v[4]["ego_id"], 10);
        assert_eq!(v[5]["other_kind"], "static");
        assert_eq!(v[6]["other_kind"], "unknown");
        assert!(v[7]["entities"]["ego"].get("flags").is_none());
        assert_eq!(
            v[7]["entities"]["npc"]["flags"],
            json!(["contact_hold", "kinematic"])
        );
        assert_eq!(
            v[13],
            json!({"type": "end", "frame": 2, "sim_time": 0.1, "frames": 2,
                                "dropped_frames": 0, "complete": true})
        );
    }

    #[test]
    fn a_full_channel_drops_frames_but_keeps_the_other_lines_in_order() {
        // Room for two messages and nobody reading: the ZMQ thread must never wait.
        let (tx, rx) = std::sync::mpsc::sync_channel(2);
        let mut t = GapTrace::with_channel(PathBuf::from("/nonexistent"), tx);
        t.begin_episode(4, "kinematic", 0.0, "Town01", 0.05); // Open + episode: full
        t.entity(header("ego", Kind::Ego, 1)); // backlog
        for f in 1..=3 {
            t.stage_frame(f, vec![staged("ego", 1, 0.0, false)]);
            t.emit_staged(f, |_| None); // dropped: the backlog goes first
        }
        assert!(matches!(rx.try_recv(), Ok(Msg::Open(_))));
        assert!(matches!(rx.try_recv(), Ok(Msg::Line(_))));
        // Room now: the header goes, then frame 4 behind it.
        t.stage_frame(4, vec![staged("ego", 1, 0.0, false)]);
        t.emit_staged(4, |_| None);
        let v = lines(&rx);
        assert_eq!(v[0]["type"], "entity");
        assert_eq!(v[1]["frame"], 4);
        // `spawn` marks the spawn frame, which was dropped: no later line inherits it.
        assert!(v[1]["entities"]["ego"].get("flags").is_none());
        t.end_episode();
        let v = lines(&rx);
        assert_eq!(v[0]["type"], "end");
        assert_eq!(v[0]["frames"], 1);
        assert_eq!(v[0]["dropped_frames"], 3);
    }

    #[test]
    fn off_records_nothing() {
        let mut t = GapTrace::new(None);
        t.begin_episode(1, "tracked", 0.0, "Town01", 0.05);
        t.entity(header("ego", Kind::Ego, 1));
        t.stage_frame(1, vec![staged("ego", 1, 0.0, false)]);
        assert!(!t.recording());
        assert!(!t.staged_due(5));
        assert!(t.tx.is_none() && t.writer.is_none());
    }

    #[test]
    fn tick_times_ride_the_staged_frame_and_zeros_leave_them_out() {
        let (tx, rx) = std::sync::mpsc::sync_channel(100);
        let mut t = GapTrace::with_channel(PathBuf::from("/nonexistent"), tx);
        t.world_boot_id("6a1f0c2e-1b7d-4c55-9a43-0d2b8e9f1a77");
        t.begin_episode(1, "tracked", 0.0, "Town01", 0.05);
        t.entity(header("ego", Kind::Ego, 1));
        t.stage_frame(1, vec![staged("ego", 1, 0.0, false)]);
        t.tick_times(7_000_000_000, 7_000_900_000);
        t.emit_staged(1, |_| None);
        t.stage_frame(2, vec![staged("ego", 1, 0.0, false)]);
        t.tick_times(0, 0); // a server that does not say
        t.emit_staged(2, |_| None);
        let v = lines(&rx);
        assert_eq!(
            v[0]["world_boot_id"],
            "6a1f0c2e-1b7d-4c55-9a43-0d2b8e9f1a77"
        );
        let frames: Vec<&Value> = v.iter().filter(|l| l["type"] == "frame").collect();
        assert_eq!(frames[0]["tick_mono_ns"], 7_000_000_000_i64);
        assert_eq!(frames[0]["tick_return_mono_ns"], 7_000_900_000_i64);
        assert!(frames[1].get("tick_mono_ns").is_none());
        assert!(frames[1].get("tick_return_mono_ns").is_none());
    }

    /// The format is the Python reader's: write a trace through the real writer thread and
    /// parse it with `scensim_launch/scripts/gap_trace.py`. Cross-language in one test, so a
    /// field renamed on either side fails here without a golden file to keep in step.
    #[test]
    fn a_written_trace_parses_with_the_python_reader() {
        let dir = std::env::temp_dir().join(format!("scensim-gap-trace-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let mut t = GapTrace::new(Some(dir.clone()));
        t.begin_episode(2, "tracked", 1_791_683_599.572, "field", 0.05);
        t.entity(header("ego", Kind::Ego, 10));
        let mut prop = header("barrier", Kind::MiscObject, 12);
        prop.asset_box = None;
        t.entity(prop);
        for f in 1..=5u64 {
            t.stage_frame(
                f,
                vec![
                    staged("ego", 10, f as f64, false),
                    StagedEntity {
                        kinematic: f == 4,
                        ..staged("barrier", 12, 20.0, f == 3)
                    },
                ],
            );
            t.frame_time(f, 0.05 * f as f64);
            // A CARLA frame on every frame but the first (032 N2: optional).
            t.emit_staged_at(
                f,
                (f > 1).then_some(5000 + f),
                Some(1_000_000_000_000 + 50_000_000 * f as i64),
                |id| (id == 10).then_some(sim(f as f64 + 0.1, 2.0, true)),
            );
        }
        t.contacts(vec![
            (hit(4, None), None),
            (
                RawCollision {
                    subject: Some("barrier".into()),
                    ..hit(4, None)
                },
                None,
            ),
        ]);
        t.shutdown(std::time::Duration::from_secs(5));
        let path = dir.join("20261011T015319.572Z_2.jsonl");
        assert!(path.exists(), "{} not written", path.display());

        let python = match std::process::Command::new("python3")
            .arg("--version")
            .output()
        {
            Ok(o) if o.status.success() => "python3",
            _ => {
                eprintln!(
                    "SKIPPED: python3 not found; the trace was not checked against gap_trace.py"
                );
                return;
            }
        };
        // The reader is the scenario bridge's (its gap oracle's); its `just test` points
        // SCENSIM_GAP_TRACE_READER_DIR at it. Built on its own, this repository has no reader.
        let Some(scripts) = std::env::var_os("SCENSIM_GAP_TRACE_READER_DIR").map(PathBuf::from)
        else {
            eprintln!("SKIPPED: SCENSIM_GAP_TRACE_READER_DIR unset; the trace was not checked against gap_trace.py");
            return;
        };
        let script = r#"
import sys
sys.path.insert(0, sys.argv[1])
import gap_trace
t = gap_trace.load_trace(sys.argv[2])
assert t.episode.episode == 2 and t.episode.npc_motion == "tracked", t.episode
assert t.episode.schema == 4 and t.episode.map == "field" and t.episode.step_time == 0.05
assert sorted(t.entities) == ["barrier", "ego"], t.entities
assert t.entities["barrier"].asset_box is None
assert t.entities["ego"].index == 0 and t.entities["barrier"].index == 1
assert t.entities["ego"].role == "ego" and t.entities["ego"].sim_id == 10
assert [f.frame for f in t.frames] == [1, 2, 3, 4, 5]
assert [f.sim_frame for f in t.frames] == [None, 5002, 5003, 5004, 5005]
assert t.frames[1].sim_time_ns == 1_000_100_000_000
assert t.frames[0].entities["ego"].spawn and not t.frames[1].entities["ego"].spawn
assert t.frames[2].entities["barrier"].contact_hold
assert t.frames[3].entities["barrier"].kinematic and not t.frames[2].entities["barrier"].kinematic
assert t.frames[0].entities["barrier"].sim_pose is None
assert abs(t.frames[4].entities["ego"].sim_pose.x - 5.1) < 1e-9
assert t.frames[4].entities["ego"].velocity_source == "measured"
assert len(t.contacts) == 2 and t.contacts[0].other_kind == "static" and t.contacts[0].ego_id == 10
assert t.contacts[0].subject is None and t.contacts[1].subject == "barrier"
assert t.end.frames == 5 and t.end.dropped_frames == 0 and t.end.complete
print("ok")
"#;
        let out = std::process::Command::new(python)
            .arg("-c")
            .arg(script)
            .arg(&scripts)
            .arg(&path)
            .output()
            .expect("run python3");
        let _ = std::fs::remove_dir_all(&dir);
        assert!(
            out.status.success(),
            "gap_trace.py rejected the trace:\n{}{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
    }
}
