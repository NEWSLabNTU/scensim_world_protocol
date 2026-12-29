"""`World`: what a simulator implements to be driven over the world protocol (roadmap 046).

Subclass it, set the class attributes, implement the core methods, and hand an instance to
`scensim_world_server.server.WorldServer` (or run `scensim_world_server.server.run`). The shell does
the protocol: versions, the owner lease, handles, validation, the clock, timing. A method
raises to refuse; its message is the error the bridge passes on to SSv2.

Frames are the protocol's: the world frame is right-handed and Z-up, metres and radians; the
bridge has taken the map origin off. Poses are ``((x, y, z), (qw, qx, qy, qz))`` at the
SSv2 entity origin, twists ``((vx, vy, vz), (wx, wy, wz))`` in the world frame at the entity
origin.
"""
from typing import NamedTuple, Optional


class Drive(NamedTuple):
    """What a step does with one body (`EntityPose`): a kinematic body goes to `pose`; a
    tracked one takes `twist`, after being put at `pose` when `teleport`; `kinematic` hands
    it to kinematic from this step on (then it goes to `pose`). An `EXTERNAL` body's drive is
    empty."""

    pose: Optional[tuple] = None
    twist: Optional[tuple] = None
    teleport: bool = False
    kinematic: bool = False


class World:
    """A simulator's world, driven by the bridge. The core is `load`, `spawn`, `despawn` and
    `step`; the rest goes with a capability."""

    #: The simulator, as the map directory's `<name>/world.yaml` names it.
    simulator_name = "unknown"
    #: What the server offers beyond the core: names from `protocol.CAPABILITY`
    #: (`SIGNALS`, `TRACKED_MOTION`, `CONTACTS`, ...).
    capabilities = ()
    #: The longest physics step the simulator takes, s; the bridge splits SSv2's step into
    #: substeps no longer than this. 0: it takes SSv2's step whole.
    max_physics_dt = 0.0

    @property
    def simulator_version(self):
        """For the log."""
        return ""

    def ready(self):
        """`(ready, why not)`: whether a world can be loaded now."""
        return True, ""

    def load(self, world, ground_paths, signals, request=None):
        """Replace the environment with `world` (the `world.yaml`'s string; empty: the
        default) and remove every entity. `signals` are the map's traffic signals (dicts:
        ``way_id``, ``regulatory_element_ids``, ``opendrive_id``, ``position`` or None), every
        one green until set; empty unless `SIGNALS`. `request` is the `LoadWorld` itself, for
        what else it carries (the map directory, the step time, the run's seed: `request.seed`
        when `request.has_seed`, which wins over the world's own config, scensim #29).

        May return ``{"seed": int, "seed_source": "run" | "config" | "none"}``, what it seeded
        its randomness from (the reply reports it); None: it does not say."""
        raise NotImplementedError

    def spawn(self, handle, name, kind, subtype, center, dims, pose, model="", motion="KINEMATIC"):
        """One body: `kind` ``EGO``, ``VEHICLE``, ``PEDESTRIAN`` or ``MISC_OBJECT``; the box
        `center` (from the entity origin) and `dims`; `motion` ``KINEMATIC``, ``TRACKED``
        (`TRACKED_MOTION`) or ``EXTERNAL`` (the ego). May return a dict for the reply's
        `Body` (``model``, ``box_location``, ``box_extent``, ``origin_offset``, ``wheels``:
        ``(front_x, rear_x, track, radius)`` in the entity frame, for a vehicle whose wheels
        the world knows; ``spec_hash``, the vehicle spec it built the body from); None: the
        declared box at the entity origin."""
        raise NotImplementedError

    def despawn(self, handle):
        raise NotImplementedError

    def step(self, drives, substeps, dt, render, sim_time):
        """Apply ``{handle: Drive}`` (``sim_time`` is the clock at the step's start), run
        `substeps` physics steps of `dt`, and return ``[(handle, pose, twist[, command])]`` for
        every entity (``twist`` None where the simulator has none; ``command``, for an ego whose
        vehicle interface the server runs, the dict of `TakenCommand`'s fields it ran, or None)
        and ``[(handle, other,
        other_path, impulse[, other_type])]`` for the contacts (``other`` 0: the environment;
        ``other_type``, when given, the other body's kind, e.g. ``wheel_on_rock:<wheel>`` for a
        wheel standing on a rock, scensim issue 203)."""
        raise NotImplementedError

    def set_signals(self, colours):
        """`SIGNALS`: ``{opendrive_id: colour}``, colour ``OFF``, ``RED``, ``AMBER`` or
        ``GREEN``, from the next step on."""
        raise NotImplementedError("this simulator has no traffic signals")

    def get_signals(self, opendrive_ids):
        """`SIGNALS`: ``{opendrive_id: colour}``, the colour each lamp in `opendrive_ids`
        shows now (every lamp it holds a colour for, when empty), read from the simulator, not
        from what `set_signals` was told. Raise ValueError naming an id it has no lamp for."""
        raise NotImplementedError("this simulator has no traffic signals")

    def set_road_condition(self, friction_scale, wetness, properties):
        """`ROAD_CONDITION`: OpenSCENARIO's road condition, the whole road state from the next
        step on (`wetness` one of OpenSCENARIO's levels; `properties` the `scensim.` ones,
        name to string). Raise ValueError, listing every problem, for what cannot be
        applied, and change nothing then. `load` and `reset` go back to the default."""
        raise NotImplementedError("this simulator has no road condition")

    def set_environment(self, weather, time_of_day, sim_time=0.0):
        """`ENVIRONMENT`: the scenario's weather and time of day, from the next step on.
        `weather`: the parts given, each replacing that part (``cloud_cover_oktas``, ``sun``
        (azimuth, elevation, illuminance), ``fog_visual_range``, ``precipitation`` (``dry``,
        ``rain`` or ``snow``, mm/h), ``wind`` (direction, speed)), or None; `time_of_day`:
        ``hours``, ``day_of_year``, ``animation``, ``date_time``, or None. `sim_time`: the
        clock now. Raise ValueError, listing every problem, for what cannot be shown, and change
        nothing then. `load` and `reset` go back to the world's own."""
        raise NotImplementedError("this simulator has no weather or time of day")

    def applied_environment(self):
        """`ENVIRONMENT_APPLIED` (092 K9): the weather the world shows now, read back from the
        simulator, as `set_environment`'s `weather` dict (the same keys and units), for the parts
        the scenario has set. Asked right after each `set_environment`."""
        raise NotImplementedError("this simulator has no weather read-back")

    def applied_road_condition(self, zone_ids):
        """`ROAD_CONDITION_APPLIED` (092 K9f-a, 086 C7): the road state the world applies now,
        read back from the simulator: ``{"friction_scale_factor": float, "wetness": level,
        "zones": {id: {"surface_class", "wetness", "water_depth" (None: none), "mu"}}}``, the
        zones those of `zone_ids` (the ones the condition named; only with ``ROAD_ZONES``).
        With ``SURFACE_MAP_APPLIED`` (scensim #30) also ``"surface_map"``: the named map in use
        (its ``scensim.surface_map``), "" for the map's own surfaces. Asked right after each
        `set_road_condition`."""
        raise NotImplementedError("this simulator has no road condition read-back")

    def set_weather(self, preset, parameters):
        """`WEATHER`: a preset by this simulator's name for it (non-empty: it wins), or
        `parameters` by name ({name: value}; those not named keep their values). Keep it, and
        apply it again after every `load`. Return the weather now, as `get_weather` does. Raise
        ValueError, naming the valid presets or parameters, for an unknown one, and change
        nothing then."""
        raise NotImplementedError("this simulator has no weather service")

    def get_weather(self):
        """`WEATHER`: the weather now, `(preset, {name: value})`: the preset it matches ("" if
        none) and every parameter, by this simulator's names."""
        raise NotImplementedError("this simulator has no weather service")

    def initial_speed_taken(self, handle, speed):
        """``INITIAL_SPEED``: the shell took a start speed for the entity, before its start
        (scensim issue 204); `set_initial_speed` hands it over right before the start step. A
        world may prepare now (CARLA releases a parked car's brakes, which take frames to let
        go); raising refuses the request. Default: nothing to prepare."""

    def set_initial_speed(self, handle, speed):
        """``INITIAL_SPEED`` (scensim issue 204): start the entity at `speed` (m/s, along its
        spawn heading) from the step that follows. The shell calls it right before the entity's
        start step, the first once SSv2's NPC logic has started, having checked the handle, that
        the simulator moves it, and that the speed is finite and >= 0; through the steps
        before, the body is at rest."""
        raise NotImplementedError("this simulator does not start entities at speed")

    def set_door(self, handle, door, open):
        """``DOORS`` (scensim #387): open (`open`) or close a vehicle's door, from the next step.
        `door`: "FL", "FR", "RL", "RR" or "ALL". The shell has checked the capability, the
        handle and that the entity is a vehicle. Return `(result, detail)`: "APPLIED", or
        "UNSUPPORTED_VEHICLE" for a model without doors, with why in `detail`."""
        return "UNSUPPORTED_SIMULATOR", "doors are not offered by this server"

    def reset(self, handles):
        """A new owner, or the old one released the world: every entity goes. The world
        stays loaded."""
        for handle in handles:
            self.despawn(handle)

    def close(self):
        """The server is stopping."""
