//! `RemoteBackend` against an in-process world server: a REP socket on a thread that keeps
//! poses exactly, steps a clock, and reports a contact while the ego and another body are
//! within 1 m. Two stand-ins: one shaped like the Isaac server (the bridge tracks, the
//! bridge reads back), one like the CARLA server (`TRACKS_TARGETS`, `READS_BACK`).

use super::*;
use crate::proto::geometry_msgs::{Point, Quaternion};
use prost::Message;
use std::collections::HashMap;

/// What the stand-in server does with a request; `None` never answers.
type Behaviour = Box<dyn FnMut(&wire::Request) -> Option<wire::Reply> + Send>;

fn ok(reply: Option<wire::reply::Reply>) -> wire::Reply {
    wire::Reply {
        ok: true,
        error: String::new(),
        reply,
        fatal: false,
    }
}

fn refused(error: &str, fatal: bool) -> wire::Reply {
    wire::Reply {
        ok: false,
        error: error.into(),
        reply: None,
        fatal,
    }
}

const ISAAC_LIKE: &[wire::Capability] = &[
    wire::Capability::Signals,
    wire::Capability::TrackedMotion,
    wire::Capability::Contacts,
    wire::Capability::RoadCondition,
    wire::Capability::Environment,
];

const CARLA_LIKE: &[wire::Capability] = &[
    wire::Capability::Signals,
    wire::Capability::TracksTargets,
    wire::Capability::ReadsBack,
    wire::Capability::Autopilot,
    wire::Capability::AgentVehicles,
    wire::Capability::Weather,
    wire::Capability::Contacts,
    wire::Capability::RoadCondition,
    wire::Capability::Environment,
];

const CARLA_LIKE_STARTS: &[wire::Capability] = &[
    wire::Capability::Signals,
    wire::Capability::TracksTargets,
    wire::Capability::ReadsBack,
    wire::Capability::Autopilot,
    wire::Capability::AgentVehicles,
    wire::Capability::Contacts,
    wire::Capability::InitialSpeed,
];

/// A server that behaves as the real ones do, as far as the backend can tell, with
/// `caps`. Under `READS_BACK` it reads the ego back at x + 0.5 and reports a sample for
/// every server-tracked body.
fn honest_with(caps: &'static [wire::Capability], instance: &'static str) -> Behaviour {
    let mut next = 1u32;
    // handle -> (pose, ego)
    let mut bodies: HashMap<u32, (wire::Pose, bool)> = HashMap::new();
    let mut velocity: HashMap<u32, [f64; 3]> = HashMap::new();
    let mut staged: Vec<wire::EntityPose> = Vec::new();
    let mut server_tracked: Vec<u32> = Vec::new();
    // COMMANDED bodies: each step answers the previous frame's command (092 K12, lag 1)
    let mut commanded: Vec<u32> = Vec::new();
    let mut time = 0.0;
    let mut frame = 0u64;
    let reads_back = caps.contains(&wire::Capability::ReadsBack);
    Box::new(move |req| {
        use wire::request::Request as R;
        Some(match req.request.clone()? {
            R::Hello(h) => ok(Some(wire::reply::Reply::Hello(wire::HelloReply {
                protocol_version: h.protocol_version,
                simulator_version: "stand-in 1".into(),
                simulator_name: "stand-in".into(),
                capabilities: caps.iter().map(|c| *c as i32).collect(),
                owner: req.client.clone(),
                instance: instance.into(),
                max_physics_dt: if reads_back { 0.0 } else { 1.0 / 60.0 },
                ready: true,
                not_ready_reason: String::new(),
                // the host's boot, naming the clock of the tick stamps below (issue 135 step 3)
                boot_id: "stand-in-boot".into(),
            }))),
            R::LoadWorld(l) => {
                bodies.clear();
                // seeds as CARLA's world server does (scensim #29): the run's, else its config's
                let (seed, seed_source) = if l.has_seed {
                    (l.seed, "run")
                } else {
                    (2017, "config")
                };
                ok(Some(wire::reply::Reply::LoadWorld(wire::LoadWorldReply {
                    sim_time_ns: (time * 1e9_f64).round() as i64,
                    episode_id: 1,
                    seed,
                    seed_source: seed_source.into(),
                })))
            }
            R::Spawn(s) => {
                let h = next;
                next += 1;
                bodies.insert(h, (s.pose.unwrap(), s.kind == wire::Kind::Ego as i32));
                if s.motion == wire::Motion::Commanded as i32 {
                    commanded.push(h);
                }
                if s.motion == wire::Motion::Tracked as i32 {
                    if reads_back {
                        server_tracked.push(h);
                    } else {
                        velocity.insert(h, [0.0; 3]);
                    }
                }
                ok(Some(wire::reply::Reply::Spawn(wire::SpawnReply {
                    handle: h,
                    body: Some(wire::Body {
                        sim_id: if reads_back { 1000 + h } else { 0 },
                        model: "stand-in:box".into(),
                        ..Default::default()
                    }),
                })))
            }
            R::Despawn(d) => {
                bodies.remove(&d.handle);
                velocity.remove(&d.handle);
                ok(None)
            }
            R::Apply(a) => {
                staged = a.poses.clone();
                let mut reply = wire::ApplyReply::default();
                if reads_back {
                    for (h, (p, ego)) in &bodies {
                        if *ego {
                            let mut p = *p;
                            p.position.as_mut().unwrap().x += 0.5;
                            reply.read_back.push(wire::ReadBack {
                                handle: *h,
                                pose: Some(p),
                                twist: Some(wire::Twist {
                                    linear: v3([3.0, 0.0, 0.0]),
                                    angular: v3([0.0; 3]),
                                }),
                                accel: v3([0.25, 0.0, 0.0]),
                                linear_jerk: 0.5,
                                cmd_frame: 0,
                            });
                        }
                    }
                    for p in &a.poses {
                        if server_tracked.contains(&p.handle) {
                            reply.tracking.push(wire::TrackingSample {
                                handle: p.handle,
                                held: true,
                                measured: true,
                                error: 0.125,
                                has_yaw_error: true,
                                yaw_error: 1.5,
                                start_held: true,
                                ..Default::default()
                            });
                        }
                    }
                }
                ok(Some(wire::reply::Reply::Apply(reply)))
            }
            R::Step(s) => {
                let span = if reads_back {
                    0.05
                } else {
                    s.substeps as f64 * s.dt
                };
                for p in std::mem::take(&mut staged) {
                    if p.kinematic {
                        velocity.remove(&p.handle);
                    }
                    let tracked = velocity.contains_key(&p.handle);
                    let Some(body) = bodies.get_mut(&p.handle) else {
                        continue;
                    };
                    if let Some(pose) = p.pose {
                        if !tracked || p.teleport {
                            body.0 = pose;
                        }
                    }
                    if let (true, Some(t)) = (tracked, p.twist) {
                        // A tracked body moves at the velocity it is given, exactly.
                        let v = t.linear.unwrap();
                        let pos = body.0.position.as_mut().unwrap();
                        pos.x += v.x * span;
                        pos.y += v.y * span;
                        velocity.insert(p.handle, [v.x, v.y, v.z]);
                    }
                }
                time += span;
                frame += 1;
                let x = |p: &wire::Pose| p.position.unwrap().x;
                let mut contacts = Vec::new();
                for (h, (p, ego)) in &bodies {
                    for (o, (q, _)) in &bodies {
                        if *ego && h != o && (x(p) - x(q)).abs() < 1.0 {
                            contacts.push(wire::Contact {
                                handle: *h,
                                other: *o,
                                other_path: format!("/World/entities/e{o}"),
                                impulse: 1.0,
                                ..Default::default()
                            });
                        }
                    }
                }
                ok(Some(wire::reply::Reply::Step(wire::StepReply {
                    sim_time: time,
                    frame,
                    episode_id: 1,
                    states: bodies
                        .iter()
                        .map(|(h, (p, ego))| wire::EntityState {
                            handle: *h,
                            pose: Some(*p),
                            twist: velocity.get(h).map(|v| wire::Twist {
                                linear: v3(*v),
                                angular: v3([0.0; 3]),
                            }),
                            // the ego's vehicle interface ran the frame's command (092 K2.4)
                            command: ego.then(|| wire::TakenCommand {
                                stamp_ns: 1_000_000_000_000 + frame as i64,
                                acceleration: 1.0,
                                velocity: 3.0,
                                arrived: 1,
                                ..Default::default()
                            }),
                            cmd_frame: if commanded.contains(h) { frame - 1 } else { 0 },
                            // the control the server held for the ego's vehicle (issue 135)
                            applied_control: ego.then_some(wire::AppliedControl {
                                throttle: 0.25,
                                steer: -0.5,
                                ..Default::default()
                            }),
                        })
                        .collect(),
                    contacts,
                    sim_time_ns: 0,
                    tick_seconds: 0.0005,
                    // a COMMANDS server's counts: one gate miss a frame, here
                    command_counts: caps.contains(&wire::Capability::Commands).then_some(
                        wire::CommandCounts {
                            unknown_entity: 0,
                            gate_misses: frame,
                            malformed: 0,
                            stale: 0,
                            // scensim #178: refused commands and owner changes reach the trace
                            foreign: 2,
                            owner_changes: 1,
                        },
                    ),
                    // CLOCK_MONOTONIC around the tick, ns (issue 135 step 3): 1 us a tick
                    tick_start_mono_ns: 5_000_000_000 + frame as i64 * 1_000_000,
                    tick_return_mono_ns: 5_000_001_000 + frame as i64 * 1_000_000,
                    // the read-backs after the step (issue 161): `lagging` fills them
                    environment_applied: None,
                    road_condition_applied: None,
                })))
            }
            R::SetGoal(_)
            | R::SetInitialSpeed(_)
            | R::SetStepTime(_)
            | R::Shutdown(_)
            | R::SetSignals(_)
            | R::SetRoadCondition(_)
            | R::SetEnvironment(_)
            | R::Release(_) => ok(None),
            R::SetWeather(_) | R::GetWeather(_) => ok(Some(wire::reply::Reply::Weather(
                wire_form::reply(&WeatherReply::ok(clear_noon(), "applied")),
            ))),
            R::GetSignals(_) => ok(Some(wire::reply::Reply::Signals(Default::default()))),
            // a server without DOORS answers every SetDoor so (scensim #387)
            R::SetDoor(_) => ok(Some(wire::reply::Reply::Door(wire::DoorReply {
                result: wire::DoorResult::DoorUnsupportedSimulator as i32,
                detail: "doors are not offered by this server".into(),
            }))),
        })
    })
}

fn honest() -> Behaviour {
    honest_with(ISAAC_LIKE, "one")
}

/// Serve `behaviour` on a port the OS picks; the endpoint.
fn server(mut behaviour: Behaviour) -> String {
    let ctx = zmq::Context::new();
    let socket = ctx.socket(zmq::REP).unwrap();
    socket.bind("tcp://127.0.0.1:*").unwrap();
    let endpoint = socket.get_last_endpoint().unwrap().unwrap();
    std::thread::spawn(move || {
        let _ctx = ctx;
        loop {
            let Ok(bytes) = socket.recv_bytes(0) else {
                return;
            };
            let req = wire::Request::decode(bytes.as_slice()).unwrap();
            match behaviour(&req) {
                Some(reply) => socket.send(reply.encode_to_vec(), 0).unwrap(),
                // Never answer: the REP socket cannot take another request either.
                None => loop {
                    std::thread::park();
                },
            }
        }
    });
    endpoint
}

/// A backend whose NPCs are kinematic, posed by SSv2.
fn backend(endpoint: &str) -> RemoteBackend {
    backend_with(endpoint, NpcMotion::Kinematic)
}

fn backend_with(endpoint: &str, motion: NpcMotion) -> RemoteBackend {
    let mut config = BridgeConfig {
        npc_motion: motion,
        ..Default::default()
    };
    config.world.endpoint = endpoint.to_string();
    config.world.request_timeout_seconds = 1;
    config.contact_report_dir = Some(contact_report::OFF.to_string());
    // No relay: an ego spawn asks its agent's spec_hash, and must not reach a live relay.
    config.agent_relay = "tcp://127.0.0.1:9".into();
    let shutdown = AtomicBool::new(false);
    connect(config, &shutdown).unwrap().expect("connected")
}

fn pose(x: f64, y: f64) -> Pose {
    Pose {
        position: Some(Point { x, y, z: 0.0 }),
        orientation: Some(Quaternion {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        }),
    }
}

fn vehicle(name: &str, driver: Driver, x: f64) -> SpawnRequest {
    SpawnRequest {
        name: name.into(),
        asset_key: String::new(),
        pose: Some(pose(x, 0.0)),
        bounding_box: None,
        kind: EntityKind::Vehicle {
            driver,
            subtype: crate::proto::traffic_simulator_msgs::entity_subtype::Enum::Car,
            axles: None,
            performance: None,
            wheels: None,
        },
    }
}

fn episode() -> Episode {
    Episode {
        step_time: 0.05,
        realtime_factor: 1.0,
        lanelet2_map_path: "/nonexistent/Town01/lanelet2_map.osm".into(),
    }
}

fn status(name: &str, x: f64) -> EntityStatus {
    EntityStatus {
        name: name.into(),
        action_status: None,
        pose: Some(pose(x, 0.0)),
    }
}

fn batch(entities: Vec<EntityStatus>) -> StatusBatch {
    StatusBatch {
        entities,
        npc_logic_started: true,
        overwrite_ego_status: false,
    }
}

#[test]
fn a_frame_carries_the_poses_and_reads_the_ego_back() {
    let mut b = backend(&server(honest()));
    assert_eq!(b.server.name, "stand-in");
    assert_eq!(b.initialize(&episode()), Ok(0));
    b.spawn(&vehicle("ego", Driver::Ego, 0.0)).unwrap();
    b.spawn(&vehicle("npc", Driver::Scenario, -10.0)).unwrap();
    assert_eq!(b.entity_count(), 2);

    // The NPC's pose goes out with Apply; the ego, not driven by SSv2, is read back.
    for frame in 1..=3 {
        let out = b.update_entity_status(batch(vec![
            status("ego", 99.0),
            status("npc", -10.0 + frame as f64),
        ]));
        assert_eq!(out.failure, None);
        let ego = out.entities.iter().find(|e| e.name == "ego").unwrap();
        assert_eq!(ego.pose.unwrap().position.unwrap().x, 0.0, "the ego stands");
        // The ego is listed with no drive: the simulator moves it.
        let sent = &b.sent[&b.entities["ego"].handle];
        assert!(sent.pose.is_none() && sent.twist.is_none());
        let t = b.update_frame(0.05 * frame as f64).unwrap();
        assert_eq!(t, 50_000_000 * frame);
    }
    assert_eq!(b.entities["npc"].pose.position.unwrap().x, -7.0);
    // 1 m/s along x, 20 frames a second: the NPC's motion is differenced from its poses.
    assert!((b.entities["npc"].motion.body[0] - 20.0).abs() < 1e-9);
    // The server's own stepping time (0.5 ms a step here), never more than the round trip.
    let tick = b.take_tick_time().as_secs_f64();
    assert!(tick > 0.0 && tick <= 0.0015 + 1e-9, "{tick}");

    // SSv2 drives the ego (a trajectory): its pose goes out too, and comes back from the
    // server.
    b.update_entity_status(StatusBatch {
        entities: vec![status("ego", 2.0)],
        npc_logic_started: true,
        overwrite_ego_status: true,
    });
    b.update_frame(0.2).unwrap();
    assert_eq!(b.entities["ego"].pose.position.unwrap().x, 2.0);
}

#[test]
fn a_server_that_reads_back_and_tracks_is_believed() {
    let mut b = backend_with(&server(honest_with(CARLA_LIKE, "one")), NpcMotion::Tracked);
    b.initialize(&episode()).unwrap();
    b.spawn(&vehicle("ego", Driver::Ego, 0.0)).unwrap();
    b.spawn(&vehicle("npc", Driver::Scenario, -10.0)).unwrap();
    assert_eq!(b.entities["npc"].mover, Mover::ServerTracked);
    assert!(b.entities["npc"].tracked.is_none(), "no bridge law");
    // One step of the whole frame: the server splits it.
    assert_eq!((b.substeps, b.dt), (1, 0.05));
    let out = b.update_entity_status(batch(vec![
        status("ego", 99.0),
        EntityStatus {
            action_status: Some(ActionStatus {
                twist: Some(geometry_msgs::Twist {
                    linear: Some(geometry_msgs::Vector3 {
                        x: 4.0,
                        y: 0.0,
                        z: 0.0,
                    }),
                    angular: None,
                }),
                ..Default::default()
            }),
            ..status("npc", -9.0)
        },
    ]));
    assert_eq!(out.failure, None);
    // The ego as the server read it: its pose, twist, acceleration and jerk.
    let ego = out.entities.iter().find(|e| e.name == "ego").unwrap();
    assert_eq!(ego.pose.unwrap().position.unwrap().x, 0.5);
    let a = ego.action_status.as_ref().unwrap();
    assert_eq!(a.twist.unwrap().linear.unwrap().x, 3.0);
    assert_eq!(a.accel.unwrap().linear.unwrap().x, 0.25);
    assert_eq!(a.linear_jerk, 0.5);
    // The NPC: SSv2's pose and twist go to the server, which tracks it; SSv2's echoed.
    let npc = &b.sent[&b.entities["npc"].handle];
    assert_eq!(npc.pose.unwrap().position.unwrap().x, -9.0);
    assert_eq!(npc.ssv2_twist.unwrap().linear.unwrap().x, 4.0);
    assert!(npc.twist.is_none());
    let echoed = out.entities.iter().find(|e| e.name == "npc").unwrap();
    assert_eq!(echoed.pose.unwrap().position.unwrap().x, -9.0);
    // The server's tracking sample is counted.
    let s = b.entities["npc"].server_stats.as_ref().unwrap().summary();
    assert_eq!(s.frames, 1);
    assert_eq!(s.error_max, 0.125);
    // A logic start the server held back is counted, and named in the contact report's row
    // (scensim issue 246).
    assert_eq!(s.start_held, 1);
    let row = b
        .tracking_rows()
        .into_iter()
        .find(|r| r.name == "npc")
        .unwrap();
    assert_eq!(row.start_held, 1);
    // The simulator's own id names it.
    assert_eq!(b.entities["npc"].sim_id, 1002);
}

#[test]
fn a_read_back_keeps_the_action_ssv2_named() {
    // SSv2 takes a non-ego's whole status from the reply, `current_action` too; the
    // simulator knows the motion, not the action.
    for (srv, motion) in [
        (server(honest_with(CARLA_LIKE, "one")), NpcMotion::Tracked),
        (server(honest()), NpcMotion::Kinematic),
    ] {
        let mut b = backend_with(&srv, motion);
        b.initialize(&episode()).unwrap();
        b.spawn(&vehicle("ego", Driver::Ego, 0.0)).unwrap();
        let out = b.update_entity_status(batch(vec![EntityStatus {
            action_status: Some(ActionStatus {
                current_action: "follow_lane".into(),
                ..Default::default()
            }),
            ..status("ego", 99.0)
        }]));
        assert_eq!(out.failure, None);
        let ego = out.entities.iter().find(|e| e.name == "ego").unwrap();
        assert_eq!(
            ego.action_status.as_ref().unwrap().current_action,
            "follow_lane"
        );
    }
}

#[test]
fn the_egos_contacts_are_counted_per_other_entity() {
    let mut b = backend(&server(honest()));
    b.initialize(&episode()).unwrap();
    b.spawn(&vehicle("ego", Driver::Ego, 0.0)).unwrap();
    b.spawn(&vehicle("npc", Driver::Scenario, -3.0)).unwrap();
    for x in [-2.0, -0.5, 0.0, 0.5, 2.0] {
        b.update_entity_status(batch(vec![status("npc", x)]));
        b.update_frame(0.0).unwrap();
    }
    let run = b.ego_run.as_ref().unwrap();
    assert_eq!(run.contacts.len(), 1);
    let c = &run.contacts[0].2;
    assert_eq!(c.name.as_deref(), Some("npc"));
    assert_eq!(c.other_type, "vehicle");
    assert_eq!((c.count, c.first_ssv2_frame), (3, 2));
}

#[test]
fn what_the_server_does_not_offer_is_an_honest_failure() {
    let mut b = backend(&server(honest()));
    b.initialize(&episode()).unwrap();
    for (driver, needs) in [
        (Driver::SimulatorAutopilot, "AUTOPILOT"),
        (Driver::Agent, "AGENT_VEHICLES"),
    ] {
        let e = b.spawn(&vehicle("bg", driver, 0.0)).unwrap_err();
        assert!(matches!(e, BackendError::Unsupported(_)), "{e:?}");
        assert!(e.to_string().contains(needs), "{e}");
    }
    assert_eq!(b.update_traffic_lights(&[]), Ok(()));
    // A signal the map's table does not have is warned about, not a failure.
    let light = TrafficSignal {
        id: 43763,
        ..Default::default()
    };
    assert_eq!(b.update_traffic_lights(&[light]), Ok(()));
    assert!(matches!(
        b.attach_sensor(Sensor::Lidar),
        Err(BackendError::Unsupported(_))
    ));
    assert!(!b.get_weather().success);
    assert!(b
        .set_weather(crate::weather::decode_request("ClearNoon", &[], &[]).unwrap())
        .message
        .contains("no weather"));
    // Unknown names fail, by name.
    let out = b.update_entity_status(batch(vec![status("ghost", 0.0)]));
    assert!(out.failure.unwrap().contains("'ghost'"));
    assert!(b
        .despawn("ghost")
        .unwrap_err()
        .to_string()
        .contains("'ghost' not found"));
    // A goal for an entity SSv2 drives.
    b.spawn(&vehicle("npc", Driver::Scenario, 0.0)).unwrap();
    let goal = Goal {
        waypoints: vec![pose(10.0, 0.0)],
        clear: false,
        target_speed: None,
    };
    let e = b.update_entity_goal("npc", &goal).unwrap_err();
    assert!(e.to_string().contains("not driven by the simulator"), "{e}");
    // One ego.
    b.spawn(&vehicle("ego", Driver::Ego, 0.0)).unwrap();
    let e = b.spawn(&vehicle("ego2", Driver::Ego, 5.0)).unwrap_err();
    assert!(e.to_string().contains("ego 'ego' already exists"), "{e}");
}

fn road(f: f64, wetness: &str, props: &[(&str, &str)]) -> Environment {
    Environment {
        road_condition: Some(crate::backend::RoadCondition {
            friction_scale_factor: f,
            wetness: wetness.into(),
            properties: props
                .iter()
                .map(|(k, v)| (k.to_string(), v.to_string()))
                .collect(),
        }),
        ..Default::default()
    }
}

#[test]
fn the_road_condition_goes_to_a_server_offering_it() {
    let seen = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let log = seen.clone();
    let mut inner = honest();
    let mut b = backend(&server(Box::new(move |req| {
        if let Some(wire::request::Request::SetRoadCondition(r)) = &req.request {
            let rc = r.road_condition.clone().unwrap();
            let unknown = rc.properties.contains_key("scensim.zone.nowhere.class");
            log.lock().unwrap().push(rc);
            if unknown {
                return Some(refused("zone 'nowhere' is not in the map", false));
            }
        }
        inner(req)
    })));
    b.initialize(&episode()).unwrap();
    let env = road(
        0.8,
        "lowFlooded",
        &[
            ("scensim.zone.ford.water_depth", "0.12"),
            ("esmini.thing", "1"),
        ],
    );
    assert_eq!(b.update_environment(&env), Ok(()));
    // Only our properties go to the server.
    let sent = seen.lock().unwrap().last().cloned().unwrap();
    assert_eq!(sent.friction_scale_factor, 0.8);
    assert_eq!(sent.wetness, "lowFlooded");
    assert_eq!(sent.properties.len(), 1);
    assert_eq!(sent.properties["scensim.zone.ford.water_depth"], "0.12");
    // The server's refusal is SSv2's, word for word.
    let e = b
        .update_environment(&road(1.0, "dry", &[("scensim.zone.nowhere.class", "ice")]))
        .unwrap_err();
    assert!(
        e.to_string().contains("zone 'nowhere' is not in the map"),
        "{e}"
    );
    // An environment without a road condition sends nothing.
    let n = seen.lock().unwrap().len();
    assert_eq!(b.update_environment(&Environment::default()), Ok(()));
    assert_eq!(seen.lock().unwrap().len(), n);
}

#[test]
fn the_weather_and_time_of_day_go_to_a_server_offering_them() {
    use crate::environment::{Precipitation, PrecipitationType, ScenarioWeather, TimeOfDay};
    let seen = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let log = seen.clone();
    let mut inner = honest();
    let mut b = backend(&server(Box::new(move |req| {
        if let Some(wire::request::Request::SetEnvironment(e)) = &req.request {
            log.lock().unwrap().push(e.clone());
        }
        inner(req)
    })));
    b.initialize(&episode()).unwrap();
    let env = Environment {
        weather: Some(ScenarioWeather {
            cloud_cover_oktas: Some(4),
            precipitation: Some(Precipitation {
                kind: PrecipitationType::Rain,
                intensity: 5.0,
            }),
            ..Default::default()
        }),
        time_of_day: Some(TimeOfDay {
            hours: 18.5,
            day_of_year: 296,
            animation: true,
            date_time: "2026-10-23T18:30:00".into(),
        }),
        ..Default::default()
    };
    assert_eq!(b.update_environment(&env), Ok(()));
    let sent = seen.lock().unwrap().last().cloned().unwrap();
    let w = sent.weather.unwrap();
    assert_eq!(w.cloud_cover.unwrap().oktas, 4);
    assert!(w.sun.is_none() && w.fog.is_none() && w.wind.is_none());
    let p = w.precipitation.unwrap();
    assert_eq!(
        (p.r#type, p.intensity),
        (wire::scenario_weather::PrecipitationType::Rain as i32, 5.0)
    );
    let t = sent.time_of_day.unwrap();
    assert_eq!((t.hours, t.day_of_year, t.animation), (18.5, 296, true));
    // An empty Weather and no time: nothing to send.
    let n = seen.lock().unwrap().len();
    let empty = Environment {
        weather: Some(ScenarioWeather::default()),
        ..Default::default()
    };
    assert_eq!(b.update_environment(&empty), Ok(()));
    assert_eq!(seen.lock().unwrap().len(), n);
}

const APPLIED_LIKE: &[wire::Capability] = &[
    wire::Capability::TrackedMotion,
    wire::Capability::Environment,
    wire::Capability::EnvironmentApplied,
];

#[test]
fn knob_profiles_are_sent_when_they_move_and_read_back() {
    // a server that shows fog to the nearest 10 m and answers with it (ENVIRONMENT_APPLIED)
    let seen = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let log = seen.clone();
    let mut inner = honest_with(APPLIED_LIKE, "applied");
    let mut b = backend(&server(Box::new(move |req| {
        if let Some(wire::request::Request::SetEnvironment(e)) = &req.request {
            let v = e.weather.as_ref().and_then(|w| w.fog).unwrap().visual_range;
            log.lock().unwrap().push(v);
            let shown = (v / 10.0).round() * 10.0;
            return Some(ok(Some(wire::reply::Reply::Environment(
                wire::EnvironmentReply {
                    applied: Some(wire::ScenarioWeather {
                        fog: Some(wire::scenario_weather::Fog {
                            visual_range: shown,
                        }),
                        ..Default::default()
                    }),
                },
            ))));
        }
        // the world's clock carries the 1000 s base, as the real servers' does: a time profile
        // runs on SSv2's scenario time, not on it
        let mut reply = inner(req)?;
        if let Some(wire::reply::Reply::Step(st)) = reply.reply.as_mut() {
            st.sim_time += 1000.0;
        }
        Some(reply)
    })));
    b.initialize(&episode()).unwrap();
    let json = r#"{"profiles": [{"knob": "visibility", "field": "fog_visual_range",
        "step": 50, "coordinate": "time", "points": [[0, 1000], [1, 1000], [2, 500]]}]}"#;
    assert_eq!(b.set_knob_profiles(json).unwrap(), "1 knob profile(s)");
    for k in 1..=60 {
        b.update_frame(f64::from(k) * 0.05).unwrap();
    }
    let sent = seen.lock().unwrap().clone();
    // the first frame and again the next (issue 171), then every >= 50 m of the ramp (25 m a
    // frame), and the ramp's end (a breakpoint crossed) though within a step of the last send
    assert_eq!(sent[..2], [1000.0, 1000.0]);
    assert!(
        sent[1..sent.len() - 1]
            .windows(2)
            .all(|w| (w[0] - w[1]).abs() >= 50.0 - 1e-9),
        "{sent:?}"
    );
    assert!(sent.len() > 5, "the profile moved: {sent:?}");
    assert!((sent.last().unwrap() - 500.0).abs() < 1e-6);
    assert_eq!(b.profiles[0].applied, Some(500.0));
    // replaced by the next run's: an empty list sends nothing more
    b.set_knob_profiles(r#"{"profiles": []}"#).unwrap();
    let n = seen.lock().unwrap().len();
    b.update_frame(3.05).unwrap();
    assert_eq!(seen.lock().unwrap().len(), n);
}

#[test]
fn knob_profiles_need_a_server_that_reads_back() {
    let mut b = backend(&server(honest()));
    b.initialize(&episode()).unwrap();
    let e = b
        .set_knob_profiles(
            r#"{"profiles": [{"knob": "v", "field": "fog_visual_range", "step": 1,
                "coordinate": "time", "points": [[0, 1]]}]}"#,
        )
        .unwrap_err();
    assert!(e.to_string().contains("ENVIRONMENT_APPLIED"), "{e}");
    // none at all is accepted from any server
    assert!(b.set_knob_profiles(r#"{"profiles": []}"#).is_ok());
}

#[test]
fn nothing_is_sent_when_a_part_is_not_offered() {
    use crate::environment::TimeOfDay;
    const ROAD_ONLY: &[wire::Capability] = &[
        wire::Capability::TrackedMotion,
        wire::Capability::RoadCondition,
    ];
    let roads = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let count = roads.clone();
    let mut inner = honest_with(ROAD_ONLY, "one");
    let mut b = backend(&server(Box::new(move |req| {
        if let Some(wire::request::Request::SetRoadCondition(_)) = &req.request {
            count.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        }
        inner(req)
    })));
    b.initialize(&episode()).unwrap();
    let mut env = road(0.5, "moist", &[]);
    env.time_of_day = Some(TimeOfDay {
        hours: 12.0,
        day_of_year: 1,
        animation: false,
        date_time: "2026-01-01T12:00:00".into(),
    });
    let e = b.update_environment(&env).unwrap_err();
    assert!(e.to_string().contains("does not offer ENVIRONMENT"), "{e}");
    // The road condition was not sent either.
    assert_eq!(roads.load(std::sync::atomic::Ordering::SeqCst), 0);
}

#[test]
fn a_road_condition_needs_the_capability_unless_it_changes_nothing() {
    const PLAIN: &[wire::Capability] = &[wire::Capability::TrackedMotion];
    let mut b = backend(&server(honest_with(PLAIN, "one")));
    b.initialize(&episode()).unwrap();
    assert_eq!(
        b.update_environment(&road(1.0, "dry", &[("other.tool", "x")])),
        Ok(())
    );
    let e = b.update_environment(&road(0.5, "dry", &[])).unwrap_err();
    assert!(
        e.to_string().contains("does not offer ROAD_CONDITION"),
        "{e}"
    );
}

#[test]
fn what_the_server_offers_is_asked_for() {
    let mut b = backend(&server(honest_with(CARLA_LIKE, "one")));
    b.initialize(&episode()).unwrap();
    b.spawn(&vehicle("ap", Driver::SimulatorAutopilot, 0.0))
        .unwrap();
    assert_eq!(b.entities["ap"].mover, Mover::Simulator);
    let goal = Goal {
        waypoints: vec![pose(10.0, 0.0)],
        clear: false,
        target_speed: Some(5.0),
    };
    assert_eq!(b.update_entity_goal("ap", &goal), Ok(()));
    let bad = Goal {
        target_speed: Some(-1.0),
        ..goal
    };
    assert!(b.update_entity_goal("ap", &bad).is_err());
    let reply = b.get_weather();
    assert!(reply.success, "{}", reply.message);
    assert_eq!(reply.weather, Some(clear_noon()));
}

/// A weather as a server reports one: the bridge passes it through unread.
fn clear_noon() -> crate::weather::Weather {
    crate::weather::Weather {
        preset: "ClearNoon".into(),
        parameters: [("cloudiness".to_string(), 5.0)].into_iter().collect(),
    }
}

#[test]
fn a_server_that_does_not_answer_wedges_the_bridge() {
    let mut steps = 0;
    let mut inner = honest();
    let endpoint = server(Box::new(move |req| {
        if matches!(req.request, Some(wire::request::Request::Step(_))) {
            steps += 1;
            if steps == 2 {
                return None;
            }
        }
        inner(req)
    }));
    let mut b = backend(&endpoint);
    b.initialize(&episode()).unwrap();
    b.update_frame(0.05).unwrap();
    let e = b.update_frame(0.1).unwrap_err();
    assert!(
        e.to_string().contains("did not answer Step within 1 s"),
        "{e}"
    );
    assert!(b.wedged().is_some());
    // Nothing more goes to the server.
    assert!(b.update_frame(0.15).is_err());
}

#[test]
fn an_npc_spawn_may_take_longer_than_a_step() {
    // A body's first render compiles its materials (044): the spawn waits on the load
    // timeout, not the request timeout (1 s here).
    let mut inner = honest();
    let endpoint = server(Box::new(move |req| {
        if matches!(req.request, Some(wire::request::Request::Spawn(_))) {
            std::thread::sleep(std::time::Duration::from_millis(1500));
        }
        inner(req)
    }));
    let mut b = backend(&endpoint);
    b.initialize(&episode()).unwrap();
    b.spawn(&vehicle("npc", Driver::Scenario, 0.0)).unwrap();
    assert!(b.wedged().is_none());
    b.update_frame(0.05).unwrap();
}

#[test]
fn a_fatal_reply_wedges_the_bridge_at_once() {
    let mut inner = honest();
    let endpoint = server(Box::new(move |req| {
        if matches!(req.request, Some(wire::request::Request::Step(_))) {
            return Some(refused("the CARLA tick never returned", true));
        }
        inner(req)
    }));
    let mut b = backend(&endpoint);
    b.initialize(&episode()).unwrap();
    let e = b.update_frame(0.05).unwrap_err();
    assert!(e.to_string().contains("cannot go on"), "{e}");
    assert!(b.wedged().unwrap().contains("tick never returned"));
}

#[test]
fn a_refused_request_is_the_servers_reason() {
    let mut inner = honest();
    let endpoint = server(Box::new(move |req| {
        if matches!(req.request, Some(wire::request::Request::Spawn(_))) {
            return Some(refused("box dimensions 0, 0, 0 are not a box", false));
        }
        inner(req)
    }));
    let mut b = backend(&endpoint);
    b.initialize(&episode()).unwrap();
    let e = b.spawn(&vehicle("npc", Driver::Scenario, 0.0)).unwrap_err();
    assert_eq!(
        e,
        BackendError::Failed("Spawn 'npc': box dimensions 0, 0, 0 are not a box".into())
    );
    assert!(b.wedged().is_none());
}

#[test]
fn a_restarted_server_has_forgotten_every_entity_and_so_does_the_bridge() {
    let calls = std::sync::Arc::new(std::sync::atomic::AtomicU32::new(0));
    let seen = calls.clone();
    let mut first = honest_with(ISAAC_LIKE, "one");
    let mut second = honest_with(ISAAC_LIKE, "two");
    let endpoint = server(Box::new(move |req| {
        // After the third request, a fresh server answers.
        if seen.fetch_add(1, std::sync::atomic::Ordering::SeqCst) < 3 {
            first(req)
        } else {
            second(req)
        }
    }));
    let mut b = backend(&endpoint);
    b.initialize(&episode()).unwrap();
    b.spawn(&vehicle("npc", Driver::Scenario, 0.0)).unwrap();
    assert_eq!(calls.load(std::sync::atomic::Ordering::SeqCst), 3);
    b.probe_connection_idle();
    assert_eq!(b.entity_count(), 0);
    assert_eq!(b.server.instance, "two");
    assert!(b.server_lost().is_none());
}

#[test]
fn a_frame_is_the_fewest_physics_steps_the_server_takes() {
    let dt = 1.0 / 60.0;
    assert_eq!(physics_steps(0.05, dt).0, 3);
    assert!((physics_steps(0.05, dt).1 - dt).abs() < 1e-12);
    assert_eq!(physics_steps(0.1, dt).0, 6);
    assert_eq!(physics_steps(0.02, dt).0, 2);
    assert_eq!(physics_steps(dt, dt).0, 1);
    // A server that splits the step itself gets it whole.
    assert_eq!(physics_steps(0.05, 0.0), (1, 0.05));
}

#[test]
fn the_map_origin_comes_off_on_the_way_out_and_back_on_the_way_in() {
    let origin = [100.0, -50.0, 2.0];
    let p = pose(110.0, -45.0);
    let w = to_world(&p, origin);
    assert_eq!(w.position.unwrap().x, 10.0);
    assert_eq!(w.position.unwrap().y, 5.0);
    assert_eq!(w.position.unwrap().z, -2.0);
    assert_eq!(to_map(&w, origin), p);
    // A server's Euler angles are taken as they are.
    let e = wire::Pose {
        position: v3([1.0, 2.0, 3.0]),
        orientation: None,
        rpy: v3([0.1, 0.2, 0.3]),
    };
    assert_eq!(state_pose6(&e, origin), [101.0, -48.0, 5.0, 0.1, 0.2, 0.3]);
}

#[test]
fn an_absent_box_is_the_kinds_default() {
    let (_, dims, declared) = entity_box(None, wire::Kind::Vehicle);
    assert_eq!((dims, declared), ([4.5, 2.1, 1.8], false));
    let flat = BoundingBox {
        center: None,
        dimensions: Some(crate::proto::geometry_msgs::Vector3 {
            x: 1.0,
            y: 0.0,
            z: 1.0,
        }),
    };
    let (c, d, declared) = entity_box(Some(&flat), wire::Kind::MiscObject);
    assert_eq!((c, d), default_box(wire::Kind::MiscObject));
    assert!(!declared);
}

fn moving(name: &str, x: f64, speed: f64) -> EntityStatus {
    use crate::proto::geometry_msgs::{Twist, Vector3};
    EntityStatus {
        name: name.into(),
        action_status: Some(ActionStatus {
            twist: Some(Twist {
                linear: Some(Vector3 {
                    x: speed,
                    y: 0.0,
                    z: 0.0,
                }),
                angular: Some(Vector3::default()),
            }),
            ..Default::default()
        }),
        pose: Some(pose(x, 0.0)),
    }
}

#[test]
fn a_tracked_npc_is_driven_by_velocity_and_follows_ssv2() {
    let mut b = backend_with(&server(honest()), NpcMotion::Tracked);
    b.initialize(&episode()).unwrap();
    b.spawn(&vehicle("npc", Driver::Scenario, 0.0)).unwrap();
    assert!(b.entities["npc"].tracked.is_some());
    // SSv2 drives it along x at 8 m/s; the stand-in moves it at the velocity it is given.
    for frame in 1..=40u32 {
        let x = 8.0 * 0.05 * f64::from(frame);
        let out = b.update_entity_status(batch(vec![moving("npc", x, 8.0)]));
        assert_eq!(out.failure, None);
        // SSv2's status is echoed, not the body's.
        assert_eq!(out.entities[0].pose.unwrap().position.unwrap().x, x);
        let sent = &b.sent[&b.entities["npc"].handle];
        assert!(sent.twist.is_some() && !sent.kinematic);
        b.update_frame(0.05 * f64::from(frame)).unwrap();
        let body = b.entities["npc"].pose.position.unwrap().x;
        assert!(
            (body - x).abs() < 1e-6,
            "frame {frame}: body {body}, SSv2 {x}"
        );
    }
    let s = b.entities["npc"].tracked.as_ref().unwrap().stats.summary();
    assert_eq!((s.frames, s.snaps, s.fallback), (40, 0, 0));
    assert!(s.error_max < 1e-6, "{s:?}");
}

#[test]
fn a_tracked_npc_far_off_is_teleported() {
    let mut b = backend_with(&server(honest()), NpcMotion::Tracked);
    b.initialize(&episode()).unwrap();
    b.spawn(&vehicle("npc", Driver::Scenario, 0.0)).unwrap();
    b.update_entity_status(batch(vec![moving("npc", 5.0, 0.0)]));
    let sent = &b.sent[&b.entities["npc"].handle];
    assert!(sent.teleport);
    assert_eq!(sent.pose.unwrap().position.unwrap().x, 5.0);
    b.update_frame(0.05).unwrap();
    assert_eq!(b.entities["npc"].pose.position.unwrap().x, 5.0);
}

#[test]
fn kinematic_npc_motion_keeps_posed_bodies() {
    let mut b = backend(&server(honest()));
    b.initialize(&episode()).unwrap();
    b.spawn(&vehicle("npc", Driver::Scenario, 0.0)).unwrap();
    assert!(b.entities["npc"].tracked.is_none());
    b.update_entity_status(batch(vec![moving("npc", 0.4, 8.0)]));
    let sent = &b.sent[&b.entities["npc"].handle];
    assert!(sent.twist.is_none() && sent.pose.is_some());
}

#[test]
fn npc_contacts_are_their_own_and_hold_the_npc() {
    let mut b = backend_with(&server(honest()), NpcMotion::Tracked);
    b.initialize(&episode()).unwrap();
    b.spawn(&vehicle("ego", Driver::Ego, 0.0)).unwrap();
    b.spawn(&vehicle("npc", Driver::Scenario, -3.0)).unwrap();
    let (ego, npc) = (b.entities["ego"].handle, b.entities["npc"].handle);
    b.frame = 7;
    b.record_contacts(&[
        wire::Contact {
            handle: ego,
            other: npc,
            impulse: 2.0,
            ..Default::default()
        },
        wire::Contact {
            handle: npc,
            other: ego,
            impulse: 2.0,
            ..Default::default()
        },
    ]);
    let run = b.ego_run.as_ref().unwrap();
    assert_eq!(run.contacts.len(), 1, "the ego's own contact, once");
    assert_eq!(run.npc_contacts.len(), 1);
    assert_eq!(run.npc_contacts[0].0, "npc");
    let t = b.entities["npc"].tracked.as_ref().unwrap();
    assert!(t.in_contact(7 + npc_tracking::CONTACT_HOLD_FRAMES));
    assert!(!t.in_contact(8 + npc_tracking::CONTACT_HOLD_FRAMES));
}

#[test]
fn a_contact_names_the_other_by_the_simulators_type_when_it_has_one() {
    let mut b = backend(&server(honest()));
    b.initialize(&episode()).unwrap();
    b.spawn(&vehicle("ego", Driver::Ego, 0.0)).unwrap();
    let ego = b.entities["ego"].handle;
    b.record_contacts(&[wire::Contact {
        handle: ego,
        other: 0,
        other_sim_id: 77,
        other_type: "static.prop.streetbarrier".into(),
        impulse: 3.0,
        ..Default::default()
    }]);
    let c = &b.ego_run.as_ref().unwrap().contacts[0].2;
    assert_eq!(c.other_type, "static.prop.streetbarrier");
    assert_eq!(c.other_id, Some(77));
    assert!(c.is_static);
}

#[test]
fn a_one_frame_jolt_is_not_reported_as_acceleration() {
    let mut h = std::collections::VecDeque::new();
    for a in [0.1, 40.0, 0.2] {
        h.push_back([a, 0.0]);
    }
    assert_eq!(smoothed(&h), [0.2, 0.0]);
    h.pop_front();
    h.push_back([3.0, 0.0]);
    // Two frames agreeing pass: a sustained profile is not filtered away.
    h.pop_front();
    h.push_back([3.0, 0.0]);
    assert_eq!(smoothed(&h)[0], 3.0);
}

#[test]
fn signal_changes_go_to_the_world_server_by_opendrive_id() {
    use crate::proto::simulation_api_schema::{traffic_light, TrafficLight};
    let sent = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let log = sent.clone();
    let mut inner = honest();
    let endpoint = server(Box::new(move |req| {
        if let Some(wire::request::Request::SetSignals(s)) = &req.request {
            log.lock().unwrap().push(s.states.clone());
        }
        inner(req)
    }));
    let mut b = backend(&endpoint);
    b.initialize(&episode()).unwrap();
    b.signals = SignalTable::parse(
        "signals:\n- way_id: 43763\n  regulatory_element_ids: [43856]\n  opendrive_id: '377'\n",
    )
    .unwrap();
    let red = TrafficSignal {
        id: 43763,
        traffic_light_status: vec![TrafficLight {
            color: traffic_light::Color::Red as i32,
            shape: traffic_light::Shape::Circle as i32,
            status: traffic_light::Status::SolidOn as i32,
            confidence: 1.0,
        }],
        ..Default::default()
    };
    // Every frame carries it; only the change is sent.
    b.update_traffic_lights(std::slice::from_ref(&red)).unwrap();
    b.update_traffic_lights(std::slice::from_ref(&red)).unwrap();
    let sent = sent.lock().unwrap();
    assert_eq!(sent.len(), 1);
    assert_eq!(sent[0][0].opendrive_id, "377");
    assert_eq!(sent[0][0].colour, wire::Colour::Red as i32);
}

/// A town's first load with a state dir (roadmap 076 A9): no table before LoadWorld, so none
/// is sent; the CARLA-like server writes `<state_dir>/<map>/traffic_lights.yaml` during the
/// load, and the bridge maps SSv2's signals with it. The next load sends it.
#[test]
fn a_table_the_world_server_writes_at_the_first_load_is_used() {
    use crate::proto::simulation_api_schema::{traffic_light, TrafficLight};
    let base = std::env::temp_dir().join(format!("scensim-first-load-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let map = base.join("maps/Town01");
    let state = base.join("state");
    std::fs::create_dir_all(&map).unwrap();
    let written = state.join("Town01/traffic_lights.yaml");
    let sent_with_load = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let set = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let (loads, sets, dest) = (sent_with_load.clone(), set.clone(), written.clone());
    let mut inner = honest_with(CARLA_LIKE, "one");
    let endpoint = server(Box::new(move |req| {
        match &req.request {
            Some(wire::request::Request::LoadWorld(l)) => {
                loads.lock().unwrap().push(l.signals.len());
                std::fs::create_dir_all(dest.parent().unwrap()).unwrap();
                std::fs::write(
                    &dest,
                    "signals:\n- way_id: 43763\n  regulatory_element_ids: [43856]\n  \
                     opendrive_id: '377'\n",
                )
                .unwrap();
            }
            Some(wire::request::Request::SetSignals(s)) => {
                sets.lock().unwrap().push(s.states.clone())
            }
            _ => {}
        }
        inner(req)
    }));
    let mut b = backend(&endpoint);
    b.set_state_dir(Some(state.clone()));
    let ep = Episode {
        lanelet2_map_path: map.join("lanelet2_map.osm").to_string_lossy().into_owned(),
        ..episode()
    };
    b.initialize(&ep).unwrap();
    assert_eq!(b.signals.path.as_deref(), Some(written.as_path()));
    let red = TrafficSignal {
        id: 43763,
        traffic_light_status: vec![TrafficLight {
            color: traffic_light::Color::Red as i32,
            shape: traffic_light::Shape::Circle as i32,
            status: traffic_light::Status::SolidOn as i32,
            confidence: 1.0,
        }],
        ..Default::default()
    };
    b.update_traffic_lights(std::slice::from_ref(&red)).unwrap();
    assert_eq!(set.lock().unwrap()[0][0].opendrive_id, "377");
    assert!(b.unmapped_signals.is_empty());
    // The second load finds it before the load and sends it.
    b.initialize(&ep).unwrap();
    assert_eq!(*sent_with_load.lock().unwrap(), vec![0, 1]);
    std::fs::remove_dir_all(&base).unwrap();
}

/// A server without signals (an Isaac world with none offered) reads no table, before or
/// after the load, even with a state dir that has one.
#[test]
fn a_server_without_signals_reads_no_table() {
    let base = std::env::temp_dir().join(format!("scensim-no-signals-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    std::fs::create_dir_all(base.join("state/Town01")).unwrap();
    std::fs::write(
        base.join("state/Town01/traffic_lights.yaml"),
        "signals:\n- way_id: 1\n  opendrive_id: '2'\n",
    )
    .unwrap();
    let mut b = backend(&server(honest_with(&[wire::Capability::Contacts], "one")));
    b.set_state_dir(Some(base.join("state")));
    b.initialize(&episode()).unwrap();
    assert!(b.signals.is_empty() && b.signals.path.is_none());
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_misc_object_wears_its_model_or_the_street_barrier() {
    assert_eq!(
        misc_object_model("vehicle.mercedes.sprinter"),
        "vehicle.mercedes.sprinter"
    );
    assert_eq!(
        misc_object_model("static.prop.trafficcone01"),
        "static.prop.trafficcone01"
    );
    assert_eq!(misc_object_model(""), "static.prop.streetbarrier");
    assert_eq!(misc_object_model("obstacle"), "static.prop.streetbarrier");
}

#[test]
fn a_pedestrian_names_its_walker_only_when_the_key_is_one() {
    assert_eq!(
        pedestrian_model("walker.pedestrian.0001"),
        "walker.pedestrian.0001"
    );
    assert_eq!(pedestrian_model("pedestrian"), "");
    assert_eq!(pedestrian_model(""), "");
}

/// The Model 3 as the vehicle catalog declares it (roadmap 051).
const M3_CENTER: [f64; 3] = [1.416, 0.0, 0.744];
const M3_DIMS: [f64; 3] = [4.792, 2.163, 1.488];
const M3_WHEELS: Wheels = Wheels {
    front_x: 3.005,
    rear_x: 0.0,
    track: 1.667,
    radius: 0.37,
};

/// The Model 3 as the CARLA world server reports it: actor origin 1.387 ahead of the entity
/// origin, CARLA's box 0.029 ahead of the actor's, the measured axles moved to the entity.
fn carla_m3_body() -> wire::Body {
    let vec = |x, y, z| Some(wire::Vec3 { x, y, z });
    wire::Body {
        model: "vehicle.tesla.model3".into(),
        has_box: true,
        origin_offset: vec(1.387, 0.0, 0.0),
        box_location: vec(0.029, -0.004, 0.744),
        box_extent: vec(2.396, 1.0815, 0.744),
        wheels: Some(wire::Wheels {
            front_x: 3.005,
            rear_x: 0.001,
            track: 1.667,
            radius: 0.37,
        }),
        ..Default::default()
    }
}

#[test]
fn the_catalogs_model3_is_its_carla_body() {
    let off = ego_body_mismatches(M3_CENTER, M3_DIMS, Some(M3_WHEELS), &carla_m3_body());
    assert!(off.is_empty(), "{off:?}");
}

#[test]
fn an_ego_off_the_catalog_is_named_field_by_field() {
    let mut body = carla_m3_body();
    body.box_extent = Some(wire::Vec3 {
        x: 2.5,
        y: 1.0815,
        z: 0.744,
    });
    body.wheels.as_mut().unwrap().front_x = 2.9;
    let off = ego_body_mismatches(M3_CENTER, M3_DIMS, Some(M3_WHEELS), &body);
    assert_eq!(
        off,
        vec![
            "length declared 4.792, body 5.000".to_string(),
            "front axle x declared 3.005, body 2.900".to_string(),
        ]
    );
}

#[test]
fn what_a_server_does_not_report_is_not_compared() {
    let body = wire::Body {
        model: "fake:box".into(),
        ..Default::default()
    };
    assert!(ego_body_mismatches(M3_CENTER, M3_DIMS, Some(M3_WHEELS), &body).is_empty());
    let mut body = carla_m3_body();
    body.wheels = None;
    assert!(ego_body_mismatches(M3_CENTER, M3_DIMS, Some(M3_WHEELS), &body).is_empty());
    assert!(ego_body_mismatches(M3_CENTER, M3_DIMS, None, &carla_m3_body()).is_empty());
}

/// `load_map` between scenarios (roadmap 077, G9): one LoadWorld for the map, at the last
/// Initialize's step, the bridge's entities forgotten, and no episode of its own (no gap
/// trace, no frame count): the next Initialize is the scenario's.
#[test]
fn a_map_loaded_between_scenarios_is_a_world_load_and_no_episode() {
    let loads = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let seen = loads.clone();
    let mut inner = honest_with(CARLA_LIKE, "one");
    let endpoint = server(Box::new(move |req| {
        if let Some(wire::request::Request::LoadWorld(l)) = &req.request {
            seen.lock().unwrap().push((
                l.lanelet2_map_path.clone(),
                l.step_time,
                l.realtime_factor,
            ));
        }
        inner(req)
    }));
    let mut b = backend(&endpoint);
    let first = Episode {
        step_time: 0.1,
        realtime_factor: 2.0,
        ..episode()
    };
    b.initialize(&first).unwrap();
    b.spawn(&vehicle("npc", Driver::Scenario, 5.0)).unwrap();
    assert_eq!(b.entity_count(), 1);
    let message = b.load_map("/nonexistent/Town02/lanelet2_map.osm").unwrap();
    assert!(message.contains("loaded Town02"), "{message}");
    assert!(message.contains("episode 1 kept"), "{message}");
    assert_eq!(b.entity_count(), 0);
    assert_eq!(b.episode, 1, "a load between scenarios is not an episode");
    assert_eq!(
        *loads.lock().unwrap(),
        vec![
            ("/nonexistent/Town01/lanelet2_map.osm".to_string(), 0.1, 2.0),
            ("/nonexistent/Town02/lanelet2_map.osm".to_string(), 0.1, 2.0),
        ]
    );
    // The scenario's own Initialize then counts as the next episode.
    b.initialize(&Episode {
        lanelet2_map_path: "/nonexistent/Town02/lanelet2_map.osm".into(),
        ..episode()
    })
    .unwrap();
    assert_eq!(b.episode, 2);
}

/// A server that commands bodies (092 K12): `COMMANDS` with the `READS_BACK` it needs.
const COMMANDING: &[wire::Capability] = &[
    wire::Capability::Signals,
    wire::Capability::ReadsBack,
    wire::Capability::Commands,
    wire::Capability::Contacts,
];

fn walker(name: &str, model: bool, x: f64) -> SpawnRequest {
    SpawnRequest {
        name: name.into(),
        asset_key: String::new(),
        pose: Some(pose(x, 0.0)),
        bounding_box: None,
        kind: EntityKind::Pedestrian { model },
    }
}

/// `behaviour`, with the motion of every Spawn it is sent recorded.
fn spawn_motions(
    mut behaviour: Behaviour,
) -> (Behaviour, std::sync::Arc<std::sync::Mutex<Vec<i32>>>) {
    let seen = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let log = seen.clone();
    let wrapped: Behaviour = Box::new(move |req| {
        if let Some(wire::request::Request::Spawn(s)) = &req.request {
            log.lock().unwrap().push(s.motion);
        }
        behaviour(req)
    });
    (wrapped, seen)
}

/// Roadmap 092 K12 (133): a world server that does not offer `COMMANDS` never receives a
/// `COMMANDED` body. A `model` pedestrian is refused before any Spawn goes out, naming what the
/// server lacks (Isaac's world server today); other pedestrians spawn as before.
#[test]
fn a_server_without_commands_never_receives_commanded() {
    for (caps, lacks) in [(ISAAC_LIKE, "COMMANDS"), (CARLA_LIKE, "COMMANDS")] {
        let (behaviour, seen) = spawn_motions(honest_with(caps, "one"));
        let mut b = backend(&server(behaviour));
        b.initialize(&episode()).unwrap();
        let e = b.spawn(&walker("modelled", true, 0.0)).unwrap_err();
        assert!(matches!(e, BackendError::Unsupported(_)), "{e:?}");
        assert!(
            e.to_string().contains(&format!("does not offer {lacks}")),
            "{e}"
        );
        assert!(e.to_string().contains("controller model"), "{e}");
        assert!(!b.entities.contains_key("modelled"));
        b.spawn(&walker("plain", false, 5.0)).unwrap();
        let seen = seen.lock().unwrap().clone();
        assert_eq!(seen.len(), 1, "{seen:?}");
        assert!(
            !seen.contains(&(wire::Motion::Commanded as i32)),
            "{seen:?}"
        );
    }
    // COMMANDS without READS_BACK is refused too, naming READS_BACK.
    const NO_READ_BACK: &[wire::Capability] = &[wire::Capability::Commands];
    let (behaviour, seen) = spawn_motions(honest_with(NO_READ_BACK, "one"));
    let mut b = backend(&server(behaviour));
    b.initialize(&episode()).unwrap();
    let e = b.spawn(&walker("modelled", true, 0.0)).unwrap_err();
    assert!(e.to_string().contains("does not offer READS_BACK"), "{e}");
    assert!(seen.lock().unwrap().is_empty());
}

/// Roadmap 092 K13: a `model` vehicle is commanded as a `model` pedestrian is: refused by a
/// server without `COMMANDS` before any Spawn goes out, and otherwise the simulator's (read
/// back, never posed), spawned COMMANDED as a vehicle.
#[test]
fn a_model_vehicle_is_commanded_and_refused_without_commands() {
    let (behaviour, seen) = spawn_motions(honest_with(ISAAC_LIKE, "one"));
    let mut b = backend(&server(behaviour));
    b.initialize(&episode()).unwrap();
    let e = b
        .spawn(&vehicle("follower", Driver::Model, 0.0))
        .unwrap_err();
    assert!(e.to_string().contains("does not offer COMMANDS"), "{e}");
    assert!(e.to_string().contains("controller model"), "{e}");
    assert!(seen.lock().unwrap().is_empty());

    let (behaviour, seen) = spawn_motions(honest_with(COMMANDING, "one"));
    let mut b = backend(&server(behaviour));
    b.initialize(&episode()).unwrap();
    b.spawn(&vehicle("follower", Driver::Model, 0.0)).unwrap();
    b.spawn(&vehicle("npc", Driver::Scenario, -10.0)).unwrap();
    let f = &b.entities["follower"];
    assert_eq!(f.mover, Mover::Simulator);
    assert!(f.commanded && !f.agent && !f.autopilot);
    assert_eq!(f.entity_type, EntityType::Vehicle);
    assert!(!b.entities["npc"].commanded);
    assert_eq!(
        *seen.lock().unwrap(),
        [
            wire::Motion::Commanded as i32,
            wire::Motion::Kinematic as i32
        ]
    );
}

/// Roadmap 092 K12: a `model` pedestrian is the simulator's (read back, never posed), spawned
/// COMMANDED, and the truth file (schema 3) gives it the frame of the command that moved it;
/// no other entity has `cmd_frame`.
#[test]
fn a_model_pedestrian_is_commanded_and_its_cmd_frame_is_in_the_truth() {
    let dir = std::env::temp_dir().join(format!("scensim-truth-k12-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let (behaviour, seen) = spawn_motions(honest_with(COMMANDING, "one"));
    let mut config = BridgeConfig {
        npc_motion: NpcMotion::Kinematic,
        gap_trace_dir: dir.display().to_string(),
        ..Default::default()
    };
    config.world.endpoint = server(behaviour);
    config.world.request_timeout_seconds = 1;
    config.contact_report_dir = Some(contact_report::OFF.to_string());
    config.agent_relay = "tcp://127.0.0.1:9".into();
    let shutdown = AtomicBool::new(false);
    let mut b = connect(config, &shutdown).unwrap().expect("connected");
    b.initialize(&episode()).unwrap();
    b.spawn(&walker("walker", true, 0.0)).unwrap();
    b.spawn(&vehicle("npc", Driver::Scenario, -10.0)).unwrap();
    assert_eq!(b.entities["walker"].mover, Mover::Simulator);
    assert!(b.entities["walker"].commanded && !b.entities["npc"].commanded);
    assert_eq!(
        *seen.lock().unwrap(),
        [
            wire::Motion::Commanded as i32,
            wire::Motion::Kinematic as i32
        ]
    );
    for frame in 1..=3 {
        b.update_entity_status(batch(vec![
            status("walker", 0.0),
            status("npc", -10.0 + frame as f64),
        ]));
        b.update_frame(0.05 * frame as f64).unwrap();
    }
    drop(b);
    let path = std::fs::read_dir(&dir)
        .unwrap()
        .map(|e| e.unwrap().path())
        .find(|p| p.extension().is_some_and(|x| x == "jsonl"))
        .expect("a trace file");
    let lines: Vec<serde_json::Value> = std::fs::read_to_string(&path)
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    let _ = std::fs::remove_dir_all(&dir);
    let of = |t: &str| lines.iter().filter(|l| l["type"] == t).collect::<Vec<_>>();
    assert_eq!(of("episode")[0]["schema"], 4);
    // the server's boot and tick stamps ride the truth (issue 135 step 3)
    assert_eq!(of("episode")[0]["world_boot_id"], "stand-in-boot");
    let frames = of("frame");
    assert!(!frames.is_empty());
    for f in &frames {
        let start = 5_000_000_000 + f["sim_frame"].as_i64().unwrap() * 1_000_000;
        assert_eq!(f["tick_mono_ns"].as_i64(), Some(start), "{f}");
        assert_eq!(
            f["tick_return_mono_ns"].as_i64(),
            Some(start + 1_000),
            "{f}"
        );
        let w = &f["entities"]["walker"];
        // the stand-in answers the previous server frame's command: lag 1
        assert_eq!(
            w["cmd_frame"].as_u64(),
            Some(f["sim_frame"].as_u64().unwrap() - 1),
            "{f}"
        );
        assert!(f["entities"]["npc"].get("cmd_frame").is_none(), "{f}");
        assert_eq!(f["commands"]["gate_misses"], f["sim_frame"], "{f}");
        assert_eq!(f["commands"]["unknown_entity"], 0, "{f}");
        assert_eq!(f["commands"]["stale"], 0, "{f}");
        assert_eq!(f["commands"]["foreign"], 2, "{f}");
        assert_eq!(f["commands"]["owner_changes"], 1, "{f}");
    }
    let walker = of("entity")
        .into_iter()
        .find(|e| e["name"] == "walker")
        .unwrap();
    assert_eq!(walker["role"], "model");
}

/// Roadmap 092 S4: the run's truth file at schema 2, as the bridge writes it from a world
/// server's replies (docs/design/truth-stream.md); schema 3 since 092 K12 (cmd_frame), 4 since
/// 092 K9f-a (the road_condition record).
#[test]
fn the_truth_file_is_schema_4_from_the_servers_replies() {
    let dir = std::env::temp_dir().join(format!("scensim-truth-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let mut config = BridgeConfig {
        npc_motion: NpcMotion::Kinematic,
        gap_trace_dir: dir.display().to_string(),
        ..Default::default()
    };
    config.world.endpoint = server(honest());
    config.world.request_timeout_seconds = 1;
    config.contact_report_dir = Some(contact_report::OFF.to_string());
    config.agent_relay = "tcp://127.0.0.1:9".into();
    let shutdown = AtomicBool::new(false);
    let mut b = connect(config, &shutdown).unwrap().expect("connected");
    b.initialize(&episode()).unwrap();
    b.spawn(&vehicle("ego", Driver::Ego, 0.0)).unwrap();
    b.spawn(&vehicle("npc", Driver::Scenario, -10.0)).unwrap();
    for frame in 1..=3 {
        b.update_entity_status(batch(vec![
            status("ego", 0.0),
            status("npc", -10.0 + frame as f64),
        ]));
        b.update_frame(0.05 * frame as f64).unwrap();
    }
    drop(b);
    let path = std::fs::read_dir(&dir)
        .unwrap()
        .map(|e| e.unwrap().path())
        .find(|p| p.extension().is_some_and(|x| x == "jsonl"))
        .expect("a trace file");
    let lines: Vec<serde_json::Value> = std::fs::read_to_string(&path)
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    let _ = std::fs::remove_dir_all(&dir);
    let of = |t: &str| lines.iter().filter(|l| l["type"] == t).collect::<Vec<_>>();
    let ep = of("episode")[0];
    assert_eq!(ep["schema"], 4);
    assert_eq!(ep["map"], "Town01");
    assert_eq!(ep["step_time"], 0.05);
    let ents = of("entity");
    assert_eq!(
        ents.iter()
            .map(|e| (
                e["name"].as_str().unwrap(),
                e["index"].as_u64().unwrap(),
                e["role"].as_str().unwrap()
            ))
            .collect::<Vec<_>>(),
        [("ego", 0, "ego"), ("npc", 1, "scenario")]
    );
    assert!(ents
        .iter()
        .all(|e| e["subtype"] == "car" && e.get("sim_id").is_some()));
    assert!(ents
        .iter()
        .all(|e| e.get("actor_id").is_none() && e.get("blueprint").is_none()));
    let frames = of("frame");
    assert!(!frames.is_empty());
    for f in &frames {
        assert!(f["sim_time_ns"].as_i64().is_some(), "{f}");
        // SSv2's npc_logic_started from the status that staged it (092 K2.4)
        assert!(f["npc_logic_started"].is_boolean(), "{f}");
        // no COMMANDS here: no command counts (092 K12)
        assert!(f.get("commands").is_none(), "{f}");
        for (name, s) in f["entities"].as_object().unwrap() {
            assert!(s.get("carla").is_none(), "{name}: {s}");
            if !s["sim_pose"].is_null() {
                assert!(["measured", "derived"].contains(&s["velocity_source"].as_str().unwrap()));
                assert_eq!(s["angular_velocity"].as_array().unwrap().len(), 3);
            }
            // the command the world server says the ego ran; none for the NPC
            if name == "ego" && !s["sim_pose"].is_null() {
                assert_eq!(s["command"]["arrived"], 1, "{s}");
                assert!(s["command"]["stamp_ns"].as_i64().unwrap() > 1_000_000_000_000);
                // and the control it held, raw (issue 135)
                assert_eq!(s["control"]["throttle"], 0.25, "{s}");
                assert_eq!(s["control"]["steer"], -0.5, "{s}");
                assert_eq!(s["control"]["hand_brake"], false, "{s}");
            } else {
                assert!(s.get("command").is_none(), "{name}: {s}");
                assert!(s.get("control").is_none(), "{name}: {s}");
            }
        }
    }
}

const AFTER_STEP: &[wire::Capability] = &[
    wire::Capability::TrackedMotion,
    wire::Capability::Environment,
    wire::Capability::EnvironmentApplied,
    wire::Capability::RoadCondition,
    wire::Capability::RoadConditionApplied,
    wire::Capability::ReadbackAfterStep,
];

/// A server that shows a sent fog only after its next tick (CARLA 0.9.16's weather): the send's
/// own reply is stale; the next step carries the fog after the tick when `fill`, else nothing.
fn lagging(fill: bool, sends: std::sync::Arc<std::sync::Mutex<Vec<f64>>>) -> Behaviour {
    let shown = std::sync::Arc::new(std::sync::Mutex::new(None::<f64>));
    let pending = std::sync::Arc::new(std::sync::Mutex::new(false));
    let mut inner = honest_with(AFTER_STEP, "after-step");
    Box::new(move |req| {
        let fog = |v: Option<f64>| wire::ScenarioWeather {
            fog: v.map(|v| wire::scenario_weather::Fog { visual_range: v }),
            ..Default::default()
        };
        match &req.request {
            Some(wire::request::Request::SetEnvironment(e)) => {
                let before = *shown.lock().unwrap();
                if let Some(f) = e.weather.as_ref().and_then(|w| w.fog) {
                    sends.lock().unwrap().push(f.visual_range);
                    *shown.lock().unwrap() = Some(f.visual_range);
                }
                *pending.lock().unwrap() = true;
                return Some(ok(Some(wire::reply::Reply::Environment(
                    wire::EnvironmentReply {
                        applied: Some(fog(before)),
                    },
                ))));
            }
            Some(wire::request::Request::SetRoadCondition(_)) => {
                *pending.lock().unwrap() = true;
                return Some(ok(None));
            }
            _ => {}
        }
        let mut reply = inner(req)?;
        if let Some(wire::reply::Reply::Step(st)) = reply.reply.as_mut() {
            if std::mem::take(&mut *pending.lock().unwrap()) && fill {
                st.environment_applied = Some(fog(*shown.lock().unwrap()));
            }
        }
        Some(reply)
    })
}

const FOG_500: &str = r#"{"profiles": [{"knob": "visibility", "field": "fog_visual_range",
    "step": 1, "coordinate": "time", "points": [[0, 500]]}]}"#;

/// Issue 161: with READBACK_AFTER_STEP a knob's value is the one read back after the next
/// step's tick, marked so; the send's own reply, read before it, is replaced.
#[test]
fn issue_161_a_knob_takes_the_read_back_after_the_step_and_is_marked() {
    let sends = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let mut b = backend(&server(lagging(true, sends.clone())));
    b.initialize(&episode()).unwrap();
    b.set_knob_profiles(FOG_500).unwrap();
    b.update_frame(0.05).unwrap();
    // sent this frame: its reply predates the tick, so no fog yet, and not marked
    assert_eq!(sends.lock().unwrap().len(), 1);
    assert_eq!(b.profiles[0].applied, None);
    assert!(!b.profiles[0].applied_after_step);
    b.update_frame(0.10).unwrap();
    // the step read back the first send after its tick; the repeat (issue 171) was sent after
    // it, and the next step reads that back too
    b.update_frame(0.15).unwrap();
    assert_eq!(b.profiles[0].applied, Some(500.0));
    assert!(b.profiles[0].applied_after_step);
}

/// Issue 161 (133): a server declaring READBACK_AFTER_STEP that leaves the field empty after a
/// send breaks the protocol, named, never a fallback to the send's own reply.
#[test]
fn issue_161_an_empty_read_back_after_a_send_is_a_protocol_error_by_name() {
    let sends = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let mut b = backend(&server(lagging(false, sends)));
    b.initialize(&episode()).unwrap();
    b.set_knob_profiles(FOG_500).unwrap();
    b.update_frame(0.05).unwrap();
    let e = b.update_frame(0.10).unwrap_err().to_string();
    assert!(
        e.contains("Protocol error")
            && e.contains("READBACK_AFTER_STEP")
            && e.contains("environment_applied"),
        "{e}"
    );
    // the road condition's the same way
    let sends = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let mut b = backend(&server(lagging(true, sends)));
    b.initialize(&episode()).unwrap();
    b.update_environment(&road(0.8, "moist", &[])).unwrap();
    let e = b.update_frame(0.05).unwrap_err().to_string();
    assert!(e.contains("road_condition_applied"), "{e}");
    // a step with no send owes nothing
    let sends = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let mut b = backend(&server(lagging(false, sends)));
    b.initialize(&episode()).unwrap();
    b.update_frame(0.05).unwrap();
    b.update_frame(0.10).unwrap();
}

/// Issue 161, test (a) (133): a scenario's own SetEnvironment is never recorded as a knob's
/// read-back: neither its reply nor the step's read-back after it moves a knob's value.
#[test]
fn issue_161_a_scenarios_own_environment_is_not_recorded() {
    use crate::environment::ScenarioWeather;
    let sends = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let mut b = backend(&server(lagging(true, sends.clone())));
    b.initialize(&episode()).unwrap();
    b.set_knob_profiles(FOG_500).unwrap();
    for k in 1..=4 {
        b.update_frame(f64::from(k) * 0.05).unwrap();
    }
    let n = sends.lock().unwrap().len();
    assert_eq!(b.profiles[0].applied, Some(500.0));
    // the scenario's own fog (a test's: scensim refuses two writers of a part)
    let own = Environment {
        weather: Some(ScenarioWeather {
            fog_visual_range: Some(80.0),
            ..Default::default()
        }),
        ..Default::default()
    };
    b.update_environment(&own).unwrap();
    assert_eq!(
        b.profiles[0].applied,
        Some(500.0),
        "the reply moved the knob"
    );
    b.update_frame(0.25).unwrap();
    assert_eq!(sends.lock().unwrap().len(), n + 1);
    assert_eq!(
        b.profiles[0].applied,
        Some(500.0),
        "the step's read-back moved the knob"
    );
}

/// 092 K9f-a: a road condition sent to a server with ROAD_CONDITION_APPLIED and
/// READBACK_AFTER_STEP is recorded twice in the truth (schema 4): with the send's own reply
/// (here stale, the world before it) and, marked after_step, with the read-back after the tick.
#[test]
fn k9f_a_a_road_condition_and_its_read_backs_are_recorded() {
    let dir = std::env::temp_dir().join(format!("scensim-truth-k9fa-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let held = std::sync::Arc::new(std::sync::Mutex::new((1.0_f64, "dry".to_string())));
    let pending = std::sync::Arc::new(std::sync::Mutex::new(None::<(f64, String)>));
    let mut inner = honest_with(AFTER_STEP, "k9f-a");
    let (h, p) = (held.clone(), pending.clone());
    let reply = |scale: f64, wetness: &str, class: &str| wire::RoadConditionReply {
        friction_scale_factor: scale,
        wetness: wetness.to_string(),
        zones: [(
            "goal".to_string(),
            wire::ZoneApplied {
                surface_class: class.to_string(),
                wetness: wetness.to_string(),
                depth: None,
                mu: 0.265 * scale,
            },
        )]
        .into(),
        ..Default::default()
    };
    let behaviour: Behaviour = Box::new(move |req| {
        if let Some(wire::request::Request::SetRoadCondition(r)) = &req.request {
            let rc = r.road_condition.clone().unwrap_or_default();
            *p.lock().unwrap() = Some((rc.friction_scale_factor, rc.wetness));
            let (s, w) = h.lock().unwrap().clone();
            return Some(ok(Some(wire::reply::Reply::RoadCondition(reply(
                s, &w, "asphalt",
            )))));
        }
        let mut out = inner(req)?;
        if let Some(wire::reply::Reply::Step(st)) = out.reply.as_mut() {
            if let Some(now) = p.lock().unwrap().take() {
                *h.lock().unwrap() = now.clone();
                st.road_condition_applied = Some(reply(now.0, &now.1, "ice"));
            }
        }
        Some(out)
    });
    let mut config = BridgeConfig {
        npc_motion: NpcMotion::Kinematic,
        gap_trace_dir: dir.display().to_string(),
        ..Default::default()
    };
    config.world.endpoint = server(behaviour);
    config.world.request_timeout_seconds = 1;
    config.contact_report_dir = Some(contact_report::OFF.to_string());
    config.agent_relay = "tcp://127.0.0.1:9".into();
    let shutdown = AtomicBool::new(false);
    let mut b = connect(config, &shutdown).unwrap().expect("connected");
    b.initialize(&episode()).unwrap();
    b.update_frame(0.05).unwrap();
    b.update_environment(&road(0.8, "moist", &[("scensim.zone.goal.class", "ice")]))
        .unwrap();
    b.update_frame(0.10).unwrap();
    b.update_frame(0.15).unwrap();
    drop(b);
    let path = std::fs::read_dir(&dir)
        .unwrap()
        .map(|e| e.unwrap().path())
        .find(|p| p.extension().is_some_and(|x| x == "jsonl"))
        .expect("a trace file");
    let lines: Vec<serde_json::Value> = std::fs::read_to_string(&path)
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    let _ = std::fs::remove_dir_all(&dir);
    let roads: Vec<&serde_json::Value> = lines
        .iter()
        .filter(|l| l["type"] == "road_condition")
        .collect();
    assert_eq!(roads.len(), 2, "{roads:?}");
    let sent = serde_json::json!({"friction_scale_factor": 0.8, "wetness": "moist",
                                  "properties": {"scensim.zone.goal.class": "ice"}});
    // the send's own reply, before the tick: the world as it was; unmarked
    assert_eq!(roads[0]["sent"], sent);
    assert_eq!(roads[0]["applied"]["wetness"], "dry");
    assert_eq!(
        roads[0]["applied"]["zones"]["goal"]["surface_class"],
        "asphalt"
    );
    assert!(roads[0].get("after_step").is_none(), "{}", roads[0]);
    // the step after: the condition applied, marked
    assert_eq!(roads[1]["sent"], sent);
    assert_eq!(roads[1]["after_step"], true);
    assert_eq!(roads[1]["applied"]["friction_scale_factor"], 0.8);
    assert_eq!(roads[1]["applied"]["zones"]["goal"]["surface_class"], "ice");
    assert!(roads[1]["applied"]["zones"]["goal"]["water_depth"].is_null());
    assert!(roads[1]["frame"].as_u64() > roads[0]["frame"].as_u64());
}

const AFTER_STEP_MAP: &[wire::Capability] = &[
    wire::Capability::TrackedMotion,
    wire::Capability::Environment,
    wire::Capability::EnvironmentApplied,
    wire::Capability::RoadCondition,
    wire::Capability::RoadConditionApplied,
    wire::Capability::ReadbackAfterStep,
    wire::Capability::SurfaceMapApplied,
];

/// The truth's road_condition records from a server whose every road read-back names the
/// surface map "mud", declaring `caps`.
fn road_records_naming_mud(
    caps: &'static [wire::Capability],
    instance: &'static str,
) -> Vec<serde_json::Value> {
    let dir = std::env::temp_dir().join(format!("scensim-truth-{instance}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let reply = || wire::RoadConditionReply {
        friction_scale_factor: 0.8,
        wetness: "moist".to_string(),
        surface_map: "mud".to_string(),
        ..Default::default()
    };
    let mut inner = honest_with(caps, instance);
    let pending = std::sync::Arc::new(std::sync::Mutex::new(false));
    let p = pending.clone();
    let behaviour: Behaviour = Box::new(move |req| {
        if let Some(wire::request::Request::SetRoadCondition(_)) = &req.request {
            *p.lock().unwrap() = true;
            return Some(ok(Some(wire::reply::Reply::RoadCondition(reply()))));
        }
        let mut out = inner(req)?;
        if let Some(wire::reply::Reply::Step(st)) = out.reply.as_mut() {
            if std::mem::take(&mut *p.lock().unwrap()) {
                st.road_condition_applied = Some(reply());
            }
        }
        Some(out)
    });
    let mut config = BridgeConfig {
        npc_motion: NpcMotion::Kinematic,
        gap_trace_dir: dir.display().to_string(),
        ..Default::default()
    };
    config.world.endpoint = server(behaviour);
    config.world.request_timeout_seconds = 1;
    config.contact_report_dir = Some(contact_report::OFF.to_string());
    config.agent_relay = "tcp://127.0.0.1:9".into();
    let shutdown = AtomicBool::new(false);
    let mut b = connect(config, &shutdown).unwrap().expect("connected");
    b.initialize(&episode()).unwrap();
    b.update_frame(0.05).unwrap();
    b.update_environment(&road(0.8, "moist", &[("scensim.surface_map", "mud")]))
        .unwrap();
    b.update_frame(0.10).unwrap();
    drop(b);
    let path = std::fs::read_dir(&dir)
        .unwrap()
        .map(|e| e.unwrap().path())
        .find(|p| p.extension().is_some_and(|x| x == "jsonl"))
        .expect("a trace file");
    let lines: Vec<serde_json::Value> = std::fs::read_to_string(&path)
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    let _ = std::fs::remove_dir_all(&dir);
    lines
        .into_iter()
        .filter(|l| l["type"] == "road_condition")
        .collect()
}

/// scensim #30: a server declaring SURFACE_MAP_APPLIED names the surface map in use in its
/// road read-back, and the truth records it, both with the send's reply and after the step.
#[test]
fn the_surface_map_read_back_reaches_the_truth_from_a_server_declaring_it() {
    let roads = road_records_naming_mud(AFTER_STEP_MAP, "map-30");
    assert_eq!(roads.len(), 2, "{roads:?}");
    assert_eq!(roads[0]["applied"]["surface_map"], "mud");
    assert_eq!(roads[1]["after_step"], true);
    assert_eq!(roads[1]["applied"]["surface_map"], "mud");
}

/// scensim #30: from a server without SURFACE_MAP_APPLIED the bridge records no surface map,
/// whatever the reply carries: the record is as before the field.
#[test]
fn a_surface_map_from_a_server_without_the_capability_is_not_recorded() {
    let roads = road_records_naming_mud(AFTER_STEP, "nomap-30");
    assert_eq!(roads.len(), 2, "{roads:?}");
    for r in &roads {
        assert!(r["applied"].get("surface_map").is_none(), "{r}");
        assert_eq!(r["applied"]["wetness"], "moist");
    }
}

/// scensim issue 204: SSv2's UpdateEntityInitialSpeed reaches a server offering INITIAL_SPEED
/// as SetInitialSpeed, by the entity's handle; the server's refusal is SSv2's.
#[test]
fn a_start_speed_goes_to_a_server_offering_it() {
    let seen = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let log = seen.clone();
    let mut inner = honest_with(CARLA_LIKE_STARTS, "starts");
    let mut b = backend(&server(Box::new(move |req| {
        if let Some(wire::request::Request::SetInitialSpeed(r)) = &req.request {
            log.lock().unwrap().push((r.handle, r.speed));
            if r.speed > 50.0 {
                return Some(refused("'fast' stands at pitch 9.0 deg", false));
            }
        }
        inner(req)
    })));
    b.initialize(&episode()).unwrap();
    b.spawn(&vehicle("ap", Driver::SimulatorAutopilot, 0.0))
        .unwrap();
    assert_eq!(b.update_entity_initial_speed("ap", 7.5), Ok(()));
    let sent = seen.lock().unwrap().clone();
    assert_eq!(sent.len(), 1);
    assert_eq!(sent[0].1, 7.5);
    let e = b.update_entity_initial_speed("ap", 60.0).unwrap_err();
    assert!(e.to_string().contains("pitch 9.0 deg"), "{e}");
    let e = b.update_entity_initial_speed("nobody", 5.0).unwrap_err();
    assert!(e.to_string().contains("'nobody' not found"), "{e}");
}

/// A server without INITIAL_SPEED: a nonzero start speed is refused by name (issue 204), and
/// nothing is sent; zero is every server's start.
#[test]
fn a_start_speed_without_the_capability_is_refused_by_name() {
    let seen = std::sync::Arc::new(std::sync::Mutex::new(0usize));
    let log = seen.clone();
    let mut inner = honest_with(CARLA_LIKE, "no-starts");
    let mut b = backend(&server(Box::new(move |req| {
        if let Some(wire::request::Request::SetInitialSpeed(_)) = &req.request {
            *log.lock().unwrap() += 1;
        }
        inner(req)
    })));
    b.initialize(&episode()).unwrap();
    b.spawn(&vehicle("ap", Driver::SimulatorAutopilot, 0.0))
        .unwrap();
    let e = b.update_entity_initial_speed("ap", 7.5).unwrap_err();
    let e = e.to_string();
    assert!(
        e.contains("INITIAL_SPEED") && e.contains("issue 204"),
        "{e}"
    );
    assert_eq!(b.update_entity_initial_speed("ap", 0.0), Ok(()));
    assert_eq!(*seen.lock().unwrap(), 0);
}

/// scensim #387: `~/set_door` reaches the world server as SetDoor, by the entity's handle,
/// and its DoorResult comes back without the `DOOR_` prefix, with the bridge's sim time.
#[test]
fn a_door_goes_to_the_world_server_by_handle() {
    let seen = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let log = seen.clone();
    let mut inner = honest();
    let mut b = backend(&server(Box::new(move |req| {
        if let Some(wire::request::Request::SetDoor(r)) = &req.request {
            log.lock().unwrap().push((r.handle, r.door, r.open));
            let (result, detail) = if r.door == wire::Door::Rr as i32 {
                (wire::DoorResult::DoorUnsupportedVehicle, "no doors on it")
            } else {
                (wire::DoorResult::DoorApplied, "")
            };
            return Some(ok(Some(wire::reply::Reply::Door(wire::DoorReply {
                result: result as i32,
                detail: detail.into(),
            }))));
        }
        inner(req)
    })));
    b.initialize(&episode()).unwrap();
    b.spawn(&vehicle("parked", Driver::Scenario, 0.0)).unwrap();
    let handle = b.handle_of("parked").unwrap();
    let a = b.set_door("parked", "fl", true);
    assert_eq!(a.result, "APPLIED", "{a:?}");
    assert_eq!(a.sim_time, b.sim_time);
    let a = b.set_door("parked", "RR", false);
    assert_eq!(
        (a.result.as_str(), a.detail.as_str()),
        ("UNSUPPORTED_VEHICLE", "no doors on it")
    );
    assert_eq!(
        *seen.lock().unwrap(),
        [
            (handle, wire::Door::Fl as i32, true),
            (handle, wire::Door::Rr as i32, false)
        ]
    );
}

/// scensim #387: what the bridge answers itself, sending nothing: an entity the scenario does
/// not have, and a door with no name; a server without DOORS answers UNSUPPORTED_SIMULATOR.
#[test]
fn a_door_the_bridge_cannot_name_is_answered_here() {
    let sent = std::sync::Arc::new(std::sync::Mutex::new(0usize));
    let log = sent.clone();
    let mut inner = honest();
    let mut b = backend(&server(Box::new(move |req| {
        if let Some(wire::request::Request::SetDoor(_)) = &req.request {
            *log.lock().unwrap() += 1;
        }
        inner(req)
    })));
    b.initialize(&episode()).unwrap();
    b.spawn(&vehicle("parked", Driver::Scenario, 0.0)).unwrap();
    let a = b.set_door("nobody", "FL", true);
    assert_eq!(a.result, "UNKNOWN_ENTITY", "{a:?}");
    assert!(a.detail.contains("'nobody'"), "{a:?}");
    let a = b.set_door("parked", "boot", true);
    assert_eq!(a.result, "REFUSED", "{a:?}");
    assert!(a.detail.contains("FL, FR, RL, RR or ALL"), "{a:?}");
    assert_eq!(*sent.lock().unwrap(), 0);
    let a = b.set_door("parked", "ALL", true);
    assert_eq!(a.result, "UNSUPPORTED_SIMULATOR", "{a:?}");
    assert_eq!(*sent.lock().unwrap(), 1);
}

/// The seeds of every LoadWorld the bridge sends: `(has_seed, seed)`.
/// Each LoadWorld's (has_seed, seed), in order.
type SeedLog = std::sync::Arc<std::sync::Mutex<Vec<(bool, u64)>>>;

fn seed_recorder() -> (String, SeedLog) {
    let loads = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let seen = loads.clone();
    let mut inner = honest_with(CARLA_LIKE, "one");
    let endpoint = server(Box::new(move |req| {
        if let Some(wire::request::Request::LoadWorld(l)) = &req.request {
            seen.lock().unwrap().push((l.has_seed, l.seed));
        }
        inner(req)
    }));
    (endpoint, loads)
}

/// scensim #29: the run's world seed (`~/set_run_seed`, before SSv2 starts) rides the run's
/// Initialize, and a load between scenarios carries it without using it up, so the run itself
/// gets it; `~/get_run_seed` then says what the world applied.
#[test]
fn the_runs_seed_rides_its_initialize_after_a_map_load() {
    let (endpoint, loads) = seed_recorder();
    let mut b = backend(&endpoint);
    b.set_run_seed(Some(7));
    b.load_map("/nonexistent/Town02/lanelet2_map.osm").unwrap();
    b.initialize(&Episode {
        lanelet2_map_path: "/nonexistent/Town02/lanelet2_map.osm".into(),
        ..episode()
    })
    .unwrap();
    assert_eq!(*loads.lock().unwrap(), vec![(true, 7), (true, 7)]);
    let r = b.run_seed();
    assert_eq!((r.sent, r.applied, r.source.as_str()), (Some(7), 7, "run"));
}

/// The seed is used up by the run's Initialize: a run that never set one gets none, whatever
/// the run before it set.
#[test]
fn a_run_seed_is_used_once() {
    let (endpoint, loads) = seed_recorder();
    let mut b = backend(&endpoint);
    b.set_run_seed(Some(0)); // 0 is a seed
    b.initialize(&episode()).unwrap();
    b.initialize(&episode()).unwrap();
    assert_eq!(*loads.lock().unwrap(), vec![(true, 0), (false, 0)]);
    let r = b.run_seed();
    assert_eq!(
        (r.sent, r.applied, r.source.as_str()),
        (None, 2017, "config")
    );
}

/// Without a set, no seed is sent; reading what was applied changes nothing.
#[test]
fn no_seed_unless_set_and_reading_it_back_changes_nothing() {
    let (endpoint, loads) = seed_recorder();
    let mut b = backend(&endpoint);
    b.initialize(&episode()).unwrap();
    b.set_run_seed(Some(9));
    let before = b.run_seed();
    assert_eq!(b.run_seed(), before);
    assert_eq!(
        before.sent, None,
        "the last Initialize's, not the pending seed"
    );
    b.initialize(&episode()).unwrap();
    assert_eq!(*loads.lock().unwrap(), vec![(false, 0), (true, 9)]);
    assert_eq!(b.run_seed().sent, Some(9));
}

/// scensim #201 item 3: the storyboard's start is announced once per episode, on the frame
/// SSv2 first staged with npc_logic_started, and again in the next episode.
#[test]
fn the_story_start_is_announced_once_per_episode_on_its_first_frame() {
    let mut announced = false;
    let mut out = Vec::new();
    // (frame just ticked, what SSv2 staged for which frame)
    for (frame, staged) in [
        (10, Some((10, false))),
        (11, Some((11, false))),
        (12, Some((12, true))), // the story's first frame
        (13, Some((13, true))),
        (14, Some((15, true))),  // staged for a later frame: not this one's
        (20, Some((20, false))), // the next episode
        (21, Some((21, true))),
        (22, None),
    ] {
        if story_starts_now(staged, frame, &mut announced) {
            out.push(frame);
        }
    }
    assert_eq!(out, vec![12, 21]);
}
