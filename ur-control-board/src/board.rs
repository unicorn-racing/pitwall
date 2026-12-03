//! The board: manifest + supervisor + topic table -> module status, impact analysis, commands
//! and the bridge bandwidth planner. ROS-free; the ROS node feeds the topic table.

use crate::manifest::{Manifest, Module, PublishSpec, TopicSpec};
use crate::supervisor::{ProcState, ProcView, Supervisor};
use crate::topics::{TopicTable, TopicView};
use serde::Serialize;
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Health {
    /// All provided topics at rate.
    Running,
    /// Started less than `grace_s` ago.
    Starting,
    /// Running but a required topic is missing.
    Blocked,
    /// Running, inputs fine, but a provided topic is slow or silent.
    Degraded,
    /// Exited with an error.
    Failed,
    /// Not running.
    Stopped,
    /// Not started by the board, but its topics are alive (someone else runs it).
    External,
    /// External module whose topics are silent.
    Offline,
    /// Being stopped.
    Stopping,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum TopicHealth {
    Live,
    Slow,
    Stale,
    Never,
    /// Event topic (hz 0) or latched topic seen at least once.
    Ok,
}

#[derive(Debug, Clone, Serialize)]
pub struct TopicStatus {
    pub topic: String,
    #[serde(rename = "type")]
    pub ty: String,
    pub expected_hz: f64,
    pub hz: f64,
    pub bps: f64,
    pub health: TopicHealth,
    /// Module that provides it (for requirements).
    pub provider: Option<String>,
    pub history: Vec<f32>,
    pub text: Option<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct ModuleStatus {
    pub id: String,
    pub name: String,
    pub layer: String,
    pub description: String,
    pub nodes: Vec<String>,
    pub managed: bool,
    pub health: Health,
    pub proc: ProcView,
    pub provides: Vec<TopicStatus>,
    pub requires: Vec<TopicStatus>,
    /// Upstream of the motion command: stopping it stops the car.
    pub drives_car: bool,
    pub pending: Option<String>,
}

pub struct Board {
    /// Replaced as a whole when a slot variant or a variable changes.
    man: std::sync::RwLock<Arc<Manifest>>,
    pub sup: Supervisor,
    pub topics: Arc<TopicTable>,
    token: String,
    commands: bool,
    bridge: Mutex<BTreeSet<String>>,
    bridge_file: Option<std::path::PathBuf>,
    pending: Mutex<BTreeMap<String, String>>,
    events: Mutex<Vec<Value>>,
    t0: Instant,
    pub host: String,
    /// Shared so a long action never blocks the e-stop (the lock is held only to clone it).
    action_sink: Mutex<Option<SharedSink>>,
    /// Deadman actions in progress: id -> last heartbeat.
    held: Arc<Mutex<BTreeMap<String, Instant>>>,
    /// Last rate sent per topic on the lite stream (hysteresis).
    lite_sent: Mutex<BTreeMap<String, f64>>,
    /// Telemetry channel configuration for the bridge (DESIGN_V2 §4 `bridge.channels`).
    channels: Mutex<Value>,
    /// Password logins and sessions (auth.rs); without a password file the shared token is used.
    pub auth: crate::auth::Auth,
    /// Topics the ROS side currently subscribes to (it reports them).
    subscribed: Mutex<BTreeSet<String>>,
    /// Topics the ROS side cannot measure (a message type it was not built with).
    unmeasurable: Mutex<BTreeSet<String>>,
    /// Temporary measurements of non-manifest topics: topic -> until when.
    probes: Mutex<BTreeMap<String, Instant>>,
    param_sink: Mutex<Option<Arc<dyn ParamSink>>>,
    ros_window: Mutex<Option<Arc<dyn RosWindow>>>,
    pub bags: crate::bags::Bags,
    config_path: Mutex<Option<std::path::PathBuf>>,
    /// Variables set on the command line (ur_pit_bin, token, ...): never written to the state file.
    cli_vars: BTreeSet<String>,
    pub vitals: Arc<crate::vitals::Vitals>,
    /// Race lock: every command is refused except E-STOP and unlock (`<state_dir>/race_lock` while on, so the
    /// bridge refuses its commands too and a board restart keeps it).
    lock_file: std::path::PathBuf,
    /// Tuning lock: parameters cannot change (set, presets, ROS set_parameters) until unlocked; kept in state_file.
    tune_lock: std::sync::atomic::AtomicBool,
    /// First value read per tunable parameter (shown as the default, used by "reset").
    param_defaults: Mutex<BTreeMap<String, Value>>,
}

/// Reads and writes ROS 2 parameters (the ROS side installs it; the demo board has none).
/// Generic access to the ROS graph for the inspector (topic list, live messages, plots, logs, parameters,
/// services), implemented by the ROS node. Subscriptions exist only while someone watches: dropping the
/// receiver of `watch` ends the subscription.
pub trait RosWindow: Send + Sync {
    /// Topics with their types and publishers (node, reliability, durability).
    fn graph(&self) -> Result<Value, String>;
    /// Live messages of `topic` as JSON, at most `max_hz` per second, or every message when 0
    /// (`{"t", "hz", "bps", "size", "msg"}`).
    /// Arrays longer than `array_limit` are shortened (`{"_len", "_head"}`); 0 = never.
    fn watch(&self, topic: &str, max_hz: f64, array_limit: usize) -> Result<std::sync::mpsc::Receiver<Value>, String>;
    /// Publishes one JSON message (map tools: goals, waypoints).
    fn publish(&self, topic: &str, msg_type: &str, msg: Value) -> Result<(), String>;
    /// JPEG frames of an image topic (sensor_msgs Image or CompressedImage), at most `max_hz`, at most 640 px wide
    /// for raw images; dropping the receiver ends the subscription.
    fn image(&self, topic: &str, max_hz: f64) -> Result<std::sync::mpsc::Receiver<Vec<u8>>, String>;
    /// Calls a service with a JSON request; waits up to `timeout`.
    fn call(&self, service: &str, srv_type: &str, request: Value, timeout: Duration) -> Result<Value, String>;
}

pub trait ParamSink: Send + Sync {
    fn get(&self, node: &str, param: &str) -> Result<Value, String>;
    fn set(&self, node: &str, param: &str, value: &Value) -> Result<(), String>;
    /// Current forward speed of the car [m/s], for the "only when stopped" interlock.
    fn speed(&self) -> Option<f64> {
        None
    }
}

/// Publishes an action's message (the ROS side installs it).
pub type ActionSink = Box<dyn Fn(&PublishSpec) -> Result<(), String> + Send + Sync>;
type SharedSink = Arc<dyn Fn(&PublishSpec) -> Result<(), String> + Send + Sync>;

fn topic_health(spec: Option<&TopicSpec>, v: Option<&TopicView>) -> TopicHealth {
    // Heavy topics the board does not measure (watch mode, DESIGN_V2 §1.2): no data is expected,
    // so they count as fine rather than "never seen".
    let unmeasured = spec.is_some_and(|s| !s.measure && crate::manifest::HEAVY_TYPES.contains(&s.ty.as_str()));
    let Some(v) = v else { return if unmeasured { TopicHealth::Ok } else { TopicHealth::Never } };
    if v.total == 0 {
        return if unmeasured { TopicHealth::Ok } else { TopicHealth::Never };
    }
    let (exp, latched) = spec.map_or((0.0, false), |s| (s.hz, s.latched));
    if latched || exp <= 0.0 {
        return TopicHealth::Ok;
    }
    let stale_after = (3.0 / exp).max(1.0);
    if v.age_s.unwrap_or(f64::INFINITY) > stale_after {
        return TopicHealth::Stale;
    }
    if v.hz >= 0.5 * exp {
        TopicHealth::Live
    } else {
        TopicHealth::Slow
    }
}

fn specs_latched(m: &Module, topic: &str) -> bool {
    m.provides.iter().any(|p| p.topic == topic && p.latched)
}

fn alive(h: TopicHealth) -> bool {
    matches!(h, TopicHealth::Live | TopicHealth::Slow | TopicHealth::Ok)
}

impl Board {
    pub fn new(manifest: Manifest, topics: Arc<TopicTable>, token: String, commands: bool,
               bridge_file: Option<std::path::PathBuf>, state_dir: std::path::PathBuf) -> Self {
        let cli_vars: BTreeSet<String> = manifest.var_overrides.keys().cloned().collect();
        let tune_locked = manifest.state_file.as_ref().and_then(|f| std::fs::read_to_string(f).ok())
            .and_then(|t| serde_json::from_str::<Value>(&t).ok()).is_some_and(|v| v["tune_lock"] == true);
        let manifest = restore_choices(manifest);
        let mut sel = BTreeSet::new();
        if let Some(p) = &bridge_file {
            if let Ok(t) = std::fs::read_to_string(p) {
                if let Ok(v) = serde_json::from_str::<Vec<String>>(&t) {
                    sel.extend(v);
                }
            }
        }
        for m in &manifest.modules {
            for p in &m.provides {
                topics.declare(&p.topic, &p.ty);
            }
        }
        let host = std::fs::read_to_string("/etc/hostname").map(|s| s.trim().to_string()).unwrap_or_default();
        let auth = crate::auth::Auth::new(crate::password_file(), &state_dir);
        let lock_file = state_dir.join("race_lock");
        Self {
            man: std::sync::RwLock::new(Arc::new(manifest)),
            sup: Supervisor::new(state_dir),
            topics,
            token,
            commands,
            bridge: Mutex::new(sel),
            bridge_file,
            pending: Mutex::new(BTreeMap::new()),
            events: Mutex::new(Vec::new()),
            t0: Instant::now(),
            host,
            action_sink: Mutex::new(None),
            held: Arc::new(Mutex::new(BTreeMap::new())),
            lite_sent: Mutex::new(BTreeMap::new()),
            channels: Mutex::new(Value::Null),
            auth,
            subscribed: Mutex::new(BTreeSet::new()),
            unmeasurable: Mutex::new(BTreeSet::new()),
            probes: Mutex::new(BTreeMap::new()),
            param_sink: Mutex::new(None),
            ros_window: Mutex::new(None),
            bags: Default::default(),
            config_path: Mutex::new(None),
            param_defaults: Mutex::new(BTreeMap::new()),
            cli_vars,
            vitals: Default::default(),
            lock_file,
            tune_lock: std::sync::atomic::AtomicBool::new(tune_locked),
        }
    }

    /// Runs a map tool (manifest `map_tools`) with checked inputs; audited.
    pub fn run_tool(&self, id: &str, inputs: &Value) -> Result<Value, String> {
        if !self.commands {
            return Err("commands are disabled on this board (read-only)".into());
        }
        let m = self.manifest();
        let t = m.map_tools.iter().find(|t| t.id == id).ok_or_else(|| format!("unknown tool {id}"))?.clone();
        if t.require_stopped {
            self.stopped(&t.name)?;
        }
        let values = crate::tools::check_inputs(&t, inputs, m.maps_dir.as_deref())?;
        self.event("info", format!("{}: started {:?}", t.name, values));
        let r = crate::tools::run(&t, &values, &m.expansion(), m.maps_dir.as_deref());
        self.audit("tool", json!({"tool": id, "inputs": values, "ok": r["ok"]}));
        self.event(if r["ok"] == true { "info" } else { "warn" }, format!("{}: {}", t.name, if r["ok"] == true { "done" } else { "failed" }));
        Ok(r)
    }

    /// The variables viewers may see: those of the file, not the ones set on the command line (the bridge
    /// token, paths), which /api/lite, /api/maps and /api/static would otherwise show to anyone on the network.
    pub fn public_vars(&self, m: &Manifest) -> BTreeMap<String, String> {
        m.vars.iter().filter(|(k, _)| !self.cli_vars.contains(*k)).map(|(k, v)| (k.clone(), v.clone())).collect()
    }

    pub fn tune_locked(&self) -> bool {
        self.tune_lock.load(std::sync::atomic::Ordering::Relaxed)
    }

    pub fn set_tune_lock(&self, on: bool) {
        self.tune_lock.store(on, std::sync::atomic::Ordering::Relaxed);
        self.save_choices();
        self.audit("tune_lock", json!({"on": on}));
        self.event("info", format!("tuning lock {}", if on { "ON: parameters cannot change" } else { "off" }));
    }

    pub fn locked(&self) -> bool {
        self.lock_file.exists()
    }

    pub fn set_lock(&self, on: bool) -> Result<(), String> {
        let r = if on { std::fs::write(&self.lock_file, b"race lock\n") } else { std::fs::remove_file(&self.lock_file).or_else(|e| if e.kind() == std::io::ErrorKind::NotFound { Ok(()) } else { Err(e) }) };
        r.map_err(|e| format!("{}: {e}", self.lock_file.display()))?;
        self.audit("race_lock", json!({"on": on}));
        self.event(if on { "warn" } else { "info" }, if on { "race lock ON: only E-STOP works".to_string() } else { "race lock off".to_string() });
        Ok(())
    }

    /// Writes the variables and slot variants chosen on the board to `state_file` (if set).
    fn save_choices(&self) {
        let m = self.manifest();
        let Some(f) = &m.state_file else { return };
        let vars: BTreeMap<&String, &String> = m.var_overrides.iter().filter(|(k, _)| !self.cli_vars.contains(*k)).collect();
        let slots: BTreeMap<&String, &String> = m.slots.iter().map(|s| (&s.id, &s.active)).collect();
        let text = serde_json::to_string_pretty(&json!({"vars": vars, "slots": slots, "tune_lock": self.tune_locked()})).unwrap_or_default();
        let tmp = format!("{f}.tmp");
        if let Some(d) = std::path::Path::new(f).parent() {
            let _ = std::fs::create_dir_all(d);
        }
        if let Err(e) = std::fs::write(&tmp, text).and_then(|_| std::fs::rename(&tmp, f)) {
            self.event("warn", format!("could not keep the choices in {f}: {e}"));
        }
    }

    /// The current manifest (cheap: an Arc).
    pub fn manifest(&self) -> Arc<Manifest> {
        self.man.read().unwrap().clone()
    }

    pub fn commands_enabled(&self) -> bool {
        self.commands
    }

    /// With a password set: a live session from POST /api/login. Without: the shared token.
    pub fn check_token(&self, t: &str) -> bool {
        if self.auth.enabled() {
            return self.auth.check(t);
        }
        // Length-independent comparison of the bytes.
        let a = self.token.as_bytes();
        let b = t.as_bytes();
        let mut diff = a.len() ^ b.len();
        for i in 0..a.len().max(b.len()) {
            diff |= (*a.get(i).unwrap_or(&0) ^ *b.get(i).unwrap_or(&0)) as usize;
        }
        diff == 0
    }

    pub fn event(&self, level: &str, text: String) {
        let mut e = self.events.lock().unwrap();
        e.push(json!({"t": self.t0.elapsed().as_secs_f64(), "level": level, "text": text}));
        let n = e.len();
        if n > 200 {
            e.drain(0..n - 200);
        }
    }

    fn layer_index(&self, id: &str) -> usize {
        let manifest = self.manifest();
        let m = manifest.module(id);
        m.and_then(|m| manifest.layers.iter().position(|l| l.id == m.layer)).unwrap_or(usize::MAX)
    }

    pub fn statuses(&self, views: &[TopicView]) -> Vec<ModuleStatus> {
        let manifest = self.manifest();
        self.sup.poll();
        let tv: BTreeMap<&str, &TopicView> = views.iter().map(|v| (v.name.as_str(), v)).collect();
        let specs: BTreeMap<&str, &TopicSpec> = manifest.modules.iter()
            .flat_map(|m| m.provides.iter().map(|p| (p.topic.as_str(), p))).collect();
        let prov = manifest.providers();
        let motion = manifest.motion_module();
        let mut drives: BTreeSet<String> = BTreeSet::new();
        if let Some(mm) = &motion {
            drives.insert(mm.clone());
            drives.extend(manifest.upstream(mm));
        }
        let pending = self.pending.lock().unwrap().clone();
        let unmeasurable = self.unmeasurable.lock().unwrap().clone();
        manifest.modules.iter().map(|m| {
            let ts = |topic: &str, spec: Option<&TopicSpec>| {
                let v = tv.get(topic).copied();
                TopicStatus {
                    topic: topic.to_string(),
                    ty: spec.map(|s| s.ty.clone()).or_else(|| v.map(|v| v.ty.clone())).unwrap_or_default(),
                    expected_hz: spec.map_or(0.0, |s| s.hz),
                    hz: v.map_or(0.0, |v| v.hz),
                    bps: v.map_or(0.0, |v| v.bps),
                    health: if unmeasurable.contains(topic) && v.map_or(true, |v| v.total == 0) { TopicHealth::Ok } else { topic_health(spec, v) },
                    provider: prov.get(topic).cloned(),
                    history: v.map(|v| v.history.clone()).unwrap_or_default(),
                    text: v.and_then(|v| v.text.clone()),
                }
            };
            let provides: Vec<TopicStatus> = m.provides.iter().map(|p| ts(&p.topic, Some(p))).collect();
            let requires: Vec<TopicStatus> = m.requires.iter().map(|t| ts(t, specs.get(t.as_str()).copied())).collect();
            let proc = self.sup.view(&m.id);
            let health = self.health(m, &proc, &provides, &requires);
            ModuleStatus {
                id: m.id.clone(),
                name: m.name.clone(),
                layer: m.layer.clone(),
                description: m.description.clone(),
                nodes: m.nodes.clone(),
                managed: !m.launch.is_empty(),
                health,
                proc,
                provides,
                requires,
                drives_car: drives.contains(&m.id),
                pending: pending.get(&m.id).cloned(),
            }
        }).collect()
    }

    fn health(&self, m: &Module, proc: &ProcView, provides: &[TopicStatus], requires: &[TopicStatus]) -> Health {
        let rated: Vec<&TopicStatus> = provides.iter().filter(|t| t.expected_hz > 0.0).collect();
        let any_alive = provides.iter().any(|t| alive(t.health));
        // Event topics (no rate, not latched) only speak on change: not having seen one yet is fine.
        let all_up = provides.iter()
            .filter(|t| !(t.expected_hz <= 0.0 && t.health == TopicHealth::Never && !specs_latched(m, &t.topic)))
            .all(|t| matches!(t.health, TopicHealth::Live | TopicHealth::Ok))
            && (!provides.is_empty() || proc.state == ProcState::Running || m.launch.is_empty());
        let inputs_ok = requires.iter().all(|t| alive(t.health));
        if m.launch.is_empty() {
            return if provides.is_empty() || any_alive { Health::External } else { Health::Offline };
        }
        match proc.state {
            ProcState::Stopping => Health::Stopping,
            ProcState::Stopped | ProcState::Exited => {
                if !rated.is_empty() && rated.iter().any(|t| t.health == TopicHealth::Live) {
                    Health::External
                } else if proc.state == ProcState::Exited && proc.exit_code != Some(0) {
                    Health::Failed
                } else {
                    Health::Stopped
                }
            }
            ProcState::Running => {
                let young = proc.uptime_s.unwrap_or(0.0) < m.grace_s;
                // Inputs first: a fail-closed node keeps publishing (zeros) without its inputs.
                if young && !(all_up && inputs_ok) {
                    Health::Starting
                } else if !inputs_ok {
                    Health::Blocked
                } else if all_up {
                    Health::Running
                } else {
                    Health::Degraded
                }
            }
        }
    }

    fn active(h: Health) -> bool {
        matches!(h, Health::Running | Health::Starting | Health::Degraded | Health::Blocked | Health::External)
    }

    /// What happens if `id` stops (op "stop") or what it needs (op "start").
    pub fn impact(&self, op: &str, id: &str) -> Value {
        let manifest = self.manifest();
        let views = self.topics.snapshot(false);
        let st = self.statuses(&views);
        let by: BTreeMap<&str, &ModuleStatus> = st.iter().map(|s| (s.id.as_str(), s)).collect();
        let name = |i: &str| manifest.module(i).map(|m| m.name.clone()).unwrap_or_else(|| i.to_string());
        match op {
            "stop" => {
                let lost = manifest.impact_of_stopping(&[id]);
                let affected: Vec<Value> = lost.iter()
                    .filter(|(m, _)| by.get(m.as_str()).map_or(false, |s| Self::active(s.health)))
                    .map(|(m, topics)| json!({"id": m, "name": name(m), "topics": topics}))
                    .collect();
                let motion = manifest.motion_module();
                let stops_car = motion.as_deref() == Some(id)
                    || affected.iter().any(|a| Some(a["id"].as_str().unwrap_or("")) == motion.as_deref());
                let cascade: Vec<String> = affected.iter()
                    .filter(|a| by.get(a["id"].as_str().unwrap_or("")).map_or(false, |s| s.managed))
                    .map(|a| a["id"].as_str().unwrap_or("").to_string()).collect();
                json!({"op": "stop", "id": id, "name": name(id), "affected": affected,
                       "stops_car": stops_car, "motion_topic": manifest.motion_topic, "cascade": cascade})
            }
            _ => {
                let m = manifest.module(id);
                let prov = manifest.providers();
                let missing: Vec<Value> = m.map(|m| m.requires.clone()).unwrap_or_default().iter()
                    .filter(|t| {
                        let p = prov.get(*t);
                        match p {
                            Some(p) => by.get(p.as_str()).map_or(true, |s| !Self::active(s.health)),
                            None => true,
                        }
                    })
                    .map(|t| json!({"topic": t, "provider": prov.get(t), "provider_name": prov.get(t).map(|p| name(p))}))
                    .collect();
                // Stopped managed modules upstream, root first.
                let mut chain: Vec<String> = manifest.upstream(id).into_iter()
                    .filter(|u| by.get(u.as_str()).map_or(false, |s| s.managed && !Self::active(s.health)))
                    .collect();
                chain.sort_by_key(|u| (self.layer_index(u), manifest.modules.iter().position(|m| &m.id == u)));
                json!({"op": "start", "id": id, "name": name(id), "missing": missing,
                       "chain": chain.iter().map(|c| json!({"id": c, "name": name(c)})).collect::<Vec<_>>()})
            }
        }
    }

    /// Runs a command on a worker thread; progress shows in `pending` and the event log.
    pub fn command(self: &Arc<Self>, id: &str, op: &str, with_deps: bool, cascade: bool) -> Result<(), String> {
        let manifest = self.manifest();
        if !self.commands {
            return Err("commands are disabled on this board (read-only)".into());
        }
        let m = manifest.module(id).ok_or_else(|| format!("unknown module {id}"))?.clone();
        if m.launch.is_empty() {
            return Err(format!("{} is external: start and stop it where it runs", m.name));
        }
        if self.pending.lock().unwrap().contains_key(id) {
            return Err(format!("{} is busy", m.name));
        }
        let mut plan: Vec<(String, &'static str)> = Vec::new();
        match op {
            "start" => {
                if with_deps {
                    let imp = self.impact("start", id);
                    for c in imp["chain"].as_array().cloned().unwrap_or_default() {
                        plan.push((c["id"].as_str().unwrap_or("").to_string(), "start"));
                    }
                }
                plan.push((id.to_string(), "start"));
            }
            "stop" => {
                if cascade {
                    let imp = self.impact("stop", id);
                    let mut c: Vec<String> = imp["cascade"].as_array().cloned().unwrap_or_default()
                        .iter().filter_map(|v| v.as_str().map(String::from)).collect();
                    // Downstream first.
                    c.sort_by_key(|u| std::cmp::Reverse(self.layer_index(u)));
                    for u in c {
                        plan.push((u, "stop"));
                    }
                }
                plan.push((id.to_string(), "stop"));
            }
            "restart" => {
                plan.push((id.to_string(), "stop"));
                plan.push((id.to_string(), "start"));
            }
            _ => return Err(format!("unknown command {op}")),
        }
        {
            let mut p = self.pending.lock().unwrap();
            for (mid, o) in &plan {
                p.insert(mid.clone(), format!("{o}_queued"));
            }
        }
        let me = self.clone();
        std::thread::spawn(move || {
            for (mid, o) in plan {
                let Some(mm) = me.manifest().module(&mid).cloned() else { continue };
                me.pending.lock().unwrap().insert(mid.clone(), format!("{o}ping").replace("startping", "starting"));
                let r = if o == "start" {
                    let running = me.sup.view(&mid).state == ProcState::Running;
                    if running { Ok(()) } else { me.sup.start(&mid, &mm.launch).map(|_| ()) }
                } else {
                    let running = me.sup.view(&mid).state == ProcState::Running;
                    if running { me.sup.stop(&mid) } else { Ok(()) }
                };
                me.pending.lock().unwrap().remove(&mid);
                match r {
                    Ok(()) => me.event("info", format!("{}: {o}", mm.name)),
                    Err(e) => me.event("error", e),
                }
                if o == "start" {
                    // Give each module a moment before the next one in a chain.
                    std::thread::sleep(std::time::Duration::from_millis(1500));
                }
            }
        });
        Ok(())
    }

    pub fn set_action_sink(&self, f: ActionSink) {
        *self.action_sink.lock().unwrap() = Some(Arc::from(f));
    }

    fn sink(&self) -> Option<SharedSink> {
        self.action_sink.lock().unwrap().clone()
    }

    /// Tier of an action (`observe` needs no token).
    pub fn action_tier(&self, id: &str) -> Option<String> {
        self.manifest().actions.iter().find(|a| a.id == id).map(|a| a.tier.clone())
    }

    /// Runs an action. `hold`: for deadman actions (`deadman_ms` > 0), `Some(true)` starts or keeps
    /// it going (send at least every `deadman_ms`), `Some(false)` releases it; it then sends its
    /// stop message. Other actions publish `times` messages, then the stop message.
    /// `require_stopped` actions are refused while the car moves (> 0.05 m/s).
    pub fn action(&self, id: &str, hold: Option<bool>) -> Result<Value, String> {
        let manifest = self.manifest();
        let a = manifest.actions.iter().find(|a| a.id == id).ok_or_else(|| format!("unknown action {id}"))?.clone();
        if !self.commands && a.tier != "observe" {
            return Err("commands are disabled on this board (read-only)".into());
        }
        if a.require_stopped {
            let v = self.param_sink.lock().unwrap().as_ref().and_then(|p| p.speed());
            if v.is_some_and(|v| v.abs() > 0.05) {
                return Err(format!("{} needs the car stopped (moving at {:.2} m/s)", a.name, v.unwrap_or(0.0)));
            }
            // On a real car an unknown speed (no fresh odometry) is not "stopped".
            if v.is_none() && manifest.mode.as_deref() == Some("real") {
                return Err(format!("{} needs the car stopped, and its speed is unknown (no odometry: bridge.topics.ego_odom)", a.name));
            }
        }
        let f = self.sink().ok_or("actions need the ROS node (this board has no publisher)")?;
        let dt = std::time::Duration::from_secs_f64(1.0 / a.publish.hz.max(0.1));
        let stop_spec = a.publish.stop_msg.clone().map(|m| PublishSpec { msg: m, times: a.publish.stop_times, stop_msg: None, ..a.publish.clone() });
        if a.deadman_ms > 0 {
            let mut held = self.held.lock().unwrap();
            if hold == Some(false) {
                // Released: the runner notices at its next tick and sends the stop message.
                held.insert(id.to_string(), Instant::now() - std::time::Duration::from_secs(3600));
                return Ok(json!({"ok": true, "held": false}));
            }
            let running = held.contains_key(id);
            held.insert(id.to_string(), Instant::now());
            drop(held);
            if !running {
                let (held, idc, limit) = (self.held.clone(), id.to_string(), std::time::Duration::from_millis(a.deadman_ms as u64));
                let spec = a.publish.clone();
                std::thread::spawn(move || {
                    loop {
                        let alive = held.lock().unwrap().get(&idc).is_some_and(|t| t.elapsed() < limit);
                        if !alive {
                            break;
                        }
                        let _ = f(&spec);
                        std::thread::sleep(dt);
                    }
                    held.lock().unwrap().remove(&idc);
                    if let Some(st) = &stop_spec {
                        for _ in 0..st.times.max(1) {
                            let _ = f(st);
                            std::thread::sleep(dt);
                        }
                    }
                });
                self.audit("action", json!({"id": id, "deadman_ms": a.deadman_ms, "start": true}));
            }
            return Ok(json!({"ok": true, "held": true, "deadman_ms": a.deadman_ms}));
        }
        let mut r = Ok(());
        for i in 0..a.publish.times.max(1) {
            r = f(&a.publish);
            if r.is_err() {
                break;
            }
            if i + 1 < a.publish.times {
                std::thread::sleep(dt);
            }
        }
        // The stop message goes out even if sending failed half way.
        if let Some(st) = &stop_spec {
            for _ in 0..st.times.max(1) {
                std::thread::sleep(dt);
                let _ = f(st);
            }
        }
        r?;
        self.audit("action", json!({"id": id, "name": a.name, "tier": a.tier}));
        Ok(json!({"ok": true}))
    }

    pub fn set_bridge(&self, topics: Vec<String>) {
        let mut b = self.bridge.lock().unwrap();
        *b = topics.into_iter().collect();
        if let Some(p) = &self.bridge_file {
            let v: Vec<&String> = b.iter().collect();
            let _ = std::fs::write(p, serde_json::to_string_pretty(&v).unwrap_or_default());
        }
    }

    pub fn autostart(self: &Arc<Self>) {
        let manifest = self.manifest();
        let ids: Vec<String> = manifest.modules.iter()
            .filter(|m| m.autostart && !m.launch.is_empty()).map(|m| m.id.clone()).collect();
        self.autostart_ids(ids);
    }

    /// Starts these modules (and nothing else), in layer order; running ones are left alone.
    pub fn autostart_ids(self: &Arc<Self>, ids: Vec<String>) {
        let manifest = self.manifest();
        let mut ids: Vec<String> = ids.into_iter().filter(|i| manifest.module(i).is_some_and(|m| !m.launch.is_empty())).collect();
        ids.sort_by_key(|u| self.layer_index(u));
        let me = self.clone();
        std::thread::spawn(move || {
            for id in ids {
                let _ = me.command(&id, "start", false, false);
                while me.pending.lock().unwrap().contains_key(&id) {
                    std::thread::sleep(std::time::Duration::from_millis(100));
                }
            }
        });
    }

    pub fn shutdown(&self) {
        let manifest = self.manifest();
        let mut ids: Vec<String> = manifest.modules.iter().map(|m| m.id.clone()).collect();
        ids.sort_by_key(|u| std::cmp::Reverse(self.layer_index(u)));
        self.sup.stop_all(&ids);
    }

    /// What does not change while the board runs: modules, layers, edges, actions. A viewer
    /// fetches it once per connection; `lite()` then carries only the live values.
    pub fn static_info(&self) -> Value {
        let manifest = self.manifest();
        let motion = manifest.motion_module();
        let mut drives: BTreeSet<String> = BTreeSet::new();
        if let Some(mm) = &motion {
            drives.insert(mm.clone());
            drives.extend(manifest.upstream(mm));
        }
        let modules: Vec<Value> = manifest.modules.iter().map(|m| json!({
            "id": m.id, "name": m.name, "layer": m.layer, "description": m.description, "nodes": m.nodes,
            "managed": !m.launch.is_empty(), "drives_car": drives.contains(&m.id),
            "provides": m.provides, "requires": m.requires,
        })).collect();
        let edges: Vec<Value> = manifest.edges().iter().map(|(p, c, t)| json!({"from": p, "to": c, "topic": t})).collect();
        json!({
            "board": manifest.board, "mode": manifest.mode, "host": self.host,
            "motion_topic": manifest.motion_topic, "layers": manifest.layers,
            "modules": modules, "edges": edges, "actions": manifest.actions, "links": manifest.links,
            "map_tools": manifest.map_tools,
            "commands": self.commands, "token_required": !self.token.is_empty() || self.auth.enabled(), "password_login": self.auth.enabled(),
            // HTTPS in front of the board (UR_PIT_HTTPS_PORT, e.g. Caddy); the viewer offers it and the CA at /ca.crt.
            "https_port": crate::https_port(), "ca_cert": crate::ca_cert_file().is_some(),
            "terminal": crate::terminal::enabled(),
        })
    }

    /// Live values only, small and coarse, for viewers on a radio link: per module the health,
    /// the measured rate of each provided topic (quantized, so jitter does not cause messages)
    /// and whether each required topic is alive. A few hundred bytes; sent only when it changes.
    pub fn lite(&self) -> Value {
        fn q(hz: f64) -> f64 {
            if hz >= 20.0 { (hz / 5.0).round() * 5.0 } else if hz >= 5.0 { hz.round() } else { (hz * 10.0).round() / 10.0 }
        }
        let views = self.topics.snapshot(false);
        let st = self.statuses(&views);
        // Event and latched topics: 1 = alive, 0 = not (their "rate" means nothing).
        // Rated topics: keep the last value sent unless it moved by more than 25 %. The board's
        // health decisions use the exact rates; the viewer only shows them.
        let mut sent = self.lite_sent.lock().unwrap();
        let mut rate = |t: &TopicStatus| -> f64 {
            if t.expected_hz <= 0.0 {
                return f64::from(u8::from(alive(t.health)));
            }
            let v = q(t.hz);
            let e = sent.entry(t.topic.clone()).or_insert(v);
            if (v - *e).abs() > 0.25 * e.max(1.0) || (v == 0.0) != (*e == 0.0) {
                *e = v;
            }
            *e
        };
        let mods: Vec<Value> = st.iter().map(|m| {
            let mut o = json!({"id": m.id, "h": m.health,
                "pr": m.provides.iter().map(|t| rate(t)).collect::<Vec<_>>(),
                "rq": m.requires.iter().map(|t| u8::from(alive(t.health))).collect::<Vec<_>>()});
            if let Some(p) = &m.pending { o["p"] = json!(p); }
            if m.proc.adopted { o["ad"] = json!(1); }
            if let Some(t) = m.provides.iter().find_map(|t| t.text.clone()) { o["tx"] = json!(t); }
            o
        }).collect();
        drop(sent);
        let full = self.state(false);
        let ev = self.events.lock().unwrap();
        let man = self.manifest();
        let mut out = json!({"m": mods, "mo": {"ok": full["motion"]["live"], "fl": full["motion"]["commands_flowing"], "br": full["motion"]["broken"], "hold": full["motion"]["holding"]},
               "ev": ev.len(), "last": ev.last().map(|e| e["text"].clone())});
        // v2, additive: the bridge's status (recording, viewers) when it is fresh (< 3 s).
        if let Some(bs) = self.bridge_status() {
            out["rec"] = bs["recording"].clone();
            out["viewers"] = bs["viewers"].clone();
        }
        // v2, additive: active slot variants and the current vars (only when the manifest has them).
        if !man.slots.is_empty() {
            out["slots"] = json!(man.slots.iter().map(|s| (s.id.clone(), s.active.clone())).collect::<BTreeMap<_, _>>());
        }
        if !man.vars.is_empty() {
            out["vars"] = json!(self.public_vars(&man));
        }
        if let Some(v) = man.vitals.as_ref().and_then(|c| self.vitals.lite(c)) {
            out["vit"] = v;
        }
        if self.locked() {
            out["locked"] = json!(true);
        }
        if self.tune_locked() {
            out["tune_locked"] = json!(true);
        }
        out
    }

    /// Full state for the UI.
    pub fn state(&self, push_history: bool) -> Value {
        let manifest = self.manifest();
        let views = self.topics.snapshot(push_history);
        let st = self.statuses(&views);
        let by: BTreeMap<&str, &ModuleStatus> = st.iter().map(|s| (s.id.as_str(), s)).collect();
        let edges: Vec<Value> = manifest.edges().iter().map(|(p, c, t)| {
            let live = by.get(p.as_str()).and_then(|s| s.provides.iter().find(|x| &x.topic == t))
                .map_or(false, |x| alive(x.health));
            let hz = by.get(p.as_str()).and_then(|s| s.provides.iter().find(|x| &x.topic == t)).map_or(0.0, |x| x.hz);
            json!({"from": p, "to": c, "topic": t, "live": live, "hz": hz})
        }).collect();
        let sel = self.bridge.lock().unwrap().clone();
        let topics: Vec<Value> = views.iter().map(|v| json!({
            "name": v.name, "type": v.ty, "hz": v.hz, "bps": v.bps, "msg_bytes": v.msg_bytes,
            "age_s": v.age_s, "selected": sel.contains(&v.name), "history": v.history,
            "provider": manifest.providers().get(&v.name),
        })).collect();
        let bridge_bps: f64 = views.iter().filter(|v| sel.contains(&v.name)).map(|v| v.bps).sum();
        let motion = manifest.motion_module();
        // The drive chain is healthy when every module on it (the command module and everything
        // upstream) runs with all its inputs. The command topic alone says little: a fail-closed
        // gate keeps publishing zeros, and a controller that lost its pose may keep publishing
        // commands from stale state (seen on racestack, 2026-11-24).
        let chain: Vec<&ModuleStatus> = st.iter().filter(|s| s.drives_car).collect();
        let broken: Vec<String> = chain.iter()
            .filter(|s| !matches!(s.health, Health::Running | Health::External | Health::Degraded | Health::Starting))
            .map(|s| s.name.clone()).collect();
        let motion_ok = motion.is_some() && broken.is_empty();
        // The command module itself is short of input: a fail-closed gate then publishes zeros, so
        // what still flows is "stop". Only an upstream break with a healthy gate is the dangerous case.
        let holding = motion.as_deref().and_then(|m| by.get(m))
            .is_some_and(|s| matches!(s.health, Health::Blocked));
        let flowing = motion.as_deref().and_then(|m| by.get(m)).map_or(false, |s| {
            s.provides.iter().any(|t| Some(&t.topic) == manifest.motion_topic.as_ref() && t.health == TopicHealth::Live)
        });
        json!({
            "board": manifest.board,
            "mode": manifest.mode,
            "host": self.host,
            "uptime_s": self.t0.elapsed().as_secs_f64(),
            "commands": self.commands,
            "token_required": !self.token.is_empty() || self.auth.enabled(),
            "password_login": self.auth.enabled(),
            "layers": manifest.layers,
            "modules": st,
            "edges": edges,
            "topics": topics,
            "bridge": {"selected": sel, "bps": bridge_bps},
            "motion": {"topic": manifest.motion_topic, "module": motion, "live": motion_ok,
                       "commands_flowing": flowing, "broken": broken, "holding": holding},
            "events": self.events.lock().unwrap().clone(),
            "actions": manifest.actions,
            "links": manifest.links,
        })
    }

    // ---------------- ur-pit v2 control plane (DESIGN_V2 §6) ----------------

    /// Records a Tier 1/2 operation in the event log and, when the manifest names an
    /// `events_topic` and a publisher is installed, on that topic as one JSON line (so the
    /// telemetry recorder keeps it in the run's timeline).
    pub fn audit(&self, kind: &str, detail: Value) {
        let line = json!({"kind": kind, "t_board": self.t0.elapsed().as_secs_f64(), "detail": detail});
        self.event("audit", line.to_string());
        let manifest = self.manifest();
        if let (Some(topic), Some(f)) = (manifest.events_topic.as_ref(), self.sink()) {
            let spec = PublishSpec {
                topic: topic.clone(),
                ty: "std_msgs/msg/String".into(),
                msg: json!({"data": line.to_string()}),
                times: 1,
                hz: 10.0,
                stop_msg: None,
                stop_times: 0,
            };
            let _ = f(&spec);
        }
    }

    /// Swaps a slot to another variant: the running variant is stopped, the manifest rebuilt,
    /// and the new variant started (with its inputs) if the old one was running.
    pub fn select_slot(self: &Arc<Self>, slot: &str, variant: &str) -> Result<Value, String> {
        if !self.commands {
            return Err("commands are disabled on this board (read-only)".into());
        }
        let cur = self.manifest();
        let s = cur.slots.iter().find(|s| s.id == slot).ok_or_else(|| format!("unknown slot {slot}"))?;
        if s.active == variant {
            return Ok(json!({"ok": true, "changed": false}));
        }
        let next = cur.rebuild(None, Some((slot, variant)))?;
        if self.pending.lock().unwrap().contains_key(slot) {
            return Err(format!("{slot} is busy"));
        }
        // Other modules whose launch uses `${slot.<slot>}` change with it.
        let affected: Vec<String> = next
            .modules
            .iter()
            .filter(|m| m.id != slot && cur.module(&m.id).is_some_and(|o| o.launch != m.launch))
            .map(|m| m.id.clone())
            .collect();
        let was_running = self.sup.view(slot).state == ProcState::Running;
        let from = s.active.clone();
        if was_running {
            self.sup.stop(slot)?;
        }
        *self.man.write().unwrap() = Arc::new(next);
        self.save_choices();
        if was_running {
            self.command(slot, "start", true, false)?;
        }
        // Restarted so they do not keep running with the old variant's settings.
        let mut restarted = Vec::new();
        for id in &affected {
            if self.sup.view(id).state == ProcState::Running {
                self.command(id, "restart", false, false)?;
                restarted.push(id.clone());
            }
        }
        self.audit("slot", json!({"slot": slot, "from": from, "to": variant, "restarted": was_running, "affected": affected, "also_restarted": restarted}));
        Ok(json!({"ok": true, "changed": true, "restarted": was_running, "affected": affected, "also_restarted": restarted}))
    }

    /// Changes manifest variables. Modules whose expanded launch command changes are listed as
    /// `affected`; with `restart_affected` the running ones among them are restarted.
    pub fn set_vars(self: &Arc<Self>, vars: &BTreeMap<String, String>, restart_affected: bool) -> Result<Value, String> {
        if !self.commands {
            return Err("commands are disabled on this board (read-only)".into());
        }
        let cur = self.manifest();
        let next = cur.rebuild(Some(vars), None)?;
        let affected: Vec<String> = next
            .modules
            .iter()
            .filter(|m| cur.module(&m.id).map_or(true, |o| o.launch != m.launch))
            .map(|m| m.id.clone())
            .collect();
        *self.man.write().unwrap() = Arc::new(next);
        self.save_choices();
        let mut restarted = Vec::new();
        if restart_affected {
            for id in &affected {
                if self.sup.view(id).state == ProcState::Running {
                    self.command(id, "restart", false, false)?;
                    restarted.push(id.clone());
                }
            }
        }
        self.audit("vars", json!({"vars": vars, "affected": affected, "restarted": restarted}));
        Ok(json!({"ok": true, "affected": affected, "restarted": restarted}))
    }

    /// Emergency stop: (1) stop the module that publishes the motion command, then the modules
    /// that feed it (controller, planner) outside the first layer (sensors stay up); (2) publish a
    /// zero command on the motion topic for 0.5 s; (3) audit. Synchronous: returns when done.
    /// Order matters: a running drive gate republishes on the motion topic at its own rate, so
    /// zeros published while it runs would be overwritten.
    pub fn estop(&self) -> Result<Value, String> {
        let manifest = self.manifest();
        let motion = manifest.motion_module();
        let mut stopped = Vec::new();
        let mut errors = Vec::new();
        if let Some(mm) = &motion {
            let mut order = vec![mm.clone()];
            let first_layer = manifest.layers.iter().find(|l| !l.aside).map(|l| l.id.clone());
            if let Some(m) = manifest.module(mm) {
                let prov = manifest.providers();
                for r in &m.requires {
                    if let Some(p) = prov.get(r) {
                        let in_sources = manifest.module(p).map(|x| Some(&x.layer) == first_layer.as_ref()).unwrap_or(true);
                        if !in_sources && !order.contains(p) {
                            order.push(p.clone());
                        }
                    }
                }
            }
            for id in order {
                let m = manifest.module(&id);
                if m.is_some_and(|m| !m.launch.is_empty()) && self.sup.view(&id).state == ProcState::Running {
                    match self.sup.stop(&id) {
                        Ok(()) => stopped.push(id),
                        Err(e) => errors.push(e),
                    }
                }
            }
        }
        let mut zeros_sent = 0u32;
        if let Some(topic) = &manifest.motion_topic {
            let ty = manifest.modules.iter().flat_map(|m| m.provides.iter()).find(|p| &p.topic == topic).map(|p| p.ty.clone());
            if let (Some(ty), Some(f)) = (ty, self.sink()) {
                // An empty message: every field zero (speed, steering, ...).
                let spec = PublishSpec { topic: topic.clone(), ty, msg: json!({}), times: 1, hz: 50.0, stop_msg: None, stop_times: 0 };
                for _ in 0..25 {
                    if f(&spec).is_ok() {
                        zeros_sent += 1;
                    }
                    std::thread::sleep(std::time::Duration::from_millis(20));
                }
            }
        }
        let r = json!({"ok": errors.is_empty(), "stopped": &stopped, "zeros_sent": zeros_sent, "errors": errors});
        self.event("error", format!("E-STOP: stopped {}, {} zero commands", if stopped.is_empty() { "nothing".to_string() } else { stopped.join(", ") }, zeros_sent));
        self.audit("estop", r.clone());
        Ok(r)
    }

    /// `<state_dir>/bridge_status.json` written by ur_pit_bridge once a second; None when absent or
    /// older than 3 s (bridge not running).
    pub fn bridge_status(&self) -> Option<Value> {
        let p = self.sup.dir().join("bridge_status.json");
        let v: Value = serde_json::from_str(&std::fs::read_to_string(p).ok()?).ok()?;
        let age = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).ok()?.as_secs_f64() - v["t"].as_f64()?;
        (age < 3.0).then_some(v)
    }

    /// One JSON for an agent or a CLI: what runs, what is wrong and why (DESIGN_V2 §7.2).
    pub fn snapshot(&self) -> Value {
        let manifest = self.manifest();
        let st = self.state(false);
        let modules = st["modules"].as_array().cloned().unwrap_or_default();
        let unhealthy: Vec<Value> = modules
            .iter()
            .filter(|m| matches!(m["health"].as_str(), Some("failed" | "blocked" | "degraded" | "offline")))
            .map(|m| {
                let id = m["id"].as_str().unwrap_or("");
                let missing: Vec<&Value> = m["requires"].as_array().map(|r| r.iter().filter(|t| t["health"] != "live" && t["health"] != "ok").map(|t| &t["topic"]).collect()).unwrap_or_default();
                let slow: Vec<&Value> = m["provides"].as_array().map(|r| r.iter().filter(|t| t["health"] != "live" && t["health"] != "ok").map(|t| &t["topic"]).collect()).unwrap_or_default();
                json!({"id": id, "name": m["name"], "health": m["health"], "missing_inputs": missing,
                       "outputs_not_live": slow, "log_tail": self.sup.log(id, 30)})
            })
            .collect();
        let running: Vec<&Value> = modules.iter().filter(|m| m["proc"]["state"] == "running").map(|m| &m["id"]).collect();
        let events = self.events.lock().unwrap();
        let recent: Vec<Value> = events.iter().rev().take(20).cloned().collect();
        json!({
            "board": manifest.board,
            "mode": manifest.mode,
            "uptime_s": self.t0.elapsed().as_secs_f64(),
            "drive_chain": st["motion"],
            "slots": manifest.slots.iter().map(|s| json!({"id": s.id, "active": s.active,
                "variants": s.variants.iter().map(|v| &v.id).collect::<Vec<_>>()})).collect::<Vec<_>>(),
            "vars": self.public_vars(&manifest),
            "running": running,
            "unhealthy": unhealthy,
            "recent_events": recent,
            "bridge": self.bridge_status(),
        })
    }

    /// Additive v2 fields for /api/static (DESIGN_V2 §6.1, Q3).
    pub fn static_v2(&self) -> Value {
        let manifest = self.manifest();
        let ws_port = manifest.bridge.as_ref().and_then(|b| b["ws_port"].as_u64()).unwrap_or(7400);
        json!({
            "slots": manifest.slots,
            "vars": self.public_vars(&manifest),
            "tunable_params": manifest.tunable_params,
            "ws_port": ws_port,
            "watch_mode": manifest.watch_mode,
            "bridge_channels": manifest.bridge.as_ref().map(|b| b["channels"].clone()),
        })
    }

    // ---------------- maps, recordings, topics, channels, params (DESIGN_V2 §6.1) ----------------

    /// Maps under `maps_dir`: one folder per map, with its racelines and OT sector files.
    pub fn maps(&self) -> Value {
        let manifest = self.manifest();
        let dir = manifest.maps_dir.clone().unwrap_or_default();
        let mut maps = Vec::new();
        if let Ok(rd) = std::fs::read_dir(&dir) {
            let mut dirs: Vec<_> = rd.flatten().filter(|e| e.path().is_dir()).collect();
            dirs.sort_by_key(|e| e.file_name());
            for e in dirs {
                let name = e.file_name().to_string_lossy().to_string();
                let mut racelines = Vec::new();
                let mut ot = Vec::new();
                if let Ok(files) = std::fs::read_dir(e.path()) {
                    let mut fs: Vec<String> = files.flatten().map(|f| f.file_name().to_string_lossy().to_string()).collect();
                    fs.sort();
                    for f in fs {
                        let l = f.to_lowercase();
                        if l.contains("ot_sector") && (l.ends_with(".yaml") || l.ends_with(".yml")) {
                            ot.push(format!("{name}/{f}"));
                        } else if (l.contains("waypoint") || l.contains("raceline")) && (l.ends_with(".json") || l.ends_with(".csv")) {
                            racelines.push(format!("{name}/{f}"));
                        }
                    }
                }
                let has = |f: &str| e.path().join(f).exists();
                maps.push(json!({"name": name, "racelines": racelines, "ot_sectors": ot,
                    // What the map can be used for: localizing (SLAM .pbstream) and driving (raceline + sectors).
                    "localize": has(&format!("{name}.pbstream")) || has(&format!("{name}.yaml")),
                    "drive": has("global_waypoints.json") && has("speed_scaling.yaml") && has("ot_sectors.yaml")}));
            }
        }
        json!({"maps_dir": dir, "maps": maps, "vars": self.public_vars(&manifest)})
    }

    /// Folder of the car-side recordings.
    pub fn recordings_dir(&self) -> Option<std::path::PathBuf> {
        self.manifest().recordings_dir.as_ref().map(std::path::PathBuf::from)
    }

    pub fn recordings(&self) -> Value {
        let mut out = Vec::new();
        if let Some(d) = self.recordings_dir() {
            if let Ok(rd) = std::fs::read_dir(d) {
                for e in rd.flatten() {
                    let name = e.file_name().to_string_lossy().to_string();
                    if !name.ends_with(".urtel") {
                        continue;
                    }
                    let md = e.metadata().ok();
                    let mtime = md.as_ref().and_then(|m| m.modified().ok()).and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok()).map(|d| d.as_secs_f64()).unwrap_or(0.0);
                    out.push(json!({"name": name, "size_bytes": md.map(|m| m.len()).unwrap_or(0), "mtime_s": mtime}));
                }
            }
        }
        out.sort_by(|a, b| b["mtime_s"].as_f64().partial_cmp(&a["mtime_s"].as_f64()).unwrap_or(std::cmp::Ordering::Equal));
        json!({"recordings": out})
    }

    /// The ROS side reports topics whose message type it cannot measure; their health is then
    /// "unknown" (counted as fine) instead of "never seen", so they do not block modules.
    pub fn set_unmeasurable(&self, topics: impl IntoIterator<Item = String>) {
        *self.unmeasurable.lock().unwrap() = topics.into_iter().collect();
    }

    /// The ROS side reports the topics it subscribes to (so the UI can show what costs CPU).
    pub fn set_subscribed(&self, topics: impl IntoIterator<Item = String>) {
        *self.subscribed.lock().unwrap() = topics.into_iter().collect();
    }

    /// Topics the ROS side should measure now: the watched manifest topics (all topics in
    /// watch mode `all`) plus running probes. The ROS side subscribes / unsubscribes to match.
    pub fn wanted_topics(&self) -> (bool, Vec<(String, String, bool)>) {
        let manifest = self.manifest();
        let mut w: Vec<(String, String, bool)> = manifest.watched().iter().map(|t| (t.topic.clone(), t.ty.clone(), t.latched)).collect();
        let now = Instant::now();
        let mut pr = self.probes.lock().unwrap();
        pr.retain(|_, until| *until > now);
        let views = self.topics.snapshot(false);
        for t in pr.keys() {
            if !w.iter().any(|x| &x.0 == t) {
                let ty = views.iter().find(|v| &v.name == t).map(|v| v.ty.clone()).unwrap_or_default();
                w.push((t.clone(), ty, false));
            }
        }
        (manifest.watch_mode == crate::manifest::WatchMode::All, w)
    }

    pub fn topics_info(&self) -> Value {
        let manifest = self.manifest();
        let declared: BTreeSet<String> = manifest.modules.iter().flat_map(|m| m.provides.iter().map(|p| p.topic.clone())).collect();
        let sub = self.subscribed.lock().unwrap().clone();
        let topics: Vec<Value> = self.topics.snapshot(false).into_iter().map(|v| json!({
            "name": v.name, "type": v.ty, "in_manifest": declared.contains(&v.name),
            "subscribed": sub.contains(&v.name), "hz": v.hz, "bps": v.bps, "msg_bytes": v.msg_bytes, "age_s": v.age_s,
        })).collect();
        json!({"watch_mode": manifest.watch_mode, "topics": topics})
    }

    /// Measures a topic for `duration_s` (1-10 s): asks the ROS side to subscribe, waits, and
    /// returns what it saw. The subscription ends by itself.
    pub fn probe(&self, topic: &str, duration_s: f64) -> Value {
        let d = duration_s.clamp(1.0, 10.0);
        self.probes.lock().unwrap().insert(topic.to_string(), Instant::now() + std::time::Duration::from_secs_f64(d + 1.0));
        std::thread::sleep(std::time::Duration::from_secs_f64(d));
        let entry = self.topics_info()["topics"].as_array().and_then(|a| a.iter().find(|t| t["name"] == topic).cloned());
        json!({"ok": true, "entry": entry})
    }

    pub fn channels(&self) -> Value {
        let c = self.channels.lock().unwrap().clone();
        if c.is_null() {
            self.manifest().bridge.as_ref().map(|b| b["channels"].clone()).unwrap_or(Value::Null)
        } else {
            c
        }
    }

    /// Stores the channel choice and writes it to `<state_dir>/bridge_channels.json`, which the
    /// bridge reads (it unsubscribes the ROS topics of channels that are off).
    pub fn set_channels(&self, ch: Value) -> Result<(), String> {
        if !ch.is_object() {
            return Err("channels must be an object".into());
        }
        let path = self.sup.dir().join("bridge_channels.json");
        std::fs::write(&path, serde_json::to_string_pretty(&ch).unwrap_or_default()).map_err(|e| format!("{}: {e}", path.display()))?;
        *self.channels.lock().unwrap() = ch.clone();
        self.audit("channels", ch);
        Ok(())
    }

    pub fn set_ros_window(&self, w: Arc<dyn RosWindow>) {
        *self.ros_window.lock().unwrap() = Some(w);
    }

    pub fn ros_window(&self) -> Option<Arc<dyn RosWindow>> {
        self.ros_window.lock().unwrap().clone()
    }

    /// Viewing needs a login when the car has a password or a token (the inspector shows raw data).
    pub fn view_ok(&self, token: &str) -> bool {
        (self.token.is_empty() && !self.auth.enabled()) || self.check_token(token)
    }

    pub fn set_param_sink(&self, s: Arc<dyn ParamSink>) {
        *self.param_sink.lock().unwrap() = Some(s);
    }

    /// Tunable parameters with their current value and default (first value read).
    pub fn params(&self) -> Value {
        let manifest = self.manifest();
        let sink = self.param_sink.lock().unwrap().clone();
        let mut defaults = self.param_defaults.lock().unwrap();
        // A node that does not answer (not running) is asked once, not once per parameter: each try waits
        // up to 3 s, and seven parameters of a stopped controller kept the page waiting 21 s.
        let mut dead: BTreeMap<String, String> = BTreeMap::new();
        let list: Vec<Value> = manifest.tunable_params.iter().map(|p| {
            let mut v = serde_json::to_value(p).unwrap_or(json!({}));
            let cur = sink.as_ref().map(|s| match dead.get(&p.node) {
                Some(e) => Err(e.clone()),
                None => s.get(&p.node, &p.param).inspect_err(|e| {
                    if e.contains("no answer") {
                        dead.insert(p.node.clone(), e.clone());
                    }
                }),
            });
            match cur {
                Some(Ok(x)) => {
                    defaults.entry(p.id.clone()).or_insert_with(|| x.clone());
                    v["value"] = x;
                }
                Some(Err(e)) => {
                    v["value"] = Value::Null;
                    v["error"] = json!(e);
                }
                None => {
                    v["value"] = Value::Null;
                    v["error"] = json!("parameters need the ROS node");
                }
            }
            v["default"] = defaults.get(&p.id).cloned().unwrap_or(Value::Null);
            v
        }).collect();
        json!({"params": list})
    }

    /// Validates bounds and the motion interlock, then sets each parameter. All or nothing is
    /// not possible over ROS; the reply lists what was set.
    /// Refuses when the car moves (> 0.05 m/s), and on a real car when its speed is unknown.
    pub fn stopped(&self, what: &str) -> Result<(), String> {
        let v = self.param_sink.lock().unwrap().as_ref().and_then(|p| p.speed());
        if v.is_some_and(|v| v.abs() > 0.05) {
            return Err(format!("{what} needs the car stopped (moving at {:.2} m/s)", v.unwrap_or(0.0)));
        }
        if v.is_none() && self.manifest().mode.as_deref() == Some("real") {
            return Err(format!("{what} needs the car stopped, and its speed is unknown (no odometry)"));
        }
        Ok(())
    }

    /// Generic parameter change (inspector, presets): only with the car stopped, except parameters the manifest
    /// lists as tunable while moving.
    pub fn param_change_ok(&self, node: &str, names: &[String]) -> Result<(), String> {
        if !self.commands {
            return Err("commands are disabled on this board (read-only)".into());
        }
        if self.tune_locked() {
            return Err("tuning is locked: unlock it in TUNE & MAPS first".into());
        }
        let m = self.manifest();
        let norm = |n: &str| format!("/{}", n.trim_start_matches('/'));
        let all_moving_ok = !names.is_empty()
            && names.iter().all(|n| m.tunable_params.iter().any(|p| p.allow_while_moving && norm(&p.node) == norm(node) && &p.param == n));
        if all_moving_ok { Ok(()) } else { self.stopped(&format!("changing parameters of {node}")) }
    }

    /// The manifest file, so the config can be read again without a restart (`reload`).
    pub fn set_config_path(&self, p: std::path::PathBuf) {
        *self.config_path.lock().unwrap() = Some(p);
    }

    /// Reads the manifest file again, keeping the current variables and slot choices. Running modules keep running;
    /// changed launch lines take effect at their next start. Returns what changed.
    pub fn reload(&self) -> Result<Value, String> {
        let path = self.config_path.lock().unwrap().clone().ok_or("this board does not know its config file")?;
        let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        let cur = self.manifest();
        let active: BTreeMap<String, String> = cur.slots.iter().map(|s| (s.id.clone(), s.active.clone())).collect();
        let next = Manifest::build(&text, &cur.var_overrides, &active).or_else(|_| Manifest::build(&text, &cur.var_overrides, &BTreeMap::new()))?;
        let as_map = |m: &Manifest| -> BTreeMap<String, String> { m.modules.iter().map(|x| (x.id.clone(), serde_json::to_string(x).unwrap_or_default())).collect() };
        let (a, b) = (as_map(&cur), as_map(&next));
        let added: Vec<&String> = b.keys().filter(|k| !a.contains_key(*k)).collect();
        let removed: Vec<&String> = a.keys().filter(|k| !b.contains_key(*k)).collect();
        let changed: Vec<&String> = b.iter().filter(|(k, v)| a.get(*k).is_some_and(|x| x != *v)).map(|(k, _)| k).collect();
        let still_running: Vec<&String> = removed.iter().copied().filter(|id| self.sup.view(id).state == ProcState::Running).collect();
        let summary = json!({"added": added, "removed": removed, "changed": changed, "removed_but_running": still_running});
        *self.man.write().unwrap() = Arc::new(next);
        self.audit("reload", summary.clone());
        self.event("info", format!("config reloaded: {} added, {} removed, {} changed", added.len(), removed.len(), changed.len()));
        Ok(summary)
    }

    pub fn bags_dir(&self) -> std::path::PathBuf {
        crate::bags::bags_dir(self.recordings_dir(), self.sup.dir())
    }

    pub fn maps_path(&self) -> Option<std::path::PathBuf> {
        self.manifest().maps_dir.clone().map(std::path::PathBuf::from)
    }

    pub fn presets_dir(&self) -> std::path::PathBuf {
        self.manifest().presets_dir.clone().map(std::path::PathBuf::from).unwrap_or_else(|| self.sup.dir().join("presets"))
    }

    pub fn set_params(&self, updates: &[(String, Value)]) -> Result<Value, String> {
        if !self.commands {
            return Err("commands are disabled on this board (read-only)".into());
        }
        if self.tune_locked() {
            return Err("tuning is locked: unlock it in TUNE & MAPS first".into());
        }
        let manifest = self.manifest();
        let sink = self.param_sink.lock().unwrap().clone().ok_or("parameters need the ROS node")?;
        let moving = sink.speed().is_some_and(|v| v.abs() > 0.05);
        let mut checked = Vec::new();
        for (id, val) in updates {
            let p = manifest.tunable_params.iter().find(|p| &p.id == id).ok_or_else(|| format!("unknown parameter {id}"))?;
            if moving && !p.allow_while_moving {
                return Err(format!("{id} can only change while the car is stopped"));
            }
            let val = match p.ty.as_str() {
                "bool" => json!(val.as_bool().ok_or_else(|| format!("{id}: expected true/false"))?),
                "int" => json!(val.as_f64().ok_or_else(|| format!("{id}: expected a number"))?.round() as i64),
                _ => json!(val.as_f64().ok_or_else(|| format!("{id}: expected a number"))?),
            };
            if let Some(x) = val.as_f64() {
                if p.min.is_some_and(|m| x < m) || p.max.is_some_and(|m| x > m) {
                    return Err(format!("{id} = {x} is outside [{}, {}]", p.min.map_or("-inf".into(), |m| m.to_string()), p.max.map_or("inf".into(), |m| m.to_string())));
                }
            }
            checked.push((p.clone(), val));
        }
        let mut done = Vec::new();
        for (p, val) in checked {
            {
                let mut d = self.param_defaults.lock().unwrap();
                if !d.contains_key(&p.id) {
                    if let Ok(old) = sink.get(&p.node, &p.param) {
                        d.insert(p.id.clone(), old);
                    }
                }
            }
            sink.set(&p.node, &p.param, &val).map_err(|e| format!("{}: {e}", p.id))?;
            done.push(json!({"id": p.id, "value": val}));
        }
        self.audit("param", json!({"set": done}));
        Ok(json!({"ok": true, "params": self.params()["params"]}))
    }

    /// Writes the current parameter values to `<state_dir>/params_preset.yaml`.
    pub fn save_params(&self) -> Result<Value, String> {
        let p = self.params();
        let mut out = String::from("# ur-pit tunable parameters (POST /api/params/save)\n");
        for x in p["params"].as_array().cloned().unwrap_or_default() {
            if !x["value"].is_null() {
                out.push_str(&format!("{}: {}  # {}.{}\n", x["id"].as_str().unwrap_or(""), x["value"], x["node"].as_str().unwrap_or(""), x["param"].as_str().unwrap_or("")));
            }
        }
        let path = self.sup.dir().join("params_preset.yaml");
        std::fs::write(&path, out).map_err(|e| format!("{}: {e}", path.display()))?;
        self.audit("params_save", json!({"path": path}));
        Ok(json!({"ok": true, "path": path}))
    }
}

/// Applies the choices kept in `state_file` (variables declared in the file, known slot variants). Anything
/// unknown (a variable or variant removed from the file since) is skipped.
fn restore_choices(m: Manifest) -> Manifest {
    let Some(f) = m.state_file.clone() else { return m };
    let Ok(text) = std::fs::read_to_string(&f) else { return m };
    let Ok(v) = serde_json::from_str::<Value>(&text) else {
        eprintln!("[control_board] {f}: not JSON, ignored");
        return m;
    };
    let vars: BTreeMap<String, String> = v["vars"].as_object().map(|o| {
        o.iter().filter(|(k, _)| m.vars.contains_key(*k) && !m.var_overrides.contains_key(*k))
            .filter_map(|(k, x)| x.as_str().map(|x| (k.clone(), x.to_string()))).collect()
    }).unwrap_or_default();
    let mut out = if vars.is_empty() { m } else { m.rebuild(Some(&vars), None).unwrap_or_else(|e| { eprintln!("[control_board] {f}: {e}"); m.clone() }) };
    if let Some(o) = v["slots"].as_object() {
        for (slot, var) in o {
            let Some(var) = var.as_str() else { continue };
            let ok = out.slots.iter().any(|s| &s.id == slot && s.variants.iter().any(|x| x.id == var));
            if ok {
                if let Ok(n) = out.rebuild(None, Some((slot, var))) {
                    out = n;
                }
            }
        }
    }
    eprintln!("[control_board] choices from {f}: vars {:?}", vars);
    out
}

#[cfg(test)]
mod choice_tests {
    use super::*;

    #[test]
    fn choices_survive_a_restart() {
        let dir = std::env::temp_dir().join(format!("urpit-choices-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let f = dir.join("choices.json");
        let text = format!("state_file: {}\n{}", f.display(), crate::manifest::tests::V2);
        let m = Manifest::with_vars(&text, &[("token".into(), "x".into())]).unwrap();
        let b = Arc::new(Board::new(m, Arc::new(TopicTable::default()), String::new(), true, None, dir.clone()));
        b.set_vars(&[("map".to_string(), "hall".to_string())].into_iter().collect(), false).unwrap();
        b.select_slot("localization", "pf").unwrap();
        assert!(!b.lite()["vars"].as_object().unwrap().contains_key("token"), "command-line vars stay private");
        let saved = std::fs::read_to_string(&f).unwrap();
        assert!(saved.contains("hall") && saved.contains("pf") && !saved.contains("token"), "{saved}");
        // A new board (reboot) starts with them.
        let m2 = Manifest::with_vars(&text, &[("token".into(), "x".into())]).unwrap();
        let b2 = Board::new(m2, Arc::new(TopicTable::default()), String::new(), true, None, dir.clone());
        assert_eq!(b2.manifest().vars.get("map").map(String::as_str), Some("hall"));
        assert_eq!(b2.manifest().slots[0].active, "pf");
        let _ = std::fs::remove_dir_all(&dir);
    }
    #[test]
    fn slot_change_lists_modules_using_the_slot_variable() {
        let m = Manifest::from_yaml(&crate::manifest::tests::v2_slot_var()).unwrap();
        let dir = std::env::temp_dir().join(format!("urpit-slotvar-{}", std::process::id()));
        let b = Arc::new(Board::new(m, Arc::new(TopicTable::default()), String::new(), true, None, dir));
        let r = b.select_slot("localization", "pf").unwrap();
        assert_eq!(r["affected"], json!(["gate"]));
        assert_eq!(r["also_restarted"], json!([]), "gate was not running");
        assert_eq!(b.manifest().module("gate").unwrap().launch[2], "echo pf; sleep 60");
        assert!(!b.lite()["vars"].as_object().unwrap().keys().any(|k| k.starts_with("slot.")));
    }
}
