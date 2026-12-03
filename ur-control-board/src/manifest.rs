//! The board manifest: the rules a stack follows to appear on the Control Board
//! (docs/CONTROL_BOARD.md). A stack is a set of modules. A module is a group of processes that
//! is started and stopped together, and it declares only topics:
//!
//! - `provides`: topics it publishes, with the rate it should reach,
//! - `requires`: topics it cannot work without.
//!
//! Every dependency arrow on the board is derived from those two lists (the provider of a
//! required topic is the module that provides it), so a stack never writes its graph by hand.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Manifest {
    /// Shown in the header, e.g. "racestack on the built-in simulator".
    pub board: String,
    /// `sim` or `real`: shown on the board so nobody confuses the two.
    #[serde(default)]
    pub mode: Option<String>,
    /// Layers from top (upstream) to bottom (downstream). Every module names one.
    pub layers: Vec<Layer>,
    pub modules: Vec<Module>,
    /// Values substituted for `${name}` in every launch command and argument.
    #[serde(default)]
    pub vars: BTreeMap<String, String>,
    /// The topic whose loss stops the car (the actuator command). Modules upstream of its
    /// provider are marked "drives the car".
    #[serde(default)]
    pub motion_topic: Option<String>,
    /// Buttons that publish one fixed message (e.g. "engage autodrive" in the simulator).
    #[serde(default)]
    pub actions: Vec<Action>,
    /// Buttons that open another tool, e.g. the UR Pitwall viewer through its `ur-pitwall://` link.
    #[serde(default)]
    pub links: Vec<Link>,

    // ---- ur-pit v2 (DESIGN_V2 §4). All optional: v1 manifests parse unchanged. ----
    /// Mutually exclusive algorithm variants under one id (e.g. localization: slam | pf). The
    /// active variant appears in `modules` as a module whose id is the slot id.
    #[serde(default)]
    pub slots: Vec<Slot>,
    /// `manifest` (default): measure only the topics the manifest declares. `all`: every topic.
    #[serde(default)]
    pub watch_mode: WatchMode,
    #[serde(default)]
    pub events_topic: Option<String>,
    #[serde(default)]
    pub maps_dir: Option<String>,
    #[serde(default)]
    pub recordings_dir: Option<String>,
    /// Parameter presets (ROS parameter files, `ros2 param load` format); default `<state_dir>/presets`,
    /// which does not survive a new container.
    #[serde(default)]
    pub presets_dir: Option<String>,
    /// File that keeps the choices made on the board (variables, slot variants) across restarts and reboots,
    /// e.g. the map to localize on. Without it the file's defaults come back at every start.
    #[serde(default)]
    pub state_file: Option<String>,
    /// Battery voltage and free disk in the header (crate::vitals).
    #[serde(default)]
    pub vitals: Option<crate::vitals::VitalsConfig>,
    /// Commands for the map workflow (save the SLAM map, make a raceline), run from TUNE & MAPS.
    #[serde(default)]
    pub map_tools: Vec<crate::tools::MapTool>,
    /// ROS 2 parameters exposed for live tuning.
    #[serde(default)]
    pub tunable_params: Vec<TunableParam>,
    /// Telemetry bridge mapping and initial channels, passed through to `ur-pit-bridge`.
    #[serde(default)]
    pub bridge: Option<serde_json::Value>,
    /// The manifest as written (before variables and slots), to rebuild it on a change.
    #[serde(skip)]
    pub source: String,
    /// Variable overrides applied on top of `vars` from the file (command line, POST /api/vars).
    #[serde(skip)]
    pub var_overrides: BTreeMap<String, String>,
    /// Demo mode: every managed module runs this command instead of its launch line, also after
    /// a rebuild (slot swap, vars), so a demo can never start the real stack.
    #[serde(skip)]
    pub placeholder: Option<Vec<String>>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WatchMode {
    #[default]
    Manifest,
    All,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Slot {
    pub id: String,
    pub name: String,
    pub layer: String,
    /// Id of the variant in use.
    pub active: String,
    pub variants: Vec<Variant>,
    #[serde(default)]
    pub autostart: bool,
    #[serde(default)]
    pub description: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Variant {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub description: String,
    #[serde(default)]
    pub launch: Vec<String>,
    #[serde(default)]
    pub nodes: Vec<String>,
    #[serde(default)]
    pub provides: Vec<TopicSpec>,
    #[serde(default)]
    pub requires: Vec<String>,
    #[serde(default = "default_grace")]
    pub grace_s: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TunableParam {
    pub id: String,
    /// ROS node, e.g. `/controller_node`.
    pub node: String,
    /// Parameter name on that node.
    pub param: String,
    #[serde(default)]
    pub label: String,
    /// `float` | `int` | `bool`
    #[serde(rename = "type", default = "float_ty")]
    pub ty: String,
    #[serde(default)]
    pub min: Option<f64>,
    #[serde(default)]
    pub max: Option<f64>,
    #[serde(default)]
    pub step: Option<f64>,
    /// May be changed while the car moves (otherwise only when stopped).
    #[serde(default)]
    pub allow_while_moving: bool,
}

fn float_ty() -> String {
    "float".into()
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Link {
    pub name: String,
    /// `${host}` becomes the host the page was opened from.
    pub url: String,
    /// Module the tool needs (started first, with its inputs, if it is not running).
    #[serde(default)]
    pub module: Option<String>,
    /// Command to run by hand where the link is not registered.
    #[serde(default)]
    pub command: Option<String>,
    /// How to register the link once on a laptop.
    #[serde(default)]
    pub setup: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Action {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub description: String,
    pub publish: PublishSpec,
    /// `observe` | `operate` | `actuate` (default: actuate, the strictest).
    #[serde(default = "actuate")]
    pub tier: String,
    /// Refused while the car moves (motion topic speed above 0.05 m/s).
    #[serde(default)]
    pub require_stopped: bool,
    /// > 0: the action needs a held button (heartbeat at least every `deadman_ms`).
    #[serde(default)]
    pub deadman_ms: u32,
    /// No confirmation dialog in the UI (e-stop).
    #[serde(default)]
    pub bypass_confirm: bool,
}

fn actuate() -> String {
    "actuate".into()
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PublishSpec {
    pub topic: String,
    #[serde(rename = "type")]
    pub ty: String,
    /// The message as a YAML/JSON object (r2r untyped publisher format).
    pub msg: serde_json::Value,
    /// How many times to publish it, at `hz`.
    #[serde(default = "one")]
    pub times: u32,
    #[serde(default = "ten")]
    pub hz: f64,
    /// Sent after the last message, `stop_times` times at `hz` (e.g. a zero drive command, so a
    /// motor test always ends stopped).
    #[serde(default)]
    pub stop_msg: Option<serde_json::Value>,
    #[serde(default = "ten_u")]
    pub stop_times: u32,
}

fn ten_u() -> u32 {
    10
}

fn one() -> u32 {
    1
}
fn ten() -> f64 {
    10.0
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Layer {
    pub id: String,
    pub name: String,
    /// Not a column: its modules (tools such as a telemetry bridge) are shown apart.
    #[serde(default)]
    pub aside: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Module {
    pub id: String,
    pub name: String,
    pub layer: String,
    #[serde(default)]
    pub description: String,
    /// Command line (argv) that starts the module. Empty = external: the board only watches its
    /// topics and cannot start or stop it (e.g. an Isaac simulator or a sensor driver on the car).
    #[serde(default)]
    pub launch: Vec<String>,
    /// Node names inside the module, for the detail panel.
    #[serde(default)]
    pub nodes: Vec<String>,
    #[serde(default)]
    pub provides: Vec<TopicSpec>,
    #[serde(default)]
    pub requires: Vec<String>,
    /// Start this module when the board starts (managed modules only).
    #[serde(default)]
    pub autostart: bool,
    /// Seconds after start during which missing topics count as "starting", not "stalled".
    #[serde(default = "default_grace")]
    pub grace_s: f64,
}

fn default_grace() -> f64 {
    8.0
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TopicSpec {
    pub topic: String,
    /// Full ROS type, e.g. `sensor_msgs/msg/LaserScan`. The ROS side subscribes with it.
    #[serde(rename = "type")]
    pub ty: String,
    /// Rate the topic should reach [Hz]. 0 = event topic (any message counts, no rate check).
    #[serde(default)]
    pub hz: f64,
    /// Published once and kept (transient local), like a map or a raceline.
    #[serde(default)]
    pub latched: bool,
    /// Measure this topic even if it is heavy (images, point clouds) or an event topic.
    #[serde(default)]
    pub measure: bool,
}

/// Message types the board never subscribes to unless `measure: true` (DESIGN_V2 §1.2).
pub const HEAVY_TYPES: &[&str] = &["sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage", "sensor_msgs/msg/PointCloud2"];

impl Manifest {
    pub fn from_yaml(text: &str) -> Result<Self, String> {
        Self::build(text, &BTreeMap::new(), &BTreeMap::new())
    }

    /// Parses `text`, applies variable overrides and slot choices (`slot id -> variant id`),
    /// turns each slot's active variant into a module, expands `${vars}` and validates.
    pub fn build(text: &str, vars: &BTreeMap<String, String>, active: &BTreeMap<String, String>) -> Result<Self, String> {
        let mut m: Manifest = serde_yaml::from_str(text).map_err(|e| e.to_string())?;
        m.source = text.to_string();
        m.var_overrides = vars.clone();
        for (k, v) in vars {
            m.vars.insert(k.clone(), v.clone());
        }
        for s in &mut m.slots {
            if let Some(a) = active.get(&s.id) {
                if !s.variants.iter().any(|v| &v.id == a) {
                    return Err(format!("slot {:?} has no variant {:?}", s.id, a));
                }
                s.active = a.clone();
            }
            let v = s.variants.iter().find(|v| v.id == s.active).ok_or_else(|| format!("slot {:?}: active variant {:?} not listed", s.id, s.active))?;
            if m.modules.iter().any(|x| x.id == s.id) {
                return Err(format!("slot id {:?} is also a module id", s.id));
            }
            m.modules.push(Module {
                id: s.id.clone(),
                name: format!("{} · {}", s.name, v.name),
                layer: s.layer.clone(),
                description: if v.description.is_empty() { s.description.clone() } else { v.description.clone() },
                launch: v.launch.clone(),
                nodes: v.nodes.clone(),
                provides: v.provides.clone(),
                requires: v.requires.clone(),
                autostart: s.autostart,
                grace_s: v.grace_s,
            });
        }
        m.expand_vars()?;
        m.validate()?;
        Ok(m)
    }

    /// The same manifest with other variables or slot choices (current choices kept otherwise).
    /// Makes every managed module run `argv` instead (demo), now and after every rebuild.
    pub fn set_placeholder(&mut self, argv: Vec<String>) {
        for m in &mut self.modules {
            if !m.launch.is_empty() {
                m.launch = argv.clone();
            }
        }
        self.placeholder = Some(argv);
    }

    pub fn rebuild(&self, vars: Option<&BTreeMap<String, String>>, slot: Option<(&str, &str)>) -> Result<Self, String> {
        let mut overrides = self.var_overrides.clone();
        if let Some(v) = vars {
            overrides.extend(v.iter().map(|(k, x)| (k.clone(), x.clone())));
        }
        let mut active: BTreeMap<String, String> = self.slots.iter().map(|s| (s.id.clone(), s.active.clone())).collect();
        if let Some((s, v)) = slot {
            if !self.slots.iter().any(|x| x.id == s) {
                return Err(format!("unknown slot {s}"));
            }
            active.insert(s.into(), v.into());
        }
        let mut m = Self::build(&self.source, &overrides, &active)?;
        if let Some(p) = &self.placeholder {
            m.set_placeholder(p.clone());
        }
        Ok(m)
    }

    /// Topics the board should measure under the watch mode (DESIGN_V2 §1.2): declared provides,
    /// minus heavy types (images, point clouds) unless `measure: true`. Event topics stay: they
    /// are light and carry state text (e.g. the drive gate's).
    pub fn watched(&self) -> Vec<&TopicSpec> {
        self.modules
            .iter()
            .flat_map(|m| m.provides.iter())
            .filter(|p| p.measure || !HEAVY_TYPES.contains(&p.ty.as_str()))
            .collect()
    }

    /// `vars` plus `slot.<id>` = the slot's active variant id, for `${...}` in launch commands and
    /// map tools. Slot entries are read-only: they are not in `vars`, so not offered for editing.
    pub fn expansion(&self) -> BTreeMap<String, String> {
        let mut out = self.vars.clone();
        for s in &self.slots {
            out.insert(format!("slot.{}", s.id), s.active.clone());
        }
        out
    }

    fn expand_vars(&mut self) -> Result<(), String> {
        let vars = self.expansion();
        for m in &mut self.modules {
            for a in &mut m.launch {
                for (k, v) in &vars {
                    *a = a.replace(&format!("${{{k}}}"), v);
                }
                if let Some(i) = a.find("${slot.") {
                    let name = a[i + 2..].split('}').next().unwrap_or_default();
                    return Err(format!("module {:?}: unknown slot in ${{{name}}}", m.id));
                }
            }
        }
        for t in &self.map_tools {
            for a in &t.command {
                let mut rest = a.as_str();
                while let Some(i) = rest.find("${slot.") {
                    let name = rest[i + 2..].split('}').next().unwrap_or_default();
                    if !vars.contains_key(name) {
                        return Err(format!("map tool {:?}: unknown slot in ${{{name}}}", t.id));
                    }
                    rest = &rest[i + 2..];
                }
            }
        }
        Ok(())
    }

    /// Overrides `vars` from `key=value` strings and expands again (used by the command line).
    pub fn with_vars(text: &str, overrides: &[(String, String)]) -> Result<Self, String> {
        Self::build(text, &overrides.iter().cloned().collect(), &BTreeMap::new())
    }

    pub fn validate(&self) -> Result<(), String> {
        let layers: Vec<&str> = self.layers.iter().map(|l| l.id.as_str()).collect();
        let mut ids = std::collections::BTreeSet::new();
        let mut providers: BTreeMap<&str, &str> = BTreeMap::new();
        for m in &self.modules {
            if !ids.insert(m.id.as_str()) {
                return Err(format!("module id {:?} is used twice", m.id));
            }
            if !layers.contains(&m.layer.as_str()) {
                return Err(format!("module {:?}: unknown layer {:?}", m.id, m.layer));
            }
            for p in &m.provides {
                if let Some(other) = providers.insert(p.topic.as_str(), m.id.as_str()) {
                    return Err(format!(
                        "topic {} is provided by both {:?} and {:?} (rule: one provider per topic)",
                        p.topic, other, m.id
                    ));
                }
            }
        }
        Ok(())
    }

    pub fn module(&self, id: &str) -> Option<&Module> {
        self.modules.iter().find(|m| m.id == id)
    }

    /// Topic -> providing module.
    pub fn providers(&self) -> BTreeMap<String, String> {
        let mut out = BTreeMap::new();
        for m in &self.modules {
            for p in &m.provides {
                out.insert(p.topic.clone(), m.id.clone());
            }
        }
        out
    }

    /// Dependency edges (provider, consumer, topic). Requirements with no provider are left out
    /// (they show as "no provider" on the consumer).
    pub fn edges(&self) -> Vec<(String, String, String)> {
        let prov = self.providers();
        let mut out = Vec::new();
        for m in &self.modules {
            for t in &m.requires {
                if let Some(p) = prov.get(t) {
                    if p != &m.id {
                        out.push((p.clone(), m.id.clone(), t.clone()));
                    }
                }
            }
        }
        out
    }

    /// Modules that stop working if `stopped` stop, transitively: a module is lost when one of
    /// its required topics comes only from a lost module. Returns (module, topics it loses).
    pub fn impact_of_stopping(&self, stopped: &[&str]) -> Vec<(String, Vec<String>)> {
        let prov = self.providers();
        let mut lost: std::collections::BTreeSet<String> = stopped.iter().map(|s| s.to_string()).collect();
        let mut out: Vec<(String, Vec<String>)> = Vec::new();
        loop {
            let mut grew = false;
            for m in &self.modules {
                if lost.contains(&m.id) {
                    continue;
                }
                let missing: Vec<String> = m
                    .requires
                    .iter()
                    .filter(|t| prov.get(*t).map_or(false, |p| lost.contains(p)))
                    .cloned()
                    .collect();
                if !missing.is_empty() {
                    lost.insert(m.id.clone());
                    out.push((m.id.clone(), missing));
                    grew = true;
                }
            }
            if !grew {
                return out;
            }
        }
    }

    /// Module that provides the motion topic (the last link before the actuator).
    pub fn motion_module(&self) -> Option<String> {
        let t = self.motion_topic.as_ref()?;
        self.providers().get(t).cloned()
    }

    /// Modules upstream of `id` (it depends on them, transitively), nearest first.
    pub fn upstream(&self, id: &str) -> Vec<String> {
        let edges = self.edges();
        let mut seen: Vec<String> = Vec::new();
        let mut frontier = vec![id.to_string()];
        while let Some(cur) = frontier.pop() {
            for (p, c, _) in &edges {
                if c == &cur && p != id && !seen.contains(p) {
                    seen.push(p.clone());
                    frontier.push(p.clone());
                }
            }
        }
        seen
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    const M: &str = r#"
board: test
motion_topic: /cmd
layers: [{id: a, name: A}, {id: b, name: B}]
vars: {map: f}
modules:
  - {id: sim, name: Sim, layer: a, launch: [run, "map:=${map}"],
     provides: [{topic: /scan, type: sensor_msgs/msg/LaserScan, hz: 40}]}
  - {id: loc, name: Loc, layer: a, requires: [/scan],
     provides: [{topic: /odom, type: nav_msgs/msg/Odometry, hz: 40}]}
  - {id: plan, name: Plan, layer: b, requires: [/odom, /scan],
     provides: [{topic: /plan, type: std_msgs/msg/String}]}
  - {id: ctl, name: Ctl, layer: b, requires: [/plan],
     provides: [{topic: /cmd, type: std_msgs/msg/String, hz: 50}]}
  - {id: viz, name: Viz, layer: b, requires: [/nothing]}
"#;

    #[test]
    fn vars_edges_and_impact() {
        let m = Manifest::from_yaml(M).unwrap();
        assert_eq!(m.modules[0].launch, vec!["run", "map:=f"]);
        assert_eq!(m.edges().len(), 4);
        let imp = m.impact_of_stopping(&["loc"]);
        let ids: Vec<&str> = imp.iter().map(|(i, _)| i.as_str()).collect();
        assert_eq!(ids, vec!["plan", "ctl"]);
        assert_eq!(imp[0].1, vec!["/odom".to_string()]);
        assert_eq!(m.motion_module().as_deref(), Some("ctl"));
        let up = m.upstream("ctl");
        assert!(up.contains(&"plan".to_string()) && up.contains(&"loc".to_string()) && up.contains(&"sim".to_string()));
        assert!(m.impact_of_stopping(&["viz"]).is_empty());
    }

    pub(crate) const V2: &str = r#"
board: v2 test
mode: sim
motion_topic: /drive
vars: {map: f}
layers:
  - {id: low_level, name: Low-level}
  - {id: state, name: State}
  - {id: control, name: Control}
slots:
  - id: localization
    name: Localization
    layer: state
    active: slam
    variants:
      - id: slam
        name: SLAM
        launch: [sh, -c, "echo slam ${map}; sleep 60"]
        requires: [/scan]
        provides: [{topic: /pose, type: nav_msgs/msg/Odometry, hz: 40}]
      - id: pf
        name: Particle filter
        launch: [sh, -c, "echo pf ${map}; sleep 60"]
        requires: [/scan, /map]
        provides: [{topic: /pose, type: nav_msgs/msg/Odometry, hz: 40}]
modules:
  - id: lidar
    name: Lidar
    layer: low_level
    launch: [sh, -c, "sleep 60"]
    provides:
      - {topic: /scan, type: sensor_msgs/msg/LaserScan, hz: 40}
      - {topic: /cloud, type: sensor_msgs/msg/PointCloud2, hz: 10}
  - id: gate
    name: Gate
    layer: control
    launch: [sh, -c, "sleep 60"]
    requires: [/pose]
    provides: [{topic: /drive, type: ackermann_msgs/msg/AckermannDriveStamped, hz: 50}]
tunable_params:
  - {id: speed_scale, node: /ctrl, param: speed_scale, min: 0.2, max: 1.5}
"#;

    #[test]
    fn slots_become_modules_and_rebuild() {
        let m = Manifest::from_yaml(V2).unwrap();
        let loc = m.module("localization").unwrap();
        assert_eq!(loc.name, "Localization · SLAM");
        assert_eq!(loc.launch[2], "echo slam f; sleep 60");
        // The same topic in two variants is fine: only the active one provides it.
        assert_eq!(m.providers().get("/pose").map(String::as_str), Some("localization"));
        assert!(m.edges().iter().any(|(p, c, _)| p == "localization" && c == "gate"));
        let pf = m.rebuild(None, Some(("localization", "pf"))).unwrap();
        assert_eq!(pf.module("localization").unwrap().requires, vec!["/scan", "/map"]);
        let v = pf.rebuild(Some(&[("map".to_string(), "hall".to_string())].into_iter().collect()), None).unwrap();
        assert_eq!(v.module("localization").unwrap().launch[2], "echo pf hall; sleep 60", "slot choice kept, var applied");
        assert!(m.rebuild(None, Some(("localization", "nope"))).is_err());
        assert_eq!(m.watch_mode, WatchMode::Manifest);
        let watched: Vec<&str> = m.watched().iter().map(|t| t.topic.as_str()).collect();
        assert!(watched.contains(&"/scan") && !watched.contains(&"/cloud"), "point clouds are not watched by default");
        assert_eq!(m.tunable_params[0].ty, "float");
    }

    /// V2 with the gate's launch using the localization slot's active variant.
    pub(crate) fn v2_slot_var() -> String {
        let gate = "name: Gate\n    layer: control\n    launch: [sh, -c, \"sleep 60\"]";
        assert!(V2.contains(gate));
        V2.replace(gate, "name: Gate\n    layer: control\n    launch: [sh, -c, \"echo ${slot.localization}; sleep 60\"]")
    }

    #[test]
    fn slot_choice_is_a_launch_variable() {
        let m = Manifest::from_yaml(&v2_slot_var()).unwrap();
        assert_eq!(m.module("gate").unwrap().launch[2], "echo slam; sleep 60");
        assert!(!m.vars.contains_key("slot.localization"), "not an editable variable");
        assert_eq!(m.expansion().get("slot.localization").map(String::as_str), Some("slam"));
        let pf = m.rebuild(None, Some(("localization", "pf"))).unwrap();
        assert_eq!(pf.module("gate").unwrap().launch[2], "echo pf; sleep 60");
        // A typo is an error, not a literal "${slot.x}" handed to the launch.
        let bad = v2_slot_var().replace("${slot.localization}", "${slot.lidar}");
        assert!(Manifest::from_yaml(&bad).unwrap_err().contains("slot.lidar"));
        let tool = format!(
            "{}map_tools:\n  - {{id: t, name: T, command: [echo, \"${{slot.nope}}\"]}}\n",
            V2
        );
        assert!(Manifest::from_yaml(&tool).unwrap_err().contains("slot.nope"));
    }

    #[test]
    fn one_provider_per_topic() {
        let bad = M.replace("provides: [{topic: /odom", "provides: [{topic: /scan");
        assert!(Manifest::from_yaml(&bad).unwrap_err().contains("provided by both"));
    }
}
