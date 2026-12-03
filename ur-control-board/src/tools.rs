//! Map tools: commands from the manifest (`map_tools:`) run on the car with checked inputs, e.g. "save the
//! SLAM map as NAME" and "clean the map and make its raceline". Inputs are validated by kind before they are
//! put into the command (names: letters, digits, - _; maps: an existing folder; numbers: in range), so a tool
//! line may be a shell command.

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::io::Read;
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MapTool {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub description: String,
    /// argv; `${input}`, `${maps_dir}`, the manifest vars and `${slot.<id>}` (active variant) are substituted.
    pub command: Vec<String>,
    #[serde(default)]
    pub inputs: Vec<ToolInput>,
    #[serde(default = "timeout")]
    pub timeout_s: f64,
    /// Refuse while the car moves.
    #[serde(default)]
    pub require_stopped: bool,
}

fn timeout() -> f64 {
    120.0
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToolInput {
    pub id: String,
    #[serde(default)]
    pub label: String,
    /// `name` (a new map name), `map` (an existing map folder), `float`.
    pub kind: String,
    #[serde(default)]
    pub default: Option<Value>,
    #[serde(default)]
    pub min: Option<f64>,
    #[serde(default)]
    pub max: Option<f64>,
}

pub fn valid_name(s: &str) -> bool {
    !s.is_empty() && s.len() <= 40 && s.chars().all(|c| c.is_ascii_alphanumeric() || "-_".contains(c))
}

/// Checked input values as strings, or the first problem.
pub fn check_inputs(t: &MapTool, given: &Value, maps_dir: Option<&str>) -> Result<BTreeMap<String, String>, String> {
    let mut out = BTreeMap::new();
    for i in &t.inputs {
        let v = given.get(&i.id).filter(|v| !v.is_null()).or(i.default.as_ref());
        let label = if i.label.is_empty() { &i.id } else { &i.label };
        let s = match i.kind.as_str() {
            "name" | "map" => {
                let s = v.and_then(Value::as_str).unwrap_or("").trim().to_string();
                if !valid_name(&s) {
                    return Err(format!("{label}: letters, digits, - _ (up to 40)"));
                }
                if i.kind == "map" {
                    let d = maps_dir.ok_or("this board has no maps_dir")?;
                    if !std::path::Path::new(d).join(&s).is_dir() {
                        return Err(format!("{label}: no map {s} in {d}"));
                    }
                }
                s
            }
            "float" => {
                let x = v.and_then(|v| v.as_f64().or_else(|| v.as_str().and_then(|s| s.trim().parse().ok())))
                    .ok_or_else(|| format!("{label}: a number"))?;
                if !x.is_finite() || i.min.is_some_and(|m| x < m) || i.max.is_some_and(|m| x > m) {
                    return Err(format!("{label}: {} to {}", i.min.unwrap_or(f64::NEG_INFINITY), i.max.unwrap_or(f64::INFINITY)));
                }
                format!("{x}")
            }
            k => return Err(format!("{label}: unknown input kind {k}")),
        };
        out.insert(i.id.clone(), s);
    }
    Ok(out)
}

/// Runs the tool (inputs already checked) and returns its exit status and the last 16 kB of its output.
pub fn run(t: &MapTool, values: &BTreeMap<String, String>, vars: &BTreeMap<String, String>, maps_dir: Option<&str>) -> Value {
    let sub = |a: &str| {
        let mut a = a.to_string();
        for (k, v) in values {
            a = a.replace(&format!("${{{k}}}"), v);
        }
        if let Some(d) = maps_dir {
            a = a.replace("${maps_dir}", d);
        }
        for (k, v) in vars {
            a = a.replace(&format!("${{{k}}}"), v);
        }
        a
    };
    let argv: Vec<String> = t.command.iter().map(|a| sub(a)).collect();
    let Some((prog, args)) = argv.split_first() else { return json!({"ok": false, "error": "empty command"}) };
    let t0 = Instant::now();
    let mut child = match Command::new(prog).args(args).stdin(Stdio::null()).stdout(Stdio::piped()).stderr(Stdio::piped()).spawn() {
        Ok(c) => c,
        Err(e) => return json!({"ok": false, "error": format!("{prog}: {e}")}),
    };
    // Read both pipes on threads so a chatty tool cannot block on a full pipe.
    let mut so = child.stdout.take().unwrap();
    let mut se = child.stderr.take().unwrap();
    let a = std::thread::spawn(move || { let mut s = String::new(); let _ = so.read_to_string(&mut s); s });
    let b = std::thread::spawn(move || { let mut s = String::new(); let _ = se.read_to_string(&mut s); s });
    let deadline = Duration::from_secs_f64(t.timeout_s.max(1.0));
    let status = loop {
        if let Ok(Some(s)) = child.try_wait() {
            break Some(s);
        }
        if t0.elapsed() > deadline {
            let _ = child.kill();
            let _ = child.wait();
            break None;
        }
        std::thread::sleep(Duration::from_millis(100));
    };
    let mut text = a.join().unwrap_or_default();
    text.push_str(&b.join().unwrap_or_default());
    if text.len() > 16384 {
        let cut = text.len() - 16384;
        let cut = (cut..text.len()).find(|&i| text.is_char_boundary(i)).unwrap_or(cut);
        text = text[cut..].to_string();
    }
    match status {
        Some(s) => json!({"ok": s.success(), "code": s.code(), "seconds": t0.elapsed().as_secs_f64(), "output": text}),
        None => json!({"ok": false, "error": format!("timed out after {} s", t.timeout_s), "output": text}),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tool() -> MapTool {
        serde_yaml::from_str(r#"
id: t
name: T
command: [sh, -c, "echo ${name} ${safety} ${maps_dir}"]
inputs:
  - {id: name, kind: name}
  - {id: safety, kind: float, default: 0.8, min: 0.3, max: 1.5}
"#).unwrap()
    }

    #[test]
    fn inputs_are_checked_before_the_shell_sees_them() {
        let t = tool();
        assert!(check_inputs(&t, &json!({"name": "a; rm -rf /"}), None).is_err());
        assert!(check_inputs(&t, &json!({"name": "hall_1", "safety": 3.0}), None).is_err());
        let v = check_inputs(&t, &json!({"name": "hall_1"}), None).unwrap();
        assert_eq!(v["safety"], "0.8");
        let r = run(&t, &v, &BTreeMap::new(), Some("/m"));
        assert_eq!(r["ok"], true);
        assert_eq!(r["output"].as_str().unwrap().trim(), "hall_1 0.8 /m");
    }
}
