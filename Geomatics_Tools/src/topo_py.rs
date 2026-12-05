/// Runs the Python topology checker as a subprocess.
/// Serialises OCS entities to a temp JSON file, invokes topo_check.py,
/// reads the error JSON output and converts it to TopoResult.

use std::io::Write as IoWrite;
use ocs_plugin_api::host::{HostApi};
use ocs_plugin_api::host::document::EntityType;
use crate::topo::{TopoResult, TopoError, entity_layer, LAYER_PREFIX};

const SCRIPT_SRC: &str = include_str!("topo_check.py");

// ── Python executable discovery ───────────────────────────────────────────────

fn find_python() -> Option<&'static str> {
    for cmd in &["python", "python3", "py"] {
        if std::process::Command::new(cmd)
            .arg("--version")
            .stdout(std::process::Stdio::null())
            .stderr(std::process::Stdio::null())
            .status()
            .map(|s| s.success())
            .unwrap_or(false)
        {
            return Some(cmd);
        }
    }
    None
}

// ── Entity JSON serialisation ─────────────────────────────────────────────────

fn entity_to_json(e: &EntityType) -> Option<String> {
    match e {
        EntityType::Line(l) => {
            let la = json_str(&l.common.layer);
            let h  = format!("{:?}", l.common.handle);
            Some(format!(
                r#"{{"type":"line","layer":{la},"handle":{h},"start":[{},{},{}],"end":[{},{},{}]}}"#,
                l.start.x, l.start.y, l.start.z,
                l.end.x,   l.end.y,   l.end.z,
            ))
        }
        EntityType::LwPolyline(pl) => {
            let la = json_str(&pl.common.layer);
            let h  = format!("{:?}", pl.common.handle);
            let closed = pl.is_closed;
            let elev = pl.elevation;
            let n = &pl.normal;
            let verts: Vec<String> = pl.vertices.iter()
                .map(|v| format!("[{},{},{}]", v.location.x, v.location.y, v.bulge))
                .collect();
            let verts_json = verts.join(",");
            Some(format!(
                r#"{{"type":"lwpolyline","layer":{la},"handle":{h},"closed":{closed},"elevation":{elev},"normal":[{},{},{}],"vertices":[{verts_json}]}}"#,
                n.x, n.y, n.z,
            ))
        }
        EntityType::Arc(a) => {
            let la = json_str(&a.common.layer);
            let h  = format!("{:?}", a.common.handle);
            Some(format!(
                r#"{{"type":"arc","layer":{la},"handle":{h},"center":[{},{}],"radius":{},"start_angle":{},"end_angle":{}}}"#,
                a.center.x, a.center.y, a.radius, a.start_angle, a.end_angle,
            ))
        }
        EntityType::Circle(c) => {
            let la = json_str(&c.common.layer);
            let h  = format!("{:?}", c.common.handle);
            Some(format!(
                r#"{{"type":"circle","layer":{la},"handle":{h},"center":[{},{}],"radius":{}}}"#,
                c.center.x, c.center.y, c.radius,
            ))
        }
        EntityType::Point(p) => {
            let la = json_str(&p.common.layer);
            let h  = format!("{:?}", p.common.handle);
            Some(format!(
                r#"{{"type":"point","layer":{la},"handle":{h},"location":[{},{},{}]}}"#,
                p.location.x, p.location.y, p.location.z,
            ))
        }
        _ => None,
    }
}

fn json_str(s: &str) -> String {
    // Minimal JSON string escaping (layer names are unlikely to need more).
    format!("\"{}\"", s.replace('\\', "\\\\").replace('"', "\\\""))
}

// ── Collect entities and build input JSON ─────────────────────────────────────

pub fn build_input_json(
    host: &mut dyn HostApi,
    opts: &PyTopoOptions,
) -> String {
    let mut ent_jsons: Vec<String> = Vec::new();
    let mut off = 0u64;
    loop {
        let q = format!(r#"{{"limit":2000,"offset":{off}}}"#);
        let page = match host.query_entities(&q) { Ok(p) => p, Err(_) => break };
        for e in &page.entities {
            let layer = entity_layer(e);
            if layer.starts_with(LAYER_PREFIX) { continue; }
            if let Some(js) = entity_to_json(e) {
                ent_jsons.push(js);
            }
        }
        match page.next_offset { Some(n) => off = n, None => break }
    }

    let entities_arr = ent_jsons.join(",");
    let layers_arr = opts.layers.iter()
        .map(|l| json_str(l))
        .collect::<Vec<_>>()
        .join(",");
    let dup   = opts.duplicates;
    let cross = opts.crossings;
    let app   = opts.apparent;
    let zero  = opts.zero;
    let tol   = opts.apparent_tol;

    format!(
        r#"{{"entities":[{entities_arr}],"options":{{"duplicates":{dup},"crossings":{cross},"apparent":{app},"zero":{zero},"apparent_tol":{tol},"layers":[{layers_arr}]}}}}"#
    )
}

// ── Parse output JSON ─────────────────────────────────────────────────────────

fn parse_errors(json: &str) -> Vec<TopoError> {
    // Minimal JSON array parser for the flat structure we write.
    // Each element looks like: {"type":"crossing","x":1.2,"y":3.4,"layer":"L","detail":"..."}
    let mut errors = Vec::new();
    // Strip outer brackets
    let inner = json.trim().trim_start_matches('[').trim_end_matches(']');
    if inner.trim().is_empty() { return errors; }

    // Split on object boundaries — naive but sufficient for our controlled format.
    let mut depth = 0i32;
    let mut start = 0usize;
    for (i, ch) in inner.char_indices() {
        match ch {
            '{' => { if depth == 0 { start = i; } depth += 1; }
            '}' => {
                depth -= 1;
                if depth == 0 {
                    let obj = &inner[start..=i];
                    if let Some(e) = parse_error_obj(obj) {
                        errors.push(e);
                    }
                }
            }
            _ => {}
        }
    }
    errors
}

fn parse_error_obj(s: &str) -> Option<TopoError> {
    let action = extract_str(s, "type")?;
    let x      = extract_num(s, "x")?;
    let y      = extract_num(s, "y")?;
    let layer  = extract_str(s, "layer").unwrap_or_default();
    let detail = extract_str(s, "detail").unwrap_or_default();
    Some(TopoError { action: leak_str(action), x, y, layer, detail })
}

fn leak_str(s: String) -> &'static str {
    // Convert action string to static str via the known set.
    match s.as_str() {
        "duplicate" => "duplicate",
        "crossing"  => "crossing",
        "apparent"  => "apparent",
        "zero"      => "zero",
        _           => "zero",
    }
}

fn extract_str(s: &str, key: &str) -> Option<String> {
    let needle = format!("\"{}\":", key);
    let pos = s.find(&needle)? + needle.len();
    let rest = s[pos..].trim_start();
    if !rest.starts_with('"') { return None; }
    let rest = &rest[1..];
    let end = rest.find('"')?;
    Some(rest[..end].to_string())
}

fn extract_num(s: &str, key: &str) -> Option<f64> {
    let needle = format!("\"{}\":", key);
    let pos = s.find(&needle)? + needle.len();
    let rest = s[pos..].trim_start();
    let end = rest.find(|c: char| c == ',' || c == '}').unwrap_or(rest.len());
    rest[..end].trim().parse().ok()
}

// ── Public entry point ────────────────────────────────────────────────────────

pub struct PyTopoOptions {
    pub duplicates:   bool,
    pub crossings:    bool,
    pub apparent:     bool,
    pub zero:         bool,
    pub apparent_tol: f64,
    pub layers:       Vec<String>,
}

pub fn run(host: &mut dyn HostApi, opts: &PyTopoOptions) -> Result<TopoResult, String> {
    let python = find_python().ok_or("Python not found — install Python 3 to use TOPO_CHECK")?;

    let tmp = std::env::temp_dir();
    let script_path = tmp.join("geomatics_topo_check.py");
    let input_path  = tmp.join("geomatics_topo_in.json");
    let output_path = tmp.join("geomatics_topo_out.json");

    // Write script
    std::fs::write(&script_path, SCRIPT_SRC)
        .map_err(|e| format!("cannot write topo_check.py: {e}"))?;

    // Build and write input JSON
    let input_json = build_input_json(host, opts);
    {
        let mut f = std::fs::File::create(&input_path)
            .map_err(|e| format!("cannot write input JSON: {e}"))?;
        f.write_all(input_json.as_bytes())
            .map_err(|e| format!("cannot write input JSON: {e}"))?;
    }

    // Run Python
    let out = std::process::Command::new(python)
        .arg(&script_path)
        .arg(&input_path)
        .arg(&output_path)
        .output()
        .map_err(|e| format!("failed to launch {python}: {e}"))?;

    if !out.status.success() {
        let stderr = String::from_utf8_lossy(&out.stderr);
        return Err(format!("topo_check.py failed: {stderr}"));
    }

    // Read output JSON
    let json = std::fs::read_to_string(&output_path)
        .map_err(|e| format!("cannot read output JSON: {e}"))?;

    let errors = parse_errors(&json);
    let n_objects = errors.len(); // approx — script doesn't report total; we'll log separately

    Ok(TopoResult { errors, n_objects, span: 1.0 })
}
