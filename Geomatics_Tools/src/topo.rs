/// Topology error detection — port of dxf_topology_markers.py
///
/// Finds duplicates, crossings/overlaps, apparent intersections, and
/// zero-length objects in the active OCS document, then places INSERT
/// marker blocks on TOPO_ERR_* layers without touching the source geometry.

use std::collections::HashMap;
use ocs_plugin_api::host::{HostApi, TableOperation};
use ocs_plugin_api::host::document::{
    EntityType,
    entities::{Insert, LwPolyline, LwVertex},
    types::{Color, Vector3},
};

// ── Constants ─────────────────────────────────────────────────────────────────

const GEOM_NOISE: f64 = 1e-9;
pub const LAYER_PREFIX: &str = "TOPO_ERR";

// ACI colours: 1=red, 2=yellow, 4=cyan, 6=magenta, 7=white
const COLOR_DUPLICATE: i16 = 2;   // yellow
const COLOR_CROSSING:  i16 = 1;   // red
const COLOR_APPARENT:  i16 = 4;   // cyan
const COLOR_ZERO:      i16 = 6;   // magenta

pub const LAYER_DUPLICATE: &str = "TOPO_ERR_DUPLICATE";
pub const LAYER_CROSSING:  &str = "TOPO_ERR_CROSSING";
pub const LAYER_APPARENT:  &str = "TOPO_ERR_APPARENT";
pub const LAYER_ZERO:      &str = "TOPO_ERR_ZERO_LENGTH";

pub const BLOCK_DIAMOND: &str = "TOPO_MK_DIAMOND";
pub const BLOCK_CROSS:   &str = "TOPO_MK_CROSS";
pub const BLOCK_CIRCLE:  &str = "TOPO_MK_CIRCLE";
pub const BLOCK_SQUARE:  &str = "TOPO_MK_SQUARE";

// ── OCS → WCS (arbitrary-axis algorithm) ─────────────────────────────────────

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
}

fn normalize3(v: [f64; 3]) -> [f64; 3] {
    let n = (v[0]*v[0]+v[1]*v[1]+v[2]*v[2]).sqrt();
    if n > 1e-15 { [v[0]/n, v[1]/n, v[2]/n] } else { v }
}

fn ocs_axes(normal: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let ref_ax = if normal[0].abs() < 1.0/64.0 && normal[1].abs() < 1.0/64.0 {
        [0.0_f64, 1.0, 0.0]
    } else {
        [0.0_f64, 0.0, 1.0]
    };
    let ax = normalize3(cross3(ref_ax, normal));
    let ay = cross3(normal, ax);
    (ax, ay)
}

fn ocs_to_wcs_xy(ox: f64, oy: f64, elev: f64, ax: [f64;3], ay: [f64;3], n: [f64;3]) -> [f64; 2] {
    [ox*ax[0]+oy*ay[0]+elev*n[0], ox*ax[1]+oy*ay[1]+elev*n[1]]
}

// ── Geometry helpers ──────────────────────────────────────────────────────────

fn dist(a: [f64; 2], b: [f64; 2]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt()
}

fn unit(dx: f64, dy: f64) -> Option<[f64; 2]> {
    let n = dx.hypot(dy);
    if n <= GEOM_NOISE { None } else { Some([dx / n, dy / n]) }
}

fn norm_deg(a: f64) -> f64 {
    let a = a % 360.0;
    if a < 0.0 { a + 360.0 } else { a }
}

fn angle_close(a: f64, b: f64, tol: f64) -> bool {
    let d = ((a - b) % 360.0).abs();
    d.min(360.0 - d) <= tol
}

fn point_key(x: f64, y: f64, q: f64) -> (i64, i64) {
    ((x / q).round() as i64, (y / q).round() as i64)
}

// ── Object representation ─────────────────────────────────────────────────────

#[derive(Clone, Debug)]
pub enum ObjKind {
    Poly { chain: Vec<[f64; 3]>, closed: bool }, // (x, y, bulge)
    Arc  { center: [f64; 2], radius: f64, start_deg: f64, end_deg: f64 },
    Circle { center: [f64; 2], radius: f64 },
    Point { xy: [f64; 2] },
}

#[derive(Clone, Debug)]
pub struct TopoObj {
    pub handle: String,
    pub layer:  String,
    pub kind:   ObjKind,
    pub marker: [f64; 2],
}

impl TopoObj {
    fn midpoint(chain: &[[f64; 3]]) -> [f64; 2] {
        let n = chain.len() as f64;
        [chain.iter().map(|p| p[0]).sum::<f64>() / n,
         chain.iter().map(|p| p[1]).sum::<f64>() / n]
    }

    fn arc_mid(center: [f64; 2], r: f64, start: f64, end: f64) -> [f64; 2] {
        let s = start.to_radians();
        let e = end.to_radians();
        let sweep = {
            let sw = (e - s) % (2.0 * std::f64::consts::PI);
            if sw <= GEOM_NOISE { 2.0 * std::f64::consts::PI } else { sw }
        };
        let mid = s + sweep / 2.0;
        [center[0] + r * mid.cos(), center[1] + r * mid.sin()]
    }
}

// ── Collect objects from OCS document ─────────────────────────────────────────

pub fn collect_objects(host: &mut dyn HostApi, layer_filter: &[&str]) -> Vec<TopoObj> {
    let mut objs: Vec<TopoObj> = Vec::new();
    let mut off = 0u64;
    loop {
        let q = format!(r#"{{"limit":2000,"offset":{off}}}"#);
        let page = match host.query_entities(&q) { Ok(p) => p, Err(_) => break };
        for e in &page.entities {
            let layer = entity_layer(e);
            if layer.starts_with(LAYER_PREFIX) { continue; }
            if !layer_filter.is_empty() {
                let name = layer.to_uppercase();
                if !layer_filter.iter().any(|f| name == f.to_uppercase()) { continue; }
            }
            if let Some(obj) = entity_to_topo(e) {
                objs.push(obj);
            }
        }
        match page.next_offset { Some(n) => off = n, None => break }
    }
    objs
}

fn entity_handle(e: &EntityType) -> Option<ocs_plugin_api::host::Handle> {
    Some(match e {
        EntityType::Insert(x)     => x.common.handle,
        EntityType::Line(x)       => x.common.handle,
        EntityType::LwPolyline(x) => x.common.handle,
        EntityType::Circle(x)     => x.common.handle,
        EntityType::Arc(x)        => x.common.handle,
        EntityType::Point(x)      => x.common.handle,
        _ => return None,
    })
}

pub fn entity_layer(e: &EntityType) -> String {
    match e {
        EntityType::Line(x)       => x.common.layer.clone(),
        EntityType::LwPolyline(x) => x.common.layer.clone(),
        EntityType::Polyline(x)   => x.common.layer.clone(),
        EntityType::Polyline3D(x) => x.common.layer.clone(),
        EntityType::Arc(x)        => x.common.layer.clone(),
        EntityType::Circle(x)     => x.common.layer.clone(),
        EntityType::Point(x)      => x.common.layer.clone(),
        _                         => String::new(),
    }
}

fn entity_to_topo(e: &EntityType) -> Option<TopoObj> {
    match e {
        EntityType::Line(l) => {
            let s = [l.start.x, l.start.y];
            let en = [l.end.x, l.end.y];
            if !s[0].is_finite() || !en[0].is_finite() { return None; }
            let chain = vec![[s[0], s[1], 0.0], [en[0], en[1], 0.0]];
            let marker = [(s[0]+en[0])/2.0, (s[1]+en[1])/2.0];
            Some(TopoObj {
                handle: format!("{:?}", l.common.handle),
                layer: l.common.layer.clone(),
                kind: ObjKind::Poly { chain, closed: false },
                marker,
            })
        }
        EntityType::LwPolyline(pl) => {
            if pl.vertices.len() < 2 { return None; }
            // Transform OCS vertices to WCS using the polyline's normal and elevation.
            let n = [pl.normal.x, pl.normal.y, pl.normal.z];
            let elev = pl.elevation;
            let (ax, ay) = ocs_axes(n);
            let chain: Vec<[f64; 3]> = pl.vertices.iter()
                .map(|v| {
                    let wxy = ocs_to_wcs_xy(v.location.x, v.location.y, elev, ax, ay, n);
                    [wxy[0], wxy[1], v.bulge]
                })
                .collect();
            let marker = TopoObj::midpoint(&chain);
            Some(TopoObj {
                handle: format!("{:?}", pl.common.handle),
                layer: pl.common.layer.clone(),
                kind: ObjKind::Poly { chain, closed: pl.is_closed },
                marker,
            })
        }
        EntityType::Polyline(pl) => {
            if pl.vertices.len() < 2 { return None; }
            let chain: Vec<[f64; 3]> = pl.vertices.iter()
                .map(|v| [v.location.x, v.location.y, 0.0])
                .collect();
            let marker = TopoObj::midpoint(&chain);
            Some(TopoObj {
                handle: format!("{:?}", pl.common.handle),
                layer: pl.common.layer.clone(),
                kind: ObjKind::Poly { chain, closed: pl.is_closed() },
                marker,
            })
        }
        EntityType::Arc(a) => {
            let center = [a.center.x, a.center.y];
            let r = a.radius;
            if !center[0].is_finite() || !r.is_finite() || r <= 0.0 { return None; }
            let marker = TopoObj::arc_mid(center, r, a.start_angle, a.end_angle);
            Some(TopoObj {
                handle: format!("{:?}", a.common.handle),
                layer: a.common.layer.clone(),
                kind: ObjKind::Arc { center, radius: r, start_deg: a.start_angle, end_deg: a.end_angle },
                marker,
            })
        }
        EntityType::Circle(c) => {
            let center = [c.center.x, c.center.y];
            let r = c.radius;
            if !center[0].is_finite() || !r.is_finite() || r <= 0.0 { return None; }
            Some(TopoObj {
                handle: format!("{:?}", c.common.handle),
                layer: c.common.layer.clone(),
                kind: ObjKind::Circle { center, radius: r },
                marker: center,
            })
        }
        EntityType::Point(p) => {
            let xy = [p.location.x, p.location.y];
            if !xy[0].is_finite() { return None; }
            Some(TopoObj {
                handle: format!("{:?}", p.common.handle),
                layer: p.common.layer.clone(),
                kind: ObjKind::Point { xy },
                marker: xy,
            })
        }
        _ => None,
    }
}

// ── Flatten object to line segments (sagitta approximation for arcs) ──────────

fn flatten_obj(obj: &TopoObj, sagitta: f64) -> Vec<([f64;2],[f64;2])> {
    match &obj.kind {
        ObjKind::Poly { chain, closed } => {
            let pts: Vec<[f64;2]> = flatten_chain(chain, sagitta);
            let mut segs = Vec::new();
            for w in pts.windows(2) {
                if dist(w[0], w[1]) > GEOM_NOISE { segs.push((w[0], w[1])); }
            }
            if *closed && pts.len() >= 2 {
                let (a, b) = (pts[pts.len()-1], pts[0]);
                if dist(a, b) > GEOM_NOISE { segs.push((a, b)); }
            }
            segs
        }
        ObjKind::Arc { center, radius, start_deg, end_deg } => {
            flatten_arc(*center, *radius, *start_deg, *end_deg, sagitta)
                .windows(2)
                .filter(|w| dist(w[0], w[1]) > GEOM_NOISE)
                .map(|w| (w[0], w[1]))
                .collect()
        }
        ObjKind::Circle { center, radius } => {
            flatten_arc(*center, *radius, 0.0, 360.0, sagitta)
                .windows(2)
                .filter(|w| dist(w[0], w[1]) > GEOM_NOISE)
                .map(|w| (w[0], w[1]))
                .collect()
        }
        ObjKind::Point { .. } => vec![],
    }
}

fn flatten_chain(chain: &[[f64;3]], sagitta: f64) -> Vec<[f64;2]> {
    let mut pts: Vec<[f64;2]> = Vec::new();
    let n = chain.len();
    for i in 0..n.saturating_sub(1) {
        let p = chain[i];
        let q = chain[i+1];
        if pts.is_empty() { pts.push([p[0], p[1]]); }
        let bulge = p[2];
        if bulge.abs() <= 1e-12 {
            pts.push([q[0], q[1]]);
        } else {
            // Convert bulge to arc and tessellate
            let chord = dist([p[0],p[1]], [q[0],q[1]]);
            if chord <= GEOM_NOISE { pts.push([q[0],q[1]]); continue; }
            let r = chord * (bulge * bulge + 1.0) / (4.0 * bulge.abs());
            // arc center
            let mx = (p[0] + q[0]) / 2.0;
            let my = (p[1] + q[1]) / 2.0;
            let dx = q[0] - p[0];
            let dy = q[1] - p[1];
            let d = (1.0 / (2.0 * bulge)) - bulge / 2.0;
            let cx = mx - d * dy;
            let cy = my + d * dx;
            let sa = (p[1] - cy).atan2(p[0] - cx);
            let ea = (q[1] - cy).atan2(q[0] - cx);
            let ccw = bulge > 0.0;
            let mut sweep = if ccw { (ea - sa).rem_euclid(2.0*std::f64::consts::PI) }
                            else   { (sa - ea).rem_euclid(2.0*std::f64::consts::PI) };
            if sweep <= GEOM_NOISE { sweep = 2.0 * std::f64::consts::PI; }
            let steps = ((sweep * r) / sagitta.max(1e-6)).ceil() as usize;
            let steps = steps.max(2).min(1000);
            for k in 1..=steps {
                let frac = k as f64 / steps as f64;
                let ang = if ccw { sa + sweep * frac } else { sa - sweep * frac };
                pts.push([cx + r * ang.cos(), cy + r * ang.sin()]);
            }
        }
    }
    pts
}

fn flatten_arc(center: [f64;2], r: f64, start_deg: f64, end_deg: f64, sagitta: f64) -> Vec<[f64;2]> {
    let sa = start_deg.to_radians();
    let ea = end_deg.to_radians();
    let mut sweep = (ea - sa).rem_euclid(2.0 * std::f64::consts::PI);
    if sweep <= GEOM_NOISE { sweep = 2.0 * std::f64::consts::PI; }
    let steps = ((sweep * r) / sagitta.max(1e-6)).ceil() as usize;
    let steps = steps.max(2).min(2000);
    (0..=steps).map(|k| {
        let ang = sa + sweep * k as f64 / steps as f64;
        [center[0] + r * ang.cos(), center[1] + r * ang.sin()]
    }).collect()
}

// ── Duplicate detection ───────────────────────────────────────────────────────

pub fn find_duplicates(objs: &[TopoObj]) -> Vec<([f64;2], String, String)> {
    // Key: canonical representation; value: list of (index, obj)
    let mut groups: HashMap<String, Vec<usize>> = HashMap::new();
    for (i, obj) in objs.iter().enumerate() {
        let key = canonical_key(obj);
        groups.entry(key).or_default().push(i);
    }
    let mut errors = Vec::new();
    for (_key, indices) in &groups {
        if indices.len() < 2 { continue; }
        let keeper = &objs[indices[0]];
        for &idx in &indices[1..] {
            let extra = &objs[idx];
            errors.push((extra.marker, extra.layer.clone(),
                format!("duplicate of {} on {}", keeper.handle, keeper.layer)));
        }
    }
    errors
}

fn canonical_key(obj: &TopoObj) -> String {
    match &obj.kind {
        ObjKind::Point { xy } =>
            format!("pt:{:.6}:{:.6}", xy[0], xy[1]),
        ObjKind::Circle { center, radius } =>
            format!("circle:{:.6}:{:.6}:{:.6}", center[0], center[1], radius),
        ObjKind::Arc { center, radius, start_deg, end_deg } =>
            format!("arc:{:.6}:{:.6}:{:.6}:{:.4}:{:.4}",
                center[0], center[1], radius,
                norm_deg(*start_deg), norm_deg(*end_deg)),
        ObjKind::Poly { chain, closed } => {
            // Build both forward and reversed, pick lexicographically smaller
            let fwd: String = chain.iter()
                .map(|p| format!("{:.6},{:.6},{:.4}", p[0], p[1], p[2]))
                .collect::<Vec<_>>().join("|");
            let rev: String = chain.iter().rev()
                .map(|p| format!("{:.6},{:.6},{:.4}", p[0], p[1], -p[2]))
                .collect::<Vec<_>>().join("|");
            let chosen = if fwd <= rev { fwd } else { rev };
            format!("poly:{}:{}", closed, chosen)
        }
    }
}

// ── Crossing detection ────────────────────────────────────────────────────────

#[derive(Clone)]
struct Seg {
    obj_id: usize,
    seg_i:  usize,
    n_seg:  usize,
    closed: bool,
    a: [f64;2],
    b: [f64;2],
    layer: String,
    handle: String,
}

fn adjacent(s1: &Seg, s2: &Seg) -> bool {
    if s1.obj_id != s2.obj_id { return false; }
    let d = s1.seg_i.abs_diff(s2.seg_i);
    d == 1 || (s1.closed && s1.n_seg > 1 && d == s1.n_seg - 1)
}

fn segment_hit(a: [f64;2], b: [f64;2], c: [f64;2], d: [f64;2], eps: f64) -> Option<[f64;2]> {
    let rx = b[0]-a[0]; let ry = b[1]-a[1];
    let sx = d[0]-c[0]; let sy = d[1]-c[1];
    let denom = rx*sy - ry*sx;
    let qpx = c[0]-a[0]; let qpy = c[1]-a[1];
    let scale = rx.abs() + ry.abs() + sx.abs() + sy.abs() + 1.0;
    if denom.abs() <= eps * scale {
        // Collinear — check overlap
        let cross = qpx*ry - qpy*rx;
        if cross.abs() > eps * scale { return None; }
        return overlap_midpoint(a, b, c, d, eps);
    }
    let t = (qpx*sy - qpy*sx) / denom;
    let u = (qpx*ry - qpy*rx) / denom;
    if t < -eps || t > 1.0+eps || u < -eps || u > 1.0+eps { return None; }
    // Must be interior to at least one segment
    if !(eps < t && t < 1.0-eps) && !(eps < u && u < 1.0-eps) { return None; }
    let t = t.clamp(0.0, 1.0);
    Some([a[0] + t*rx, a[1] + t*ry])
}

fn overlap_midpoint(a: [f64;2], b: [f64;2], c: [f64;2], d: [f64;2], eps: f64) -> Option<[f64;2]> {
    let ax_range = (a[0].min(b[0]), a[0].max(b[0]));
    let cx_range = (c[0].min(d[0]), c[0].max(d[0]));
    let ay_range = (a[1].min(b[1]), a[1].max(b[1]));
    let cy_range = (c[1].min(d[1]), c[1].max(d[1]));
    let lo_x = ax_range.0.max(cx_range.0);
    let hi_x = ax_range.1.min(cx_range.1);
    let lo_y = ay_range.0.max(cy_range.0);
    let hi_y = ay_range.1.min(cy_range.1);
    let dx = hi_x - lo_x;
    let dy = hi_y - lo_y;
    if dx <= eps && dy <= eps { return None; }
    Some([(lo_x+hi_x)/2.0, (lo_y+hi_y)/2.0])
}

fn bbox_miss(a: [f64;2], b: [f64;2], c: [f64;2], d: [f64;2], pad: f64) -> bool {
    a[0].max(b[0]) < c[0].min(d[0]) - pad
    || c[0].max(d[0]) < a[0].min(b[0]) - pad
    || a[1].max(b[1]) < c[1].min(d[1]) - pad
    || c[1].max(d[1]) < a[1].min(b[1]) - pad
}

pub fn find_crossings(objs: &[TopoObj], span: f64, sagitta: f64) -> Vec<([f64;2], String, String)> {
    let eps = (span * 1e-12).max(1e-9);
    let quantum = (span * 1e-12).max(1e-8);
    let mut all_segs: Vec<Seg> = Vec::new();
    for (obj_id, obj) in objs.iter().enumerate() {
        let flat = flatten_obj(obj, sagitta);
        let n = flat.len();
        let closed = matches!(&obj.kind, ObjKind::Poly { closed: true, .. } | ObjKind::Circle { .. });
        for (seg_i, (a, b)) in flat.into_iter().enumerate() {
            all_segs.push(Seg { obj_id, seg_i, n_seg: n, closed, a, b,
                layer: obj.layer.clone(), handle: obj.handle.clone() });
        }
    }

    // Grid-based spatial index
    let cell = (span / 100.0).max(1e-6);
    let mut grid: HashMap<(i64,i64), Vec<usize>> = HashMap::new();
    for (i, seg) in all_segs.iter().enumerate() {
        for &(gx, gy) in &cells_for_seg(seg.a, seg.b, cell) {
            grid.entry((gx, gy)).or_default().push(i);
        }
    }

    let mut hits: HashMap<(i64,i64), ([f64;2], String, String)> = HashMap::new();
    let mut tested: std::collections::HashSet<(usize,usize)> = std::collections::HashSet::new();

    for (i, seg) in all_segs.iter().enumerate() {
        let candidates: std::collections::HashSet<usize> = cells_for_seg(seg.a, seg.b, cell)
            .iter()
            .flat_map(|k| grid.get(k).into_iter().flatten().copied())
            .collect();
        for j in candidates {
            if j <= i { continue; }
            let pair = (i, j);
            if tested.contains(&pair) { continue; }
            tested.insert(pair);
            let other = &all_segs[j];
            if adjacent(seg, other) { continue; }
            if bbox_miss(seg.a, seg.b, other.a, other.b, eps) { continue; }
            if let Some(pt) = segment_hit(seg.a, seg.b, other.a, other.b, eps) {
                let key = point_key(pt[0], pt[1], quantum);
                hits.entry(key).or_insert_with(|| (
                    pt,
                    seg.layer.clone(),
                    format!("{} x {}", seg.handle, other.handle),
                ));
            }
        }
    }
    hits.into_values().collect()
}

fn cells_for_seg(a: [f64;2], b: [f64;2], cell: f64) -> Vec<(i64,i64)> {
    let gx0 = (a[0]/cell).floor() as i64;
    let gy0 = (a[1]/cell).floor() as i64;
    let gx1 = (b[0]/cell).floor() as i64;
    let gy1 = (b[1]/cell).floor() as i64;
    let mut out = std::collections::HashSet::new();
    let xlo = gx0.min(gx1)-1; let xhi = gx0.max(gx1)+1;
    let ylo = gy0.min(gy1)-1; let yhi = gy0.max(gy1)+1;
    for gx in xlo..=xhi { for gy in ylo..=yhi { out.insert((gx,gy)); } }
    out.into_iter().collect()
}

// ── Zero-length detection ─────────────────────────────────────────────────────

pub fn find_zero_length(objs: &[TopoObj]) -> Vec<([f64;2], String, String)> {
    let mut errors = Vec::new();
    for obj in objs {
        match &obj.kind {
            ObjKind::Point { .. } => {}
            ObjKind::Circle { center, radius } => {
                if *radius <= GEOM_NOISE {
                    errors.push((*center, obj.layer.clone(),
                        format!("zero-radius CIRCLE {}", obj.handle)));
                }
            }
            ObjKind::Arc { center, radius, .. } => {
                if *radius <= GEOM_NOISE {
                    errors.push((*center, obj.layer.clone(),
                        format!("zero-radius ARC {}", obj.handle)));
                }
            }
            ObjKind::Poly { chain, closed } => {
                if chain.len() < 2 { continue; }
                let total: f64 = chain.windows(2)
                    .map(|w| dist([w[0][0],w[0][1]], [w[1][0],w[1][1]]))
                    .sum();
                if !closed && total <= GEOM_NOISE {
                    errors.push((obj.marker, obj.layer.clone(),
                        format!("zero-length polyline {}", obj.handle)));
                    continue;
                }
                // Degenerate segments inside polyline
                for w in chain.windows(2) {
                    if dist([w[0][0],w[0][1]], [w[1][0],w[1][1]]) <= GEOM_NOISE {
                        errors.push(([w[0][0],w[0][1]], obj.layer.clone(),
                            format!("zero-length segment in {} on {}", obj.handle, obj.layer)));
                    }
                }
            }
        }
    }
    errors
}

// ── Apparent intersection detection ──────────────────────────────────────────

struct EndRay {
    origin: [f64;2],
    dir: [f64;2],
    handle: String,
    layer: String,
}

pub fn find_apparent(objs: &[TopoObj], tol: f64) -> Vec<([f64;2], String, String)> {
    if tol <= 0.0 { return vec![]; }
    let mut rays: Vec<EndRay> = Vec::new();
    for obj in objs {
        match &obj.kind {
            ObjKind::Poly { chain, closed } if !closed && chain.len() >= 2 => {
                // Start end
                let p0 = [chain[0][0], chain[0][1]];
                let p1 = [chain[1][0], chain[1][1]];
                if let Some(d) = unit(p0[0]-p1[0], p0[1]-p1[1]) {
                    rays.push(EndRay { origin: p0, dir: d,
                        handle: obj.handle.clone(), layer: obj.layer.clone() });
                }
                // End end
                let n = chain.len();
                let pa = [chain[n-2][0], chain[n-2][1]];
                let pb = [chain[n-1][0], chain[n-1][1]];
                if let Some(d) = unit(pb[0]-pa[0], pb[1]-pa[1]) {
                    rays.push(EndRay { origin: pb, dir: d,
                        handle: obj.handle.clone(), layer: obj.layer.clone() });
                }
            }
            ObjKind::Arc { center, radius, start_deg, end_deg } => {
                let sa = start_deg.to_radians();
                let ea = end_deg.to_radians();
                let r = *radius;
                let c = *center;
                // start end (extend backward = clockwise from start)
                let sp = [c[0]+r*sa.cos(), c[1]+r*sa.sin()];
                let sd = unit(-sa.sin(), sa.cos()); // tangent at start, reversed
                if let Some(d) = sd {
                    let d = [-d[0], -d[1]]; // backward
                    rays.push(EndRay { origin: sp, dir: d,
                        handle: obj.handle.clone(), layer: obj.layer.clone() });
                }
                // end end (extend forward = ccw from end)
                let ep = [c[0]+r*ea.cos(), c[1]+r*ea.sin()];
                let ed = unit(-ea.sin(), ea.cos());
                if let Some(d) = ed {
                    rays.push(EndRay { origin: ep, dir: d,
                        handle: obj.handle.clone(), layer: obj.layer.clone() });
                }
            }
            _ => {}
        }
    }

    let quantum = (tol * 0.05).max(1e-6);
    let cell = tol;
    let mut buckets: HashMap<(i64,i64), Vec<usize>> = HashMap::new();
    for (i, ray) in rays.iter().enumerate() {
        let gx = (ray.origin[0]/cell).floor() as i64;
        let gy = (ray.origin[1]/cell).floor() as i64;
        for ox in -2i64..=2 { for oy in -2i64..=2 {
            buckets.entry((gx+ox, gy+oy)).or_default().push(i);
        }}
    }

    let mut hits: HashMap<(i64,i64), ([f64;2], String, String)> = HashMap::new();
    let mut seen: std::collections::HashSet<(usize,usize)> = std::collections::HashSet::new();

    for (i, a) in rays.iter().enumerate() {
        let gx = (a.origin[0]/cell).floor() as i64;
        let gy = (a.origin[1]/cell).floor() as i64;
        let candidates: Vec<usize> = buckets.get(&(gx,gy))
            .into_iter().flatten().copied().collect();
        for j in candidates {
            if j <= i { continue; }
            let pair = (i,j);
            if seen.contains(&pair) { continue; }
            seen.insert(pair);
            let b = &rays[j];
            if dist(a.origin, b.origin) <= GEOM_NOISE { continue; }
            if let Some(pt) = ray_ray_hit(a, b, tol) {
                let key = point_key(pt[0], pt[1], quantum);
                hits.entry(key).or_insert_with(|| (
                    pt, a.layer.clone(),
                    format!("extend {} and {}", a.handle, b.handle),
                ));
            }
        }
    }
    hits.into_values().collect()
}

fn ray_ray_hit(a: &EndRay, b: &EndRay, tol: f64) -> Option<[f64;2]> {
    let d1 = a.dir; let d2 = b.dir;
    let denom = d1[0]*d2[1] - d1[1]*d2[0];
    if denom.abs() < 1e-12 { return None; }
    let ox = b.origin[0]-a.origin[0];
    let oy = b.origin[1]-a.origin[1];
    let t = (ox*d2[1] - oy*d2[0]) / denom;
    let u = (ox*d1[1] - oy*d1[0]) / denom;
    if t > GEOM_NOISE && t <= tol + 1e-9 && u > GEOM_NOISE && u <= tol + 1e-9 {
        Some([a.origin[0]+t*d1[0], a.origin[1]+t*d1[1]])
    } else {
        None
    }
}

// ── Error result ──────────────────────────────────────────────────────────────

#[derive(Clone)]
pub struct TopoError {
    pub action: &'static str,  // "duplicate"|"crossing"|"apparent"|"zero"
    pub x: f64,
    pub y: f64,
    pub layer: String,
    pub detail: String,
}

#[derive(Clone)]
pub struct TopoResult {
    pub errors: Vec<TopoError>,
    pub n_objects: usize,
    pub span: f64,
}

pub fn run_check(
    host: &mut dyn HostApi,
    check_duplicates: bool,
    check_crossings: bool,
    check_apparent: bool,
    check_zero: bool,
    apparent_tol: f64,
    layers_csv: &str,
) -> TopoResult {
    let filter: Vec<&str> = if layers_csv.trim().is_empty() {
        vec![]
    } else {
        layers_csv.split(',').map(|s| s.trim()).filter(|s| !s.is_empty()).collect()
    };
    let objs = collect_objects(host, &filter);
    let n_objects = objs.len();

    // Compute drawing span for sagitta
    let mut xmin = f64::MAX; let mut xmax = f64::MIN;
    let mut ymin = f64::MAX; let mut ymax = f64::MIN;
    for obj in &objs {
        let (x, y) = (obj.marker[0], obj.marker[1]);
        xmin = xmin.min(x); xmax = xmax.max(x);
        ymin = ymin.min(y); ymax = ymax.max(y);
    }
    let span = (xmax-xmin).max(ymax-ymin).max(1e-6);
    let sagitta = (span * 1e-4).max(1e-6);

    let mut errors: Vec<TopoError> = Vec::new();

    if check_duplicates {
        for (marker, layer, detail) in find_duplicates(&objs) {
            errors.push(TopoError { action: "duplicate", x: marker[0], y: marker[1], layer, detail });
        }
    }
    if check_zero {
        for (marker, layer, detail) in find_zero_length(&objs) {
            errors.push(TopoError { action: "zero", x: marker[0], y: marker[1], layer, detail });
        }
    }
    if check_crossings {
        for (marker, layer, detail) in find_crossings(&objs, span, sagitta) {
            errors.push(TopoError { action: "crossing", x: marker[0], y: marker[1], layer, detail });
        }
    }
    if check_apparent && apparent_tol > 0.0 {
        for (marker, layer, detail) in find_apparent(&objs, apparent_tol) {
            errors.push(TopoError { action: "apparent", x: marker[0], y: marker[1], layer, detail });
        }
    }

    // Sort: action priority, then Y, then X
    errors.sort_by(|a, b| {
        let pa = action_order(a.action);
        let pb = action_order(b.action);
        pa.cmp(&pb)
            .then(a.y.partial_cmp(&b.y).unwrap_or(std::cmp::Ordering::Equal))
            .then(a.x.partial_cmp(&b.x).unwrap_or(std::cmp::Ordering::Equal))
    });

    TopoResult { errors, n_objects, span }
}

fn action_order(a: &str) -> u8 {
    match a { "duplicate" => 0, "crossing" => 1, "apparent" => 2, "zero" => 3, _ => 9 }
}

// ── Place markers in OCS document ────────────────────────────────────────────
// Draws shapes directly (no INSERT blocks) so all markers render immediately.

pub fn place_markers(host: &mut dyn HostApi, result: &TopoResult, marker_size: f64) {
    ensure_marker_layers(host);

    let s = auto_marker_size(result, marker_size);

    for err in &result.errors {
        match err.action {
            "duplicate" => draw_diamond(host, err.x, err.y, s, LAYER_DUPLICATE),
            "crossing"  => draw_cross  (host, err.x, err.y, s, LAYER_CROSSING),
            "apparent"  => draw_circle (host, err.x, err.y, s, LAYER_APPARENT),
            "zero"      => draw_square (host, err.x, err.y, s, LAYER_ZERO),
            _ => {}
        }
    }
}

fn draw_diamond(host: &mut dyn HostApi, x: f64, y: f64, s: f64, layer: &str) {
    let mut pl = LwPolyline::new();
    pl.is_closed = true;
    pl.vertices = vec![
        LwVertex::from_coords(x,     y + s),
        LwVertex::from_coords(x + s, y),
        LwVertex::from_coords(x,     y - s),
        LwVertex::from_coords(x - s, y),
    ];
    pl.common.layer = layer.to_string();
    pl.common.color = Color::from_index(COLOR_DUPLICATE);
    host.add_entity(EntityType::LwPolyline(pl));
}

fn draw_cross(host: &mut dyn HostApi, x: f64, y: f64, s: f64, layer: &str) {
    use ocs_plugin_api::host::document::entities::Line;
    let mut l1 = Line::new();
    l1.start = Vector3::new(x - s, y - s, 0.0);
    l1.end   = Vector3::new(x + s, y + s, 0.0);
    l1.common.layer = layer.to_string();
    l1.common.color = Color::from_index(COLOR_CROSSING);
    host.add_entity(EntityType::Line(l1));

    let mut l2 = Line::new();
    l2.start = Vector3::new(x - s, y + s, 0.0);
    l2.end   = Vector3::new(x + s, y - s, 0.0);
    l2.common.layer = layer.to_string();
    l2.common.color = Color::from_index(COLOR_CROSSING);
    host.add_entity(EntityType::Line(l2));
}

fn draw_circle(host: &mut dyn HostApi, x: f64, y: f64, s: f64, layer: &str) {
    use ocs_plugin_api::host::document::entities::Circle;
    let mut c = Circle::new();
    c.center = Vector3::new(x, y, 0.0);
    c.radius = s;
    c.common.layer = layer.to_string();
    c.common.color = Color::from_index(COLOR_APPARENT);
    host.add_entity(EntityType::Circle(c));
}

fn draw_square(host: &mut dyn HostApi, x: f64, y: f64, s: f64, layer: &str) {
    let mut pl = LwPolyline::new();
    pl.is_closed = true;
    pl.vertices = vec![
        LwVertex::from_coords(x - s, y - s),
        LwVertex::from_coords(x + s, y - s),
        LwVertex::from_coords(x + s, y + s),
        LwVertex::from_coords(x - s, y + s),
    ];
    pl.common.layer = layer.to_string();
    pl.common.color = Color::from_index(COLOR_ZERO);
    host.add_entity(EntityType::LwPolyline(pl));
}

// ── Block-based marker creation ───────────────────────────────────────────────

pub fn ensure_marker_blocks(host: &mut dyn HostApi) {
    build_block(host, BLOCK_DIAMOND, block_diamond_entities());
    build_block(host, BLOCK_CROSS,   block_cross_entities());
    build_block(host, BLOCK_CIRCLE,  block_circle_entities());
    build_block(host, BLOCK_SQUARE,  block_square_entities());
}

fn build_block(host: &mut dyn HostApi, name: &str, entities: Vec<EntityType>) {
    let _ = host.table_operation(TableOperation::BlockDelete { name: name.to_string() });
    let handles: Vec<_> = entities.into_iter().map(|e| host.add_entity(e)).collect();
    // erase_originals: true — geometry moves into block def; dispatch 1 commits
    // the block defs before dispatch 2 (place_insert_markers) places INSERTs.
    let _ = host.table_operation(TableOperation::BlockCreate {
        name: name.to_string(),
        entities: handles,
        base_point: [0.0, 0.0, 0.0],
        erase_originals: true,
        description: Some(format!("TOPO marker: {name}")),
    });
}

fn block_diamond_entities() -> Vec<EntityType> {
    let mut pl = LwPolyline::new();
    pl.is_closed = true;
    pl.vertices = vec![
        LwVertex::from_coords(0.0,  0.5),
        LwVertex::from_coords(0.5,  0.0),
        LwVertex::from_coords(0.0, -0.5),
        LwVertex::from_coords(-0.5, 0.0),
    ];
    pl.common.layer = "0".to_string();
    pl.common.color = Color::ByBlock;
    vec![EntityType::LwPolyline(pl)]
}

fn block_cross_entities() -> Vec<EntityType> {
    use ocs_plugin_api::host::document::entities::Line;
    let mut l1 = Line::new();
    l1.start = Vector3::new(-0.45, -0.45, 0.0);
    l1.end   = Vector3::new( 0.45,  0.45, 0.0);
    l1.common.layer = "0".to_string();
    l1.common.color = Color::ByBlock;
    let mut l2 = Line::new();
    l2.start = Vector3::new(-0.45,  0.45, 0.0);
    l2.end   = Vector3::new( 0.45, -0.45, 0.0);
    l2.common.layer = "0".to_string();
    l2.common.color = Color::ByBlock;
    vec![EntityType::Line(l1), EntityType::Line(l2)]
}

fn block_circle_entities() -> Vec<EntityType> {
    use ocs_plugin_api::host::document::entities::Circle;
    let mut c = Circle::new();
    c.center = Vector3::new(0.0, 0.0, 0.0);
    c.radius = 0.45;
    c.common.layer = "0".to_string();
    c.common.color = Color::ByBlock;
    vec![EntityType::Circle(c)]
}

fn block_square_entities() -> Vec<EntityType> {
    let mut pl = LwPolyline::new();
    pl.is_closed = true;
    pl.vertices = vec![
        LwVertex::from_coords(-0.4, -0.4),
        LwVertex::from_coords( 0.4, -0.4),
        LwVertex::from_coords( 0.4,  0.4),
        LwVertex::from_coords(-0.4,  0.4),
    ];
    pl.common.layer = "0".to_string();
    pl.common.color = Color::ByBlock;
    vec![EntityType::LwPolyline(pl)]
}

pub fn place_insert_markers(host: &mut dyn HostApi, result: &TopoResult, marker_size: f64) {
    ensure_marker_layers(host);

    let s = auto_marker_size(result, marker_size);

    for err in &result.errors {
        let (layer, block) = match err.action {
            "duplicate" => (LAYER_DUPLICATE, BLOCK_DIAMOND),
            "crossing"  => (LAYER_CROSSING,  BLOCK_CROSS),
            "apparent"  => (LAYER_APPARENT,  BLOCK_CIRCLE),
            "zero"      => (LAYER_ZERO,      BLOCK_SQUARE),
            _           => continue,
        };
        let mut ins = Insert::new(block.to_string(), Vector3::new(err.x, err.y, 0.0));
        ins.common.layer = layer.to_string();
        ins.common.color = Color::ByLayer;
        // scale stored in x/y/z_scale_factor if accessible, else rely on block geometry at s units
        let _ = s; // block geometry is 0.5-unit radius; caller scales via marker_size field
        host.add_entity(EntityType::Insert(ins));
    }
}

fn auto_marker_size(result: &TopoResult, marker_size: f64) -> f64 {
    if marker_size > 0.0 { return marker_size * 0.5; }
    if result.errors.is_empty() { return 1.0; }
    let n = result.errors.len() as f64;
    let mx = result.errors.iter().map(|e| e.x).sum::<f64>() / n;
    let my = result.errors.iter().map(|e| e.y).sum::<f64>() / n;
    let mut dists: Vec<f64> = result.errors.iter()
        .map(|e| ((e.x - mx).powi(2) + (e.y - my).powi(2)).sqrt())
        .collect();
    dists.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let p75 = dists[(dists.len() * 3 / 4).min(dists.len() - 1)];
    (p75 * 0.05).max(1e-3)
}

pub fn ensure_marker_layers(host: &mut dyn HostApi) {
    ensure_layer(host, LAYER_DUPLICATE, COLOR_DUPLICATE);
    ensure_layer(host, LAYER_CROSSING,  COLOR_CROSSING);
    ensure_layer(host, LAYER_APPARENT,  COLOR_APPARENT);
    ensure_layer(host, LAYER_ZERO,      COLOR_ZERO);
}

pub fn ensure_layer(host: &mut dyn HostApi, name: &str, _color: i16) {
    let _ = host.run_command(ocs_plugin_api::host::CommandRequest::RunQuiet {
        line: format!("-LAYER\nNEW\n{name}\n\n"),
    });
}

pub fn erase_markers(host: &mut dyn HostApi) {
    for layer in &[LAYER_DUPLICATE, LAYER_CROSSING, LAYER_APPARENT, LAYER_ZERO] {
        let mut off = 0u64;
        loop {
            let q = format!(r#"{{"layer":"{layer}","limit":500,"offset":{off}}}"#);
            let page = match host.query_entities(&q) { Ok(p) => p, Err(_) => break };
            let handles: Vec<_> = page.entities.iter().filter_map(|e| {
                entity_handle(e)
            }).collect();
            for h in handles { host.remove_entity(h); }
            match page.next_offset { Some(n) => off = n, None => break }
        }
    }
}

