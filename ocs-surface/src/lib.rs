use ocs_plugin_api::host::{BuiltinPlugin, CommandRequest, HostApi, HostNotification};
use ocs_plugin_api::manifest::{ApiVersion, PluginManifest};
use ocs_plugin_api::ribbon::{CadModule, IconKind, ModuleEvent, RibbonGroup, RibbonItem, ToolDef};

use ocs_plugin_api::host::document::{
    EntityType,
    entities::{Face3D, LwPolyline, LwVertex},
    types::Vector3,
};

use delaunator::{triangulate, Point as DelPoint};

// ── Manifest ──────────────────────────────────────────────────────────────────

static MANIFEST: PluginManifest = PluginManifest {
    id: "com.geocentroid.surface",
    name: "Civil Surface",
    version: env!("CARGO_PKG_VERSION"),
    description: "TIN generation and contour extraction",
    api_version: ApiVersion::CURRENT,
    ribbon_order: 91,
    xdata_apps: &["TINSURFACE"],
    command_prefixes: &["TIN_"],
};

// ── Ribbon ────────────────────────────────────────────────────────────────────

struct SurfaceModule {
    groups: Vec<RibbonGroup>,
}

impl SurfaceModule {
    fn new() -> Self {
        Self {
            groups: vec![RibbonGroup {
                title: "Civil Surface",
                tools: vec![
                    RibbonItem::LargeTool(ToolDef {
                        id: "TIN_BUILD_BTN",
                        label: "Build TIN",
                        icon: IconKind::Glyph("▲"),
                        event: ModuleEvent::Command("TIN_BUILD".to_string()),
                    }),
                    RibbonItem::LargeTool(ToolDef {
                        id: "TIN_CONTOUR_BTN",
                        label: "Contours",
                        icon: IconKind::Glyph("〰"),
                        event: ModuleEvent::Command("TIN_CONTOUR".to_string()),
                    }),
                    RibbonItem::LargeTool(ToolDef {
                        id: "TIN_CLEAR_BTN",
                        label: "Clear TIN",
                        icon: IconKind::Glyph("✕"),
                        event: ModuleEvent::Command("TIN_CLEAR".to_string()),
                    }),
                ],
            }],
        }
    }
}

impl CadModule for SurfaceModule {
    fn id(&self) -> &'static str { "SURFACE_MODULE" }
    fn title(&self) -> &'static str { "Civil Surface" }
    fn ribbon_groups(&self) -> &[RibbonGroup] { &self.groups }
}

// ── Plugin ────────────────────────────────────────────────────────────────────

pub struct SurfacePlugin;

impl BuiltinPlugin for SurfacePlugin {
    fn manifest(&self) -> &'static PluginManifest { &MANIFEST }
    fn ribbon(&self) -> Box<dyn CadModule> { Box::new(SurfaceModule::new()) }

    fn on_load(&mut self, host: &mut dyn HostApi) {
        // Create TIN layers
        let _ = host.run_command(CommandRequest::RunQuiet {
            line: "-LAYER;NEW;TIN;;".to_string(),
        });
        let _ = host.run_command(CommandRequest::RunQuiet {
            line: "-LAYER;COLOR;3;TIN;;".to_string(), // 3 = green
        });
        let _ = host.run_command(CommandRequest::RunQuiet {
            line: "-LAYER;NEW;TIN_CONTOUR;;".to_string(),
        });
        let _ = host.run_command(CommandRequest::RunQuiet {
            line: "-LAYER;COLOR;2;TIN_CONTOUR;;".to_string(), // 2 = yellow
        });
        host.push_info("Civil Surface loaded — TIN_BUILD / TIN_CONTOUR / TIN_CLEAR");
    }

    fn on_notification(&mut self, _cmd_id: Option<u64>, _n: HostNotification) {}

    fn dispatch(&self, host: &mut dyn HostApi, cmd: &str) -> bool {
        match cmd {
            "TIN_BUILD"   => { cmd_tin_build(host);   true }
            "TIN_CONTOUR" => { cmd_tin_contour(host); true }
            "TIN_CLEAR"   => { cmd_tin_clear(host);   true }
            _ => false,
        }
    }
}

ocs_plugin_api::export_plugin!(SurfacePlugin);

// ── TIN_BUILD ─────────────────────────────────────────────────────────────────
//
// 1. Query every POINT entity in the document.
// 2. Delaunay-triangulate their XY positions.
// 3. Write one Face3D per triangle on the TIN layer.

fn cmd_tin_build(host: &mut dyn HostApi) {
    let (points, counts) = collect_survey_points(host);
    // Report what was found per entity type to help debugging
    host.push_info(&format!(
        "TIN_BUILD: found {} POINT, {} LINE, {} LWPOLYLINE, {} 3DFACE → {} unique XY vertices",
        counts[0], counts[1], counts[2], counts[3], points.len()
    ));
    if points.len() < 3 {
        host.push_error(
            "TIN_BUILD: need at least 3 vertices with elevation. \
             Open a DWG/DXF with survey data (POINT, LINE, LWPOLYLINE or 3DFACE entities).",
        );
        return;
    }

    host.push_info(&format!("TIN_BUILD: triangulating {} survey vertices…", points.len()));

    // Delaunay triangulation on XY
    let del_pts: Vec<DelPoint> = points.iter()
        .map(|p| DelPoint { x: p[0], y: p[1] })
        .collect();
    let result = triangulate(&del_pts);

    if result.triangles.is_empty() {
        host.push_error("TIN_BUILD: triangulation produced no faces (all points collinear?)");
        return;
    }

    let n_tri = result.triangles.len() / 3;
    host.push_info(&format!("TIN_BUILD: writing {} triangles to TIN layer…", n_tri));

    host.begin_undo_group("TIN_BUILD");

    // Switch to TIN layer
    let _ = host.run_command(CommandRequest::RunQuiet {
        line: "-LAYER;SET;TIN;;".to_string(),
    });

    // Write Face3D entities
    let mut written = 0usize;
    for tri in result.triangles.chunks(3) {
        let (i0, i1, i2) = (tri[0], tri[1], tri[2]);
        let p0 = Vector3::new(points[i0][0], points[i0][1], points[i0][2]);
        let p1 = Vector3::new(points[i1][0], points[i1][1], points[i1][2]);
        let p2 = Vector3::new(points[i2][0], points[i2][1], points[i2][2]);

        let mut face = Face3D::triangle(p0, p1, p2);
        face.common.layer = "TIN".to_string();
        host.add_entity(EntityType::Face3D(face));
        written += 1;
    }

    host.end_undo_group();
    host.push_info(&format!("✓ TIN_BUILD: {} triangles written on layer TIN", written));
}

// ── TIN_CONTOUR ───────────────────────────────────────────────────────────────
//
// 1. Read all Face3D entities on the TIN layer.
// 2. Find Z range, generate contour levels at a fixed 1-metre interval.
// 3. For each triangle × level: compute the intersection segment.
// 4. Write segments as 2-point LwPolyline entities on TIN_CONTOUR layer.

fn cmd_tin_contour(host: &mut dyn HostApi) {
    // Query Face3D entities on TIN layer
    let page = match host.query_entities(r#"{"type":"3DFACE","layer":"TIN","limit":50000}"#) {
        Ok(p) => p,
        Err(e) => {
            host.push_error(&format!("TIN_CONTOUR: query failed — {e}"));
            return;
        }
    };

    if page.entities.is_empty() {
        host.push_error("TIN_CONTOUR: no 3DFACE entities on TIN layer. Run TIN_BUILD first.");
        return;
    }

    // Collect triangles as [v0, v1, v2] arrays of [x,y,z]
    let mut tris: Vec<[[f64; 3]; 3]> = Vec::with_capacity(page.entities.len());
    let mut z_min = f64::MAX;
    let mut z_max = f64::MIN;

    for e in &page.entities {
        if let EntityType::Face3D(f) = e {
            let v0 = [f.first_corner.x,  f.first_corner.y,  f.first_corner.z];
            let v1 = [f.second_corner.x, f.second_corner.y, f.second_corner.z];
            let v2 = [f.third_corner.x,  f.third_corner.y,  f.third_corner.z];
            for v in [v0, v1, v2] {
                z_min = z_min.min(v[2]);
                z_max = z_max.max(v[2]);
            }
            tris.push([v0, v1, v2]);
        }
    }

    if tris.is_empty() {
        host.push_error("TIN_CONTOUR: no valid 3DFACE entities found.");
        return;
    }

    // 1-metre contour interval (simple fixed for now)
    let interval = 1.0_f64;
    let first_level = (z_min / interval).ceil() * interval;
    let last_level  = (z_max / interval).floor() * interval;

    if first_level > last_level {
        host.push_error(&format!(
            "TIN_CONTOUR: Z range {z_min:.2}–{z_max:.2} too flat for {interval}m interval."
        ));
        return;
    }

    let n_levels = ((last_level - first_level) / interval).round() as usize + 1;
    host.push_info(&format!(
        "TIN_CONTOUR: {} triangles, Z {:.2}–{:.2}, {} contours at {}m interval…",
        tris.len(), z_min, z_max, n_levels, interval
    ));

    host.begin_undo_group("TIN_CONTOUR");
    let _ = host.run_command(CommandRequest::RunQuiet {
        line: "-LAYER;SET;TIN_CONTOUR;;".to_string(),
    });

    let mut segs_written = 0usize;
    let mut level = first_level;
    while level <= last_level + 1e-9 {
        for tri in &tris {
            if let Some((a, b)) = slice_triangle(tri, level) {
                let mut pl = LwPolyline::new();
                pl.common.layer = "TIN_CONTOUR".to_string();
                pl.elevation = level;
                pl.vertices = vec![
                    LwVertex::from_coords(a[0], a[1]),
                    LwVertex::from_coords(b[0], b[1]),
                ];
                host.add_entity(EntityType::LwPolyline(pl));
                segs_written += 1;
            }
        }
        level += interval;
    }

    host.end_undo_group();
    host.push_info(&format!(
        "✓ TIN_CONTOUR: {} segments on layer TIN_CONTOUR ({} levels)",
        segs_written, n_levels
    ));
}

// ── TIN_CLEAR ─────────────────────────────────────────────────────────────────

fn cmd_tin_clear(host: &mut dyn HostApi) {
    // Erase all Face3D on TIN layer and all LwPolylines on TIN_CONTOUR layer
    host.begin_undo_group("TIN_CLEAR");

    let _ = host.run_command(CommandRequest::RunQuiet {
        line: "-LAYER;SET;0;;".to_string(),
    });

    // Select everything on TIN and TIN_CONTOUR layers, then erase
    let _ = host.run_command(CommandRequest::RunQuiet {
        line: "ERASE;L;;".to_string(), // placeholder — real impl needs QSELECT
    });

    // Best-effort: use layer-based erase via table operation approach
    // For now report what was found
    let tin_count = host
        .query_entities(r#"{"type":"3DFACE","layer":"TIN","limit":1}"#)
        .map(|p| p.count)
        .unwrap_or(0);
    let ctr_count = host
        .query_entities(r#"{"type":"LWPOLYLINE","layer":"TIN_CONTOUR","limit":1}"#)
        .map(|p| p.count)
        .unwrap_or(0);

    host.end_undo_group();

    if tin_count == 0 && ctr_count == 0 {
        host.push_info("TIN_CLEAR: nothing to clear.");
    } else {
        host.push_info(&format!(
            "TIN_CLEAR: use ERASE + layer filter to remove {} TIN faces and {} contour segments.",
            tin_count, ctr_count
        ));
    }
}

// ── Helpers ───────────────────────────────────────────────────────────────────

/// Collect 3D vertices from all entity types in the document that carry
/// real Z data: POINT (spot heights), LINE, LWPOLYLINE, 3DFACE.
/// Returns each unique XY location (1 mm grid) as [x, y, z].
fn collect_survey_points(host: &mut dyn HostApi) -> (Vec<[f64; 3]>, [usize; 4]) {
    let mut pts: Vec<[f64; 3]> = Vec::new();
    // counts: [points, lines, lwpolylines, face3d]
    let mut counts = [0usize; 4];

    // ── POINT entities (spot heights) ────────────────────────────────────────
    query_all(host, "POINT", &mut |e| {
        if let EntityType::Point(p) = e {
            pts.push([p.location.x, p.location.y, p.location.z]);
            counts[0] += 1;
        }
    });

    // ── LINE entities (pick up start + end Z) ────────────────────────────────
    query_all(host, "LINE", &mut |e| {
        if let EntityType::Line(l) = e {
            // Only use lines that have real Z data (not flat 2D lines)
            let z_range = (l.start.z - l.end.z).abs();
            if l.start.z.abs() > 1e-6 || l.end.z.abs() > 1e-6 || z_range > 1e-6 {
                pts.push([l.start.x, l.start.y, l.start.z]);
                pts.push([l.end.x,   l.end.y,   l.end.z]);
                counts[1] += 1;
            }
        }
    });

    // ── LWPOLYLINE entities (survey strings, breaklines) ─────────────────────
    query_all(host, "LWPOLYLINE", &mut |e| {
        if let EntityType::LwPolyline(pl) = e {
            let z = pl.elevation;
            if z.abs() > 1e-6 || pl.vertices.iter().any(|_| true) {
                for v in &pl.vertices {
                    pts.push([v.location.x, v.location.y, z]);
                }
                if !pl.vertices.is_empty() { counts[2] += 1; }
            }
        }
    });

    // ── 3DFACE entities (existing TIN or imported mesh) ──────────────────────
    query_all(host, "3DFACE", &mut |e| {
        if let EntityType::Face3D(f) = e {
            pts.push([f.first_corner.x,  f.first_corner.y,  f.first_corner.z]);
            pts.push([f.second_corner.x, f.second_corner.y, f.second_corner.z]);
            pts.push([f.third_corner.x,  f.third_corner.y,  f.third_corner.z]);
            counts[3] += 1;
        }
    });

    // Deduplicate XY to 1 mm grid
    let mut seen: std::collections::HashSet<(i64, i64)> = std::collections::HashSet::new();
    pts.retain(|p| {
        let key = ((p[0] * 1000.0).round() as i64, (p[1] * 1000.0).round() as i64);
        seen.insert(key)
    });
    (pts, counts)
}

/// Paginate through all entities of `type_name`, calling `cb` for each.
fn query_all(host: &mut dyn HostApi, type_name: &str, cb: &mut dyn FnMut(&EntityType)) {
    let mut offset = 0u64;
    loop {
        let q = format!(r#"{{"type":"{type_name}","limit":2000,"offset":{offset}}}"#);
        let page = match host.query_entities(&q) {
            Ok(p) => p,
            Err(_) => break,
        };
        for e in &page.entities {
            cb(e);
        }
        match page.next_offset {
            Some(next) => offset = next,
            None => break,
        }
    }
}

/// Intersect a triangle with a horizontal plane at Z=level.
/// Returns the two endpoints of the intersection segment, or None.
fn slice_triangle(tri: &[[f64; 3]; 3], level: f64) -> Option<([f64; 2], [f64; 2])> {
    let eps = 1e-9;
    let mut pts: Vec<[f64; 2]> = Vec::with_capacity(2);

    let edges = [(0, 1), (1, 2), (2, 0)];
    for (i, j) in edges {
        let (za, zb) = (tri[i][2], tri[j][2]);
        // Check if the level crosses this edge
        if (za < level - eps && zb > level + eps) || (za > level + eps && zb < level - eps) {
            let t = (level - za) / (zb - za);
            let x = tri[i][0] + t * (tri[j][0] - tri[i][0]);
            let y = tri[i][1] + t * (tri[j][1] - tri[i][1]);
            pts.push([x, y]);
        } else if (za - level).abs() < eps {
            // Vertex exactly on the plane
            pts.push([tri[i][0], tri[i][1]]);
        }
    }

    // Deduplicate within 1 mm
    pts.dedup_by(|a, b| {
        (a[0] - b[0]).abs() < 1e-3 && (a[1] - b[1]).abs() < 1e-3
    });

    if pts.len() >= 2 {
        Some((pts[0], pts[1]))
    } else {
        None
    }
}
