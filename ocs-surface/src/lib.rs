use ocs_plugin_api::host::{
    BuiltinPlugin, CommandRequest, CommandStep, HostApi, HostNotification,
    InteractiveCommand,
};
use ocs_plugin_api::manifest::{ApiVersion, PluginManifest};
use ocs_plugin_api::ribbon::{CadModule, IconKind, ModuleEvent, RibbonGroup, RibbonItem, ToolDef};
use ocs_plugin_api::dialog::{DialogControl, DialogDef, DialogResponse, DialogValue};

use ocs_plugin_api::host::document::{
    EntityType,
    entities::{Face3D, LwPolyline, LwVertex, Text, TextHorizontalAlignment, TextVerticalAlignment},
    types::Vector3,
};


use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
use spade::handles::FixedVertexHandle;
use std::collections::HashMap;

// ── Manifest ──────────────────────────────────────────────────────────────────

static MANIFEST: PluginManifest = PluginManifest {
    id: "com.geocentroid.surface",
    name: "My Plugin",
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
            groups: vec![
                RibbonGroup {
                    title: "TIN",
                    tools: vec![
                        RibbonItem::LargeTool(ToolDef {
                            id: "TIN_BUILD_BTN",
                            label: "Build TIN",
                            icon: IconKind::Glyph("▲"),
                            event: ModuleEvent::Command("TIN_BUILD".to_string()),
                        }),
                        RibbonItem::LargeTool(ToolDef {
                            id: "TIN_CLEAR_BTN",
                            label: "Clear TIN",
                            icon: IconKind::Glyph("✕"),
                            event: ModuleEvent::Command("TIN_CLEAR".to_string()),
                        }),
                        RibbonItem::LargeTool(ToolDef {
                            id: "TIN_LAYERS_BTN",
                            label: "Scan Layers",
                            icon: IconKind::Glyph("⊞"),
                            event: ModuleEvent::Command("TIN_LAYERS".to_string()),
                        }),
                    ],
                },
                RibbonGroup {
                    title: "Contour",
                    tools: vec![
                        RibbonItem::LargeTool(ToolDef {
                            id: "TIN_CONTOUR_BTN",
                            label: "Contours",
                            icon: IconKind::Glyph("〰"),
                            event: ModuleEvent::Command("TIN_CONTOUR".to_string()),
                        }),
                    ],
                },
            ],
        }
    }
}

impl CadModule for SurfaceModule {
    fn id(&self) -> &'static str { "SURFACE_MODULE" }
    fn title(&self) -> &'static str { "My Plugin" }
    fn ribbon_groups(&self) -> &[RibbonGroup] { &self.groups }
}

// ── Plugin ────────────────────────────────────────────────────────────────────

pub struct SurfacePlugin;

impl BuiltinPlugin for SurfacePlugin {
    fn manifest(&self) -> &'static PluginManifest { &MANIFEST }
    fn ribbon(&self) -> Box<dyn CadModule> { Box::new(SurfaceModule::new()) }

    fn on_load(&mut self, host: &mut dyn HostApi) {
        let _ = host.run_command(CommandRequest::RunQuiet {
            line: "-LAYER;NEW;TIN;;".to_string(),
        });
        let _ = host.run_command(CommandRequest::RunQuiet {
            line: "-LAYER;COLOR;3;TIN;;".to_string(),
        });
        let _ = host.run_command(CommandRequest::RunQuiet {
            line: "-LAYER;NEW;TIN_CONTOUR_MINOR;;".to_string(),
        });
        let _ = host.run_command(CommandRequest::RunQuiet {
            line: "-LAYER;COLOR;8;TIN_CONTOUR_MINOR;;".to_string(),
        });
        let _ = host.run_command(CommandRequest::RunQuiet {
            line: "-LAYER;NEW;TIN_CONTOUR_MAJOR;;".to_string(),
        });
        let _ = host.run_command(CommandRequest::RunQuiet {
            line: "-LAYER;COLOR;2;TIN_CONTOUR_MAJOR;;".to_string(),
        });
        let _ = host.run_command(CommandRequest::RunQuiet {
            line: "-LAYER;NEW;TIN_CONTOUR_LABEL;;".to_string(),
        });
        let _ = host.run_command(CommandRequest::RunQuiet {
            line: "-LAYER;COLOR;7;TIN_CONTOUR_LABEL;;".to_string(),
        });
        host.push_info("My Plugin loaded — TIN_BUILD / TIN_CONTOUR / TIN_CLEAR");
    }

    fn on_notification(&mut self, _cmd_id: Option<u64>, _n: HostNotification) {}

    fn dispatch(&self, host: &mut dyn HostApi, cmd: &str) -> bool {
        match cmd {
            "TIN_BUILD"   => { cmd_tin_build(host);   true }
            "TIN_CONTOUR" => { cmd_tin_contour(host); true }
            "TIN_CLEAR"   => { cmd_tin_clear(host);   true }
            "TIN_LAYERS"  => { cmd_tin_layers(host);  true }
            _ => false,
        }
    }
}

ocs_plugin_api::export_plugin!(SurfacePlugin);

// ── TIN_BUILD — interactive with layer-selection dialog ──────────────────────
//
// Flow:
//   1. Scan document for all LWPOLYLINE / POLYLINE layers (potential boundaries).
//   2. Collect all 3D vertices from the document, tagged with their layer name.
//   3. Show a modal dialog:  Boundary Layer / Void Layer (optional) / Max Edge.
//   4. On OK: clip interior points to boundary polygon, exclude void polygons,
//      Delaunay-triangulate, write 3DFACEs on layer TIN.

fn cmd_tin_build(host: &mut dyn HostApi) {
    // ── Step 1: scan ALL entities to find polygon layers ─────────────────────
    // Query without a type filter — catches LWPOLYLINE, POLYLINE, POLYLINE3D
    // regardless of how OCS names them internally after import.
    let mut poly_layer_set: std::collections::HashSet<String> = std::collections::HashSet::new();
    let mut polys_by_layer: HashMap<String, Vec<Vec<[f64; 3]>>> = HashMap::new();
    let mut type_counts: HashMap<String, usize> = HashMap::new();

    {
        let mut off = 0u64;
        loop {
            let q = format!(r#"{{"limit":2000,"offset":{off}}}"#);
            let page = match host.query_entities(&q) { Ok(p) => p, Err(_) => break };
            for e in &page.entities {
                let tname = match e {
                    EntityType::Point(_)      => "POINT",
                    EntityType::Line(_)       => "LINE",
                    EntityType::LwPolyline(_) => "LWPOLYLINE",
                    EntityType::Polyline(_)   => "POLYLINE",
                    EntityType::Polyline3D(_) => "POLYLINE3D",
                    EntityType::Face3D(_)     => "3DFACE",
                    _                         => "OTHER",
                };
                *type_counts.entry(tname.to_string()).or_default() += 1;

                let (layer_opt, ring_opt): (Option<String>, Option<Vec<[f64;3]>>) = match e {
                    EntityType::LwPolyline(pl) if pl.vertices.len() >= 3 => {
                        let z = pl.elevation;
                        let ring = pl.vertices.iter()
                            .map(|v| [v.location.x, v.location.y, z]).collect();
                        (Some(pl.common.layer.clone()), Some(ring))
                    }
                    EntityType::Polyline(pl) if pl.vertices.len() >= 3 => {
                        let ring = pl.vertices.iter()
                            .map(|v| [v.location.x, v.location.y, v.location.z]).collect();
                        (Some(pl.common.layer.clone()), Some(ring))
                    }
                    EntityType::Polyline3D(pl) if pl.vertices.len() >= 3 => {
                        let ring = pl.vertices.iter()
                            .map(|v| [v.position.x, v.position.y, v.position.z]).collect();
                        (Some(pl.common.layer.clone()), Some(ring))
                    }
                    _ => (None, None),
                };
                if let (Some(layer), Some(ring)) = (layer_opt, ring_opt) {
                    if layer != "TIN" && layer != "TIN_CONTOUR" {
                        poly_layer_set.insert(layer.clone());
                        polys_by_layer.entry(layer).or_default().push(ring);
                    }
                }
            }
            match page.next_offset { Some(n) => off = n, None => break }
        }
    }

    // Report entity type counts to help debug
    let mut type_summary: Vec<String> = type_counts.iter()
        .map(|(k, v)| format!("{k}:{v}")).collect();
    type_summary.sort();
    host.push_info(&format!("TIN_BUILD entity scan: {}", type_summary.join(", ")));

    let mut poly_layers: Vec<String> = poly_layer_set.into_iter().collect();
    poly_layers.sort();

    if poly_layers.is_empty() {
        host.push_error(
            "TIN_BUILD: no polyline entities found. \
             The document needs LWPOLYLINE or POLYLINE entities to define the TIN boundary.",
        );
        return;
    }

    host.push_info(&format!(
        "TIN_BUILD: found {} LWPOLYLINE layer(s): {}",
        poly_layers.len(),
        poly_layers.join(", ")
    ));

    // ── Step 2: collect all 3D survey vertices (tagged by layer) ─────────────
    let all_pts = collect_all_3d_points(host);
    host.push_info(&format!("TIN_BUILD: {} unique 3D vertices across all layers", all_pts.len()));

    // ── Step 3: collect raw breakline segments (LINE/LWPOLYLINE/POLYLINE) ─────
    let breaklines = collect_breaklines(host);
    host.push_info(&format!("TIN_BUILD: {} breakline segments", breaklines.len()));

    // ── Step 4: launch interactive command with dialog ────────────────────────
    let cmd = TinBuildCommand {
        poly_layers,
        polys_by_layer,
        all_pts,
        breaklines,
    };
    host.start_interactive(Box::new(cmd));
}

// ── TinBuildCommand ───────────────────────────────────────────────────────────

struct TinBuildCommand {
    poly_layers: Vec<String>,
    polys_by_layer: HashMap<String, Vec<Vec<[f64; 3]>>>,
    all_pts: Vec<([f64; 3], String)>,
    breaklines: Vec<Vec<[f64; 3]>>, // raw polyline segments for CDT constraints
}

impl InteractiveCommand for TinBuildCommand {
    fn prompt(&self) -> String {
        "Select options in dialog, then click Build TIN".to_string()
    }

    fn on_point(&mut self, _pt: [f64; 3]) -> CommandStep {
        CommandStep::Done
    }

    fn modal_dialog(&self) -> Option<DialogDef> {
        let mut void_options = vec!["(none)".to_string()];
        void_options.extend(self.poly_layers.clone());

        let mut boundary_options = vec!["(entire file — no boundary)".to_string()];
        boundary_options.extend(self.poly_layers.clone());

        Some(
            DialogDef::new("Build TIN Surface")
                .with_control(DialogControl::Choice {
                    id: "poly_layer".to_string(),
                    label: "Boundary Layer".to_string(),
                    options: boundary_options,
                    default_index: 0,
                })
                .with_control(DialogControl::Choice {
                    id: "void_layer".to_string(),
                    label: "Void Layer (holes)".to_string(),
                    options: void_options,
                    default_index: 0,
                })
                .with_control(DialogControl::Number {
                    id: "max_edge".to_string(),
                    label: "Max Edge Length m (0 = unlimited)".to_string(),
                    default: 5.0,
                    min: Some(0.0),
                    max: None,
                    step: Some(1.0),
                })
                .with_control(DialogControl::FilePicker {
                    id: "landxml_path".to_string(),
                    label: "Export LandXML (Civil 3D)".to_string(),
                    default_path: String::new(),
                    filter_name: "LandXML".to_string(),
                    extensions: vec!["xml".to_string()],
                    save: true,
                })
                .submit_label("Build TIN"),
        )
    }

    fn on_dialog_response(&mut self, response: DialogResponse) -> CommandStep {
        let values = match response {
            DialogResponse::Cancelled => return CommandStep::Cancel,
            DialogResponse::Submitted(v) => v,
        };

        // ── Parse dialog values ───────────────────────────────────────────────
        let poly_layer_choice = match values.get("poly_layer") {
            Some(DialogValue::Choice { index, text }) => (*index, text.clone()),
            _ => (0, String::new()),
        };
        let entire_file = poly_layer_choice.0 == 0; // index 0 = "entire file"
        let poly_layer = poly_layer_choice.1;

        let void_layer_opt: Option<String> = match values.get("void_layer") {
            Some(DialogValue::Choice { index, text }) if *index > 0 => Some(text.clone()),
            _ => None,
        };

        let max_edge: Option<f64> = match values.get("max_edge") {
            Some(DialogValue::Number(v)) if *v > 0.0 => Some(*v),
            _ => None,
        };

        let landxml_path: Option<String> = match values.get("landxml_path") {
            Some(DialogValue::FilePath(p)) if !p.is_empty() => Some(p.clone()),
            _ => None,
        };

        // ── Get boundary / void rings ─────────────────────────────────────────
        let boundary_rings: Vec<Vec<[f64; 3]>> = if entire_file {
            vec![] // no boundary clipping
        } else {
            self.polys_by_layer.get(&poly_layer)
                .cloned()
                .unwrap_or_default()
        };

        let void_rings: Vec<Vec<[f64; 3]>> = void_layer_opt
            .as_deref()
            .and_then(|l| self.polys_by_layer.get(l))
            .cloned()
            .unwrap_or_default();

        if !entire_file && boundary_rings.is_empty() {
            return CommandStep::Cancel;
        }

        // ── CDT triangulation ─────────────────────────────────────────────────
        type Cdt = ConstrainedDelaunayTriangulation<Point2<f64>>;
        let mut cdt = Cdt::new();

        // XY key (1mm grid) → (FixedVertexHandle, z)
        let mut xy_map: HashMap<(i64, i64), (FixedVertexHandle, f64)> = HashMap::new();

        let gk = |x: f64, y: f64| -> (i64, i64) {
            ((x * 1000.0).round() as i64, (y * 1000.0).round() as i64)
        };

        // Helper: insert point into CDT, deduplicated by 1mm XY grid
        let mut ins_pt = |cdt: &mut Cdt,
                          map: &mut HashMap<(i64,i64),(FixedVertexHandle,f64)>,
                          p: [f64; 3]| -> Option<FixedVertexHandle>
        {
            let k = gk(p[0], p[1]);
            if let Some(&(h, _)) = map.get(&k) { return Some(h); }
            match cdt.insert(Point2::new(p[0], p[1])) {
                Ok(fh) => { map.insert(k, (fh, p[2])); Some(fh) }
                Err(_) => None,
            }
        };

        // Exclude boundary/void/TIN layers from survey points
        let exclude_layers: std::collections::HashSet<String> = {
            let mut ex = std::collections::HashSet::new();
            ex.insert("TIN".to_string()); ex.insert("TIN_CONTOUR".to_string());
            if !entire_file { ex.insert(poly_layer.clone()); }
            if let Some(ref vl) = void_layer_opt { ex.insert(vl.clone()); }
            ex
        };

        // Insert all survey points
        for (pt, layer) in &self.all_pts {
            if !exclude_layers.contains(layer) {
                ins_pt(&mut cdt, &mut xy_map, *pt);
            }
        }

        // Insert ring vertices + constrained edges
        let insert_ring = |cdt: &mut Cdt,
                           map: &mut HashMap<(i64,i64),(FixedVertexHandle,f64)>,
                           ins: &mut dyn FnMut(&mut Cdt, &mut HashMap<(i64,i64),(FixedVertexHandle,f64)>, [f64;3]) -> Option<FixedVertexHandle>,
                           ring: &[[f64;3]]| {
            let n = ring.len();
            if n < 3 { return; }
            let mut handles: Vec<FixedVertexHandle> = Vec::with_capacity(n);
            for &p in ring {
                if let Some(h) = ins(cdt, map, p) { handles.push(h); }
            }
            let m = handles.len();
            for i in 0..m {
                let a = handles[i]; let b = handles[(i+1) % m];
                if a != b { cdt.add_constraint_and_split(a, b, |p| p); }
            }
        };

        for ring in &boundary_rings {
            insert_ring(&mut cdt, &mut xy_map, &mut ins_pt, ring);
        }
        for ring in &void_rings {
            insert_ring(&mut cdt, &mut xy_map, &mut ins_pt, ring);
        }

        // Insert breakline segments + constrained edges
        for bl in &self.breaklines {
            if bl.len() < 2 { continue; }
            let mut handles: Vec<FixedVertexHandle> = Vec::with_capacity(bl.len());
            for &p in bl {
                if let Some(h) = ins_pt(&mut cdt, &mut xy_map, p) { handles.push(h); }
            }
            for w in handles.windows(2) {
                if w[0] != w[1] { cdt.add_constraint_and_split(w[0], w[1], |p| p); }
            }
        }

        // Register Z for any Steiner points inserted by add_constraint_and_split
        {
            let known_pts: Vec<((i64, i64), f64)> = xy_map.iter()
                .map(|(&k, &(_, z))| (k, z))
                .collect();
            let mut new_entries: Vec<((i64, i64), (FixedVertexHandle, f64))> = Vec::new();
            for v in cdt.vertices() {
                let pos = v.position();
                let k = gk(pos.x, pos.y);
                if !xy_map.contains_key(&k) {
                    let z = known_pts.iter()
                        .map(|&((kx, ky), z)| {
                            let dx = kx as f64 / 1000.0 - pos.x;
                            let dy = ky as f64 / 1000.0 - pos.y;
                            (dx * dx + dy * dy, z)
                        })
                        .min_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal))
                        .map(|(_, z)| z)
                        .unwrap_or(0.0);
                    new_entries.push((k, (v.fix(), z)));
                }
            }
            for (k, entry) in new_entries {
                xy_map.insert(k, entry);
            }
        }

        // ── Build Face3D entities from CDT inner faces ────────────────────────
        let mut tin_pts: Vec<[f64; 3]> = Vec::new();
        let mut tin_tris: Vec<[usize; 3]> = Vec::new();
        let mut faces: Vec<EntityType> = Vec::new();

        for face in cdt.inner_faces() {
            let verts = face.vertices();
            let pps: Vec<_> = verts.iter().map(|v| {
                let pos = v.position();
                let k = gk(pos.x, pos.y);
                let z = xy_map.get(&k).map(|&(_, z)| z).unwrap_or(0.0);
                [pos.x, pos.y, z]
            }).collect();
            let (p0, p1, p2) = (pps[0], pps[1], pps[2]);

            // Filter: centroid must be inside boundary and outside void
            let cx = (p0[0] + p1[0] + p2[0]) / 3.0;
            let cy = (p0[1] + p1[1] + p2[1]) / 3.0;
            let c2 = [cx, cy];
            let in_boundary = entire_file
                || boundary_rings.iter().any(|r| point_in_ring(c2, r));
            if !in_boundary || void_rings.iter().any(|r| point_in_ring(c2, r)) {
                continue;
            }

            // Max edge filter
            if let Some(me) = max_edge {
                if dist2d(p0, p1) > me || dist2d(p1, p2) > me || dist2d(p2, p0) > me {
                    continue;
                }
            }

            // Collect for LandXML
            let base = tin_pts.len();
            tin_pts.push(p0); tin_pts.push(p1); tin_pts.push(p2);
            tin_tris.push([base, base + 1, base + 2]);

            let mut face_e = Face3D::triangle(
                Vector3::new(p0[0], p0[1], p0[2]),
                Vector3::new(p1[0], p1[1], p1[2]),
                Vector3::new(p2[0], p2[1], p2[2]),
            );
            face_e.common.layer = "TIN".to_string();
            faces.push(EntityType::Face3D(face_e));
        }

        // ── LandXML export ────────────────────────────────────────────────────
        if let Some(path) = landxml_path {
            let _ = write_landxml(&path, &tin_pts, &tin_tris, "DTM");
        }

        if faces.is_empty() {
            CommandStep::Cancel
        } else {
            CommandStep::CommitManyAndEnd(faces)
        }
    }
}

// ── TIN_LAYERS ────────────────────────────────────────────────────────────────
// Diagnostic: scan all entities and report entity types + layers found.

fn cmd_tin_layers(host: &mut dyn HostApi) {
    let mut type_counts: HashMap<String, usize> = HashMap::new();
    let mut layer_counts: HashMap<String, usize> = HashMap::new();

    let mut off = 0u64;
    loop {
        let q = format!(r#"{{"limit":2000,"offset":{off}}}"#);
        let page = match host.query_entities(&q) { Ok(p) => p, Err(_) => break };
        for e in &page.entities {
            let (tname, layer) = match e {
                EntityType::Point(p)      => ("POINT",     p.common.layer.clone()),
                EntityType::Line(l)       => ("LINE",      l.common.layer.clone()),
                EntityType::LwPolyline(p) => ("LWPOLYLINE",p.common.layer.clone()),
                EntityType::Polyline(p)   => ("POLYLINE",  p.common.layer.clone()),
                EntityType::Polyline3D(p) => ("POLYLINE3D",p.common.layer.clone()),
                EntityType::Face3D(f)     => ("3DFACE",    f.common.layer.clone()),
                _                         => ("OTHER",     "?".to_string()),
            };
            *type_counts.entry(tname.to_string()).or_default() += 1;
            *layer_counts.entry(layer).or_default() += 1;
        }
        match page.next_offset { Some(n) => off = n, None => break }
    }

    host.push_info("── TIN_LAYERS scan ──────────────────────");
    let mut types: Vec<_> = type_counts.iter().collect();
    types.sort();
    for (t, n) in &types {
        host.push_info(&format!("  {t}: {n}"));
    }
    host.push_info("── Layers ──────────────────────────────");
    let mut layers: Vec<_> = layer_counts.iter().collect();
    layers.sort_by(|a, b| b.1.cmp(a.1));
    for (l, n) in &layers {
        host.push_info(&format!("  {l}: {n}"));
    }
}

// ── TIN_CONTOUR ───────────────────────────────────────────────────────────────

fn cmd_tin_contour(host: &mut dyn HostApi) {
    let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
    let mut z_min = f64::MAX;
    let mut z_max = f64::MIN;

    let mut off = 0u64;
    loop {
        let q = format!(r#"{{"type":"3DFACE","layer":"TIN","limit":5000,"offset":{off}}}"#);
        let page = match host.query_entities(&q) { Ok(p) => p, Err(_) => break };
        for e in &page.entities {
            if let EntityType::Face3D(f) = e {
                let v0 = [f.first_corner.x,  f.first_corner.y,  f.first_corner.z];
                let v1 = [f.second_corner.x, f.second_corner.y, f.second_corner.z];
                let v2 = [f.third_corner.x,  f.third_corner.y,  f.third_corner.z];
                for v in [v0, v1, v2] { z_min = z_min.min(v[2]); z_max = z_max.max(v[2]); }
                tris.push([v0, v1, v2]);
            }
        }
        match page.next_offset { Some(n) => off = n, None => break }
    }

    if tris.is_empty() {
        host.push_error("TIN_CONTOUR: no 3DFACE entities on TIN layer. Run TIN_BUILD first.");
        return;
    }

    host.push_info(&format!("TIN_CONTOUR: {} triangles, Z {z_min:.3}–{z_max:.3}", tris.len()));
    host.start_interactive(Box::new(TinContourCommand { tris, z_min, z_max }));
}

struct TinContourCommand {
    tris: Vec<[[f64; 3]; 3]>,
    z_min: f64,
    z_max: f64,
}

impl InteractiveCommand for TinContourCommand {
    fn prompt(&self) -> String { "Set contour options in dialog".to_string() }
    fn on_point(&mut self, _pt: [f64; 3]) -> CommandStep { CommandStep::Done }

    fn modal_dialog(&self) -> Option<DialogDef> {
        Some(DialogDef::new("Generate Contours")
            .with_control(DialogControl::Number {
                id: "minor_interval".to_string(),
                label: format!("Minor contour interval m  (Z {:.2}–{:.2})", self.z_min, self.z_max),
                default: 0.25, min: Some(0.001), max: None, step: Some(0.25),
            })
            .with_control(DialogControl::Number {
                id: "major_every".to_string(),
                label: "Major every N minor contours".to_string(),
                default: 5.0, min: Some(1.0), max: None, step: Some(1.0),
            })
            .with_control(DialogControl::Number {
                id: "label_every".to_string(),
                label: "Label every m along major contours (0 = none)".to_string(),
                default: 10.0, min: Some(0.0), max: None, step: Some(5.0),
            })
            .with_control(DialogControl::Choice {
                id: "label_pos".to_string(),
                label: "Label position".to_string(),
                options: vec![
                    "Above contour".to_string(),
                    "On contour (trim line)".to_string(),
                    "Below contour".to_string(),
                ],
                default_index: 0,
            })
            .with_control(DialogControl::Number {
                id: "text_height".to_string(),
                label: "Label text height m".to_string(),
                default: 0.3, min: Some(0.01), max: None, step: Some(0.1),
            })
            .with_control(DialogControl::Number {
                id: "smooth_iter".to_string(),
                label: "Smooth passes (Chaikin, 0 = off)".to_string(),
                default: 2.0, min: Some(0.0), max: Some(5.0), step: Some(1.0),
            })
            .with_control(DialogControl::Number {
                id: "simplify_tol".to_string(),
                label: "Simplify tolerance m (keeps turns only, 0 = off)".to_string(),
                default: 0.05, min: Some(0.0), max: None, step: Some(0.01),
            })
            .submit_label("Generate Contours"))
    }

    fn on_dialog_response(&mut self, response: DialogResponse) -> CommandStep {
        let values = match response {
            DialogResponse::Cancelled => return CommandStep::Cancel,
            DialogResponse::Submitted(v) => v,
        };

        let minor = match values.get("minor_interval") {
            Some(DialogValue::Number(v)) if *v > 0.0 => *v,
            _ => 0.25,
        };
        let major_every = match values.get("major_every") {
            Some(DialogValue::Number(v)) if *v >= 1.0 => v.round() as usize,
            _ => 5,
        };
        let label_every = match values.get("label_every") {
            Some(DialogValue::Number(v)) if *v > 0.0 => Some(*v),
            _ => None,
        };
        // 0 = above, 1 = on contour (trim), 2 = below
        let label_pos = match values.get("label_pos") {
            Some(DialogValue::Choice { index, .. }) => *index,
            _ => 0,
        };
        let text_height = match values.get("text_height") {
            Some(DialogValue::Number(v)) if *v > 0.0 => *v,
            _ => 0.3,
        };
        let smooth_iter = match values.get("smooth_iter") {
            Some(DialogValue::Number(v)) if *v >= 1.0 => v.round() as usize,
            _ => 0,
        };
        let simplify_tol = match values.get("simplify_tol") {
            Some(DialogValue::Number(v)) if *v > 0.0 => *v,
            _ => 0.0,
        };

        let eps = 1e-9;
        let first_level = (self.z_min / minor).ceil() * minor;
        let last_level  = (self.z_max / minor).floor() * minor;
        if first_level > last_level + eps { return CommandStep::Cancel; }

        let mut entities: Vec<EntityType> = Vec::new();
        let mut level_idx = 0usize;
        let mut level = first_level;

        while level <= last_level + eps {
            let is_major = level_idx % major_every == 0;
            let layer = if is_major { "TIN_CONTOUR_MAJOR" } else { "TIN_CONTOUR_MINOR" };

            let mut segs: Vec<([f64; 2], [f64; 2])> = Vec::new();
            for tri in &self.tris {
                if let Some((a, b)) = slice_triangle(tri, level) { segs.push((a, b)); }
            }

            if !segs.is_empty() {
                let chains = chain_segments(segs);
                for raw_chain in &chains {
                    if raw_chain.len() < 2 { continue; }
                    let smoothed = if smooth_iter > 0 {
                        smooth_chain(raw_chain, smooth_iter)
                    } else {
                        raw_chain.clone()
                    };
                    let chain_owned = if simplify_tol > 0.0 {
                        simplify_chain(&smoothed, simplify_tol)
                    } else {
                        smoothed
                    };
                    let chain = &chain_owned;

                    if is_major && label_every.is_some() {
                        let every = label_every.unwrap();
                        let (texts, gaps) = build_contour_labels(chain, level, every, text_height, label_pos);

                        if label_pos == 1 && !gaps.is_empty() {
                            // On contour: split polyline at label gaps
                            for sub in split_chain_at_gaps(chain, &gaps) {
                                if sub.len() < 2 { continue; }
                                let mut pl = LwPolyline::new();
                                pl.common.layer = layer.to_string();
                                pl.elevation = level;
                                pl.vertices = sub.iter().map(|p| LwVertex::from_coords(p[0], p[1])).collect();
                                entities.push(EntityType::LwPolyline(pl));
                            }
                        } else {
                            let mut pl = LwPolyline::new();
                            pl.common.layer = layer.to_string();
                            pl.elevation = level;
                            pl.vertices = chain.iter().map(|p| LwVertex::from_coords(p[0], p[1])).collect();
                            entities.push(EntityType::LwPolyline(pl));
                        }

                        for txt in texts { entities.push(EntityType::Text(txt)); }
                    } else {
                        let mut pl = LwPolyline::new();
                        pl.common.layer = layer.to_string();
                        pl.elevation = level;
                        pl.vertices = chain.iter().map(|p| LwVertex::from_coords(p[0], p[1])).collect();
                        entities.push(EntityType::LwPolyline(pl));
                    }
                }
            }

            level += minor;
            level_idx += 1;
        }

        if entities.is_empty() { CommandStep::Cancel } else { CommandStep::CommitManyAndEnd(entities) }
    }
}

// ── TIN_CLEAR ─────────────────────────────────────────────────────────────────

fn cmd_tin_clear(host: &mut dyn HostApi) {
    host.begin_undo_group("TIN_CLEAR");
    let _ = host.run_command(CommandRequest::RunQuiet {
        line: "-LAYER;SET;0;;".to_string(),
    });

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

/// Collect all 3D vertices from the document, returning (xyz, layer_name).
/// LINE endpoints are always included (no Z filter) since survey breaklines
/// may carry real Z values that differ from zero.
fn collect_all_3d_points(host: &mut dyn HostApi) -> Vec<([f64; 3], String)> {
    let mut pts: Vec<([f64; 3], String)> = Vec::new();

    query_all(host, "POINT", &mut |e| {
        if let EntityType::Point(p) = e {
            pts.push(([p.location.x, p.location.y, p.location.z], p.common.layer.clone()));
        }
    });

    // Include ALL LINE endpoints — survey breaklines carry Z data even when
    // the DXF looks flat in plan view (Z can legitimately be 0 on flat sites).
    query_all(host, "LINE", &mut |e| {
        if let EntityType::Line(l) = e {
            let layer = l.common.layer.clone();
            pts.push(([l.start.x, l.start.y, l.start.z], layer.clone()));
            pts.push(([l.end.x,   l.end.y,   l.end.z],   layer.clone()));
            // Densify long line segments to constrain the mesh (approximate CDT)
            densify_segment(l.start.x, l.start.y, l.start.z,
                            l.end.x,   l.end.y,   l.end.z,
                            0.5, &layer, &mut pts);
        }
    });

    query_all(host, "LWPOLYLINE", &mut |e| {
        if let EntityType::LwPolyline(pl) = e {
            let z = pl.elevation;
            let layer = pl.common.layer.clone();
            let verts: Vec<_> = pl.vertices.iter()
                .map(|v| [v.location.x, v.location.y, z])
                .collect();
            for w in verts.windows(2) {
                pts.push((w[0], layer.clone()));
                densify_segment(w[0][0], w[0][1], w[0][2],
                                w[1][0], w[1][1], w[1][2],
                                0.5, &layer, &mut pts);
            }
            if let Some(last) = verts.last() { pts.push((*last, layer)); }
        }
    });

    query_all(host, "POLYLINE", &mut |e| {
        let (layer, verts): (String, Vec<[f64; 3]>) = match e {
            EntityType::Polyline(pl) => (
                pl.common.layer.clone(),
                pl.vertices.iter().map(|v| [v.location.x, v.location.y, v.location.z]).collect(),
            ),
            EntityType::Polyline3D(pl) => (
                pl.common.layer.clone(),
                pl.vertices.iter().map(|v| [v.position.x, v.position.y, v.position.z]).collect(),
            ),
            _ => return,
        };
        for w in verts.windows(2) {
            pts.push((w[0], layer.clone()));
            densify_segment(w[0][0], w[0][1], w[0][2],
                            w[1][0], w[1][1], w[1][2],
                            0.5, &layer, &mut pts);
        }
        if let Some(last) = verts.last() { pts.push((*last, layer)); }
    });

    query_all(host, "3DFACE", &mut |e| {
        if let EntityType::Face3D(f) = e {
            let layer = f.common.layer.clone();
            pts.push(([f.first_corner.x,  f.first_corner.y,  f.first_corner.z], layer.clone()));
            pts.push(([f.second_corner.x, f.second_corner.y, f.second_corner.z], layer.clone()));
            pts.push(([f.third_corner.x,  f.third_corner.y,  f.third_corner.z], layer.clone()));
        }
    });

    // Deduplicate XY to 1 mm grid
    let mut seen: std::collections::HashSet<(i64, i64)> = std::collections::HashSet::new();
    pts.retain(|(p, _)| {
        let key = ((p[0] * 1000.0).round() as i64, (p[1] * 1000.0).round() as i64);
        seen.insert(key)
    });
    pts
}

/// Collect raw breakline segments (LINE/LWPOLYLINE/POLYLINE) for CDT constraints.
fn collect_breaklines(host: &mut dyn HostApi) -> Vec<Vec<[f64; 3]>> {
    let mut blines: Vec<Vec<[f64; 3]>> = Vec::new();

    query_all(host, "LINE", &mut |e| {
        if let EntityType::Line(l) = e {
            blines.push(vec![
                [l.start.x, l.start.y, l.start.z],
                [l.end.x,   l.end.y,   l.end.z],
            ]);
        }
    });

    query_all(host, "LWPOLYLINE", &mut |e| {
        if let EntityType::LwPolyline(pl) = e {
            let z = pl.elevation;
            let pts: Vec<[f64; 3]> = pl.vertices.iter()
                .map(|v| [v.location.x, v.location.y, z])
                .collect();
            if pts.len() >= 2 { blines.push(pts); }
        }
    });

    query_all(host, "POLYLINE", &mut |e| {
        let pts: Vec<[f64; 3]> = match e {
            EntityType::Polyline(pl) =>
                pl.vertices.iter().map(|v| [v.location.x, v.location.y, v.location.z]).collect(),
            EntityType::Polyline3D(pl) =>
                pl.vertices.iter().map(|v| [v.position.x, v.position.y, v.position.z]).collect(),
            _ => return,
        };
        if pts.len() >= 2 { blines.push(pts); }
    });

    // OCS reports 3D polylines as POLYLINE3D — query explicitly since "POLYLINE"
    // type filter may not match POLYLINE3D entities in all OCS versions.
    query_all(host, "POLYLINE3D", &mut |e| {
        if let EntityType::Polyline3D(pl) = e {
            let pts: Vec<[f64; 3]> = pl.vertices.iter()
                .map(|v| [v.position.x, v.position.y, v.position.z])
                .collect();
            if pts.len() >= 2 { blines.push(pts); }
        }
    });

    blines
}

/// Add intermediate points along a segment at `step` metre intervals.
fn densify_segment(x0: f64, y0: f64, z0: f64,
                   x1: f64, y1: f64, z1: f64,
                   step: f64,
                   layer: &str,
                   pts: &mut Vec<([f64; 3], String)>) {
    let dx = x1 - x0;
    let dy = y1 - y0;
    let len = (dx * dx + dy * dy).sqrt();
    if len < step * 2.0 { return; }
    let n = (len / step).floor() as usize;
    for i in 1..n {
        let t = i as f64 / n as f64;
        pts.push(([x0 + t * dx, y0 + t * dy, z0 + t * (z1 - z0)], layer.to_string()));
    }
}

/// Paginate through all entities of `type_name`.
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

/// Chaikin corner-cutting: each iteration doubles vertex count and smooths corners.
/// Keeps start/end for open chains; closes loop for closed ones.
fn smooth_chain(pts: &[[f64; 2]], iterations: usize) -> Vec<[f64; 2]> {
    if pts.len() < 3 { return pts.to_vec(); }
    let mut v = pts.to_vec();

    for _ in 0..iterations {
        let n = v.len();
        let closed = n >= 2 && {
            let (f, l) = (v[0], v[n-1]);
            (f[0]-l[0]).hypot(f[1]-l[1]) < 1e-6
        };

        if closed {
            let m = n - 1; // unique points (last == first removed)
            let mut w: Vec<[f64;2]> = Vec::with_capacity(m * 2 + 1);
            for i in 0..m {
                let a = v[i]; let b = v[(i+1) % m];
                w.push([a[0]*0.75+b[0]*0.25, a[1]*0.75+b[1]*0.25]);
                w.push([a[0]*0.25+b[0]*0.75, a[1]*0.25+b[1]*0.75]);
            }
            let first = w[0];
            w.push(first);
            v = w;
        } else {
            let mut w: Vec<[f64;2]> = Vec::with_capacity((n-1)*2 + 2);
            w.push(v[0]); // keep start endpoint
            for i in 0..n-1 {
                let a = v[i]; let b = v[i+1];
                w.push([a[0]*0.75+b[0]*0.25, a[1]*0.75+b[1]*0.25]);
                w.push([a[0]*0.25+b[0]*0.75, a[1]*0.25+b[1]*0.75]);
            }
            w.push(v[n-1]); // keep end endpoint
            v = w;
        }
    }

    v
}

/// Douglas-Peucker recursive simplification (open chain).
fn dp_simplify(pts: &[[f64; 2]], tol: f64) -> Vec<[f64; 2]> {
    let n = pts.len();
    if n <= 2 { return pts.to_vec(); }
    let (ax, ay) = (pts[0][0], pts[0][1]);
    let (bx, by) = (pts[n-1][0], pts[n-1][1]);
    let dx = bx - ax; let dy = by - ay;
    let line_len = (dx*dx + dy*dy).sqrt();
    let mut max_dist = 0.0_f64;
    let mut max_idx = 1;
    for (i, p) in pts[1..n-1].iter().enumerate() {
        let d = if line_len < 1e-10 {
            (p[0]-ax).hypot(p[1]-ay)
        } else {
            ((dy*(p[0]-ax) - dx*(p[1]-ay)) / line_len).abs()
        };
        if d > max_dist { max_dist = d; max_idx = i + 1; }
    }
    if max_dist > tol {
        let mut left = dp_simplify(&pts[..=max_idx], tol);
        let right = dp_simplify(&pts[max_idx..], tol);
        left.pop();
        left.extend_from_slice(&right);
        left
    } else {
        vec![pts[0], pts[n-1]]
    }
}

/// Simplify a chain (open or closed) using Douglas-Peucker.
fn simplify_chain(pts: &[[f64; 2]], tol: f64) -> Vec<[f64; 2]> {
    let n = pts.len();
    if n <= 2 || tol <= 0.0 { return pts.to_vec(); }
    let closed = (pts[0][0]-pts[n-1][0]).hypot(pts[0][1]-pts[n-1][1]) < 1e-6;
    if closed && n > 3 {
        // Strip the closing duplicate, simplify as open, re-close
        let mut result = dp_simplify(&pts[..n-1], tol);
        if result.len() >= 2 { let first = result[0]; result.push(first); }
        result
    } else {
        dp_simplify(pts, tol)
    }
}

/// Stitch a flat list of unordered contour segments into continuous polyline chains.
fn chain_segments(segs: Vec<([f64; 2], [f64; 2])>) -> Vec<Vec<[f64; 2]>> {
    type Key = (i64, i64);
    let qk = |p: [f64; 2]| -> Key {
        ((p[0] * 1000.0).round() as i64, (p[1] * 1000.0).round() as i64)
    };

    let n = segs.len();
    let mut adj: HashMap<Key, Vec<usize>> = HashMap::new();
    for (i, (a, b)) in segs.iter().enumerate() {
        adj.entry(qk(*a)).or_default().push(i);
        adj.entry(qk(*b)).or_default().push(i);
    }

    let mut used = vec![false; n];
    let mut chains: Vec<Vec<[f64; 2]>> = Vec::new();

    loop {
        // Prefer starting from an open end (degree-1 endpoint)
        let start = (0..n)
            .find(|&i| {
                if used[i] { return false; }
                let (a, b) = segs[i];
                let da = adj[&qk(a)].iter().filter(|&&j| !used[j]).count();
                let db = adj[&qk(b)].iter().filter(|&&j| !used[j]).count();
                da == 1 || db == 1
            })
            .or_else(|| (0..n).find(|&i| !used[i]));

        let start = match start { Some(s) => s, None => break };
        used[start] = true;

        let (sa, sb) = segs[start];
        // After marking used[start]=true, degree-0 endpoint is the free end
        let da = adj[&qk(sa)].iter().filter(|&&j| !used[j]).count();
        let db = adj[&qk(sb)].iter().filter(|&&j| !used[j]).count();
        let (head, mut tail) = if da == 0 && db > 0 {
            (sa, sb)
        } else if db == 0 && da > 0 {
            (sb, sa)
        } else {
            (sa, sb) // isolated segment or closed loop — either direction is fine
        };

        let head_key = qk(head);
        let mut chain = vec![head, tail];

        loop {
            let key = qk(tail);
            let next_j = adj.get(&key)
                .and_then(|v| v.iter().find(|&&j| !used[j]))
                .copied();
            match next_j {
                None => break,
                Some(j) => {
                    used[j] = true;
                    let (ja, jb) = segs[j];
                    let next_pt = if qk(ja) == key { jb } else { ja };
                    if qk(next_pt) == head_key {
                        chain.push(head); // close the loop
                        break;
                    }
                    chain.push(next_pt);
                    tail = next_pt;
                }
            }
        }

        if chain.len() >= 2 { chains.push(chain); }
    }

    chains
}

/// Build contour TEXT labels and (for "on contour") gap intervals.
/// `label_pos`: 0 = above, 1 = on contour (trim), 2 = below.
/// Returns (texts, gaps) where gaps is sorted Vec<(start_dist, end_dist)>.
fn build_contour_labels(
    chain: &[[f64; 2]], z: f64, every: f64, height: f64, label_pos: usize,
) -> (Vec<Text>, Vec<(f64, f64)>) {
    let label = format!("{:.2}", z);
    // Gap half-width: approx text width / 2 + small margin
    let gap_half = label.len() as f64 * 0.6 * height / 2.0 + height * 0.25;
    // Perpendicular offset for above/below
    let perp_offset = match label_pos {
        0 =>  height * 0.7,
        2 => -height * 0.7,
        _ => 0.0,
    };

    let mut texts: Vec<Text> = Vec::new();
    let mut gaps:  Vec<(f64, f64)> = Vec::new();
    let mut next = every / 2.0;
    let mut acc  = 0.0_f64;

    for w in chain.windows(2) {
        let ax = w[0][0]; let ay = w[0][1];
        let bx = w[1][0]; let by = w[1][1];
        let dx = bx - ax; let dy = by - ay;
        let seg_len = (dx * dx + dy * dy).sqrt();
        if seg_len < 1e-9 { continue; }

        while next < acc + seg_len {
            let t = (next - acc) / seg_len;
            let cx = ax + t * dx;
            let cy = ay + t * dy;

            // Unit tangent and left-perpendicular
            let tx = dx / seg_len; let ty = dy / seg_len;
            let px = -ty;          let py =  tx;

            let lx = cx + px * perp_offset;
            let ly = cy + py * perp_offset;

            let mut angle = ty.atan2(tx);
            if angle > std::f64::consts::FRAC_PI_2 || angle < -std::f64::consts::FRAC_PI_2 {
                angle += std::f64::consts::PI;
            }

            let mut txt = Text::with_value(label.clone(), Vector3::new(lx, ly, z));
            txt.height = height;
            txt.rotation = angle;
            txt.horizontal_alignment = TextHorizontalAlignment::Center;
            txt.vertical_alignment = TextVerticalAlignment::Middle;
            txt.alignment_point = Some(Vector3::new(lx, ly, z));
            txt.common.layer = "TIN_CONTOUR_LABEL".to_string();
            texts.push(txt);

            if label_pos == 1 {
                gaps.push((next - gap_half, next + gap_half));
            }

            next += every;
        }

        acc += seg_len;
    }

    (texts, gaps)
}

/// Split a chain into sub-chains with gaps removed at specified distance intervals.
/// `gaps` must be sorted by start distance and non-overlapping.
fn split_chain_at_gaps(chain: &[[f64; 2]], gaps: &[(f64, f64)]) -> Vec<Vec<[f64; 2]>> {
    if gaps.is_empty() { return vec![chain.to_vec()]; }

    let mut subchains: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut current: Vec<[f64; 2]> = vec![chain[0]];
    let mut acc = 0.0_f64;
    let mut g = 0usize;
    let mut in_gap = false;

    for w in chain.windows(2) {
        let ax = w[0][0]; let ay = w[0][1];
        let bx = w[1][0]; let by = w[1][1];
        let dx = bx - ax; let dy = by - ay;
        let seg_len = (dx * dx + dy * dy).sqrt();
        if seg_len < 1e-9 { acc += seg_len; continue; }
        let seg_end = acc + seg_len;

        loop {
            if g >= gaps.len() {
                if !in_gap { current.push([bx, by]); }
                break;
            }
            let (gs, ge) = gaps[g];

            if in_gap {
                if ge <= seg_end {
                    // Gap ends within this segment
                    let t = (ge - acc) / seg_len;
                    current.push([ax + t * dx, ay + t * dy]);
                    in_gap = false;
                    g += 1;
                    // May have another gap starting in same segment
                } else {
                    break; // still in gap past segment end
                }
            } else {
                if gs >= seg_end {
                    // Next gap is after this segment
                    current.push([bx, by]);
                    break;
                }
                // Gap starts within (or at) this segment
                if gs > acc {
                    let t = (gs - acc) / seg_len;
                    current.push([ax + t * dx, ay + t * dy]);
                }
                if current.len() >= 2 {
                    subchains.push(std::mem::take(&mut current));
                } else {
                    current.clear();
                }
                in_gap = true;
                // Check if gap also ends in this segment (don't increment g yet)
            }
        }

        acc = seg_end;
    }

    if !in_gap && current.len() >= 2 { subchains.push(current); }
    subchains
}

/// Ray-casting point-in-polygon test. `ring` is a list of [x,y,z] vertices.
fn point_in_ring(pt: [f64; 2], ring: &[[f64; 3]]) -> bool {
    let (x, y) = (pt[0], pt[1]);
    let n = ring.len();
    if n < 3 { return false; }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = (ring[i][0], ring[i][1]);
        let (xj, yj) = (ring[j][0], ring[j][1]);
        if ((yi > y) != (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi) + xi) {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn dist2d(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    (dx * dx + dy * dy).sqrt()
}

fn write_landxml(path: &str, pts: &[[f64; 3]], tris: &[[usize; 3]], name: &str) -> std::io::Result<()> {
    let mut xml = String::new();
    xml.push_str("<?xml version=\"1.0\" encoding=\"utf-8\"?>\n");
    xml.push_str("<LandXML version=\"1.2\" xmlns=\"http://www.landxml.org/schema/LandXML-1.2\"\n");
    xml.push_str("        xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\"\n");
    xml.push_str("        xsi:schemaLocation=\"http://www.landxml.org/schema/LandXML-1.2 http://www.landxml.org/schema/LandXML-1.2/LandXML-1.2.xsd\">\n");
    xml.push_str("  <Surfaces>\n");
    xml.push_str(&format!("    <Surface name=\"{}\">\n", name));
    xml.push_str("      <Definition surfType=\"TIN\">\n");
    xml.push_str("        <Pnts>\n");
    for (i, p) in pts.iter().enumerate() {
        xml.push_str(&format!("          <P id=\"{}\">{:.4} {:.4} {:.4}</P>\n",
            i + 1, p[1], p[0], p[2])); // LandXML uses N E Elev
    }
    xml.push_str("        </Pnts>\n");
    xml.push_str("        <Faces>\n");
    for tri in tris {
        xml.push_str(&format!("          <F>{} {} {}</F>\n",
            tri[0] + 1, tri[1] + 1, tri[2] + 1));
    }
    xml.push_str("        </Faces>\n");
    xml.push_str("      </Definition>\n");
    xml.push_str("    </Surface>\n");
    xml.push_str("  </Surfaces>\n");
    xml.push_str("</LandXML>\n");
    std::fs::write(path, xml)
}

/// Intersect a triangle with a horizontal plane at Z=level.
fn slice_triangle(tri: &[[f64; 3]; 3], level: f64) -> Option<([f64; 2], [f64; 2])> {
    let eps = 1e-9;
    let mut pts: Vec<[f64; 2]> = Vec::with_capacity(2);

    let edges = [(0, 1), (1, 2), (2, 0)];
    for (i, j) in edges {
        let (za, zb) = (tri[i][2], tri[j][2]);
        if (za < level - eps && zb > level + eps) || (za > level + eps && zb < level - eps) {
            let t = (level - za) / (zb - za);
            let x = tri[i][0] + t * (tri[j][0] - tri[i][0]);
            let y = tri[i][1] + t * (tri[j][1] - tri[i][1]);
            pts.push([x, y]);
        } else if (za - level).abs() < eps {
            pts.push([tri[i][0], tri[i][1]]);
        }
    }

    pts.dedup_by(|a, b| {
        (a[0] - b[0]).abs() < 1e-3 && (a[1] - b[1]).abs() < 1e-3
    });

    if pts.len() >= 2 {
        Some((pts[0], pts[1]))
    } else {
        None
    }
}
