use ocs_plugin_api::host::{
    BuiltinPlugin, CommandRequest, CommandStep, HostApi, HostNotification,
    InteractiveCommand, TableOperation,
    ExtendedDataRecord, XDataValue,
};
use ocs_plugin_api::manifest::{ApiVersion, PluginManifest};
use ocs_plugin_api::ribbon::{CadModule, IconKind, ModuleEvent, RibbonGroup, RibbonItem, ToolDef};
use ocs_plugin_api::dialog::{DialogControl, DialogDef, DialogResponse, DialogValue};

use ocs_plugin_api::host::document::{
    EntityType,
    entities::{
        Face3D, Insert, LwPolyline, LwVertex, Text, TextHorizontalAlignment, TextVerticalAlignment,
        RasterImage, ImageDisplayFlags,
    },
    types::Vector3,
};

mod osm;


use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
use spade::handles::FixedVertexHandle;
use std::collections::HashMap;
use las::Read as LasRead;

use ocs_plugin_api::host::document::{
    entities::Point as OcsPoint,
    types::Color,
};

// ── Point-cloud data types ────────────────────────────────────────────────────

#[derive(Clone)]
struct PcPoint {
    x: f64, y: f64, z: f64,
    r: u8, g: u8, b: u8,
    intensity: u16,
    classification: u8,
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum PcDisplayMode { Rgb, Intensity, Classification, Elevation, Normal }

/// Global point-cloud state shared across commands via thread_local.
struct PcState {
    points: Vec<PcPoint>,
    z_min: f64,
    z_max: f64,
    display_mode: PcDisplayMode,
    snap_classes: Vec<u8>,   // empty = all classes
    decimation_cell: f64,    // metres per grid cell for display thinning
}

impl Default for PcState {
    fn default() -> Self {
        Self {
            points: Vec::new(),
            z_min: 0.0,
            z_max: 1.0,
            display_mode: PcDisplayMode::Elevation,
            snap_classes: Vec::new(),
            decimation_cell: 0.1,
        }
    }
}

std::thread_local! {
    static PC: std::cell::RefCell<PcState> = std::cell::RefCell::new(PcState::default());
    static PC_LAST_MSG: std::cell::RefCell<String> = std::cell::RefCell::new(String::new());
}

// ── Manifest ──────────────────────────────────────────────────────────────────

static MANIFEST: PluginManifest = PluginManifest {
    id: "io.github.aphgm.geomatics",
    name: "Geomatics Tools",
    version: env!("CARGO_PKG_VERSION"),
    description: "TIN, contour, location and basemap tools for Open CAD Studio",
    api_version: ApiVersion::CURRENT,
    ribbon_order: 91,
    xdata_apps: &["TINSURFACE"],
    command_prefixes: &["TIN_", "PC_", "GEO_"],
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
                            id: "TIN_STYLE_BTN",
                            label: "Surface Style",
                            icon: IconKind::Glyph("◈"),
                            event: ModuleEvent::Command("TIN_STYLE".to_string()),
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
                RibbonGroup {
                    title: "Location",
                    tools: vec![
                        RibbonItem::LargeTool(ToolDef {
                            id: "GEO_LOCATION_BTN",
                            label: "Set Location",
                            icon: IconKind::Glyph("📍"),
                            event: ModuleEvent::Command("GEO_LOCATION".to_string()),
                        }),
                        RibbonItem::LargeTool(ToolDef {
                            id: "GEO_BASEMAP_BTN",
                            label: "Load Basemap",
                            icon: IconKind::Glyph("🗺"),
                            event: ModuleEvent::Command("GEO_BASEMAP".to_string()),
                        }),
                        RibbonItem::LargeTool(ToolDef {
                            id: "GEO_ABOUT_BTN",
                            label: "About",
                            icon: IconKind::Glyph("ℹ"),
                            event: ModuleEvent::Command("GEO_ABOUT".to_string()),
                        }),
                    ],
                },
            ],
        }
    }
}

impl CadModule for SurfaceModule {
    fn id(&self) -> &'static str { "GEOMATICS_MODULE" }
    fn title(&self) -> &'static str { "Geomatics Tools" }
    fn ribbon_groups(&self) -> &[RibbonGroup] { &self.groups }
}

// ── Plugin ────────────────────────────────────────────────────────────────────

pub struct SurfacePlugin;

impl BuiltinPlugin for SurfacePlugin {
    fn manifest(&self) -> &'static PluginManifest { &MANIFEST }
    fn ribbon(&self) -> Box<dyn CadModule> { Box::new(SurfaceModule::new()) }

    fn on_load(&mut self, host: &mut dyn HostApi) {
        // Do NOT create layers here — that would mark every open document as
        // modified and trigger "Unsaved Changes" dialogs on restart.
        // Layers are created lazily in cmd_tin_build on first use.
        host.push_info("Geomatics Tools loaded — TIN_BUILD / TIN_CONTOUR / GEO_LOCATION / GEO_BASEMAP");
    }

    fn on_notification(&mut self, _cmd_id: Option<u64>, _n: HostNotification) {}

    fn dispatch(&self, host: &mut dyn HostApi, cmd: &str) -> bool {
        match cmd {
            "TIN_BUILD"           => { cmd_tin_build(host);         true }
            "_TIN_POST"           => { cmd_tin_post(host);          true }
            "TIN_BTEST"           => { cmd_tin_btest(host);         true }
            "_TIN_BTEST_APPLY"    => { cmd_tin_btest_apply(host);   true }
            "TIN_STYLE"           => { cmd_tin_style(host);         true }
            "_TIN_STYLE_APPLY"    => { cmd_tin_style_apply(host);   true }
            "TIN_CONTOUR"         => { cmd_tin_contour(host);        true }
            "TIN_EXPORT"          => { cmd_tin_export(host);        true }
            "_TIN_EXPORT_APPLY"   => { cmd_tin_export_apply(host);  true }
            "TIN_EXPLODE"         => { cmd_tin_explode(host);       true }
            "_TIN_EXPLODE_APPLY"  => { cmd_tin_explode_apply(host); true }
            "TIN_CLEAR"           => { cmd_tin_clear(host);        true }
            "_TIN_CLEAR_APPLY"    => { cmd_tin_clear_apply(host); true }
            "TIN_LAYERS"          => { cmd_tin_layers(host);        true }
            "GEO_LOCATION"        => { cmd_geo_location(host);      true }
            "GEO_BASEMAP"         => { cmd_geo_basemap(host);       true }
            "GEO_ABOUT"           => { cmd_geo_about(host);         true }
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

/// Returns true if `layer` is a generated surface sub-layer that must be
/// excluded from TIN_BUILD's polygon scan and vertex/breakline collection.
/// Matches layers ending in -TIN, -OUTLINE, -CONTOUR-MINOR, -CONTOUR-MAJOR,
/// -CONTOUR-LABEL, or the legacy flat names TIN / TIN_CONTOUR / TIN_OUTLINE.
fn is_surface_sublayer(layer: &str) -> bool {
    layer == "TIN" || layer == "TIN_CONTOUR" || layer == "TIN_OUTLINE"
        || layer.ends_with("-TIN")
        || layer.ends_with("-OUTLINE")
        || layer.contains("-CONTOUR-")
}

fn ensure_surface_layers(host: &mut dyn HostApi, surface_name: &str) {
    // Create the layer then set its colour. Using \n as the OCS argument separator.
    for (suffix, color) in &[
        ("-TIN",              "3"),
        ("-CONTOUR-MINOR",    "8"),
        ("-CONTOUR-MAJOR",    "2"),
        ("-CONTOUR-LABEL",    "7"),
        ("-OUTLINE",          "4"),
    ] {
        let lname = format!("{surface_name}{suffix}");
        let _ = host.run_command(CommandRequest::RunQuiet {
            line: format!("-LAYER\nNEW\n{lname}\n\n"),
        });
        let _ = host.run_command(CommandRequest::RunQuiet {
            line: format!("-LAYER\nCOLOR\n{color}\n{lname}\n\n"),
        });
    }
}

/// Style index → (tin_on, cont_on, label_on, outline_on)
fn style_layers(idx: usize) -> (bool, bool, bool, bool) {
    match idx {
        0 => (true,  true,  true,  true),  // Triangles + Contours + Labels + Outline
        1 => (true,  false, false, true),  // Triangles + Outline
        2 => (false, true,  true,  true),  // Contours + Labels + Outline
        3 => (false, true,  false, true),  // Contours + Outline
        4 => (false, false, false, true),  // Outline only
        5 => (false, false, false, false), // Do not display
        _ => (true,  true,  true,  true),
    }
}

const STYLE_NAMES: &[&str] = &[
    "Triangles + Contours + Labels",
    "Triangles only",
    "Contours with labels",
    "Contours only",
    "Outline only",
    "Do not display",
];

fn apply_tin_style(host: &mut dyn HostApi, surface_name: &str, style_idx: usize) {
    let (tin_on, cont_on, label_on, outline_on) = style_layers(style_idx);
    let toggle = |on: bool, suffix: &str| {
        let lname = format!("{surface_name}{suffix}");
        let verb = if on { "ON" } else { "OFF" };
        // Try newline-separated -LAYER command (OCS uses \n as argument separator)
        format!("-LAYER\n{verb}\n{lname}\n\n")
    };
    for line in [
        toggle(tin_on,     "-TIN"),
        toggle(cont_on,    "-CONTOUR-MINOR"),
        toggle(cont_on,    "-CONTOUR-MAJOR"),
        toggle(label_on,   "-CONTOUR-LABEL"),
        toggle(outline_on, "-OUTLINE"),
    ] {
        let _ = host.run_command(CommandRequest::RunQuiet { line });
    }
}

/// Find all TIN surface INSERT handles + surface names via XDATA "TINSURFACE".
fn find_tin_surfaces(host: &dyn HostApi) -> Vec<(ocs_plugin_api::host::document::Handle, String)> {
    let mut result = Vec::new();
    let doc = host.document();
    let handles: Vec<_> = doc.entities()
        .filter_map(|e| {
            if let EntityType::Insert(ins) = e {
                Some(ins.common.handle)
            } else {
                None
            }
        })
        .collect();
    let _ = doc;
    for h in handles {
        if let Some(rec) = host.read_record(h, "TINSURFACE") {
            if let Some(XDataValue::String(name)) = rec.values.first() {
                result.push((h, name.clone()));
            }
        }
    }
    result
}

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
                    if !is_surface_sublayer(&layer) {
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

    // ── Step 4: compute next available surface name, then show dialog ────────
    let existing_names: std::collections::HashSet<String> =
        find_tin_surfaces(host).into_iter().map(|(_, n)| n).collect();
    let default_name = {
        let base = "DTM".to_string();
        if !existing_names.contains(&base) {
            base
        } else {
            let mut idx = 1u32;
            loop {
                let candidate = format!("DTM-{idx}");
                if !existing_names.contains(&candidate) { break candidate; }
                idx += 1;
            }
        }
    };

    let cmd = TinBuildCommand {
        poly_layers,
        polys_by_layer,
        all_pts,
        breaklines,
        default_name,
        applied: false,
    };
    host.start_interactive(Box::new(cmd));
}

// ── TinBuildCommand ───────────────────────────────────────────────────────────

struct TinBuildCommand {
    poly_layers: Vec<String>,
    polys_by_layer: HashMap<String, Vec<Vec<[f64; 3]>>>,
    all_pts: Vec<([f64; 3], String)>,
    breaklines: Vec<Vec<[f64; 3]>>,
    default_name: String,
    applied: bool,
}


impl InteractiveCommand for TinBuildCommand {
    fn prompt(&self) -> String {
        "Select options in dialog, then click Build TIN".to_string()
    }

    fn on_point(&mut self, _pt: [f64; 3]) -> CommandStep {
        CommandStep::Done
    }

    fn modal_dialog(&self) -> Option<DialogDef> {
        if self.applied { return None; }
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
                .with_control(DialogControl::Text {
                    id: "surface_name".to_string(),
                    label: "Surface name (used for layer prefix)".to_string(),
                    default: self.default_name.clone(),
                })
                .with_control(DialogControl::Text {
                    id: "landxml_path".to_string(),
                    label: "Export LandXML path (leave blank to skip)".to_string(),
                    default: String::new(),
                })
                .submit_label("Build TIN"),
        )
    }

    fn on_dialog_response(&mut self, response: DialogResponse) -> CommandStep {
        if self.applied {
            return CommandStep::Done;
        }
        let values = match response {
            DialogResponse::Cancelled => return CommandStep::Cancel,
            DialogResponse::Submitted(v) => v,
        };

        // ── Parse dialog values ───────────────────────────────────────────────
        let poly_layer_choice = match values.get("poly_layer") {
            Some(DialogValue::Choice { index, text }) => (*index, text.clone()),
            _ => (0, String::new()),
        };
        let entire_file = poly_layer_choice.0 == 0;
        let poly_layer = poly_layer_choice.1;

        let void_layer_opt: Option<String> = match values.get("void_layer") {
            Some(DialogValue::Choice { index, text }) if *index > 0 => Some(text.clone()),
            _ => None,
        };

        let max_edge: Option<f64> = match values.get("max_edge") {
            Some(DialogValue::Number(v)) if *v > 0.0 => Some(*v),
            _ => None,
        };

        let surface_name: String = match values.get("surface_name") {
            Some(DialogValue::Text(s)) if !s.trim().is_empty() => {
                s.trim().replace(' ', "_").to_ascii_uppercase()
            }
            _ => "DTM".to_string(),
        };

        let landxml_path: Option<String> = match values.get("landxml_path") {
            Some(DialogValue::Text(p)) if !p.trim().is_empty() => Some(p.trim().to_string()),
            _ => None,
        };

        // ── Get boundary / void rings ─────────────────────────────────────────
        let boundary_rings: Vec<Vec<[f64; 3]>> = if entire_file {
            vec![]
        } else {
            self.polys_by_layer.get(&poly_layer).cloned().unwrap_or_default()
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
        let mut xy_map: HashMap<(i64, i64), (FixedVertexHandle, f64)> = HashMap::new();

        let gk = |x: f64, y: f64| -> (i64, i64) {
            ((x * 1000.0).round() as i64, (y * 1000.0).round() as i64)
        };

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

        let mut exclude_layers: std::collections::HashSet<String> = std::collections::HashSet::new();
        if !entire_file { exclude_layers.insert(poly_layer.clone()); }
        if let Some(ref vl) = void_layer_opt { exclude_layers.insert(vl.clone()); }

        for (pt, layer) in &self.all_pts {
            // Always exclude surface sub-layers (TIN faces, contours, outlines)
            // to prevent re-triangulating already-triangulated data
            if !exclude_layers.contains(layer) && !is_surface_sublayer(layer) {
                ins_pt(&mut cdt, &mut xy_map, *pt);
            }
        }

        let insert_ring = |cdt: &mut Cdt,
                           map: &mut HashMap<(i64,i64),(FixedVertexHandle,f64)>,
                           ins_fn: &mut dyn FnMut(&mut Cdt, &mut HashMap<(i64,i64),(FixedVertexHandle,f64)>, [f64;3]) -> Option<FixedVertexHandle>,
                           ring: &[[f64;3]]| {
            let n = ring.len();
            if n < 3 { return; }
            let mut handles: Vec<FixedVertexHandle> = Vec::with_capacity(n);
            for &p in ring {
                if let Some(h) = ins_fn(cdt, map, p) { handles.push(h); }
            }
            let m = handles.len();
            for i in 0..m {
                let a = handles[i]; let b = handles[(i+1) % m];
                if a != b { cdt.add_constraint_and_split(a, b, |p| p); }
            }
        };

        for ring in &boundary_rings { insert_ring(&mut cdt, &mut xy_map, &mut ins_pt, ring); }
        for ring in &void_rings     { insert_ring(&mut cdt, &mut xy_map, &mut ins_pt, ring); }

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

        // Register Z for Steiner points
        {
            let known_pts: Vec<((i64, i64), f64)> = xy_map.iter()
                .map(|(&k, &(_, z))| (k, z)).collect();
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
            for (k, entry) in new_entries { xy_map.insert(k, entry); }
        }

        // ── Build triangle list ───────────────────────────────────────────────
        let mut tin_pts: Vec<[f64; 3]> = Vec::new();
        let mut tin_tris: Vec<[usize; 3]> = Vec::new();
        let mut faces: Vec<[[f64; 3]; 3]> = Vec::new();
        let mut z_min = f64::MAX;
        let mut z_max = f64::MIN;

        for face in cdt.inner_faces() {
            let verts = face.vertices();
            let pps: Vec<_> = verts.iter().map(|v| {
                let pos = v.position();
                let k = gk(pos.x, pos.y);
                let z = xy_map.get(&k).map(|&(_, z)| z).unwrap_or(0.0);
                [pos.x, pos.y, z]
            }).collect();
            let (p0, p1, p2) = (pps[0], pps[1], pps[2]);

            let cx = (p0[0] + p1[0] + p2[0]) / 3.0;
            let cy = (p0[1] + p1[1] + p2[1]) / 3.0;
            let in_boundary = entire_file || boundary_rings.iter().any(|r| point_in_ring([cx, cy], r));
            if !in_boundary || void_rings.iter().any(|r| point_in_ring([cx, cy], r)) { continue; }

            if let Some(me) = max_edge {
                if dist2d(p0, p1) > me || dist2d(p1, p2) > me || dist2d(p2, p0) > me { continue; }
            }

            for v in [p0, p1, p2] { z_min = z_min.min(v[2]); z_max = z_max.max(v[2]); }
            let base = tin_pts.len();
            tin_pts.push(p0); tin_pts.push(p1); tin_pts.push(p2);
            tin_tris.push([base, base + 1, base + 2]);
            faces.push([p0, p1, p2]);
        }

        if faces.is_empty() {
            return CommandStep::Cancel;
        }

        // Export LandXML (no host needed here)
        if let Some(ref path) = landxml_path {
            let _ = write_landxml(path, &tin_pts, &tin_tris, &surface_name);
        }

        // Collect outline rings for the post step
        let outline_rings: Vec<Vec<[f64; 3]>> = if entire_file {
            vec![]
        } else {
            boundary_rings.iter().filter(|r| r.len() >= 3).cloned().collect()
        };

        // Store for cmd_tin_post, then dispatch with host access
        TIN_POST_DATA.with(|d| {
            *d.borrow_mut() = Some(TinPostData {
                surface_name,
                faces,
                outline_rings,
                z_min,
                z_max,
            });
        });
        self.applied = true;
        CommandStep::Dispatch("_TIN_POST".to_string())
    }
}

struct TinPostData {
    surface_name: String,
    faces: Vec<[[f64; 3]; 3]>,
    outline_rings: Vec<Vec<[f64; 3]>>,
    z_min: f64,
    z_max: f64,
}

std::thread_local! {
    static TIN_POST_DATA: std::cell::RefCell<Option<TinPostData>> =
        std::cell::RefCell::new(None);
}

fn cmd_tin_post(host: &mut dyn HostApi) {
    let data = TIN_POST_DATA.with(|d| d.borrow_mut().take());
    let Some(TinPostData { surface_name: requested_name, faces, outline_rings, z_min: _, z_max: _ }) = data else {
        host.push_error("_TIN_POST: no pending TIN data");
        return;
    };

    // ── Determine final surface name ──────────────────────────────────────────
    // Each TIN_BUILD always creates a NEW surface — never overwrites an existing
    // one. If DTM already exists, use DTM-1, DTM-2, etc.
    let existing = find_tin_surfaces(host);
    let existing_names: std::collections::HashSet<String> =
        existing.iter().map(|(_, n)| n.clone()).collect();

    let surface_name = if !existing_names.contains(&requested_name) {
        requested_name.clone()
    } else {
        let base = &requested_name;
        let mut chosen = format!("{base}-1");
        let mut idx = 2u32;
        while existing_names.contains(&chosen) {
            chosen = format!("{base}-{idx}");
            idx += 1;
        }
        chosen
    };

    let block_name = format!("GEOTINSRF_{surface_name}");
    if surface_name != requested_name {
        host.push_info(&format!(
            "_TIN_POST: '{requested_name}' already exists — creating '{surface_name}'"
        ));
    }
    host.push_info(&format!("_TIN_POST: building surface '{surface_name}' ({} faces)", faces.len()));

    host.begin_undo_group(&format!("TIN Build {surface_name}"));

    // Add Face3D entities and collect handles for block creation
    let mut handles: Vec<ocs_plugin_api::host::Handle> = Vec::with_capacity(faces.len());
    for tri in &faces {
        let mut f = Face3D::triangle(
            Vector3::new(tri[0][0], tri[0][1], tri[0][2]),
            Vector3::new(tri[1][0], tri[1][1], tri[1][2]),
            Vector3::new(tri[2][0], tri[2][1], tri[2][2]),
        );
        f.common.layer = format!("{surface_name}-TIN");
        let h = host.add_entity(EntityType::Face3D(f));
        handles.push(h);
    }

    // Add outline polylines (not in block — they stay as drawing entities)
    for ring in &outline_rings {
        let mut pl = LwPolyline::new();
        pl.common.layer = format!("{surface_name}-OUTLINE");
        pl.is_closed = true;
        pl.vertices = ring.iter().map(|p| LwVertex::from_coords(p[0], p[1])).collect();
        host.add_entity(EntityType::LwPolyline(pl));
    }

    // Create block from face handles
    match host.table_operation(TableOperation::BlockCreate {
        name: block_name.clone(),
        entities: handles,
        base_point: [0.0, 0.0, 0.0],
        erase_originals: true,
        description: Some(format!("TIN surface: {surface_name}")),
    }) {
        Ok(_) => {},
        Err(e) => {
            host.end_undo_group();
            host.push_error(&format!("_TIN_POST: BlockCreate failed: {e}"));
            return;
        }
    }

    // Insert block reference — INSERT lives on <name>-TIN so layer toggle hides the whole mesh
    let mut ins = Insert::new(block_name.clone(), Vector3::new(0.0, 0.0, 0.0));
    ins.common.layer = format!("{surface_name}-TIN");
    let ins_handle = host.add_entity(EntityType::Insert(ins));

    // Tag INSERT with TINSURFACE XDATA
    let mut rec = ExtendedDataRecord::new("TINSURFACE");
    rec.values.push(XDataValue::String(surface_name.clone()));
    rec.values.push(XDataValue::Integer16(0i16));
    host.write_record(ins_handle, rec);

    host.end_undo_group();

    // Pre-create all 5 sub-layers so -LAYER ON/OFF never fails on a missing layer
    ensure_surface_layers(host, &surface_name);

    host.push_info(&format!(
        "_TIN_POST: surface '{surface_name}' created — {} triangles. Use TIN_STYLE to add contours.",
        faces.len()
    ));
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

fn load_tris_for_surface(host: &mut dyn HostApi, surface_name: &str) -> (Vec<[[f64; 3]; 3]>, f64, f64) {
    let tin_layer = format!("{surface_name}-TIN");
    let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
    let mut z_min = f64::MAX;
    let mut z_max = f64::MIN;
    let mut off = 0u64;
    loop {
        let q = format!(r#"{{"type":"3DFACE","layer":"{tin_layer}","limit":5000,"offset":{off}}}"#);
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
    (tris, z_min, z_max)
}

fn cmd_tin_contour(host: &mut dyn HostApi) {
    let surfaces = find_tin_surfaces(host);
    if surfaces.is_empty() {
        host.push_error("TIN_CONTOUR: no TIN surfaces found. Run TIN_BUILD first.");
        return;
    }
    // Load triangles for the first surface; dialog lets user pick if multiple
    let surface_names: Vec<String> = surfaces.iter().map(|(_, n)| n.clone()).collect();
    let (tris, z_min, z_max) = load_tris_for_surface(host, &surface_names[0]);
    if tris.is_empty() {
        host.push_error(&format!(
            "TIN_CONTOUR: no triangles found for surface '{}'. Rebuild TIN.", surface_names[0]
        ));
        return;
    }
    host.push_info(&format!("TIN_CONTOUR: {} triangles, Z {z_min:.3}–{z_max:.3}", tris.len()));
    host.start_interactive(Box::new(TinContourCommand { surface_names, tris, z_min, z_max }));
}

struct TinContourCommand {
    surface_names: Vec<String>,
    tris: Vec<[[f64; 3]; 3]>,
    z_min: f64,
    z_max: f64,
}

impl InteractiveCommand for TinContourCommand {
    fn prompt(&self) -> String { "Set contour options in dialog".to_string() }
    fn on_point(&mut self, _pt: [f64; 3]) -> CommandStep { CommandStep::Done }

    fn modal_dialog(&self) -> Option<DialogDef> {
        let mut dlg = DialogDef::new("Generate Contours");
        if self.surface_names.len() > 1 {
            dlg = dlg.with_control(DialogControl::Choice {
                id: "surface".to_string(),
                label: "Surface".to_string(),
                options: self.surface_names.clone(),
                default_index: 0,
            });
        }
        Some(dlg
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

        // Pick surface (only shown when multiple exist)
        let surface_name = if self.surface_names.len() > 1 {
            let idx = match values.get("surface") {
                Some(DialogValue::Choice { index, .. }) => *index,
                _ => 0,
            };
            self.surface_names.get(idx).cloned().unwrap_or_else(|| self.surface_names[0].clone())
        } else {
            self.surface_names[0].clone()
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
            let layer = if is_major {
                format!("{surface_name}-CONTOUR-MAJOR")
            } else {
                format!("{surface_name}-CONTOUR-MINOR")
            };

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

                        let label_layer = format!("{surface_name}-CONTOUR-LABEL");
                        for mut txt in texts {
                            txt.common.layer = label_layer.clone();
                            entities.push(EntityType::Text(txt));
                        }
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

// ── TIN_BTEST — test block API: wrap existing TIN layer faces into a block ────
//
// Run TIN_BUILD first so there are 3DFACEs on layer "TIN". TIN_BTEST then:
//   1. Creates block GEOTINSRF_TEST
//   2. Moves those faces into the block via BlockEntityAdd
//   3. Inserts a reference at world origin
// This confirms BlockCreate / BlockEntityAdd / Insert work correctly, isolated
// from the triangulation pipeline.

fn cmd_tin_btest(host: &mut dyn HostApi) {
    // Scan for 3DFACE layers to discover available surfaces
    let mut tin_layers: std::collections::HashSet<String> = std::collections::HashSet::new();
    let mut offset = 0u64;
    loop {
        let q = format!(r#"{{"type":"3DFACE","limit":500,"offset":{offset}}}"#);
        let page = match host.query_entities(&q) { Ok(p) => p, Err(_) => break };
        for e in &page.entities {
            if let EntityType::Face3D(f) = e {
                let l = &f.common.layer;
                if l == "TIN" || l.ends_with("-TIN") {
                    tin_layers.insert(l.clone());
                }
            }
        }
        match page.next_offset { Some(n) => offset = n, None => break }
    }

    if tin_layers.is_empty() {
        host.push_error("TIN_BTEST: no 3DFACE entities found on a TIN layer. Run TIN_BUILD first.");
        return;
    }

    let mut layer_list: Vec<String> = tin_layers.into_iter().collect();
    layer_list.sort();
    host.push_info(&format!("TIN_BTEST: found TIN layer(s): {}", layer_list.join(", ")));

    // Derive default surface name from layer (strip "-TIN" suffix or use "TIN" → "DTM")
    let default_name = if layer_list.len() == 1 {
        let l = &layer_list[0];
        if l == "TIN" { "DTM".to_string() }
        else { l.trim_end_matches("-TIN").to_string() }
    } else {
        "DTM".to_string()
    };

    TIN_BTEST_LAYER.with(|v| *v.borrow_mut() = layer_list[0].clone());

    host.start_interactive(Box::new(TinBtestCommand {
        tin_layers: layer_list,
        default_name,
    }));
}

struct TinBtestCommand {
    tin_layers: Vec<String>,
    default_name: String,
}

impl InteractiveCommand for TinBtestCommand {
    fn prompt(&self) -> String { "Confirm surface name in dialog".to_string() }
    fn on_point(&mut self, _pt: [f64; 3]) -> CommandStep { CommandStep::Done }

    fn modal_dialog(&self) -> Option<DialogDef> {
        let layer_opts: Vec<String> = self.tin_layers.clone();
        Some(DialogDef::new("Wrap TIN into Surface Block")
            .with_control(DialogControl::Text {
                id: "surface_name".to_string(),
                label: "Surface name".to_string(),
                default: self.default_name.clone(),
            })
            .with_control(DialogControl::Choice {
                id: "tin_layer".to_string(),
                label: "Source TIN layer".to_string(),
                options: layer_opts,
                default_index: 0,
            })
            .submit_label("Wrap into Block"))
    }

    fn on_dialog_response(&mut self, response: DialogResponse) -> CommandStep {
        let values = match response {
            DialogResponse::Cancelled => return CommandStep::Cancel,
            DialogResponse::Submitted(v) => v,
        };
        let name = match values.get("surface_name") {
            Some(DialogValue::Text(s)) if !s.trim().is_empty() => {
                s.trim().replace(' ', "_").to_ascii_uppercase()
            }
            _ => "DTM".to_string(),
        };
        let layer_idx = match values.get("tin_layer") {
            Some(DialogValue::Choice { index, .. }) => *index,
            _ => 0,
        };
        let layer = self.tin_layers.get(layer_idx).cloned()
            .unwrap_or_else(|| format!("{name}-TIN"));
        TIN_BTEST_STATE.with(|s| *s.borrow_mut() = Some((name, layer)));
        CommandStep::Dispatch("_TIN_BTEST_APPLY".to_string())
    }
}

fn cmd_tin_btest_apply(host: &mut dyn HostApi) {
    let state = TIN_BTEST_STATE.with(|s| s.borrow_mut().take());
    let Some((surface_name, tin_layer)) = state else {
        host.push_error("_TIN_BTEST_APPLY: no pending state");
        return;
    };

    let block_name = format!("GEOTINSRF_{surface_name}");

    // Collect handles from the source TIN layer
    let mut handles: Vec<ocs_plugin_api::host::Handle> = Vec::new();
    let mut offset = 0u64;
    loop {
        let q = format!(r#"{{"type":"3DFACE","layer":"{tin_layer}","limit":500,"offset":{offset}}}"#);
        let page = match host.query_entities(&q) { Ok(p) => p, Err(_) => break };
        for e in &page.entities {
            if let EntityType::Face3D(f) = e { handles.push(f.common.handle); }
        }
        match page.next_offset { Some(n) => offset = n, None => break }
    }

    if handles.is_empty() {
        host.push_error(&format!("_TIN_BTEST_APPLY: no 3DFACEs on layer '{tin_layer}'"));
        return;
    }
    host.push_info(&format!("_TIN_BTEST_APPLY: {} faces → block {block_name}", handles.len()));

    // Remove old block definition if present
    let _ = host.table_operation(TableOperation::BlockDelete { name: block_name.clone() });

    // Create block from the face handles
    match host.table_operation(TableOperation::BlockCreate {
        name: block_name.clone(),
        entities: handles,
        base_point: [0.0, 0.0, 0.0],
        erase_originals: true,
        description: Some(format!("TIN surface: {surface_name}")),
    }) {
        Ok(_) => host.push_info(&format!("_TIN_BTEST_APPLY: block '{block_name}' created")),
        Err(e) => { host.push_error(&format!("_TIN_BTEST_APPLY: BlockCreate failed: {e}")); return; }
    }

    // Insert block reference
    let mut ins = Insert::new(block_name.clone(), Vector3::new(0.0, 0.0, 0.0));
    ins.common.layer = "0".to_string();
    let ins_handle = host.add_entity(EntityType::Insert(ins));

    // Tag INSERT with TINSURFACE XDATA so TIN_STYLE can find it
    let mut rec = ExtendedDataRecord::new("TINSURFACE");
    rec.values.push(XDataValue::String(surface_name.clone()));
    rec.values.push(XDataValue::Integer16(0i16)); // default style index
    host.write_record(ins_handle, rec);

    // Ensure sub-layers exist and apply default style
    ensure_surface_layers(host, &surface_name);
    apply_tin_style(host, &surface_name, 0);

    host.push_info(&format!(
        "_TIN_BTEST_APPLY: surface '{surface_name}' ready — TIN_STYLE should now find it."
    ));
}

std::thread_local! {
    static TIN_BTEST_STATE: std::cell::RefCell<Option<(String, String)>> =
        std::cell::RefCell::new(None);
    static TIN_BTEST_LAYER: std::cell::RefCell<String> =
        std::cell::RefCell::new(String::new());
}

// ── TIN_CLEAR ─────────────────────────────────────────────────────────────────

fn cmd_tin_clear(host: &mut dyn HostApi) {
    let surfaces = find_tin_surfaces(host);
    if surfaces.is_empty() {
        host.push_info("TIN_CLEAR: no TIN surfaces found in this drawing.");
        return;
    }
    TIN_CLEAR_TARGETS.with(|t| t.borrow_mut().clear());
    host.start_interactive(Box::new(TinClearCommand { surfaces, applied: false }));
}

fn cmd_tin_clear_apply(host: &mut dyn HostApi) {
    let targets = TIN_CLEAR_TARGETS.with(|t| t.borrow_mut().drain(..).collect::<Vec<_>>());
    if targets.is_empty() { return; }

    host.begin_undo_group("TIN_CLEAR");
    let current_surfaces = find_tin_surfaces(host);

    for name in &targets {
        let block_name = format!("GEOTINSRF_{name}");

        // Remove INSERT(s) first (block delete fails while INSERT references exist)
        for (h, n) in &current_surfaces {
            if n == name { host.remove_entity(*h); }
        }

        // Remove contour/outline/label entities from all sub-layers
        let sub_layers = [
            format!("{name}-CONTOUR-MINOR"),
            format!("{name}-CONTOUR-MAJOR"),
            format!("{name}-CONTOUR-LABEL"),
            format!("{name}-OUTLINE"),
            format!("{name}-TIN-EXPLODED"),
        ];
        for lname in &sub_layers {
            let mut off = 0u64;
            loop {
                let q = format!(r#"{{"layer":"{lname}","limit":500,"offset":{off}}}"#);
                let page = match host.query_entities(&q) { Ok(p) => p, Err(_) => break };
                for e in &page.entities {
                    let h = match e {
                        EntityType::LwPolyline(p) => p.common.handle,
                        EntityType::Face3D(f)     => f.common.handle,
                        EntityType::Text(t)       => t.common.handle,
                        EntityType::Line(l)       => l.common.handle,
                        _                         => continue,
                    };
                    host.remove_entity(h);
                }
                match page.next_offset { Some(n) => off = n, None => break }
            }
        }

        // Now delete the block
        match host.table_operation(TableOperation::BlockDelete { name: block_name.clone() }) {
            Ok(_) => host.push_info(&format!("TIN_CLEAR: removed surface '{name}'")),
            Err(e) => host.push_error(&format!("TIN_CLEAR: could not delete block '{block_name}': {e}")),
        }
    }
    host.end_undo_group();
}

struct TinClearCommand {
    surfaces: Vec<(ocs_plugin_api::host::document::Handle, String)>,
    applied: bool,
}

impl InteractiveCommand for TinClearCommand {
    fn prompt(&self) -> String { "Choose surface to clear in dialog".to_string() }
    fn on_point(&mut self, _pt: [f64; 3]) -> CommandStep { CommandStep::Done }

    fn modal_dialog(&self) -> Option<DialogDef> {
        if self.applied { return None; }
        let mut opts: Vec<String> = vec!["-- All surfaces --".to_string()];
        opts.extend(self.surfaces.iter().map(|(_, n)| n.clone()));
        Some(DialogDef::new("Clear TIN Surface")
            .with_control(DialogControl::Choice {
                id: "surface".to_string(),
                label: "Surface to remove".to_string(),
                options: opts,
                default_index: 0,
            })
            .submit_label("Clear"))
    }

    fn on_dialog_response(&mut self, response: DialogResponse) -> CommandStep {
        if self.applied { return CommandStep::Done; }
        let values = match response {
            DialogResponse::Cancelled => return CommandStep::Cancel,
            DialogResponse::Submitted(v) => v,
        };
        let idx = match values.get("surface") {
            Some(DialogValue::Choice { index, .. }) => *index,
            _ => 0,
        };
        TIN_CLEAR_TARGETS.with(|t| {
            *t.borrow_mut() = if idx == 0 {
                self.surfaces.iter().map(|(_, n)| n.clone()).collect()
            } else {
                vec![self.surfaces[idx - 1].1.clone()]
            };
        });
        self.applied = true;
        CommandStep::Dispatch("_TIN_CLEAR_APPLY".to_string())
    }
}

std::thread_local! {
    static TIN_CLEAR_TARGETS: std::cell::RefCell<Vec<String>> =
        std::cell::RefCell::new(Vec::new());
    static TIN_STYLE_RESULT: std::cell::RefCell<Option<(String, usize, f64, usize)>> =
        std::cell::RefCell::new(None);
    static TIN_EXPORT_PARAMS: std::cell::RefCell<Option<TinExportParams>> =
        std::cell::RefCell::new(None);
}

// ── TIN_EXPORT ────────────────────────────────────────────────────────────────

#[derive(Clone)]
struct TinExportParams {
    surface_name: String,
    format: usize,       // 0=DXF 1=OBJ 2=STL
    output_path: String,
    boundary_layer: Option<String>,
    void_layer: Option<String>,
}

fn write_dxf_faces(path: &str, tris: &[[[f64; 3]; 3]]) -> Result<(), String> {
    use std::io::Write;
    let mut f = std::fs::File::create(path).map_err(|e| e.to_string())?;
    writeln!(f, "0\nSECTION\n2\nENTITIES").map_err(|e| e.to_string())?;
    for tri in tris {
        writeln!(f,
            "0\n3DFACE\n8\n0\n10\n{:.6}\n20\n{:.6}\n30\n{:.6}\n11\n{:.6}\n21\n{:.6}\n31\n{:.6}\n12\n{:.6}\n22\n{:.6}\n32\n{:.6}\n13\n{:.6}\n23\n{:.6}\n33\n{:.6}",
            tri[0][0], tri[0][1], tri[0][2],
            tri[1][0], tri[1][1], tri[1][2],
            tri[2][0], tri[2][1], tri[2][2],
            tri[2][0], tri[2][1], tri[2][2],
        ).map_err(|e| e.to_string())?;
    }
    writeln!(f, "0\nENDSEC\n0\nEOF").map_err(|e| e.to_string())?;
    Ok(())
}

fn write_obj_faces(path: &str, tris: &[[[f64; 3]; 3]]) -> Result<(), String> {
    use std::io::Write;
    let mut f = std::fs::File::create(path).map_err(|e| e.to_string())?;
    writeln!(f, "# TIN Surface exported by Geomatics Tools").map_err(|e| e.to_string())?;
    for tri in tris {
        for v in tri {
            writeln!(f, "v {:.6} {:.6} {:.6}", v[0], v[1], v[2]).map_err(|e| e.to_string())?;
        }
    }
    for i in 0..tris.len() {
        let b = i * 3 + 1;
        writeln!(f, "f {} {} {}", b, b + 1, b + 2).map_err(|e| e.to_string())?;
    }
    Ok(())
}

fn write_stl_faces(path: &str, tris: &[[[f64; 3]; 3]]) -> Result<(), String> {
    use std::io::Write;
    let mut f = std::fs::File::create(path).map_err(|e| e.to_string())?;
    writeln!(f, "solid TIN").map_err(|e| e.to_string())?;
    for tri in tris {
        // compute face normal
        let ab = [tri[1][0]-tri[0][0], tri[1][1]-tri[0][1], tri[1][2]-tri[0][2]];
        let ac = [tri[2][0]-tri[0][0], tri[2][1]-tri[0][1], tri[2][2]-tri[0][2]];
        let nx = ab[1]*ac[2] - ab[2]*ac[1];
        let ny = ab[2]*ac[0] - ab[0]*ac[2];
        let nz = ab[0]*ac[1] - ab[1]*ac[0];
        let len = (nx*nx + ny*ny + nz*nz).sqrt().max(1e-12);
        writeln!(f, "  facet normal {:.6} {:.6} {:.6}", nx/len, ny/len, nz/len).map_err(|e| e.to_string())?;
        writeln!(f, "    outer loop").map_err(|e| e.to_string())?;
        for v in tri {
            writeln!(f, "      vertex {:.6} {:.6} {:.6}", v[0], v[1], v[2]).map_err(|e| e.to_string())?;
        }
        writeln!(f, "    endloop\n  endfacet").map_err(|e| e.to_string())?;
    }
    writeln!(f, "endsolid TIN").map_err(|e| e.to_string())?;
    Ok(())
}

fn clip_tris_to_boundary(
    tris: Vec<[[f64; 3]; 3]>,
    boundary: &[Vec<[f64; 3]>],
    voids: &[Vec<[f64; 3]>],
) -> Vec<[[f64; 3]; 3]> {
    tris.into_iter().filter(|tri| {
        let cx = (tri[0][0] + tri[1][0] + tri[2][0]) / 3.0;
        let cy = (tri[0][1] + tri[1][1] + tri[2][1]) / 3.0;
        let in_boundary = boundary.iter().any(|r| point_in_ring([cx, cy], r));
        let in_void = voids.iter().any(|r| point_in_ring([cx, cy], r));
        in_boundary && !in_void
    }).collect()
}

fn cmd_tin_export_apply(host: &mut dyn HostApi) {
    let params = TIN_EXPORT_PARAMS.with(|p| p.borrow_mut().take());
    let Some(p) = params else {
        host.push_error("_TIN_EXPORT_APPLY: no pending export params");
        return;
    };

    // Load triangles from block layer
    let (mut tris, _, _) = load_tris_for_surface(host, &p.surface_name);
    if tris.is_empty() {
        host.push_error(&format!("TIN_EXPORT: no triangles found for '{}'", p.surface_name));
        return;
    }

    // Clip if boundary specified
    if let Some(ref blayer) = p.boundary_layer {
        // Collect boundary rings from selected layer
        let mut boundary_rings: Vec<Vec<[f64;3]>> = Vec::new();
        let mut void_rings:     Vec<Vec<[f64;3]>> = Vec::new();
        let mut off = 0u64;
        loop {
            let q = format!(r#"{{"limit":2000,"offset":{off}}}"#);
            let page = match host.query_entities(&q) { Ok(p) => p, Err(_) => break };
            for e in &page.entities {
                let (layer_opt, ring_opt): (Option<String>, Option<Vec<[f64;3]>>) = match e {
                    EntityType::LwPolyline(pl) if pl.vertices.len() >= 3 => {
                        let z = pl.elevation;
                        let r = pl.vertices.iter().map(|v| [v.location.x, v.location.y, z]).collect();
                        (Some(pl.common.layer.clone()), Some(r))
                    }
                    EntityType::Polyline(pl) if pl.vertices.len() >= 3 => {
                        let r = pl.vertices.iter().map(|v| [v.location.x, v.location.y, v.location.z]).collect();
                        (Some(pl.common.layer.clone()), Some(r))
                    }
                    EntityType::Polyline3D(pl) if pl.vertices.len() >= 3 => {
                        let r = pl.vertices.iter().map(|v| [v.position.x, v.position.y, v.position.z]).collect();
                        (Some(pl.common.layer.clone()), Some(r))
                    }
                    _ => (None, None),
                };
                if let (Some(layer), Some(ring)) = (layer_opt, ring_opt) {
                    if layer == *blayer { boundary_rings.push(ring); }
                    else if p.void_layer.as_deref() == Some(layer.as_str()) { void_rings.push(ring); }
                }
            }
            match page.next_offset { Some(n) => off = n, None => break }
        }
        if !boundary_rings.is_empty() {
            tris = clip_tris_to_boundary(tris, &boundary_rings, &void_rings);
        }
    }

    if tris.is_empty() {
        host.push_error("TIN_EXPORT: no triangles remain after clipping");
        return;
    }

    let result = match p.format {
        0 => write_dxf_faces(&p.output_path, &tris),
        1 => write_obj_faces(&p.output_path, &tris),
        _ => write_stl_faces(&p.output_path, &tris),
    };

    match result {
        Ok(()) => host.push_info(&format!(
            "TIN_EXPORT: {} triangles written to {}", tris.len(), p.output_path
        )),
        Err(e) => host.push_error(&format!("TIN_EXPORT: write failed — {e}")),
    }
}

fn cmd_tin_export(host: &mut dyn HostApi) {
    let surfaces = find_tin_surfaces(host);
    if surfaces.is_empty() {
        host.push_error("TIN_EXPORT: no TIN surfaces found. Run TIN_BUILD first.");
        return;
    }

    // Collect polygon layers for boundary/void choice
    let mut poly_layer_set: std::collections::HashSet<String> = std::collections::HashSet::new();
    let mut off = 0u64;
    loop {
        let q = format!(r#"{{"limit":2000,"offset":{off}}}"#);
        let page = match host.query_entities(&q) { Ok(p) => p, Err(_) => break };
        for e in &page.entities {
            let layer_opt: Option<String> = match e {
                EntityType::LwPolyline(pl) if pl.vertices.len() >= 3 => Some(pl.common.layer.clone()),
                EntityType::Polyline(pl)   if pl.vertices.len() >= 3 => Some(pl.common.layer.clone()),
                EntityType::Polyline3D(pl) if pl.vertices.len() >= 3 => Some(pl.common.layer.clone()),
                _ => None,
            };
            if let Some(layer) = layer_opt {
                if !is_surface_sublayer(&layer) { poly_layer_set.insert(layer); }
            }
        }
        match page.next_offset { Some(n) => off = n, None => break }
    }

    let mut poly_layers: Vec<String> = poly_layer_set.into_iter().collect();
    poly_layers.sort();

    TIN_EXPORT_PARAMS.with(|p| { *p.borrow_mut() = None; });
    host.start_interactive(Box::new(TinExportCommand {
        surface_names: surfaces.iter().map(|(_, n)| n.clone()).collect(),
        poly_layers,
        applied: false,
    }));
}

struct TinExportCommand {
    surface_names: Vec<String>,
    poly_layers: Vec<String>,
    applied: bool,
}

impl InteractiveCommand for TinExportCommand {
    fn prompt(&self) -> String { "Set export options in dialog".to_string() }
    fn on_point(&mut self, _pt: [f64; 3]) -> CommandStep { CommandStep::Done }

    fn modal_dialog(&self) -> Option<DialogDef> {
        if self.applied { return None; }
        let mut boundary_opts = vec!["(entire surface — no clip)".to_string()];
        boundary_opts.extend(self.poly_layers.clone());
        let mut void_opts = vec!["(none)".to_string()];
        void_opts.extend(self.poly_layers.clone());

        let mut dlg = DialogDef::new("Export TIN Surface");
        if self.surface_names.len() > 1 {
            dlg = dlg.with_control(DialogControl::Choice {
                id: "surface".to_string(),
                label: "Surface".to_string(),
                options: self.surface_names.clone(),
                default_index: 0,
            });
        }
        Some(dlg
            .with_control(DialogControl::Choice {
                id: "format".to_string(),
                label: "Export format".to_string(),
                options: vec!["DXF (3DFACE entities)".to_string(), "OBJ (mesh)".to_string(), "STL (mesh)".to_string()],
                default_index: 2,
            })
            .with_control(DialogControl::Text {
                id: "output_path".to_string(),
                label: "Output file path with extension (e.g. C:\\Exports\\DTM.stl)".to_string(),
                default: String::new(),
            })
            .with_control(DialogControl::Choice {
                id: "boundary_layer".to_string(),
                label: "Clip boundary layer".to_string(),
                options: boundary_opts,
                default_index: 0,
            })
            .with_control(DialogControl::Choice {
                id: "void_layer".to_string(),
                label: "Void (hole) layer".to_string(),
                options: void_opts,
                default_index: 0,
            })
            .submit_label("Export"))
    }

    fn on_dialog_response(&mut self, response: DialogResponse) -> CommandStep {
        if self.applied { return CommandStep::Done; }
        let values = match response {
            DialogResponse::Cancelled => return CommandStep::Cancel,
            DialogResponse::Submitted(v) => v,
        };

        let surface_name = if self.surface_names.len() > 1 {
            let idx = match values.get("surface") {
                Some(DialogValue::Choice { index, .. }) => *index,
                _ => 0,
            };
            self.surface_names.get(idx).cloned().unwrap_or_else(|| self.surface_names[0].clone())
        } else {
            self.surface_names[0].clone()
        };

        let format = match values.get("format") {
            Some(DialogValue::Choice { index, .. }) => *index,
            _ => 2,
        };

        let output_path = match values.get("output_path") {
            Some(DialogValue::Text(s)) if !s.trim().is_empty() => s.trim().to_string(),
            _ => {
                return CommandStep::Cancel;
            }
        };

        let boundary_layer = match values.get("boundary_layer") {
            Some(DialogValue::Choice { index, text }) if *index > 0 => Some(text.clone()),
            _ => None,
        };

        let void_layer = match values.get("void_layer") {
            Some(DialogValue::Choice { index, text }) if *index > 0 => Some(text.clone()),
            _ => None,
        };

        TIN_EXPORT_PARAMS.with(|p| {
            *p.borrow_mut() = Some(TinExportParams { surface_name, format, output_path, boundary_layer, void_layer });
        });
        self.applied = true;
        CommandStep::Dispatch("_TIN_EXPORT_APPLY".to_string())
    }
}

// ── TIN_EXPLODE ───────────────────────────────────────────────────────────────

fn cmd_tin_explode(host: &mut dyn HostApi) {
    let surfaces = find_tin_surfaces(host);
    if surfaces.is_empty() {
        host.push_error("TIN_EXPLODE: no TIN surfaces found. Run TIN_BUILD first.");
        return;
    }

    // If only one surface, explode it directly; otherwise show picker
    if surfaces.len() == 1 {
        do_tin_explode(host, &surfaces[0].1);
    } else {
        host.start_interactive(Box::new(TinExplodeCommand {
            surface_names: surfaces.iter().map(|(_, n)| n.clone()).collect(),
        }));
    }
}

fn do_tin_explode(host: &mut dyn HostApi, surface_name: &str) {
    let (tris, _, _) = load_tris_for_surface(host, surface_name);
    if tris.is_empty() {
        host.push_error(&format!("TIN_EXPLODE: no triangles found for '{surface_name}'"));
        return;
    }
    let layer = format!("{surface_name}-TIN-EXPLODED");
    let mut entities: Vec<EntityType> = Vec::with_capacity(tris.len());
    for tri in &tris {
        let mut face = Face3D::triangle(
            Vector3::new(tri[0][0], tri[0][1], tri[0][2]),
            Vector3::new(tri[1][0], tri[1][1], tri[1][2]),
            Vector3::new(tri[2][0], tri[2][1], tri[2][2]),
        );
        face.common.layer = layer.clone();
        entities.push(EntityType::Face3D(face));
    }
    host.begin_undo_group("TIN_EXPLODE");
    // Create the exploded layer
    let _ = host.run_command(CommandRequest::RunQuiet {
        line: format!("-LAYER\nNEW\n{layer}\n\n"),
    });
    let _ = host.run_command(CommandRequest::RunQuiet {
        line: format!("-LAYER\nCOLOR\n3\n{layer}\n\n"),
    });
    let count = entities.len();
    for e in entities { host.add_entity(e); }
    host.end_undo_group();
    host.push_info(&format!("TIN_EXPLODE: {count} 3DFACE entities placed on layer '{layer}'"));
}

struct TinExplodeCommand {
    surface_names: Vec<String>,
}

impl InteractiveCommand for TinExplodeCommand {
    fn prompt(&self) -> String { "Choose surface to explode in dialog".to_string() }
    fn on_point(&mut self, _pt: [f64; 3]) -> CommandStep { CommandStep::Done }

    fn modal_dialog(&self) -> Option<DialogDef> {
        Some(DialogDef::new("Explode TIN to 3DFACE Entities")
            .with_control(DialogControl::Choice {
                id: "surface".to_string(),
                label: "Surface".to_string(),
                options: self.surface_names.clone(),
                default_index: 0,
            })
            .submit_label("Explode"))
    }

    fn on_dialog_response(&mut self, response: DialogResponse) -> CommandStep {
        let values = match response {
            DialogResponse::Cancelled => return CommandStep::Cancel,
            DialogResponse::Submitted(v) => v,
        };
        let idx = match values.get("surface") {
            Some(DialogValue::Choice { index, .. }) => *index,
            _ => 0,
        };
        let name = self.surface_names.get(idx).cloned().unwrap_or_default();
        // Store for dispatch (needs host access)
        TIN_EXPORT_PARAMS.with(|p| {
            *p.borrow_mut() = Some(TinExportParams {
                surface_name: name,
                format: 99, // sentinel: explode mode
                output_path: String::new(),
                boundary_layer: None,
                void_layer: None,
            });
        });
        CommandStep::Dispatch("_TIN_EXPLODE_APPLY".to_string())
    }
}

fn cmd_tin_explode_apply(host: &mut dyn HostApi) {
    let params = TIN_EXPORT_PARAMS.with(|p| p.borrow_mut().take());
    if let Some(p) = params {
        do_tin_explode(host, &p.surface_name);
    }
}

// ── TIN_STYLE ─────────────────────────────────────────────────────────────────

fn cmd_tin_style(host: &mut dyn HostApi) {
    let surfaces = find_tin_surfaces(host);
    if surfaces.is_empty() {
        host.push_info("TIN_STYLE: no TIN surfaces found. Run TIN_BUILD first.");
        return;
    }
    // Read current style from XDATA for the first surface (for default)
    let first_style = surfaces.first()
        .and_then(|(h, _)| host.read_record(*h, "TINSURFACE"))
        .and_then(|rec| rec.values.get(1))
        .and_then(|v| if let XDataValue::Integer16(i) = v { Some(*i as usize) } else { None })
        .unwrap_or(0);
    TIN_STYLE_RESULT.with(|r| { *r.borrow_mut() = None; });
    host.start_interactive(Box::new(TinStyleCommand {
        surfaces: surfaces.iter().map(|(_, n)| n.clone()).collect(),
        first_style,
        applied: false,
    }));
    // Result is applied in cmd_tin_style_apply via Dispatch("_TIN_STYLE_APPLY")
}

fn cmd_tin_style_apply(host: &mut dyn HostApi) {
    let result = TIN_STYLE_RESULT.with(|r| r.borrow_mut().take());
    let Some((surface_name, style_idx, minor_interval, major_every)) = result else {
        host.push_error("_TIN_STYLE_APPLY: no pending style result");
        return;
    };

    let (_, cont_on, _, _) = style_layers(style_idx);

    // Remove existing contour/label entities for this surface
    let contour_layers = [
        format!("{surface_name}-CONTOUR-MINOR"),
        format!("{surface_name}-CONTOUR-MAJOR"),
        format!("{surface_name}-CONTOUR-LABEL"),
    ];
    let mut to_remove: Vec<ocs_plugin_api::host::Handle> = Vec::new();
    for lname in &contour_layers {
        let mut off = 0u64;
        loop {
            let q = format!(r#"{{"layer":"{lname}","limit":500,"offset":{off}}}"#);
            let page = match host.query_entities(&q) { Ok(p) => p, Err(_) => break };
            for e in &page.entities {
                let h = match e {
                    EntityType::LwPolyline(p) => p.common.handle,
                    EntityType::Text(t)       => t.common.handle,
                    EntityType::Line(l)       => l.common.handle,
                    _ => continue,
                };
                to_remove.push(h);
            }
            match page.next_offset { Some(n) => off = n, None => break }
        }
    }
    for h in to_remove { host.remove_entity(h); }

    // Generate contours if the new style includes them
    if cont_on && minor_interval > 0.0 {
        // Read triangles from the block faces
        let block_name = format!("GEOTINSRF_{surface_name}");
        let tin_layer = format!("{surface_name}-TIN");
        let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
        let mut z_min = f64::MAX;
        let mut z_max = f64::MIN;
        // Faces are inside the block def; query by layer name
        let mut off = 0u64;
        loop {
            let q = format!(r#"{{"type":"3DFACE","layer":"{tin_layer}","limit":500,"offset":{off}}}"#);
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
        let _ = block_name;

        if !tris.is_empty() && z_min < z_max {
            let eps = 1e-9;
            let first = (z_min / minor_interval).ceil() * minor_interval;
            let last  = (z_max / minor_interval).floor() * minor_interval;
            let mut level = first;
            let mut idx = 0usize;
            while level <= last + eps {
                let is_major = idx % major_every == 0;
                let layer = if is_major {
                    format!("{surface_name}-CONTOUR-MAJOR")
                } else {
                    format!("{surface_name}-CONTOUR-MINOR")
                };
                let mut segs: Vec<([f64; 2], [f64; 2])> = Vec::new();
                for tri in &tris {
                    if let Some((a, b)) = slice_triangle(tri, level) { segs.push((a, b)); }
                }
                for chain in chain_segments(segs) {
                    if chain.len() < 2 { continue; }
                    let mut pl = LwPolyline::new();
                    pl.common.layer = layer.clone();
                    pl.elevation = level;
                    pl.vertices = chain.iter().map(|p| LwVertex::from_coords(p[0], p[1])).collect();
                    host.add_entity(EntityType::LwPolyline(pl));
                    if is_major {
                        let (texts, _) = build_contour_labels(&chain, level, 20.0, 0.3, 0);
                        for txt in texts {
                            let mut t = txt;
                            t.common.layer = format!("{surface_name}-CONTOUR-LABEL");
                            host.add_entity(EntityType::Text(t));
                        }
                    }
                }
                level += minor_interval;
                idx += 1;
            }
            host.push_info(&format!("_TIN_STYLE_APPLY: contours generated ({} tris, {:.3}m interval)", tris.len(), minor_interval));
        }
    }

    apply_tin_style(host, &surface_name, style_idx);

    // Update XDATA with new style index
    let handle_opt = find_tin_surfaces(host).into_iter()
        .find(|(_, n)| n == &surface_name)
        .map(|(h, _)| h);
    if let Some(h) = handle_opt {
        let mut rec = ExtendedDataRecord::new("TINSURFACE");
        rec.values.push(XDataValue::String(surface_name.clone()));
        rec.values.push(XDataValue::Integer16(style_idx as i16));
        host.write_record(h, rec);
    }
    host.push_info(&format!(
        "TIN_STYLE: '{surface_name}' set to '{}'", STYLE_NAMES[style_idx]
    ));
}

struct TinStyleCommand {
    surfaces: Vec<String>,
    first_style: usize,
    applied: bool,
}

impl InteractiveCommand for TinStyleCommand {
    fn prompt(&self) -> String { "Choose surface and style in dialog".to_string() }
    fn on_point(&mut self, _pt: [f64; 3]) -> CommandStep { CommandStep::Done }

    fn modal_dialog(&self) -> Option<DialogDef> {
        if self.applied { return None; }
        Some(DialogDef::new("Surface Display Style")
            .with_control(DialogControl::Choice {
                id: "surface".to_string(),
                label: "Surface".to_string(),
                options: self.surfaces.clone(),
                default_index: 0,
            })
            .with_control(DialogControl::Choice {
                id: "style".to_string(),
                label: "Display style".to_string(),
                options: STYLE_NAMES.iter().map(|s| s.to_string()).collect(),
                default_index: self.first_style,
            })
            .with_control(DialogControl::Number {
                id: "minor_interval".to_string(),
                label: "Minor contour interval m (used when style includes contours)".to_string(),
                default: 0.5,
                min: Some(0.001),
                max: None,
                step: Some(0.25),
            })
            .with_control(DialogControl::Number {
                id: "major_every".to_string(),
                label: "Major every N minor contours".to_string(),
                default: 5.0,
                min: Some(1.0),
                max: None,
                step: Some(1.0),
            })
            .submit_label("Apply"))
    }

    fn on_dialog_response(&mut self, response: DialogResponse) -> CommandStep {
        if self.applied {
            return CommandStep::Done;
        }
        let values = match response {
            DialogResponse::Cancelled => return CommandStep::Cancel,
            DialogResponse::Submitted(v) => v,
        };
        let surface_idx = match values.get("surface") {
            Some(DialogValue::Choice { index, .. }) => *index,
            _ => 0,
        };
        let style_idx = match values.get("style") {
            Some(DialogValue::Choice { index, .. }) => *index,
            _ => 0,
        };
        let minor_interval = match values.get("minor_interval") {
            Some(DialogValue::Number(v)) if *v > 0.0 => *v,
            _ => 0.5,
        };
        let major_every = match values.get("major_every") {
            Some(DialogValue::Number(v)) if *v >= 1.0 => v.round() as usize,
            _ => 5,
        };
        let name = self.surfaces.get(surface_idx).cloned().unwrap_or_default();
        TIN_STYLE_RESULT.with(|r| *r.borrow_mut() = Some((name, style_idx, minor_interval, major_every)));
        self.applied = true;
        CommandStep::Dispatch("_TIN_STYLE_APPLY".to_string())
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
            if !is_surface_sublayer(&p.common.layer) {
                pts.push(([p.location.x, p.location.y, p.location.z], p.common.layer.clone()));
            }
        }
    });

    // Include ALL LINE endpoints — survey breaklines carry Z data even when
    // the DXF looks flat in plan view (Z can legitimately be 0 on flat sites).
    query_all(host, "LINE", &mut |e| {
        if let EntityType::Line(l) = e {
            let layer = l.common.layer.clone();
            if is_surface_sublayer(&layer) { return; }
            pts.push(([l.start.x, l.start.y, l.start.z], layer.clone()));
            pts.push(([l.end.x,   l.end.y,   l.end.z],   layer.clone()));
            densify_segment(l.start.x, l.start.y, l.start.z,
                            l.end.x,   l.end.y,   l.end.z,
                            0.5, &layer, &mut pts);
        }
    });

    query_all(host, "LWPOLYLINE", &mut |e| {
        if let EntityType::LwPolyline(pl) = e {
            let layer = pl.common.layer.clone();
            if is_surface_sublayer(&layer) { return; }
            let z = pl.elevation;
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
        if is_surface_sublayer(&layer) { return; }
        for w in verts.windows(2) {
            pts.push((w[0], layer.clone()));
            densify_segment(w[0][0], w[0][1], w[0][2],
                            w[1][0], w[1][1], w[1][2],
                            0.5, &layer, &mut pts);
        }
        if let Some(last) = verts.last() { pts.push((*last, layer)); }
    });

    // Skip 3DFACEs entirely — they are triangulated output, not survey input
    // (and they're inside blocks now, so they won't appear in a flat query anyway)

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
            if is_surface_sublayer(&l.common.layer) { return; }
            blines.push(vec![
                [l.start.x, l.start.y, l.start.z],
                [l.end.x,   l.end.y,   l.end.z],
            ]);
        }
    });

    query_all(host, "LWPOLYLINE", &mut |e| {
        if let EntityType::LwPolyline(pl) = e {
            if is_surface_sublayer(&pl.common.layer) { return; }
            let z = pl.elevation;
            let pts: Vec<[f64; 3]> = pl.vertices.iter()
                .map(|v| [v.location.x, v.location.y, z])
                .collect();
            if pts.len() >= 2 { blines.push(pts); }
        }
    });

    query_all(host, "POLYLINE", &mut |e| {
        let (layer, pts): (String, Vec<[f64; 3]>) = match e {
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
        if is_surface_sublayer(&layer) { return; }
        if pts.len() >= 2 { blines.push(pts); }
    });

    // OCS reports 3D polylines as POLYLINE3D — query explicitly since "POLYLINE"
    // type filter may not match POLYLINE3D entities in all OCS versions.
    query_all(host, "POLYLINE3D", &mut |e| {
        if let EntityType::Polyline3D(pl) = e {
            if is_surface_sublayer(&pl.common.layer) { return; }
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

// ═══════════════════════════════════════════════════════════════════════════════
// POINT CLOUD — helpers
// ═══════════════════════════════════════════════════════════════════════════════

/// Load all .las/.laz files from a folder into the global PC state.
fn pc_load_folder(folder: &str, cell_m: f64, classes: &[u8]) -> Result<usize, String> {
    let entries = std::fs::read_dir(folder)
        .map_err(|e| format!("Cannot read folder: {e}"))?;

    let mut all: Vec<PcPoint> = Vec::new();

    for entry in entries.flatten() {
        let path = entry.path();
        let ext = path.extension().and_then(|s| s.to_str()).unwrap_or("").to_lowercase();
        if ext != "las" && ext != "laz" { continue; }

        let path_str = path.to_string_lossy().to_string();
        let pts = load_las_file(&path_str, classes)?;
        all.extend(pts);
    }

    if all.is_empty() {
        return Err("No LAS/LAZ files found or no points matched the class filter".to_string());
    }

    let z_min = all.iter().map(|p| p.z).fold(f64::MAX, f64::min);
    let z_max = all.iter().map(|p| p.z).fold(f64::MIN, f64::max);

    // Spatial-grid decimation for display
    PC.with(|pc| {
        let mut state = pc.borrow_mut();
        state.points = all;
        state.z_min = z_min;
        state.z_max = z_max;
    });

    Ok(PC.with(|pc| pc.borrow().points.len()))
}

/// Read a single LAS/LAZ file, optionally filtering by classification.
fn load_las_file(path: &str, classes: &[u8]) -> Result<Vec<PcPoint>, String> {
    let mut reader = las::Reader::from_path(path)
        .map_err(|e| format!("Failed to open {path}: {e}"))?;

    let mut pts: Vec<PcPoint> = Vec::new();
    for wrapped in reader.points() {
        let p = wrapped.map_err(|e| format!("Read error: {e}"))?;
        let cls: u8 = u8::from(p.classification);
        if !classes.is_empty() && !classes.contains(&cls) { continue; }
        let (r, g, b) = match p.color {
            Some(c) => ((c.red >> 8) as u8, (c.green >> 8) as u8, (c.blue >> 8) as u8),
            None    => (200, 200, 200),
        };
        pts.push(PcPoint { x: p.x, y: p.y, z: p.z, r, g, b,
                           intensity: p.intensity, classification: cls });
    }
    Ok(pts)
}

/// Keep at most one point per grid cell (first encountered).
fn decimate_grid(pts: &[PcPoint], cell: f64) -> Vec<&PcPoint> {
    let mut seen: HashMap<(i64, i64), ()> = HashMap::new();
    let mut out: Vec<&PcPoint> = Vec::new();
    for p in pts {
        let key = ((p.x / cell).floor() as i64, (p.y / cell).floor() as i64);
        if seen.insert(key, ()).is_none() {
            out.push(p);
        }
    }
    out
}

/// Map a point to its display colour based on the current mode.
fn pc_point_color(p: &PcPoint, mode: PcDisplayMode, z_min: f64, z_max: f64) -> Color {
    match mode {
        PcDisplayMode::Rgb => Color::from_rgb(p.r, p.g, p.b),

        PcDisplayMode::Intensity => {
            let v = (p.intensity as f64 / 65535.0 * 255.0) as u8;
            Color::from_rgb(v, v, v)
        }

        PcDisplayMode::Classification => {
            let (r, g, b): (u8, u8, u8) = match p.classification {
                0 | 1 => (128, 128, 128), // unclassified
                2     => (139, 115,  85), // ground — tan/brown
                3     => (144, 238, 144), // low veg — light green
                4     => ( 34, 139,  34), // medium veg — forest green
                5     => (  0,  80,   0), // high veg — dark green
                6     => (220,  50,  50), // building — red
                7     => (255,   0, 255), // noise — magenta
                9     => ( 64, 164, 223), // water — blue
                17    => (255, 165,   0), // bridge — orange
                18    => (255, 255,   0), // high noise — yellow
                _     => (200, 200, 200),
            };
            Color::from_rgb(r, g, b)
        }

        PcDisplayMode::Elevation => {
            let t = if z_max > z_min { ((p.z - z_min) / (z_max - z_min)).clamp(0.0, 1.0) } else { 0.5 };
            // blue → cyan → green → yellow → red
            let (r, g, b) = elevation_hue(t);
            Color::from_rgb(r, g, b)
        }

        PcDisplayMode::Normal => {
            // No normals in standard LAS — use intensity as a proxy
            let v = (p.intensity as f64 / 65535.0 * 255.0) as u8;
            Color::from_rgb(v, 200, 255u8.saturating_sub(v))
        }
    }
}

fn elevation_hue(t: f64) -> (u8, u8, u8) {
    // 4-stop gradient: blue(0) → cyan(0.25) → green(0.5) → yellow(0.75) → red(1)
    let stops: [(f64, (u8,u8,u8)); 5] = [
        (0.00, ( 0,   0, 255)),
        (0.25, ( 0, 255, 255)),
        (0.50, ( 0, 255,   0)),
        (0.75, (255, 255,   0)),
        (1.00, (255,   0,   0)),
    ];
    let i = stops.partition_point(|(s,_)| *s < t).saturating_sub(1).min(3);
    let (t0, c0) = stops[i];
    let (t1, c1) = stops[i + 1];
    let f = ((t - t0) / (t1 - t0)).clamp(0.0, 1.0);
    let lerp = |a: u8, b: u8| (a as f64 + f * (b as f64 - a as f64)).round() as u8;
    (lerp(c0.0, c1.0), lerp(c0.1, c1.1), lerp(c0.2, c1.2))
}

/// Build OCS Point entities from decimated cloud with the current display mode.
fn pc_build_entities(cell_m: f64) -> Vec<EntityType> {
    PC.with(|pc| {
        let state = pc.borrow();
        let display_pts = decimate_grid(&state.points, cell_m);
        let mode = state.display_mode;
        let (z_min, z_max) = (state.z_min, state.z_max);

        display_pts.iter().map(|p| {
            let col = pc_point_color(p, mode, z_min, z_max);
            let mut pt = OcsPoint::new();
            pt.location = Vector3::new(p.x, p.y, p.z);
            pt.common.layer = "PC_POINTS".to_string();
            pt.common.color = col;
            EntityType::Point(pt)
        }).collect()
    })
}

/// Delete all existing entities on a given layer.
fn pc_clear_layer(host: &mut dyn HostApi, layer: &str) {
    use ocs_plugin_api::host::document::Handle;
    let mut handles: Vec<Handle> = Vec::new();
    let mut off = 0u64;
    loop {
        let q = format!(r#"{{"layer":"{layer}","limit":2000,"offset":{off}}}"#);
        match host.query_entities(&q) {
            Ok(batch) if !batch.entities.is_empty() => {
                for e in &batch.entities {
                    handles.push(e.common().handle);
                }
                if batch.entities.len() < 2000 { break; }
                off += 2000;
            }
            _ => break,
        }
    }
    for h in handles {
        let _ = host.remove_entity(h);
    }
}

fn pc_clear_points(host: &mut dyn HostApi)  { pc_clear_layer(host, "PC_POINTS"); }
fn pc_clear_section(host: &mut dyn HostApi) { pc_clear_layer(host, "PC_SECTION"); }

fn cmd_pc_clear(host: &mut dyn HostApi) {
    pc_clear_points(host);
    pc_clear_section(host);
    PC.with(|pc| pc.borrow_mut().points.clear());
    host.push_info("Point cloud cleared.");
}

// ── Slice a point cloud along a section line ──────────────────────────────────

struct SectionResult {
    /// Points projected into section space: (along, elevation)
    pts: Vec<[f64; 2]>,
    /// World origin of the section (first picked point)
    origin: [f64; 3],
    /// Unit vector along the section line in world XY
    dir: [f64; 2],
}

fn pc_slice_section(
    ax: f64, ay: f64, bx: f64, by: f64,
    half_width: f64,
) -> SectionResult {
    let dx = bx - ax;
    let dy = by - ay;
    let len = (dx * dx + dy * dy).sqrt().max(1e-9);
    let (ux, uy) = (dx / len, dy / len);

    let pts = PC.with(|pc| {
        let state = pc.borrow();
        let snap_cls = state.snap_classes.clone();
        state.points.iter()
            .filter(|p| {
                if !snap_cls.is_empty() && !snap_cls.contains(&p.classification) { return false; }
                let px = p.x - ax;
                let py = p.y - ay;
                let along = px * ux + py * uy;
                let perp  = (px * uy - py * ux).abs();
                along >= -0.5 && along <= len + 0.5 && perp <= half_width
            })
            .map(|p| {
                let px = p.x - ax;
                let py = p.y - ay;
                let along = px * ux + py * uy;
                [along, p.z]
            })
            .collect::<Vec<_>>()
    });

    SectionResult { pts, origin: [ax, ay, 0.0], dir: [ux, uy] }
}

// ═══════════════════════════════════════════════════════════════════════════════
// POINT CLOUD — commands
// ═══════════════════════════════════════════════════════════════════════════════

// ── PC_LOAD ───────────────────────────────────────────────────────────────────

struct PcLoadCommand;
impl PcLoadCommand { fn new() -> Self { Self } }

impl InteractiveCommand for PcLoadCommand {
    fn prompt(&self) -> String { "Set options in dialog to load point cloud tiles".to_string() }
    fn on_point(&mut self, _pt: [f64; 3]) -> CommandStep { CommandStep::Done }

    fn modal_dialog(&self) -> Option<DialogDef> {
        Some(DialogDef::new("Load Point Cloud Tiles")
            .with_control(DialogControl::InfoText {
                text: "Confirm the tile folder path and options, then click Load.".to_string(),
                align_h: None,
            })
            .with_control(DialogControl::Text {
                id: "folder".to_string(),
                label: "Tile folder path".to_string(),
                default: String::new(),
            })
            .with_control(DialogControl::Number {
                id: "cell_m".to_string(),
                label: "Display decimation m per cell (0.05 dense – 0.5 sparse)".to_string(),
                default: 0.1, min: Some(0.01), max: Some(2.0), step: Some(0.05),
            })
            .with_control(DialogControl::Choice {
                id: "class_filter".to_string(),
                label: "Show / snap classes".to_string(),
                options: vec![
                    "All classes".to_string(),
                    "Ground only (class 2)".to_string(),
                    "Ground + Low veg (2,3)".to_string(),
                    "Ground + Buildings (2,6)".to_string(),
                    "Buildings only (class 6)".to_string(),
                    "Unclassified + Ground (1,2)".to_string(),
                ],
                default_index: 0,
            })
            .with_control(DialogControl::Choice {
                id: "display_mode".to_string(),
                label: "Display colour".to_string(),
                options: vec![
                    "Elevation (heatmap)".to_string(),
                    "RGB (scan colour)".to_string(),
                    "Intensity".to_string(),
                    "Classification".to_string(),
                ],
                default_index: 0,
            })
            .submit_label("Load"))
    }

    fn on_dialog_response(&mut self, resp: DialogResponse) -> CommandStep {
        let values = match resp {
            DialogResponse::Submitted(v) => v,
            _ => return CommandStep::Cancel,
        };

        let folder = match values.get("folder") {
            Some(DialogValue::Text(p)) if !p.trim().is_empty() => p.trim().to_string(),
            _ => return CommandStep::Cancel,
        };

        let cell_m = match values.get("cell_m") {
            Some(DialogValue::Number(v)) if *v > 0.0 => *v,
            _ => 0.1,
        };

        let classes: Vec<u8> = match values.get("class_filter") {
            Some(DialogValue::Choice { index, .. }) => match index {
                1 => vec![2],
                2 => vec![2, 3],
                3 => vec![2, 6],
                4 => vec![6],
                5 => vec![1, 2],
                _ => vec![],
            },
            _ => vec![],
        };

        let display_mode = match values.get("display_mode") {
            Some(DialogValue::Choice { index, .. }) => match index {
                1 => PcDisplayMode::Rgb,
                2 => PcDisplayMode::Intensity,
                3 => PcDisplayMode::Classification,
                _ => PcDisplayMode::Elevation,
            },
            _ => PcDisplayMode::Elevation,
        };

        match pc_load_folder(&folder, cell_m, &classes) {
            Err(e) => {
                PC_LAST_MSG.with(|m| *m.borrow_mut() = format!("PC_LOAD failed: {e}"));
                return CommandStep::Dispatch("_PC_ERR".to_string());
            }
            Ok(n) => {
                PC_LAST_MSG.with(|m| *m.borrow_mut() = format!("Loaded {n} points from {folder}"));
            }
        }

        PC.with(|pc| {
            let mut state = pc.borrow_mut();
            state.display_mode = display_mode;
            state.snap_classes = classes;
            state.decimation_cell = cell_m;
        });

        let count = PC.with(|pc| pc.borrow().points.len());
        PC_LAST_MSG.with(|m| *m.borrow_mut() = format!("Loaded {count} points — placing entities…"));

        CommandStep::CommitManyAndEnd(pc_build_entities(cell_m))
    }
}

// ── PC_DISPLAY ────────────────────────────────────────────────────────────────

struct PcDisplayCommand;
impl PcDisplayCommand { fn new() -> Self { Self } }

impl InteractiveCommand for PcDisplayCommand {
    fn prompt(&self) -> String { "Choose display mode in dialog".to_string() }
    fn on_point(&mut self, _pt: [f64; 3]) -> CommandStep { CommandStep::Done }

    fn modal_dialog(&self) -> Option<DialogDef> {
        Some(DialogDef::new("Change Point Cloud Display Mode")
            .with_control(DialogControl::Choice {
                id: "display_mode".to_string(),
                label: "Display colour".to_string(),
                options: vec![
                    "Elevation (heatmap)".to_string(),
                    "RGB (scan colour)".to_string(),
                    "Intensity".to_string(),
                    "Classification".to_string(),
                    "Normal (intensity proxy)".to_string(),
                ],
                default_index: 0,
            })
            .with_control(DialogControl::Number {
                id: "cell_m".to_string(),
                label: "Decimation cell size m".to_string(),
                default: 0.1, min: Some(0.01), max: Some(2.0), step: Some(0.05),
            })
            .submit_label("Apply"))
    }

    fn on_dialog_response(&mut self, resp: DialogResponse) -> CommandStep {
        let values = match resp {
            DialogResponse::Submitted(v) => v,
            _ => return CommandStep::Cancel,
        };

        let mode = match values.get("display_mode") {
            Some(DialogValue::Choice { index, .. }) => match index {
                1 => PcDisplayMode::Rgb,
                2 => PcDisplayMode::Intensity,
                3 => PcDisplayMode::Classification,
                4 => PcDisplayMode::Normal,
                _ => PcDisplayMode::Elevation,
            },
            _ => PcDisplayMode::Elevation,
        };
        let cell_m = match values.get("cell_m") {
            Some(DialogValue::Number(v)) if *v > 0.0 => *v,
            _ => 0.1,
        };

        if PC.with(|pc| pc.borrow().points.is_empty()) {
            return CommandStep::Cancel;
        }

        PC.with(|pc| {
            let mut s = pc.borrow_mut();
            s.display_mode = mode;
            s.decimation_cell = cell_m;
        });

        CommandStep::CommitManyAndEnd(pc_build_entities(cell_m))
    }
}

// ── PC_CLASS ──────────────────────────────────────────────────────────────────

struct PcClassCommand;
impl PcClassCommand { fn new() -> Self { Self } }

impl InteractiveCommand for PcClassCommand {
    fn prompt(&self) -> String { "Choose snap class filter in dialog".to_string() }
    fn on_point(&mut self, _pt: [f64; 3]) -> CommandStep { CommandStep::Done }

    fn modal_dialog(&self) -> Option<DialogDef> {
        Some(DialogDef::new("Snap / Display Class Filter")
            .with_control(DialogControl::Choice {
                id: "class_filter".to_string(),
                label: "Show and snap to".to_string(),
                options: vec![
                    "All classes".to_string(),
                    "Ground only (class 2)".to_string(),
                    "Ground + Low veg (2,3)".to_string(),
                    "Ground + Buildings (2,6)".to_string(),
                    "Buildings only (class 6)".to_string(),
                    "Water (class 9)".to_string(),
                    "Unclassified (class 1)".to_string(),
                ],
                default_index: 1,
            })
            .submit_label("Apply"))
    }

    fn on_dialog_response(&mut self, resp: DialogResponse) -> CommandStep {
        let values = match resp {
            DialogResponse::Submitted(v) => v,
            _ => return CommandStep::Cancel,
        };

        let classes: Vec<u8> = match values.get("class_filter") {
            Some(DialogValue::Choice { index, .. }) => match index {
                1 => vec![2],
                2 => vec![2, 3],
                3 => vec![2, 6],
                4 => vec![6],
                5 => vec![9],
                6 => vec![1],
                _ => vec![],
            },
            _ => vec![],
        };

        if PC.with(|pc| pc.borrow().points.is_empty()) {
            return CommandStep::Cancel;
        }

        let cell_m = PC.with(|pc| pc.borrow().decimation_cell);
        PC.with(|pc| pc.borrow_mut().snap_classes = classes);

        CommandStep::CommitManyAndEnd(pc_build_entities(cell_m))
    }
}

// ── PC_SECTION ────────────────────────────────────────────────────────────────

struct PcSectionCommand {
    /// First picked point (section start)
    start: Option<[f64; 3]>,
}
impl PcSectionCommand { fn new() -> Self { Self { start: None } } }

impl InteractiveCommand for PcSectionCommand {
    fn prompt(&self) -> String {
        match self.start {
            None    => "Pick section START point (or use dialog)".to_string(),
            Some(_) => "Pick section END point".to_string(),
        }
    }

    fn on_point(&mut self, pt: [f64; 3]) -> CommandStep {
        match self.start {
            None => {
                self.start = Some(pt);
                CommandStep::NeedPoint
            }
            Some(a) => {
                // Both points picked — show dialog for corridor/placement options
                let _ = a; // stored; dialog will ask for repeat of coords or we use them
                // For simplicity, store end and show the section dialog
                // We pass the section line through the dialog defaults
                self.start = Some(a); // keep start
                // Return NeedPoint would loop — instead open dialog via Dispatch workaround
                // The dialog modal_dialog is already shown; on_point switches to dialog flow
                // We'll store the second point and immediately trigger the dialog
                let _ = pt;
                CommandStep::Done
            }
        }
    }

    fn modal_dialog(&self) -> Option<DialogDef> {
        let (def_ax, def_ay) = self.start.map(|p| (p[0], p[1])).unwrap_or((0.0, 0.0));
        Some(DialogDef::new("Cross-Section from Point Cloud")
            .with_control(DialogControl::Number {
                id: "ax".to_string(), label: "Start X".to_string(),
                default: def_ax, min: None, max: None, step: Some(1.0),
            })
            .with_control(DialogControl::Number {
                id: "ay".to_string(), label: "Start Y".to_string(),
                default: def_ay, min: None, max: None, step: Some(1.0),
            })
            .with_control(DialogControl::Number {
                id: "bx".to_string(), label: "End X".to_string(),
                default: def_ax, min: None, max: None, step: Some(1.0),
            })
            .with_control(DialogControl::Number {
                id: "by".to_string(), label: "End Y".to_string(),
                default: def_ay, min: None, max: None, step: Some(1.0),
            })
            .with_control(DialogControl::Number {
                id: "half_width".to_string(),
                label: "Corridor half-width m (± distance from line)".to_string(),
                default: 0.5, min: Some(0.01), max: None, step: Some(0.1),
            })
            .with_control(DialogControl::Number {
                id: "offset_x".to_string(),
                label: "Place section: offset X m from start (0 = in-place)".to_string(),
                default: 0.0, min: None, max: None, step: Some(10.0),
            })
            .with_control(DialogControl::Number {
                id: "offset_y".to_string(),
                label: "Place section: offset Y m from start (0 = in-place)".to_string(),
                default: 0.0, min: None, max: None, step: Some(10.0),
            })
            .submit_label("Generate Section"))
    }

    fn on_dialog_response(&mut self, resp: DialogResponse) -> CommandStep {
        let values = match resp {
            DialogResponse::Submitted(v) => v,
            _ => return CommandStep::Cancel,
        };

        macro_rules! num {
            ($k:expr, $d:expr) => {
                match values.get($k) { Some(DialogValue::Number(v)) => *v, _ => $d }
            }
        }

        let ax = num!("ax", 0.0);
        let ay = num!("ay", 0.0);
        let bx = num!("bx", 0.0);
        let by = num!("by", 0.0);
        let half_width = num!("half_width", 0.5).max(0.01);
        let off_x = num!("offset_x", 0.0);
        let off_y = num!("offset_y", 0.0);

        if PC.with(|pc| pc.borrow().points.is_empty()) {
            return CommandStep::Cancel;
        }

        let result = pc_slice_section(ax, ay, bx, by, half_width);
        if result.pts.is_empty() { return CommandStep::Done; }

        let (z_min, z_max) = PC.with(|pc| (pc.borrow().z_min, pc.borrow().z_max));
        let orig_x = ax + off_x;
        let orig_y = ay + off_y;

        let entities: Vec<EntityType> = result.pts.iter().map(|[along, elev]| {
            let t = if z_max > z_min { ((elev - z_min) / (z_max - z_min)).clamp(0.0, 1.0) } else { 0.5 };
            let col = elevation_hue(t);
            let mut pt = OcsPoint::new();
            pt.location = Vector3::new(orig_x + along, orig_y, *elev);
            pt.common.layer = "PC_SECTION".to_string();
            pt.common.color = Color::from_rgb(col.0, col.1, col.2);
            EntityType::Point(pt)
        }).collect();

        CommandStep::CommitManyAndEnd(entities)
    }
}

// ── GEO_LOCATION — open built-in GEOGRAPHICLOCATION dialog ───────────────────

fn cmd_geo_location(host: &mut dyn HostApi) {
    let _ = host.run_command(CommandRequest::RunQuiet {
        line: "GEOGRAPHICLOCATION".to_string(),
    });
}

// ── GEO_BASEMAP — fetch and insert web basemap covering drawing extent ────────
//
// Auto-detects the drawing's bounding box from all entities, converts it from
// the drawing's CRS (default EPSG:27700 BNG) to WGS84, downloads XYZ tiles
// that cover the full extent, composites them into a single PNG, inserts it as
// a RasterImage at the correct WCS position, then sends it to the back via
// -DRAWORDER.

std::thread_local! {
    static BASEMAP_INSERTED: std::cell::Cell<bool> = std::cell::Cell::new(false);
}

fn cmd_geo_basemap(host: &mut dyn HostApi) {
    // ── Scan all entities to compute XY bounding box ─────────────────────────
    let mut min_e = f64::MAX;
    let mut min_n = f64::MAX;
    let mut max_e = f64::MIN;
    let mut max_n = f64::MIN;
    let mut count = 0u32;

    let mut update = |x: f64, y: f64| {
        min_e = min_e.min(x); max_e = max_e.max(x);
        min_n = min_n.min(y); max_n = max_n.max(y);
        count += 1;
    };

    let mut off = 0u64;
    loop {
        let q = format!(r#"{{"limit":2000,"offset":{off}}}"#);
        let page = match host.query_entities(&q) { Ok(p) => p, Err(_) => break };
        for e in &page.entities {
            match e {
                EntityType::Point(p)      => update(p.location.x, p.location.y),
                EntityType::Line(l)       => { update(l.start.x, l.start.y); update(l.end.x, l.end.y); }
                EntityType::LwPolyline(p) => { for v in &p.vertices { update(v.location.x, v.location.y); } }
                EntityType::Polyline(p)   => { for v in &p.vertices { update(v.location.x, v.location.y); } }
                EntityType::Polyline3D(p) => { for v in &p.vertices { update(v.position.x, v.position.y); } }
                EntityType::Face3D(f)     => {
                    update(f.first_corner.x,  f.first_corner.y);
                    update(f.second_corner.x, f.second_corner.y);
                    update(f.third_corner.x,  f.third_corner.y);
                }
                EntityType::RasterImage(r) => { update(r.insertion_point.x, r.insertion_point.y); }
                _ => {}
            }
        }
        match page.next_offset { Some(n) => off = n, None => break }
    }

    if count == 0 || min_e >= max_e || min_n >= max_n {
        host.push_error("GEO_BASEMAP: drawing is empty or has no geometry with XY extents.");
        return;
    }

    // Add 10% margin
    let dw = (max_e - min_e) * 0.1;
    let dh = (max_n - min_n) * 0.1;
    let bbox = [min_e - dw, min_n - dh, max_e + dw, max_n + dh];

    host.push_info(&format!(
        "GEO_BASEMAP: drawing extent E {:.0}–{:.0} N {:.0}–{:.0} ({count} vertices)",
        bbox[0], bbox[2], bbox[1], bbox[3]
    ));

    BASEMAP_INSERTED.with(|b| b.set(false));
    host.start_interactive(Box::new(GeoBasemapCommand { bbox }));

    // After the interactive command ends, send the new image to the back
    if BASEMAP_INSERTED.with(|b| b.get()) {
        let _ = host.run_command(CommandRequest::RunQuiet {
            line: "-DRAWORDER;L;;B;".to_string(),
        });
    }
}

struct GeoBasemapCommand {
    bbox: [f64; 4], // [min_e, min_n, max_e, max_n]
}

/// Built-in tile sources.  URLs use {z}/{x}/{y} or query-param variants.
const TILE_SOURCES: &[(&str, &str)] = &[
    ("OpenStreetMap (road)",        "https://tile.openstreetmap.org/{z}/{x}/{y}.png"),
    ("Google Maps (road)",          "https://mt1.google.com/vt/lyrs=m&x={x}&y={y}&z={z}"),
    ("Google Satellite",            "https://mt1.google.com/vt/lyrs=s&x={x}&y={y}&z={z}"),
    ("Google Hybrid",               "https://mt1.google.com/vt/lyrs=y&x={x}&y={y}&z={z}"),
    ("Esri World Imagery (aerial)", "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}"),
];

impl InteractiveCommand for GeoBasemapCommand {
    fn prompt(&self) -> String { "Set basemap options in dialog".to_string() }
    fn on_point(&mut self, _pt: [f64; 3]) -> CommandStep { CommandStep::Done }

    fn modal_dialog(&self) -> Option<DialogDef> {
        let sources: Vec<String> = TILE_SOURCES.iter().map(|(name, _)| name.to_string()).collect();
        let bbox_text = format!(
            "Drawing bbox: E {:.0}\u{2013}{:.0}  N {:.0}\u{2013}{:.0}",
            self.bbox[0], self.bbox[2], self.bbox[1], self.bbox[3]
        );

        Some(DialogDef::new("Load Web Basemap")
            .with_control(DialogControl::InfoText { text: bbox_text, align_h: None })
            .with_control(DialogControl::Choice {
                id: "source".to_string(),
                label: "Map source".to_string(),
                options: sources,
                default_index: 0,
            })
            .with_control(DialogControl::Number {
                id: "epsg".to_string(),
                label: "Drawing CRS (EPSG code)".to_string(),
                default: 27700.0, min: Some(1.0), max: Some(99999.0), step: Some(1.0),
            })
            .with_control(DialogControl::Number {
                id: "zoom".to_string(),
                label: "Zoom level (0 = auto, 8 city \u{2013} 18 building)".to_string(),
                default: 0.0, min: Some(0.0), max: Some(18.0), step: Some(1.0),
            })
            .with_control(DialogControl::Text {
                id: "layer".to_string(),
                label: "Layer name".to_string(),
                default: "BASEMAP".to_string(),
            })
            .submit_label("Download and insert"))
    }

    fn on_dialog_response(&mut self, resp: DialogResponse) -> CommandStep {
        let values = match resp {
            DialogResponse::Cancelled => return CommandStep::Cancel,
            DialogResponse::Submitted(v) => v,
        };

        let source_url = match values.get("source") {
            Some(DialogValue::Choice { index, .. }) =>
                TILE_SOURCES.get(*index).map(|(_, u)| *u).unwrap_or(TILE_SOURCES[0].1),
            _ => TILE_SOURCES[0].1,
        };
        let epsg = match values.get("epsg") {
            Some(DialogValue::Number(v)) => v.round().clamp(1.0, 99999.0) as u16,
            _ => 27700,
        };
        let zoom = match values.get("zoom") {
            Some(DialogValue::Number(v)) => v.round().clamp(0.0, 18.0) as u8,
            _ => 0,
        };
        let layer = match values.get("layer") {
            Some(DialogValue::Text(s)) if !s.trim().is_empty() => s.trim().to_string(),
            _ => "BASEMAP".to_string(),
        };

        let cache_dir = {
            let appdata = std::env::var("APPDATA").unwrap_or_else(|_| ".".to_string());
            std::path::PathBuf::from(appdata)
                .join("OpenCADStudio").join("plugins")
                .join("io.github.aphgm.geomatics").join("basemap_cache")
        };

        let [min_e, min_n, max_e, max_n] = self.bbox;

        match osm::fetch_basemap(source_url, epsg, min_e, min_n, max_e, max_n, zoom, &cache_dir) {
            Err(e) => {
                // Can't push errors from on_dialog_response (no host access)
                // Write to a temp file so cmd_geo_basemap can report it
                let _ = std::fs::write(
                    cache_dir.join("last_error.txt"),
                    &e,
                );
                CommandStep::Cancel
            }
            Ok(result) => {
                let png_path = result.png_path.to_string_lossy().to_string();
                let pxsz = result.pixel_size;

                let mut img = RasterImage::new(
                    &png_path,
                    Vector3::new(result.insert_x, result.insert_y, 0.0),
                    result.width_px as f64,
                    result.height_px as f64,
                );
                img.u_vector = Vector3::new(pxsz, 0.0, 0.0);
                img.v_vector = Vector3::new(0.0, pxsz, 0.0);
                img.flags = ImageDisplayFlags::SHOW_IMAGE;
                img.clipping_enabled = false;
                img.common.layer = layer;

                BASEMAP_INSERTED.with(|b| b.set(true));
                CommandStep::CommitAndEnd(EntityType::RasterImage(img))
            }
        }
    }
}

// ── GEO_ABOUT — show creator and tool information dialog ─────────────────────

struct GeoAboutCommand;
impl GeoAboutCommand { fn new() -> Self { Self } }

impl InteractiveCommand for GeoAboutCommand {
    fn prompt(&self) -> String { "Geomatics Tools — About".to_string() }
    fn on_point(&mut self, _pt: [f64; 3]) -> CommandStep { CommandStep::Done }

    fn modal_dialog(&self) -> Option<DialogDef> {
        Some(DialogDef::new("About Geomatics Tools")
            .with_control(DialogControl::InfoText {
                text: "Geomatics Tools for Open CAD Studio".to_string(),
                align_h: None,
            })
            .with_control(DialogControl::InfoText {
                text: "Built and open for edit and update as per user requirement.".to_string(),
                align_h: None,
            })
            .with_control(DialogControl::InfoText {
                text: "\u{2500}\u{2500}\u{2500}\u{2500}\u{2500}\u{2500}\u{2500}\u{2500}\u{2500}\u{2500}\u{2500}\u{2500}\u{2500}\u{2500}\u{2500}".to_string(),
                align_h: None,
            })
            .with_control(DialogControl::InfoText {
                text: "Creator: Arun Prashad Hariharan".to_string(),
                align_h: None,
            })
            .with_control(DialogControl::InfoText {
                text: "Email: arunprashadh@gmail.com".to_string(),
                align_h: None,
            })
            .with_control(DialogControl::InfoText {
                text: "LinkedIn: linkedin.com/in/arun-prashad-hariharan".to_string(),
                align_h: None,
            })
            .submit_label("Close"))
    }

    fn on_dialog_response(&mut self, _resp: DialogResponse) -> CommandStep {
        CommandStep::Done
    }
}

fn cmd_geo_about(host: &mut dyn HostApi) {
    host.start_interactive(Box::new(GeoAboutCommand::new()));
}
