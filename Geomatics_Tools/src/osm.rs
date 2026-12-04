//! OSM/web-map tile fetching for GEO_BASEMAP.
//!
//! Given a bounding box in any projected EPSG CRS (e.g. 27700 BNG, UTM zones)
//! or in WGS84 (4326), downloads XYZ tiles that cover the area, composites
//! them into a single PNG, and returns the PNG path together with the
//! insertion coordinates and pixel scale in the original CRS units.

use std::f64::consts::PI;
use std::io::Read as IoRead;
use std::path::PathBuf;

// ── Web-Mercator math ─────────────────────────────────────────────────────────

/// Tile (x, y) for a lon/lat at zoom z (floor).
pub fn lon_lat_to_tile(lon_deg: f64, lat_deg: f64, z: u8) -> (i64, i64) {
    let n = 1i64 << z;
    let lat_r = lat_deg.to_radians();
    let x = ((lon_deg + 180.0) / 360.0 * n as f64).floor() as i64;
    let y = ((1.0 - (lat_r.tan() + 1.0 / lat_r.cos()).ln() / PI) / 2.0 * n as f64).floor() as i64;
    (x.clamp(0, n - 1), y.clamp(0, n - 1))
}

/// Top-left (NW) lon/lat corner of tile (tx, ty) at zoom z.
pub fn tile_nw_lonlat(tx: i64, ty: i64, z: u8) -> (f64, f64) {
    let n = (1i64 << z) as f64;
    let lon = tx as f64 / n * 360.0 - 180.0;
    let lat = (PI * (1.0 - 2.0 * ty as f64 / n)).sinh().atan().to_degrees();
    (lon, lat)
}

/// Approximate ground metres per pixel at `lat_deg` for zoom `z`.
pub fn pixel_size_m(lat_deg: f64, z: u8) -> f64 {
    156_543.033_928 * lat_deg.to_radians().cos() / (1u32 << z) as f64
}

/// Pick a zoom level so that the bbox is covered by at most `max_tiles` tiles.
pub fn auto_zoom(lon0: f64, lat0: f64, lon1: f64, lat1: f64, max_tiles: u32) -> u8 {
    for z in (8u8..=19).rev() {
        let (tx0, ty0) = lon_lat_to_tile(lon0.min(lon1), lat0.min(lat1), z);
        let (tx1, ty1) = lon_lat_to_tile(lon0.max(lon1), lat0.max(lat1), z);
        // ty0 is the northern tile (smaller y), ty1 is the southern tile
        let cols = (tx1 - tx0 + 1) as u32;
        let rows = (ty1 - ty0 + 1).unsigned_abs() as u32 + 1;
        if cols * rows <= max_tiles {
            return z;
        }
    }
    8
}

// ── EPSG → WGS84 conversion ───────────────────────────────────────────────────

/// Convert a point in `epsg` projected CRS to (longitude, latitude) in WGS84.
/// Returns an error string if the EPSG code is not in the proj4rs table.
pub fn epsg_to_lonlat(epsg: u16, x: f64, y: f64) -> Result<(f64, f64), String> {
    if epsg == 4326 {
        return Ok((x, y)); // already lon/lat
    }
    let src = proj4rs::Proj::from_epsg_code(epsg)
        .map_err(|_| format!("EPSG:{epsg} not found in projection table"))?;
    let wgs84 = proj4rs::Proj::from_epsg_code(4326).unwrap();
    let mut pt = (x, y, 0.0_f64);
    proj4rs::transform::transform(&src, &wgs84, &mut pt)
        .map_err(|e| format!("EPSG:{epsg} → WGS84 transform error: {e}"))?;
    Ok((pt.0.to_degrees(), pt.1.to_degrees()))
}

/// Convert WGS84 lon/lat back to `epsg` projected CRS.
pub fn lonlat_to_epsg(epsg: u16, lon: f64, lat: f64) -> Result<(f64, f64), String> {
    if epsg == 4326 {
        return Ok((lon, lat));
    }
    let dst = proj4rs::Proj::from_epsg_code(epsg)
        .map_err(|_| format!("EPSG:{epsg} not found"))?;
    let wgs84 = proj4rs::Proj::from_epsg_code(4326).unwrap();
    let mut pt = (lon.to_radians(), lat.to_radians(), 0.0_f64);
    proj4rs::transform::transform(&wgs84, &dst, &mut pt)
        .map_err(|e| format!("WGS84 → EPSG:{epsg} transform error: {e}"))?;
    Ok((pt.0, pt.1))
}

// ── Tile fetch ────────────────────────────────────────────────────────────────

fn fetch_tile(url_template: &str, tx: i64, ty: i64, z: u8) -> Result<image::RgbaImage, String> {
    let url = url_template
        .replace("{z}", &z.to_string())
        .replace("{x}", &tx.to_string())
        .replace("{y}", &ty.to_string());

    let resp = ureq::get(&url)
        .header("User-Agent", "geomatics-tools-ocs-plugin/0.1")
        .call()
        .map_err(|e| format!("tile fetch: {e}"))?;

    let mut buf = Vec::new();
    resp.into_body().into_reader().read_to_end(&mut buf)
        .map_err(|e| format!("tile read: {e}"))?;

    // Auto-detect: OSM = PNG, Google/Esri = JPEG
    let img = image::load_from_memory(&buf)
        .map_err(|e| format!("tile decode: {e}"))?;
    Ok(img.to_rgba8())
}

// ── Result ────────────────────────────────────────────────────────────────────

pub struct BasemapResult {
    pub png_path:   PathBuf,
    /// WCS insertion point (SW corner of image) in the original CRS units.
    pub insert_x:   f64,
    pub insert_y:   f64,
    /// Pixel size in CRS units (metres for projected; degrees for EPSG:4326).
    pub pixel_size: f64,
    pub width_px:   u32,
    pub height_px:  u32,
    pub zoom:       u8,
    pub tile_count: u32,
}

// ── Main entry point ──────────────────────────────────────────────────────────

/// Fetch tiles that cover `[min_e, min_n] – [max_e, max_n]` in `epsg` CRS,
/// composite into one PNG, return placement data in that CRS.
///
/// `zoom` = 0 → auto-select to fit within 64 tiles.
pub fn fetch_basemap(
    url_template: &str,
    epsg:    u16,
    min_e:   f64,
    min_n:   f64,
    max_e:   f64,
    max_n:   f64,
    zoom:    u8,       // 0 = auto
    cache_dir: &std::path::Path,
) -> Result<BasemapResult, String> {
    // Convert all four corners to WGS84 (handles rotated / skewed CRS)
    let (lon_sw, lat_sw) = epsg_to_lonlat(epsg, min_e, min_n)?;
    let (lon_ne, lat_ne) = epsg_to_lonlat(epsg, max_e, max_n)?;
    let (lon_nw, lat_nw) = epsg_to_lonlat(epsg, min_e, max_n)?;
    let (lon_se, lat_se) = epsg_to_lonlat(epsg, max_e, min_n)?;

    let lon_min = [lon_sw, lon_ne, lon_nw, lon_se].into_iter().fold(f64::MAX, f64::min);
    let lon_max = [lon_sw, lon_ne, lon_nw, lon_se].into_iter().fold(f64::MIN, f64::max);
    let lat_min = [lat_sw, lat_ne, lat_nw, lat_se].into_iter().fold(f64::MAX, f64::min);
    let lat_max = [lat_sw, lat_ne, lat_nw, lat_se].into_iter().fold(f64::MIN, f64::max);
    let lat_centre = (lat_min + lat_max) / 2.0;

    let zoom = if zoom == 0 {
        auto_zoom(lon_min, lat_min, lon_max, lat_max, 64)
    } else {
        zoom
    };

    // Tile range covering the bbox (web mercator y increases downward)
    let (tx0, ty_north) = lon_lat_to_tile(lon_min, lat_max, zoom); // NW → smallest y
    let (tx1, ty_south) = lon_lat_to_tile(lon_max, lat_min, zoom); // SE → largest y

    let (ty0, ty1) = (ty_north.min(ty_south), ty_north.max(ty_south));
    let cols = (tx1 - tx0 + 1) as u32;
    let rows = (ty1 - ty0 + 1) as u32;
    let tile_count = cols * rows;

    if tile_count > 100 {
        return Err(format!(
            "Area too large: would need {tile_count} tiles at zoom {zoom}. \
             Choose a smaller zoom or a tighter drawing extent."
        ));
    }

    // Compose PNG canvas
    let w = cols * 256;
    let h = rows * 256;
    let mut canvas = image::RgbaImage::new(w, h);

    for ty in ty0..=ty1 {
        for tx in tx0..=tx1 {
            let tile = fetch_tile(url_template, tx, ty, zoom)?;
            let ox = ((tx - tx0) as u32) * 256;
            let oy = ((ty - ty0) as u32) * 256;
            for (px, py, pxl) in tile.enumerate_pixels() {
                canvas.put_pixel(ox + px, oy + py, *pxl);
            }
        }
    }

    // Write PNG
    std::fs::create_dir_all(cache_dir).map_err(|e| format!("cache dir: {e}"))?;
    let fname = format!("basemap_epsg{epsg}_z{zoom}_{tx0}_{ty0}.png");
    let png_path = cache_dir.join(&fname);
    canvas.save(&png_path).map_err(|e| format!("save PNG: {e}"))?;

    // Pixel size: metres per pixel at the centre latitude
    let pxsz_m = pixel_size_m(lat_centre, zoom);

    // The mosaic's NW corner in lon/lat
    let (nw_lon, nw_lat) = tile_nw_lonlat(tx0, ty0, zoom);
    // The mosaic's SW corner in lon/lat (bottom row's south edge = tile ty1+1 north)
    let (sw_lon, sw_lat) = tile_nw_lonlat(tx0, ty1 + 1, zoom);

    // Convert SW corner to the target EPSG CRS → insertion point
    let (ins_x, ins_y) = lonlat_to_epsg(epsg, sw_lon, sw_lat)?;

    // Pixel size in CRS units
    let pixel_size = if epsg == 4326 {
        // degrees per pixel (approximate at centre latitude)
        pxsz_m / 111_320.0
    } else {
        // metres per pixel — valid for projected CRS (BNG, UTM, etc.)
        pxsz_m
    };

    let _ = (nw_lon, nw_lat); // suppress unused warning

    Ok(BasemapResult {
        png_path,
        insert_x: ins_x,
        insert_y: ins_y,
        pixel_size,
        width_px: w,
        height_px: h,
        zoom,
        tile_count,
    })
}
