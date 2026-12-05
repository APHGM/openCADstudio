#!/usr/bin/env python3
"""Topology checker — reads entity JSON written by the Geomatics plugin,
outputs a JSON list of topology errors.

Usage:
    python topo_check.py <input.json> <output.json>
"""

import sys, json, math
from collections import defaultdict

GEOM_NOISE = 1e-9

# ── Vector helpers ─────────────────────────────────────────────────────────────

def cross3(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])

def normalize3(v):
    n = math.sqrt(v[0]**2+v[1]**2+v[2]**2)
    return (v[0]/n, v[1]/n, v[2]/n) if n > 1e-15 else v

def dist2(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1])

# ── OCS → WCS (arbitrary-axis algorithm) ─────────────────────────────────────

def ocs_axes(normal):
    nx, ny, nz = normal
    ref = (0.0,1.0,0.0) if (abs(nx)<1/64 and abs(ny)<1/64) else (0.0,0.0,1.0)
    ax = normalize3(cross3(ref, normal))
    ay = cross3(normal, ax)
    return ax, ay

def ocs_to_wcs_xy(oxy, elev, ax, ay, nv):
    x, y = oxy
    return (x*ax[0]+y*ay[0]+elev*nv[0],
            x*ax[1]+y*ay[1]+elev*nv[1])

# ── LWPOLYLINE flattening ──────────────────────────────────────────────────────

def flatten_lwpoly(vertices, closed, elevation, normal, sagitta):
    """Return flat WCS (x,y) list from LWPOLYLINE OCS data."""
    ax, ay = ocs_axes(normal)
    nv = normal
    n = len(vertices)
    pts = []
    for i in range(n):
        ox, oy, bulge = vertices[i]
        p1 = ocs_to_wcs_xy((ox,oy), elevation, ax, ay, nv)
        if not pts:
            pts.append(p1)
        ni = (i+1) % n
        if closed or i+1 < n:
            ox2, oy2, _ = vertices[ni]
            p2 = ocs_to_wcs_xy((ox2,oy2), elevation, ax, ay, nv)
            if abs(bulge) > 1e-12:
                chord = dist2(p1, p2)
                if chord > GEOM_NOISE:
                    r = chord*(bulge**2+1)/(4*abs(bulge))
                    mx, my = (p1[0]+p2[0])/2, (p1[1]+p2[1])/2
                    dx, dy = p2[0]-p1[0], p2[1]-p1[1]
                    d = 1/(2*bulge) - bulge/2
                    cx = mx - d*dy
                    cy = my + d*dx
                    sa = math.atan2(p1[1]-cy, p1[0]-cx)
                    ea = math.atan2(p2[1]-cy, p2[0]-cx)
                    ccw = bulge > 0
                    sweep = ((ea-sa) if ccw else (sa-ea)) % (2*math.pi)
                    if sweep <= GEOM_NOISE:
                        sweep = 2*math.pi
                    steps = max(2, min(1000, math.ceil(sweep*r/max(sagitta,1e-6))))
                    for k in range(1, steps+1):
                        a = sa + (sweep*k/steps if ccw else -sweep*k/steps)
                        pts.append((cx+r*math.cos(a), cy+r*math.sin(a)))
                else:
                    pts.append(p2)
            else:
                pts.append(p2)
    return pts

# ── Entity → segments + marker ─────────────────────────────────────────────────

def arc_pts_from_angles(cx, cy, r, start_deg, end_deg, sagitta):
    sa = math.radians(start_deg)
    ea = math.radians(end_deg)
    sweep = (ea-sa) % (2*math.pi)
    if sweep <= GEOM_NOISE:
        sweep = 2*math.pi
    steps = max(2, min(2000, math.ceil(sweep*r/max(sagitta,1e-6))))
    return [(cx+r*math.cos(sa+sweep*k/steps), cy+r*math.sin(sa+sweep*k/steps))
            for k in range(steps+1)]

def midpoint(pts):
    return (sum(p[0] for p in pts)/len(pts), sum(p[1] for p in pts)/len(pts))

def to_segs(pts, closed=False):
    segs = [(pts[i],pts[i+1]) for i in range(len(pts)-1) if dist2(pts[i],pts[i+1])>GEOM_NOISE]
    if closed and len(pts)>=2 and dist2(pts[-1],pts[0])>GEOM_NOISE:
        segs.append((pts[-1],pts[0]))
    return segs

def entity_to_flat(ent, sagitta):
    """Returns (segs, marker, closed) — segs are WCS segment pairs."""
    t = ent['type']
    if t == 'line':
        s = tuple(ent['start'][:2])
        e = tuple(ent['end'][:2])
        mk = ((s[0]+e[0])/2, (s[1]+e[1])/2)
        segs = [(s,e)] if dist2(s,e)>GEOM_NOISE else []
        return segs, mk, False

    if t == 'lwpolyline':
        verts = [(v[0],v[1],v[2] if len(v)>2 else 0.0) for v in ent['vertices']]
        closed = bool(ent.get('closed', False))
        elev = float(ent.get('elevation', 0.0))
        normal = tuple(ent.get('normal', [0,0,1]))
        pts = flatten_lwpoly(verts, closed, elev, normal, sagitta)
        mk = midpoint(pts) if pts else (0,0)
        return to_segs(pts, closed), mk, closed

    if t == 'arc':
        cx,cy = ent['center'][0], ent['center'][1]
        r = float(ent['radius'])
        pts = arc_pts_from_angles(cx, cy, r,
            ent.get('start_angle',0), ent.get('end_angle',360), sagitta)
        sa = math.radians(ent.get('start_angle',0))
        ea = math.radians(ent.get('end_angle',360))
        sweep = (ea-sa) % (2*math.pi) or 2*math.pi
        ma = sa + sweep/2
        mk = (cx+r*math.cos(ma), cy+r*math.sin(ma))
        return to_segs(pts, False), mk, False

    if t == 'circle':
        cx,cy = ent['center'][0], ent['center'][1]
        r = float(ent['radius'])
        pts = arc_pts_from_angles(cx, cy, r, 0, 360, sagitta)
        return to_segs(pts, True), (cx,cy), True

    if t == 'point':
        xy = (ent['location'][0], ent['location'][1])
        return [], xy, False

    return [], (0,0), False

# ── Duplicate detection ────────────────────────────────────────────────────────

def canonical(ent):
    t = ent['type']
    if t == 'point':
        return f"pt:{ent['location'][0]:.6f}:{ent['location'][1]:.6f}"
    if t == 'circle':
        c = ent['center']
        return f"circle:{c[0]:.6f}:{c[1]:.6f}:{ent['radius']:.6f}"
    if t == 'arc':
        c = ent['center']
        sa = ent.get('start_angle',0) % 360
        ea = ent.get('end_angle',360) % 360
        return f"arc:{c[0]:.6f}:{c[1]:.6f}:{ent['radius']:.6f}:{sa:.4f}:{ea:.4f}"
    if t == 'line':
        s,e = ent['start'][:2], ent['end'][:2]
        fwd = f"{s[0]:.6f},{s[1]:.6f}|{e[0]:.6f},{e[1]:.6f}"
        rev = f"{e[0]:.6f},{e[1]:.6f}|{s[0]:.6f},{s[1]:.6f}"
        return f"line:{min(fwd,rev)}"
    if t == 'lwpolyline':
        verts = ent.get('vertices',[])
        chain = [f"{v[0]:.6f},{v[1]:.6f},{(v[2] if len(v)>2 else 0):.4f}" for v in verts]
        fwd = '|'.join(chain)
        rev = '|'.join(f"{v[0]:.6f},{v[1]:.6f},{-(v[2] if len(v)>2 else 0):.4f}" for v in reversed(verts))
        return f"poly:{min(fwd,rev)}"
    return str(ent)

def find_duplicates(entities, markers):
    groups = defaultdict(list)
    for i, ent in enumerate(entities):
        groups[canonical(ent)].append(i)
    out = []
    for indices in groups.values():
        if len(indices) < 2: continue
        keeper = entities[indices[0]]
        for idx in indices[1:]:
            m = markers[idx]
            out.append({'type':'duplicate','x':m[0],'y':m[1],
                'layer':entities[idx].get('layer',''),
                'detail':f"duplicate of {keeper.get('handle','')} on {keeper.get('layer','')}"})
    return out

# ── Zero-length ────────────────────────────────────────────────────────────────

def find_zero_length(entities, markers):
    out = []
    for ent, mk in zip(entities, markers):
        t = ent['type']
        h = ent.get('handle','')
        la = ent.get('layer','')
        if t in ('circle','arc'):
            if ent.get('radius',1) <= GEOM_NOISE:
                out.append({'type':'zero','x':mk[0],'y':mk[1],'layer':la,
                    'detail':f"zero-radius {t} {h}"})
        elif t == 'line':
            if dist2(ent['start'][:2], ent['end'][:2]) <= GEOM_NOISE:
                out.append({'type':'zero','x':mk[0],'y':mk[1],'layer':la,
                    'detail':f"zero-length line {h}"})
        elif t == 'lwpolyline':
            verts = ent.get('vertices',[])
            pts = [(v[0],v[1]) for v in verts]
            total = sum(dist2(pts[k],pts[k+1]) for k in range(len(pts)-1)) if len(pts)>1 else 0
            if total <= GEOM_NOISE:
                out.append({'type':'zero','x':mk[0],'y':mk[1],'layer':la,
                    'detail':f"zero-length lwpolyline {h}"})
    return out

# ── Crossing detection ─────────────────────────────────────────────────────────

def seg_hit(a, b, c, d, eps):
    rx,ry = b[0]-a[0], b[1]-a[1]
    sx,sy = d[0]-c[0], d[1]-c[1]
    denom = rx*sy - ry*sx
    qpx,qpy = c[0]-a[0], c[1]-a[1]
    scale = abs(rx)+abs(ry)+abs(sx)+abs(sy)+1.0
    if abs(denom) <= eps*scale:
        if abs(qpx*ry-qpy*rx) > eps*scale:
            return None
        # Collinear overlap
        lox = max(min(a[0],b[0]), min(c[0],d[0]))
        hix = min(max(a[0],b[0]), max(c[0],d[0]))
        loy = max(min(a[1],b[1]), min(c[1],d[1]))
        hiy = min(max(a[1],b[1]), max(c[1],d[1]))
        if hix-lox <= eps and hiy-loy <= eps:
            return None
        return ((lox+hix)/2, (loy+hiy)/2)
    t = (qpx*sy-qpy*sx)/denom
    u = (qpx*ry-qpy*rx)/denom
    if t<-eps or t>1+eps or u<-eps or u>1+eps:
        return None
    if not (eps<t<1-eps) and not (eps<u<1-eps):
        return None
    t = max(0.0, min(1.0, t))
    return (a[0]+t*rx, a[1]+t*ry)

def find_crossings(flat_segs, span):
    eps = max(span*1e-12, 1e-9)
    quantum = max(span*1e-12, 1e-8)
    cell = max(span/100, 1e-6)
    grid = defaultdict(list)
    for i, s in enumerate(flat_segs):
        a, b = s[4], s[5]
        gx0,gy0 = int(a[0]//cell), int(a[1]//cell)
        gx1,gy1 = int(b[0]//cell), int(b[1]//cell)
        for gx in range(min(gx0,gx1)-1, max(gx0,gx1)+2):
            for gy in range(min(gy0,gy1)-1, max(gy0,gy1)+2):
                grid[(gx,gy)].append(i)
    hits = {}
    tested = set()
    for i, (oi,si,ni,cl,a,b,la,ha) in enumerate(flat_segs):
        gx0,gy0 = int(a[0]//cell), int(a[1]//cell)
        gx1,gy1 = int(b[0]//cell), int(b[1]//cell)
        cands = set()
        for gx in range(min(gx0,gx1)-1, max(gx0,gx1)+2):
            for gy in range(min(gy0,gy1)-1, max(gy0,gy1)+2):
                cands.update(grid.get((gx,gy),[]))
        for j in cands:
            if j<=i or (i,j) in tested: continue
            tested.add((i,j))
            oj,sj,nj,clj,c,d,lb,hb = flat_segs[j]
            if oi==oj:
                diff = abs(si-sj)
                if diff==1 or (cl and ni>1 and diff==ni-1): continue
            if (max(a[0],b[0])<min(c[0],d[0])-eps or max(c[0],d[0])<min(a[0],b[0])-eps or
                max(a[1],b[1])<min(c[1],d[1])-eps or max(c[1],d[1])<min(a[1],b[1])-eps):
                continue
            pt = seg_hit(a,b,c,d,eps)
            if pt:
                key = (round(pt[0]/quantum), round(pt[1]/quantum))
                if key not in hits:
                    hits[key] = {'type':'crossing','x':pt[0],'y':pt[1],'layer':la,
                        'detail':f"{ha} x {hb}"}
    return list(hits.values())

# ── Apparent intersection detection ───────────────────────────────────────────

def find_apparent(entities, segs_per_obj, tol):
    if tol <= 0: return []
    rays = []
    for (ent, segs, closed) in segs_per_obj:
        t = ent['type']
        la = ent.get('layer','')
        h = ent.get('handle','')
        if t in ('line','lwpolyline') and segs and not closed:
            pts = [segs[0][0]] + [s[1] for s in segs]
            if len(pts) < 2: continue
            for end_pt, next_pt in [(pts[0],pts[1]), (pts[-1],pts[-2])]:
                dx,dy = end_pt[0]-next_pt[0], end_pt[1]-next_pt[1]
                n = math.hypot(dx,dy)
                if n > GEOM_NOISE:
                    rays.append((end_pt, (dx/n,dy/n), la, h))
        elif t == 'arc':
            cx,cy = ent['center'][0], ent['center'][1]
            r = float(ent.get('radius',1))
            sa = math.radians(ent.get('start_angle',0))
            ea = math.radians(ent.get('end_angle',360))
            rays.append(((cx+r*math.cos(sa),cy+r*math.sin(sa)),
                         (-math.sin(sa),-math.cos(sa)), la, h))
            rays.append(((cx+r*math.cos(ea),cy+r*math.sin(ea)),
                         (-math.sin(ea), math.cos(ea)), la, h))
    quantum = max(tol*0.05, 1e-6)
    cell = tol
    grid = defaultdict(list)
    for i,(orig,_,_,_) in enumerate(rays):
        gx,gy = int(orig[0]//cell), int(orig[1]//cell)
        for ox in range(-2,3):
            for oy in range(-2,3):
                grid[(gx+ox,gy+oy)].append(i)
    hits = {}
    seen = set()
    for i,(ao,ad,ala,ah) in enumerate(rays):
        gx,gy = int(ao[0]//cell), int(ao[1]//cell)
        for j in grid.get((gx,gy),[]):
            if j<=i or (i,j) in seen: continue
            seen.add((i,j))
            bo,bd,bla,bh = rays[j]
            if dist2(ao,bo)<=GEOM_NOISE: continue
            denom = ad[0]*bd[1]-ad[1]*bd[0]
            if abs(denom)<1e-12: continue
            ox,oy = bo[0]-ao[0], bo[1]-ao[1]
            tv = (ox*bd[1]-oy*bd[0])/denom
            uv = (ox*ad[1]-oy*ad[0])/denom
            if GEOM_NOISE<tv<=tol+1e-9 and GEOM_NOISE<uv<=tol+1e-9:
                pt = (ao[0]+tv*ad[0], ao[1]+tv*ad[1])
                key = (round(pt[0]/quantum), round(pt[1]/quantum))
                if key not in hits:
                    hits[key] = {'type':'apparent','x':pt[0],'y':pt[1],'layer':ala,
                        'detail':f"extend {ah} and {bh}"}
    return list(hits.values())

# ── Main ───────────────────────────────────────────────────────────────────────

def main():
    if len(sys.argv) < 3:
        sys.exit('Usage: topo_check.py <input.json> <output.json>')

    with open(sys.argv[1], encoding='utf-8') as f:
        data = json.load(f)

    entities = data['entities']
    opts = data.get('options', {})
    do_dup   = opts.get('duplicates', True)
    do_cross = opts.get('crossings',  True)
    do_app   = opts.get('apparent',   True)
    do_zero  = opts.get('zero',       True)
    app_tol  = float(opts.get('apparent_tol', 0.1))
    layer_filter = {l.upper() for l in opts.get('layers', [])}

    if layer_filter:
        entities = [e for e in entities if e.get('layer','').upper() in layer_filter]

    if not entities:
        with open(sys.argv[2], 'w') as f: json.dump([], f)
        return

    # Span for sagitta
    xs, ys = [], []
    for ent in entities:
        t = ent['type']
        if t == 'line':
            xs += [ent['start'][0], ent['end'][0]]
            ys += [ent['start'][1], ent['end'][1]]
        elif t == 'lwpolyline':
            for v in ent['vertices']: xs.append(v[0]); ys.append(v[1])
        elif t in ('arc','circle'):
            c,r = ent['center'], ent.get('radius',0)
            xs += [c[0]-r, c[0]+r]; ys += [c[1]-r, c[1]+r]
        elif t == 'point':
            xs.append(ent['location'][0]); ys.append(ent['location'][1])
    span = max(max(xs)-min(xs), max(ys)-min(ys), 1e-6) if xs else 1e-6
    sagitta = max(span*1e-4, 1e-6)

    # Flatten entities
    flat_segs = []   # (obj_id, seg_i, n_seg, closed, a, b, layer, handle)
    markers = []
    segs_per_obj = []
    for obj_id, ent in enumerate(entities):
        segs, mk, closed = entity_to_flat(ent, sagitta)
        markers.append(mk)
        n_seg = len(segs)
        la = ent.get('layer','')
        ha = ent.get('handle','')
        for seg_i,(a,b) in enumerate(segs):
            flat_segs.append((obj_id, seg_i, n_seg, closed, a, b, la, ha))
        segs_per_obj.append((ent, segs, closed))

    errors = []
    if do_dup:   errors += find_duplicates(entities, markers)
    if do_zero:  errors += find_zero_length(entities, markers)
    if do_cross: errors += find_crossings(flat_segs, span)
    if do_app:   errors += find_apparent(entities, segs_per_obj, app_tol)

    with open(sys.argv[2], 'w', encoding='utf-8') as f:
        json.dump(errors, f)

if __name__ == '__main__':
    main()
