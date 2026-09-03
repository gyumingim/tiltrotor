"""Build outputs/viewer3d.html — a per-part coloured, dimensioned 3D viewer.

`build_viewer.py` renders one fused grey mesh. That is enough to check the silhouette
and not enough to check the AIRCRAFT: you cannot see where the wing meets the pod, how
far the booms actually reach, or which body the nose prop belongs to. This one reads the
per-part meshes written by the geometry build and keeps the parts SEPARATE — each gets
its own colour, its own legend row, and can be hidden.

No web server, no CAD, no CDN: everything (mesh, normals, part ids) is embedded and the
renderer is self-contained WebGL2. Double-click the file.

Usage:  python build_viewer3d.py          (reads outputs/parts/*.stl + manifest.json)
"""
import base64
import json
import math
import struct
import sys
from pathlib import Path

OUT = Path(__file__).resolve().parent / "outputs"
# `python build_viewer3d.py [parts_dir] [out.html]` -- defaults are the optimiser's
# aircraft; the recon OML generator writes its own parts dir and passes it here.
PARTS = Path(sys.argv[1]) if len(sys.argv) > 1 else OUT / "parts"
HTML = Path(sys.argv[2]) if len(sys.argv) > 2 else OUT / "viewer3d.html"

# Part display order (back to front in the legend) and Korean labels. Anything the
# geometry emits that is not listed still renders — it just lands at the end with its
# raw name, so a new part can never silently vanish from the viewer.
PART_LABEL = {
    "fuselage": "동체", "wing": "주날개", "tail": "꼬리", "booms": "붐",
    "motors": "모터 캔", "rotors": "리프트 로터", "nose_prop": "기수 순항프롭",
    "spar": "카본 스파", "gear_mount": "착륙장치 마운트", "gear_leg": "착륙장치 다리",
    "wing_front": "앞날개", "wing_rear": "뒷날개", "fin": "수직핀",
    "tail_boom": "꼬리 붐", "root_fillet": "뿌리 필렛",
    # recon quadplane OML (tools/generate_recon_vtol_oml.py)
    "printed_pod": "포드(장비실)", "printed_wing_shell": "주날개",
    "carbon_main_spars": "카본 주스파(쌍)", "carbon_twin_booms": "카본 트윈붐",
    "printed_boom_saddles": "붐 새들", "printed_boom_tail_caps": "붐 끝캡",
    "printed_nacelle_pylons": "나셀 파일런", "lift_motors": "리프트 모터",
    "lift_props": "리프트 프롭", "pusher_motor": "푸셔 모터", "pusher_spinner": "스피너",
    "pusher_prop": "푸셔 프롭", "printed_h_stab": "수평꼬리", "printed_twin_fins": "쌍 핀",
    "cameras": "카메라", "carbon_landing_legs": "착륙 다리(카본)", "printed_feet": "발",
    "printed_leg_sockets": "다리 소켓",
}
PART_ORDER = ["fuselage", "root_fillet", "wing", "tail", "booms", "motors", "rotors",
              "nose_prop", "spar", "gear_mount", "gear_leg", "wing_front", "wing_rear",
              "fin", "tail_boom"]
# Two palettes, both explicit. "재질" reads like the built object (printed PLA bone,
# carbon near-black, motor aluminium); "부품" separates every body by hue so junctions
# are legible. Values are linear-ish sRGB triples.
MATERIAL_RGB = {
    "fuselage": (0.86, 0.85, 0.81), "wing": (0.88, 0.87, 0.83),
    "tail": (0.86, 0.85, 0.81), "booms": (0.16, 0.17, 0.19),
    "motors": (0.42, 0.45, 0.49), "rotors": (0.22, 0.23, 0.26),
    "nose_prop": (0.22, 0.23, 0.26), "spar": (0.11, 0.12, 0.13),
    "gear_mount": (0.80, 0.79, 0.75), "gear_leg": (0.16, 0.17, 0.19),
    "root_fillet": (0.86, 0.85, 0.81),
    "wing_front": (0.88, 0.87, 0.83), "wing_rear": (0.84, 0.83, 0.79),
    "fin": (0.86, 0.85, 0.81), "tail_boom": (0.16, 0.17, 0.19),
}
DISTINCT_RGB = {
    "fuselage": (0.55, 0.62, 0.68), "wing": (0.16, 0.55, 0.52),
    "tail": (0.35, 0.70, 0.66), "booms": (0.30, 0.33, 0.38),
    "motors": (0.78, 0.52, 0.20), "rotors": (0.62, 0.35, 0.55),
    "nose_prop": (0.85, 0.42, 0.30), "spar": (0.18, 0.19, 0.21),
    "gear_mount": (0.60, 0.60, 0.45), "gear_leg": (0.40, 0.40, 0.30),
    "root_fillet": (0.72, 0.60, 0.30),
    "wing_front": (0.16, 0.55, 0.52), "wing_rear": (0.35, 0.70, 0.66),
    "fin": (0.35, 0.70, 0.66), "tail_boom": (0.30, 0.33, 0.38),
}
FALLBACK = (0.60, 0.62, 0.66)


# Faces meeting at MORE than this are a real edge and keep their own normals; below it
# they are one curved surface and get averaged. Measured on this aircraft's own mesh:
# 99.4% of the fuselage's shared edges sit under 30 deg (median 3.2), while the boom and
# motor end caps meet at exactly 90 and the wing trailing edge folds back at 179.9. One
# threshold separates those cleanly.
CREASE_DEG = 40.0


def read_binary_stl(path: Path):
    """-> (triangles Nx3x3, facet normals Nx3, bbox).

    OCC writes real facet normals; a degenerate one (all zeros, which some exporters
    emit) is recomputed from the triangle so the shading never goes black.
    """
    import numpy as np
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    raw = np.frombuffer(bytearray(data[84:84 + 50 * n]), dtype=np.uint8).reshape(n, 50)
    f = raw[:, :48].copy().view(np.float32).reshape(n, 12).astype(np.float64)
    tri = f[:, 3:12].reshape(n, 3, 3)
    nor = f[:, 0:3]
    bad = (nor ** 2).sum(axis=1) < 1e-12
    if bad.any():
        cr = np.cross(tri[bad, 1] - tri[bad, 0], tri[bad, 2] - tri[bad, 0])
        L = np.linalg.norm(cr, axis=1)
        L[L == 0] = 1.0
        nor[bad] = cr / L[:, None]
    lo = tri.reshape(-1, 3).min(axis=0)
    hi = tri.reshape(-1, 3).max(axis=0)
    return tri, nor, (list(lo), list(hi))


def smooth_normals(tri, facet_n, crease_deg: float = CREASE_DEG):
    """Per-VERTEX normals, averaged only across faces that form a smooth surface.

    THE FACETED-RENDER FIX (2026-09-03). The first version shaded with the STL's
    per-facet normals, which makes every triangle a flat uniform patch -- so the
    tessellation is visible no matter how fine it is, and a 3.2 deg step between
    neighbours reads as a hard edge. Measured on this mesh, that is what the lumpy
    surface in the render was; the geometry underneath is smooth.

    Blanket averaging would be the opposite mistake: it would round over the boom and
    motor end caps (90 deg) and smear the wing trailing edge (179.9 deg), which are real
    edges. So faces are averaged into a vertex only when their normal is within
    `crease_deg` of the face being shaded -- the standard smoothing-group-by-angle rule.

    Positions are welded on a 1e-4 mm grid; OCC emits shared vertices bit-identically,
    and the grid only guards against float round-trip noise.
    """
    import numpy as np
    n_tri = len(tri)
    q = np.round(tri.reshape(-1, 3) / 1e-4).astype(np.int64)
    # map each welded position to the faces touching it
    _, inv = np.unique(q, axis=0, return_inverse=True)
    faces_at = {}
    for corner, vid in enumerate(inv):
        faces_at.setdefault(int(vid), []).append(corner // 3)
    cos_lim = math.cos(math.radians(crease_deg))
    out = np.empty((n_tri * 3, 3), dtype=np.float64)
    for corner in range(n_tri * 3):
        fi = corner // 3
        own = facet_n[fi]
        acc = np.zeros(3)
        for fj in faces_at[int(inv[corner])]:
            if float(own @ facet_n[fj]) >= cos_lim:
                acc += facet_n[fj]
        L = float(np.linalg.norm(acc))
        out[corner] = own if L < 1e-9 else acc / L
    return out


def build():
    mf_path = PARTS / "manifest.json"
    if not mf_path.exists():
        print(f"ERROR: {mf_path} not found — run the geometry build first.",
              file=sys.stderr)
        sys.exit(1)
    mf = json.loads(mf_path.read_text(encoding="utf-8"))
    meta = mf.get("meta", {})

    names = [p["name"] for p in mf["parts"]]
    names.sort(key=lambda s: (PART_ORDER.index(s) if s in PART_ORDER else 99, s))

    pos_all, nor_all, pid_all = bytearray(), bytearray(), bytearray()
    legend, ranges = [], []
    lo = [float("inf")] * 3
    hi = [float("-inf")] * 3
    first = 0
    import numpy as np
    for idx, name in enumerate(names):
        stl = PARTS / f"{name}.stl"
        if not stl.exists():
            print(f"  skip {name}: no mesh", file=sys.stderr)
            continue
        tri, fnor, (plo, phi) = read_binary_stl(stl)
        ntri = len(tri)
        vnor = smooth_normals(tri, fnor)
        pos_all += tri.reshape(-1, 3).astype(np.float32).tobytes()
        nor_all += vnor.astype(np.float32).tobytes()
        pid_all += struct.pack("<f", float(idx)) * (ntri * 3)
        for i in range(3):
            lo[i] = min(lo[i], plo[i])
            hi[i] = max(hi[i], phi[i])
        ranges.append({"first": first, "count": ntri * 3})
        first += ntri * 3
        # Report in DEGREES, not as a cosine threshold. A 0.999 cut is 2.56 deg, and the
        # boom cylinders are tessellated finely enough that their largest correction is
        # 2.29 -- so they printed "0.0% smoothed" while every second corner was in fact
        # being averaged. The metric was wrong, not the smoothing.
        dots = np.clip(np.einsum("ij,ij->i", vnor, np.repeat(fnor, 3, axis=0)), -1, 1)
        moved = np.degrees(np.arccos(dots))
        print(f"  {name:12s} {ntri:7d} tri   {100 * (moved > 0.05).mean():5.1f}% "
              f"corners smoothed, median {np.median(moved):4.2f}° max {moved.max():5.2f}°")
        row = next((q for q in mf["parts"] if q["name"] == name), {})
        legend.append({
            "name": name,
            "label": PART_LABEL.get(name, name),
            "tri": ntri,
            "vol": row.get("volume_cm3", 0.0),
            "mat": list(MATERIAL_RGB.get(name, FALLBACK)),
            "dis": list(DISTINCT_RGB.get(name, FALLBACK)),
        })

    ctr = [(lo[i] + hi[i]) / 2 for i in range(3)]
    rad = max(hi[i] - lo[i] for i in range(3)) / 2 or 1.0

    payload = {
        "legend": legend, "ranges": ranges, "meta": meta,
        "ctr": ctr, "rad": rad,
        "bbox": {"lo": lo, "hi": hi},
        "pos": base64.b64encode(bytes(pos_all)).decode(),
        "nor": base64.b64encode(bytes(nor_all)).decode(),
        "pid": base64.b64encode(bytes(pid_all)).decode(),
    }
    html = TEMPLATE.replace("__PAYLOAD__", json.dumps(payload, separators=(",", ":")))
    HTML.write_text(html, encoding="utf-8")
    ntri_total = first // 3
    print(f"wrote {HTML}  ({len(html)/1024/1024:.1f} MB, {ntri_total} triangles, "
          f"{len(legend)} parts)")
    return HTML


TEMPLATE = r"""<!doctype html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>확정 기체 3D</title>
<style>
:root{
  --bg:#12161A; --panel:#1A2026E6; --line:#2A343C; --ink:#DCE4E8; --muted:#8B9AA3;
  --accent:#56BDB4; --value:#E0A85C;
}
*{box-sizing:border-box}
html,body{margin:0;height:100%;overflow:hidden;background:var(--bg);
  font:13px/1.55 "Segoe UI","Malgun Gothic",system-ui,sans-serif;color:var(--ink)}
#c{display:block;width:100vw;height:100vh;cursor:grab;touch-action:none}
#c:active{cursor:grabbing}
.panel{position:fixed;background:var(--panel);border:1px solid var(--line);
  border-radius:4px;backdrop-filter:blur(8px);box-shadow:0 4px 18px #0006}
#hud{top:12px;left:12px;padding:12px 14px;max-width:270px}
#hud h1{margin:0 0 2px;font-size:14px;font-weight:600;letter-spacing:.01em}
#hud .sub{color:var(--muted);font-size:11px;font-family:ui-monospace,Consolas,monospace;
  letter-spacing:.04em;margin-bottom:10px}
#dims{display:grid;grid-template-columns:auto 1fr;gap:3px 12px;font-size:12px;
  border-top:1px solid var(--line);padding-top:9px}
#dims span:nth-child(odd){color:var(--muted)}
#dims span:nth-child(even){font-family:ui-monospace,Consolas,monospace;
  color:var(--value);text-align:right;font-variant-numeric:tabular-nums}
#legend{top:12px;right:12px;padding:10px 12px;min-width:216px}
#legend .cap{color:var(--muted);font-size:10.5px;letter-spacing:.11em;
  text-transform:uppercase;margin-bottom:8px}
.row{display:flex;align-items:center;gap:9px;padding:4px 6px;margin:0 -6px;
  border-radius:3px;cursor:pointer;user-select:none}
.row:hover{background:#FFFFFF10}
.row.off{opacity:.34}
.sw{width:12px;height:12px;border-radius:2px;flex:none;border:1px solid #0006}
.row .nm{flex:1;font-size:12.5px}
.row .qt{font-family:ui-monospace,Consolas,monospace;font-size:11px;color:var(--muted);
  font-variant-numeric:tabular-nums}
#bar{bottom:12px;left:50%;transform:translateX(-50%);padding:7px 9px;display:flex;
  gap:5px;align-items:center;flex-wrap:wrap;justify-content:center;max-width:94vw}
button{background:#FFFFFF0D;border:1px solid var(--line);color:var(--ink);
  font:inherit;font-size:12px;padding:5px 11px;border-radius:3px;cursor:pointer}
button:hover{background:#FFFFFF18;border-color:var(--accent)}
button.on{background:var(--accent);border-color:var(--accent);color:#0A1013;font-weight:600}
button:focus-visible{outline:2px solid var(--accent);outline-offset:2px}
.sep{width:1px;height:20px;background:var(--line);margin:0 3px}
#scale{position:fixed;left:14px;bottom:14px;color:var(--muted);font-size:11px;
  font-family:ui-monospace,Consolas,monospace;pointer-events:none}
#scale .rule{height:6px;border:1px solid var(--muted);border-top:none;margin-bottom:3px}
#err{position:fixed;inset:0;display:grid;place-items:center;padding:24px;
  text-align:center;color:var(--ink);background:var(--bg)}
@media (max-width:760px){
  #hud{max-width:180px;padding:9px 10px} #dims{font-size:11px}
  #legend{min-width:0;right:8px;top:8px;padding:8px 9px} .row .qt{display:none}
}
</style></head><body>
<canvas id="c"></canvas>

<div class="panel" id="hud">
  <h1>확정 기체 · LIFT_CRUISE</h1>
  <div class="sub" id="subline">—</div>
  <div id="dims"></div>
</div>

<div class="panel" id="legend">
  <div class="cap">부품 — 클릭하면 숨김</div>
  <div id="rows"></div>
</div>

<div class="panel" id="bar">
  <button data-view="iso" class="on">아이소</button>
  <button data-view="top">위</button>
  <button data-view="side">옆</button>
  <button data-view="front">앞</button>
  <span class="sep"></span>
  <button id="mode" class="on">부품색</button>
  <button id="edges">외곽선</button>
  <button id="allon">전체 표시</button>
</div>

<div id="scale"><div class="rule" id="rule"></div><span id="ruletxt"></span></div>

<script>
const D = __PAYLOAD__;

const cv = document.getElementById('c');
const gl = cv.getContext('webgl2', {antialias:true, alpha:false});
if(!gl){
  document.body.innerHTML =
    '<div id="err">이 브라우저는 WebGL2를 지원하지 않습니다.<br>Chrome 또는 Edge에서 열어 주세요.</div>';
  throw new Error('no webgl2');
}

const b64 = s => Uint8Array.from(atob(s), c => c.charCodeAt(0)).buffer;
const POS = new Float32Array(b64(D.pos));
const NOR = new Float32Array(b64(D.nor));
const PID = new Float32Array(b64(D.pid));
const NV  = POS.length / 3;

/* ---------- shaders ---------- */
const VS = `#version 300 es
layout(location=0) in vec3 aP;
layout(location=1) in vec3 aN;
layout(location=2) in float aId;
uniform mat4 uMVP, uMV;
uniform mat3 uNM;
uniform vec3 uCol[24];
uniform float uHide[24];
out vec3 vN; out vec3 vV; out vec3 vC; out float vHide;
void main(){
  int i = int(aId + 0.5);
  vC = uCol[i]; vHide = uHide[i];
  vN = normalize(uNM * aN);
  vec4 p = uMV * vec4(aP,1.0);
  vV = p.xyz;
  gl_Position = uMVP * vec4(aP,1.0);
}`;

const FS = `#version 300 es
precision highp float;
in vec3 vN; in vec3 vV; in vec3 vC; in float vHide;
uniform float uEdges;
out vec4 o;
void main(){
  if(vHide > 0.5) discard;
  vec3 N = normalize(vN);
  if(!gl_FrontFacing) N = -N;
  vec3 V = normalize(-vV);
  /* three-point studio rig: key, fill, rim — fixed to the camera so rotating the
     model never swings it through an unlit pose */
  vec3 K = normalize(vec3( 0.45, 0.62, 0.75));
  vec3 F = normalize(vec3(-0.60, 0.15, 0.42));
  float key  = max(dot(N,K), 0.0);
  float fill = max(dot(N,F), 0.0) * 0.34;
  float amb  = 0.26 + 0.14 * (0.5 + 0.5 * N.y);
  vec3 H = normalize(K + V);
  float spec = pow(max(dot(N,H), 0.0), 34.0) * 0.22;
  float rim  = pow(1.0 - max(dot(N,V), 0.0), 3.0) * 0.30;
  vec3 col = vC * (amb + key + fill) + spec + rim * vec3(0.34,0.56,0.60);
  if(uEdges > 0.5){
    float e = smoothstep(0.16, 0.42, max(dot(N,V), 0.0));
    col = mix(vec3(0.05,0.07,0.08), col, e);
  }
  o = vec4(pow(clamp(col,0.0,1.0), vec3(0.4545)), 1.0);
}`;

function mkShader(t, src){
  const s = gl.createShader(t);
  gl.shaderSource(s, src); gl.compileShader(s);
  if(!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
  return s;
}
const prog = gl.createProgram();
gl.attachShader(prog, mkShader(gl.VERTEX_SHADER, VS));
gl.attachShader(prog, mkShader(gl.FRAGMENT_SHADER, FS));
gl.linkProgram(prog);
if(!gl.getProgramParameter(prog, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(prog));
gl.useProgram(prog);

const vao = gl.createVertexArray(); gl.bindVertexArray(vao);
function attrib(loc, arr, size){
  const b = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, b);
  gl.bufferData(gl.ARRAY_BUFFER, arr, gl.STATIC_DRAW);
  gl.enableVertexAttribArray(loc);
  gl.vertexAttribPointer(loc, size, gl.FLOAT, false, 0, 0);
}
attrib(0, POS, 3); attrib(1, NOR, 3); attrib(2, PID, 1);

gl.enable(gl.DEPTH_TEST);
gl.clearColor(0.071, 0.086, 0.102, 1.0);

const U = n => gl.getUniformLocation(prog, n);
const uMVP = U('uMVP'), uMV = U('uMV'), uNM = U('uNM');
const uCol = U('uCol'), uHide = U('uHide'), uEdges = U('uEdges');

/* ---------- state ---------- */
const N_PART = D.legend.length;
let distinct = true, edges = false;
const hidden = new Array(N_PART).fill(0);
const CTR = D.ctr, RAD = D.rad;
let yaw = -0.85, pitch = 0.42, dist = RAD * 3.0, panx = 0, pany = 0;

/* ---------- matrices (column-major, GL order) ---------- */
function mul(a, b){
  const r = new Float32Array(16);
  for(let i=0;i<4;i++) for(let j=0;j<4;j++){
    let s=0; for(let k=0;k<4;k++) s += a[k*4+j]*b[i*4+k];
    r[i*4+j]=s;
  }
  return r;
}
const ident = () => { const m=new Float32Array(16); m[0]=m[5]=m[10]=m[15]=1; return m; };
function persp(fov, ar, n, f){
  const t = 1/Math.tan(fov/2);
  return new Float32Array([t/ar,0,0,0, 0,t,0,0, 0,0,(f+n)/(n-f),-1, 0,0,2*f*n/(n-f),0]);
}
function trans(x,y,z){ const m=ident(); m[12]=x; m[13]=y; m[14]=z; return m; }
function rotX(a){ const c=Math.cos(a),s=Math.sin(a);
  return new Float32Array([1,0,0,0, 0,c,s,0, 0,-s,c,0, 0,0,0,1]); }
function rotY(a){ const c=Math.cos(a),s=Math.sin(a);
  return new Float32Array([c,0,-s,0, 0,1,0,0, s,0,c,0, 0,0,0,1]); }
function normalMat(mv){
  /* inverse-transpose of the upper 3x3 — the model is only rotated and translated,
     so the rotation part is orthonormal and the transpose of its inverse is itself */
  return new Float32Array([mv[0],mv[1],mv[2], mv[4],mv[5],mv[6], mv[8],mv[9],mv[10]]);
}

/* ---------- draw ---------- */
let needsDraw = true;
function draw(){
  needsDraw = false;
  const w = cv.clientWidth, h = cv.clientHeight;
  const dpr = Math.min(devicePixelRatio || 1, 2);
  const pw = Math.max(1, Math.round(w*dpr)), ph = Math.max(1, Math.round(h*dpr));
  if(cv.width !== pw || cv.height !== ph){ cv.width = pw; cv.height = ph; }
  gl.viewport(0, 0, cv.width, cv.height);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

  let MV = trans(-CTR[0], -CTR[1], -CTR[2]);
  MV = mul(rotY(yaw), MV);
  MV = mul(rotX(pitch), MV);
  MV = mul(trans(panx, pany, -dist), MV);
  const P = persp(0.82, w/h, RAD*0.04, RAD*24);

  gl.uniformMatrix4fv(uMVP, false, mul(P, MV));
  gl.uniformMatrix4fv(uMV, false, MV);
  gl.uniformMatrix3fv(uNM, false, normalMat(MV));
  gl.uniform1f(uEdges, edges ? 1 : 0);

  const cols = new Float32Array(24*3);
  for(let i=0;i<N_PART;i++){
    const c = distinct ? D.legend[i].dis : D.legend[i].mat;
    cols[i*3] = c[0]; cols[i*3+1] = c[1]; cols[i*3+2] = c[2];
  }
  gl.uniform3fv(uCol, cols);
  const hid = new Float32Array(24);
  for(let i=0;i<N_PART;i++) hid[i] = hidden[i];
  gl.uniform1fv(uHide, hid);

  gl.drawArrays(gl.TRIANGLES, 0, NV);
  updateScale();
}
const invalidate = () => { if(!needsDraw){ needsDraw = true; requestAnimationFrame(draw); } };

/* ---------- scale bar: a real length, measured against the current zoom ---------- */
function updateScale(){
  const h = cv.clientHeight || 1;
  const mmPerPx = 2 * dist * Math.tan(0.82/2) / h;      /* at the model centre */
  const targetPx = 130;
  const raw = mmPerPx * targetPx;
  const pow = Math.pow(10, Math.floor(Math.log10(raw)));
  const nice = [1,2,5,10].map(m => m*pow).reduce((a,b) =>
    Math.abs(b-raw) < Math.abs(a-raw) ? b : a);
  document.getElementById('rule').style.width = (nice/mmPerPx).toFixed(0) + 'px';
  document.getElementById('ruletxt').textContent =
    nice >= 1000 ? (nice/1000).toFixed(nice%1000?1:0) + ' m' : nice.toFixed(0) + ' mm';
}

/* ---------- views ---------- */
const VIEWS = {
  iso:   {yaw:-0.85, pitch: 0.42},
  top:   {yaw: 0.0,  pitch: 1.5533},
  side:  {yaw: 0.0,  pitch: 0.0},
  front: {yaw: 1.5708, pitch: 0.0},
};
function setView(k){
  const v = VIEWS[k]; if(!v) return;
  yaw = v.yaw; pitch = v.pitch; panx = pany = 0; dist = RAD*3.0;
  document.querySelectorAll('#bar button[data-view]').forEach(b =>
    b.classList.toggle('on', b.dataset.view === k));
  invalidate();
}
document.querySelectorAll('#bar button[data-view]').forEach(b =>
  b.addEventListener('click', () => setView(b.dataset.view)));

const modeBtn = document.getElementById('mode');
modeBtn.addEventListener('click', () => {
  distinct = !distinct;
  modeBtn.textContent = distinct ? '부품색' : '재질색';
  modeBtn.classList.toggle('on', distinct);
  paintLegend(); invalidate();
});
const edgeBtn = document.getElementById('edges');
edgeBtn.addEventListener('click', () => {
  edges = !edges; edgeBtn.classList.toggle('on', edges); invalidate();
});
document.getElementById('allon').addEventListener('click', () => {
  hidden.fill(0); paintLegend(); invalidate();
});

/* ---------- legend ---------- */
const rows = document.getElementById('rows');
function paintLegend(){
  rows.innerHTML = '';
  D.legend.forEach((p, i) => {
    const el = document.createElement('div');
    el.className = 'row' + (hidden[i] ? ' off' : '');
    el.tabIndex = 0;
    el.setAttribute('role','button');
    el.setAttribute('aria-pressed', hidden[i] ? 'false' : 'true');
    const c = distinct ? p.dis : p.mat;
    const css = `rgb(${c.map(v => Math.round(Math.pow(v,0.4545)*255)).join(',')})`;
    el.innerHTML = `<span class="sw" style="background:${css}"></span>` +
                   `<span class="nm"></span>` +
                   `<span class="qt">${p.vol ? p.vol.toFixed(0)+' cm³' : ''}</span>`;
    el.querySelector('.nm').textContent = p.label;
    const toggle = () => {
      hidden[i] = hidden[i] ? 0 : 1; paintLegend(); invalidate();
    };
    el.addEventListener('click', toggle);
    el.addEventListener('keydown', e => {
      if(e.key === 'Enter' || e.key === ' '){ e.preventDefault(); toggle(); }
    });
    rows.appendChild(el);
  });
}
paintLegend();

/* ---------- dimension readout ---------- */
const M = D.meta || {};
const mm = v => (v == null ? '—' : Math.round(v).toLocaleString() + ' mm');
document.getElementById('subline').textContent =
  `${M.airfoil || ''} · AR ${(M.aspect_ratio||0).toFixed(2)} · λ ${(M.taper||0).toFixed(3)}`;
const DIMS = [
  ['스팬',        mm(M.span_mm)],
  ['전장',        mm(M.total_length_mm)],
  ['뿌리시위',    mm(M.c_root_mm)],
  ['끝시위',      mm(M.c_tip_mm)],
  ['동체',        M.fus_len_mm ? `${Math.round(M.fus_len_mm)} × Ø${Math.round(M.fus_dia_mm)}` : '—'],
  ['로터 반경',   mm(M.rotor_radius_mm)],
  ['로터 좌우',   mm(M.rotor_lat_sep_mm)],
  ['로터 전후',   mm(M.rotor_long_sep_mm)],
  ['꼬리 암',     mm(M.tail_arm_mm)],
  ['MTOW',        M.mtow_kg ? M.mtow_kg.toFixed(3) + ' kg' : '—'],
  ['순항 L/D',    M.cruise_LD ? M.cruise_LD.toFixed(2) : '—'],
  ['정적여유',    M.static_margin ? (M.static_margin*100).toFixed(0) + ' %' : '—'],
];
document.getElementById('dims').innerHTML =
  DIMS.map(([k,v]) => `<span>${k}</span><span>${v}</span>`).join('');

/* ---------- input ---------- */
let btn = -1, px = 0, py = 0;
cv.addEventListener('pointerdown', e => {
  btn = e.button; px = e.clientX; py = e.clientY;
  cv.setPointerCapture(e.pointerId); e.preventDefault();
});
cv.addEventListener('pointerup', e => {
  btn = -1; try{ cv.releasePointerCapture(e.pointerId); }catch(_){}
});
cv.addEventListener('pointercancel', () => { btn = -1; });
cv.addEventListener('pointermove', e => {
  if(btn < 0) return;
  const dx = e.clientX - px, dy = e.clientY - py;
  px = e.clientX; py = e.clientY;
  if(btn === 0){
    yaw += dx*0.0095;
    pitch = Math.max(-1.5533, Math.min(1.5533, pitch + dy*0.0095));
    document.querySelectorAll('#bar button[data-view]').forEach(b => b.classList.remove('on'));
  } else {
    panx += dx * dist * 0.0015;
    pany -= dy * dist * 0.0015;
  }
  invalidate();
});
cv.addEventListener('wheel', e => {
  dist = Math.max(RAD*0.35, Math.min(RAD*26, dist * Math.exp(e.deltaY*0.0011)));
  invalidate(); e.preventDefault();
}, {passive:false});
cv.addEventListener('dblclick', () => setView('iso'));
cv.addEventListener('contextmenu', e => e.preventDefault());
addEventListener('resize', invalidate);
addEventListener('keydown', e => {
  const k = {'1':'iso','2':'top','3':'side','4':'front'}[e.key];
  if(k) setView(k);
});

draw();
</script></body></html>"""


if __name__ == "__main__":
    build()
