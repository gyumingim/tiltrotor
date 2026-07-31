"""자족형 인터랙티브 WebGL 뷰어 — build123d Compound -> 단일 HTML 문자열.

외부 라이브러리·CDN·네트워크를 일절 쓰지 않는다. three.js 도, pako 도 없다.
메시는 파이썬에서 양자화해 base64 로 인라인하고, 렌더링은 손으로 쓴 WebGL1
(raw GL, 셰이더 2벌) 이 담당한다. 그래서 HTML 파일 하나를 그냥 열면 돈다.

인터리브 정점 12 B/정점 (패딩 없음):
    pos    3 x uint16  offset 0   전역 bbox 기준 선형 양자화, 오차 = 대각/65535
    normal 3 x int8    offset 6   단위법선 x127
    color  3 x uint8   offset 9   라벨 -> render.MATERIAL 색
인덱스는 uint16. OES_element_index_uint 확장에 기대지 않으려고 부품(=드로우콜)
마다 정점 오프셋을 vertexAttribPointer 로 옮기고, 65535 정점을 넘는 부품은
파이썬에서 조각으로 쪼갠다. VBO/IBO 는 각각 1개, 프레임당 할당은 0 이다.

용량 제어: tessellation 은 1회만 하고, 예산을 넘으면 정점 클러스터 감량(decimate)
격자를 키워가며 다시 패킹한다. tol 을 굵히는 방식은 평면 면(기어 치형)에 거의
안 먹고 시도마다 수십 초가 들어 쓰지 않는다.

공개 API (onepager.py 등에서 그대로 호출):
    viewer_html(comp, title, tol=2.0, max_mb=8, height=620, stats=None) -> str
    viewer_fragment(comp, title=None, tol=2.0, max_mb=8, height=620, stats=None) -> str
    build_mesh(comp, tol, cell) -> dict     (원하면 저수준 접근)
    collect_parts / pack_parts / decimate  (부품별 메시·감량 단계)
"""
from __future__ import annotations
import base64
import re
import time
import numpy as np

from .render import iter_parts_local, tessellate_part_global, basecolor

MAX_VERT = 65535                                        # uint16 인덱스 한계
STRIDE = 12                                             # 인터리브 바이트/정점


# ---------------------------------------------------------------- 메시 빌드
def _vertex_normals(P, F):
    """면적가중 정점법선. GPU 는 정점당 법선이 필요하다(면당 색이 아니라)."""
    tri = P[F]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    acc = np.zeros_like(P)
    idx = F.ravel()
    for k in range(3):
        acc[:, k] = np.bincount(idx, weights=np.repeat(n[:, k], 3), minlength=len(P))
    ln = np.linalg.norm(acc, axis=1)
    bad = ln < 1e-12
    acc[bad] = (0.0, 0.0, 1.0)
    return acc / np.maximum(ln, 1e-12)[:, None]


def _cluster_key(P, cell):
    """좌표를 cell 격자로 양자화한 클러스터 인덱스 (V,)."""
    K = np.round(P / cell).astype(np.int64)
    K -= K.min(axis=0)
    span = K.max(axis=0) + 1
    if float(span[0]) * float(span[1]) * float(span[2]) < 9e18:
        key = (K[:, 0] * span[1] + K[:, 1]) * span[2] + K[:, 2]
    else:                                               # pragma: no cover
        key = np.ascontiguousarray(K).view(
            [("a", "i8"), ("b", "i8"), ("c", "i8")]).ravel()
    return np.unique(key, return_inverse=True)[1]


def decimate(P, F, cell):
    """정점 클러스터링 감량 — 격자 한 칸의 정점을 하나로 합치고 납작해진 삼각형을 버린다.

    tol 을 굵히는 것만으로는 용량이 안 잡힌다. 인볼류트 기어 치형처럼 '평면 면'이
    많은 형상은 삼각형 수가 편차 tol 과 무관하기 때문이다(실측: tol 1->8 로 8배
    굵혀도 삼각형이 절반밖에 안 줄었다). 이 방식은 면의 곡률과 무관하게 O(n) 으로
    확실히 줄고, 이미 만든 메시에 바로 적용되므로 재tessellation 이 필요 없다."""
    if cell <= 0:
        return P, F
    inv = _cluster_key(P, cell)
    nv = int(inv.max()) + 1
    cnt = np.bincount(inv, minlength=nv).astype(np.float64)
    nP = np.empty((nv, 3), np.float64)
    for k in range(3):
        nP[:, k] = np.bincount(inv, weights=P[:, k], minlength=nv) / cnt
    nF = inv[F]
    keep = ((nF[:, 0] != nF[:, 1]) & (nF[:, 1] != nF[:, 2]) & (nF[:, 2] != nF[:, 0]))
    nF = nF[keep]
    if not len(nF):
        return P[:0], np.zeros((0, 3), np.int32)
    used, remap = np.unique(nF.ravel(), return_inverse=True)
    return nP[used], remap.reshape(-1, 3).astype(np.int32)


def collect_parts(comp, tol=2.0):
    """comp -> [(P, F, rgb, name)] 부품별 원본 메시. tessellation 은 여기서 1회뿐."""
    out = []
    for shape, acc, label in iter_parts_local(comp):    # BRep 복제 없는 순회
        # fresh=True: tol 이 실제로 먹게 기존 삼각분할 캐시를 먼저 지운다
        r = tessellate_part_global(shape, acc, tol, fresh=True)
        if r is None:
            continue
        out.append((r[0], r[1], np.array(basecolor(label), np.float64),
                    label or "part"))
    if not out:
        raise RuntimeError("no triangles")
    return out


def pack_parts(parts, cell=0.0):
    """부품 리스트 -> 인터리브 VBO / uint16 IBO / 드로우 레인지.

    정점 12 B: pos 3xuint16(0) + normal 3xint8(6) + color 3xuint8(9). WebGL 은
    '오프셋·스트라이드가 성분 크기의 배수'만 요구하므로 패딩 없이 12 로 붙여도
    된다(uint16 은 짝수 오프셋 0 과 스트라이드 12 를 만족)."""
    chunks = []
    for P, F, rgb, name in parts:
        P, F = decimate(P, F, cell)
        if not len(F):
            continue
        if len(P) <= MAX_VERT:
            chunks.append((P, F, rgb, name))
            continue
        # 65535 정점 초과 부품: 삼각형을 잘라 조각마다 정점을 다시 모은다
        step = max(1, MAX_VERT // 3)
        for s in range(0, len(F), step):
            sub = F[s:s + step]
            uniq, inv = np.unique(sub.ravel(), return_inverse=True)
            chunks.append((P[uniq], inv.reshape(-1, 3).astype(np.int32), rgb, name))
    if not chunks:
        raise RuntimeError("no triangles after decimation")

    allP = np.concatenate([c[0] for c in chunks])
    lo, hi = allP.min(axis=0), allP.max(axis=0)
    span = np.maximum(hi - lo, 1e-9)

    vparts, iparts, draws = [], [], []
    voff = ioff = 0
    for P, F, rgb, name in chunks:
        q = np.clip(np.rint((P - lo) / span * 65535.0), 0, 65535).astype(np.uint16)
        nrm = np.clip(np.rint(_vertex_normals(P, F) * 127.0), -127, 127).astype(np.int8)
        v = np.empty((len(P), STRIDE), np.uint8)
        v[:, 0:6] = q.view(np.uint8).reshape(-1, 6)     # little-endian uint16 x3
        v[:, 6:9] = nrm.view(np.uint8).reshape(-1, 3)
        v[:, 9:12] = np.clip(np.rint(rgb * 255.0), 0, 255).astype(np.uint8)
        vparts.append(v)
        iparts.append(F.astype(np.uint16).ravel())
        draws.append((voff, ioff, int(F.size), name))
        voff += len(P)
        ioff += int(F.size)

    return dict(vbuf=np.concatenate(vparts).tobytes(),
                ibuf=np.concatenate(iparts).tobytes(), draws=draws, lo=lo, hi=hi,
                n_parts=len(chunks), n_tris=ioff // 3, n_verts=voff, cell=cell)


def build_mesh(comp, tol=2.0, cell=0.0):
    """편의 함수 = collect_parts + pack_parts (저수준 접근용)."""
    return pack_parts(collect_parts(comp, tol), cell)


# ---------------------------------------------------------------- HTML 생성
_JS = r"""
(function(){
"use strict";
var WRAP=document.getElementById("__WRAP__");
var CV=document.getElementById("__CV__"), HUD=document.getElementById("__HUD__");
var gl=CV.getContext("webgl",{antialias:true,alpha:false,depth:true});
if(!gl){HUD.textContent="WebGL unavailable in this browser.";return;}

// ---- base64 -> Uint8Array (라이브러리 없이) ----
function b64(s){var bin=atob(s),n=bin.length,u=new Uint8Array(n);
  for(var i=0;i<n;i++)u[i]=bin.charCodeAt(i);return u;}
var VBUF=b64("__VB__"), IBUF=b64("__IB__");
var DRAWS=__DRAWS__, LO=__LO__, HI=__HI__, NTRI=__NTRI__, NPART=__NPART__;

// ---- mat4 유틸 (열우선). 전부 출력버퍼를 받아 프레임당 할당이 0 이다. ----
function mIdent(o){for(var i=0;i<16;i++)o[i]=0;o[0]=o[5]=o[10]=o[15]=1;return o;}
function mMul(a,b,o){                                  // o = a*b (o!==a,b)
  for(var c=0;c<4;c++)for(var r=0;r<4;r++){
    o[c*4+r]=a[r]*b[c*4]+a[4+r]*b[c*4+1]+a[8+r]*b[c*4+2]+a[12+r]*b[c*4+3];}
  return o;}
function mPersp(o,fovy,asp,n,f){
  var t=1/Math.tan(fovy/2);mIdent(o);
  o[0]=t/asp;o[5]=t;o[10]=(f+n)/(n-f);o[11]=-1;o[14]=2*f*n/(n-f);o[15]=0;return o;}
function mLookAt(o,ex,ey,ez){                          // 타깃 = 원점, up = +Z
  var zl=Math.sqrt(ex*ex+ey*ey+ez*ez)||1;
  var zx=ex/zl,zy=ey/zl,zz=ez/zl;
  var xx=-zy,xy=zx,xz=0.0;                             // up(0,0,1) x z
  var xl=Math.sqrt(xx*xx+xy*xy)||1;xx/=xl;xy/=xl;
  var yx=zy*xz-zz*xy, yy=zz*xx-zx*xz, yz=zx*xy-zy*xx;
  o[0]=xx;o[1]=yx;o[2]=zx;o[3]=0;
  o[4]=xy;o[5]=yy;o[6]=zy;o[7]=0;
  o[8]=xz;o[9]=yz;o[10]=zz;o[11]=0;
  o[12]=-(xx*ex+xy*ey+xz*ez);o[13]=-(yx*ex+yy*ey+yz*ez);
  o[14]=-(zx*ex+zy*ey+zz*ez);o[15]=1;return o;}
function m3of(o,m){o[0]=m[0];o[1]=m[1];o[2]=m[2];o[3]=m[4];o[4]=m[5];o[5]=m[6];
  o[6]=m[8];o[7]=m[9];o[8]=m[10];return o;}

// ---- 셰이더 ----
function sh(t,src){var s=gl.createShader(t);gl.shaderSource(s,src);
  gl.compileShader(s);
  if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))
    throw new Error(gl.getShaderInfoLog(s));
  return s;}
function prog(v,f){var p=gl.createProgram();
  gl.attachShader(p,sh(gl.VERTEX_SHADER,v));
  gl.attachShader(p,sh(gl.FRAGMENT_SHADER,f));
  gl.linkProgram(p);
  if(!gl.getProgramParameter(p,gl.LINK_STATUS))throw new Error(gl.getProgramInfoLog(p));
  return p;}

// 조명은 뷰공간 고정(헤드라이트형) — 돌려도 항상 형상이 읽힌다.
// gl_FrontFacing 으로 법선을 뒤집으므로 tessellation 와인딩이 안쪽이어도 정상.
var PM=prog(
 "attribute vec3 aPos;attribute vec3 aNrm;attribute vec3 aCol;"+
 "uniform mat4 uMV,uP;uniform mat3 uN;"+
 "varying vec3 vN,vC,vV;"+
 "void main(){vec4 p=uMV*vec4(aPos,1.0);vV=-p.xyz;vN=uN*aNrm;vC=aCol;"+
 "gl_Position=uP*p;}",
 "precision mediump float;varying vec3 vN,vC,vV;"+
 "void main(){vec3 n=normalize(vN);if(!gl_FrontFacing)n=-n;"+
 "vec3 v=normalize(vV);"+
 "vec3 L1=normalize(vec3(-0.35,0.45,0.82));"+
 "vec3 L2=normalize(vec3(0.55,-0.30,0.35));"+
 "float d1=max(dot(n,L1),0.0), d2=max(dot(n,L2),0.0);"+
 "float hemi=0.5+0.5*n.z;"+
 "vec3 h=normalize(L1+v);float sp=pow(max(dot(n,h),0.0),40.0)*0.30;"+
 "float fr=pow(1.0-max(dot(n,v),0.0),3.0)*0.10;"+
 "vec3 lin=pow(vC,vec3(2.2))*(0.20*hemi+0.85*d1+0.28*d2)+vec3(sp+fr);"+
 "gl_FragColor=vec4(pow(clamp(lin,0.0,1.0),vec3(1.0/2.2)),1.0);}");

var PB=prog(                                   // 배경 그라디언트(전체화면 삼각형)
 "attribute vec2 aP;varying vec2 vUV;"+
 "void main(){vUV=aP*0.5+0.5;gl_Position=vec4(aP,0.0,1.0);}",
 "precision mediump float;varying vec2 vUV;"+
 "void main(){vec3 top=vec3(0.808,0.839,0.878),bot=vec3(0.949,0.957,0.969);"+
 "vec3 c=mix(bot,top,vUV.y);"+
 "float r=length((vUV-0.5)*vec2(1.6,1.0));c*=1.0-0.12*r*r;"+
 "gl_FragColor=vec4(c,1.0);}");

var aPos=gl.getAttribLocation(PM,"aPos"), aNrm=gl.getAttribLocation(PM,"aNrm"),
    aCol=gl.getAttribLocation(PM,"aCol"), uMV=gl.getUniformLocation(PM,"uMV"),
    uP=gl.getUniformLocation(PM,"uP"), uN=gl.getUniformLocation(PM,"uN");
var aP=gl.getAttribLocation(PB,"aP");

var vbo=gl.createBuffer();
gl.bindBuffer(gl.ARRAY_BUFFER,vbo);gl.bufferData(gl.ARRAY_BUFFER,VBUF,gl.STATIC_DRAW);
var ibo=gl.createBuffer();
gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,ibo);
gl.bufferData(gl.ELEMENT_ARRAY_BUFFER,IBUF,gl.STATIC_DRAW);
var quad=gl.createBuffer();
gl.bindBuffer(gl.ARRAY_BUFFER,quad);
gl.bufferData(gl.ARRAY_BUFFER,new Float32Array([-1,-1,3,-1,-1,3]),gl.STATIC_DRAW);

// ---- 모델 행렬: 정규화 uint16([0,1]) 격자 -> 중심원점·지름 1 로 ----
// 속성을 normalized=true 로 읽으므로 aPos 는 이미 [0,1] 이다. 축별 스팬은
// MODEL 의 대각에서 되살리고, 전체를 대각선 길이로 나눠 등방 축소한다.
// 법선은 파이썬에서 월드 기준으로 계산해 보냈고 남은 변환이 '회전 + 등방 스케일'
// 뿐이므로 uN 에는 뷰 회전만 넣으면 된다(역전치 불필요).
var SX=HI[0]-LO[0], SY=HI[1]-LO[1], SZ=HI[2]-LO[2];
var DIAG=Math.sqrt(SX*SX+SY*SY+SZ*SZ)||1, IS=1.0/DIAG;
var MODEL=mIdent(new Float32Array(16));
MODEL[0]=SX*IS; MODEL[5]=SY*IS; MODEL[10]=SZ*IS;
MODEL[12]=-SX*0.5*IS; MODEL[13]=-SY*0.5*IS; MODEL[14]=-SZ*0.5*IS;

// ---- 카메라 ----
var FOVY=Math.PI/5.2, MARGIN=0.88;
// 자동 맞춤: bbox 8꼭짓점이 |ndc| <= MARGIN 안에 들어오는 최소 거리를 닫힌형으로.
// eye = d*u 이므로 w = d - p.u 이고, 조건 (t/asp)|p.x| <= MARGIN*w 를 d 로 풀면
// d >= p.u + (t/asp)|p.x|/MARGIN. 8개 꼭짓점·양축의 최대값이 곧 답이다.
function fitDist(az,el,asp){
  var ce=Math.cos(el), se=Math.sin(el);
  var zx=ce*Math.cos(az), zy=ce*Math.sin(az), zz=se;
  var hl=Math.sqrt(zx*zx+zy*zy)||1;
  var xx=-zy/hl, xy=zx/hl, xz=0.0;
  var yx=zy*xz-zz*xy, yy=zz*xx-zx*xz, yz=zx*xy-zy*xx;
  var t=1/Math.tan(FOVY/2), d=0.0;
  for(var i=0;i<8;i++){
    var px=((i&1)?0.5:-0.5)*SX*IS, py=((i&2)?0.5:-0.5)*SY*IS,
        pz=((i&4)?0.5:-0.5)*SZ*IS;
    var pu=px*zx+py*zy+pz*zz;
    var pxv=px*xx+py*xy+pz*xz, pyv=px*yx+py*yy+pz*yz;
    d=Math.max(d, pu+(t/asp)*Math.abs(pxv)/MARGIN, pu+t*Math.abs(pyv)/MARGIN);
  }
  return Math.max(d,0.4);
}
var HOME={az:0.78,el:0.34};
var cam={az:HOME.az,el:HOME.el,dist:2.5,tx:0,ty:0};
function reset(){cam.az=HOME.az;cam.el=HOME.el;cam.tx=0;cam.ty=0;
  cam.dist=fitDist(cam.az,cam.el,Math.max(0.2,CV.width/Math.max(1,CV.height)));}

var drag=0,lx=0,ly=0,touched=0;
CV.addEventListener("pointerdown",function(e){
  drag=(e.button===2||e.shiftKey)?2:1;lx=e.clientX;ly=e.clientY;touched=1;
  if(CV.setPointerCapture)CV.setPointerCapture(e.pointerId);
  e.preventDefault();});
window.addEventListener("pointermove",function(e){
  if(!drag)return;
  var dx=e.clientX-lx,dy=e.clientY-ly;lx=e.clientX;ly=e.clientY;
  if(drag===1){cam.az-=dx*0.008;
    cam.el=Math.max(-1.52,Math.min(1.52,cam.el+dy*0.008));}
  else{cam.tx+=dx*0.0022*cam.dist;cam.ty-=dy*0.0022*cam.dist;}});
window.addEventListener("pointerup",function(){drag=0;});
CV.addEventListener("contextmenu",function(e){e.preventDefault();});
CV.addEventListener("wheel",function(e){
  cam.dist=Math.max(0.35,Math.min(14,cam.dist*Math.exp(e.deltaY*0.0012)));
  touched=1;e.preventDefault();},{passive:false});
window.addEventListener("keydown",function(e){
  if(e.key==="r"||e.key==="R")reset();});

// ---- 프레임 루프 (미리 잡아둔 버퍼만 재사용) ----
var P=new Float32Array(16), V=new Float32Array(16), PAN=mIdent(new Float32Array(16));
var PV=new Float32Array(16), MV=new Float32Array(16), N3=new Float32Array(9);
var frames=0, tlast=0, base=NPART+" parts / "+NTRI.toLocaleString()+" tris";
var tip="   drag=orbit  shift/right-drag=pan  wheel=zoom  R=reset";
HUD.textContent=base+tip;

function frame(now){
  var r=Math.min(window.devicePixelRatio||1,2);
  var w=Math.max(1,Math.round(WRAP.clientWidth*r));
  var h=Math.max(1,Math.round(WRAP.clientHeight*r));
  // 사용자가 아직 조작하지 않았다면 크기가 바뀔 때마다 다시 맞춘다(첫 프레임의
  // 300x150 기본 캔버스로 잘못 맞춰 굳는 것을 막는다).
  if(CV.width!==w||CV.height!==h){CV.width=w;CV.height=h;if(!touched)reset();}
  gl.viewport(0,0,w,h);

  gl.disable(gl.DEPTH_TEST);gl.depthMask(false);
  gl.useProgram(PB);
  gl.bindBuffer(gl.ARRAY_BUFFER,quad);
  gl.enableVertexAttribArray(aP);gl.vertexAttribPointer(aP,2,gl.FLOAT,false,0,0);
  gl.drawArrays(gl.TRIANGLES,0,3);
  gl.disableVertexAttribArray(aP);

  gl.enable(gl.DEPTH_TEST);gl.depthMask(true);gl.clear(gl.DEPTH_BUFFER_BIT);
  gl.disable(gl.CULL_FACE);                    // 셰이더가 양면 처리
  gl.useProgram(PM);
  mPersp(P,FOVY,w/h,0.02,60.0);
  var ce=Math.cos(cam.el), se=Math.sin(cam.el);
  mLookAt(V,cam.dist*ce*Math.cos(cam.az),cam.dist*ce*Math.sin(cam.az),cam.dist*se);
  PAN[12]=cam.tx;PAN[13]=cam.ty;
  mMul(PAN,V,PV);
  mMul(PV,MODEL,MV);
  m3of(N3,PV);
  gl.uniformMatrix4fv(uP,false,P);
  gl.uniformMatrix4fv(uMV,false,MV);
  gl.uniformMatrix3fv(uN,false,N3);
  gl.bindBuffer(gl.ARRAY_BUFFER,vbo);
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,ibo);
  gl.enableVertexAttribArray(aPos);
  gl.enableVertexAttribArray(aNrm);
  gl.enableVertexAttribArray(aCol);
  for(var i=0;i<DRAWS.length;i++){
    var d=DRAWS[i], vb=d[0]*12;                // WebGL1 엔 baseVertex 가 없어서
    gl.vertexAttribPointer(aPos,3,gl.UNSIGNED_SHORT,true,12,vb);      // 속성
    gl.vertexAttribPointer(aNrm,3,gl.BYTE,true,12,vb+6);              // 오프셋을
    gl.vertexAttribPointer(aCol,3,gl.UNSIGNED_BYTE,true,12,vb+9);     // 옮긴다
    gl.drawElements(gl.TRIANGLES,d[2],gl.UNSIGNED_SHORT,d[1]*2);
  }
  frames++;
  if(now-tlast>500){
    HUD.textContent=base+" / "+Math.round(frames*1000/(now-tlast))+" fps"+tip;
    frames=0;tlast=now;}
  requestAnimationFrame(frame);
}
requestAnimationFrame(function(t){tlast=t;frame(t);});
})();
"""


_CSS = """
.__P__wrap{position:relative;width:100%;height:__H__px;border-radius:10px;
  overflow:hidden;background:#eef1f5;border:1px solid #d5dae2;
  font:13px/1.4 -apple-system,Segoe UI,Roboto,sans-serif}
.__P__wrap canvas{display:block;width:100%;height:100%;touch-action:none;
  cursor:grab}
.__P__wrap canvas:active{cursor:grabbing}
.__P__hud{position:absolute;left:10px;bottom:9px;color:#39414d;
  background:rgba(255,255,255,.72);padding:4px 9px;border-radius:6px;
  font-size:11.5px;pointer-events:none;white-space:nowrap;overflow:hidden;
  max-width:calc(100% - 20px);text-overflow:ellipsis}
.__P__ttl{position:absolute;left:12px;top:10px;color:#20242b;font-weight:600;
  font-size:13.5px;pointer-events:none}
"""


def _uid(seed):
    return "v%s" % (abs(hash((seed, time.time_ns() // 1000))) % 0xFFFFFF)


def _emit(mesh, title, height, uid):
    """mesh dict -> 조각 HTML 문자열(<style> + <div> + <script>).

    uid 접두사가 CSS 클래스와 요소 id 를 모두 감싸므로 한 문서에 여러 개를 넣어도
    충돌하지 않는다. JS 전체가 즉시실행 함수라 전역 심볼도 남기지 않는다."""
    vb = base64.b64encode(mesh["vbuf"]).decode("ascii")
    ib = base64.b64encode(mesh["ibuf"]).decode("ascii")
    draws = "[" + ",".join("[%d,%d,%d]" % (d[0], d[1], d[2]) for d in mesh["draws"]) + "]"
    js = (_JS.replace("__CV__", uid + "c").replace("__HUD__", uid + "h")
             .replace("__WRAP__", uid + "w")
             .replace("__VB__", vb).replace("__IB__", ib)
             .replace("__DRAWS__", draws)
             .replace("__LO__", "[%.6g,%.6g,%.6g]" % tuple(mesh["lo"]))
             .replace("__HI__", "[%.6g,%.6g,%.6g]" % tuple(mesh["hi"]))
             .replace("__NTRI__", str(mesh["n_tris"]))
             .replace("__NPART__", str(mesh["n_parts"])))
    css = _CSS.replace("__P__", uid).replace("__H__", str(int(height)))
    ttl = ('<div class="%sttl">%s</div>' % (uid, _esc(title))) if title else ""
    frag = ('<style>%s</style>\n'
            '<div class="%swrap" id="%sw"><canvas id="%sc"></canvas>%s'
            '<div class="%shud" id="%sh"></div></div>\n'
            '<script>%s</script>' % (css, uid, uid, uid, ttl, uid, uid, js))
    return frag


def _esc(s):
    return (str(s).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;"))


def _mesh_within_budget(comp, tol, max_mb, quiet, stats):
    """max_mb 안에 들어올 때까지 감량 격자를 키워가며 메시를 만든다. (mesh, cell) 반환.

    tessellation 은 딱 1회다. 이후 조절은 정점 클러스터 감량(decimate)으로 한다.
    tol 을 굵혀 재tessellation 하는 방식은 (a) 평면 면(기어 치형)에는 거의 안 먹고
    (b) 시도마다 수십 초가 들어 둘 다 나빴다.

    격자는 '예산에 드는 상한'을 배수로 찾은 뒤 0 과의 사이를 5회 이분한다. 그래야
    예산의 95% 를 채우는 가장 고운 메시가 나온다(한 번에 키우면 10.3 MB -> 1.7 MB
    로 크게 넘겨 삼각형을 4.6배나 더 버렸다)."""
    budget = max_mb * 1024 * 1024
    t0 = time.time()
    parts = collect_parts(comp, tol)
    allmin = np.min([p[0].min(axis=0) for p in parts], axis=0)
    allmax = np.max([p[0].max(axis=0) for p in parts], axis=0)
    diag = float(np.linalg.norm(allmax - allmin)) or 1.0
    if not quiet:
        print("  [viewer] tessellate tol %.2f  parts %d  tris %d  (%.1fs)"
              % (tol, len(parts), sum(len(p[1]) for p in parts), time.time() - t0))

    def attempt(cell):
        m = pack_parts(parts, cell)
        # base64 는 4/3 배, HTML 골격·JS 는 ~22 kB
        n = (len(m["vbuf"]) + len(m["ibuf"])) * 4 // 3 + 22000
        if not quiet:
            print("  [viewer] cell %7.3f mm  parts %4d  tris %8d  payload %5.2f MB"
                  % (cell, m["n_parts"], m["n_tris"], n / 1e6))
        return m, n

    def done(m, n, cell):
        if stats is not None:
            stats.update(tol=tol, cell=cell, n_parts=m["n_parts"],
                         n_tris=m["n_tris"], n_verts=m["n_verts"], payload_bytes=n)
        return m, cell

    mesh, approx = attempt(0.0)
    if approx <= budget:
        return done(mesh, approx, 0.0)

    # 예산에 드는 격자를 먼저 찾고(상한), 0 과의 사이를 이분해 '들어가는 것 중
    # 가장 고운' 메시를 고른다. 한 번에 키우면 10 MB -> 1.7 MB 처럼 크게 넘겨
    # 필요 이상으로 뭉갠다(실측).
    hi = diag * 0.0015
    best = None
    for _ in range(7):
        m, n = attempt(hi)
        if n <= budget:
            best = (m, n, hi)
            break
        hi *= 2.0
    if best is None:
        return done(m, n, hi)
    lo = 0.0
    for _ in range(5):
        mid = 0.5 * (lo + hi)
        m, n = attempt(mid)
        if n <= budget:
            best, hi = (m, n, mid), mid
        else:
            lo = mid
    return done(*best)


def viewer_fragment(comp, title=None, tol=2.0, max_mb=8, height=620,
                    stats=None, quiet=True):
    """다른 페이지에 그대로 붙일 수 있는 <style>+<div>+<script> 블록.

    요소 id/클래스는 호출마다 고유 접두사를 받으므로 한 페이지에 여러 개를 넣어도
    충돌하지 않는다. 전역 심볼은 남기지 않는다(즉시실행 함수로 감쌈)."""
    mesh, _cell = _mesh_within_budget(comp, tol, max_mb, quiet, stats)
    frag = _emit(mesh, title, height, _uid(title or "v"))
    if stats is not None:
        stats["html_bytes"] = len(frag)
    return frag


def viewer_html(comp, title="3D viewer", tol=2.0, max_mb=8, height=620,
                stats=None, quiet=True):
    """단독 실행 가능한 완전한 HTML 문서 문자열."""
    frag = viewer_fragment(comp, None, tol, max_mb, height, stats, quiet)
    doc = ("<!doctype html>\n<html lang=\"ko\"><head><meta charset=\"utf-8\">\n"
           "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">\n"
           "<title>%s</title>\n<style>body{margin:0;padding:18px;"
           "background:#f6f7f9;font:14px/1.5 -apple-system,Segoe UI,Roboto,sans-serif;"
           "color:#20242b}h1{font-size:17px;margin:0 0 12px}</style></head>\n"
           "<body><h1>%s</h1>\n%s\n</body></html>\n"
           % (_esc(title), _esc(title), frag))
    if stats is not None:
        stats["html_bytes"] = len(doc)
    return doc


def extract_scripts(html):
    """<script> 본문만 뽑아낸다 — node --check 용(브라우저 없이 문법 검증)."""
    return re.findall(r"<script[^>]*>(.*?)</script>", html, re.S)
