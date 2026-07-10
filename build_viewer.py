"""Build a standalone 3D viewer (outputs/viewer.html) from outputs/tiltrotor.stl.

No web server, no CAD software: double-click viewer.html and it opens in any
browser as an interactive 3D model (drag = orbit, wheel = zoom, right-drag = pan).
The mesh is embedded (base64) and shaded with a self-contained WebGL2 renderer —
fully offline.

Usage:  python build_viewer.py            (reads outputs/tiltrotor.stl)
"""
import base64
import struct
import sys
from pathlib import Path

OUT = Path(__file__).resolve().parent / "outputs"
STL = OUT / "tiltrotor.stl"
HTML = OUT / "viewer.html"


def read_binary_stl(path: Path):
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    pos = bytearray()                       # interleaved xyz per vertex (Float32)
    off = 84
    xs, ys, zs = [], [], []
    for _ in range(n):
        # 12 floats: normal(3) + v0(3) + v1(3) + v2(3); we keep the 9 vertex floats
        vals = struct.unpack_from("<12f", data, off)
        off += 50                            # 48 float bytes + 2 attribute bytes
        for k in (3, 6, 9):                  # v0, v1, v2
            x, y, z = vals[k], vals[k + 1], vals[k + 2]
            pos += struct.pack("<3f", x, y, z)
            xs.append(x); ys.append(y); zs.append(z)
    ctr = ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, (min(zs) + max(zs)) / 2)
    radius = max(max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs)) / 2 or 1.0
    return bytes(pos), n, ctr, radius


HTML_TEMPLATE = """<!doctype html><html><head><meta charset="utf-8">
<title>Tiltrotor — 3D viewer</title>
<style>
 html,body{margin:0;height:100%;overflow:hidden;background:#1a1d21;font:13px system-ui,sans-serif}
 #c{display:block;width:100vw;height:100vh;cursor:grab} #c:active{cursor:grabbing}
 #hud{position:fixed;top:10px;left:12px;color:#c7d0da;background:#0007;padding:8px 11px;border-radius:8px;pointer-events:none}
 #hud b{color:#7db3ff} .k{color:#8a95a2}
</style></head><body>
<canvas id="c"></canvas>
<div id="hud"><b>TILTROTOR</b> · __NTRI__k triangles<br>
<span class="k">드래그</span> 회전 · <span class="k">휠</span> 확대 · <span class="k">우클릭드래그</span> 이동 · <span class="k">더블클릭</span> 리셋</div>
<script>
const MESH_B64="__MESH__", CTR=[__CX__,__CY__,__CZ__], RAD=__RAD__;
const pos=new Float32Array(Uint8Array.from(atob(MESH_B64),c=>c.charCodeAt(0)).buffer);
const cv=document.getElementById('c'), gl=cv.getContext('webgl2',{antialias:true});
if(!gl){document.body.innerHTML='<p style=color:#fff;padding:20px>WebGL2 미지원 브라우저입니다.</p>';}
const vs=`#version 300 es
layout(location=0) in vec3 p; uniform mat4 uMVP, uMV; out vec3 vp;
void main(){ vp=(uMV*vec4(p,1.)).xyz; gl_Position=uMVP*vec4(p,1.); }`;
const fs=`#version 300 es
precision highp float; in vec3 vp; out vec4 o;
void main(){ vec3 n=normalize(cross(dFdx(vp),dFdy(vp)));
 vec3 L=normalize(vec3(0.4,0.5,0.9)); float d=0.35+0.65*max(dot(n,L),0.);
 float rim=pow(1.-max(dot(n,normalize(-vp)),0.),2.)*0.25;
 vec3 col=vec3(0.62,0.71,0.82)*d+rim; o=vec4(pow(col,vec3(0.85)),1.); }`;
function sh(t,s){const o=gl.createShader(t);gl.shaderSource(o,s);gl.compileShader(o);return o;}
const prog=gl.createProgram();gl.attachShader(prog,sh(gl.VERTEX_SHADER,vs));gl.attachShader(prog,sh(gl.FRAGMENT_SHADER,fs));
gl.linkProgram(prog);gl.useProgram(prog);
const vao=gl.createVertexArray();gl.bindVertexArray(vao);
const b=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.bufferData(gl.ARRAY_BUFFER,pos,gl.STATIC_DRAW);
gl.enableVertexAttribArray(0);gl.vertexAttribPointer(0,3,gl.FLOAT,false,0,0);
gl.enable(gl.DEPTH_TEST);gl.clearColor(0.102,0.114,0.129,1);
const N=pos.length/3;
let yaw=-0.9, pitch=0.5, dist=RAD*3.2, panx=0, pany=0;
function M4mul(a,b){const r=new Float32Array(16);for(let i=0;i<4;i++)for(let j=0;j<4;j++){let s=0;for(let k=0;k<4;k++)s+=a[k*4+j]*b[i*4+k];r[i*4+j]=s;}return r;}
function persp(f,ar,n,fa){const t=1/Math.tan(f/2);return new Float32Array([t/ar,0,0,0, 0,t,0,0, 0,0,(fa+n)/(n-fa),-1, 0,0,2*fa*n/(n-fa),0]);}
function trans(x,y,z){const m=new Float32Array(16);m[0]=m[5]=m[10]=m[15]=1;m[12]=x;m[13]=y;m[14]=z;return m;}
function rotX(a){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([1,0,0,0,0,c,s,0,0,-s,c,0,0,0,0,1]);}
function rotY(a){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([c,0,-s,0,0,1,0,0,s,0,c,0,0,0,0,1]);}
function draw(){
 const w=cv.clientWidth,h=cv.clientHeight,dpr=Math.min(devicePixelRatio,2);
 cv.width=w*dpr;cv.height=h*dpr;gl.viewport(0,0,cv.width,cv.height);
 gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
 let MV=trans(-CTR[0],-CTR[1],-CTR[2]);
 MV=M4mul(rotY(yaw),MV); MV=M4mul(rotX(pitch),MV);
 MV=M4mul(trans(panx,pany,-dist),MV);
 const P=persp(0.9,w/h,RAD*0.05,RAD*20);
 const MVP=M4mul(P,MV);
 gl.uniformMatrix4fv(gl.getUniformLocation(prog,'uMVP'),false,MVP);
 gl.uniformMatrix4fv(gl.getUniformLocation(prog,'uMV'),false,MV);
 gl.drawArrays(gl.TRIANGLES,0,N);
}
let px,py,btn=-1;
cv.addEventListener('mousedown',e=>{btn=e.button;px=e.clientX;py=e.clientY;e.preventDefault();});
addEventListener('mouseup',()=>btn=-1);
addEventListener('mousemove',e=>{if(btn<0)return;const dx=e.clientX-px,dy=e.clientY-py;px=e.clientX;py=e.clientY;
 if(btn===0){yaw+=dx*0.01;pitch+=dy*0.01;pitch=Math.max(-1.55,Math.min(1.55,pitch));}
 else{panx+=dx*dist*0.0016;pany-=dy*dist*0.0016;} draw();});
cv.addEventListener('wheel',e=>{dist*=Math.exp(e.deltaY*0.0011);dist=Math.max(RAD*0.4,Math.min(RAD*20,dist));draw();e.preventDefault();},{passive:false});
cv.addEventListener('dblclick',()=>{yaw=-0.9;pitch=0.5;dist=RAD*3.2;panx=pany=0;draw();});
cv.addEventListener('contextmenu',e=>e.preventDefault());
addEventListener('resize',draw); draw();
</script></body></html>"""


def main():
    if not STL.exists():
        print(f"ERROR: {STL} not found — run generate.py first.", file=sys.stderr)
        sys.exit(1)
    pos, n, ctr, radius = read_binary_stl(STL)
    html = (HTML_TEMPLATE
            .replace("__MESH__", base64.b64encode(pos).decode())
            .replace("__NTRI__", f"{n/1000:.0f}")
            .replace("__CX__", repr(ctr[0])).replace("__CY__", repr(ctr[1]))
            .replace("__CZ__", repr(ctr[2])).replace("__RAD__", repr(radius)))
    HTML.write_text(html, encoding="utf-8")
    print(f"wrote {HTML}  ({len(html)/1024/1024:.1f} MB, {n} triangles)")
    print("-> double-click outputs/viewer.html to view in any browser (offline).")


if __name__ == "__main__":
    main()
