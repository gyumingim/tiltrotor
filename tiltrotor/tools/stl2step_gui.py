# -*- coding: utf-8 -*-
"""STL -> STEP 변환기 (GUI + CLI).

STL은 삼각형 메시라서 STEP으로는 "삼각형마다 평면 면을 만든 각진 솔리드"로 바뀝니다 (FreeCAD의 '메시에서 형상 만들기'와 같음).
- 봉합(sewing): 삼각형 면들을 허용차 안에서 붙여 닫힌 셸을 만들고, 닫힌 셸은 솔리드로 만듭니다.
- 동일평면 합치기(UnifySameDomain): 같은 평면에 놓인 삼각형들을 한 면으로 합쳐 면 수와 파일 크기를 줄입니다 (평평한 부위에 효과).
- 단위: STL에는 단위가 없어 mm로 간주합니다 (배율 옵션으로 inch 등 보정).
곡면은 그대로 각져 있으므로 Fusion 등에서 열면 면이 많은 B-rep이 됩니다 (수만 삼각형이면 느려짐).

실행:  python stl2step_gui.py                 -> GUI
       python stl2step_gui.py a.stl b.stl -o out_dir [--tol 0.01] [--no-unify] [--scale 25.4]   -> CLI
OpenCascade(OCP, build123d 가상환경) 필요.
"""
import argparse, os, sys, threading, time, traceback
from pathlib import Path

from OCP.StlAPI import StlAPI_Reader
from OCP.TopoDS import TopoDS_Shape, TopoDS, TopoDS_Compound
from OCP.BRep import BRep_Builder
from OCP.BRepBuilderAPI import BRepBuilderAPI_Sewing, BRepBuilderAPI_MakeSolid, BRepBuilderAPI_Transform
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SHELL, TopAbs_FACE
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
from OCP.Interface import Interface_Static
from OCP.BRepLib import BRepLib
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.gp import gp_Trsf
from OCP.IFSelect import IFSelect_ReturnStatus


def count(shape, kind):
    n = 0; ex = TopExp_Explorer(shape, kind)
    while ex.More():
        n += 1; ex.Next()
    return n


def convert(stl_path, step_path, tol=0.01, unify=True, scale=1.0, log=print):
    """returns dict(triangles, shells, closed, solids, faces, volume_mm3, seconds, size_kB)"""
    t0 = time.time()
    shape = TopoDS_Shape()
    if not StlAPI_Reader().Read(shape, str(stl_path)):
        raise RuntimeError("STL을 읽을 수 없습니다: %s" % stl_path)
    n_tri = count(shape, TopAbs_FACE)
    log("  삼각형 %d개 읽음" % n_tri)
    if scale != 1.0:
        tr = gp_Trsf(); tr.SetScaleFactor(scale); shape = BRepBuilderAPI_Transform(shape, tr, True).Shape()
    sew = BRepBuilderAPI_Sewing(tol); sew.Add(shape); sew.Perform(); sewed = sew.SewedShape()
    shells = []; ex = TopExp_Explorer(sewed, TopAbs_SHELL)
    while ex.More():
        shells.append(TopoDS.Shell_s(ex.Current())); ex.Next()
    closed = [s.Closed() for s in shells]
    log("  봉합: 셸 %d개 (닫힘 %d개), 허용차 %.3g mm" % (len(shells), sum(closed), tol))
    builder = BRep_Builder(); comp = TopoDS_Compound(); builder.MakeCompound(comp)
    n_solid = 0; volume = 0.0
    for s, c in zip(shells, closed):
        if c:
            ms = BRepBuilderAPI_MakeSolid(s); solid = ms.Solid()
            try: BRepLib.OrientClosedSolid_s(solid)
            except Exception: pass
            props = GProp_GProps(); BRepGProp.VolumeProperties_s(solid, props); volume += abs(props.Mass())
            builder.Add(comp, solid); n_solid += 1
        else:
            builder.Add(comp, s)                      # open shell stays a surface body
    if not shells:
        builder.Add(comp, sewed)
    result = comp
    if unify:
        uni = ShapeUpgrade_UnifySameDomain(comp, True, True, True); uni.Build(); result = uni.Shape()
    n_faces = count(result, TopAbs_FACE)
    log("  면 %d개%s, 솔리드 %d개, 부피 %.2f cm3" % (n_faces, " (동일평면 합침)" if unify else "", n_solid, volume / 1000.0))
    Interface_Static.SetCVal_s("write.step.unit", "MM")
    Interface_Static.SetCVal_s("write.step.schema", "AP214")
    w = STEPControl_Writer()
    if w.Transfer(result, STEPControl_AsIs) != IFSelect_ReturnStatus.IFSelect_RetDone:
        raise RuntimeError("STEP 변환 실패 (Transfer)")
    if w.Write(str(step_path)) != IFSelect_ReturnStatus.IFSelect_RetDone:
        raise RuntimeError("STEP 쓰기 실패: %s" % step_path)
    size_kB = os.path.getsize(step_path) // 1024
    dt = time.time() - t0
    log("  -> %s (%d kB, %.1f s)" % (Path(step_path).name, size_kB, dt))
    return dict(triangles=n_tri, shells=len(shells), closed=sum(closed), solids=n_solid, faces=n_faces, volume_mm3=volume, seconds=dt, size_kB=size_kB)


def run_cli(args):
    out_dir = Path(args.output) if args.output else None
    ok = 0
    for f in args.files:
        src = Path(f); dst = (out_dir or src.parent) / (src.stem + ".step")
        if out_dir: out_dir.mkdir(parents=True, exist_ok=True)
        print(src.name)
        try:
            convert(src, dst, tol=args.tol, unify=not args.no_unify, scale=args.scale); ok += 1
        except Exception as ex:
            print("  실패:", ex)
    print("%d/%d 변환" % (ok, len(args.files)))


def run_gui():
    import tkinter as tk
    from tkinter import ttk, filedialog, messagebox
    root = tk.Tk(); root.title("STL → STEP 변환기"); root.geometry("760x560"); root.minsize(640, 480)
    files = []
    frm = ttk.Frame(root, padding=10); frm.pack(fill="both", expand=True)
    # ---- file list ----
    top = ttk.Frame(frm); top.pack(fill="x")
    ttk.Label(top, text="STL 파일").pack(side="left")
    btns = ttk.Frame(top); btns.pack(side="right")
    lst = tk.Listbox(frm, height=8, selectmode="extended"); lst.pack(fill="both", expand=False, pady=(4, 8))
    def add_files():
        for p in filedialog.askopenfilenames(title="STL 파일 선택", filetypes=[("STL", "*.stl *.STL"), ("모든 파일", "*.*")]):
            if p not in files:
                files.append(p); lst.insert("end", p)
    def remove_sel():
        for i in reversed(lst.curselection()):
            files.pop(i); lst.delete(i)
    def clear_all():
        files.clear(); lst.delete(0, "end")
    ttk.Button(btns, text="파일 추가…", command=add_files).pack(side="left", padx=2)
    ttk.Button(btns, text="선택 제거", command=remove_sel).pack(side="left", padx=2)
    ttk.Button(btns, text="모두 지우기", command=clear_all).pack(side="left", padx=2)
    # ---- output + options ----
    opt = ttk.LabelFrame(frm, text="출력·옵션", padding=8); opt.pack(fill="x", pady=(0, 8))
    out_var = tk.StringVar(value=""); same_var = tk.BooleanVar(value=True)
    r0 = ttk.Frame(opt); r0.pack(fill="x", pady=2)
    ttk.Checkbutton(r0, text="STL과 같은 폴더에 저장", variable=same_var, command=lambda: out_entry.configure(state="disabled" if same_var.get() else "normal")).pack(side="left")
    out_entry = ttk.Entry(r0, textvariable=out_var, state="disabled"); out_entry.pack(side="left", fill="x", expand=True, padx=6)
    def pick_out():
        d = filedialog.askdirectory(title="출력 폴더")
        if d: out_var.set(d); same_var.set(False); out_entry.configure(state="normal")
    ttk.Button(r0, text="폴더…", command=pick_out).pack(side="left")
    r1 = ttk.Frame(opt); r1.pack(fill="x", pady=2)
    tol_var = tk.StringVar(value="0.01"); scale_var = tk.StringVar(value="1.0"); unify_var = tk.BooleanVar(value=True)
    ttk.Label(r1, text="봉합 허용차 (mm)").pack(side="left"); ttk.Entry(r1, textvariable=tol_var, width=8).pack(side="left", padx=(4, 14))
    ttk.Label(r1, text="배율 (inch 파일이면 25.4)").pack(side="left"); ttk.Entry(r1, textvariable=scale_var, width=8).pack(side="left", padx=(4, 14))
    ttk.Checkbutton(r1, text="같은 평면 삼각형 합치기 (면 수·용량 감소)", variable=unify_var).pack(side="left")
    # ---- run + log ----
    r2 = ttk.Frame(frm); r2.pack(fill="x")
    prog = ttk.Progressbar(r2, mode="determinate"); prog.pack(side="left", fill="x", expand=True, padx=(0, 8))
    run_btn = ttk.Button(r2, text="변환 시작"); run_btn.pack(side="right")
    log = tk.Text(frm, height=14, wrap="word", state="disabled"); log.pack(fill="both", expand=True, pady=(8, 0))
    def logln(msg):
        def _do():
            log.configure(state="normal"); log.insert("end", msg + "\n"); log.see("end"); log.configure(state="disabled")
        root.after(0, _do)
    def worker(paths, out_dir, tol, unify, scale):
        ok = 0
        for i, p in enumerate(paths):
            src = Path(p); dst = (Path(out_dir) if out_dir else src.parent) / (src.stem + ".step")
            logln("[%d/%d] %s" % (i + 1, len(paths), src.name))
            try:
                if out_dir: Path(out_dir).mkdir(parents=True, exist_ok=True)
                r = convert(src, dst, tol=tol, unify=unify, scale=scale, log=logln); ok += 1
                if r["closed"] < r["shells"]: logln("  주의: 닫히지 않은 셸 %d개 — STL에 구멍이 있거나 허용차가 작습니다 (0.05로 올려 보세요)" % (r["shells"] - r["closed"]))
            except Exception as ex:
                logln("  실패: %s" % ex); logln(traceback.format_exc(limit=2))
            root.after(0, lambda v=i + 1: prog.configure(value=v))
        logln("완료: %d/%d 변환" % (ok, len(paths)))
        root.after(0, lambda: run_btn.configure(state="normal"))
    def start():
        if not files:
            messagebox.showinfo("STL → STEP", "먼저 STL 파일을 추가하세요."); return
        try:
            tol = float(tol_var.get()); scale = float(scale_var.get())
        except ValueError:
            messagebox.showerror("STL → STEP", "허용차·배율은 숫자여야 합니다."); return
        out_dir = None if same_var.get() else (out_var.get().strip() or None)
        run_btn.configure(state="disabled"); prog.configure(maximum=len(files), value=0)
        log.configure(state="normal"); log.delete("1.0", "end"); log.configure(state="disabled")
        threading.Thread(target=worker, args=(list(files), out_dir, tol, unify_var.get(), scale), daemon=True).start()
    run_btn.configure(command=start)
    logln("STL을 추가하고 '변환 시작'을 누르세요. 결과는 삼각형 면으로 된 STEP 솔리드입니다 (곡면은 각져 있음).")
    root.mainloop()


if __name__ == "__main__":
    if len(sys.argv) > 1:
        ap = argparse.ArgumentParser(description="STL -> STEP")
        ap.add_argument("files", nargs="+"); ap.add_argument("-o", "--output", default=None)
        ap.add_argument("--tol", type=float, default=0.01); ap.add_argument("--no-unify", action="store_true"); ap.add_argument("--scale", type=float, default=1.0)
        run_cli(ap.parse_args())
    else:
        run_gui()
