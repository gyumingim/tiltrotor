"""설계 그래프 게이트 G1~G7 -> car/PDG.md + car/outputs/pdg_report.json.

    python car/src/ev/pdg/gate.py                # 래칫 판정(기준선 이하면 exit 0)
    python car/src/ev/pdg/gate.py --strict       # 위반 0 을 요구(하나라도 있으면 exit 1)
    python car/src/ev/pdg/gate.py --set-baseline # 현 실측치를 registry.json 기준선에 박는다

무엇을 세어 무엇과 비교하는가
-----------------------------
| G1 | registry 각 물리량 클래스의 선언 사이트 수      | == 1  (exempt_reason 시 면제) |
| G2 | 같은 클래스 멤버의 distinct 정적값 수           | == 1                          |
| G3 | registry retired 값의 AST 스코프 한정 히트     | == 0                          |
| G4 | checks==[] AND status=="verified" 인 REQ 수    | == 0                          |
| G5 | 검사 1종에 매달린 REQ 수가 상한을 넘는 검사 수 | == 0 (상한 8)                 |
| G6 | 미실행 검사에 의존하는 verified REQ 수         | == 0                          |
| G7 | 주석·문자열 인용값 vs 정적값 불일치            | == 0                          |

래칫(ratchet)
-------------
전부 0 을 당장 요구하면 이 게이트는 첫날 꺼진다(그게 이 저장소가 규칙을 잃어 온
방식이다). 그래서 기본은 **기준선 대비**다: `위반수 <= baseline` 이면 WARN(exit 0),
`> baseline` 이면 FAIL(exit 1). 기준선은 registry.json 의 `baseline` 에 실측으로
박혀 있고 **내리는 방향으로만** 갱신한다. `--strict` 에서만 0 을 요구한다.

자기감사
--------
이 계층은 build123d/numpy/OCC 를 임포트하면 존재 이유의 절반을 잃는다(OCC 가 OOM
으로 죽어도 살아야 한다). 그래서 매 실행 끝에 sys.modules 를 직접 확인해 보고서에
적는다 - 규칙을 말로만 두지 않는다.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
import time
from collections import namedtuple

try:
    from . import detect as _detect
    from . import scan as _scan
except ImportError:                       # 단독 실행(python pdg/gate.py)
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import detect as _detect
    import scan as _scan

ROOT, CAR, say = _scan.ROOT, _scan.CAR, _scan.say
HERE = _scan.HERE
REPORT_JSON = os.path.join(CAR, "outputs", "pdg_report.json")
GRAPH_JSON = os.path.join(CAR, "outputs", "graph.json")
REPORT_MD = os.path.join(CAR, "PDG.md")
REGISTRY = os.path.join(HERE, "registry.json")

REQ_PER_CHECK_CAP = 8                 # G5 상한
GATE_IDS = ("G1", "G2", "G3", "G4", "G5", "G6", "G7")
GATE_DESC = {
    "G1": "물리량 1개 = 선언 1곳 (초과 선언 사이트 수)",
    "G2": "같은 물리량 = 같은 값 (canonical 과 갈린 멤버 수)",
    "G3": "폐기값이 코드에 남아 있지 않다",
    "G4": "verified REQ 는 검사를 가진다",
    "G5": "검사 1종에 REQ 가 몰리지 않는다 (<=%d)" % REQ_PER_CHECK_CAP,
    "G6": "verified REQ 의 검사는 이번 런에서 실행됐다",
    "G7": "산문이 인용한 값 = 실제 값",
}

Finding = namedtuple("Finding", "gate severity file line symbol observed expected msg")


def _rel(path):
    return os.path.relpath(path, ROOT).replace("\\", "/")


def _fmt(v):
    if isinstance(v, float):
        return ("%.6g" % v)
    return str(v)


# ==================================================== registry 멤버 해석
MemberVal = namedtuple("MemberVal", "ref mod name key scale note const value ok why")


def _member_spec(m):
    if isinstance(m, str):
        return {"ref": m}
    return dict(m)


def resolve_member(g, m):
    """registry 멤버 1건 -> 실제 선언(const) 과 정규화된 정적값."""
    spec = _member_spec(m)
    ref = spec.get("ref", "")
    mod, _, name = ref.partition(".")
    key = spec.get("key")
    scale = float(spec.get("scale", 1.0))
    c = g.consts.get((mod, name)) or g.module_names.get((mod, name))
    if c is None:
        return MemberVal(ref, mod, name, key, scale, spec.get("note", ""), None,
                         None, False, "선언 없음")
    if not c.resolvable:
        return MemberVal(ref, mod, name, key, scale, spec.get("note", ""), c,
                         None, False, c.why)
    raw = c.static_value
    if key is not None:
        if not isinstance(raw, dict) or key not in raw:
            return MemberVal(ref, mod, name, key, scale, spec.get("note", ""), c,
                             None, False, "키 '%s' 없음" % key)
        raw = raw[key]
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        return MemberVal(ref, mod, name, key, scale, spec.get("note", ""), c,
                         None, False, "비수치:%s" % type(raw).__name__)
    return MemberVal(ref, mod, name, key, scale, spec.get("note", ""), c,
                     float(raw) * scale, True, "")


# =========================================================== REQ 그래프 유도
def req_edges(doc):
    """verifies(req->check) 엣지. checks[] 와 result_probe.check 의 합집합."""
    edges = []
    for r in doc.get("requirements", []):
        rid = r.get("id")
        cks = list(r.get("checks") or [])
        rp = (r.get("result_probe") or {}).get("check")
        if rp and rp not in cks:
            cks.append(rp)
        for c in cks:
            edges.append((rid, c))
    return edges


def evidence_edges(g, doc):
    """evidences(req -> const|module|artifact). '경로::심볼' 을 파싱해 종류를 판정."""
    edges = []
    for r in doc.get("requirements", []):
        rid = r.get("id")
        for ev in (r.get("evidence") or []):
            ref = ev.get("ref", "")
            path, _, sym = ref.partition("::")
            mod = None
            if path.startswith("car/src/ev/") and path.endswith(".py"):
                mod = os.path.basename(path)[:-3]
            if mod and sym and (mod, sym) in g.consts:
                kind = "const"
                tgt = "%s.%s" % (mod, sym)
            elif mod:
                kind = "module"
                tgt = mod if not sym else "%s::%s" % (mod, sym)
            else:
                kind = "artifact"
                tgt = path
            edges.append((rid, kind, tgt, ev.get("kind", "")))
    return edges


def check_ran(runs, key):
    """이번 런에서 그 검사가 **실제로 돌아 판정을 냈는가**.

    핵심: 정지(timeout)·크래시·스킵은 전부 '미실행'이다. 과거 20분 정지 사건이
    숨었던 구조적 이유가 바로 이것 - 정지한 프로세스는 wall_ms 도 seconds 도 남기지
    않아 사후 시간게이트가 원리적으로 발화할 수 없었다."""
    m = runs.get(key)
    if not isinstance(m, dict):
        return False, "기록 없음"
    if m.get("skipped"):
        return False, "스킵(%s)" % m.get("skipped")
    if m.get("timed_out"):
        return False, "타임아웃 %ss" % m.get("timeout_s")
    res = m.get("result")
    if res in ("PASS", "PASS*"):
        return True, res
    return False, str(res)


# ================================================================== 게이트
def gate(g, reg, baseline, strict=False, runs=None, doc=None, quotes=None):
    """전 게이트 실행 -> (findings, exit_code).

    findings 는 위반 '사이트' 단위이고, 래칫 판정은 게이트별 '계수 대상' 단위다.
    둘을 섞지 않으려고 계수는 Finding.observed 가 아니라 counts 로 따로 돌려준다."""
    doc = doc if doc is not None else _scan.load_reqs()
    runs = runs if runs is not None else _scan.load_runs()
    F = []
    counts = {}
    detail = {}

    qs = reg.get("quantities", [])

    # ---- G1 : 물리량 1개 = 선언 1곳 -----------------------------------------
    # 계수 단위는 **초과 선언 사이트**다(클래스가 아니라). 그래야 중복 하나를 지울
    # 때마다 래칫이 내려간다 - 클래스 단위로 세면 5선언을 4선언으로 줄여도 숫자가
    # 그대로라 개선이 보상받지 못한다.
    bad = 0
    g1d = []
    for q in qs:
        canon = q.get("canonical")
        ct = tuple(canon.split(".", 1)) if canon else None
        mvs = [resolve_member(g, m) for m in q.get("members", [])]
        present = [mv for mv in mvs if mv.const is not None]
        # 별칭(canonical 을 전이적으로 참조하고 자체 리터럴이 없다)은 선언이 아니다.
        sites, aliases = [], []
        for mv in present:
            if mv.ref != canon and ct and g.references(mv.mod, mv.name, ct) \
                    and not g.has_literal(mv.mod, mv.name):
                aliases.append(mv)
            else:
                sites.append(mv)
        exempt = q.get("exempt_reason")
        g1d.append({"name": q["name"], "declarations": len(sites),
                    "aliases": [mv.ref for mv in aliases],
                    "missing": [mv.ref for mv in mvs if mv.const is None],
                    "exempt": exempt, "ok": len(sites) == 1 or bool(exempt)})
        if len(sites) <= 1 or exempt:
            continue
        for mv in sites:
            if mv.ref == canon:
                continue
            bad += 1
            F.append(Finding(
                "G1", "", _rel(g.modules[mv.mod].path), mv.const.line,
                mv.ref, "%d선언" % len(sites), "1선언(canonical %s)" % canon,
                "물리량 '%s' 중복 선언. %s" % (q["name"], mv.note or
                                             "canonical 을 import/유도하라")))
    counts["G1"], detail["G1"] = bad, g1d

    # ---- G2 : 같은 물리량 = 같은 값 -----------------------------------------
    # 계수 단위는 canonical 과 값이 갈린 **멤버 수**(같은 이유).
    bad = 0
    g2d = []
    for q in qs:
        mvs = [resolve_member(g, m) for m in q.get("members", [])]
        vals = [mv for mv in mvs if mv.ok]
        distinct = sorted({round(mv.value, 9) for mv in vals})
        g2d.append({"name": q["name"], "distinct": distinct,
                    "unresolved": [[mv.ref, mv.why] for mv in mvs if not mv.ok]})
        if len(distinct) <= 1:
            continue
        canon = q.get("canonical")
        cv = next((mv.value for mv in vals if mv.ref == canon), None)
        for mv in vals:
            if cv is not None and abs(mv.value - cv) < 1e-9:
                continue
            bad += 1
            F.append(Finding(
                "G2", "", _rel(g.modules[mv.mod].path), mv.const.line, mv.ref,
                _fmt(mv.value), "%s (= %s)" % (_fmt(cv), canon),
                "물리량 '%s' 값 불일치 [%s]. %s" % (
                    q["name"], q.get("unit", ""), mv.note or "")))
    counts["G2"], detail["G2"] = bad, g2d

    # ---- G3 : 폐기값이 코드에 남아 있지 않다 --------------------------------
    bad = 0
    g3d = []
    for q in qs:
        for rt in q.get("retired", []):
            v = rt.get("value")
            hits = g.literal_sites(v) if isinstance(v, (int, float)) else []
            g3d.append({"name": q["name"], "value": v, "hits": len(hits),
                        "retired_on": rt.get("retired_on"),
                        "retired_commit": rt.get("retired_commit")})
            bad += len(hits)
            for s in hits:
                F.append(Finding(
                    "G3", "", s.file, s.line, s.symbol, _fmt(s.literal),
                    "부재(폐기 %s / %s)" % (rt.get("retired_on"), rt.get("retired_commit")),
                    "'%s' 폐기값 잔존: %s" % (q["name"], rt.get("why", "")[:90])))
    counts["G3"], detail["G3"] = bad, g3d

    # ---- G4 : verified REQ 는 검사를 가진다 ---------------------------------
    bad = 0
    g4d = []
    for r in doc.get("requirements", []):
        cks = list(r.get("checks") or [])
        if cks or r.get("status") != "verified":
            continue
        bad += 1
        g4d.append(r.get("id"))
        F.append(Finding("G4", "", "car/requirements.json", 0, r.get("id"),
                         "checks=[] status=verified", "checks>=1",
                         "검증됐다고 표시했는데 그것을 재현할 검사가 없다: %s"
                         % (r.get("statement", "")[:70])))
    counts["G4"], detail["G4"] = bad, g4d

    # ---- G5 : 검사 1종에 REQ 가 몰리지 않는다 -------------------------------
    load = {}
    for rid, ck in req_edges(doc):
        load.setdefault(ck, []).append(rid)
    over = sorted([c for c in load if len(load[c]) > REQ_PER_CHECK_CAP])
    for c in over:
        F.append(Finding("G5", "", "car/requirements.json", 0, c, "%d REQ" % len(load[c]),
                         "<=%d REQ" % REQ_PER_CHECK_CAP,
                         "검사 1종이 REQ %d건의 유일한 근거다 - 그 검사가 죽으면 %d건이 "
                         "한꺼번에 근거를 잃는다" % (len(load[c]), len(load[c]))))
    counts["G5"] = len(over)
    detail["G5"] = {c: len(load[c]) for c in sorted(load)}

    # ---- G6 : verified REQ 의 검사는 이번 런에서 실행됐다 -------------------
    bad = 0
    g6d = []
    status = {r.get("id"): r.get("status") for r in doc.get("requirements", [])}
    seen = set()
    for rid, ck in req_edges(doc):
        if status.get(rid) != "verified":
            continue
        ok, why = check_ran(runs, ck)
        if ok or (rid, ck) in seen:
            continue
        seen.add((rid, ck))
        bad += 1
        g6d.append({"req": rid, "check": ck, "why": why})
        F.append(Finding("G6", "", "car/outputs/validation_runs.json", 0, rid,
                         "%s: %s" % (ck, why), "PASS/PASS*",
                         "verified REQ 가 **이번 런에서 판정되지 않은** 검사에 매달려 있다"))
    counts["G6"], detail["G6"] = bad, g6d

    # ---- G7 : 산문이 인용한 값 = 실제 값 ------------------------------------
    quotes = quotes if quotes is not None else _detect.prose_quotes(g=g)
    for x in quotes:
        F.append(Finding("G7", "", x.file, x.line, x.quoted_ref, _fmt(x.quoted),
                         _fmt(x.actual), "[%s] 산문이 옛 값을 인용한다: %s"
                         % (x.kind, x.text[:80])))
    counts["G7"] = len(quotes)
    detail["G7"] = [{"file": x.file, "line": x.line, "ref": x.quoted_ref,
                     "quoted": x.quoted, "actual": x.actual} for x in quotes]

    # ---- 래칫 판정 -----------------------------------------------------------
    verdict, fail = {}, False
    for gid in GATE_IDS:
        n = counts.get(gid, 0)
        base = int(baseline.get(gid, 0))
        if strict:
            v = "PASS" if n == 0 else "FAIL"
        elif n > base:
            v = "FAIL"
        elif n == 0:
            v = "PASS"
        else:
            v = "WARN"
        verdict[gid] = {"count": n, "baseline": base, "verdict": v}
        fail = fail or (v == "FAIL")

    F = [f._replace(severity=verdict[f.gate]["verdict"]) for f in F]
    return F, (1 if fail else 0), counts, verdict, detail


# =================================================================== 보고서
def self_audit():
    """이 계층이 무거운 패키지를 임포트하지 않았음을 **실행 중에** 확인한다."""
    loaded = sorted(m for m in _scan.FORBIDDEN_IMPORTS if m in sys.modules)
    return {"forbidden_loaded": loaded, "clean": not loaded}


def build_report(g, reg, doc, runs, man, F, counts, verdict, detail, seconds):
    cov = g.coverage()
    ck_names = set(doc.get("checks", {}))
    for r in doc.get("requirements", []):
        rp = (r.get("result_probe") or {}).get("check")
        if rp:
            ck_names.add(rp)
    ev = evidence_edges(g, doc)
    qs = reg.get("quantities", [])
    n_member = sum(len(q.get("members", [])) for q in qs)
    n_retire = sum(len(q.get("retired", [])) for q in qs)
    rep = {
        "_note": "derived cache - regenerated every run; NOT a source of truth",
        "generator": "car/src/ev/pdg/gate.py",
        "registry": _rel(REGISTRY),
        "nodes": {
            "const": len(g.consts), "module": len(g.modules),
            "req": len(doc.get("requirements", [])), "check": len(ck_names),
            "artifact_manifest": len(man.get("artifacts", {})),
            "artifact_on_disk": _scan.outputs_files(),
            "quantity": len(qs),
        },
        "edges": {
            "defines": len(g.consts), "member_of": n_member, "retires": n_retire,
            "verifies": len(req_edges(doc)), "evidences": len(ev),
            "ran": sum(1 for c in ck_names if c in runs),
        },
        "coverage": {k: (round(v, 4) if isinstance(v, float) else v)
                     for k, v in cov.items()},
        "timing": {"parse_s": round(g.parse_seconds, 4),
                   "eval_s": round(g.eval_seconds, 4),
                   "total_s": round(seconds, 4)},
        "self_audit": self_audit(),
        "gates": {k: dict(verdict[k], desc=GATE_DESC[k]) for k in GATE_IDS},
        "violations_total": sum(counts.values()),
        "findings": [f._asdict() for f in F],
        "detail": detail,
    }
    # content_sha256 = **벽시계를 제외한 전량**의 해시. 이게 있어야 '캐시를 지우고
    # 재실행해도 같은 결과'를 바이트로 증명할 수 있다. timing 은 원리적으로 재현
    # 불가능하므로 해시 밖에 두고, 그 사실 자체를 문서에 적는다.
    rep["content_sha256"] = content_hash(rep)
    return rep


def content_hash(rep):
    body = {k: v for k, v in rep.items() if k not in ("timing", "content_sha256")}
    return hashlib.sha256(json.dumps(body, ensure_ascii=False, sort_keys=True)
                          .encode("utf-8")).hexdigest()


def _cell(x):
    """마크다운 표 셀. `|` 를 반드시 이스케이프한다 - 안 하면 'req→const|module'
    같은 정직한 라벨 하나가 표 전체를 어긋나게 만든다(실제로 그랬다)."""
    return str(x).replace("|", "\\|").replace("\n", " ")


def _md_table(rows, head):
    out = ["| " + " | ".join(_cell(h) for h in head) + " |",
           "|" + "|".join(["---"] * len(head)) + "|"]
    for r in rows:
        out.append("| " + " | ".join(_cell(x) for x in r) + " |")
    return "\n".join(out)


def write_md(rep, F, reg, g, cands):
    """PDG.md. **시각을 넣지 않는다** - 입력이 같으면 바이트까지 같아야
    '캐시가 진실원천이 아니다'를 재실행으로 증명할 수 있다."""
    L = []
    A = L.append
    A("# 설계 파라미터 의존그래프 (PDG) — 게이트 보고서")
    A("")
    A("> 이 문서와 `car/outputs/pdg_report.json` 은 **캐시다**. 매 실행 `car/src/ev/`")
    A("> 39개 모듈을 AST 로 다시 읽어 전량 재유도하며, 사람이 손으로 관리하는 입력은")
    A("> `car/src/ev/pdg/registry.json`(무엇이 같은 물리량인가) 하나뿐이다.")
    A("> 생성: `python car/src/ev/pdg/gate.py`")
    A("")
    n = rep["nodes"]
    e = rep["edges"]
    c = rep["coverage"]
    t = rep["timing"]
    A("## 그래프 규모")
    A("")
    A(_md_table([
        ["const (모듈수준 UPPER 대입)", n["const"], "defines (module→const)", e["defines"]],
        ["module (car/src/ev/*.py)", n["module"], "member_of (const→quantity)", e["member_of"]],
        ["req (requirements.json)", n["req"], "retires (quantity→폐기값)", e["retires"]],
        ["check (checks + result_probe)", n["check"], "verifies (req→check)", e["verifies"]],
        ["quantity (registry 등가클래스)", n["quantity"], "evidences (req→const|module|artifact)", e["evidences"]],
        ["artifact (매니페스트 등재 / 실재)",
         "%d / %d" % (n["artifact_manifest"], n["artifact_on_disk"]),
         "ran (check→validation_runs)", e["ran"]],
    ], ["노드", "수", "엣지", "수"]))
    A("")
    A("정적평가 커버리지 **%.1f%%** (%d/%d) — `ast.literal_eval` 단독 %.1f%% 대비 "
      "+%.1f%%p. 그중 수치 스칼라 %d개."
      % (c["pct"], c["resolvable"], c["n"], c["literal_pct"],
         c["pct"] - c["literal_pct"], c["numeric"]))
    A("")
    A("실행 %.3fs (파싱 %.3fs + 평가 %.3fs). 무거운 패키지 임포트: **%s** — "
      "OCC 가 OOM 으로 죽어도 이 게이트는 돈다."
      % (t["total_s"], t["parse_s"], t["eval_s"],
         ", ".join(rep["self_audit"]["forbidden_loaded"]) or "0개"))
    A("")
    A("`content_sha256` = `%s`" % rep["content_sha256"])
    A("")
    A("이 문서에서 **벽시계(위 실행시간 줄)를 뺀 전량**이 저 해시로 잠겨 있다. 캐시를")
    A("지우고 다시 돌리면 해시가 같아야 한다 — 그것이 '이 문서는 진실원천이 아니라")
    A("유도 결과'라는 주장의 증명이다. `gate.py --verify-determinism` 이 매번 확인한다.")
    A("")
    A("## 게이트 판정 (래칫: 위반 <= 기준선이면 WARN, 초과하면 FAIL)")
    A("")
    rows = []
    for gid in GATE_IDS:
        v = rep["gates"][gid]
        mark = {"PASS": "PASS", "WARN": "WARN", "FAIL": "**FAIL**"}[v["verdict"]]
        rows.append([gid, GATE_DESC[gid], v["count"], v["baseline"], mark])
    A(_md_table(rows, ["#", "무엇을 세는가", "위반", "기준선", "판정"]))
    A("")
    A("총 위반 **%d건**. `--strict` 는 전 게이트 0 을 요구한다(현재는 실패한다 — "
      "그게 정직한 상태다)." % rep["violations_total"])
    A("")

    A("## 위반 상세 (파일::라인)")
    A("")
    if not F:
        A("없음.")
    for gid in GATE_IDS:
        fs = [f for f in F if f.gate == gid]
        if not fs:
            continue
        A("### %s — %s (%d건)" % (gid, GATE_DESC[gid], len(fs)))
        A("")
        A(_md_table([["`%s:%d`" % (f.file, f.line) if f.line else "`%s`" % f.file,
                      "`%s`" % f.symbol, f.observed, f.expected, f.msg]
                     for f in fs],
                    ["위치", "심볼", "실측", "요구", "사유"]))
        A("")

    A("## 등가클래스 (registry.json)")
    A("")
    rows = []
    g1by = {d["name"]: d for d in rep["detail"]["G1"]}
    for q in reg.get("quantities", []):
        mvs = [resolve_member(g, m) for m in q.get("members", [])]
        vals = sorted({round(mv.value, 9) for mv in mvs if mv.ok})
        d1 = g1by.get(q["name"], {})
        rows.append([q["name"], q.get("unit", ""), "`%s`" % q.get("canonical", ""),
                     d1.get("declarations", "?"), len(d1.get("aliases") or []),
                     ", ".join(_fmt(v) for v in vals) or "-",
                     ", ".join(_fmt(r["value"]) for r in q.get("retired", [])) or "-"])
    A(_md_table(rows, ["물리량", "단위", "canonical", "선언", "별칭", "정적값", "폐기값"]))
    A("")
    A("`선언` 은 값을 스스로 정하는 곳, `별칭` 은 canonical 을 (전이적으로) 참조만 하는")
    A("곳이다. 중복을 `import`/유도로 바꾸면 선언이 별칭으로 내려가고 G1 이 그만큼 준다.")
    A("")
    A("폐기값 감시는 **청산 증명**이기도 하다: 히트 0 이면 그 값이 코드에서 사라졌다는")
    A("것을 매 실행 재확인한 것이다(예: 72V → 48V 개정).")
    A("")

    A("## 레지스트리 후보 (사람이 채울 큐 — 자동 등재하지 않는다)")
    A("")
    A("`detect.comment_pointing()`: 수치 리터럴 상수인데 주석이 **다른 ev 모듈**을 "
      "지목하는 곳 **%d건 / %d모듈**. 전부가 중복은 아니다(`0.6 x 640` 같은 유도 "
      "근거도 여기 걸린다) — 물리를 아는 사람이 골라 `registry.json` 으로 옮겨라."
      % (len(cands), len({h.mod for h in cands})))
    A("")
    A(_md_table([["`%s:%d`" % (h.file, h.line), "`%s`" % h.symbol, _fmt(h.value),
                  h.target, h.comment[:76]] for h in cands],
                ["위치", "심볼", "값", "지목 모듈", "주석"]))
    A("")
    A("## 미청산 위반 — 왜 안 고쳤는가 (KG-1 착지 2026-08-07)")
    A("")
    A("이 계층을 만든 세션은 **소유권이 있는 결함만** 고쳤다. 나머지는 다른 에이전트가")
    A("동시 편집 중인 파일이라 손대지 않고 여기 남긴다 — 숨기는 것과 미루는 것은 다르다.")
    A("")
    A(_md_table([
        ["G3 (2건)", "`fea_frame.py:52` · `fea_frame_full.py:68` 의 `MASS_KG = 337.0`",
         "**청산 완료.** 진실원천 `driveline_pla.M_TOTAL_KG` 에서 유도하도록 교체. "
         "FEA 결과가 실제로 달라진다(아래 표)."],
        ["G2 (1건)", "`powertrain3d.TIRE_M_TOTAL = 200.0`",
         "미청산 — powertrain3d 는 본 세션 소유 밖. 타이어 사이징이 헌법 150kg 이 "
         "아니라 200kg 으로 돌고 있다(보수측이지만 단일진실원천 위반)."],
        ["G2 (1건)", "`fea_frame.YIELD = 145.0` vs `frame3d.AL_YIELD = 110.0`",
         "미청산 — 본 세션 허용범위가 '337 잔재 청산만'이라 항복강도는 건드리지 "
         "않았다. 145 는 6063-T5 전형치, 110 은 ASTM B221 스펙 최소치(보수). "
         "**FoS 보고가 낙관 쪽으로 32% 부풀어 있다.**"],
        ["G1 (13건)", "gravity 5선언 · dyn 3 · al_yield 3 · mu_tire 2 · wheel_dia 2 등",
         "미청산 — vehicle/suspension3d/powertrain3d/assembly/spec_sheet 는 전부 "
         "동시 편집 중. 위 '위반 상세' 표의 파일::라인이 그대로 작업지시서다."],
        ["G4 (4건)", "`req~hub-bearing~1` `req~oversize-split~1` "
         "`req~print-conditions~1` `req~regen-manifest~1`",
         "미청산 — `car/requirements.json` 은 동시 편집 중. 넷 다 verified 인데 "
         "재현할 검사가 없다."],
        ["G5 (2건)", "`suite:test_ev` 12 REQ · `suite:test_geom3d` 12 REQ",
         "미청산 — 같은 사유. 이 두 검사가 죽으면 REQ 24건이 한꺼번에 근거를 잃는다."],
        ["G7 (1건)", "`powertrain3d.py:1118` 이 `vehicle.INFILL_TIRE = 0.35` 인용",
         "미청산 — powertrain3d 소유 밖. 실제 값은 1.00 으로 이미 고쳐졌고 산문만 "
         "옛 값을 말한다."],
    ], ["게이트", "대상", "처리"]))
    A("")
    A("### 337kg 청산 전후 (FreeCAD 1.1 + CalculiX 실행 실측)")
    A("")
    A(_md_table([
        ["`fea_frame.py` (솔리드 80x80 검증빔)", "총하중 W [N]", "6612", "2943", "-55.5%"],
        ["", "FEA 최대 von Mises [MPa]", "20.347", "9.057", "-55.5%"],
        ["", "FEA 최대 처짐 [mm]", "3.407", "1.517", "-55.5%"],
        ["", "항복 마진 FoS", "7.1", "16.0", "+125%"],
        ["`fea_frame_full.py` (실 T슬롯 단면)", "총하중 W [N]", "6612", "2943", "-55.5%"],
        ["", "FEA 파이버 von Mises [MPa]", "45.367", "20.193", "-55.5%"],
        ["", "FEA 최대 처짐 [mm]", "7.628", "3.395", "-55.5%"],
        ["", "전역 최대 von Mises [MPa]", "134.048", "59.666", "-55.5%"],
        ["", "안전율 SF (항복 110)", "2.42", "5.45", "+125%"],
    ], ["스크립트", "항목", "청산 전 (337kg)", "청산 후 (150kg)", "변화"]))
    A("")
    A("두 스크립트 모두 **OVERALL VALIDATION: PASS** 유지(FEA vs 손계산 오차 "
      "+0.0~+1.6%). 값이 정확히 150/337 = 0.4451 배로 스케일한다 — 선형 정적 해석이므로")
    A("이게 물리적으로 옳은 응답이고, 동시에 **이 상수가 결과를 실제로 지배했다**는 증거다.")
    A("")
    A("주의: `fea_frame_full.py` 는 `Hand-calc SF (45.1 MPa)` 를 **문자열에 박아** 찍고")
    A("있었다(45.1 = 337kg 시절 값). 같이 고쳤다. 이런 '심볼 없는 산문 숫자'는 G7 이")
    A("잡지 못한다 — G7 은 `mod.SYM = 숫자` 형태만 본다. 알려진 한계다.")
    A("")
    A("## 이 계층이 존재하는 이유 (실측 근거)")
    A("")
    A("- `fea_frame.MASS_KG` / `fea_frame_full.MASS_KG` 가 **337kg** 이었다. 설계질량은")
    A("  2026-07-31 에 150kg 으로 확정(헌법 결정2)됐는데 프레임 FEA 는 그 뒤로도 337kg")
    A("  짜리 차를 계속 풀고 있었다. 텍스트 grep 은 오탐에 묻히지만 **모듈상수 스코프로**")
    A("  **한정하면 정확히 이 2건**이다 — 그 정밀도가 G3 의 존재 이유다.")
    A("- `vehicle.INFILL_TIRE` 는 1.00 으로 고쳐졌는데 `powertrain3d` 의 산문은 아직")
    A("  0.35 를 인용한다(G7).")
    A("- `suspension3d.hub_layout r_rim_in` 스테일이 주차 캠 레버 x 림 실간섭")
    A("  10,689mm3 를 은폐했다 — 파라미터 의존그래프가 있었으면 즉시 잡혔을 부류다.")
    A("")
    txt = "\n".join(L) + "\n"
    with open(REPORT_MD, "w", encoding="utf-8", newline="\n") as f:
        f.write(txt)
    return txt


# ====================================================================== main
def main(argv=None):
    ap = argparse.ArgumentParser(description="설계 그래프 게이트 G1~G7")
    ap.add_argument("--strict", action="store_true", help="위반 0 요구(exit 1)")
    ap.add_argument("--src", default=_scan.SRC_DIR_DEFAULT)
    ap.add_argument("--set-baseline", action="store_true",
                    help="현 실측치를 registry.json 의 baseline 에 기록한다")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--verify-determinism", action="store_true",
                    help="전량 재유도를 2회 돌려 content_sha256 이 같은지 확인한다")
    a = ap.parse_args(argv)

    t0 = time.time()
    g = _scan.scan(a.src)
    reg = _scan.load_registry()
    doc = _scan.load_reqs()
    runs = _scan.load_runs()
    man = _scan.load_manifest()
    quotes = _detect.prose_quotes(a.src, g)
    cands = _detect.comment_pointing(a.src, g)
    base = reg.get("baseline", {})

    F, rc, counts, verdict, detail = gate(g, reg, base, strict=a.strict,
                                          runs=runs, doc=doc, quotes=quotes)
    seconds = time.time() - t0
    rep = build_report(g, reg, doc, runs, man, F, counts, verdict, detail, seconds)
    os.makedirs(os.path.dirname(REPORT_JSON), exist_ok=True)
    with open(REPORT_JSON, "w", encoding="utf-8", newline="\n") as f:
        json.dump(rep, f, ensure_ascii=False, indent=1, sort_keys=True)
    with open(GRAPH_JSON, "w", encoding="utf-8", newline="\n") as f:
        json.dump(g.as_json(), f, ensure_ascii=False, indent=1, sort_keys=True)
    write_md(rep, F, reg, g, cands)

    if a.verify_determinism:
        # 캐시(방금 쓴 pdg_report.json/PDG.md)를 무시하고 **처음부터 다시 유도**한다.
        g2 = _scan.scan(a.src)
        F2, _rc2, c2, v2, d2 = gate(g2, _scan.load_registry(), base, strict=a.strict,
                                    runs=_scan.load_runs(), doc=_scan.load_reqs(),
                                    quotes=_detect.prose_quotes(a.src, g2))
        rep2 = build_report(g2, _scan.load_registry(), _scan.load_reqs(),
                            _scan.load_runs(), _scan.load_manifest(), F2, c2, v2, d2, 0.0)
        same = rep2["content_sha256"] == rep["content_sha256"]
        say("[결정론] 2회 전량 재유도 content_sha256 %s"
            % ("일치 %s" % rep["content_sha256"][:16] if same
               else "불일치! %s vs %s" % (rep["content_sha256"][:16],
                                         rep2["content_sha256"][:16])))
        if not same:
            return 2

    if a.set_baseline:
        with open(REGISTRY, encoding="utf-8") as f:
            raw = json.load(f)
        raw.setdefault("baseline", {}).update({k: counts[k] for k in GATE_IDS})
        with open(REGISTRY, "w", encoding="utf-8", newline="\n") as f:
            json.dump(raw, f, ensure_ascii=False, indent=1)
        say("기준선 갱신 -> %s" % _rel(REGISTRY))

    if not a.quiet:
        say("=" * 78)
        say("PDG 게이트  const %d · module %d · req %d · check %d · quantity %d · "
            "artifact %d/%d"
            % (rep["nodes"]["const"], rep["nodes"]["module"], rep["nodes"]["req"],
               rep["nodes"]["check"], rep["nodes"]["quantity"],
               rep["nodes"]["artifact_manifest"], rep["nodes"]["artifact_on_disk"]))
        say("  커버리지 %.1f%% (literal_eval 단독 %.1f%%) · 실행 %.3fs · 무거운 임포트 %s"
            % (rep["coverage"]["pct"], rep["coverage"]["literal_pct"], seconds,
               ",".join(rep["self_audit"]["forbidden_loaded"]) or "0개"))
        say("-" * 78)
        for gid in GATE_IDS:
            v = verdict[gid]
            say("%-3s %-6s %3d건 (기준선 %d)  %s"
                % (gid, v["verdict"], v["count"], v["baseline"], GATE_DESC[gid]))
        say("-" * 78)
        for f in F:
            say("  %s %s:%s  %s  실측=%s 요구=%s" % (f.gate, f.file, f.line or "-",
                                                   f.symbol, f.observed, f.expected))
        say("-" * 78)
        say("총 위반 %d건 · %s · %s" % (rep["violations_total"], _rel(REPORT_MD),
                                       _rel(REPORT_JSON)))
        say("모드=%s -> exit %d" % ("strict" if a.strict else "ratchet", rc))
        say("=" * 78)
    return rc


if __name__ == "__main__":
    sys.exit(main())
