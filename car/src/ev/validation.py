"""요구사항 추적 매트릭스 생성기 — car/requirements.json -> car/VALIDATION.md.

    PYTHONIOENCODING=utf-8 .venv/Scripts/python.exe car/src/ev/validation.py
    ... validation.py --strict      # 증거 파손/검사 실패가 하나라도 있으면 exit 1
    ... validation.py --quick       # slow=true 검사(3D 스위트) 생략
    ... validation.py --reuse       # 이전 실행 결과 재사용(문서에 재사용 표기)
    ... validation.py --no-run      # 아무것도 실행하지 않음(스키마·증거 검사만)
    ... validation.py --check-only  # 문서를 쓰지 않고 검사 결과만 출력

왜 이렇게 바뀌었는가
--------------------
구버전은 VALIDATION.md 를 **손으로 쓴 문자열 목록**으로 만들었다. 표의 11줄이 파이썬
리터럴이었고, 설계가 바뀌어도 문자열은 그대로 남았다(실제로 유성 N=5·4륜디스크·
브레이크 로터 문장이 헌법 개정 뒤에도 살아 있었다). 문서가 원본이면 에이전트가
슬쩍 고칠 수 있고, 고쳐도 아무도 모른다.

그래서 **원본을 car/requirements.json 으로 옮겼다.** 이 파일은 렌더러다:

  requirements.json  ->  [스키마 자기검증] -> [증거 포인터 해석] -> [검사 실행]
                     ->  VALIDATION.md

- 상태(status)의 소스는 JSON 이다. 이 스크립트는 상태를 만들어내지 않는다. 다만
  증거 포인터가 해석되지 않으면 그 REQ 를 런타임에 **broken-evidence** 로 강등한다
  (JSON 에 그 상태를 사람이 적는 것은 금지 - meta.status 에 명시).
- 검사(checks)는 **실제로 실행한다.** pytest 스위트 2종과 모듈 리포트를 돌려
  종료코드·기대문자열·PASS 수를 문서에 싣는다. result_probe 정규식으로 실측 수치
  한 줄을 뽑아 '결과' 칸에 넣는다 - 즉 표의 숫자는 이 실행에서 나온 것이다.
- 마크다운을 손으로 고치면 다음 실행에서 덮어써진다 = 드리프트가 드러난다.

verify_method 에 대한 정직성(BEST_PRACTICES C-1)
------------------------------------------------
NASA SEH 5.3 에서 Test 는 **실물 end product** 로 데이터를 취득하는 것이다.
pytest 를 Test 로 표기하면 범주 오류이고 납품 리뷰어가 가장 먼저 잡는다. 따라서
본 매트릭스의 verify_method 는 analysis / inspection 뿐이고 test 는 0건이다.
그것이 '아무것도 실행하지 않는다'는 뜻은 아니다 - 실행은 checks[] 가 담당하며,
그 실행은 분류상 Analysis/Inspection 의 증거 생산이다.

cp949 콘솔 안전(출력은 항상 대체문자로 낮춰 찍는다). 문서 자체는 UTF-8.
"""
from __future__ import annotations

import argparse
import datetime as _dt
import json
import os
import re
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))))
CAR = os.path.join(ROOT, "car")
REQ_JSON = os.path.join(CAR, "requirements.json")
OUT_MD = os.path.join(CAR, "VALIDATION.md")
RUNS_JSON = os.path.join(CAR, "outputs", "validation_runs.json")

_VENV = os.path.join(ROOT, ".venv", "Scripts", "python.exe")
PY = _VENV if os.path.exists(_VENV) else sys.executable

# 검사 벽시계 상한 [s]. checks[k].timeout_s 로 개별 재정의할 수 있고, slow=true 인
# 검사는 SLOW 쪽을 쓴다. 근거: test_geom3d 전체 완주 실측 261~288s, report:vehicle /
# report:suspension3d 는 수 분대. 상한은 그 3~4배로 잡아 정상 실행은 절대 자르지
# 않으면서 '영영 안 끝나는' 상태만 끊는다(2026-08-03 의 20분+ 정지가 그 상태였다).
DEFAULT_TIMEOUT_S = 600.0
SLOW_TIMEOUT_S = 1800.0

VERIFY_METHODS = ("analysis", "inspection", "demo", "test")
AUTHOR_STATUS = ("verified", "open", "risk-accepted")     # 사람이 쓸 수 있는 값
RUNTIME_STATUS = ("broken-evidence",)                     # 이 스크립트만 부여
EVIDENCE_KINDS = ("code", "test", "report", "doc", "artifact")
REQUIRED_FIELDS = ("id", "category", "statement", "rationale", "source", "parent",
                   "verify_method", "success_criteria", "evidence", "checks",
                   "status", "notes")
ID_RE = re.compile(r"^req~[a-z0-9\-]+~\d+$")

STATUS_LABEL = {"verified": "검증됨", "open": "미결", "risk-accepted": "위험수용",
                "broken-evidence": "증거파손"}
METHOD_LABEL = {"analysis": "A(해석)", "inspection": "I(검사)",
                "demo": "D(시연)", "test": "T(실물시험)"}


# ------------------------------------------------------------------ 출력 유틸
def say(msg=""):
    """cp949 콘솔에서도 죽지 않는 출력."""
    enc = getattr(sys.stdout, "encoding", None) or "utf-8"
    try:
        sys.stdout.write(msg + "\n")
    except UnicodeEncodeError:
        sys.stdout.write(msg.encode(enc, "replace").decode(enc, "replace") + "\n")
    sys.stdout.flush()


def cell(s, width=None):
    """마크다운 표 칸으로 안전하게 만든다(파이프·개행 제거)."""
    s = " ".join(str(s).replace("|", "/").split())
    if width and len(s) > width:
        s = s[:width - 1] + "…"
    return s


# -------------------------------------------------------- 스키마 자기검증
def validate_schema(doc):
    """구조 오류 목록을 반환. 비어 있으면 통과.

    여기서 죽지 않고 목록을 돌려주는 이유: 오류가 있어도 문서는 생성해서
    '무엇이 깨졌는지'를 납품 문서 자체에 남기는 편이 조용한 실패보다 낫다."""
    errs = []
    if doc.get("schema_version") != "1.0":
        errs.append("schema_version 이 '1.0' 이 아니다: %r" % doc.get("schema_version"))
    checks = doc.get("checks")
    if not isinstance(checks, dict):
        errs.append("checks 가 객체가 아니다")
        checks = {}
    for k, c in checks.items():
        if not isinstance(c.get("argv"), list) or not c["argv"]:
            errs.append("checks[%s].argv 가 비어 있거나 리스트가 아니다" % k)
        if not c.get("desc"):
            errs.append("checks[%s].desc 누락" % k)

    reqs = doc.get("requirements")
    if not isinstance(reqs, list) or not reqs:
        errs.append("requirements 가 비어 있거나 리스트가 아니다")
        return errs, {}

    ids = {}
    for i, r in enumerate(reqs):
        tag = r.get("id") or "(#%d, id 없음)" % i
        for f in REQUIRED_FIELDS:
            if f not in r:
                errs.append("%s: 필수필드 '%s' 누락" % (tag, f))
        if r.get("id"):
            if not ID_RE.match(r["id"]):
                errs.append("%s: ID 형식 위반 (req~<name>~<rev>)" % tag)
            if r["id"] in ids:
                errs.append("%s: ID 중복 (앞선 #%d 와 충돌)" % (tag, ids[r["id"]]))
            ids[r["id"]] = i
        if r.get("verify_method") not in VERIFY_METHODS:
            errs.append("%s: verify_method 값 오류 %r" % (tag, r.get("verify_method")))
        st = r.get("status")
        if st in RUNTIME_STATUS:
            errs.append("%s: status '%s' 는 도구가 부여하는 값이다 - 사람이 쓸 수 없다"
                        % (tag, st))
        elif st not in AUTHOR_STATUS:
            errs.append("%s: status 값 오류 %r" % (tag, st))
        if st in ("open", "risk-accepted") and not (r.get("notes") or "").strip():
            errs.append("%s: status=%s 인데 notes 가 비었다(근거·경로 필수)" % (tag, st))
        ev = r.get("evidence")
        if not isinstance(ev, list) or not ev:
            errs.append("%s: evidence 가 비었다(증거 없는 요구사항 금지)" % tag)
        else:
            for e in ev:
                if e.get("kind") not in EVIDENCE_KINDS:
                    errs.append("%s: evidence.kind 값 오류 %r" % (tag, e.get("kind")))
                if not e.get("ref"):
                    errs.append("%s: evidence.ref 누락" % tag)
        for ck in (r.get("checks") or []):
            if ck not in checks:
                errs.append("%s: 정의되지 않은 check '%s'" % (tag, ck))
        rp = r.get("result_probe")
        if rp:
            if rp.get("check") not in checks:
                errs.append("%s: result_probe.check 미정의 '%s'" % (tag, rp.get("check")))
            try:
                re.compile(rp.get("regex", ""))
            except re.error as ex:
                errs.append("%s: result_probe.regex 컴파일 실패 (%s)" % (tag, ex))

    # 양방향 추적성: parent 는 존재하는 ID 이거나 null
    for r in reqs:
        p = r.get("parent")
        if p is not None and p not in ids:
            errs.append("%s: parent '%s' 가 존재하지 않는다" % (r.get("id"), p))
        if p is not None and p == r.get("id"):
            errs.append("%s: 자기 자신을 parent 로 가리킨다" % r.get("id"))
    return errs, ids


# ------------------------------------------------------- 증거 포인터 해석
_SYM_CACHE = {}


def _file_text(path):
    if path not in _SYM_CACHE:
        try:
            with open(path, encoding="utf-8", errors="replace") as f:
                _SYM_CACHE[path] = f.read()
        except OSError:
            _SYM_CACHE[path] = None
    return _SYM_CACHE[path]


def resolve_evidence(ref):
    """'car/src/ev/x.py::sym' 또는 'car/BOM.md' 를 실재 확인.

    반환 (ok, 사유). 심볼은 def/class 정의 또는 모듈 수준 대입만 인정한다 -
    문자열 안에 우연히 등장한 이름을 증거로 세지 않기 위해서다."""
    path, _, sym = ref.partition("::")
    ap = os.path.join(ROOT, path.replace("/", os.sep))
    if not os.path.exists(ap):
        return False, "파일 없음"
    if not sym:
        return True, ""
    txt = _file_text(ap)
    if txt is None:
        return False, "파일 읽기 실패"
    pat = re.compile(
        r"^(?:\s{0,8})(?:def|class)\s+%s\b" % re.escape(sym) + r"|"
        r"^%s\s*(?::[^=\n]+)?=" % re.escape(sym) + r"|"
        r"^\s{0,4}%s\s*(?::[^=\n]+)?=" % re.escape(sym),
        re.M)
    if pat.search(txt):
        return True, ""
    return False, "심볼 '%s' 정의 없음" % sym


# ------------------------------------------------------------- 검사 실행
def run_check(key, spec):
    """검사 1건 실행 -> 결과 dict. 예외를 밖으로 던지지 않는다."""
    argv = [PY] + list(spec["argv"])
    env = dict(os.environ)
    env["PYTHONIOENCODING"] = "utf-8"
    env["PYTHONUTF8"] = "1"
    env["MPLBACKEND"] = "Agg"
    env["PYTHONPATH"] = os.path.join(CAR, "src") + os.pathsep + env.get("PYTHONPATH", "")
    # --- 타임아웃: 정지한 프로세스는 '미실행'이지 '통과'가 아니다 ----------------
    # 과거 test_geom3d 20분 정지가 구조적으로 숨었던 이유가 여기였다. timeout 없이
    # 돌면 정지한 프로세스는 returncode 도 seconds 도 남기지 않아 **사후 시간게이트가
    # 원리적으로 발화할 수 없다**. 이제 초과분은 timed_out 로 기록되고, PDG 게이트
    # G6 가 '미실행 검사에 매달린 verified REQ' 로 잡는다.
    tmo = float(spec.get("timeout_s") or (SLOW_TIMEOUT_S if spec.get("slow")
                                          else DEFAULT_TIMEOUT_S))
    t0 = time.time()
    timed_out = False
    try:
        r = subprocess.run(argv, cwd=ROOT, env=env, capture_output=True, text=True,
                           encoding="utf-8", errors="replace", timeout=tmo)
        rc, out, err = r.returncode, r.stdout or "", r.stderr or ""
    except subprocess.TimeoutExpired as ex:
        timed_out = True
        rc = -9
        out = ex.stdout if isinstance(ex.stdout, str) else (ex.stdout or b"").decode(
            "utf-8", "replace")
        err = "TimeoutExpired: %.0fs 초과로 강제 종료. 이 검사는 '미실행'으로 강등된다." % tmo
    except Exception as ex:                       # noqa: BLE001 - 도구가 죽으면 안 된다
        rc, out, err = -1, "", "%s: %s" % (type(ex).__name__, ex)
    secs = round(time.time() - t0, 1)

    expect = spec.get("expect")
    n_pass = None
    if spec.get("count_regex"):
        n_pass = len(re.findall(spec["count_regex"], out, re.M))

    # PASS  = 종료코드 0 이고 (기대문자열이 있으면) 그것도 나왔다.
    # PASS* = 판정 근거(기대문자열)는 나왔으나 종료코드가 0 이 아니다. allow_exit 로
    #         **사유를 문서에 적어 둔 경우에만** 인정한다. 문서·요약에 별표로 남고
    #         known_issue 가 항상 같이 인쇄되므로 조용히 넘어가지 않는다.
    # FAIL  = 도구는 돌았는데 판정이 부정이다(기대문자열 미출현).
    # ERROR = 도구 자체가 비정상 종료했다(크래시 · 임포트 실패 등).
    allow = [0] + list(spec.get("allow_exit") or [])
    if timed_out:
        # 부분 출력에 기대문자열이 섞여 있어도 PASS 로 올리지 않는다 - 끝까지 돌지
        # 않은 검사는 판정이 없는 검사다.
        result = "TIMEOUT"
    elif expect and expect not in out:
        result = "FAIL"
    elif rc == 0:
        result = "PASS"
    elif rc in allow and expect:
        result = "PASS*"
    else:
        result = "ERROR"
    tail = [l.rstrip() for l in err.splitlines() if l.strip()][-3:]
    return {
        "key": key, "argv": list(spec["argv"]), "desc": spec.get("desc", ""),
        "exit": rc, "seconds": secs, "result": result, "n_pass": n_pass,
        "expect": expect, "stdout": out, "stderr_tail": tail,
        "known_issue": spec.get("known_issue"),
        "timed_out": timed_out, "timeout_s": tmo,
        "ran_at": _dt.datetime.now().astimezone().isoformat(timespec="seconds"),
    }


def load_runs():
    try:
        with open(RUNS_JSON, encoding="utf-8") as f:
            return json.load(f)
    except Exception:                              # noqa: BLE001
        return {}


def save_runs(runs):
    os.makedirs(os.path.dirname(RUNS_JSON), exist_ok=True)
    tmp = RUNS_JSON + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(runs, f, ensure_ascii=False, indent=1)
    os.replace(tmp, RUNS_JSON)


def execute_checks(doc, wanted, mode):
    """mode: 'run' | 'reuse' | 'skip'. 각 검사는 최대 1회만 실행(중복 제거)."""
    checks = doc.get("checks", {})
    cached = load_runs() if mode in ("reuse", "run") else {}
    results, order = {}, []
    for key in checks:
        if key not in wanted:
            continue
        order.append(key)
        spec = checks[key]
        if mode == "skip":
            results[key] = {"key": key, "argv": spec["argv"], "desc": spec.get("desc", ""),
                            "result": "SKIP", "exit": None, "seconds": 0.0,
                            "n_pass": None, "stdout": "", "stderr_tail": [],
                            "known_issue": spec.get("known_issue"), "ran_at": None,
                            "reused": False, "skipped": "--no-run"}
            continue
        if mode == "reuse" and key in cached:
            r = dict(cached[key])
            r["reused"] = True
            results[key] = r
            say("  [재사용] %-22s %s (%s)" % (key, r.get("result"), r.get("ran_at")))
            continue
        say("  [실행]   %-22s %s" % (key, " ".join(spec["argv"])))
        r = run_check(key, spec)
        r["reused"] = False
        results[key] = r
        say("           -> %s  exit=%s  %.1fs%s"
            % (r["result"], r["exit"], r["seconds"],
               ("  PASS %d줄" % r["n_pass"]) if r["n_pass"] is not None else ""))
        cached[key] = {k: v for k, v in r.items() if k != "stdout"}
        cached[key]["stdout"] = r["stdout"][-20000:]      # 캐시는 꼬리만
        save_runs(cached)
    return results, order


# ------------------------------------------------------------- 문서 생성
def probe(req, results):
    """result_probe 로 실측 한 줄을 뽑는다. 없으면 검사 상태 요약."""
    rp = req.get("result_probe")
    if rp:
        res = results.get(rp["check"])
        if res is None:
            return "(미실행: `%s` 생략)" % rp["check"]
        if res.get("result") in ("SKIP", "TIMEOUT"):
            # 타임아웃은 '느린 통과'가 아니라 판정 없음이다. 부분 출력에서 값을
            # 뽑아 증거칸에 실으면 정지한 실행이 결과를 남긴 것처럼 보인다.
            return "(미실행: %s)" % res["result"]
        if res.get("stdout"):
            m = re.search(rp["regex"], res["stdout"], re.M)
            if m:
                return cell(m.group(1) if m.groups() else m.group(0), 130)
        return "(추출 실패 - 정규식이 출력과 어긋났다)"
    cks = req.get("checks") or []
    if not cks:
        return "(문서·코드 검사)"
    got = [results.get(c, {}).get("result", "(미실행)") for c in cks]
    if all(g.startswith("PASS") for g in got):
        return "검사 %d종 전부 %s" % (len(got), "PASS" if "PASS*" not in got else "PASS(*주1)")
    if all(g == "SKIP" for g in got):
        return "(미실행)"
    return ", ".join("%s=%s" % (c, g) for c, g in zip(cks, got))


def build_md(doc, ids, schema_errs, ev_report, results, order, mode, quick):
    L = []

    def P(s=""):
        L.append(s)

    meta = doc.get("meta", {})
    cred = meta.get("credibility", {})
    reqs = doc["requirements"]
    stamp = _dt.datetime.now().astimezone().isoformat(timespec="seconds")

    counts = {}
    for r in reqs:
        counts[r["_status"]] = counts.get(r["_status"], 0) + 1
    n_broken = counts.get("broken-evidence", 0)

    P("# 요구사항 추적 매트릭스 (V&V) — %s" % meta.get("project", "car"))
    P()
    P("> **이 파일은 자동생성물이다. 손으로 고치지 마라** — `car/requirements.json` 이 "
      "기계 원본이고 이 문서는 그 렌더 결과다. 마크다운을 고치면 다음 재생성에서 "
      "덮어써지고, 그 차이가 곧 드리프트다.")
    P("> 생성 `car/src/ev/validation.py` · %s" % stamp)
    P()

    # ---- 신뢰도 선언 (7009B) ----
    P("## 0. 정직한 천장 — M&S 신뢰도 자체평가")
    P()
    P("**%s 기준: Verification %s / Validation %s.**"
      % (cred.get("standard", "NASA-STD-7009B"),
         cred.get("verification_level", "?"), cred.get("validation_level", "?")))
    P()
    P(cred.get("claim", ""))
    P()
    P("검증방법 분류는 NASA SEH 5.3 을 따른다 — **Analysis**(모델·해석), "
      "**Inspection**(산출물·기록의 검사), **Demonstration**, **Test**(실물 end product). "
      "본 매트릭스의 `T(실물시험)` 은 **0건**이다: 하드웨어 시제·도로시험이 없으므로 "
      "pytest 를 Test 로 표기하지 않는다(범주 오류 방지). 대신 아래 1절의 검사들을 "
      "**실제로 실행해** 그 결과를 표의 '결과' 칸에 싣는다.")
    P()

    # ---- 요약 ----
    P("## 1. 요약")
    P()
    P("| 상태 | 건수 | 뜻 |")
    P("|---|---:|---|")
    for st in ("verified", "open", "risk-accepted", "broken-evidence"):
        n = counts.get(st, 0)
        if st == "broken-evidence" and n == 0:
            P("| %s (`%s`) | %d | 증거 포인터가 전부 해석됨 |" % (STATUS_LABEL[st], st, n))
        else:
            P("| %s (`%s`) | %d | %s |"
              % (STATUS_LABEL[st], st, n,
                 cell((meta.get("status", {}) or {}).get(st, ""), 90)))
    P("| **합계** | **%d** | |" % len(reqs))
    P()
    bycat = {}
    for r in reqs:
        bycat.setdefault(r["category"], []).append(r["_status"])
    P("검증방법 분포: " + " · ".join(
        "%s %d건" % (METHOD_LABEL[m], sum(1 for r in reqs if r["verify_method"] == m))
        for m in VERIFY_METHODS) + ".")
    P()
    P("분류 분포: " + " · ".join(
        "%s %d" % (k, len(v)) for k, v in sorted(bycat.items())) + ".")
    P()
    P("증거 포인터 %d개 중 해석 실패 **%d개**." % (ev_report["total"], ev_report["bad"]))
    if schema_errs:
        P()
        P("> **[!] 스키마 자기검증 실패 %d건** — requirements.json 이 규약을 위반했다:"
          % len(schema_errs))
        for e in schema_errs[:20]:
            P("> - %s" % cell(e, 160))
    P()

    # ---- 검사 실행 결과 ----
    P("## 2. 검사 실행 결과 (이 문서를 만든 실행)")
    P()
    if mode == "skip":
        P("`--no-run` 으로 실행을 생략했다. 아래 표의 결과는 신뢰하지 마라.")
        P()
    if mode == "reuse":
        P("`--reuse` 로 이전 실행 결과를 재사용했다. **재사용분은 비고에 실행시각이 "
          "찍힌다** — 그 시각 이후의 코드 변경은 이 표에 반영돼 있지 않다.")
        P()
    if quick:
        P("`--quick` 으로 `slow=true` 검사를 생략했다.")
        P()
    P("| 검사 | 명령 | 결과 | exit | 초 | PASS 줄 | 비고 |")
    P("|---|---|---|---:|---:|---:|---|")
    for k in order:
        r = results[k]
        note = []
        if r.get("reused"):
            note.append("재사용 %s" % (r.get("ran_at") or "?"))
        if r.get("skipped"):
            note.append(r["skipped"])
        if r.get("known_issue"):
            note.append(cell(r["known_issue"], 150))
        if r.get("stderr_tail") and r["result"] != "PASS":
            note.append("stderr: " + cell(r["stderr_tail"][-1], 90))
        P("| `%s` | `%s` | **%s** | %s | %s | %s | %s |"
          % (k, cell(" ".join(r["argv"])), r["result"],
             "-" if r["exit"] is None else r["exit"],
             "%.1f" % (r.get("seconds") or 0.0),
             "-" if r.get("n_pass") is None else r["n_pass"],
             cell(" / ".join(note), 220) or "-"))
    P()
    if any(v["result"] == "PASS*" for v in results.values()):
        P("*주1) `PASS*` = 판정 근거(기대문자열)는 출력됐으나 **종료코드가 0 이 아니다.** "
          "사유가 `requirements.json` 의 `known_issue` 에 적혀 있는 경우에만 인정하며, "
          "비고 칸에 그 사유를 그대로 싣는다. 알려진 결함을 숨기지 않기 위한 표기이지 "
          "면제가 아니다 — 원인이 고쳐지면 저절로 `PASS` 로 돌아온다.")
        P()

    # ---- 매트릭스 ----
    P("## 3. 요구사항 추적 매트릭스")
    P()
    P("`ID` 는 OpenFastTrace 식 `req~<이름>~<리비전>` 이다. **문장을 고치면 리비전을 "
      "올린다** — 옛 리비전을 가리키던 증거가 그 순간 스테일로 드러나기 때문이다.")
    P()
    P("| ID | 요구사항 (shall) | 분류 | 방법 | 성공기준 | 결과(실측) | 상태 | 부모 |")
    P("|---|---|---|---|---|---|---|---|")
    for r in reqs:
        P("| `%s` | %s | %s | %s | %s | %s | **%s** | %s |"
          % (r["id"], cell(r["statement"], 190), r["category"],
             METHOD_LABEL[r["verify_method"]], cell(r["success_criteria"], 190),
             probe(r, results), STATUS_LABEL[r["_status"]],
             ("`%s`" % r["parent"]) if r["parent"] else "-"))
    P()

    # ---- 증거 ----
    P("## 4. 증거 (Evidence)")
    P()
    P("각 포인터는 생성 시점에 **실재 확인**된다 — 파일이 있어야 하고, `::심볼` 이 "
      "붙었으면 그 파일에 해당 정의(`def`/`class`/모듈 수준 대입)가 있어야 한다. "
      "해석되지 않으면 그 요구사항은 `broken-evidence` 로 강등된다.")
    P()
    P("| ID | 증거 포인터 | 검사(실행) |")
    P("|---|---|---|")
    for r in reqs:
        refs = []
        for e in r["evidence"]:
            mark = "" if e["_ok"] else " **[해석실패: %s]**" % e["_why"]
            refs.append("`%s`%s" % (e["ref"], mark))
        cks = ", ".join("`%s`" % c for c in (r["checks"] or [])) or "-"
        P("| `%s` | %s | %s |" % (r["id"], cell(" · ".join(refs), 400), cks))
    P()

    # ---- 정직한 미결 ----
    opens = [r for r in reqs if r["_status"] in ("open", "broken-evidence")]
    risks = [r for r in reqs if r["_status"] == "risk-accepted"]
    P("## 5. 정직한 미결 (open / broken-evidence)")
    P()
    if not opens:
        P("없음.")
    for r in opens:
        P("### `%s` — %s" % (r["id"], cell(r["statement"], 200)))
        P()
        P("- **성공기준**: %s" % cell(r["success_criteria"], 300))
        P("- **왜 필요한가**: %s" % cell(r["rationale"], 400))
        P("- **현재**: %s" % cell(r["notes"], 900))
        P()
    P("## 6. 위험 수용 (risk-accepted)")
    P()
    P("아래는 **요구를 그대로 지키지 못했음을 알고 근거를 남긴 채 진행하는** 항목이다. "
      "통과가 아니다.")
    P()
    if not risks:
        P("없음.")
    for r in risks:
        P("### `%s` — %s" % (r["id"], cell(r["statement"], 200)))
        P()
        P("- **성공기준**: %s" % cell(r["success_criteria"], 300))
        P("- **수용 근거·완화책**: %s" % cell(r["notes"], 900))
        P()

    # ---- 근거(Rationale) 부록 ----
    P("## 7. 부록 — 요구사항별 근거(Rationale)와 출처")
    P()
    P("| ID | 근거 | 출처 |")
    P("|---|---|---|")
    for r in reqs:
        P("| `%s` | %s | %s |"
          % (r["id"], cell(r["rationale"], 400), cell(r["source"], 120)))
    P()

    P("---")
    P()
    P("재생성: `PYTHONIOENCODING=utf-8 .venv/Scripts/python.exe car/src/ev/validation.py` "
      "(게이트로 쓸 때는 `--strict`). 원본은 `car/requirements.json` — "
      "%s" % cell(meta.get("edit_policy", ""), 400))
    P()
    P("치수는 `SPEC_SHEET.md`, 부품·원가는 `BOM.md`, 프린트 공정은 `PRINT_PLAN.md`, "
      "조립은 `ASSEMBLY.md`, 계수 출처·신뢰라벨은 `COEFFICIENTS.md`.")
    return "\n".join(L) + "\n"


# ------------------------------------------------------------------- main
def build(strict=False, mode="run", quick=False, out=OUT_MD, write=True):
    if not os.path.exists(REQ_JSON):
        say("[치명] 기계 원본이 없다: %s" % REQ_JSON)
        say("       VALIDATION.md 는 이 파일에서만 생성된다 - 손으로 쓰지 마라.")
        return 2
    try:
        with open(REQ_JSON, encoding="utf-8") as f:
            doc = json.load(f)
    except (json.JSONDecodeError, UnicodeDecodeError) as ex:
        say("[치명] requirements.json 파싱 실패: %s" % ex)
        return 2

    if not isinstance(doc.get("requirements"), list):
        doc["requirements"] = []          # 아래 전 단계가 빈 목록에서도 돌게 한다
    if not isinstance(doc.get("checks"), dict):
        doc["checks"] = {}
    schema_errs, ids = validate_schema(doc)
    if schema_errs:
        say("[스키마] 위반 %d건:" % len(schema_errs))
        for e in schema_errs:
            say("  ! " + e)
    else:
        say("[스키마] OK — REQ %d건, ID 중복 없음, parent 전부 해석됨"
            % len(doc.get("requirements", [])))

    # 증거 해석
    total = bad = 0
    for r in doc.get("requirements", []):
        broken = False
        for e in r.get("evidence", []) or []:
            total += 1
            ok, why = resolve_evidence(e.get("ref", ""))
            e["_ok"], e["_why"] = ok, why
            if not ok:
                bad += 1
                broken = True
                say("[증거] %s -> %s (%s)" % (r.get("id"), e.get("ref"), why))
        r["_status"] = "broken-evidence" if (broken or _req_schema_broken(r, ids)) \
            else r.get("status")
    say("[증거] 포인터 %d개 중 해석 실패 %d개" % (total, bad))

    # 검사 실행
    wanted = set()
    for r in doc["requirements"]:
        wanted.update(r.get("checks") or [])
        if r.get("result_probe"):
            wanted.add(r["result_probe"]["check"])
    if quick:
        wanted = {k for k in wanted if not doc.get("checks", {}).get(k, {}).get("slow")}
    say("[검사] 대상 %d종 (mode=%s%s)" % (len(wanted), mode, ", quick" if quick else ""))
    results, order = execute_checks(doc, wanted, mode)

    md = build_md(doc, ids, schema_errs, {"total": total, "bad": bad},
                  results, order, mode, quick)
    if write:
        with open(out, "w", encoding="utf-8") as f:
            f.write(md)

    counts = {}
    for r in doc["requirements"]:
        counts[r["_status"]] = counts.get(r["_status"], 0) + 1
    fails = [k for k, v in results.items() if v["result"] in ("FAIL", "ERROR", "TIMEOUT")]

    say("")
    say("=" * 72)
    say("REQ %d건  " % len(doc["requirements"]) + "  ".join(
        "%s=%d" % (STATUS_LABEL[s], counts.get(s, 0))
        for s in ("verified", "open", "risk-accepted", "broken-evidence")))
    say("검사 %d종  PASS=%d  PASS*(종료코드 예외)=%d  FAIL/ERROR=%d  SKIP=%d"
        % (len(results),
           sum(1 for v in results.values() if v["result"] == "PASS"),
           sum(1 for v in results.values() if v["result"] == "PASS*"),
           len(fails),
           sum(1 for v in results.values() if v["result"] == "SKIP")))
    for k, v in results.items():
        if v["result"] == "PASS*":
            say("  * %s: exit=%s 인데 인정 — %s"
                % (k, v["exit"], cell(v.get("known_issue") or "", 120)))
    if fails:
        for k in fails:
            say("  ! %s: %s (exit=%s) %s"
                % (k, results[k]["result"], results[k]["exit"],
                   (results[k].get("known_issue") or "")[:120]))
    for r in doc["requirements"]:
        if r["_status"] in ("open", "risk-accepted", "broken-evidence"):
            say("  [%s] %s — %s" % (STATUS_LABEL[r["_status"]], r["id"],
                                    cell(r["statement"], 88)))
    if write:
        say("-> %s (%d bytes)" % (out, len(md.encode("utf-8"))))
    say("=" * 72)

    problems = bool(schema_errs) or bad > 0 or bool(fails)
    if strict and problems:
        say("[--strict] 스키마 %d · 증거파손 %d · 검사실패 %d -> exit 1"
            % (len(schema_errs), bad, len(fails)))
        return 1
    if problems:
        say("[경고] 문제 있음(기본 모드라 exit 0). 게이트로 쓰려면 --strict.")
    return 0


def _req_schema_broken(r, ids):
    """이 REQ 하나가 필수필드/열거값 수준에서 깨졌는가(broken-evidence 강등용)."""
    if any(f not in r for f in REQUIRED_FIELDS):
        return True
    if r.get("verify_method") not in VERIFY_METHODS:
        return True
    if r.get("status") not in AUTHOR_STATUS:
        return True
    p = r.get("parent")
    return p is not None and p not in ids


def main(argv=None):
    ap = argparse.ArgumentParser(
        description="requirements.json -> VALIDATION.md (요구사항 추적 매트릭스)")
    ap.add_argument("--strict", action="store_true",
                    help="스키마 위반·증거 파손·검사 실패가 있으면 exit 1")
    ap.add_argument("--quick", action="store_true", help="slow=true 검사 생략")
    ap.add_argument("--reuse", action="store_true",
                    help="이전 실행 결과 재사용(문서에 '재사용' 표기)")
    ap.add_argument("--no-run", dest="no_run", action="store_true",
                    help="검사를 하나도 실행하지 않는다")
    ap.add_argument("--check-only", action="store_true", help="문서를 쓰지 않는다")
    ap.add_argument("--out", default=OUT_MD)
    a = ap.parse_args(argv)
    mode = "skip" if a.no_run else ("reuse" if a.reuse else "run")
    return build(strict=a.strict, mode=mode, quick=a.quick, out=a.out,
                 write=not a.check_only)


if __name__ == "__main__":
    sys.exit(main())
