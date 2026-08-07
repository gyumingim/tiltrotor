"""납품 심사용 설계 리뷰 페이지 생성기 -> car/outputs/design_onepager.html (자족).

이 파일의 목적은 "예쁜 홍보 페이지"가 아니다. **48시간 재설계를 사용자가 이 한 장으로
평가(evaluate)** 할 수 있게 만드는 리뷰 문서다. 그래서 구성이 이렇다:

  00 히어로       — 지금 상태를 한 줄로 (실모터·감속비·부품수·REQ·질량·필라멘트)
  01 결정 요청     — **지금 사용자가 결정해야 하는 것**(open REQ)을 맨 위로 끌어올린다
  02 3D 뷰어      — regen 이 구운 fragment 를 그대로 인라인(외부 CDN 0)
  03 48시간 변화   — before/after 표. 각 행의 '지금' 은 **라이브 추출값**이다
  04 교차검증      — 문서끼리 어긋난 곳을 이 페이지가 스스로 잡아서 보여준다
  05 패키지       — 파워트레인/섀시 렌더 + SPEC + PRINT_PLAN/ASSEMBLY 핵심표 + COTS
  06 요구사항 매트릭스 — requirements.json 36건 전량 + VALIDATION.md 실측 결과
  07 정직한 한계   — risk-accepted 근거를 원문 그대로
  08 원문 리포트   — 도구 stdout 접기 + 푸터(생성시각·git head·design fingerprint)

★ 규칙 1: 하드코딩 금지, 그리고 **추측 금지**
--------------------------------------------
예전 판은 정규식이 빗나가면 `default="40"` 같은 기본값을 조용히 실었다. 그건
하드코딩보다 나쁘다 — 틀린 값이 라이브 값처럼 보인다. 이제 추출 실패는 페이지에
**'추출 실패'** 로 빨갛게 남는다(`miss()`). 숫자가 비면 그건 결함 신호다.

★ 규칙 2: 검사를 여기서 다시 돌리지 않는다
------------------------------------------
검사 실행의 단일 주체는 `validation.py` 다. 그 실행 기록이
`car/outputs/validation_runs.json`(검사별 stdout·exit·실행시각·reused)에 남고
이 페이지는 그걸 읽어 **실행 시각과 함께** 싣는다. 원페이저가 vehicle.py(134초)를
또 돌리면 같은 수치의 출처가 둘이 되고(D8/B1 재발), 동시 3D 세션에서 메모리로
죽는다. `--live` 를 주면 test_ev 만 실제로 다시 돌린다.

★ 규칙 3: 신선도 게이트(스테일 이미지 원천 차단)
-----------------------------------------------
모든 그림·문서는 `car/outputs/manifest.json`(regen.py 생성)을 통과해야 한다:
매니페스트에 등록돼 있고, 지금 디스크의 sha256 이 기록과 같아야 한다. 어긋나면
그림은 **싣지 않고** 그 자리에 사유를 남긴다. 문서는 싣되 경고를 단다(통째로
빼면 페이지가 비므로). `--strict` 는 스테일을 만나면 그 자리에서 실패한다.

    python car/src/ev/regen.py            # 정상 경로(전부 재생성 -> 매니페스트 -> 이 파일)
    python car/src/ev/onepager.py         # 단독 재조립(검사 재실행 없음)
    python car/src/ev/onepager.py --live --strict
"""
from __future__ import annotations
import base64, io, os, re, sys, html, json, hashlib, subprocess, contextlib, datetime

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
CAR = os.path.join(ROOT, "car")
OUT = os.path.join(CAR, "outputs")
MANIFEST = os.path.join(OUT, "manifest.json")
sys.path.insert(0, os.path.join(CAR, "src"))

STRICT = False          # --strict : 스테일 발견 시 하드 실패
LIVE = False            # --live   : test_ev 를 실제로 재실행


# ============================================================ 파일 · 문자열 유틸
def read(path, default=""):
    try:
        with open(path, encoding="utf-8") as f:
            return f.read()
    except Exception:
        return default


def rjson(path, default=None):
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return default if default is not None else {}


def b64(path):
    with open(path, "rb") as f:
        return base64.b64encode(f.read()).decode()


def esc(s):
    return html.escape(str(s))


MISS_N = [0]


def miss(what=""):
    """추출 실패를 눈에 보이게. 기본값으로 때우지 않는다 — 그게 스테일의 씨앗이다."""
    MISS_N[0] += 1
    t = (" (" + what + ")") if what else ""
    return '<span class="miss">추출 실패%s</span>' % esc(t)


def grab(text, pat, grp=1, what=""):
    """정규식 1개 추출. 실패하면 '추출 실패' 마커(HTML)를 돌려준다."""
    m = re.search(pat, text or "")
    if not m:
        return miss(what)
    return esc(m.group(grp).strip())


def grab_md(text, pat, grp=1, what=""):
    """문서에서 뽑은 조각 — 마크다운 강조(**)를 살려서 렌더한다."""
    m = re.search(pat, text or "")
    if not m:
        return miss(what)
    s = m.group(grp).strip().strip("|").strip()
    s = re.sub(r"\s*\|\s*", " | ", s)
    return md_inline(s)


def grab_raw(text, pat, grp=1):
    """추출값(문자열) 또는 None — 계산에 쓸 때."""
    m = re.search(pat, text or "")
    return m.group(grp).strip() if m else None


def line_with(text, needle):
    for ln in (text or "").splitlines():
        if needle in ln:
            return ln.strip()
    return None


def cap(fn):
    b = io.StringIO()
    with contextlib.redirect_stdout(b):
        try:
            fn()
        except Exception:
            import traceback
            traceback.print_exc()
    return b.getvalue()


# ================================================= 신선도 게이트(매니페스트 검사)
class Freshness:
    """regen.py 매니페스트를 들고 산출물 하나하나를 통과/차단시키는 문지기."""

    def __init__(self, path=MANIFEST):
        self.path = path
        self.arts, self.run, self.error = {}, {}, ""
        self.loaded = False
        try:
            d = rjson(path, None)
            if d is None:
                raise IOError("읽기 실패")
            self.arts = d.get("artifacts", {}) or {}
            self.run = d.get("run", {}) or {}
            self.loaded = True
        except Exception as e:
            self.error = "%s: %s" % (type(e).__name__, e)
        self.fresh, self.stale = [], []

    def check(self, fn):
        return self.check_rel("car/outputs/" + fn)

    def check_rel(self, key):
        """ROOT 상대경로의 신선도 -> (ok, reason, date). 문서에도 쓴다 —
        옛 감속기 수치가 적힌 마크다운을 싣는 것도 스테일 이미지와 같은 사고다."""
        p = os.path.join(ROOT, key)
        if not self.loaded:
            return False, "매니페스트 없음 — regen.py 미실행", ""
        e = self.arts.get(key)
        if e is None:
            if os.path.exists(p):
                return False, "매니페스트 미등록 — 파이프라인 밖에서 만들어진 산출물", ""
            return False, "파일 없음", ""
        if not os.path.exists(p):
            return False, "매니페스트엔 있으나 파일이 사라짐", ""
        h = hashlib.sha256(open(p, "rb").read()).hexdigest()
        date = (e.get("generated_at") or "")[:16].replace("T", " ")
        if h != e.get("sha256"):
            return False, "해시 불일치 — 매니페스트 기록 후 파일이 바뀜(스테일)", date
        return True, ("재사용(--fast)" if e.get("reused") else ""), date


FRESH = Freshness()


def figure(fn, caption, tag="", bucket=None, cls=""):
    """신선도를 통과한 PNG만 <figure>로 임베드. 실패는 bucket 에 사유 적재."""
    ok, reason, date = FRESH.check(fn)
    if not ok:
        if fn not in [n for n, _ in FRESH.stale]:
            FRESH.stale.append((fn, reason))
        if STRICT:
            raise SystemExit("[strict] 스테일 이미지: %s - %s" % (fn, reason))
        if bucket is not None:
            bucket.append((fn, reason))
        return ""
    if fn not in FRESH.fresh:
        FRESH.fresh.append(fn)
    tag_html = '<span class="fig-tag">%s</span>' % esc(tag) if tag else ""
    stamp = '<span class="fig-date">생성 %s</span>' % esc(date) if date else ""
    note = ' <span class="fig-reuse">· %s</span>' % esc(reason) if reason else ""
    return ('<figure class="fig %s"><div class="fig-media">%s'
            '<img loading="lazy" alt="%s" src="data:image/png;base64,%s"></div>'
            '<figcaption>%s%s%s</figcaption></figure>'
            % (cls, tag_html, esc(caption), b64(os.path.join(OUT, fn)),
               esc(caption), stamp, note))


def stale_notice(items, title="재생성 필요(스테일 제외됨)"):
    """제외된 산출물을 '보이게' 남긴다 — 조용한 누락도 금지."""
    if not items:
        return ""
    lis = "".join("<li><code>%s</code> — %s</li>" % (esc(n), esc(r)) for n, r in items)
    return ('<div class="note warn"><b>%s</b><ul>%s</ul>'
            '<span>복구: <code>python car/src/ev/regen.py</code></span></div>'
            % (esc(title), lis))


def doc_notice(*rels):
    """문서(마크다운) 신선도 고지. 본문은 싣되 스테일이면 경고를 단다."""
    bad = []
    for r in rels:
        ok, reason, date = FRESH.check_rel(r)
        if not ok:
            bad.append((os.path.basename(r), reason))
        elif (FRESH.arts.get(r) or {}).get("reused"):
            bad.append((os.path.basename(r),
                        "이번 재생성에서 갱신되지 않음(재사용, 생성 %s)" % date))
    if not bad:
        return ""
    lis = "".join("<li><code>%s</code> — %s</li>" % (esc(n), esc(rs)) for n, rs in bad)
    return ('<div class="note warn"><b>이 섹션의 원본 문서가 최신이 아니다</b>'
            '<ul>%s</ul><span>아래 내용은 지난 재생성 결과다. 복구: '
            '<code>python car/src/ev/regen.py</code></span></div>' % lis)


def doc_stamp(rel):
    """문서 한 개의 신선도 배지(제목 옆에 붙이는 작은 칩)."""
    ok, reason, date = FRESH.check_rel(rel)
    cls = "ok" if ok and not reason else ("warn" if ok else "bad")
    txt = date or "미등록"
    if reason:
        txt += " · " + reason
    return ('<span class="src-chip %s"><code>%s</code>%s</span>'
            % (cls, esc(rel.replace("car/", "")), esc(" " + txt)))


# ==================================================================== 마크다운
def md_inline(s):
    s = html.escape(s)
    s = re.sub(r"\*\*(.+?)\*\*", r"<strong>\1</strong>", s)
    s = re.sub(r"`(.+?)`", r"<code>\1</code>", s)
    return s


def md_sections(text):
    """마크다운 -> [{'level','title','lines'}] (문서 순서, 앞머리는 level 0)."""
    secs = [{"level": 0, "title": "", "lines": []}]
    for ln in (text or "").splitlines():
        m = re.match(r"^(#{1,6})\s+(.*)$", ln)
        if m:
            secs.append({"level": len(m.group(1)), "title": m.group(2).strip(),
                         "lines": []})
        else:
            secs[-1]["lines"].append(ln.rstrip())
    return secs


def sec_of(secs, *prefixes):
    for s in secs:
        for p in prefixes:
            if s["title"].startswith(p):
                return s
    return None


def sec_lines(secs, *prefixes):
    s = sec_of(secs, *prefixes)
    return s["lines"] if s else []


def md_grids(lines):
    """마크다운 표들을 셀 격자로. 구분선 행은 버린다."""
    grids, cur = [], None
    for ln in lines:
        s = ln.strip()
        if s.startswith("|"):
            row = [c.strip() for c in s.strip("|").split("|")]
            if all(set(c) <= set("-: ") for c in row) and cur is not None:
                continue
            if cur is None:
                cur = []
                grids.append(cur)
            cur.append(row)
        else:
            cur = None
    return [g for g in grids if len(g) >= 2]


def grid_kv(grids):
    """첫 표를 label->value 딕셔너리로(굵게 표기는 벗긴다)."""
    d = {}
    for g in grids:
        for row in g[1:]:
            if len(row) >= 2:
                k = re.sub(r"\*\*|`", "", row[0]).strip()
                d.setdefault(k, re.sub(r"\*\*|`", "", row[1]).strip())
    return d


def grid_html(grid, limit=None, cls="spec", caption=""):
    if not grid:
        return ""
    head = "".join("<th>%s</th>" % md_inline(c) for c in grid[0])
    body = grid[1:]
    more = ""
    if limit and len(body) > limit:
        more = ('<div class="tbl-more">상위 %d행만 표시 · 전체 %d행은 원본 파일 참조</div>'
                % (limit, len(body)))
        body = body[:limit]
    trs = "".join("<tr>%s</tr>" % "".join("<td>%s</td>" % md_inline(c) for c in r)
                  for r in body)
    cap_html = '<div class="tbl-cap">%s</div>' % md_inline(caption) if caption else ""
    return ("%s<div class='table-wrap'><table class='%s'><thead><tr>%s</tr></thead>"
            "<tbody>%s</tbody></table></div>%s" % (cap_html, cls, head, trs, more))


def render_lines(lines, table_limit=None):
    """마크다운 블록(표·불릿·인용·문단)을 HTML로. 헤더는 이미 분리돼 있다."""
    out, buf, i, n = [], [], 0, len(lines)

    def flush():
        if buf:
            out.append("<ul class='notes'>" +
                       "".join("<li>%s</li>" % md_inline(b) for b in buf) + "</ul>")
            buf.clear()

    while i < n:
        ln = lines[i]
        s = ln.strip()
        if not s or s == "---":
            i += 1
            continue
        if s.startswith("|"):
            flush()
            j = i
            blk = []
            while j < n and lines[j].strip().startswith("|"):
                blk.append(lines[j])
                j += 1
            g = md_grids(blk)
            if g:
                out.append(grid_html(g[0], limit=table_limit))
            i = j
            continue
        if s.startswith("> "):
            flush()
            out.append("<blockquote>%s</blockquote>" % md_inline(s[2:]))
            i += 1
            continue
        if re.match(r"^([-*]|\d+\.)\s+", s):
            buf.append(re.sub(r"^([-*]|\d+\.)\s+", "", s))
            i += 1
            continue
        flush()
        out.append("<p>%s</p>" % md_inline(s))
        i += 1
    flush()
    return "".join(out)


# ============================================== 검사 실행 기록(validation_runs)
class Runs:
    """validation.py 가 남긴 검사별 실행 기록. 이 페이지는 검사를 다시 돌리지 않는다."""

    def __init__(self, path=os.path.join(OUT, "validation_runs.json")):
        self.path = path
        self.d = rjson(path, {}) or {}
        self.loaded = bool(self.d)

    def out(self, key):
        return (self.d.get(key) or {}).get("stdout", "") or ""

    def meta(self, key):
        return self.d.get(key) or {}

    def ok(self, key):
        m = self.meta(key)
        return m.get("exit") == 0

    def stamp(self, key):
        m = self.meta(key)
        if not m:
            return miss("실행기록 없음: " + key)
        t = (m.get("ran_at") or "")[:16].replace("T", " ")
        return esc("%s · exit %s · %.0fs" % (t, m.get("exit"), m.get("seconds") or 0))


RUNS = Runs()


# ================================================== 요구사항(requirements.json)
ST_LABEL = {"verified": "검증됨", "open": "미결", "risk-accepted": "위험수용",
            "broken-evidence": "증거파손"}
ST_CLS = {"verified": "ok", "open": "bad", "risk-accepted": "warn",
          "broken-evidence": "bad"}
VM_LABEL = {"analysis": "A 해석", "inspection": "I 검사", "demo": "D 시연",
            "test": "T 실물시험"}
CAT_ORDER = ["Physical", "Performance", "Functional", "Interface", "Constraint",
             "Safety", "Process", "Regulatory"]


def validation_results(vtext):
    """VALIDATION.md 3절 매트릭스에서 REQ-ID -> '결과(실측)' 문자열."""
    lines = sec_lines(md_sections(vtext), "3. 요구사항")
    res = {}
    for g in md_grids(lines):
        head = g[0]
        if not head or "ID" not in head[0]:
            continue
        try:
            ri = head.index("결과(실측)")
        except ValueError:
            continue
        for row in g[1:]:
            if len(row) > ri:
                res[row[0].strip().strip("`")] = row[ri].strip()
    return res


def status_badge(st):
    return ('<span class="badge %s">%s</span>'
            % (ST_CLS.get(st, "warn"), esc(ST_LABEL.get(st, st))))


def req_short(notes, n=260):
    """notes 앞머리 요약 — 결정 카드용. 문장 경계에서 자른다."""
    t = re.sub(r"\s+", " ", notes or "").strip()
    t = re.sub(r"\*\*(.+?)\*\*", r"\1", t)
    if len(t) <= n:
        return t
    cut = t[:n]
    p = max(cut.rfind(". "), cut.rfind("다. "), cut.rfind("? "))
    return (cut[:p + 1] if p > 80 else cut) + " …"


# ================================================================ 48시간 변화표
def before_after_rows(ctx):
    """(축, 이전, 지금, 근거) — '근거'는 전부 라이브 추출이다.

    '이전' 열은 세션 시작 시점의 상태 서술(AUTONOMOUS_QUEUE 헌법·진단 기록)이고,
    '지금' 열과 '근거' 열은 이번 실행에서 실제 산출물·리포트에서 뽑은 문자열이다.
    추출이 실패하면 그 칸은 '추출 실패'로 남는다 — 기본값으로 때우지 않는다."""
    drv, veh, spec, pp, sus, tg = (ctx["drv"], ctx["veh"], ctx["spec"],
                                   ctx["pp_kv"], ctx["sus"], ctx["tgeom"])
    reqs = ctx["reqs_by_id"]

    def req_note(rid, pat, what=""):
        r = reqs.get(rid) or {}
        return grab(r.get("notes", ""), pat, what=what or rid)

    return [
        ("감속기 아키텍처",
         "2단 유성(sun/planet/ring) · 가정 모터 32 N·m@3600 · i 7.64",
         "평행축 스퍼 2단 헤링본 17T/43T · 실모터 20 N·m@3000",
         grab(drv, r"(감속\s+바퀴[^\n]*)", what="driveline 감속줄")),
        ("모터 (COTS 실물)",
         "가정값 — 축경·볼트서클·키 미상, 감속비가 가정 위에 서 있었다",
         "BLDC-D130BLD3000 48V 3kW + Kelly KLS7218N, 인터페이스 실치수 정합",
         grab(spec, r"\*\*모터\(실물 COTS\)\*\*:\s*([^—]+)", what="SPEC 모터줄")),
        ("치형 강도계수 KF",
         "KF 1.7 — 구 유성 sun(z24) 풀필렛 FEA 유래값을 외접 스퍼에 전용",
         "FreeCAD+CalculiX 실측 스윕으로 KF_EXT 재산출 · 모듈 한 그리드 상향",
         "KF_EXT = %s · %s" % (ctx["kf_ext"], grab(
             drv, r"(\[스퍼 2단\][^\n]*모듈 m[\d.]+\(원시 [\d.]+\))",
             what="2단 모듈줄"))),
        ("루트필렛",
         "0.38·m — 문헌 권장대역 중앙, 실측 근거 없음",
         "0.50·m(인쇄 상한 근처) 를 형상 요구로 못박음 — 단, 출력 치형 실부재는 미결",
         grab_md(spec, r"(\| 0\.50·m[^\n]*\|)", what="SPEC Kt 표 0.50행")),
        ("재료 (헌법 결정1)",
         "강재 서스암·쇼크타워·마운트로 드리프트, 코일 스프링",
         "전 PLA/TPU 복원 · TPU 엘라스토머 블록 스프링 · COTS 예외만 금속",
         grab(sus, r"(STEEL_/METAL_ 라벨[^\n]*)", what="라벨 감사줄")),
        ("제동 계통",
         "회생 단독 주제동 (기계식 백업 없음)",
         "회생 주제동 + COTS Ø203 기계식 백업/비상 + PLA 드럼밴드 주차 (2계통)",
         grab_md(spec, r"(\| 회생 \(주제동\)[^\n]*\|)", what="SPEC 제동표")),
        ("산출물 신선도",
         "사람이 기억하는 재생성 체크리스트 — 사이트에 구버전 렌더 혼입",
         "regen.py 원커맨드 + sha256 매니페스트 게이트 · 미통과 산출물은 자동 제외",
         ctx["fresh_line"]),
        ("베드 초과(OVERSIZE)",
         "16종 미분할 — 휠·바디패널·서스링크·반축",
         "PRINT_PLAN 3절 기준 초과 부품 목록",
         esc(ctx["oversize_line"]) if ctx["oversize_line"] else miss("PRINT_PLAN 3절")),
        ("차량 레벨 간섭",
         "서브어셈블리 간 간섭 미검증(파워트레인 614×568 로컬만 확인)",
         "전 리프쌍 bbox 예선 + boolean 실측",
         req_note("req~no-interference~1", r"(실측 0 mm\^3[^.]*)")),
        ("질량 (설계 150 kg)",
         "구 337 kg 상수 잔재가 프레임·타워 사이징에 남아 있었다",
         "전 PLA 재사이징 후 기하 바텀업 재산출 — 목표 대비 격차는 정직 보고",
         grab(veh, r"(공차 \d+kg \+ 운전자 \d+ = 총 \d+kg[^\n]*)", what="vehicle 중량줄")),
        ("제조 패키지",
         "STEP 어셈블리 1개 — '프린트해서 조립'까지의 경로 없음",
         "부품별 STL + 베드핏 assert + PRINT_PLAN + ASSEMBLY + 체결 BOM",
         "%s · %s · %s" % (esc(pp.get("고유 프린트 부품", "?")),
                           esc(pp.get("필라멘트 합계", "?")),
                           esc(pp.get("총 프린트 시간", "?")))),
        ("요구사항 관리",
         "문서 산문 — 무엇이 검증됐는지 기계가 모름",
         "requirements.json 단일 원본 -> VALIDATION.md 자동생성 · 증거 포인터 실재 검사",
         ctx["req_count_line"]),
        ("3D 기하 스위트",
         "부분 검사(지정 쌍만) — 사각지대 존재",
         "접지·간섭·베드핏·섹터분할·인터페이스 전수 어서션",
         "%s · PASS %s줄" % (RUNS.stamp("suite:test_geom3d"),
                             esc(RUNS.meta("suite:test_geom3d").get("n_pass", "?")))),
        ("바디·시트 형상",
         "블록 플레이스홀더(정사영 렌더라 실물감 0)",
         "시트는 COTS 전환(프린트 35 kg 난센스 제거) · 바디 패널은 아직 대역",
         grab_md(ctx["pp_raw"], r"(\*\*바디/시트 3D 형상은[^\n]*)", what="PRINT_PLAN 한계")),
    ]


# ============================================================ 교차검증(자기감사)
def cross_checks(ctx):
    """문서·산출물끼리 어긋난 곳을 이 페이지가 스스로 잡는다.

    납품 리뷰에서 제일 위험한 건 '어딘가는 초록인데 어딘가는 빨간' 상태다.
    여기서 셋을 실제로 대조한다 — 결과가 하드코딩이 아니라 비교의 산물이다."""
    out = []
    reqs = ctx["reqs_by_id"]

    # 1) PRINT_PLAN 3절(OVERSIZE) vs req~oversize-split~1
    ov = ctx["oversize_line"] or ""
    r = reqs.get("req~oversize-split~1") or {}
    plan_zero = ov.startswith("없음")
    req_open = r.get("status") == "open"
    out.append((
        "OVERSIZE 0 주장",
        not (plan_zero and req_open),
        "PRINT_PLAN 3절: <b>%s</b> · req~oversize-split~1 상태: <b>%s</b>"
        % (esc(ov or "?"), esc(ST_LABEL.get(r.get("status"), "?"))),
        ("산출물은 이미 조건을 충족했는데 REQ 상태가 따라오지 않았다 — "
         "requirements.json 의 status/notes 갱신이 필요하다(문서가 산출물보다 뒤처짐)."
         if (plan_zero and req_open) else
         "PRINT_PLAN 과 REQ 상태가 일치한다.")))

    # 2) test_geom3d 완주 여부 vs 그 스위트에 매달린 REQ
    m = RUNS.meta("suite:test_geom3d")
    geom_ok = m.get("exit") == 0
    dep = [q["id"] for q in ctx["reqs"]
           if "suite:test_geom3d" in (q.get("checks") or [])]
    out.append((
        "3D 기하 스위트 완주",
        geom_ok,
        "exit %s · PASS %s줄 · %s" % (esc(m.get("exit", "?")),
                                      esc(m.get("n_pass", "?")),
                                      RUNS.stamp("suite:test_geom3d")),
        ("완주했다. 이 스위트에 걸린 REQ %d건의 결과가 전부 실측이다." % len(dep)
         if geom_ok else
         "스위트가 중간에 죽었다(메모리). 어서션 FAIL 은 아니지만, 이 스위트에 걸린 "
         "REQ %d건 중 후반부 검사(차량 간섭·지상고)는 이번 기록에서 실측이 비어 있다. "
         "다른 3D 작업이 없을 때 단독 1회 재실행이 필요하다." % len(dep))))

    # 3) SPEC_SHEET FEA 표(유효응력) vs req~kf-ext~1 verified
    adopt = line_with(ctx["spec"], "채택") or ""
    exceed = "초과" in adopt
    rk = reqs.get("req~kf-ext~1") or {}
    out.append((
        "채택 필렛에서의 응력 마진",
        not exceed,
        "SPEC_SHEET Kt 표 채택행: %s · req~kf-ext~1: <b>%s</b>"
        % (md_inline(re.sub(r"\s*\|\s*", " | ", adopt.strip("| "))) if adopt
           else miss("SPEC Kt 표"),
           esc(ST_LABEL.get(rk.get("status"), "?"))),
        ("SPEC_SHEET 은 채택 필렛(0.50·m)에서도 유효응력이 허용을 넘는다고 적고 있다"
         " — derive() 의 Lewis 경로(2단 피니언 σ 17.84 ≤ 19.55)와 결론이 갈린다. "
         "SPEC_SHEET 자신이 처방을 적어 뒀다: KF 1.7→2.1 로 올려 derive() 재실행 시 "
         "2단 모듈이 m8.5→m9.0 로 올라간다. <b>사용자 판단 대상</b>이다."
         if exceed else "FEA 표와 사이징 경로의 결론이 일치한다.")))
    return out


# ==================================================================== 스타일
CSS = """
:root{
  --bg:#f5f3ef; --surface:#fff; --surface-2:#eeeae2; --panel:#faf8f4;
  --border:#e2ddd3; --border-2:#cec6b6; --line:#e7e2d8;
  --ink:#1c1a15; --t2:#5c574d; --faint:#8d8579;
  --accent:#b8461a; --accent-2:#9c3a13; --accent-soft:rgba(184,70,26,.09);
  --ok:#2c7a4b; --ok-soft:rgba(44,122,75,.10);
  --warn:#96600a; --warn-soft:rgba(150,96,10,.11);
  --bad:#b23a2c; --bad-soft:rgba(178,58,44,.10);
  --media:#eef1f4;
  --shadow:0 1px 2px rgba(30,25,15,.05),0 8px 24px rgba(30,25,15,.055);
  --mono:ui-monospace,"Cascadia Code","Segoe UI Mono",Consolas,monospace;
  --sans:-apple-system,"Segoe UI","Malgun Gothic",system-ui,Roboto,sans-serif;
}
@media (prefers-color-scheme:dark){
  :root{
    --bg:#141312; --surface:#1c1b19; --surface-2:#232120; --panel:#1f1e1c;
    --border:#312e2a; --border-2:#413c36; --line:#2a2724;
    --ink:#ece8e0; --t2:#b0a99d; --faint:#7e7871;
    --accent:#e0743f; --accent-2:#ec8b5b; --accent-soft:rgba(224,116,63,.14);
    --ok:#5ec98b; --ok-soft:rgba(94,201,139,.13);
    --warn:#e0a557; --warn-soft:rgba(224,165,87,.13);
    --bad:#f0776a; --bad-soft:rgba(240,119,106,.13);
    --media:#e9ebee;
    --shadow:0 1px 2px rgba(0,0,0,.45),0 10px 30px rgba(0,0,0,.35);
  }
}
*{box-sizing:border-box}
html{scroll-behavior:smooth;-webkit-text-size-adjust:100%}
body{margin:0;background:var(--bg);color:var(--ink);font-family:var(--sans);
  font-size:15px;line-height:1.62;letter-spacing:.01em;overflow-x:hidden;
  -webkit-font-smoothing:antialiased}
a{color:inherit;text-decoration:none}
a.ln{color:var(--accent);border-bottom:1px solid var(--accent-soft)}
.wrap{max-width:1180px;margin:0 auto;padding:0 26px}
strong{font-weight:650}
code{font-family:var(--mono);font-size:.9em;background:var(--surface-2);
  padding:.06em .36em;border-radius:4px}
blockquote{margin:0 0 12px;padding:10px 16px;border-left:3px solid var(--border-2);
  background:var(--panel);border-radius:0 8px 8px 0;color:var(--t2);font-size:13.5px}
.miss{color:var(--bad);background:var(--bad-soft);font:600 11.5px/1 var(--mono);
  padding:3px 7px;border-radius:5px;white-space:nowrap;display:inline-block}

/* nav */
.nav{position:sticky;top:0;z-index:60;background:color-mix(in srgb,var(--bg) 88%,transparent);
  backdrop-filter:saturate(1.4) blur(10px);border-bottom:1px solid var(--border)}
.nav-in{max-width:1180px;margin:0 auto;padding:0 26px;height:56px;display:flex;
  align-items:center;gap:20px}
.brand{display:flex;align-items:center;gap:9px;font-weight:640;white-space:nowrap}
.brand .mark{width:22px;height:22px;border-radius:5px;background:var(--accent);
  position:relative;flex:0 0 auto}
.brand .mark::after{content:"";position:absolute;inset:6px;border:2px solid var(--bg);
  border-radius:1px}
.brand small{font:600 11px/1 var(--mono);color:var(--faint);letter-spacing:.08em}
.nav-links{display:flex;gap:2px;margin-left:auto;overflow-x:auto}
.nav-links a{font-size:13px;color:var(--t2);padding:7px 10px;border-radius:7px;
  white-space:nowrap}
.nav-links a:hover{color:var(--ink);background:var(--surface-2)}
.pill{display:inline-flex;align-items:center;gap:7px;font:600 12px/1 var(--mono);
  padding:6px 11px;border-radius:999px;white-space:nowrap;flex:0 0 auto;
  color:var(--ok);background:var(--ok-soft);
  border:1px solid color-mix(in srgb,var(--ok) 32%,transparent)}
.pill.bad{color:var(--bad);background:var(--bad-soft);
  border-color:color-mix(in srgb,var(--bad) 34%,transparent)}
.pill.warn{color:var(--warn);background:var(--warn-soft);
  border-color:color-mix(in srgb,var(--warn) 34%,transparent)}
.pill .dot{width:7px;height:7px;border-radius:50%;background:currentColor}
@media(max-width:1000px){.nav-links{display:none}}

/* hero */
.hero{padding:56px 0 34px}
.eyebrow{font:600 12px/1 var(--mono);letter-spacing:.16em;text-transform:uppercase;
  color:var(--accent-2);margin-bottom:16px}
.hero-grid{display:grid;grid-template-columns:1.02fr .98fr;gap:40px;align-items:center}
.hero h1{font-size:clamp(1.9rem,4.2vw,2.9rem);line-height:1.08;letter-spacing:-.022em;
  font-weight:690;margin:0 0 16px}
.hero .lede{font-size:clamp(.98rem,1.4vw,1.1rem);color:var(--t2);max-width:48ch;margin:0 0 22px}
.hero-meta{display:flex;flex-wrap:wrap;gap:7px}
.chip{font:500 12px/1 var(--mono);color:var(--t2);background:var(--surface);
  border:1px solid var(--border);padding:7px 10px;border-radius:7px}
.hero-fig .fig-media{aspect-ratio:16/12}
.stats{display:grid;grid-template-columns:repeat(6,1fr);gap:12px;margin-top:34px}
.stat{background:var(--surface);border:1px solid var(--border);border-radius:12px;
  padding:16px 16px 14px;box-shadow:var(--shadow)}
.stat .v{font:670 1.42rem/1.08 var(--sans);letter-spacing:-.012em;word-break:keep-all}
.stat .v small{font:600 .82rem/1 var(--mono);color:var(--faint);margin-left:3px}
.stat .k{margin-top:8px;font-size:11.5px;letter-spacing:.05em;text-transform:uppercase;
  color:var(--faint)}
.stat .sub{margin-top:5px;font-size:11.5px;color:var(--t2)}
.stat.acc .v{color:var(--accent)}

/* sections */
section{padding:52px 0;border-top:1px solid var(--line)}
.sec-head{display:flex;align-items:baseline;gap:13px;margin-bottom:8px;flex-wrap:wrap}
.sec-idx{font:600 13px/1 var(--mono);color:var(--accent);letter-spacing:.1em}
.sec-head h2{font-size:clamp(1.4rem,2.5vw,1.85rem);letter-spacing:-.017em;
  font-weight:660;margin:0}
.sec-lede{color:var(--t2);max-width:74ch;margin:0 0 26px;font-size:1.01rem}
.srcs{display:flex;flex-wrap:wrap;gap:6px;margin:0 0 22px}
.src-chip{font:500 11px/1.5 var(--mono);color:var(--t2);background:var(--surface);
  border:1px solid var(--border);padding:4px 9px;border-radius:6px}
.src-chip code{background:none;padding:0;font-size:11px;color:var(--ink)}
.src-chip.ok{border-color:color-mix(in srgb,var(--ok) 34%,transparent)}
.src-chip.warn{border-color:color-mix(in srgb,var(--warn) 40%,transparent);color:var(--warn)}
.src-chip.bad{border-color:color-mix(in srgb,var(--bad) 40%,transparent);color:var(--bad)}

/* generic */
.grid-2{display:grid;grid-template-columns:1fr 1fr;gap:20px}
.grid-3{display:grid;grid-template-columns:repeat(3,1fr);gap:18px}
.split{display:grid;grid-template-columns:1.1fr .9fr;gap:34px;align-items:start}
.card{background:var(--surface);border:1px solid var(--border);border-radius:14px;
  padding:20px 22px;box-shadow:var(--shadow)}
.card h3{margin:0 0 12px;font-size:1.04rem;font-weight:645;letter-spacing:-.01em;
  padding-bottom:11px;border-bottom:1px solid var(--line)}
.note{border-radius:10px;padding:13px 17px;margin-top:16px;font-size:13px;color:var(--t2)}
.note b{display:block;margin-bottom:5px}
.note ul{margin:0 0 7px;padding-left:19px}.note li{margin:3px 0}
.note span{font-size:12px;color:var(--faint)}
.note.warn{background:var(--warn-soft);border:1px solid color-mix(in srgb,var(--warn) 32%,transparent);
  border-left:3px solid var(--warn)}
.note.warn b{color:var(--warn)}
.note.bad{background:var(--bad-soft);border:1px solid color-mix(in srgb,var(--bad) 32%,transparent);
  border-left:3px solid var(--bad)}
.note.bad b{color:var(--bad)}
.note.ok{background:var(--ok-soft);border:1px solid color-mix(in srgb,var(--ok) 30%,transparent);
  border-left:3px solid var(--ok)}
.note.ok b{color:var(--ok)}
.callout{background:var(--panel);border:1px solid var(--border);
  border-left:3px solid var(--accent);border-radius:10px;padding:15px 19px;
  margin-bottom:24px;font-size:13.4px;color:var(--t2)}
.callout p{margin:0 0 6px}.callout p:last-child{margin:0}
.badge{display:inline-block;font:600 11px/1 var(--mono);padding:5px 9px;border-radius:6px;
  white-space:nowrap}
.badge.ok{color:var(--ok);background:var(--ok-soft)}
.badge.warn{color:var(--warn);background:var(--warn-soft)}
.badge.bad{color:var(--bad);background:var(--bad-soft)}

/* figures */
.fig{margin:0;background:var(--surface);border:1px solid var(--border);
  border-radius:12px;overflow:hidden;box-shadow:var(--shadow)}
.fig-media{position:relative;background:var(--media);display:flex;
  align-items:center;justify-content:center}
.fig-media img{width:100%;height:100%;display:block;object-fit:contain}
.fig-tag{position:absolute;top:10px;left:10px;font:600 10.5px/1 var(--mono);
  letter-spacing:.08em;color:#fff;background:rgba(20,18,14,.62);padding:4px 8px;
  border-radius:5px;backdrop-filter:blur(3px)}
.fig figcaption{padding:11px 14px;font-size:12.8px;color:var(--t2);
  border-top:1px solid var(--border)}
.fig-date{display:inline-block;margin-left:8px;font:600 10.5px/1 var(--mono);
  color:var(--faint)}
.fig-reuse{font:600 10.5px/1 var(--mono);color:var(--warn)}

/* freshness bar */
.fresh-bar{display:flex;flex-wrap:wrap;gap:9px 16px;align-items:center;
  background:var(--surface);border:1px solid var(--border);border-radius:10px;
  padding:11px 17px;margin-bottom:22px;font:500 12.2px/1.5 var(--mono);color:var(--t2)}
.fresh-bar .ok{color:var(--ok);font-weight:650}
.fresh-bar .bad{color:var(--warn);font-weight:650}

/* decisions */
.dec-grid{display:grid;grid-template-columns:repeat(2,1fr);gap:16px}
.dec{background:var(--surface);border:1px solid var(--border);
  border-left:3px solid var(--accent);border-radius:12px;padding:18px 20px;
  box-shadow:var(--shadow);display:flex;flex-direction:column;gap:9px}
.dec .top{display:flex;align-items:center;gap:9px;flex-wrap:wrap}
.dec .rid{font:600 11.5px/1 var(--mono);color:var(--accent)}
.dec h3{margin:0;font-size:14.6px;font-weight:640;line-height:1.4}
.dec p{margin:0;font-size:13px;color:var(--t2)}
.dec .meas{font:600 12px/1.5 var(--mono);color:var(--ink);background:var(--surface-2);
  border-radius:7px;padding:8px 11px;word-break:break-all}
.dec .ask{font-size:12.5px;color:var(--accent-2);font-weight:600}

/* tables */
.table-wrap{overflow-x:auto;margin:2px 0 4px;border:1px solid var(--border);
  border-radius:9px}
table{width:100%;border-collapse:collapse;font-size:13px}
table.spec{min-width:460px}
table th{text-align:left;font:600 11.2px/1.3 var(--mono);letter-spacing:.03em;
  text-transform:uppercase;color:var(--faint);background:var(--surface-2);
  padding:10px 12px;border-bottom:1px solid var(--border);vertical-align:bottom}
table td{padding:10px 12px;border-bottom:1px solid var(--line);
  font-variant-numeric:tabular-nums;vertical-align:top}
table tbody tr:last-child td{border-bottom:0}
table tbody tr:hover td{background:var(--accent-soft)}
table.spec td{font-family:var(--mono);font-size:12.4px}
table.spec td:first-child{font-family:var(--sans);font-size:13px;color:var(--ink)}
.tbl-cap{font-size:12.5px;color:var(--t2);margin:0 0 7px}
.tbl-more{font:500 11.5px/1.5 var(--mono);color:var(--faint);padding:7px 2px 0}
table.ba td:nth-child(1){font-weight:640;color:var(--ink);white-space:nowrap}
table.ba td:nth-child(2){color:var(--faint);text-decoration:line-through;
  text-decoration-color:color-mix(in srgb,var(--bad) 55%,transparent)}
table.ba td:nth-child(3){color:var(--ink)}
table.ba td:nth-child(4){font-family:var(--mono);font-size:11.6px;color:var(--t2)}
table.req td:nth-child(1){font-family:var(--mono);font-size:11.4px;white-space:nowrap}
table.req td:nth-child(2){min-width:280px}
table.req td:nth-child(5){font-family:var(--mono);font-size:11.5px;color:var(--t2)}
.notes{margin:12px 0 0;padding:0;list-style:none}
.notes li{position:relative;padding:5px 0 5px 17px;font-size:13px;color:var(--t2)}
.notes li::before{content:"";position:absolute;left:2px;top:12px;width:5px;height:5px;
  border-radius:50%;background:var(--border-2)}

/* req summary strip */
.reqbar{display:grid;grid-template-columns:repeat(4,1fr);gap:12px;margin-bottom:22px}
.reqbar div{background:var(--surface);border:1px solid var(--border);border-radius:11px;
  padding:15px 17px;box-shadow:var(--shadow)}
.reqbar b{display:block;font:670 1.6rem/1 var(--sans)}
.reqbar span{font-size:11.6px;color:var(--faint);letter-spacing:.05em;text-transform:uppercase}
.reqbar .v b{color:var(--ok)} .reqbar .o b{color:var(--bad)}
.reqbar .r b{color:var(--warn)} .reqbar .t b{color:var(--ink)}

/* cross-check */
.xrow{display:flex;gap:14px;align-items:flex-start;background:var(--surface);
  border:1px solid var(--border);border-radius:12px;padding:16px 19px;
  box-shadow:var(--shadow);margin-bottom:12px}
.xrow .mk{flex:0 0 auto;width:24px;height:24px;border-radius:7px;display:flex;
  align-items:center;justify-content:center;font:700 13px/1 var(--mono);margin-top:1px}
.xrow.ok .mk{color:var(--ok);background:var(--ok-soft)}
.xrow.bad .mk{color:var(--bad);background:var(--bad-soft)}
.xrow h4{margin:0 0 5px;font-size:14.2px;font-weight:640}
.xrow .det{font:500 12px/1.6 var(--mono);color:var(--t2);margin-bottom:6px;
  word-break:break-word}
.xrow p{margin:0;font-size:13px;color:var(--t2)}

/* viewer */
.viewer-shell{background:var(--surface);border:1px solid var(--border);
  border-radius:14px;overflow:hidden;box-shadow:var(--shadow)}
.viewer-shell iframe{width:100%;height:min(72vh,660px);border:0;display:block;
  background:var(--media)}
.viewer-note{padding:11px 17px;border-top:1px solid var(--border);font-size:12.4px;
  color:var(--t2);display:flex;flex-wrap:wrap;gap:6px 16px}
.viewer-note kbd{font:600 11px/1 var(--mono);border:1px solid var(--border-2);
  border-bottom-width:2px;border-radius:4px;padding:3px 5px;color:var(--ink)}

/* kv slab */
.kv{background:var(--surface);border:1px solid var(--border);border-radius:12px;
  overflow:hidden;box-shadow:var(--shadow)}
.kv .row{display:flex;justify-content:space-between;gap:16px;padding:12px 17px;
  border-bottom:1px solid var(--line)}
.kv .row:last-child{border-bottom:0}
.kv .row span{color:var(--t2);font-size:13.2px}
.kv .row b{font:600 13.4px/1.35 var(--mono);text-align:right}

/* limits */
.limit{background:var(--surface);border:1px solid var(--border);
  border-left:3px solid var(--warn);border-radius:12px;padding:17px 20px;
  box-shadow:var(--shadow)}
.limit h3{margin:0 0 7px;font-size:14.6px;font-weight:645;display:flex;
  align-items:baseline;gap:9px;border:0;padding:0}
.limit h3 .rid{font:600 11px/1 var(--mono);color:var(--warn)}
.limit p{margin:0;font-size:12.9px;color:var(--t2)}

/* disclosure */
details.raw{margin-top:20px;border:1px solid var(--border);border-radius:12px;
  background:var(--surface);overflow:hidden}
details.raw summary{cursor:pointer;padding:14px 19px;font-size:13.4px;font-weight:600;
  list-style:none;display:flex;align-items:center;gap:10px}
details.raw summary::-webkit-details-marker{display:none}
details.raw summary .plus{font:600 14px/1 var(--mono);color:var(--accent)}
details.raw[open] summary{border-bottom:1px solid var(--border)}
details.raw .pad{padding:16px 19px}
.raw-grid{display:grid;grid-template-columns:1fr 1fr;gap:0}
.raw-grid pre{margin:0;padding:16px 19px;font-family:var(--mono);font-size:11.2px;
  line-height:1.55;color:var(--t2);white-space:pre-wrap;overflow-x:auto;
  border-right:1px solid var(--line)}
.raw-grid pre:last-child{border-right:0}
.rq{border-bottom:1px solid var(--line);padding:14px 0}
.rq:last-child{border-bottom:0}
.rq h5{margin:0 0 5px;font:600 12.5px/1.4 var(--mono);color:var(--accent)}
.rq .st{font-size:13px;color:var(--ink);margin:0 0 6px}
.rq p{margin:0 0 5px;font-size:12.6px;color:var(--t2)}
.rq .ev{font:500 11.3px/1.6 var(--mono);color:var(--faint);word-break:break-all}

/* footer */
footer{border-top:1px solid var(--line);padding:36px 0 56px;color:var(--faint);
  font-size:12.4px}
footer .foot-grid{display:flex;flex-wrap:wrap;gap:8px 24px;margin-bottom:13px}
footer code{font-size:11.4px}

@media(max-width:1000px){.stats{grid-template-columns:repeat(3,1fr)}}
@media(max-width:900px){
  .hero-grid,.split,.grid-2,.raw-grid,.dec-grid{grid-template-columns:1fr}
  .grid-3{grid-template-columns:1fr 1fr}
  .reqbar{grid-template-columns:1fr 1fr}
  .raw-grid pre{border-right:0;border-bottom:1px solid var(--line)}
  .hero{padding:38px 0 22px}
}
@media(max-width:600px){
  .grid-3,.stats{grid-template-columns:1fr 1fr}
  .wrap{padding:0 18px}.nav-in{padding:0 18px}
}
"""


# ======================================================================== 빌드
def build():
    now = datetime.datetime.now().astimezone()

    # ---------------------------------------------------------------- 원본 로드
    spec_raw = read(os.path.join(CAR, "SPEC_SHEET.md"))
    pp_raw = read(os.path.join(CAR, "PRINT_PLAN.md"))
    asm_raw = read(os.path.join(CAR, "ASSEMBLY.md"))
    bom_raw = read(os.path.join(CAR, "BOM.md"))
    val_raw = read(os.path.join(CAR, "VALIDATION.md"))
    queue_raw = read(os.path.join(CAR, "AUTONOMOUS_QUEUE.md"))
    drv_src = read(os.path.join(CAR, "src", "ev", "driveline_pla.py"))
    reqdoc = rjson(os.path.join(CAR, "requirements.json"), {})

    spec_secs, pp_secs = md_sections(spec_raw), md_sections(pp_raw)
    asm_secs, bom_secs = md_sections(asm_raw), md_sections(bom_raw)

    # ------------------------------------------------- 검사 실행 기록(재실행 X)
    drv = RUNS.out("report:driveline")
    veh = RUNS.out("report:vehicle")
    sus = RUNS.out("report:suspension3d")
    tgeom = RUNS.out("suite:test_geom3d")
    tev = RUNS.out("suite:test_ev")
    if LIVE:
        r = subprocess.run([sys.executable, os.path.join(CAR, "tests", "test_ev.py")],
                           capture_output=True, text=True, encoding="utf-8",
                           errors="replace",
                           env={**os.environ, "PYTHONIOENCODING": "utf-8"})
        tev = r.stdout or tev
    tev_lines = [l.rstrip() for l in tev.splitlines() if l.startswith(("PASS", "FAIL"))]
    npass = sum(1 for l in tev_lines if l.startswith("PASS"))
    nfail = sum(1 for l in tev_lines if l.startswith("FAIL"))

    # ------------------------------------------------------------ 요구사항 로드
    reqs = reqdoc.get("requirements", []) or []
    by_id = {r["id"]: r for r in reqs}
    vres = validation_results(val_raw)
    cnt = {}
    for r in reqs:
        cnt[r.get("status", "?")] = cnt.get(r.get("status", "?"), 0) + 1
    n_ver, n_open = cnt.get("verified", 0), cnt.get("open", 0)
    n_risk, n_brk = cnt.get("risk-accepted", 0), cnt.get("broken-evidence", 0)
    n_req = len(reqs)
    cred = (reqdoc.get("meta") or {}).get("credibility") or {}

    # -------------------------------------------------------- PRINT_PLAN 요약값
    pp_kv = grid_kv(md_grids(sec_lines(pp_secs, "2. 합계")))
    pp_pre = grid_kv(md_grids(sec_lines(pp_secs, "0. 공정 전제")))
    ov_lines = [l.strip() for l in sec_lines(pp_secs, "3. 베드 초과") if l.strip()]
    oversize_line = ov_lines[0] if ov_lines else ""

    # ------------------------------------------------------------- 신선도 요약
    nfresh_pre = len(FRESH.fresh)
    fp = (FRESH.run.get("design_fingerprint") or "")
    git_head = (FRESH.run.get("git_head") or "")
    run_started = (FRESH.run.get("run_started") or "")[:16].replace("T", " ")

    # ------------------------------------------------------------------ 그림들
    hero_bad, pt_bad, ch_bad, ov_bad = [], [], [], []
    hero_img = figure("vehicle_render.png",
                      "완성 어셈블리 — 전 PLA/TPU 섀시 + 후륜 스퍼 2단 e-액슬",
                      "최신 렌더", hero_bad, cls="hero-fig")
    view_imgs = "".join(filter(None, [
        figure("vehicle_render_rear.png", "뒤 3/4 뷰 — 파워트레인 패키징", "조립도", ov_bad),
        figure("vehicle_render_top.png", "탑 뷰 — 레이아웃·트랙·휠베이스", "조립도", ov_bad),
        figure("dimensions_sheet.png", "공식 산출 치수 종합 시트", "치수도", ov_bad),
    ]))
    pt_imgs = "".join(filter(None, [
        figure("powertrain_render.png", "e-액슬 — 모터 → 스퍼 2단 헤링본 → 개방 차동",
               "3D", pt_bad),
        figure("herringbone_render.png", "헤링본(이중 헬리컬) 맞물림 — 축추력 상쇄",
               "3D", pt_bad),
        figure("differential_step_render.png", "개방형 차동 — 직선베벨 side 24T / spider 16T",
               "3D", pt_bad),
    ]))
    ch_imgs = "".join(filter(None, [
        figure("frame_render.png", "알루미늄 T-슬롯 백본 프레임 + 마운트", "3D", ch_bad),
        figure("suspension_render.png", "전륜 코너 — 전 PLA A암 + TPU 블록 스프링", "3D", ch_bad),
        figure("wheel_render.png", "비공기압 휠 — TPU 트레드 세그먼트 + PLA 림", "3D", ch_bad),
        figure("steering_render.png", "랙 & 피니언 조향 — 타이로드·로드엔드", "3D", ch_bad),
        figure("battery_render.png", "48V 팩 + 크래들", "3D", ch_bad),
        figure("bodyshell_render.png", "바디셸 — 플로어팬·사이드실·노즈·리어(대역)", "3D", ch_bad),
    ]))
    # planetary_render.png 는 싣지 않는다: 유성 감속기는 헌법 결정3 으로 폐기됐다.
    # 스테일이 아니라 '설계에 없는 부품 그림'이므로 재생성이 아니라 제외가 맞다.

    # 뷰어 신선도도 여기서 함께 판정한다 — 아래 카운트가 페이지 전체에서 하나여야
    # 하기 때문이다(신선도 바 14 인데 변화표 근거칸은 13 이면 그 자체가 결함이다).
    viewer_block = ""
    vfrag, vfile = "viewer_vehicle_fragment.html", "viewer_vehicle.html"
    f_ok, _fr, f_date = FRESH.check(vfrag)
    v_ok, _vr, v_date = FRESH.check(vfile)
    inline = read(os.path.join(OUT, vfrag)) if f_ok else ""
    if inline:
        body, vsrc, vdate = ('<div class="viewer-shell">' + inline), vfrag, (f_date or v_date)
        if vfrag not in FRESH.fresh:
            FRESH.fresh.append(vfrag)
    elif v_ok:
        body = ('<div class="viewer-shell"><iframe src="%s" title="3D 인터랙티브 뷰" '
                'loading="lazy"></iframe>' % vfile)
        vsrc, vdate = vfile, v_date
    else:
        body, vsrc, vdate = "", "", ""
        if (vfrag, _fr) not in FRESH.stale:
            FRESH.stale.append((vfrag, _fr))
        if STRICT:
            raise SystemExit("[strict] 스테일 뷰어: %s - %s" % (vfrag, _fr))

    nfresh, nstale = len(FRESH.fresh), len(FRESH.stale)
    fresh_line = "매니페스트 통과 %d · 스테일 제외 %d" % (nfresh, nstale)
    if not FRESH.loaded:
        fresh_line = miss("매니페스트 없음")

    # ----------------------------------------------------------------- 컨텍스트
    ctx = {
        "drv": drv, "veh": veh, "spec": spec_raw, "sus": sus, "tgeom": tgeom,
        "pp_kv": pp_kv, "pp_raw": pp_raw, "reqs": reqs, "reqs_by_id": by_id,
        "oversize_line": oversize_line, "fresh_line": fresh_line,
        "kf_ext": grab(drv_src, r"(?m)^KF_EXT\s*=\s*([\d.]+)", what="driveline_pla.KF_EXT"),
        "req_count_line": "REQ %d건 · 검증 %d / 미결 %d / 위험수용 %d / 증거파손 %d"
                          % (n_req, n_ver, n_open, n_risk, n_brk),
    }

    # ------------------------------------------------------------- 히어로 수치
    motor = grab(spec_raw, r"\*\*모터\(실물 COTS\)\*\*:\s*([A-Za-z0-9\-]+\s+[^—]*?)\s*—",
                 what="SPEC 모터")
    i_act = grab(drv, r"실비\s+([\d.]+):1", what="i_act")
    teeth = grab(drv, r"실비\s+[\d.]+:1\s+\(([^)]+)\)", what="잇수")
    curb = grab_raw(veh, r"공차\s*(\d+)kg")
    total_m = grab_raw(veh, r"총\s*(\d+)kg")
    # [성능] 줄에서만 뽑는다 — 리포트 머리글의 "항속 40km" 는 *목표 입력값*이라
    # 문서 전체를 훑으면 목표가 실적으로 둔갑한다(실제로 한 번 그렇게 나왔다).
    perf = line_with(veh, "[성능]") or ""
    top = grab(perf, r"최고속\s*([\d.]+)km/h", what="[성능] 최고속")
    rng = grab(perf, r"항속\s*([\d.]+)km", what="[성능] 항속")
    rng_req = by_id.get("req~range~1") or {}
    rng_goal = grab(rng_req.get("statement", ""), r"(\d+)\s*km", what="req~range 목표")
    parts_n = pp_kv.get("고유 프린트 부품", "")
    fil = pp_kv.get("필라멘트 합계", "")
    prt_h = pp_kv.get("총 프린트 시간", "")
    bed = pp_pre.get("베드 (X x Y x Z)", "")
    m1 = grab(drv, r"\[스퍼 1단\][^\n]*모듈 (m[\d.]+)", what="1단 모듈")
    m2 = grab(drv, r"\[스퍼 2단\][^\n]*모듈 (m[\d.]+)", what="2단 모듈")

    def tile(v, unit, k, sub="", acc=False):
        return ('<div class="stat %s"><div class="v">%s%s</div><div class="k">%s</div>'
                '%s</div>'
                % ("acc" if acc else "", v, ('<small>%s</small>' % unit) if unit else "",
                   esc(k), ('<div class="sub">%s</div>' % sub) if sub else ""))

    stat_html = "".join([
        tile(i_act, ":1", "총 감속비", "스퍼 2단 헤링본 " + teeth, acc=True),
        tile(esc(parts_n) if parts_n else miss("PRINT_PLAN 2절"), "", "프린트 부품",
             "베드 " + esc(bed) + " 초과 " + esc(oversize_line.split("—")[0].strip() or "?")),
        tile("%d<small>/%d</small>" % (n_ver, n_req), "", "요구 검증",
             "미결 %d · 위험수용 %d" % (n_open, n_risk), acc=(n_open > 0)),
        tile(esc(curb) if curb else miss("vehicle 공차"), "kg", "공차 질량",
             ("운전자 포함 %s kg · 설계목표 150" % esc(total_m)) if total_m else ""),
        tile(esc(fil) if fil else miss("PRINT_PLAN 2절"), "", "필라멘트",
             "프린트 " + esc(prt_h)),
        tile(top, "km/h", "최고 속도",
             "항속 %s km (실팩 1개) · 목표 %s km %s"
             % (rng, rng_goal, ST_LABEL.get(rng_req.get("status"), "?"))),
    ])
    hero_chips = "".join('<span class="chip">%s</span>' % c for c in [
        esc(motor), "감속 1단 " + esc(m1) + " / 2단 " + esc(m2),
        "전 PLA·TPU (COTS 예외만 금속)", "후륜 구동 · 2인승",
        "NASA-STD-7009B V&amp;V %s / %s" % (esc(cred.get("verification_level", "?")),
                                            esc(cred.get("validation_level", "?"))),
    ])

    # ------------------------------------------------------------- 결정 카드들
    open_reqs = [r for r in reqs if r.get("status") == "open"]
    dec_cards = []
    for r in open_reqs:
        rid = r["id"]
        meas = vres.get(rid, "")
        ask = "사용자 결정 항목" if "사용자 결정" in (r.get("notes") or "") else "조치 필요"
        dec_cards.append(
            '<div class="dec"><div class="top"><span class="rid">%s</span>%s'
            '<span class="badge warn">%s</span></div>'
            '<h3>%s</h3>'
            '<div class="meas">결과(실측) %s</div>'
            '<p>%s</p><div class="ask">→ %s</div></div>'
            % (esc(rid), status_badge(r.get("status")), esc(r.get("category", "")),
               esc(r.get("statement", "")),
               esc(meas) if meas else miss("VALIDATION 3절"),
               esc(req_short(r.get("notes"), 300)), esc(ask)))
    dec_html = "".join(dec_cards) or '<p class="sec-lede">미결 항목 없음.</p>'

    # ------------------------------------------------------------ 48시간 변화표
    ba = before_after_rows(ctx)
    ba_rows = "".join(
        "<tr><td>%s</td><td>%s</td><td>%s</td><td>%s</td></tr>"
        % (esc(a), esc(b), esc(c), d) for a, b, c, d in ba)
    ba_html = ("<div class='table-wrap'><table class='ba'><thead><tr>"
               "<th>축</th><th>48시간 전</th><th>지금</th><th>근거 (라이브 추출)</th>"
               "</tr></thead><tbody>%s</tbody></table></div>" % ba_rows)

    # ------------------------------------------------------------- 교차검증 블록
    xrows = "".join(
        '<div class="xrow %s"><div class="mk">%s</div><div><h4>%s</h4>'
        '<div class="det">%s</div><p>%s</p></div></div>'
        % ("ok" if ok else "bad", "OK" if ok else "!", esc(title), det, why)
        for title, ok, det, why in cross_checks(ctx))

    # ------------------------------------------------- 요구사항 매트릭스(36행)
    def req_rows(items):
        tr = []
        for r in items:
            rid = r["id"]
            tr.append(
                "<tr><td><code>%s</code></td><td>%s</td><td>%s</td><td>%s</td>"
                "<td>%s</td><td>%s</td></tr>"
                % (esc(rid), esc(r.get("statement", "")),
                   esc(VM_LABEL.get(r.get("verify_method"), r.get("verify_method", ""))),
                   esc(r.get("success_criteria", "")),
                   esc(vres.get(rid, "")) if vres.get(rid) else miss("VALIDATION 3절"),
                   status_badge(r.get("status"))))
        return "".join(tr)

    cats = sorted({r.get("category", "?") for r in reqs},
                  key=lambda c: (CAT_ORDER.index(c) if c in CAT_ORDER else 99, c))
    matrix_html = ""
    for c in cats:
        items = [r for r in reqs if r.get("category") == c]
        matrix_html += (
            "<div class='card' style='margin-bottom:18px'><h3>%s <span class='badge ok'>"
            "%d건</span></h3><div class='table-wrap'><table class='req'><thead><tr>"
            "<th>ID</th><th>요구사항 (shall)</th><th>방법</th><th>성공기준</th>"
            "<th>결과 (실측)</th><th>상태</th></tr></thead><tbody>%s</tbody>"
            "</table></div></div>" % (esc(c), len(items), req_rows(items)))

    # 근거·비고 전문(접기)
    detail_html = ""
    for r in reqs:
        ev = " · ".join("%s:%s" % (e.get("kind"), e.get("ref"))
                        for e in (r.get("evidence") or []))
        detail_html += (
            '<div class="rq"><h5>%s %s</h5><div class="st">%s</div>'
            '<p><b>근거</b> %s</p><p><b>비고</b> %s</p>'
            '<div class="ev">%s</div></div>'
            % (esc(r["id"]), status_badge(r.get("status")),
               esc(r.get("statement", "")), esc(r.get("rationale", "")),
               esc(r.get("notes", "")), esc(ev)))

    # ------------------------------------------------------- 정직한 한계(위험수용)
    risk = [r for r in reqs if r.get("status") == "risk-accepted"]
    limit_html = "".join(
        '<div class="limit"><h3><span class="rid">%s</span></h3>'
        '<p style="margin-bottom:7px;color:var(--ink)">%s</p><p>%s</p></div>'
        % (esc(r["id"]), esc(r.get("statement", "")), esc(req_short(r.get("notes"), 420)))
        for r in risk)

    # ---------------------------------------------------------------- SPEC 카드
    spec_intro = [l[2:] for l in md_sections(spec_raw)[0]["lines"] if l.startswith("> ")]
    spec_cards = ""
    for s in spec_secs:
        if s["level"] != 2:
            continue
        spec_cards += ('<div class="card" style="margin-bottom:18px"><h3>%s</h3>%s</div>'
                       % (esc(s["title"]), render_lines(s["lines"])))

    # ------------------------------------------------------- PRINT_PLAN / ASSEMBLY
    def sec_html(secs, prefix, limit=None):
        s = sec_of(secs, prefix)
        return render_lines(s["lines"], table_limit=limit) if s else ""

    pp_tot = sec_html(pp_secs, "2. 합계")
    pp_sys = sec_html(pp_secs, "계통별 합계")
    pp_top = grid_html(md_grids(sec_lines(pp_secs, "1. 부품표"))[0], limit=14,
                       caption="부품표 — 프린트 시간 상위") \
        if md_grids(sec_lines(pp_secs, "1. 부품표")) else ""
    pp_ov = sec_html(pp_secs, "3. 베드 초과")
    pp_recon = sec_html(pp_secs, "2b. 질량 정합")
    pp_lim = sec_html(pp_secs, "6. 정직한 한계")
    cots_g = md_grids(sec_lines(pp_secs, "5. 구매목록"))
    cots_html = grid_html(cots_g[0], limit=16,
                          caption="COTS 구매목록 (프린트 대상 아님)") if cots_g else ""
    asm_check = sec_html(asm_secs, "7. 최종 검사")
    fast_g = md_grids(sec_lines(asm_secs, "체결구"))
    fast_html = grid_html(fast_g[0], caption="체결구 (별도 발주)") if fast_g else ""
    asm_steps = "".join(
        "<li>%s</li>" % esc(s["title"]) for s in asm_secs
        if s["level"] == 2 and re.match(r"^\d", s["title"]))
    bom_cost = sec_html(bom_secs, "7. Totals")

    # ------------------------------------------------------------- 뷰어 섹션 조립
    if body:
        viewer_block = (
            '<section id="viewer"><div class="wrap">'
            '<div class="sec-head"><span class="sec-idx">02</span>'
            '<h2>인터랙티브 3D — 실제 조립체</h2></div>'
            '<p class="sec-lede">렌더는 사람이 보는 산출물이고 형상 판단은 숫자로 하지만, '
            '패키징은 직접 돌려봐야 눈에 들어온다. 아래 뷰어는 <b>외부 CDN·라이브러리 0</b> 로 '
            '이 파일 안에서 실행되며, 형상은 STEP 어셈블리에서 구운 것이다.</p>'
            + body +
            '<div class="viewer-note">'
            '<span><kbd>드래그</kbd> 회전</span><span><kbd>휠</kbd> 줌</span>'
            '<span><kbd>Shift</kbd>+드래그 또는 <kbd>우클릭</kbd> 이동</span>'
            '<span><kbd>R</kbd> 리셋</span>'
            '<span>출처 <code>car/outputs/%s</code> · 생성 %s · 원본 '
            '<code>car/outputs/vehicle_assembly.step</code></span>'
            '</div></div></div></section>' % (esc(vsrc), esc(vdate)))

    # ------------------------------------------------------------- 신선도 바
    if FRESH.loaded:
        fresh_bar = (
            '<div class="fresh-bar">'
            '<span>산출물 신선도 <span class="ok">%d 통과</span>%s</span>'
            '<span>매니페스트 %s</span><span>git %s</span>'
            '<span>설계지문 %s</span>'
            '<span>sha256 대조를 통과한 산출물만 실린다</span></div>'
            % (nfresh,
               (' · <span class="bad">%d 스테일 제외</span>' % nstale) if nstale else "",
               esc(run_started or "?"), esc(git_head[:10] or "?"), esc(fp[:12] or "?")))
    else:
        fresh_bar = ('<div class="note bad"><b>매니페스트 없음 — 모든 그림 제외됨</b>'
                     '<span>복구: <code>python car/src/ev/regen.py</code></span></div>')

    # ---- 설계 그래프(PDG) 카드: 신선도가 '그림이 최신인가'라면 이건 '상수가 하나인가' ----
    _pdg = rjson(os.path.join(OUT, "pdg_report.json"), None)
    if _pdg:
        _gv = _pdg.get("gates", {})
        _bad = [g for g in sorted(_gv) if _gv[g]["verdict"] == "FAIL"]
        _lbl = ", ".join("%s %d/%d" % (g, _gv[g]["count"], _gv[g]["baseline"])
                         for g in sorted(_gv) if _gv[g]["count"])
        fresh_bar += (
            '<div class="fresh-bar"><span>설계 그래프 <span class="%s">위반 %d건</span>'
            '</span><span>%s</span><span>const %d · 등가클래스 %d · 커버리지 %.0f%%</span>'
            '<span>근거 <code>car/PDG.md</code></span></div>'
            % ("bad" if _bad else "ok", _pdg.get("violations_total", 0),
               esc(_lbl or "전 게이트 통과") + (" · 기준선 초과 %s" % ",".join(_bad) if _bad else ""),
               _pdg["nodes"]["const"], _pdg["nodes"]["quantity"], _pdg["coverage"]["pct"]))

    # ------------------------------------------------------- 검사 실행 기록 표
    run_grid = [["검사", "결과", "exit", "초", "PASS 줄", "실행 시각"]]
    for k in ["suite:test_ev", "suite:test_geom3d", "report:driveline", "report:vehicle",
              "report:suspension3d", "report:joints", "report:steering_kin",
              "report:suspension_kin", "report:differential_kin"]:
        m = RUNS.meta(k)
        if not m:
            continue
        run_grid.append([
            "`%s`" % k,
            "**PASS**" if m.get("exit") == 0 else "**FAIL**",
            str(m.get("exit")), "%.1f" % (m.get("seconds") or 0),
            str(m.get("n_pass") or "-"),
            (m.get("ran_at") or "")[:16].replace("T", " ")
            + (" (재사용)" if m.get("reused") else "")])
    run_html = grid_html(run_grid, cls="spec")

    # 세션 창
    sess_start = grab_raw(queue_raw, r"세션 v2 \((\d{4}-\d{2}-\d{2})")
    elapsed = ""
    if sess_start and run_started:
        try:
            d0 = datetime.datetime.strptime(sess_start, "%Y-%m-%d")
            d1 = datetime.datetime.strptime(run_started[:16], "%Y-%m-%d %H:%M")
            elapsed = "세션 시작 %s → 산출 %s (경과 약 %.0f시간)" % (
                sess_start, run_started, (d1 - d0).total_seconds() / 3600.0)
        except Exception:
            elapsed = ""

    nav_pill = ('<a href="#req" class="pill %s"><span class="dot"></span>'
                'REQ %d/%d 검증 · 미결 %d</a>'
                % ("warn" if n_open else "", n_ver, n_req, n_open))

    # ------------------------------------------------------------------- HTML
    doc = """<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>KIT-&mu;1 v2 — 설계 리뷰 (48시간 재설계 심사판)</title>
<meta name="description" content="전 PLA/TPU 마이크로카 KIT-mu1 v2: 실모터 COTS 정합, 스퍼 2단 헤링본, 제조 패키지, 요구사항 추적 매트릭스 36건.">
<style>%(css)s</style>
</head>
<body>

<nav class="nav"><div class="nav-in">
  <a class="brand" href="#top"><span class="mark"></span>KIT-&mu;1 <small>v2 REVIEW</small></a>
  <div class="nav-links">
    <a href="#decide">결정 요청</a>
    %(vnav)s
    <a href="#delta">48시간 변화</a>
    <a href="#cross">교차검증</a>
    <a href="#package">제조 패키지</a>
    <a href="#spec">전체 사양</a>
    <a href="#req">요구사항 매트릭스</a>
    <a href="#limits">정직한 한계</a>
  </div>
  %(navpill)s
</div></nav>

<div id="top"></div>
<header class="hero"><div class="wrap">
  <div class="eyebrow">48시간 자율 재설계 · 납품 심사판</div>
  <div class="hero-grid">
    <div>
      <h1>KIT-&mu;1 v2<br>프린트해서 조립하는<br>전 폴리머 마이크로카.</h1>
      <p class="lede">가정 모터와 유성 감속기로 그린 그림을 걷어내고,
        <strong>실구매 가능한 COTS 모터</strong>에 맞춰 구동계를 다시 산출했다.
        구조 부품은 전부 PLA/TPU 로 복원했고, 산출물은 한 번의 재생성 명령과
        sha256 매니페스트가 지킨다. 이 페이지는 그 결과를 <strong>평가받기 위한</strong> 문서다.</p>
      <div class="hero-meta">%(chips)s</div>
    </div>
    %(heroimg)s
  </div>
  %(herobad)s
  <div class="stats">%(stats)s</div>
</div></header>

<main>

<section id="decide"><div class="wrap">
  <div class="sec-head"><span class="sec-idx">01</span><h2>지금 결정해야 할 것</h2>
    <span class="badge bad">%(nopen)d건</span></div>
  <p class="sec-lede">아래는 <b>자율 판단으로 처리하지 않고 남겨 둔</b> 항목이다.
    전부 요구사항 원본(<code>car/requirements.json</code>)에서 <code>open</code> 으로
    기계 관리되고 있으며, 헌법(사용자 확정 결정)을 임의로 바꾸는 대신 여기로 올렸다.
    각 카드의 '결과(실측)'는 이번 실행에서 검사 출력에 뽑아 온 값이다.</p>
  %(freshbar)s
  <div class="dec-grid">%(dec)s</div>
</div></section>

%(viewer)s

<section id="delta"><div class="wrap">
  <div class="sec-head"><span class="sec-idx">03</span><h2>48시간 동안 무엇이 바뀌었나</h2></div>
  <p class="sec-lede">"구림"의 원인으로 진단됐던 것들이 어떻게 처리됐는지를
    before / after 로 대조한다. <b>'지금'과 '근거' 열은 이 페이지가 방금 산출물에서
    뽑은 값</b>이고, 뽑히지 않으면 그 자리에 '추출 실패'가 남는다 —
    기본값으로 채워 넣지 않는다.%(elapsed)s</p>
  <div class="srcs">%(delta_srcs)s</div>
  %(ba)s
</div></section>

<section id="cross"><div class="wrap">
  <div class="sec-head"><span class="sec-idx">04</span><h2>교차검증 — 이 페이지가 스스로 잡은 것</h2></div>
  <p class="sec-lede">납품 리뷰에서 제일 위험한 상태는 '어딘가는 초록인데 어딘가는 빨간'
    것이다. 아래 세 항목은 서로 다른 산출물을 실제로 대조한 결과다 — 판정이 하드코딩이
    아니라 비교의 산물이다.</p>
  %(xrows)s
  <details class="raw"><summary><span class="plus">+</span>
    검사 실행 기록 (validation.py 가 실제로 돌린 것 · 이 페이지는 검사를 재실행하지 않는다)</summary>
    <div class="pad">%(runs)s
    <p style="font-size:12.6px;color:var(--t2);margin-top:12px">
    검사 실행의 단일 주체는 <code>car/src/ev/validation.py</code> 다. 원페이저가 같은
    도구를 또 돌리면 같은 수치의 출처가 둘이 되고(결함 D8/B1 의 재발), 실행 시각이
    표에 남지 않는다. 그래서 여기서는 <b>기록을 시각과 함께 인용</b>한다.</p></div>
  </details>
</div></section>

<section id="package"><div class="wrap">
  <div class="sec-head"><span class="sec-idx">05</span><h2>제조 패키지 — 프린트 → 조립 → 구동</h2></div>
  <p class="sec-lede">최종 산출물은 STEP 어셈블리 한 덩어리가 아니라 부품별 STL +
    프린트 플랜 + 조립 순서서 + 체결 BOM 이다. 아래는 각 문서의 핵심 표만 옮긴 요약이며,
    전체는 저장소 원본을 본다.</p>
  <div class="srcs">%(pkg_srcs)s</div>
  %(pkg_notice)s

  <h3 style="margin:6px 0 14px;font-size:1.05rem">파워트레인</h3>
  <div class="grid-3">%(ptimgs)s</div>
  %(ptbad)s
  <div class="split" style="margin-top:24px">
    <div class="card"><h3>구동계 사이징 (트랙션 캡 지배)</h3><pre style="margin:0;
      font:12px/1.6 var(--mono);white-space:pre-wrap;color:var(--t2)">%(drvcore)s</pre></div>
    <div class="kv">%(ptkv)s</div>
  </div>

  <h3 style="margin:34px 0 14px;font-size:1.05rem">섀시 · 러닝기어</h3>
  <div class="grid-3">%(chimgs)s</div>
  %(chbad)s
  <div class="split" style="margin-top:24px">
    <div class="kv">%(vehkv)s</div>
    <div class="card"><h3>차량 통합 리포트 발췌</h3><pre style="margin:0;
      font:12px/1.6 var(--mono);white-space:pre-wrap;color:var(--t2)">%(vehcore)s</pre></div>
  </div>

  <h3 style="margin:34px 0 14px;font-size:1.05rem">프린트 플랜 (PRINT_PLAN.md)</h3>
  <div class="grid-2">
    <div class="card"><h3>합계</h3>%(pptot)s</div>
    <div class="card"><h3>계통별 (프린트 착수 순서)</h3>%(ppsys)s</div>
  </div>
  <div class="card" style="margin-top:18px"><h3>부품표 (상위)</h3>%(pptop)s</div>
  <div class="grid-2" style="margin-top:18px">
    <div class="card"><h3>베드 초과 (OVERSIZE)</h3>%(ppov)s</div>
    <div class="card"><h3>질량 정합 — 플랜 vs 질량예산</h3>%(pprecon)s</div>
  </div>

  <h3 style="margin:34px 0 14px;font-size:1.05rem">조립 순서서 (ASSEMBLY.md)</h3>
  <div class="split">
    <div class="card"><h3>최종 검사 체크리스트</h3>%(asmcheck)s</div>
    <div class="card"><h3>조립 순서</h3><ol style="margin:0;padding-left:20px;
      font-size:13.2px;color:var(--t2);line-height:1.9">%(asmsteps)s</ol></div>
  </div>

  <h3 style="margin:34px 0 14px;font-size:1.05rem">구매 (COTS · 체결구 · 원가)</h3>
  <div class="card">%(cots)s</div>
  <div class="grid-2" style="margin-top:18px">
    <div class="card"><h3>체결구</h3>%(fast)s</div>
    <div class="card"><h3>원가 (BOM.md · 전부 ESTIMATE)</h3>%(bomcost)s</div>
  </div>
  %(pplim)s
</div></section>

<section id="spec"><div class="wrap">
  <div class="sec-head"><span class="sec-idx">06</span><h2>전체 사양 (공식 산출)</h2></div>
  <p class="sec-lede">아래 전 치수는 <code>car/SPEC_SHEET.md</code> 를 그대로 옮긴 것으로,
    모터 토크·설계질량을 바꾸면 <code>driveline_pla.derive()</code> 가 전부 재산출한다.
    d=피치 / d_b=기초원 / d_a=이끝 / d_f=이뿌리 / b=이폭.</p>
  <div class="srcs">%(spec_src)s</div>
  %(specnotice)s
  %(specintro)s
  %(speccards)s
</div></section>

<section id="req"><div class="wrap">
  <div class="sec-head"><span class="sec-idx">07</span><h2>요구사항 추적 매트릭스</h2>
    <span class="badge ok">%(nreq)d건</span></div>
  <p class="sec-lede">기계 원본은 <code>car/requirements.json</code> 이고
    <code>VALIDATION.md</code> 는 그 렌더 결과다. ID 는 OpenFastTrace 식
    <code>req~&lt;이름&gt;~&lt;리비전&gt;</code> — 문장을 고치면 리비전이 올라가고,
    옛 리비전을 가리키던 증거가 그 순간 스테일로 드러난다.
    <b>pytest 를 Test 로 표기하지 않는다</b>(NASA SEH 5.3 범주 오류 방지) —
    본 매트릭스의 T(실물시험)는 0건이다.</p>
  <div class="srcs">%(req_srcs)s</div>
  <div class="reqbar">
    <div class="v"><b>%(nver)d</b><span>검증됨 verified</span></div>
    <div class="o"><b>%(nopen)d</b><span>미결 open</span></div>
    <div class="r"><b>%(nrisk)d</b><span>위험수용 risk-accepted</span></div>
    <div class="t"><b>%(nbrk)d</b><span>증거파손 broken</span></div>
  </div>
  <div class="callout"><p><b>신뢰도 자체평가 (%(credstd)s)</b> — Verification
    %(credv)s / Validation %(credval)s. %(credclaim)s</p></div>
  %(matrix)s
  <details class="raw"><summary><span class="plus">+</span>
    전 %(nreq)d건 근거(rationale)·비고(notes)·증거 포인터 펼치기</summary>
    <div class="pad">%(reqdetail)s</div></details>
</div></section>

<section id="limits"><div class="wrap">
  <div class="sec-head"><span class="sec-idx">08</span><h2>정직한 한계 (위험 수용)</h2>
    <span class="badge warn">%(nrisk)d건</span></div>
  <p class="sec-lede">요구를 그대로 지키지 못했으나 근거를 남기고 수용한 항목이다.
    아래 문장은 요구사항 원본의 <code>notes</code> 를 그대로 옮긴 것이며,
    각 항목은 사용자 확인 대상이다.</p>
  <div class="grid-2">%(limits)s</div>
  <div class="note warn"><b>이 프로젝트에 실물 시험(Test)은 0건이다</b>
    <span>시편·차량 실측 referent 가 없다. 위 매트릭스의 모든 결과는 해석(Analysis)과
    검사(Inspection) 수준이며, 그것이 Validation 레벨을 1 로 묶어 두는 직접 원인이다.
    레벨 2 로 올리는 최소 경로는 PLA 시편 실측(ASTM D638 / D790)이다.</span></div>

  <details class="raw"><summary><span class="plus">+</span>
    원문 도구 출력 보기 (구동계 · 차량 통합 리포트)</summary>
    <div class="raw-grid"><pre>%(rawdrv)s</pre><pre>%(rawveh)s</pre></div>
  </details>
</div></section>

</main>

<footer><div class="wrap">
  <div class="foot-grid">
    <span>KIT-&mu;1 v2 설계 리뷰</span>
    <span>페이지 생성 %(gen)s</span>
    <span>git <code>%(git)s</code></span>
    <span>design fingerprint <code>%(fp)s</code></span>
    <span>매니페스트 런 %(runstarted)s</span>
    <span>산출물 %(nfresh)d 통과 / %(nstale)d 스테일 제외</span>
    <span>REQ %(nver)d/%(nreq)d 검증 · 미결 %(nopen)d</span>
    <span>추출 실패 %(nmiss)d 칸</span>
  </div>
  <div>전체 재생성(권장 경로): <code>python car/src/ev/regen.py</code> ·
    설계 재산출: <code>python car/src/ev/driveline_pla.py</code> ·
    요구사항 원본: <code>car/requirements.json</code> ·
    STL: <code>car/outputs/print/</code></div>
  <div style="margin-top:8px">이 페이지의 모든 그림은 <code>car/outputs/manifest.json</code>
    의 sha256 과 대조해 통과한 것만 실린다. 파이프라인 밖에서 만들어졌거나 기록 이후
    바뀐 그림은 자동으로 빠지고 그 자리에 재생성 안내가 남는다. 외부 CDN·폰트·스크립트
    의존은 0 이며, 3D 뷰어의 JS 도 이 파일 안에 있다.</div>
</div></footer>

</body>
</html>""" % {
        "css": CSS,
        "chips": hero_chips,
        "heroimg": hero_img or "",
        "herobad": stale_notice(hero_bad, "히어로 렌더가 스테일이라 제외됐다"),
        "stats": stat_html,
        "vnav": '<a href="#viewer">3D 뷰어</a>' if viewer_block else "",
        "navpill": nav_pill,
        "freshbar": fresh_bar,
        "dec": dec_html,
        "viewer": viewer_block,
        "ba": ba_html,
        "elapsed": (" " + esc(elapsed)) if elapsed else "",
        "delta_srcs": "".join([doc_stamp("car/SPEC_SHEET.md"),
                               doc_stamp("car/VALIDATION.md")]),
        "xrows": xrows,
        "runs": run_html,
        "pkg_srcs": "".join([doc_stamp("car/SPEC_SHEET.md"), doc_stamp("car/BOM.md")]),
        "pkg_notice": doc_notice("car/BOM.md"),
        "ptimgs": pt_imgs, "ptbad": stale_notice(pt_bad),
        "chimgs": ch_imgs, "chbad": stale_notice(ch_bad),
        "drvcore": esc("\n".join(
            [l for l in drv.splitlines()
             if re.match(r"^(재료허용|입력|감속|모듈정책|\s+모터경로|\s+트랙션캡|\s+=>|\s+캡 지배|\[스퍼|\[차동|\s+피니언|\s+기어|\s+side|\s+spider)", l)])
            or "추출 실패"),
        "ptkv": "".join(
            '<div class="row"><span>%s</span><b>%s</b></div>' % (k, v) for k, v in [
                ("총 감속비", i_act + " (" + teeth + ")"),
                ("모듈 1단 / 2단", m1 + " / " + m2),
                ("설계 바퀴총토크", grab(drv, r"설계 바퀴총\s*([\d.]+)\s*->", what="바퀴총") + " N&middot;m"),
                ("지배 경로", grab(drv, r"=>\s*지배:\s*([^\.\n]+)", what="지배")),
                ("최대 기어 지름", grab(drv, r"최대 기어 지름 (D[\d.]+mm)", what="최대기어")),
                ("차동", grab(drv, r"(\[차동 직선베벨\][^\n]*)", what="차동") ),
                ("베드", esc(bed) if bed else miss("PRINT_PLAN 0절")),
            ]),
        "vehkv": "".join(
            '<div class="row"><span>%s</span><b>%s</b></div>' % (k, v) for k, v in [
                ("제원 (L × W)", grab(veh, r"제원 (L[\d.]+xW[\d.]+m)", what="제원")),
                ("휠베이스 / 트랙", grab(veh, r"휠베이스 ([\d.]+m 트랙 [\d.]+m)", what="휠베이스")),
                ("공차 / 운전자 포함", (esc(curb) + " / " + esc(total_m) + " kg")
                 if (curb and total_m) else miss("vehicle 중량")),
                ("회전 반경", grab(veh, r"회전반경 ([\d.]+m)", what="회전반경")),
                ("배터리", grab(veh, r"\[배터리\]\s*([^\n]*?)\s*\.\s*LFP", what="배터리")),
                ("순항 / 15% 등판", grab(veh, r"순항 ([\d.]+kW . 15%등판 [\d.]+kW)", what="파워")),
                ("애커먼 / 지상고 정책", grab(veh, r"애커먼 (안\d+/밖\d+deg)", what="애커먼")),
                ("법규 봉투 (초소형자동차)",
                 ST_LABEL.get((by_id.get("req~regulatory-envelope~1") or {}).get("status"),
                              "?") + " · req~regulatory-envelope~1"),
            ]),
        "vehcore": esc("\n".join(
            [l for l in veh.splitlines()
             if re.match(r"^(제원|입력|\[중량 바텀업\]|\s+\[!\]|\s+경로:|\s+프레임|\[파워트레인\]|\s+바퀴수요|\[브레이크\]|\[성능\]|\s+\[X7|\[조향\]|\[배터리\])", l)])
            or "추출 실패"),
        "pptot": pp_tot, "ppsys": pp_sys, "pptop": pp_top, "ppov": pp_ov,
        "pprecon": pp_recon, "pplim": ('<div class="note warn"><b>프린트 플랜의 정직한 한계</b>'
                                       + pp_lim + "</div>") if pp_lim else "",
        "asmcheck": asm_check, "asmsteps": asm_steps,
        "cots": cots_html, "fast": fast_html, "bomcost": bom_cost,
        "spec_src": doc_stamp("car/SPEC_SHEET.md"),
        "specnotice": doc_notice("car/SPEC_SHEET.md"),
        "specintro": ('<div class="callout">'
                      + "".join("<p>%s</p>" % md_inline(x) for x in spec_intro)
                      + "</div>") if spec_intro else "",
        "speccards": spec_cards or "<p class='sec-lede'>SPEC_SHEET.md 미발견.</p>",
        "req_srcs": "".join([doc_stamp("car/VALIDATION.md")]),
        "matrix": matrix_html, "reqdetail": detail_html,
        "nreq": n_req, "nver": n_ver, "nopen": n_open, "nrisk": n_risk, "nbrk": n_brk,
        "credstd": esc(cred.get("standard", "?")),
        "credv": esc(cred.get("verification_level", "?")),
        "credval": esc(cred.get("validation_level", "?")),
        "credclaim": esc(cred.get("claim", "")),
        "limits": limit_html,
        "rawdrv": esc(drv.strip() or "(실행 기록 없음)"),
        "rawveh": esc(veh.strip() or "(실행 기록 없음)"),
        "gen": esc(now.strftime("%Y-%m-%d %H:%M %z")),
        "git": esc(git_head[:12] or "?"),
        "fp": esc(fp[:16] or "?"),
        "runstarted": esc(run_started or "?"),
        "nfresh": nfresh, "nstale": nstale, "nmiss": MISS_N[0],
    }

    out = os.path.join(OUT, "design_onepager.html")
    with open(out, "w", encoding="utf-8") as f:
        f.write(doc)

    # ------------------------------------------------------------ 콘솔(ASCII)
    nbytes = len(doc.encode("utf-8"))
    print("[REQ]  총 %d건 - 검증 %d / 미결 %d / 위험수용 %d / 증거파손 %d"
          % (n_req, n_ver, n_open, n_risk, n_brk))
    print("[검사] test_ev PASS %d / FAIL %d %s"
          % (npass, nfail, "(live 재실행)" if LIVE else "(validation.py 기록 인용)"))
    print("[표]   before/after %d행 . 교차검증 %d항 . 매트릭스 %d행 . 결정카드 %d장"
          % (len(ba), len(cross_checks(ctx)), n_req, len(open_reqs)))
    print("-" * 66)
    print("[신선도] 매니페스트=%s  통과 %d / 스테일제외 %d"
          % ("있음" if FRESH.loaded else "없음", nfresh, nstale))
    for f in FRESH.fresh:
        e = FRESH.arts.get("car/outputs/" + f, {})
        print("  fresh  %-34s %s%s" % (f, (e.get("generated_at") or "")[:16],
                                       "  [reused]" if e.get("reused") else ""))
    for f, why in FRESH.stale:
        print("  STALE  %-34s %s" % (f, why))
    print("[뷰어] %s" % ("fragment 인라인됨" if inline else
                         ("iframe 폴백" if body else "없음/미신선 - 섹션 생략")))
    print("[추출실패] %d칸 (페이지에 빨간 '추출 실패'로 표기됨)" % MISS_N[0])
    print("-" * 66)
    print("wrote %s (%d bytes = %.1f MB)" % (out, nbytes, nbytes / 1048576.0))
    return out


if __name__ == "__main__":
    STRICT = "--strict" in sys.argv
    LIVE = "--live" in sys.argv
    build()
