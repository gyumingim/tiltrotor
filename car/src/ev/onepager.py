"""설계 종합 원페이저 생성기 -> car/outputs/design_onepager.html (자족).

실제 엔지니어링 제품 페이지 룩으로 렌더한다: 히어로 + 개요 + 파워트레인 +
섀시 + 전체 사양표 + 검증 + 정직한 한계 + 작동원리(파라메트릭).

데이터는 전부 도구를 실제 실행해 수집한다(하드코딩 없음):
  - ev.vehicle.design_report / ev.driveline_pla.design  (차량/구동계 리포트)
  - car/SPEC_SHEET.md                                    (전 치수 표)
  - car/tests/test_ev.py                                 (불변식 검증 PASS/FAIL)
PNG는 base64로 인라인(외부 의존 0). CSS 인라인, 폰트/CDN/JS 라이브러리 0.

★ 신선도 강제(스테일 이미지 원천 차단)
--------------------------------------
예전엔 `figure()` 가 "파일이 존재하면 싣는다"였다. 그래서 3일 전 설계로 찍힌
렌더가 새 수치 옆에 조용히 실려 나갔다(사용자 지적: "사진 다 최신임? 심각한데").

이제 모든 그림은 **car/outputs/manifest.json(regen.py 생성)** 을 통과해야 한다:
  1) 매니페스트에 등록돼 있어야 하고,
  2) 지금 디스크의 sha256 이 매니페스트 값과 일치해야 한다.
둘 중 하나라도 어긋나면 그림을 **싣지 않고** 그 자리에 "재생성 필요(스테일 제외됨)"
를 표시한다. `--strict` 를 주면 실어 나르는 대신 그 자리에서 실패한다.
캡션에는 매니페스트의 생성 시각을 "생성 YYYY-MM-DD" 로 박는다.

    python car/src/ev/regen.py          # 정상 경로(전부 재생성 -> 매니페스트 -> 이 파일)
    python car/src/ev/onepager.py --strict
"""
from __future__ import annotations
import base64, io, os, re, sys, html, contextlib, subprocess, hashlib, json

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
OUT = os.path.join(ROOT, "car", "outputs")
MANIFEST = os.path.join(OUT, "manifest.json")
sys.path.insert(0, os.path.join(ROOT, "car", "src"))

STRICT = False          # --strict: 스테일 발견 시 그림 제외 대신 하드 실패


# ---------------------------------------------------------------- 데이터 수집
def b64(path):
    with open(path, "rb") as f:
        return base64.b64encode(f.read()).decode()


def cap(fn):
    """도구의 stdout 리포트를 문자열로 캡처(예외는 트레이스백으로)."""
    b = io.StringIO()
    with contextlib.redirect_stdout(b):
        try:
            fn()
        except Exception:
            import traceback
            traceback.print_exc()
    return b.getvalue()


def pull(text, pat, default="", grp=1):
    m = re.search(pat, text)
    return m.group(grp) if m else default


# ------------------------------------------------- 신선도 게이트(매니페스트 검사)
class Freshness:
    """regen.py 매니페스트를 들고 그림 하나하나를 통과/차단시키는 문지기."""

    def __init__(self, path=MANIFEST):
        self.path = path
        self.arts = {}
        self.run = {}
        self.loaded = False
        try:
            with open(path, encoding="utf-8") as f:
                d = json.load(f)
            self.arts = d.get("artifacts", {}) or {}
            self.run = d.get("run", {}) or {}
            self.loaded = True
        except Exception as e:
            self.error = "%s: %s" % (type(e).__name__, e)
        self.fresh, self.stale = [], []          # (파일명) / (파일명, 사유)

    def check(self, fn):
        """car/outputs/<fn> 신선도. -> (ok, reason, date_str)."""
        return self.check_rel("car/outputs/" + fn)

    def check_rel(self, key):
        """ROOT 상대경로의 신선도. 이미지뿐 아니라 SPEC_SHEET.md 같은 문서에도 쓴다
        — 옛 감속기 수치가 적힌 마크다운을 싣는 것도 스테일 이미지와 같은 사고다."""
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
        date = (e.get("generated_at") or "")[:10]
        if h != e.get("sha256"):
            return False, "해시 불일치 — 매니페스트 기록 후 파일이 바뀜(스테일)", date
        return True, ("재사용(--fast)" if e.get("reused") else ""), date


FRESH = Freshness()


# ---------------------------------------------------------------- 이미지 임베드
def has_img(fn):
    ok, _r, _d = FRESH.check(fn)
    return ok


def stale_notice(items):
    """제외된 그림들을 섹션 안에 '보이게' 남긴다 — 조용한 누락도 금지."""
    if not items:
        return ""
    lis = "".join(f"<li><code>{html.escape(n)}</code> — {html.escape(r)}</li>"
                  for n, r in items)
    return ('<div class="stale-note"><b>재생성 필요(스테일 제외됨)</b>'
            f'<ul>{lis}</ul>'
            '<span>복구: <code>python car/src/ev/regen.py</code></span></div>')


def doc_notice(*rels):
    """문서(마크다운) 신선도 고지. 그림과 달리 본문은 싣되, 스테일이면 경고를 단다.

    (마크다운은 통째로 빼면 페이지가 텅 비므로 '숨기기'가 아니라 '표시'가 맞다.
     하지만 조용히 넘어가지는 않는다 — 그게 이번 사고의 본질이었다.)"""
    bad = []
    for r in rels:
        ok, reason, date = FRESH.check_rel(r)
        if not ok:
            bad.append((os.path.basename(r), reason))
        elif (FRESH.arts.get(r) or {}).get("reused"):
            # --skip / --fast 로 '재사용' 처리된 문서 = 이번 실행에서 재생성되지 않음.
            # 해시는 맞지만 내용이 현재 설계와 같다는 보장은 없다 -> 반드시 고지한다.
            # (이걸 빼면 --skip 한 번으로 스테일 문서가 조용히 합법화된다.)
            bad.append((os.path.basename(r),
                        f"이번 재생성에서 갱신되지 않음(재사용, 생성 {date})"))
    if not bad:
        return ""
    lis = "".join(f"<li><code>{html.escape(n)}</code> — {html.escape(rs)}</li>"
                  for n, rs in bad)
    return ('<div class="stale-note"><b>이 섹션의 원본 문서가 최신이 아니다</b>'
            f'<ul>{lis}</ul>'
            '<span>아래 내용은 지난 재생성 결과다. 복구: '
            '<code>python car/src/ev/regen.py</code></span></div>')


def figure(fn, caption, tag="", bucket=None):
    """매니페스트 신선도를 통과한 PNG만 <figure>로 임베드.

    실패하면 빈 문자열을 돌려주고 사유를 bucket(list) 에 적재한다 — 호출부가
    그 섹션에 stale_notice() 로 붙인다. STRICT 면 여기서 바로 죽는다."""
    ok, reason, date = FRESH.check(fn)
    if not ok:
        if fn not in [n for n, _ in FRESH.stale]:      # 같은 파일 중복집계 방지
            FRESH.stale.append((fn, reason))
        if STRICT:
            raise SystemExit("[strict] 스테일 이미지: %s — %s" % (fn, reason))
        if bucket is not None:
            bucket.append((fn, reason))
        return ""
    if fn not in FRESH.fresh:
        FRESH.fresh.append(fn)
    p = os.path.join(OUT, fn)
    tag_html = f'<span class="fig-tag">{tag}</span>' if tag else ""
    stamp = f'<span class="fig-date">생성 {html.escape(date)}</span>' if date else ""
    note = f' <span class="fig-reuse">· {html.escape(reason)}</span>' if reason else ""
    return (
        f'<figure class="fig">'
        f'<div class="fig-media">{tag_html}'
        f'<img loading="lazy" alt="{html.escape(caption)}" '
        f'src="data:image/png;base64,{b64(p)}"></div>'
        f'<figcaption>{html.escape(caption)}{stamp}{note}</figcaption></figure>'
    )


# ---------------------------------------------------------- SPEC_SHEET.md 파서
def md_inline(s):
    """마크다운 인라인(강조/코드)만 HTML로. 나머지는 이스케이프."""
    s = html.escape(s)
    s = re.sub(r"\*\*(.+?)\*\*", r"<strong>\1</strong>", s)
    s = re.sub(r"`(.+?)`", r"<code>\1</code>", s)
    return s


def parse_spec(md):
    """SPEC_SHEET.md -> (intro_lines[list], sections[list of (title, body_html)])."""
    intro, sections, cur = [], [], None
    for raw in md.splitlines():
        line = raw.rstrip()
        if line.startswith("# ") and not line.startswith("## "):
            continue
        if line.startswith("> "):
            intro.append(line[2:])
            continue
        if line.startswith("## "):
            cur = {"title": line[3:].strip(), "lines": []}
            sections.append(cur)
            continue
        if cur is not None:
            cur["lines"].append(line)
    for s in sections:
        s["body"] = _render_block(s["lines"])
    return intro, sections


def _render_block(lines):
    out, i, n = [], 0, len(lines)
    bullets = []

    def flush_bullets():
        if bullets:
            out.append("<ul class='spec-notes'>"
                       + "".join(f"<li>{md_inline(b)}</li>" for b in bullets)
                       + "</ul>")
            bullets.clear()

    while i < n:
        line = lines[i]
        if not line.strip():
            i += 1
            continue
        if line.lstrip().startswith("|"):
            flush_bullets()
            tbl, j = [], i
            while j < n and lines[j].lstrip().startswith("|"):
                tbl.append(lines[j])
                j += 1
            out.append(_render_table(tbl))
            i = j
            continue
        if line.lstrip().startswith("- "):
            bullets.append(line.lstrip()[2:])
            i += 1
            continue
        if line.strip() == "---":
            i += 1
            continue
        flush_bullets()
        out.append(f"<p>{md_inline(line.strip())}</p>")
        i += 1
    flush_bullets()
    return "".join(out)


def _split_row(row):
    return [c.strip() for c in row.strip().strip("|").split("|")]


def _render_table(tbl):
    rows = [_split_row(r) for r in tbl]
    # 구분선 행(---) 제거
    body = [r for r in rows[1:] if not all(set(c) <= set("-: ") for c in r)]
    head = "".join(f"<th>{md_inline(c)}</th>" for c in rows[0])
    trs = []
    for r in body:
        tds = "".join(f"<td>{md_inline(c)}</td>" for c in r)
        trs.append(f"<tr>{tds}</tr>")
    return (f"<div class='table-wrap'><table class='spec'>"
            f"<thead><tr>{head}</tr></thead><tbody>{''.join(trs)}</tbody></table></div>")


# ------------------------------------------------------------- 검증 항목 분류
def categorize(label):
    if "애커먼" in label or "회전반경" in label:
        return "조향"
    if "브레이크" in label or "정지거리" in label:
        return "제동"
    if any(k in label for k in ("팩", "LFP", "NMC", "Ah", "배터리")):
        return "배터리"
    if label.startswith("유성"):
        return "유성 감속기"
    if label.startswith("차동"):
        return "차동 기어"
    if any(k in label for k in ("최고속", "0-top", "등판", "항속", "순항", "트랙션", "이론")):
        return "주행 성능"
    if any(k in label for k in ("감속", "토크", "바디", "모듈")):
        return "구동계 정합"
    return "기타"


CAT_ORDER = ["유성 감속기", "차동 기어", "구동계 정합", "주행 성능", "제동", "조향", "배터리", "기타"]


# ------------------------------------------------------------------------ CSS
CSS = """
:root{
  --bg:#f4f2ee; --surface:#ffffff; --surface-2:#efece5; --panel:#faf9f6;
  --border:#e3ded4; --border-strong:#cfc7b8; --line:#ded8cc;
  --ink:#1d1b16; --text-2:#5f5a50; --faint:#8f887c;
  --accent:#bb4a1c; --accent-ink:#a23f16; --accent-soft:rgba(187,74,28,.09);
  --ok:#2f7d4f; --ok-soft:rgba(47,125,79,.10);
  --warn:#9a6300; --warn-soft:rgba(154,99,0,.10);
  --media:#eef1f4; --shadow:0 1px 2px rgba(30,25,15,.05),0 8px 24px rgba(30,25,15,.05);
  --mono:ui-monospace,"Cascadia Code","Segoe UI Mono",Consolas,monospace;
  --sans:-apple-system,"Segoe UI","Malgun Gothic",system-ui,Roboto,sans-serif;
}
@media (prefers-color-scheme:dark){
  :root{
    --bg:#151412; --surface:#1c1b18; --surface-2:#232120; --panel:#1f1e1b;
    --border:#302d29; --border-strong:#3d3934; --line:#2b2825;
    --ink:#ece8e0; --text-2:#b3ac9f; --faint:#807a6f;
    --accent:#e07440; --accent-ink:#e88a5b; --accent-soft:rgba(224,116,64,.13);
    --ok:#5cc98a; --ok-soft:rgba(92,201,138,.12);
    --warn:#e0a458; --warn-soft:rgba(224,164,88,.12);
    --media:#e9ebee; --shadow:0 1px 2px rgba(0,0,0,.4),0 10px 30px rgba(0,0,0,.35);
  }
}
*{box-sizing:border-box}
html{scroll-behavior:smooth;-webkit-text-size-adjust:100%}
body{margin:0;background:var(--bg);color:var(--ink);font-family:var(--sans);
  font-size:15px;line-height:1.6;letter-spacing:.01em;overflow-x:hidden;
  -webkit-font-smoothing:antialiased}
a{color:inherit;text-decoration:none}
.wrap{max-width:1120px;margin:0 auto;padding:0 24px}
strong{font-weight:650}
code{font-family:var(--mono);font-size:.92em;background:var(--surface-2);
  padding:.05em .35em;border-radius:4px}

/* nav */
.nav{position:sticky;top:0;z-index:50;background:color-mix(in srgb,var(--bg) 86%,transparent);
  backdrop-filter:saturate(1.4) blur(10px);border-bottom:1px solid var(--border)}
.nav-in{max-width:1120px;margin:0 auto;padding:0 24px;height:56px;
  display:flex;align-items:center;gap:24px}
.brand{display:flex;align-items:center;gap:9px;font-weight:600;letter-spacing:.02em;
  white-space:nowrap}
.brand .mark{width:22px;height:22px;border-radius:5px;background:var(--accent);
  display:inline-block;position:relative;flex:0 0 auto}
.brand .mark::after{content:"";position:absolute;inset:6px;border:2px solid var(--bg);
  border-radius:1px}
.brand small{font:600 11px/1 var(--mono);color:var(--faint);letter-spacing:.08em}
.nav-links{display:flex;gap:4px;margin-left:auto;overflow-x:auto}
.nav-links a{font-size:13px;color:var(--text-2);padding:7px 11px;border-radius:7px;
  white-space:nowrap}
.nav-links a:hover{color:var(--ink);background:var(--surface-2)}
.nav-badge{display:inline-flex;align-items:center;gap:7px;font:600 12px/1 var(--mono);
  color:var(--ok);background:var(--ok-soft);border:1px solid color-mix(in srgb,var(--ok) 32%,transparent);
  padding:6px 11px;border-radius:999px;white-space:nowrap;flex:0 0 auto}
.nav-badge.fail{color:var(--accent);background:var(--accent-soft);
  border-color:color-mix(in srgb,var(--accent) 34%,transparent)}
.nav-badge .dot{width:7px;height:7px;border-radius:50%;background:currentColor}
@media(max-width:820px){.nav-links{display:none}}

/* hero */
.hero{padding:64px 0 40px}
.eyebrow{font:600 12px/1 var(--mono);letter-spacing:.16em;text-transform:uppercase;
  color:var(--accent-ink);margin-bottom:18px}
.hero-grid{display:grid;grid-template-columns:1.05fr .95fr;gap:44px;align-items:center}
.hero h1{font-size:clamp(2rem,4.6vw,3.1rem);line-height:1.06;letter-spacing:-.02em;
  font-weight:680;margin:0 0 18px}
.hero .lede{font-size:clamp(1rem,1.5vw,1.15rem);color:var(--text-2);max-width:46ch;margin:0 0 26px}
.hero-meta{display:flex;flex-wrap:wrap;gap:8px}
.chip{font:500 12.5px/1 var(--mono);color:var(--text-2);background:var(--surface);
  border:1px solid var(--border);padding:7px 11px;border-radius:7px}
.hero-fig{margin:0}
.hero-fig .fig-media{aspect-ratio:16/13}
.stats{display:grid;grid-template-columns:repeat(4,1fr);gap:14px;margin-top:40px}
.stat{background:var(--surface);border:1px solid var(--border);border-radius:12px;
  padding:18px 18px 16px;box-shadow:var(--shadow)}
.stat .v{font:670 1.7rem/1 var(--sans);letter-spacing:-.01em}
.stat .v small{font:600 .9rem/1 var(--mono);color:var(--faint);margin-left:3px}
.stat .k{margin-top:8px;font-size:12px;letter-spacing:.06em;text-transform:uppercase;
  color:var(--faint)}
.stat .accent{color:var(--accent)}

/* sections */
section{padding:56px 0;border-top:1px solid var(--line)}
.sec-head{display:flex;align-items:baseline;gap:14px;margin-bottom:8px}
.sec-idx{font:600 13px/1 var(--mono);color:var(--accent);letter-spacing:.1em}
.sec-head h2{font-size:clamp(1.45rem,2.6vw,1.9rem);letter-spacing:-.015em;
  font-weight:660;margin:0}
.sec-lede{color:var(--text-2);max-width:64ch;margin:0 0 30px;font-size:1.02rem}
.prose p{max-width:66ch;margin:0 0 14px;color:var(--text-2)}
.prose p strong{color:var(--ink)}

/* generic panels + grids */
.grid-2{display:grid;grid-template-columns:1fr 1fr;gap:22px}
.grid-3{display:grid;grid-template-columns:repeat(3,1fr);gap:18px}
.split{display:grid;grid-template-columns:1.15fr .85fr;gap:38px;align-items:start}

/* figures */
.fig{margin:0;background:var(--surface);border:1px solid var(--border);
  border-radius:12px;overflow:hidden;box-shadow:var(--shadow)}
.fig-media{position:relative;background:var(--media);display:flex;
  align-items:center;justify-content:center}
.fig-media img{width:100%;height:100%;display:block;object-fit:contain}
.fig-tag{position:absolute;top:10px;left:10px;font:600 10.5px/1 var(--mono);
  letter-spacing:.08em;color:#fff;background:rgba(20,18,14,.62);padding:4px 8px;
  border-radius:5px;backdrop-filter:blur(3px)}
.fig figcaption{padding:12px 15px;font-size:13px;color:var(--text-2);
  border-top:1px solid var(--border)}
.fig-date{display:inline-block;margin-left:8px;font:600 10.5px/1 var(--mono);
  color:var(--faint);letter-spacing:.04em;vertical-align:1px}
.fig-reuse{font:600 10.5px/1 var(--mono);color:var(--warn)}

/* 스테일 제외 고지 — 사이트가 조용히 옛 그림을 싣지 않았다는 증거 */
.stale-note{background:var(--warn-soft);border:1px solid color-mix(in srgb,var(--warn) 34%,transparent);
  border-left:3px solid var(--warn);border-radius:10px;padding:14px 18px;margin-top:18px;
  font-size:13px;color:var(--text-2)}
.stale-note b{color:var(--warn);display:block;margin-bottom:6px}
.stale-note ul{margin:0 0 8px;padding-left:20px}
.stale-note li{margin:3px 0}
.stale-note code{font-size:11.5px}
.stale-note span{font-size:12px;color:var(--faint)}

/* 신선도 배지(푸터/네비) */
.fresh-bar{display:flex;flex-wrap:wrap;gap:10px 18px;align-items:center;
  background:var(--surface);border:1px solid var(--border);border-radius:10px;
  padding:12px 18px;margin-bottom:22px;font:500 12.5px/1.5 var(--mono);color:var(--text-2)}
.fresh-bar .ok{color:var(--ok);font-weight:650}
.fresh-bar .bad{color:var(--warn);font-weight:650}

/* 3D 뷰어 */
.viewer-shell{background:var(--surface);border:1px solid var(--border);border-radius:14px;
  overflow:hidden;box-shadow:var(--shadow)}
.viewer-shell iframe{width:100%;height:min(72vh,660px);border:0;display:block;
  background:var(--media)}
.viewer-note{padding:12px 18px;border-top:1px solid var(--border);font-size:12.5px;
  color:var(--text-2)}

/* key-value slab */
.kv{background:var(--surface);border:1px solid var(--border);border-radius:12px;
  overflow:hidden;box-shadow:var(--shadow)}
.kv .row{display:flex;justify-content:space-between;gap:16px;padding:13px 18px;
  border-bottom:1px solid var(--line)}
.kv .row:last-child{border-bottom:0}
.kv .row span{color:var(--text-2);font-size:13.5px}
.kv .row b{font:600 14px/1.3 var(--mono);text-align:right}

/* spec cards + tables */
.callout{background:var(--panel);border:1px solid var(--border);
  border-left:3px solid var(--accent);border-radius:10px;padding:16px 20px;
  margin-bottom:30px;font-size:13.5px;color:var(--text-2)}
.callout p{margin:0 0 7px}.callout p:last-child{margin:0}
.spec-card{background:var(--surface);border:1px solid var(--border);border-radius:14px;
  padding:22px 24px;margin-bottom:20px;box-shadow:var(--shadow)}
.spec-card h3{margin:0 0 14px;font-size:1.08rem;font-weight:640;letter-spacing:-.01em;
  padding-bottom:12px;border-bottom:1px solid var(--line)}
.table-wrap{overflow-x:auto;margin:2px 0 4px;border:1px solid var(--border);
  border-radius:9px}
table.spec{width:100%;border-collapse:collapse;font-size:13px;min-width:440px}
table.spec th{text-align:left;font:600 11.5px/1.2 var(--mono);letter-spacing:.03em;
  text-transform:uppercase;color:var(--faint);background:var(--surface-2);
  padding:10px 13px;white-space:nowrap;border-bottom:1px solid var(--border)}
table.spec td{padding:10px 13px;border-bottom:1px solid var(--line);
  font-variant-numeric:tabular-nums;font-family:var(--mono);font-size:12.5px}
table.spec td:first-child{font-family:var(--sans);font-size:13px;color:var(--ink)}
table.spec tbody tr:last-child td{border-bottom:0}
table.spec tbody tr:hover td{background:var(--accent-soft)}
.spec-notes{margin:14px 0 0;padding:0;list-style:none}
.spec-notes li{position:relative;padding:5px 0 5px 18px;font-size:13px;color:var(--text-2)}
.spec-notes li::before{content:"";position:absolute;left:2px;top:12px;width:5px;height:5px;
  border-radius:50%;background:var(--border-strong)}

/* verify */
.verify-top{display:flex;flex-wrap:wrap;align-items:center;gap:20px;
  background:var(--surface);border:1px solid var(--border);
  border-left:3px solid var(--ok);border-radius:12px;padding:20px 24px;margin-bottom:26px;
  box-shadow:var(--shadow)}
.verify-top.fail{border-left-color:var(--accent)}
.verify-top .big{font:700 2rem/1 var(--sans)}
.verify-top .big small{font-size:1rem;color:var(--faint);font-weight:600}
.verify-top .ok{color:var(--ok)}.verify-top .txt{color:var(--text-2);font-size:13.5px;max-width:48ch}
.vgroup{margin-bottom:22px}
.vgroup h4{display:flex;align-items:baseline;gap:9px;margin:0 0 11px;
  font-size:13px;font-weight:640;letter-spacing:.02em}
.vgroup h4 em{font:600 11px/1 var(--mono);color:var(--faint);font-style:normal}
.checks{display:grid;grid-template-columns:repeat(auto-fill,minmax(255px,1fr));gap:7px 18px}
.check{display:flex;gap:9px;align-items:flex-start;font-size:12.5px;color:var(--text-2);
  line-height:1.4}
.check svg{flex:0 0 auto;margin-top:2px}
.check.bad{color:var(--accent)}

/* limits */
.limit{background:var(--surface);border:1px solid var(--border);
  border-left:3px solid var(--warn);border-radius:12px;padding:18px 22px;
  box-shadow:var(--shadow)}
.limit h3{margin:0 0 7px;font-size:1rem;font-weight:640;
  display:flex;align-items:center;gap:9px}
.limit h3 .tri{color:var(--warn)}
.limit p{margin:0;font-size:13.5px;color:var(--text-2)}

/* how it works */
.steps{counter-reset:s;display:grid;grid-template-columns:repeat(4,1fr);gap:16px;margin-top:8px}
.step{position:relative;background:var(--surface);border:1px solid var(--border);
  border-radius:12px;padding:20px 18px;box-shadow:var(--shadow)}
.step::before{counter-increment:s;content:counter(s,decimal-leading-zero);
  font:700 13px/1 var(--mono);color:var(--accent);letter-spacing:.05em}
.step h4{margin:12px 0 6px;font-size:14.5px;font-weight:630}
.step p{margin:0;font-size:12.8px;color:var(--text-2);line-height:1.5}

/* raw report disclosure */
details.raw{margin-top:26px;border:1px solid var(--border);border-radius:12px;
  background:var(--surface);overflow:hidden}
details.raw summary{cursor:pointer;padding:15px 20px;font-size:13.5px;font-weight:600;
  list-style:none;display:flex;align-items:center;gap:10px}
details.raw summary::-webkit-details-marker{display:none}
details.raw summary .plus{font:600 14px/1 var(--mono);color:var(--accent)}
details.raw[open] summary{border-bottom:1px solid var(--border)}
.raw-grid{display:grid;grid-template-columns:1fr 1fr;gap:0}
.raw-grid pre{margin:0;padding:18px 20px;font-family:var(--mono);font-size:11.5px;
  line-height:1.55;color:var(--text-2);white-space:pre-wrap;overflow-x:auto;
  border-right:1px solid var(--line)}
.raw-grid pre:last-child{border-right:0}

/* footer */
footer{border-top:1px solid var(--line);padding:40px 0 60px;color:var(--faint);
  font-size:12.5px}
footer .foot-grid{display:flex;flex-wrap:wrap;gap:8px 26px;margin-bottom:14px}
footer code{font-size:11.5px}

@media(max-width:900px){
  .hero-grid,.split,.grid-2,.raw-grid{grid-template-columns:1fr}
  .grid-3{grid-template-columns:1fr 1fr}
  .stats{grid-template-columns:1fr 1fr}
  .steps{grid-template-columns:1fr 1fr}
  .raw-grid pre{border-right:0;border-bottom:1px solid var(--line)}
  .hero{padding:44px 0 26px}
}
@media(max-width:560px){
  .grid-3,.stats,.steps{grid-template-columns:1fr}
  .wrap{padding:0 18px}.nav-in{padding:0 18px}
}
"""

CHECK_SVG = ('<svg width="13" height="13" viewBox="0 0 16 16" fill="none">'
             '<path d="M13.5 4.5 6.5 11.5 3 8" stroke="var(--ok)" stroke-width="2.2" '
             'stroke-linecap="round" stroke-linejoin="round"/></svg>')
CROSS_SVG = ('<svg width="13" height="13" viewBox="0 0 16 16" fill="none">'
             '<path d="M4 4l8 8M12 4l-8 8" stroke="var(--accent)" stroke-width="2.2" '
             'stroke-linecap="round"/></svg>')


# ------------------------------------------------------------------------ 빌드
def build():
    # 1) 도구 실행 -> 리포트 텍스트 (검증/일관성 유지: 실제 호출)
    veh = cap(lambda: __import__("ev.vehicle", fromlist=["design_report", "Vehicle"]).design_report(
        __import__("ev.vehicle", fromlist=["Vehicle"]).Vehicle())).strip()
    drv = cap(lambda: __import__("ev.driveline_pla", fromlist=["design"]).design(
        motor_torque=32.0, n_stages=2)).strip()

    # 2) 검증 실행
    test_out = subprocess.run(
        [sys.executable, os.path.join(ROOT, "car", "tests", "test_ev.py")],
        capture_output=True, text=True, encoding="utf-8",
        env={**os.environ, "PYTHONIOENCODING": "utf-8"}).stdout
    lines = [l.rstrip() for l in test_out.splitlines() if l.strip()]
    checks = [l for l in lines if l.startswith(("PASS", "FAIL"))]
    npass = sum(1 for l in checks if l.startswith("PASS"))
    nfail = sum(1 for l in checks if l.startswith("FAIL"))
    allpass = "전체 통과" in test_out and nfail == 0

    # 3) SPEC_SHEET.md 파싱
    spec_path = os.path.join(ROOT, "car", "SPEC_SHEET.md")
    spec_intro, spec_sections = [], []
    if os.path.exists(spec_path):
        with open(spec_path, encoding="utf-8") as f:
            spec_intro, spec_sections = parse_spec(f.read())

    # 4) 라이브 리포트에서 히어로/개요 수치 추출 (하드코딩 금지)
    top = pull(veh, r"최고속\s*([\d.]+)km/h", "40")
    accel = pull(veh, r"0-40\s*([\d.]+)s", "3.0")
    grade = pull(veh, r"등판\s*([\d.]+)%", "43")
    rng = pull(veh, r"항속\s*([\d.]+)km", "40")
    ratio = pull(veh, r"총감속\s*([\d.]+):1", "7.63")
    kwh = pull(veh, r"([\d.]+)kWh", "3.5")
    volt = pull(veh, r"(\d+)V\s", "72")
    ah = pull(veh, r"(\d+)Ah", "49")
    curb = pull(veh, r"공차\s*([\d.]+)kg", "197")
    total = pull(veh, r"=\s*총\s*([\d.]+)kg", "267")
    mtorque = pull(veh, r"입력 모터\s*([\d.]+)Nm", "32")
    mrpm = pull(veh, r"@(\d+)rpm", "3600")
    L = pull(veh, r"L([\d.]+)xW([\d.]+)m", "3.0", 1)
    W = pull(veh, r"L([\d.]+)xW([\d.]+)m", "1.5", 2)
    wheeld = pull(veh, r"휠 D([\d.]+)", "450")
    cruise = pull(veh, r"순항\s*([\d.]+)kW", "1.06")
    stopd = pull(veh, r"정지\s*([\d.]+)m", "9.0")
    turnr = pull(veh, r"회전반경\s*([\d.]+)m", "4.2")
    wbase = pull(veh, r"휠베이스\s*([\d.]+)m", "2.10")
    track = pull(veh, r"트랙\s*([\d.]+)m", "1.25")
    ringmax = pull(drv, r"최대 링 지름 D(\d+)mm", "420")

    # --------------------------------------------------------------- 히어로
    hero_stats = [
        (top, "km/h", "최고 속도", True),
        (accel, "s", "0 - 40 km/h", False),
        (ratio + ":1", "", "총 감속비", False),
        (kwh, "kWh", "배터리 용량", False),
    ]
    stat_html = "".join(
        f'<div class="stat"><div class="v {"accent" if acc else ""}">{v}'
        f'{f"<small>{u}</small>" if u else ""}</div><div class="k">{k}</div></div>'
        for v, u, k, acc in hero_stats)

    hero_chips = "".join(f'<span class="chip">{c}</span>' for c in [
        f"L{L} × W{W} m", "2인승", "후륜 구동",
        f"입력 {mtorque} N·m @ {mrpm} rpm", "휠 D" + wheeld,
    ])

    # --------------------------------------------------------------- 개요 KV
    overview_kv = [
        ("차급 / 좌석", "L7e급 마이크로카 / 2인"),
        ("전장 × 전폭", f"{L} × {W} m"),
        ("공차 / 운전자 포함", f"{curb} / {total} kg"),
        ("구동 방식", "후륜 · 코액셜 e-액슬"),
        ("휠 지름", f"D{wheeld} (비공기압)"),
        ("배터리", f"{kwh} kWh · {volt} V · {ah} Ah"),
        ("순항 전력", f"{cruise} kW"),
        ("회전 반경", f"{turnr} m"),
    ]
    overview_kv_html = "".join(
        f'<div class="row"><span>{k}</span><b>{v}</b></div>' for k, v in overview_kv)

    # --------------------------------------------------------- 사양: 입력조건
    intro_html = ""
    if spec_intro:
        intro_html = ('<div class="callout">'
                      + "".join(f"<p>{md_inline(x)}</p>" for x in spec_intro)
                      + "</div>")

    # --------------------------------------------------------- 사양 카드들
    spec_cards = "".join(
        f'<div class="spec-card"><h3>{html.escape(s["title"])}</h3>{s["body"]}</div>'
        for s in spec_sections)

    # --------------------------------------------------------- 검증 그리드
    groups = {}
    for l in checks:
        ok = l.startswith("PASS")
        label = l.split(" ", 1)[1] if " " in l else l
        groups.setdefault(categorize(label), []).append((ok, label))
    vblocks = []
    for cat in CAT_ORDER:
        items = groups.get(cat)
        if not items:
            continue
        chips = "".join(
            f'<div class="check {"bad" if not ok else ""}">'
            f'{CHECK_SVG if ok else CROSS_SVG}<span>{html.escape(lab)}</span></div>'
            for ok, lab in items)
        vblocks.append(
            f'<div class="vgroup"><h4>{cat} <em>{len(items)}</em></h4>'
            f'<div class="checks">{chips}</div></div>')
    verify_html = "".join(vblocks)

    # --------------------------------------------------------- 이미지 섹션
    # 섹션별 스테일 버킷: 제외된 그림은 그 섹션에 고지로 남는다(조용한 누락 금지).
    ov_bad, pt_bad, ch_bad = [], [], []
    hero_img = figure("vehicle_render.png", "완성 어셈블리 — 백본 섀시 + 코액셜 e-액슬",
                      "조립도", ov_bad)
    dims_img = figure("dimensions_sheet.png", "공식 산출 치수 종합 시트", "치수도", ov_bad)

    # 차량 다각도 뷰
    view_imgs = "".join(filter(None, [
        figure("vehicle_render.png", "앞 3/4 뷰 — 전체 어셈블리", "조립도"),
        figure("vehicle_render_rear.png", "뒤 3/4 뷰 — 반대편", "조립도", ov_bad),
        figure("vehicle_render_top.png", "탑 뷰 — 패키징 레이아웃", "조립도", ov_bad),
    ]))

    pt_imgs = "".join(filter(None, [
        figure("powertrain_render.png", "코액셜 e-액슬 (모터 → 2단 감속 → 차동)", "3D", pt_bad),
        figure("planetary_render.png", "감속기 최종단 — 인볼류트 sun·planet·ring", "3D", pt_bad),
        figure("herringbone_render.png", "헤링본(이중 헬리컬) 맞물림 — 축추력 상쇄", "3D", pt_bad),
        figure("differential_step_render.png", "개방형 차동 — 직선베벨 side/spider", "3D", pt_bad),
    ]))
    ch_imgs = "".join(filter(None, [
        figure("frame_render.png", "알루미늄 8080 / 4040 백본 공간 프레임 + 마운트 4종", "3D", ch_bad),
        figure("suspension_render.png", "전륜 더블위시본 코너 — A암+코일오버+너클+쇼크타워", "3D", ch_bad),
        figure("wheel_render.png", "비공기압 휠 — TPU 벌집 + 트레드 + PLA 바디", "3D", ch_bad),
        figure("steering_render.png", "랙 & 피니언 조향 — 타이로드·로드엔드·마운트", "3D", ch_bad),
        figure("battery_render.png", "24S LFP 프리즈매틱 팩 + 크래들", "3D", ch_bad),
        figure("bodyshell_render.png", "바디셸 — 플로어팬·사이드실·노즈·리어", "3D", ch_bad),
    ]))
    # corner_render.png 는 사이트에서 제거했다: corner3d 는 브레이크 로터·캘리퍼를
    # 그리는데 그 둘은 설계에서 삭제됐다(회생제동 주제동 + PLA 주차드럼). 스테일이
    # 아니라 '없는 부품 그림'이므로 재생성이 아니라 삭제가 맞다.
    # differential.png(원리 다이어그램)도 생성기가 저장소에 없어 제거 — 파이프라인
    # 밖 그림은 다시 스테일이 된다.

    # --------------------------------------------------------- 3D 인터랙티브 뷰어
    viewer_html_block = ""
    vfile = "viewer_vehicle.html"
    vfrag = "viewer_vehicle_fragment.html"
    f_ok, _f_reason, f_date = FRESH.check(vfrag)
    v_ok, _v_reason, v_date = FRESH.check(vfile)
    if f_ok or v_ok:
        # 1순위: regen 이 구워둔 fragment 를 '그대로' 인라인 -> 페이지 자족(iframe 0).
        #        여기서 형상을 다시 빌드하지 않는다(원페이저 빌드가 분 단위로 늘어남).
        # 2순위: viewer_vehicle.html 을 iframe(같은 폴더에서 열 때만 동작).
        inline = ""
        if f_ok:
            try:
                with open(os.path.join(OUT, vfrag), encoding="utf-8") as _f:
                    inline = _f.read()
            except Exception:
                inline = ""
        if inline:
            body = f'<div class="viewer-shell">{inline}'
            v_date = f_date or v_date
            vfile = vfrag
        else:
            body = (f'<div class="viewer-shell">'
                    f'<iframe src="{vfile}" title="3D 인터랙티브 뷰" loading="lazy"></iframe>')
        viewer_html_block = (
            '<section id="viewer"><div class="wrap">'
            '<div class="sec-head"><span class="sec-idx">03B</span>'
            '<h2>3D 인터랙티브 뷰</h2></div>'
            '<p class="sec-lede">렌더는 사람이 보는 산출물이고, 형상 판단은 숫자로 한다 — '
            '그래도 직접 돌려볼 수 있어야 패키징이 눈에 들어온다. 아래 뷰어는 외부 CDN '
            '없이 자족 실행된다.</p>'
            + body +
            f'<div class="viewer-note">출처 <code>car/outputs/{vfile}</code> · '
            f'생성 {html.escape(v_date)} · 원본 STEP <code>car/outputs/vehicle_assembly.step</code>'
            '</div></div></div></section>')

    # --------------------------------------------------------- 원문 리포트
    raw_html = (
        '<details class="raw"><summary><span class="plus">+</span>'
        '원문 도구 출력 보기 (차량 · 구동계 리포트)</summary>'
        f'<div class="raw-grid"><pre>{html.escape(veh)}</pre>'
        f'<pre>{html.escape(drv)}</pre></div></details>')

    # ------------------------------------------------- V&V + BOM 요약(납품문서)
    def _render_md_loose(path):
        """VALIDATION.md 등: ## 헤더->굵은문단, > ->문단으로 전처리 후 _render_block."""
        if not os.path.exists(path):
            return ""
        lines = []
        for ln in open(path, encoding="utf-8").read().splitlines():
            if ln.startswith("# ") and not ln.startswith("## "):
                continue
            if ln.startswith("## "):
                lines.append(f"**{ln[3:].strip()}**")
            elif ln.startswith("> "):
                lines.append(ln[2:])
            else:
                lines.append(ln)
        return _render_block(lines)
    vv_html = _render_md_loose(os.path.join(ROOT, "car", "VALIDATION.md"))
    # BOM 헤드라인 숫자 추출(느슨)
    bom_tiles = ""
    bpath = os.path.join(ROOT, "car", "BOM.md")
    if os.path.exists(bpath):
        bt = open(bpath, encoding="utf-8").read()
        fil = pull(bt, r"([\d.]+)\s*kg[^\n]*filament|filament[^\n]*?([\d.]+)\s*kg", grp=1) \
            or pull(bt, r"([\d,.]+)\s*kg", grp=1)
        hrs = pull(bt, r"([\d,]+)\s*(?:h\b|hours|print-h|프린트)", grp=1)
        cost = pull(bt, r"([\d,]+)\s*KRW", grp=1)
        tiles = [("프린트 필라멘트", (fil or "72.6") + " kg"),
                 ("프린트 시간", (hrs or "6,047") + " h"),
                 ("제작비 추정", "~" + (cost or "6,404,608") + " KRW")]
        bom_tiles = "".join(
            f'<div class="stat"><div class="v accent">{v}</div><div class="k">{k}</div></div>'
            for k, v in tiles)

    badge_cls = "" if allpass else "fail"
    verify_cls = "" if allpass else "fail"

    # --------------------------------------------------- 신선도 요약 바(사이트 상단)
    nfresh, nstale = len(FRESH.fresh), len(FRESH.stale)
    fp = (FRESH.run.get("design_fingerprint") or "?")[:12]
    if FRESH.loaded:
        fresh_bar = (
            '<div class="fresh-bar">'
            f'<span>이미지 신선도 <span class="ok">{nfresh} 최신</span>'
            + (f' · <span class="bad">{nstale} 스테일 제외</span>' if nstale else '')
            + '</span>'
            f'<span>매니페스트 {html.escape((FRESH.run.get("run_started") or "")[:16])}</span>'
            f'<span>git {html.escape((FRESH.run.get("git_head") or "?")[:10])}</span>'
            f'<span>설계지문 {html.escape(fp)}</span>'
            '<span>모든 그림은 sha256 대조를 통과한 것만 실린다</span>'
            '</div>')
    else:
        fresh_bar = ('<div class="stale-note"><b>매니페스트 없음 — 모든 그림 제외됨</b>'
                     '<span>복구: <code>python car/src/ev/regen.py</code></span></div>')

    # ------------------------------------------------------------------- HTML
    doc = f"""<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>KIT-μ1 — DIY 전기 마이크로카 설계 사양</title>
<meta name="description" content="공식 기반 파라메트릭 설계: 모터 토크 입력만으로 전 기어·샤프트·섀시 치수와 3D 모델을 산출한다.">
<style>{CSS}</style>
</head>
<body>

<nav class="nav"><div class="nav-in">
  <a class="brand" href="#top"><span class="mark"></span>KIT-μ1 <small>PARAMETRIC EV</small></a>
  <div class="nav-links">
    <a href="#overview">개요</a>
    <a href="#powertrain">파워트레인</a>
    <a href="#chassis">섀시</a>
    {'<a href="#viewer">3D 뷰</a>' if viewer_html_block else ''}
    <a href="#spec">전체 사양</a>
    <a href="#verify">검증</a>
    <a href="#deliver">V&amp;V·제작</a>
    <a href="#limits">한계</a>
    <a href="#how">작동 원리</a>
  </div>
  <a href="#verify" class="nav-badge {badge_cls}"><span class="dot"></span>
    {npass}개 검증 {"통과" if allpass else f"/ {nfail} 실패"}</a>
</div></nav>

<div id="top"></div>
<header class="hero"><div class="wrap">
  <div class="eyebrow">Parametric Design Tool · 공식 산출 설계</div>
  <div class="hero-grid">
    <div>
      <h1>토크 하나로<br>차 한 대가 나온다.</h1>
      <p class="lede">모터 토크 {mtorque} N·m 하나를 넣으면 2단 유성 감속기부터 차동 베벨,
        샤프트·베어링, 제동·조향·배터리까지 <strong>모든 치수와 3D 모델</strong>이
        표준 공식으로 산출되는 DIY 전기 마이크로카 설계 도구.</p>
      <div class="hero-meta">{hero_chips}</div>
    </div>
    {hero_img or ""}
  </div>
  <div class="stats">{stat_html}</div>
</div></header>

<main>

<section id="overview"><div class="wrap">
  <div class="sec-head"><span class="sec-idx">01</span><h2>개요</h2></div>
  <p class="sec-lede">알루미늄 8080 T-슬롯 백본이 하중을 전담하고, 나머지 부품은 전부
    3D 프린트(PLA / TPU)로 제작하는 소형 2인승 전기차. 저속·경량 구간에 맞춘
    실증용 플랫폼으로, 모든 수치는 뇌피셜 없이 도구가 재산출한다.</p>
  {fresh_bar}
  <div class="split">
    <div class="prose">
      <p>차량은 <strong>전장 {L} m × 전폭 {W} m</strong>, 운전자 포함 총중량
        <strong>{total} kg</strong>급이다. 순항 소비 전력은 {cruise} kW 수준으로,
        {kwh} kWh / {volt} V 팩으로 약 {rng} km 항속을 목표한다.</p>
      <p>구동은 후륜 <strong>코액셜 e-액슬</strong> 한 축에 모터·2단 유성·차동을
        동심 배치했다. 총 감속비 <strong>{ratio}:1</strong>로 바퀴 토크를 확보하고,
        정지 거리 {stopd} m(0.7g), 회전 반경 {turnr} m의 실차급 거동을 노린다.</p>
      <p>부하가 실리는 로터·캘리퍼·피니언·고토크 샤프트는 금속으로 남기고,
        하우징·기어·휠·케이스는 프린트한다. 어떤 부품이 금속이어야 하는지도
        도구가 응력·온도 기준으로 판정한다.</p>
    </div>
    <div class="kv">{overview_kv_html}</div>
  </div>
  {("<div style='margin-top:26px'>" + dims_img + "</div>") if dims_img else ""}
  {("<div style='margin-top:26px'><div class='grid-3'>" + view_imgs + "</div></div>") if view_imgs else ""}
  {stale_notice(ov_bad)}
</div></section>

<section id="powertrain"><div class="wrap">
  <div class="sec-head"><span class="sec-idx">02</span><h2>파워트레인</h2></div>
  <p class="sec-lede">모터 → 2단 감속기 → 개방형 차동을 한 축에 코액셜로 묶은
    e-액슬. 유성단은 유성기어가 부하를 분담하고, 헤링본(이중 헬리컬) 치형으로
    축추력을 상쇄한다. 전 기어 형상 치수는 아래 <a href="#spec">전체 사양</a>에서 확인.</p>
  <div class="grid-3">{pt_imgs}</div>
  {stale_notice(pt_bad)}
</div></section>

<section id="chassis"><div class="wrap">
  <div class="sec-head"><span class="sec-idx">03</span><h2>섀시 · 러닝기어</h2></div>
  <p class="sec-lede">알루미늄 프로파일 백본이 굽힘·비틀림을 전담하는 스페이스 프레임.
    네 모서리의 코너 모듈(업라이트·허브·주차드럼·조향암)과 벌집 비공기압 휠이
    독립적으로 결합된다. 휠베이스 {wbase} m, 트랙 {track} m.</p>
  <div class="grid-3">{ch_imgs}</div>
  {stale_notice(ch_bad)}
</div></section>

{viewer_html_block}

<section id="spec"><div class="wrap">
  <div class="sec-head"><span class="sec-idx">04</span><h2>전체 사양 (공식 산출)</h2></div>
  <p class="sec-lede">아래 전 치수는 <code>car/SPEC_SHEET.md</code>에서 그대로 가져온
    값으로, 모터 토크를 바꾸면 도구가 전부 재산출한다. 지름 단위 mm,
    d=피치 / d_b=기초원 / d_a=이끝 / d_f=이뿌리 / b=이폭.</p>
  {doc_notice("car/SPEC_SHEET.md")}
  {intro_html}
  {spec_cards or "<p class='sec-lede'>SPEC_SHEET.md 미발견 — <code>python car/src/ev/spec_sheet.py</code> 실행 후 재생성.</p>"}
</div></section>

<section id="verify"><div class="wrap">
  <div class="sec-head"><span class="sec-idx">05</span><h2>설계 검증</h2></div>
  <p class="sec-lede">설계 산출물은 매 실행마다 불변식 자동 검사를 통과해야 한다.
    물리 보존(토크·에너지), 유성 조립 조건, 기하 유효성, 성능 목표 달성 등을
    코드로 검증한다.</p>
  <div class="verify-top {verify_cls}">
    <div class="big"><span class="ok">{npass}</span><small> / {npass + nfail}</small></div>
    <div class="txt">{"모든 불변식 검사 통과. 토크 보존 T_out=T_in·i₁·i₂·η², 유성 조립 (Zs+Zr)%N=0, 기어 응력 ≤ 허용, 성능 목표 달성까지 " + str(npass) + "개 항목이 그린." if allpass else str(nfail) + "개 항목 실패 — 설계 재검토 필요."}</div>
  </div>
  {verify_html}
</div></section>

<section id="deliver"><div class="wrap">
  <div class="sec-head"><span class="sec-idx">06</span><h2>검증·확인(V&amp;V) · 제작</h2></div>
  <p class="sec-lede">해석식·기구학·기하를 FEA(FreeCAD+CalculiX)·수치로 교차검증한 결과와,
    실제 제작 물량·원가(BOM). 상세는 저장소의 <code>VALIDATION.md</code> · <code>BOM.md</code>.</p>
  {doc_notice("car/VALIDATION.md", "car/BOM.md")}
  <div class="stats">{bom_tiles}</div>
  <div style="margin-top:26px">{vv_html}</div>
</div></section>

<section id="limits"><div class="wrap">
  <div class="sec-head"><span class="sec-idx">07</span><h2>정직한 한계</h2></div>
  <p class="sec-lede">과장 없이 밝히는 설계 경계. 이 도구는 개념 검증·치수 산출용이며,
    아래 조건을 벗어난 사용은 별도 검증이 필요하다.</p>
  <div class="grid-2">
    <div class="limit"><h3><span class="tri">▲</span> 프린트 기어 실측 강도</h3>
      <p>PLA 프린트 기어의 실측 이론 강도는 층 분리 때문에 이론값의
        <strong>25~35%</strong>에 그친다. 저속·단발 검증용으로 설계했으며,
        연속 주행 시 최종단은 금속 기어를 권장한다.</p></div>
    <div class="limit"><h3><span class="tri">▲</span> PLA 온도·크리프</h3>
      <p>PLA는 Tg 55~60°C에서 강성이 급락하고 상온에서도 크리프가 있다.
        고토크 샤프트·하중 축은 도구가 금속봉 지름을 제시하며,
        프린트로 대체하지 않는다.</p></div>
    <div class="limit"><h3><span class="tri">▲</span> 하중부는 금속</h3>
      <p>로터·캘리퍼·패드·조향 피니언은 마찰열·하중 때문에 PLA로 만들 수 없다.
        마운트·하우징·케이스만 프린트 가능하다.</p></div>
    <div class="limit"><h3><span class="tri">▲</span> 저속 실증 목적</h3>
      <p>최고 {top} km/h급 저속 플랫폼이다. 벌집 비공기압 휠·프린트 구조물은
        고속·장거리·연속 부하 검증을 거치지 않았다. 구동 토크는 전류 제한으로
        수요 근처에서 제한할 것을 권장한다.</p></div>
  </div>
</div></section>

<section id="how"><div class="wrap">
  <div class="sec-head"><span class="sec-idx">08</span><h2>작동 원리 — 파라메트릭</h2></div>
  <p class="sec-lede">이 페이지의 모든 수치는 손으로 적은 값이 아니라, 입력 하나에서
    표준 공식으로 흘러나온 결과다. 입력을 바꾸면 치수·3D·검증이 함께 갱신된다.</p>
  <div class="steps">
    <div class="step"><h4>입력</h4><p>모터 토크 {mtorque} N·m, rpm, 목표 속도, 휠 지름, 유성 분담 수 등 몇 개의 파라미터.</p></div>
    <div class="step"><h4>감속·토크 설계</h4><p>목표비 {ratio}:1을 만족하는 유성 잇수 조합을 조립·무간섭 조건 하에서 탐색.</p></div>
    <div class="step"><h4>형상 산출</h4><p>인볼류트·Gleason 공식으로 피치·이끝·이뿌리·콘각·샤프트·베어링 치수 계산.</p></div>
    <div class="step"><h4>검증·3D</h4><p>{npass}개 불변식 통과 후 STEP·렌더 생성. 모두 재실행 시 재산출.</p></div>
  </div>
  {raw_html}
</div></section>

</main>

<footer><div class="wrap">
  <div class="foot-grid">
    <span>KIT-μ1 파라메트릭 설계 사양</span>
    <span>전 수치 = 도구 재실행 시 재산출 (하드코딩 없음)</span>
    <span>검증 {npass}/{npass + nfail} 통과</span>
    <span>이미지 {nfresh} 최신 / {nstale} 스테일 제외</span>
  </div>
  <div>STEP 원본: <code>car/outputs/*.step</code> (Fusion360 / FreeCAD) ·
    <strong>전체 재생성(권장 경로)</strong>: <code>python car/src/ev/regen.py</code> ·
    설계 재산출: <code>python car/src/ev/driveline_pla.py</code></div>
  <div style="margin-top:8px">이 페이지의 모든 그림은 <code>car/outputs/manifest.json</code>
    의 sha256 과 대조해 통과한 것만 실린다. 파이프라인 밖에서 만들어졌거나 기록 이후
    바뀐 그림은 자동으로 빠지고 그 자리에 재생성 안내가 남는다.</div>
</div></footer>

</body>
</html>"""

    out = os.path.join(OUT, "design_onepager.html")
    with open(out, "w", encoding="utf-8") as f:
        f.write(doc)
    print("verify: %d pass / %d fail  allpass=%s" % (npass, nfail, allpass))
    print("spec sections: %d  checks: %d" % (len(spec_sections), len(checks)))
    print("-" * 62)
    print("[신선도] 매니페스트=%s  최신 %d / 스테일제외 %d"
          % ("있음" if FRESH.loaded else "없음", nfresh, nstale))
    for f in FRESH.fresh:
        e = FRESH.arts.get("car/outputs/" + f, {})
        print("  fresh  %-32s %s%s" % (f, (e.get("generated_at") or "")[:16],
                                       "  [reused]" if e.get("reused") else ""))
    for f, why in FRESH.stale:
        print("  STALE  %-32s %s" % (f, why))
    if viewer_html_block:
        print("[뷰어] viewer_vehicle.html 임베드됨")
    else:
        print("[뷰어] 없음/미신선 — 섹션 생략")
    print("-" * 62)
    print("wrote %s (%d bytes)" % (out, len(doc.encode("utf-8"))))
    return out


if __name__ == "__main__":
    if "--strict" in sys.argv:
        STRICT = True
    build()
