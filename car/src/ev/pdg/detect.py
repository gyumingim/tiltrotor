"""registry 시드 후보 생성기. **게이트가 아니다** — 사람이 검토하는 큐다.

    python car/src/ev/pdg/detect.py                 # 두 탐지기 요약
    python car/src/ev/pdg/detect.py --pointing      # 레지스트리 후보만
    python car/src/ev/pdg/detect.py --quotes        # 산문 인용 불일치만

왜 자동 등재하지 않는가
-----------------------
"주석이 다른 모듈을 지목하는 수치상수"는 **등가클래스 후보**일 뿐 등가클래스가
아니다. `TIRE_RHO_TPU = 1.21e-3  # vehicle.DENSITY["tpu"] 와 동일` 은 진짜 중복이고,
`PIN_STEEL_TAU = 384.0  # 0.6 x 640` 은 아니다. 이 구분은 물리를 아는 사람이 해야
한다. 그래서 여기서는 **후보만** 뽑아 PDG.md 의 '레지스트리 후보' 절에 남기고,
registry.json 에는 사람이 손으로 옮긴다(자동 등재 금지).

두 탐지기
---------
- `comment_pointing()` : 수치 리터럴 상수인데 그 주석이 **다른 ev 모듈**을 지목한다
  -> 같은 물리량이 두 곳에 있을 확률이 높다.
- `prose_quotes()`     : 주석·문자열·독스트링이 `mod.SYM = 숫자` 를 **인용**한 곳과
  실제 정적값을 대조한다. 코드는 고쳤는데 산문이 옛 값을 계속 말하는, 이 저장소가
  반복적으로 만들어 온 결함(G7)이 여기서 잡힌다.
"""
from __future__ import annotations

import argparse
import io
import os
import re
import sys
import tokenize
from collections import namedtuple

try:
    from . import scan as _scan
except ImportError:                       # 단독 실행(python pdg/detect.py)
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import scan as _scan

ROOT, CAR, say = _scan.ROOT, _scan.CAR, _scan.say
SRC_DIR_DEFAULT = _scan.SRC_DIR_DEFAULT

Pointing = namedtuple("Pointing", "mod file line symbol value target comment")
Mismatch = namedtuple("Mismatch", "mod file line quoted_ref quoted actual kind text")

# 산문 인용 패턴: `mod.SYM = 0.35`, `frame3d.AL_YIELD=110`, `D.M_TOTAL_KG = 150`
_QUOTE_RE = re.compile(
    r"(?<![\w.])([A-Za-z_][A-Za-z0-9_]*)\.([A-Z][A-Z0-9_]{1,})\s*=\s*"
    r"(-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?)")

# 주석이 지목한 모듈 참조: `vehicle.DENSITY`, `differential3d.py`, `driveline_pla 기본`
_MODREF_RE = re.compile(r"(?<![\w.])([a-z_][a-z0-9_]{2,})(?=\.py\b|\.[A-Za-z_]|\b)")

# 상대오차 허용: 산문이 반올림해 적은 것(0.333 vs 1/3)을 결함으로 세지 않는다.
QUOTE_RTOL = 1e-3


def _comment_map(path):
    """(inline, own) 두 맵. line -> 주석 텍스트.

    tokenize 를 쓰므로 문자열 안의 '#' 를 주석으로 오인하지 않는다(정규식 줄스캔이면
    오탐이 났을 자리다). **inline(코드 뒤 주석)과 own(주석 전용 줄)을 분리**하는 게
    핵심이다 - 둘을 섞으면 `A = 1  # ...` 가 연달아 오는 구간에서 바로 위 상수의
    인라인 주석이 아래 상수의 '문맥'으로 새어 들어가 오탐이 쏟아진다."""
    inline, own = {}, {}
    try:
        with open(path, "rb") as f:
            for tok in tokenize.tokenize(f.readline):
                if tok.type != tokenize.COMMENT:
                    continue
                txt = tok.string.lstrip("#").strip()
                if not txt or set(txt) <= set("=-~*_ "):        # 구분선은 문맥이 아니다
                    continue
                if tok.line[:tok.start[1]].strip():             # 앞에 코드가 있다
                    inline[tok.start[0]] = txt
                else:
                    own[tok.start[0]] = txt
    except (OSError, tokenize.TokenError, IndentationError, SyntaxError):
        pass
    return inline, own


def _prose_spans(path):
    """(line, kind, text) — 주석과 문자열(독스트링 포함) 전부. 코드는 제외."""
    spans = []
    try:
        with open(path, "rb") as f:
            for tok in tokenize.tokenize(f.readline):
                if tok.type == tokenize.COMMENT:
                    spans.append((tok.start[0], "comment", tok.string))
                elif tok.type == tokenize.STRING:
                    spans.append((tok.start[0], "string", tok.string))
    except (OSError, tokenize.TokenError, IndentationError, SyntaxError):
        pass
    return spans


def _context_comment(cmaps, line):
    """대입 줄의 인라인 주석 + 바로 위에 붙은 **주석 전용** 블록(최대 4줄)."""
    inline, own = cmaps
    parts = []
    for up in range(line - 1, max(0, line - 5), -1):
        if up in own:
            parts.append(own[up])
        else:
            break
    parts.reverse()
    if line in inline:
        parts.append(inline[line])
    return " / ".join(parts)


def comment_pointing(src_dir=SRC_DIR_DEFAULT, g=None):
    """수치 상수인데 주석이 **다른 ev 모듈**을 지목하는 곳 -> 등가클래스 후보."""
    g = g or _scan.scan(src_dir)
    mods = set(g.modules)
    cmaps = {m: _comment_map(g.modules[m].path) for m in g.modules}
    hits = []
    for (m, n) in sorted(g.consts):
        c = g.consts[(m, n)]
        if not c.numeric:
            continue
        txt = _context_comment(cmaps.get(m, ({}, {})), c.line)
        if not txt:
            continue
        targets = sorted({t for t in _MODREF_RE.findall(txt)
                          if t in mods and t != m})
        if not targets:
            continue
        hits.append(Pointing(m, os.path.relpath(c and g.modules[m].path, ROOT)
                             .replace("\\", "/"), c.line, n, float(c.static_value),
                             ",".join(targets), txt[:110]))
    return hits


def prose_quotes(src_dir=SRC_DIR_DEFAULT, g=None):
    """주석·문자열이 인용한 `mod.SYM = 숫자` 를 정적값과 대조한다."""
    g = g or _scan.scan(src_dir)
    out = []
    for m in sorted(g.modules):
        mod = g.modules[m]
        alias = dict(mod.alias_mod)                      # D -> driveline_pla
        for line, kind, text in _prose_spans(mod.path):
            for base, sym, num in _QUOTE_RE.findall(text):
                tgt = base if base in g.modules else alias.get(base)
                if tgt is None:
                    continue
                ok, val, _why = g.value(tgt, sym)
                if not ok or val is None:
                    continue
                try:
                    q = float(num)
                except ValueError:
                    continue
                if q == val or (val and abs(q - val) <= QUOTE_RTOL * abs(val)):
                    continue
                out.append(Mismatch(
                    m, os.path.relpath(mod.path, ROOT).replace("\\", "/"), line,
                    "%s.%s" % (tgt, sym), q, val, kind,
                    re.sub(r"\s+", " ", text.strip())[:110]))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description="registry 시드 후보 생성기(게이트 아님)")
    ap.add_argument("--src", default=SRC_DIR_DEFAULT)
    ap.add_argument("--pointing", action="store_true")
    ap.add_argument("--quotes", action="store_true")
    a = ap.parse_args(argv)
    both = not (a.pointing or a.quotes)
    g = _scan.scan(a.src)

    if a.pointing or both:
        hits = comment_pointing(a.src, g)
        say("=" * 78)
        say("레지스트리 후보 (주석이 다른 ev 모듈을 지목하는 수치상수) — %d건 / %d모듈"
            % (len(hits), len({h.mod for h in hits})))
        say("-" * 78)
        for h in hits:
            say("%s:%d  %s.%s = %g  -> %s" % (h.file, h.line, h.mod, h.symbol,
                                              h.value, h.target))
            say("      %s" % h.comment)
    if a.quotes or both:
        ms = prose_quotes(a.src, g)
        say("=" * 78)
        say("산문 인용 불일치 (G7 입력) — %d건" % len(ms))
        say("-" * 78)
        for x in ms:
            say("%s:%d  [%s] %s 인용 %g vs 실제 %g" % (x.file, x.line, x.kind,
                                                     x.quoted_ref, x.quoted, x.actual))
            say("      %s" % x.text)
    say("=" * 78)
    return 0


if __name__ == "__main__":
    sys.exit(main())
