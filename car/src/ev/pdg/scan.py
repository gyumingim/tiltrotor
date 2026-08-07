"""설계 파라미터 의존그래프의 **유도기**(선언기가 아니다).

    python car/src/ev/pdg/scan.py            # 요약(노드/엣지/커버리지/시간)
    python car/src/ev/pdg/scan.py --json     # graph.json 을 stdout 으로
    python car/src/ev/pdg/scan.py --dump-consts driveline_pla

무엇을 하는가
-------------
`car/src/ev/*.py` 39개를 **ast 로만** 읽어 모듈수준 상수(node: const)와 그 정적값을
얻는다. 임포트도 실행도 하지 않는다 - build123d 가 OOM 으로 죽는 상황에서도 이
계층은 돌아야 하기 때문이다(0.3초 목표).

왜 literal_eval 로 부족한가
---------------------------
`W_TOTAL = MASS_KG * G * DYN` 같은 파생상수는 `ast.literal_eval` 이 못 푼다. 그런데
바로 그런 파생상수가 스테일 전파의 통로다(337kg 이 6611N 으로 둔갑해 FEA 로 들어간
경로가 정확히 이것). 그래서 **안전 평가기**를 둔다: 리터럴 + 단항/이항 산술 +
모듈 내 Name 참조 + `from ev.x import Y` 로 들어온 이름 + `alias.NAME`(ev 모듈 별칭)
+ `math.*` 화이트리스트. 함수호출은 math 와 int/float/round/abs/min/max 만 허용하고
그 외는 미해결로 남긴다(조용한 오답보다 시끄러운 미상이 낫다).

스코프 한정이 이 계층의 정밀도다
--------------------------------
`literal_sites(337.0)` 는 텍스트 grep 이 아니다. AST 노드의 **위치**로 스코프를
판정해서 (a) 모듈수준 대입의 우변, (b) 함수 인자 기본값 만 센다. 주석·독스트링·
함수 본문 지역변수·문자열 안의 숫자는 애초에 후보가 아니다.
"""
from __future__ import annotations

import argparse
import ast
import glob
import hashlib
import json
import math
import os
import sys
import time
from collections import namedtuple

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))
CAR = os.path.join(ROOT, "car")
SRC_DIR_DEFAULT = os.path.join(CAR, "src", "ev")

# 이 계층이 절대 임포트하면 안 되는 것들(자기검증용 - gate 가 확인한다).
FORBIDDEN_IMPORTS = ("build123d", "numpy", "OCC", "OCP", "matplotlib", "scipy")

_UPPER_OK = set("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_")

# math 화이트리스트 - 값이 있는 상수와 순수함수만.
_MATH_CONST = {"pi": math.pi, "e": math.e, "tau": math.tau, "inf": math.inf}
_MATH_FUNC = {
    "sqrt": math.sqrt, "sin": math.sin, "cos": math.cos, "tan": math.tan,
    "asin": math.asin, "acos": math.acos, "atan": math.atan, "atan2": math.atan2,
    "radians": math.radians, "degrees": math.degrees, "log": math.log,
    "log10": math.log10, "exp": math.exp, "hypot": math.hypot, "pow": math.pow,
    "floor": math.floor, "ceil": math.ceil, "fabs": math.fabs,
}
_BUILTIN_FUNC = {"float": float, "int": int, "round": round, "abs": abs,
                 "min": min, "max": max, "sum": sum, "len": len}

Site = namedtuple("Site", "mod file line col scope symbol literal expr_src")
Hit = namedtuple("Hit", "mod file line symbol value comment target")

# 이 저장소가 '진실원천을 읽는' 유일한 관용구. 그래프는 이걸 **엣지로** 본다.
TRUTH_READER = "const_value"


def _const_value_call(node):
    """`const_value("mod", "NAME")` (또는 `scan.const_value(...)`) -> ("mod","NAME")."""
    if not isinstance(node, ast.Call):
        return None
    f = node.func
    nm = f.attr if isinstance(f, ast.Attribute) else (f.id if isinstance(f, ast.Name) else None)
    if nm != TRUTH_READER or len(node.args) < 2:
        return None
    a, b = node.args[0], node.args[1]
    if isinstance(a, ast.Constant) and isinstance(a.value, str) \
            and isinstance(b, ast.Constant) and isinstance(b.value, str):
        return (a.value, b.value)
    return None


def is_const_name(name):
    """모듈수준 UPPER 대입만 const 노드로 승격한다.

    소문자·혼합 이름은 (a) 지역 관례상 파생 계산 결과이거나 (b) 함수/클래스 별칭이라
    '설계 파라미터 선언'으로 보기 어렵다. 판정 근거를 이름 규약 하나로 고정해 둬야
    게이트 결과가 사람마다 달라지지 않는다."""
    return bool(name) and name[0].isalpha() and set(name) <= _UPPER_OK and name.upper() == name


class Const(object):
    __slots__ = ("mod", "name", "line", "col", "expr_src", "static_value",
                 "resolvable", "why", "sha256", "literal_only", "_node")

    def __init__(self, mod, name, line, col, expr_src):
        self.mod = mod
        self.name = name
        self.line = line
        self.col = col
        self.expr_src = expr_src
        self.static_value = None
        self.resolvable = False
        self.why = "unevaluated"
        self.sha256 = hashlib.sha256((expr_src or "").encode("utf-8")).hexdigest()
        self.literal_only = False       # ast.literal_eval 단독으로 풀렸는가(커버리지 대조용)

    @property
    def ref(self):
        return "%s.%s" % (self.mod, self.name)

    @property
    def numeric(self):
        return isinstance(self.static_value, (int, float)) and not isinstance(
            self.static_value, bool)

    def as_json(self):
        v = self.static_value
        if isinstance(v, (tuple, list)):
            v = list(v) if all(isinstance(x, (int, float, str, bool, type(None)))
                               for x in v) else None
        elif not isinstance(v, (int, float, str, bool, type(None))):
            v = None
        return {"mod": self.mod, "name": self.name, "line": self.line,
                "expr_src": self.expr_src, "static_value": v,
                "resolvable": self.resolvable, "numeric": self.numeric,
                "why": self.why, "sha256": self.sha256}


class Module(object):
    __slots__ = ("name", "path", "src", "tree", "alias_mod", "from_names",
                 "assign_lines", "imports", "parse_error")

    def __init__(self, name, path):
        self.name = name
        self.path = path
        self.src = ""
        self.tree = None
        self.alias_mod = {}      # 별칭 -> ev 모듈명   (import ev.x as D / from ev import x as D)
        self.from_names = {}     # 지역이름 -> (ev 모듈명, 원래이름)
        self.assign_lines = {}   # line -> 대상이름(모듈수준 대입)
        self.imports = []        # 임포트한 최상위 패키지명(금지임포트 감사용)
        self.parse_error = None


class Graph(object):
    """전량 유도된 그래프. **캐시일 뿐 진실원천이 아니다** - 매 실행 재생성한다."""

    def __init__(self, src_dir):
        self.src_dir = src_dir
        self.modules = {}                 # name -> Module
        self.consts = {}                  # (mod, name) -> Const
        self.module_names = {}            # (mod, name) -> Const  (UPPER 아닌 모듈수준 대입 포함)
        self.parse_seconds = 0.0
        self.eval_seconds = 0.0
        self._sites_cache = None

    # ------------------------------------------------------------- 정적 평가
    def value(self, mod, name):
        """(resolvable, float|None, why). 숫자 스칼라만 값을 돌려준다.

        문자열·dict·리스트는 정적으로 '풀렸어도' 수치게이트의 입력이 아니므로
        (True 여도) 값 자리는 None 이고 why 에 타입을 적는다."""
        c = self.consts.get((mod, name)) or self.module_names.get((mod, name))
        if c is None:
            return False, None, "미정의: %s.%s" % (mod, name)
        if not c.resolvable:
            return False, None, c.why
        if c.numeric:
            return True, float(c.static_value), ""
        return True, None, "non-numeric:%s" % type(c.static_value).__name__

    def digest(self, mod, name):
        c = self.consts.get((mod, name)) or self.module_names.get((mod, name))
        return c.sha256 if c else ""

    # ------------------------------------------------- 참조(별칭) 판정
    def _resolve_ref(self, node, mod):
        """AST 의 Name/Attribute/const_value() -> (모듈, 심볼) 또는 None.

        값을 세지 않고 **이름만** 푼다."""
        r = _const_value_call(node)
        if r is not None:
            return r
        if isinstance(node, ast.Name):
            if (mod, node.id) in self.module_names:
                return (mod, node.id)
            m = self.modules.get(mod)
            if m is not None and node.id in m.from_names:
                return m.from_names[node.id]
            return None
        if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name):
            m = self.modules.get(mod)
            if m is not None and node.value.id in m.alias_mod:
                return (m.alias_mod[node.value.id], node.attr)
        return None

    def _ref_nodes(self, const):
        """참조 후보 노드(이름·속성 + const_value 호출)를 우변에서 훑는다."""
        for sub in ast.walk(const._node):
            if isinstance(sub, (ast.Name, ast.Attribute, ast.Call)):
                yield sub

    def references(self, mod, name, target, _depth=0, _seen=None):
        """`mod.name` 의 우변이 `target=(mod,sym)` 을 (전이적으로) 참조하는가.

        이 판정이 G1 의 정밀도를 만든다: `MASS_KG = D.M_TOTAL_KG` 는 **별칭**이지
        재선언이 아니다. 이걸 구분하지 않으면 '진실원천에서 유도하도록 고쳤는데도
        게이트 숫자가 그대로'인 상태가 되어 래칫이 개선을 보상하지 못한다."""
        if _depth > 6:
            return False
        _seen = _seen or set()
        c = self.consts.get((mod, name)) or self.module_names.get((mod, name))
        if c is None or (mod, name) in _seen:
            return False
        _seen = _seen | {(mod, name)}
        for sub in self._ref_nodes(c):
            r = self._resolve_ref(sub, mod)
            if r is None:
                continue
            if r == tuple(target):
                return True
            if self.references(r[0], r[1], target, _depth + 1, _seen):
                return True
        return False

    def has_literal(self, mod, name):
        """우변에 수치 리터럴이 직접 박혀 있는가(순수 별칭이면 False)."""
        c = self.consts.get((mod, name)) or self.module_names.get((mod, name))
        if c is None:
            return False
        return any(isinstance(s, ast.Constant) and isinstance(s.value, (int, float))
                   and not isinstance(s.value, bool) for s in ast.walk(c._node))

    # --------------------------------------------------------- 리터럴 사이트
    def _all_sites(self):
        if self._sites_cache is None:
            sites = []
            for m in sorted(self.modules):
                sites.extend(_collect_sites(self.modules[m]))
            self._sites_cache = sites
        return self._sites_cache

    def literal_sites(self, value, scopes=("module_const", "arg_default"), rtol=1e-12):
        """수치 `value` 와 같은 리터럴이 **지정 스코프 안에** 나타난 지점.

        텍스트 검색이 아니다: 주석·독스트링·문자열·함수 본문은 후보가 아니다.
        `337` 과 `337.0` 은 같은 값으로 본다(부동소수 상대오차 rtol)."""
        out = []
        for s in self._all_sites():
            if s.scope not in scopes:
                continue
            lit = s.literal
            if lit == value or (value and abs(lit - value) <= rtol * abs(value)):
                out.append(s)
        return out

    # ------------------------------------------------------------------ 통계
    def coverage(self):
        n = len(self.consts)
        if not n:
            return dict(n=0, resolvable=0, pct=0.0, literal_only=0, literal_pct=0.0,
                        numeric=0)
        res = sum(1 for c in self.consts.values() if c.resolvable)
        lit = sum(1 for c in self.consts.values() if c.literal_only)
        num = sum(1 for c in self.consts.values() if c.numeric)
        return dict(n=n, resolvable=res, pct=100.0 * res / n, literal_only=lit,
                    literal_pct=100.0 * lit / n, numeric=num)

    def as_json(self):
        """graph.json 직렬화. **시각을 넣지 않는다** - 캐시가 결정론적이어야
        '지우고 재실행해도 같다'를 바이트로 증명할 수 있다."""
        cov = self.coverage()
        return {
            "_note": "derived cache - regenerated every run; NOT a source of truth",
            "src_dir": os.path.relpath(self.src_dir, ROOT).replace("\\", "/"),
            "nodes": {
                "module": sorted(self.modules),
                "const": [self.consts[k].as_json() for k in sorted(self.consts)],
            },
            "edges": {
                "defines": [[m, n] for (m, n) in sorted(self.consts)],
            },
            "coverage": {k: (round(v, 4) if isinstance(v, float) else v)
                         for k, v in cov.items()},
            "parse_errors": {m.name: m.parse_error for m in self.modules.values()
                             if m.parse_error},
        }


# ============================================================ AST 수집 유틸
def _targets(node):
    """모듈수준 대입의 (이름, 값노드) 쌍. 튜플 언패킹은 원소별로 짝지어 준다."""
    out = []
    if isinstance(node, ast.Assign):
        for t in node.targets:
            if isinstance(t, ast.Name):
                out.append((t.id, node.value, t))
            elif isinstance(t, (ast.Tuple, ast.List)):
                elts = t.elts
                vals = node.value.elts if isinstance(node.value, (ast.Tuple, ast.List)) \
                    and len(node.value.elts) == len(elts) else [None] * len(elts)
                for e, v in zip(elts, vals):
                    if isinstance(e, ast.Name):
                        out.append((e.id, v, e))
    elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
        if node.value is not None:
            out.append((node.target.id, node.value, node.target))
    return out


def _collect_sites(m):
    """모듈 하나에서 스코프 한정 리터럴 사이트를 뽑는다.

    module_const : 모듈수준 대입의 **우변 전체**(중첩 표현식 포함)
    arg_default  : 함수 정의의 인자 기본값(위치·키워드 전용 모두)
    """
    sites = []
    if m.tree is None:
        return sites
    rel = os.path.relpath(m.path, ROOT).replace("\\", "/")

    def _nums(expr, scope, symbol):
        if expr is None:
            return
        for sub in ast.walk(expr):
            if isinstance(sub, ast.Constant) and isinstance(sub.value, (int, float)) \
                    and not isinstance(sub.value, bool):
                sites.append(Site(m.name, rel, getattr(sub, "lineno", 0),
                                  getattr(sub, "col_offset", 0), scope, symbol,
                                  float(sub.value),
                                  ast.get_source_segment(m.src, expr) or ""))

    for node in m.tree.body:                       # 모듈수준만(들여쓴 블록 제외)
        for name, val, _t in _targets(node):
            _nums(val, "module_const", name)

    for node in ast.walk(m.tree):                  # 함수 인자 기본값은 어느 깊이든
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            a = node.args
            for d in list(a.defaults) + [k for k in a.kw_defaults if k is not None]:
                _nums(d, "arg_default", node.name)
    return sites


class _Evaluator(object):
    """안전 정적 평가기. 임포트도 실행도 하지 않는다 - AST 만 접는다."""

    def __init__(self, graph):
        self.g = graph

    def eval_const(self, c, stack=None):
        if c.resolvable or c.why != "unevaluated":
            return c.resolvable, c.static_value, c.why
        stack = stack or ()
        key = (c.mod, c.name)
        if key in stack:
            c.resolvable, c.why = False, "순환참조"
            return False, None, c.why
        node = self._node_of(c)
        if node is None:
            c.resolvable, c.why = False, "우변 없음"
            return False, None, c.why
        ok, val, why = self._eval(node, c.mod, stack + (key,))
        c.resolvable, c.static_value, c.why = ok, (val if ok else None), (why if not ok else "")
        return ok, c.static_value, c.why

    def _node_of(self, c):
        return getattr(c, "_node", None)

    # ------------------------------------------------------------------ core
    def _eval(self, node, mod, stack):
        if isinstance(node, ast.Constant):
            if isinstance(node.value, (int, float, str, bool, type(None))):
                return True, node.value, ""
            return False, None, "비지원 상수"
        if isinstance(node, ast.UnaryOp):
            ok, v, why = self._eval(node.operand, mod, stack)
            if not ok:
                return False, None, why
            try:
                if isinstance(node.op, ast.USub):
                    return True, -v, ""
                if isinstance(node.op, ast.UAdd):
                    return True, +v, ""
                if isinstance(node.op, ast.Not):
                    return True, (not v), ""
            except TypeError:
                return False, None, "단항 타입불가"
            return False, None, "비지원 단항"
        if isinstance(node, ast.BinOp):
            ok1, a, w1 = self._eval(node.left, mod, stack)
            if not ok1:
                return False, None, w1
            ok2, b, w2 = self._eval(node.right, mod, stack)
            if not ok2:
                return False, None, w2
            try:
                op = node.op
                if isinstance(op, ast.Add):
                    return True, a + b, ""
                if isinstance(op, ast.Sub):
                    return True, a - b, ""
                if isinstance(op, ast.Mult):
                    return True, a * b, ""
                if isinstance(op, ast.Div):
                    return True, a / b, ""
                if isinstance(op, ast.FloorDiv):
                    return True, a // b, ""
                if isinstance(op, ast.Mod):
                    return True, a % b, ""
                if isinstance(op, ast.Pow):
                    if isinstance(b, (int, float)) and abs(b) > 64:
                        return False, None, "지수 과대"      # 정적평가가 폭주하지 않게
                    return True, a ** b, ""
            except (TypeError, ZeroDivisionError, ValueError, OverflowError) as ex:
                return False, None, type(ex).__name__
            return False, None, "비지원 이항"
        if isinstance(node, ast.Name):
            return self._lookup(node.id, mod, stack)
        if isinstance(node, ast.Attribute):
            return self._attr(node, mod, stack)
        if isinstance(node, (ast.Tuple, ast.List, ast.Set)):
            vals = []
            for e in node.elts:
                ok, v, why = self._eval(e, mod, stack)
                if not ok:
                    return False, None, why
                vals.append(v)
            if isinstance(node, ast.Tuple):
                return True, tuple(vals), ""
            if isinstance(node, ast.Set):
                try:
                    return True, set(vals), ""
                except TypeError:
                    return False, None, "해시불가 집합"
            return True, list(vals), ""
        if isinstance(node, ast.Dict):
            out = {}
            for kn, vn in zip(node.keys, node.values):
                if kn is None:                       # {**other} 언패킹
                    return False, None, "dict 언패킹"
                ok, k, why = self._eval(kn, mod, stack)
                if not ok:
                    return False, None, why
                ok, v, why = self._eval(vn, mod, stack)
                if not ok:
                    return False, None, why
                try:
                    out[k] = v
                except TypeError:
                    return False, None, "해시불가 키"
            return True, out, ""
        if isinstance(node, ast.Subscript):
            ok, base, why = self._eval(node.value, mod, stack)
            if not ok:
                return False, None, why
            sl = node.slice
            if isinstance(sl, ast.Slice):
                return False, None, "슬라이스 미지원"
            ok, idx, why = self._eval(sl, mod, stack)
            if not ok:
                return False, None, why
            try:
                return True, base[idx], ""
            except Exception as ex:                  # noqa: BLE001
                return False, None, type(ex).__name__
        if isinstance(node, ast.Call):
            return self._call(node, mod, stack)
        if isinstance(node, ast.IfExp):
            ok, t, why = self._eval(node.test, mod, stack)
            if not ok:
                return False, None, why
            return self._eval(node.body if t else node.orelse, mod, stack)
        return False, None, "비지원 노드:%s" % type(node).__name__

    def _lookup(self, name, mod, stack):
        m = self.g.modules.get(mod)
        # 1) 같은 모듈의 모듈수준 이름
        c = self.g.consts.get((mod, name)) or self.g.module_names.get((mod, name))
        if c is not None:
            ok, v, why = self.eval_const(c, stack)
            return (True, v, "") if ok else (False, None, "<-%s.%s: %s" % (mod, name, why))
        # 2) from ev.x import NAME
        if m is not None and name in m.from_names:
            src_mod, orig = m.from_names[name]
            c2 = self.g.consts.get((src_mod, orig)) or self.g.module_names.get((src_mod, orig))
            if c2 is not None:
                ok, v, why = self.eval_const(c2, stack)
                return (True, v, "") if ok else (False, None, "<-%s.%s: %s"
                                                 % (src_mod, orig, why))
            return False, None, "임포트 심볼 미상: %s.%s" % (src_mod, orig)
        return False, None, "미해결 이름: %s" % name

    def _attr(self, node, mod, stack):
        # math.pi / math.tau ...
        if isinstance(node.value, ast.Name):
            base = node.value.id
            if base == "math" and node.attr in _MATH_CONST:
                return True, _MATH_CONST[node.attr], ""
            m = self.g.modules.get(mod)
            if m is not None and base in m.alias_mod:
                tgt = m.alias_mod[base]
                c = self.g.consts.get((tgt, node.attr)) or \
                    self.g.module_names.get((tgt, node.attr))
                if c is not None:
                    ok, v, why = self.eval_const(c, stack)
                    return (True, v, "") if ok else (False, None, "<-%s.%s: %s"
                                                     % (tgt, node.attr, why))
                return False, None, "별칭 심볼 미상: %s.%s" % (tgt, node.attr)
        return False, None, "미해결 속성"

    def _call(self, node, mod, stack):
        # const_value("mod", "NAME") 은 이 저장소의 **선언된 진실원천 리더**다
        # (freecadcmd 처럼 ev 를 임포트할 수 없는 인터프리터가 쓰는 경로).
        # 그래프가 이걸 불투명 호출로 두면 '진실원천에서 유도하도록 고쳤는데도
        # 게이트는 여전히 재선언으로 센다'가 되어 개선이 보상받지 못한다.
        tgt = _const_value_call(node)
        if tgt is not None:
            c = self.g.consts.get(tgt) or self.g.module_names.get(tgt)
            if c is None:
                return False, None, "const_value 대상 미상: %s.%s" % tgt
            ok, v, why = self.eval_const(c, stack)
            return (True, v, "") if ok else (False, None, "<-%s.%s: %s" % (tgt + (why,)))
        fn = None
        # dict(a=1, b=2) / dict() 는 이 코드베이스의 상수표 관용구라 별도 처리한다.
        if isinstance(node.func, ast.Name) and node.func.id == "dict" and not node.args:
            out = {}
            for kw in node.keywords:
                if kw.arg is None:
                    return False, None, "dict 언패킹"
                ok, v, why = self._eval(kw.value, mod, stack)
                if not ok:
                    return False, None, why
                out[kw.arg] = v
            return True, out, ""
        # range(...) 는 튜플로 접는다(ZS_RANGE_* 처럼 잇수탐색 범위로 쓰인다).
        if isinstance(node.func, ast.Name) and node.func.id == "range" and not node.keywords:
            args = []
            for a in node.args:
                ok, v, why = self._eval(a, mod, stack)
                if not ok or not isinstance(v, int):
                    return False, None, why or "range 인자 비정수"
                args.append(v)
            try:
                r = range(*args)
            except (TypeError, ValueError):
                return False, None, "range 인자 오류"
            if len(r) > 4096:
                return False, None, "range 과대"
            return True, tuple(r), ""
        if isinstance(node.func, ast.Attribute) and isinstance(node.func.value, ast.Name) \
                and node.func.value.id == "math":
            fn = _MATH_FUNC.get(node.func.attr)
        elif isinstance(node.func, ast.Name):
            fn = _BUILTIN_FUNC.get(node.func.id)
        if fn is None or node.keywords:
            return False, None, "비허용 호출"
        args = []
        for a in node.args:
            if isinstance(a, ast.Starred):
                return False, None, "가변인자 호출"
            ok, v, why = self._eval(a, mod, stack)
            if not ok:
                return False, None, why
            args.append(v)
        try:
            return True, fn(*args), ""
        except Exception as ex:                     # noqa: BLE001 - 평가는 절대 안 죽는다
            return False, None, type(ex).__name__


# ==================================================================== scan()
def _load_module(g, path):
    """파일 1개를 AST 로 읽어 그래프에 얹는다(임포트·실행 0)."""
    name = os.path.splitext(os.path.basename(path))[0]
    m = Module(name, path)
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            m.src = f.read()
        m.tree = ast.parse(m.src, filename=path)
    except (OSError, SyntaxError) as ex:
        m.parse_error = "%s: %s" % (type(ex).__name__, ex)
        g.modules[name] = m
        return m

    for node in ast.walk(m.tree):
        if isinstance(node, ast.Import):
            for a in node.names:
                m.imports.append(a.name.split(".")[0])
                if a.name.startswith("ev.") and a.asname:
                    m.alias_mod[a.asname] = a.name.split(".", 1)[1]
        elif isinstance(node, ast.ImportFrom):
            mod = node.module or ""
            m.imports.append(mod.split(".")[0])
            for a in node.names:
                local = a.asname or a.name
                if mod == "ev":                       # from ev import driveline_pla as D
                    m.alias_mod[local] = a.name
                elif mod.startswith("ev."):           # from ev.frame3d import AL_YIELD
                    m.from_names[local] = (mod.split(".", 1)[1], a.name)

    for node in m.tree.body:
        for nm, val, tgt in _targets(node):
            if val is None:
                continue
            c = Const(name, nm, getattr(tgt, "lineno", node.lineno),
                      getattr(tgt, "col_offset", 0),
                      ast.get_source_segment(m.src, val) or "")
            c._node = val                              # 평가용(직렬화 안 됨)
            m.assign_lines[c.line] = nm
            g.module_names[(name, nm)] = c
            if is_const_name(nm):
                g.consts[(name, nm)] = c
    g.modules[name] = m
    return m


def scan(src_dir=SRC_DIR_DEFAULT):
    """39개 모듈을 AST 로만 읽어 Graph 를 유도한다(임포트·실행 0)."""
    if not os.path.isabs(src_dir):
        src_dir = os.path.join(ROOT, src_dir)
    g = Graph(src_dir)
    t0 = time.time()
    for path in sorted(glob.glob(os.path.join(src_dir, "*.py"))):
        if os.path.basename(path) == "__init__.py":
            continue
        _load_module(g, path)
    g.parse_seconds = time.time() - t0

    # ---- 정적 평가 2패스: (1) literal_eval 단독 커버리지 기록 (2) 안전 평가기
    t1 = time.time()
    for c in g.consts.values():
        try:
            ast.literal_eval(c._node)
            c.literal_only = True
        except Exception:                             # noqa: BLE001
            c.literal_only = False
    ev = _Evaluator(g)
    for c in list(g.module_names.values()):
        ev.eval_const(c)
    g.eval_seconds = time.time() - t1
    return g


def const_value(mod, name, src_dir=SRC_DIR_DEFAULT):
    """**진실원천 상수 하나**를 임포트 없이 읽는다 -> float/그 값. 없으면 예외.

    왜 함수로 노출하는가
    --------------------
    `fea_frame*.py` 는 **freecadcmd 의 다른 파이썬**에서 돈다. 그 인터프리터에는
    build123d 도 numpy 도 없어서 `from ev.driveline_pla import M_TOTAL_KG` 이
    통하지 않는다. 그래서 지금까지 그 두 파일은 설계질량을 **자기 손으로 다시 적었고**
    (`MASS_KG = 337.0`), 헌법이 150kg 으로 바뀐 뒤에도 337kg 짜리 차를 계속 풀었다.

    이 함수는 대상 모듈 **한 개만** ast 로 파싱해 정적 평가한다. 임포트 0, 실행 0,
    전량스캔 0 이므로 어떤 파이썬에서도 안전하다. 실패하면 **예외를 던진다** -
    조용한 기본값으로 떨어지면 그 순간 이 함수는 337 을 만든 것과 같은 물건이 된다.
    """
    if not os.path.isabs(src_dir):
        src_dir = os.path.join(ROOT, src_dir)
    path = os.path.join(src_dir, mod + ".py")
    if not os.path.exists(path):
        raise LookupError("진실원천 모듈 없음: %s" % path)
    g = Graph(src_dir)
    m = _load_module(g, path)
    if m.parse_error:
        raise LookupError("파싱 실패 %s: %s" % (path, m.parse_error))
    ev = _Evaluator(g)
    for c in list(g.module_names.values()):
        ev.eval_const(c)
    c = g.consts.get((mod, name)) or g.module_names.get((mod, name))
    if c is None:
        raise LookupError("진실원천 상수 없음: %s.%s" % (mod, name))
    if not c.resolvable:
        raise LookupError("정적 평가 불가 %s.%s: %s" % (mod, name, c.why))
    return c.static_value


# ============================================================ 부속 로더(캐시)
def _load_json(path, default):
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except Exception:                                 # noqa: BLE001
        return default


def load_reqs(path=None):
    return _load_json(path or os.path.join(CAR, "requirements.json"),
                      {"requirements": [], "checks": {}})


def load_manifest(path=None):
    return _load_json(path or os.path.join(CAR, "outputs", "manifest.json"),
                      {"run": {}, "artifacts": {}})


def load_runs(path=None):
    return _load_json(path or os.path.join(CAR, "outputs", "validation_runs.json"), {})


def load_registry(path=None):
    return _load_json(path or os.path.join(HERE, "registry.json"),
                      {"quantities": [], "baseline": {}})


# 이 계층이 스스로 만드는 산출물. 실재 파일 수를 셀 때 제외한다 - 넣으면 보고서가
# 자기 자신을 세게 되어 '지우고 재실행하면 값이 1 달라지는' 자기참조가 생긴다
# (실제로 결정론 검증에서 241 vs 240 으로 드러났다).
SELF_OUTPUTS = ("pdg_report.json", "graph.json")


def outputs_files():
    """outputs/ 실재 파일 수(매니페스트 '등재' 와 대조하기 위해서만 쓴다)."""
    out = os.path.join(CAR, "outputs")
    n = 0
    for _d, _sub, files in os.walk(out):
        n += sum(1 for f in files if f not in SELF_OUTPUTS)
    return n


# ======================================================================= CLI
def say(msg=""):
    """cp949 콘솔에서도 죽지 않는 출력."""
    enc = getattr(sys.stdout, "encoding", None) or "utf-8"
    try:
        sys.stdout.write(msg + "\n")
    except UnicodeEncodeError:
        sys.stdout.write(msg.encode(enc, "replace").decode(enc, "replace") + "\n")


def main(argv=None):
    ap = argparse.ArgumentParser(description="설계 파라미터 그래프 유도(AST 전용)")
    ap.add_argument("--src", default=SRC_DIR_DEFAULT)
    ap.add_argument("--json", action="store_true", help="graph.json 을 stdout 으로")
    ap.add_argument("--dump-consts", metavar="MOD", help="모듈 하나의 상수 표")
    ap.add_argument("--find", metavar="VALUE", type=float,
                    help="스코프 한정 리터럴 검색(모듈상수+인자기본값)")
    a = ap.parse_args(argv)

    t0 = time.time()
    g = scan(a.src)
    el = time.time() - t0

    if a.json:
        say(json.dumps(g.as_json(), ensure_ascii=False, indent=1, sort_keys=True))
        return 0
    if a.dump_consts:
        for (m, n) in sorted(g.consts):
            if m != a.dump_consts:
                continue
            c = g.consts[(m, n)]
            say("%-28s L%-5d %-9s %-18r %s" % (n, c.line,
                                               "OK" if c.resolvable else "미상",
                                               c.static_value, c.expr_src[:44]))
        return 0
    if a.find is not None:
        for s in g.literal_sites(a.find):
            say("%s:%d  [%s] %s = %s" % (s.file, s.line, s.scope, s.symbol, s.expr_src[:60]))
        return 0

    cov = g.coverage()
    say("=" * 74)
    say("PDG scan  모듈 %d · const %d · 모듈수준이름 %d"
        % (len(g.modules), len(g.consts), len(g.module_names)))
    say("  정적평가 커버리지  안전평가기 %.1f%% (%d/%d)  vs  literal_eval 단독 %.1f%% (%d)"
        % (cov["pct"], cov["resolvable"], cov["n"], cov["literal_pct"], cov["literal_only"]))
    say("  그중 수치 스칼라 %d개" % cov["numeric"])
    say("  파싱 %.3fs · 평가 %.3fs · 총 %.3fs" % (g.parse_seconds, g.eval_seconds, el))
    bad = sorted(set(sum([m.imports for m in g.modules.values()], [])) & set(FORBIDDEN_IMPORTS))
    say("  (참고) 스캔 대상 모듈이 쓰는 무거운 패키지: %s — 이 계층은 그중 0개를 임포트한다"
        % (", ".join(bad) or "-"))
    if any(m.parse_error for m in g.modules.values()):
        say("  파싱 실패:")
        for m in sorted(g.modules.values(), key=lambda x: x.name):
            if m.parse_error:
                say("    %s: %s" % (m.name, m.parse_error))
    say("=" * 74)
    return 0


if __name__ == "__main__":
    sys.exit(main())
