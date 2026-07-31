# 베스트 프랙티스 리서치 (R1) — 오케스트레이션 · 프린트차량 설계 · 요구사항 추적

**작성** 2026-07-31, 자율세션 v2 R1 에이전트. **출처 URL 없는 수치는 쓰지 않는다.**
검증 못 한 값은 `[미검증]`, 커뮤니티 경험칙은 `[경험칙]`으로 명시했다. cp949 안전(특수문자 미사용).

**이 문서의 용도**
- (A) 오케스트레이션: 우리 파이프라인이 **이미 하는 것**과 **빠뜨린 것**을 구분해, 빠뜨린 것만 채택목록으로.
- (B) 차량·프린트 설계: 외부 실측/실물 프로젝트에서 **숫자**를 가져와 우리 상수와 대조.
- (C) 요구사항 추적: VALIDATION.md 를 NASA식 V&V 매트릭스로 격상하기 위한 **표 스키마 + 시드 REQ**.

---

## 0. 우리가 이미 하고 있는 것 (재확인, 재도입 금지)

| 이미 하는 것 | 근거 파일 |
|---|---|
| 병렬 서브에이전트 + 파일 소유권 분리 | `AUTONOMOUS_QUEUE.md` W1, `OPUS_GUIDELINES.md` E |
| 기하 어서션 게이트(사진 판단 금지) | `tests/test_geom3d.py`, VALIDATION #10/#11 |
| 단일진실원천 `derive()` | `src/ev/driveline_pla.py:derive()`, OPUS_GUIDELINES B1 |
| 비판자아(산출물 결함 + 툴 적정성) 감사 | `HARNESS.md` "비판 자아 검증" |
| 계수 출처·신뢰라벨(VALIDATED/LITERATURE/ESTIMATE) | `COEFFICIENTS.md` |
| 정직한 천장 명시(하드웨어 미검증) | `VALIDATION.md` 서문 |
| 커밋마다 push, STATUS.md 갱신 | `HARNESS.md` |

아래 (A)는 **여기 없는 것**만 담았다.

---

## A. 오케스트레이션 채택목록 (대형 Claude 프로젝트에서 실제로 작동한 것)

### A-0. "AAA 게임을 Claude로 만들었다" 주장에 대한 정직한 확인

찾은 범위에서 **성공한 3D AAA 규모 출하 사례는 문서화된 것이 없다.** 실제로 확인되는 최대 규모는
Anthropic 자체 사례인 **C 컴파일러 10만 줄**(부팅 가능한 Linux 6.9 빌드, x86/ARM/RISC-V)이고,
게임 쪽은 Godot/Pygame 2D 규모(7,220줄 / 22,000줄)에서 성공, 3D 대형은 실패·포팅 반복으로 보고된다.
→ **핵심 교훈은 "규모"가 아니라 "검증가능성"이다.** 프로젝트 상태가 **텍스트로 직렬화**되고
**헤드리스로 실행·검증**되면 에이전트가 read-edit-run-verify 루프를 스스로 닫는다. 바이너리 자산과
마우스 워크플로는 에이전트를 눈 감긴 상태로 만든다.
출처: [Claude Code for Game Development (Medium, 2026-06)](https://chierhu.medium.com/claude-code-for-game-development-7a88fcd19992),
[Building a C compiler with a team of parallel Claudes (Anthropic)](https://www.anthropic.com/engineering/building-c-compiler)

**우리에게 적용:** build123d(파이썬) + STEP + pytest + freecadcmd(헤드리스) 스택은 **정확히 성공 프로필이다.**
이 문서의 유일한 "하지 마라"는 이것: **루프 안에 GUI 수작업 CAD 단계를 절대 넣지 마라.** FreeCAD는 계속
해석 전용·헤드리스로만. (OPUS_GUIDELINES A의 하이브리드 결정은 이 리서치로 외부 지지를 받는다.)

> C 컴파일러 프로젝트 실측: 에이전트 16개 병렬, 2주간 **약 2,000 세션**, 입력 20억 토큰 / 출력 1.4억 토큰,
> 비용 **약 $20,000**, 컴파일러 테스트 스위트 **99% 통과**. — 위 Anthropic 링크

---

### A1. "완료"를 막는 **결정론적 게이트**를 건다 (Stop hook / goal 조건) — 효과 최상, 노력 S

**출처:** [Claude Code best practices — "Give Claude a way to verify its work"](https://code.claude.com/docs/en/best-practices)
> "Claude stops when the work looks done. Without a check it can run, 'looks done' is the only signal available."
> 게이트 강도 4단계를 명시: 프롬프트 내 검증 → `/goal` 조건 → **Stop hook(스크립트가 통과할 때까지 턴 종료를 차단)** → 검증 서브에이전트.

**우리 상태:** 검증은 있으나(테스트 79+24) **강제되지 않는다.** "재생성 체크리스트 수동"이 스테일 이미지의 원인으로
이미 진단돼 있다(AUTONOMOUS_QUEUE (b)).

**HERE 적용:** `.claude/settings.json` 에 Stop hook 하나:
`python car/src/ev/regen.py --verify` (테스트 + 매니페스트 해시 + 간섭검사)가 0을 반환할 때까지 턴 종료 차단.
G5(regen.py)가 이미 계획돼 있으므로 **추가 비용은 hook 등록 한 줄**이다. 이것이 "선언-구현 간극 금지" 규칙을
사람 규율에서 기계 강제로 승격시키는 유일한 방법이다.

---

### A2. 검증기(oracle)가 "거의 완벽"해야 병렬화가 의미를 갖는다 — 노력 M

**출처:** [C compiler / Anthropic](https://www.anthropic.com/engineering/building-c-compiler)
> "It's important that the task verifier is nearly perfect, otherwise Claude will solve the wrong problem."
> 그들의 oracle: GCC로 커널 대부분을 컴파일하고 **나머지만** Claude 컴파일러로 — 즉 **독립 기준선과의 대조**.

**우리 상태(정직하게):** OPUS_GUIDELINES가 이미 인정한 바 — "검증 79+24 중 다수는 **자기일관성 검사**(공식↔공식)".
외부 oracle 은 FEA 3종·기구학 3종뿐이다.

**HERE 적용:** 검증을 2계층으로 명시 분리하라.
- **T1 자기일관성**(공식↔3D↔BOM): 지금 것. 리팩터 회귀검출용.
- **T2 독립 oracle**(derive()를 안 쓰는 경로): ① CalculiX FEA vs Lewis/Euler, ② STEP 재적재 후 bbox·부피·간섭체적,
  ③ **질량 폐합**(3D 부피×밀도 합 = BOM 합 = CG 모델 입력, 3자 일치), ④ 에너지 폐합(모터일 = 주행저항일 + 손실).
  VALIDATION 표에 `계층(T1/T2)` 열을 추가해 **과대해석을 구조적으로 차단**한다.

---

### A3. 병렬 에이전트의 작업 점유를 **git 락 파일**로 — 노력 S

**출처:** 동 C compiler 글. 에이전트가 `current_tasks/parse_if_statement.txt` 를 커밋해 작업을 점유하고,
> "If two agents try to claim the same task, git's synchronization forces the second agent to pick a different one."
오케스트레이터 에이전트는 **쓰지 않았다**("I don't use an orchestration agent").

**HERE 적용:** `car/current_tasks/<task>.txt` 규약. 우리 "파일 소유권"은 **메인 세션의 기억**에 의존하는데,
세션이 죽으면 소유권도 죽는다. 락 파일은 크래시 안전하고 머지 충돌로 자동 중재된다. W1처럼 4에이전트를
띄우는 배치에서 비용 대비 효과가 가장 큰 인프라.

---

### A4. 요구사항을 **JSON `passes` 플래그 파일**로 두고, 에이전트는 상태만 뒤집게 한다 — 노력 M, 레버리지 최상

**출처:** [Effective harnesses for long-running agents (Anthropic)](https://www.anthropic.com/engineering/effective-harnesses-for-long-running-agents)
> 200개 이상 항목의 기능목록 파일. "We prompt coding agents to edit this file only by changing the status of a `passes` field",
> 강한 문구로 삭제 금지: "It is unacceptable to remove or edit tests because this could lead to missing or buggy functionality."
> 포맷 선택 이유가 명시적이다 — "we landed on using JSON for this, as the model is **less likely to inappropriately change or overwrite JSON files compared to Markdown files**."

**HERE 적용 (트랙3과 직결):** (C)의 REQ 표를 사람용 마크다운으로만 두면 에이전트가 슬쩍 고친다.
**`car/requirements.json` 을 기계 원본으로 두고 `VALIDATION.md` 를 그것에서 생성**하라.
- 에이전트는 `status` 와 `evidence` 만 쓸 수 있다. `statement`/`method`/`threshold` 수정은 사용자 승인 항목.
- `regen.py` 가 requirements.json → VALIDATION.md 를 렌더 → 마크다운 수기 편집이 곧 드리프트로 드러난다.
- 이것 하나가 "납품급 추적성"과 "에이전트 자기채점 방지"를 동시에 해결한다.

---

### A5. 배치 시작 전 **헬스체크**와 고정 시작 프로토콜 — 노력 S

**출처:** 동 harnesses 글. 매 세션 3단계(작업디렉터리 확인 → git log·진행파일 읽기 → 미완 최우선 항목 선택)와
**착수 전 헬스체크**(개발서버 띄우고 실제로 한 번 돌려봐서 "이전 세션이 망가뜨려 놓은 상태"를 먼저 잡는다).
또한 "work on only one feature at a time ... this incremental approach turned out to be critical."

**HERE 적용:** `regen.py --smoke` — derive() 1회 + 대표 파트 1개 STEP + 저해상 렌더 1장 + 테스트 스모크(<60s).
배치 첫 명령으로 고정. 지금은 새 배치가 **깨진 상태 위에서** 작업을 시작할 수 있다(예: SPEC_SHEET.md 가
헌법 개정 전 유성/디스크브레이크/337kg 수치로 남아 있는 현재 상태가 바로 그 증거다).

---

### A6. **실패한 접근**을 명시적으로 기록한다 — 노력 S

**출처:** [Long-running Claude for scientific computing (Anthropic)](https://www.anthropic.com/research/long-running-Claude)
> CHANGELOG.md를 "the agent's portable long-term memory"로 운용. 완료작업·**실패한 접근과 그 이유**·체크포인트별
> 정확도·알려진 한계를 기록. "Failed approaches are important — without them, successive sessions will re-attempt the same dead ends."
> 또한 "Ralph loop": 완료를 주장하면 "정말 끝났나?"로 되묻는 오케스트레이션 루프(최대 20회)로 '에이전트 게으름'을 상쇄.

**HERE 적용:** `DEFECTS_LOG.md` 에 **`## 막다른 길(재시도 금지)`** 절 신설. 이미 이 프로젝트에서 반복된
막다른 길이 있다 — 링기어 자기교차 회피용 캐슬 근사(B3), 베벨에 헤링본 1.15 곱하기(결정4), 렌더 이미지로 형상 판단.
이걸 안 적으면 다음 세션이 또 한다. 과학컴퓨팅 사례가 우리와 가장 가까운 도메인(수치·수렴·기준구현 대조)이다.

---

### A7. 비판자아를 **같은 컨텍스트에서 돌리지 마라** — 노력 S, 레버리지 상

**출처:** [Claude Code best practices](https://code.claude.com/docs/en/best-practices)
> "a fresh context improves code review since Claude won't be biased toward code it just wrote."
> "A reviewer running in a fresh subagent context sees only the diff and the criteria you give it, not the reasoning that produced the change."
> 동시에 과잉지적 경고: "A reviewer prompted to find gaps will usually report some, even when the work is sound... Tell the reviewer to flag only gaps that affect correctness or the stated requirements."

**우리 상태:** HARNESS.md 비판자아는 **메인 세션 안에서** 돌린다 = 자기 코드를 자기가 채점한다.
B1/B6(중복 유도)·B2(사이징-기하 불일치)가 오래 살아남은 구조적 이유가 이것이다.

**HERE 적용:** 비판자아를 **리뷰 서브에이전트**로 분리하고 입력을 `git diff` + `requirements.json` 으로 제한.
판정 문구도 제한: "REQ-ID 에 걸리는 결함만 보고. 스타일·취향 금지." 과잉설계 방지 문구를 프롬프트에 넣는다.

---

### A8. **밀결합 작업은 병렬화하지 마라** — 노력 S(계획 수정), 레버리지 상

**출처:** [How we built our multi-agent research system (Anthropic)](https://www.anthropic.com/engineering/multi-agent-research-system)
및 [When to use multi-agent systems](https://claude.com/blog/building-multi-agent-systems-when-and-how-to-use-them)
> 멀티에이전트는 **독립 병렬 갈래로 분해되는 과제**에서만 이긴다. "less effective for tightly interdependent tasks such as coding."
> 실패 모드로 "vague instructions led to multiple agents investigating identical aspects" 를 명시.
> 토큰 비용은 채팅 대비 **약 15배**, 성능 분산의 **80%를 토큰 사용량이 설명**.

**HERE 적용 — 현재 W1 계획의 실질적 교정:** W1의 G1(derive() 개편)은 G3·G5(그리고 W2의 G2·스펙·BOM)의
**상류**다. G1과 나머지를 동시에 띄우면 하류 에이전트가 곧 폐기될 시그니처 위에서 작업한다.
→ **G1을 단독으로 먼저 랜딩**시키고(derive() 계약 확정 = 반환 dict 키 고정), 그 다음 G3/G4/G5를 병렬로.
G4(렌더러/뷰어)만 derive()와 무관하므로 G1과 동시 진행이 안전하다.

---

### A9. 서브에이전트 스폰 시 **목표·출력형식·도구·경계·노력예산**을 다 준다 — 노력 S

**출처:** [multi-agent research system](https://www.anthropic.com/engineering/multi-agent-research-system)
> "Each subagent needs an objective, an output format, guidance on the tools and sources to use, and clear task boundaries."
> 노력 스케일링 규칙을 프롬프트에 박아 넣는다: 단순 사실확인 = 에이전트 1개·툴콜 3~10회 /
> 직접 비교 = 서브에이전트 2~4개·각 10~15회 / 복잡 리서치 = 10개 이상. 초기 실패는 "단순 질의에 50개 스폰".
> 구조화 출력은 "please return JSON" 이 아니라 **툴콜 레이어에서 스키마 검증**이 훨씬 신뢰도가 높다.

**HERE 적용:** 스폰 템플릿을 `OPUS_GUIDELINES.md` E 에 고정한다 —
`목표 / 소유 파일(배타) / 금지 파일 / 완료 판정 명령(정확한 커맨드라인) / 반환 스키마 / 툴콜 예산`.
특히 **완료 판정 명령**을 문장이 아니라 실행 가능한 커맨드로 주는 것이 A1과 맞물린다.

---

### A10. 서브에이전트 결과는 **파일로 오프로딩**하고 참조만 반환 — 노력 S

**출처:** 동 multi-agent 글.
> "Subagents call tools to store their work in external systems, then pass lightweight references back to the coordinator.
> This prevents information loss during multi-stage processing and reduces token overhead."
컨텍스트 원칙: [Effective context engineering (Anthropic)](https://www.anthropic.com/engineering/effective-context-engineering-for-ai-agents)
— compaction / 구조화 노트(NOTES.md) / just-in-time 검색 / 서브에이전트 격리.

**HERE 적용:** 리서치·해석 에이전트는 `car/research/*.md`, `car/outputs/*.log` 로 쓰고 메인엔 경로+3줄 요약만.
**역방향 규칙도 필요하다:** `HANDOFF.md` 는 현재 **54KB**다. 매 세션 로드되면 그 자체가 컨텍스트 오염원이다.
→ 활성 규약(짧게)과 아카이브(별 파일)로 쪼개라. best-practices의 "over-specified CLAUDE.md" 실패 패턴과 동형:
> "If your CLAUDE.md is too long, Claude ignores half of it because important rules get lost in the noise."

---

### A11. 테스트 하니스는 **에이전트가 읽을 것을 전제로** 설계한다 — 노력 S

**출처:** C compiler 글.
> "The test harness should not print thousands of useless bytes ... log all important information to a file so Claude can find it when needed."
> 그리고 결정론적 부분표본 `--fast`(1% 또는 10%): "deterministic per-agent but random across VMs, so Claude still covers all files
> but each agent can perfectly identify regressions."
> 저자의 메타 교훈: "I was writing this test harness for **Claude** and not for myself."

**HERE 적용:** ① `interference.py`(110초)는 지금 테스트 스위트 밖이다 → **결정론적 페어 부분표본 `--fast`** 로
스위트에 넣고, 전수는 W3 최종 게이트에서. ② 렌더/FEA 로그는 요약 1줄 + 상세는 `outputs/_*.log`(이미 부분 시행 중).

---

### A12. **평가셋 + 채점 루브릭**을 만든다 (약 20 케이스면 충분) — 노력 M

**출처:** [multi-agent research system](https://www.anthropic.com/engineering/multi-agent-research-system)
> 실사용을 대표하는 **약 20개 테스트 케이스**로 시작하라. 프롬프트 변경이 30~80% 성능 변동을 만들기 때문에
> 소수 케이스로도 변화가 보인다. LLM-judge 루브릭 5축(사실 정확도 / 인용 정확도 / 완전성 / 출처 품질 / 도구 효율),
> 0.0~1.0 점수 + pass/fail. 자동평가가 놓친 것을 사람 평가가 잡았다(SEO 콘텐츠가 학술 PDF보다 상위).

**HERE 적용 — "산출물 품질"을 처음으로 측정 가능하게:** `car/tests/test_delivery.py` (또는 판정 스크립트) 5축 —
① 사이트/스펙시트의 모든 수치가 `derive()` 재계산과 일치, ② 모든 이미지가 현재 매니페스트 해시와 일치(스테일 0),
③ 모든 계수가 COEFFICIENTS 라벨 보유, ④ VALIDATION의 모든 REQ가 evidence 링크 보유,
⑤ "정직한 한계" 절 존재. 케이스 20개 = 대표 파라미터 조합(모터토크/질량/휠지름 스윕)으로 전 파이프라인 재실행.

---

### A13. 스펙이 원본, 코드는 파생물 — 노력 M

**출처:** [Spec-driven development with AI (GitHub Blog)](https://github.blog/ai-and-ml/generative-ai/spec-driven-development-with-ai-get-started-with-a-new-open-source-toolkit/),
[github/spec-kit](https://github.com/github/spec-kit) (Specify → Plan → Tasks → Implement 4단계)
> "Specifications serve as the authoritative source of truth, with code as a derived artifact."

**HERE 적용:** 우리는 **코드 레벨 SSOT(`derive()`)는 있으나 요구사항 레벨 SSOT가 없다.**
AUTONOMOUS_QUEUE의 "헌법 6개"가 사실상 요구사항인데 산문으로만 존재해 코드와 조용히 어긋난다
(실제로 `driveline_pla.py` 는 docstring에 트랙션 캡/spur 를 선언했지만 이 문서 작성 시점의 `derive()` 본문에는
`T_cap` 계산이 없다 — G1 진행 중이므로 **결함이 아니라 in-flight** 이지만, 정확히 이 종류의 간극을 잡는 게
requirements.json 의 존재 이유다). → 헌법 6개를 (C) 의 REQ-ID로 승격.

### A14. 사람용 수용 산출물과 기계 검증을 **둘 다** 유지 — 노력 0(유지), 경고

**출처:** 게임개발 서베이의 대표 실패모드.
> "Tests passed. The code compiled. The game launched. And the game was unplayable."
수치 예: 60초간 데미지 0, 레벨업 3.9초 간격(적정 10~30초) — **검증은 통과했으나 체감이 실패**.

**HERE 적용:** 우리 동형 실패는 "어서션 24/79 전부 통과했는데 차가 구리다"(= AUTONOMOUS_QUEUE 가 진단한
렌더 품질·플레이스홀더 형상). 즉 **기하 어서션은 필요조건이지 충분조건이 아니다.**
사람 판단용 산출물(고품질 렌더 + 인터랙티브 뷰어 = G4)을 **품질 게이트의 정식 항목**으로 승격하고,
"렌더로 형상 판단 금지"는 **수치 검증을 대체하지 말라**는 뜻으로만 유지하라(둘은 배타가 아니다).

---

### A15. 규모 한계에 대한 정직한 참고치 `[미검증·단일출처]`

게임개발 서베이는 프로젝트가 **약 3만 줄**을 넘으면 취약해지고, 긴 리팩터는 **약 40분** 뒤 "이미 고친 파일을
잊는다"고 보고한다. 단일 출처·비정량 관측이므로 설계 근거로 쓰지 말고, **모듈을 단일목적으로 유지하고
모든 수치를 derive() 경유로** 라는 기존 규칙의 보강 근거로만 쓴다.
출처: [Claude Code for Game Development](https://chierhu.medium.com/claude-code-for-game-development-7a88fcd19992)

---

## B. 차량·프린트 설계 채택목록 (숫자 + 출처, 우리 상수와 대조)

> 각 항은 **[수치] — [출처] — [우리 값과의 대조/판정]** 형식. 판정은 `일치확인` / `보강필요` / `충돌`.

### B-1. 구조용 PLA 출력값 — 벽이 인필을 이긴다

| 수치 | 출처 | 신뢰도 |
|---|---|---|
| **벽(퍼리미터)이 인필보다 지배적.** 같은 질량이면 퍼리미터를 늘린 후크가 인필을 늘린 것보다 **약 22 % 강했다** | [3dprinting.com 정리(CNC Kitchen 시험)](https://3dprinting.com/how-to/how-to-get-stronger-fdm-3d-prints/) | 실측(UTM) |
| **후크 파괴하중 실측**(SpoolWorks PLA, 0.4 노즐, 0.16 mm 층): 퍼리미터 2겹 = **20 kg**, 4겹 = **33 kg**, 3겹@폭133 % = **37 kg**, 2겹@폭200 % = **39 kg** | [CNC Kitchen — extrusion width](https://www.cnckitchen.com/blog/the-effect-of-extrusion-width-on-strength-and-quality-of-3d-prints) | 실측 n=3 |
| **층간접착 최적 압출폭 ≈ 노즐지름의 150 %** (90~250 % 시험) | 동일 | 실측 |
| 구조부 퍼리미터 **3~4겹 최소, 까다로운 형상 5~6겹**, 그 이상은 "rarely necessary" | [Prusa KB](https://help.prusa3d.com/article/layers-and-perimeters_1748) | 벤더 |
| 인필 10~20 % 권장, **40 % 초과는 "very little sense"** | [Prusa blog](https://blog.prusa3d.com/everything-you-need-to-know-about-infills_43579/) | 벤더 |
| 질량 **40 % 감소 → 인장강도 56 % 손실** (강도가 질량보다 빨리 떨어진다) | [PMC12300561](https://pmc.ncbi.nlm.nih.gov/articles/PMC12300561/) | 피어리뷰 |
| **브릭레이어 슬라이싱: PLA 944 N → 1072 N (+14 %)** (0.25 mm 층, 4겹, 인필 0) | [CNC Kitchen — brick layers](https://www.cnckitchen.com/blog/brick-layers-make-3d-prints-stronger) | 실측 |
| **이방성: Z 강도가 XY의 20~60 %**(최적화 시 60~80 %). 구체 예 HT-PLA XY 약 43 MPa vs Z 약 20 MPa(≈47 %) | [Snapmaker](https://www.snapmaker.com/blog/how-strong-are-3d-printed-parts/), [Wevolver](https://www.wevolver.com/article/3d-printer-filament-strength-chart-understanding-strength-toughness-and-print-behavior) | 벤더/2차 |
| FDM PLA 실측: **E = 2810 ± 40 MPa, 인장강도 60 ± 2 MPa** | [PMC8122657](https://pmc.ncbi.nlm.nih.gov/articles/PMC8122657/table/polymers-13-01361-t003) | 피어리뷰 |
| PLA 압축: **48~62 MPa**, 층 0.1 mm → 52.5 MPa vs 0.3 mm → 39.9 MPa (**두꺼운 층 = 24 % 손해**) | [ScienceDirect S2238785422015824](https://www.sciencedirect.com/science/article/pii/S2238785422015824) | 피어리뷰 |

**→ 우리 값 대조**
- `vehicle.py: INFILL_PRINT = 0.35` (주석 "벽 3겹 + 인필 25 %") — **보강필요.** 문헌 일치 방향은
  **인필을 낮추고 퍼리미터를 늘리는 것**(4~6겹). 질량 폼팩터로서의 0.35 는 유지하되, **BOM/프린트 설정 문서에는
  "인필 %"가 아니라 "퍼리미터 겹수"를 1차 파라미터로 적어야** 실제 강도와 문서가 일치한다.
- **노즐:** 150 kg 차량 부품을 0.4 mm 노즐로 뽑는 것은 비합리적이다. **0.6~0.8 mm 노즐 + 폭 150 %** 가
  강도·시간 양쪽에서 유리(위 압출폭 실측). BOM의 6047 프린트시간 추정에 직결되는 항목.

### B-2. **최대 충돌: PLA 크리프 · Tg — 이 프로젝트의 진짜 물리 한계**

| 수치 | 출처 | 신뢰도 |
|---|---|---|
| **PLA 는 시험한 7종(PLA/ABS/ASA/TPLA/CPE/Nylon/PC) 중 크리프 최악.** ASTM D2990-17 기준. 하중이 온도보다 지배적 | [Ryan Dynamics](https://www.ryandynamics.com/insight/materialcreep/) | 실측·표준참조 |
| 항복의 **1/4(약 4.6 MPa)에서는 약 30일간 크리프 관측 안 됨. 3/8·1/2 에서는 5~10일 내 뚜렷한 크리프** | 크리프 문헌 검색분 — **원논문 직접 확인 실패** | `[미검증]` |
| 100 % 인필 프린트 PLA 정적설계 **권장 기준값 22 MPa** (≈ UTS 60/2.7) | [Ezeh & Susmel, Wiley mdp2.45](https://onlinelibrary.wiley.com/doi/full/10.1002/mdp2.45) | 피어리뷰(초록) |
| **90 ℃ 2 h 어닐링이 크리프 저항 최대** (결정화도 상승) | [ScienceDirect S0997753825002475](https://www.sciencedirect.com/science/article/abs/pii/S0997753825002475) | 피어리뷰 |
| **PLA Tg 55~60 ℃**, 열변형온도(HDT) 약 75 ℃ | [3D Solved](https://3dsolved.com/3d-filament-glass-transition-temperatures/), [EngineerDog](https://engineerdog.com/2017/01/07/a-practical-guide-to-fdm-3d-printing-gears/) | 확립 |
| **주차 차실 온도는 외기보다 10~20 ℃ 높고, 더운 날 50~60 ℃ 에 접근·초과** | [3D Printerly](https://3dprinterly.com/will-pla-petg-or-abs-melt-in-a-car-or-the-sun/) | 2차 |
| PETG Tg 80~95 ℃ / ABS·ASA 약 105 ℃ | 동일 | 확립 |
| PLA 직사광 노출 시 **수 주 내 변색, 1~3개월 내 취화** | [3DISM](https://3dism.org/how-uv-exposure-affects-your-3d-printed-parts/) | 커뮤니티·일관 |

**→ 우리 값 대조: 판정 `충돌`(가장 중요한 항목)**
- 우리 연속하중 허용 **17.0 MPa** 은 base 85 × duty 0.20 으로 유도됐다. 그런데 위 문헌은
  **지속하중 PLA 를 항복의 약 1/4(4~5 MPa)** 로 낮추라고 시사한다. 두 값이 **3~4배** 차이 난다.
- **정직한 분해가 필요하다.** 17.0 MPa 은 **기어 이빨(간헐·회전 접촉)** 사이징 맥락에서 유도된 값이고,
  프레임·서스펜션 암·마운트처럼 **150 kg 을 상시 지지하는 부재**에는 같은 값을 쓰면 안 된다.
  → **제안: 허용응력을 하중유형별로 분리한다.**
  `sigma_gear_bending`(회전·간헐, 현 17.0 유지) / **`sigma_sustained`(정하중, 4~6 MPa 대역)** /
  `sigma_static_peak`(단발 최대, ≤22 MPa). `pla_allowable()` 에 `load_type` 인자를 추가하는 형태.
  이건 계수 하나 바꾸는 게 아니라 **부재 치수가 바뀌는 변경**이므로 사용자 보고·승인 대상이다.
- **열:** 주차 차실 50~60 ℃ 는 PLA Tg 55~60 ℃ 와 **정면으로 겹친다.** "결정1 전부 PLA" 는 사용자 확정사항이라
  변경 제안이 아니라 **한계 고지**로 문서화해야 한다 — REQ `req~pla-thermal~1`(C-7)이 그 자리다.
  완화책 3가지(비용순): ① **90 ℃ 어닐링**(위 논문, 무료에 가깝다) ② 직사광 부위 도장/UV 클리어
  ③ 하중경로 부재만 PETG/ASA 로 예외(사용자 결정 필요 — **현 헌법과 충돌하므로 임의 변경 금지**).

### B-3. 프린트 기어 실무 — 백래시 · 필렛 · 이폭 · 잇수

| 수치 | 출처 | 신뢰도 |
|---|---|---|
| **루트필렛 0.3~0.4 × 모듈** 이 플라스틱 기어 권장대역(대안 0.1~0.6×m). 타원 필렛이 최저 응력, 트로코이드 +2.66 %, 바이오닉 +5.73 %, 완전라운드 +2.62 % | [Gear Solutions — root fillet design](https://gearsolutions.com/features/effect-of-tooth-root-fillet-design-on-plastic-gear-tooth-root-stress/) | 산업 피어리뷰급 |
| **이폭 = 6~10 × 모듈** | [meta-matic 기어 가이드](https://meta-matic.com/en/3d/spur-gear/guide/) | 실무표준 |
| **이폭 ≥ 3~5 × 원피치**(= 9.4~15.7 × m) | [EngineerDog](https://engineerdog.com/2017/01/07/a-practical-guide-to-fdm-3d-printing-gears/) | 실무 |
| 프린트 기어 실측 파괴토크(m2, 이폭 12 mm): **ASA 36 N·m ≈ PLA 35 ≈ PLA-CF 33 > ABS 27 > PETG 26 > Nylon 20** | [HowToMechatronics](https://howtomechatronics.com/how-it-works/how-to-3d-print-gears-the-ultimate-guide/) | 실측 |
| 같은 시험에서 **헤링본 36 N·m > 헬리컬 34** — 헤링본이 최강 치형. 소음은 헤링본 74 dB < 스퍼 77 dB, 효율은 스퍼가 최고 | 동일 | 실측 |
| 백래시 실측(16:1 프린트 감속기, m1.5, 17T/34T): 스퍼 **151 arcmin**, 헬리컬 175, 헤링본 168. 단일쌍(m2.5, 20T) 10 cm 반경: 스퍼 2.5 mm > 헤링본 1.8 > 헬리컬 1.5 | 동일 | 실측 |
| FDM 기어 클리어런스 **0.4 mm 권장**(락업 방지) | [Instructables — FDM gears](https://www.instructables.com/A-Practical-Guide-to-FDM-3D-Printing-Gears/) | 실무 |
| 프린트인플레이스 헤링본 예제가 **0.2 mm(튜닝된 프린터) / 0.5 mm(비튜닝)** 두 변형을 제공 | [Printables 932245](https://www.printables.com/model/932245-herringbone-gear-print-in-place-example) | 실물 프로젝트 |
| 모듈 스케일 규칙: m1 → 중심거리 +0.2 mm, m2 → +0.15~0.2, **m3 이상은 공칭**(물리면 +0.1) | [3dput 공차 가이드](https://3dput.com/complete-guide-to-3d-printing-tolerances-and-fit-getting-perfect-clearance-for-moving-parts/) | `[경험칙]` |
| 20° 압력각 무언더컷 최소 잇수 **17T**. 대안 기준: 간섭없음 최소 13T@20°, **9T@25°**. **25° 압력각이 프린트에 유리**(루트 두꺼움) | [meta-matic](https://meta-matic.com/en/3d/spur-gear/guide/), [EngineerDog](https://engineerdog.com/2017/01/07/a-practical-guide-to-fdm-3d-printing-gears/) | 기어이론/실무 |
| **맞물림 잇수를 서로소로**(15&31 O, 15&30 X) — 마모를 전 이빨에 분산 | [EngineerDog](https://engineerdog.com/2017/01/07/a-practical-guide-to-fdm-3d-printing-gears/) | 실무 |
| 기어 프린트: **벽 5겹 이상이 가장 중요한 설정**, 인필 최소 35 %(중요부 100 %). 층높이 ≤0.16 mm, 기어축을 Z 로(눕혀서) | [HowToMechatronics](https://howtomechatronics.com/how-it-works/how-to-3d-print-gears-the-ultimate-guide/), [meta-matic](https://meta-matic.com/en/3d/spur-gear/guide/) | 실무 |
| **이빨 뒤 솔리드 백킹 벽**이 이빨 강도를 크게 높인다(캔틸레버 길이 단축) | [EngineerDog](https://engineerdog.com/2017/01/07/a-practical-guide-to-fdm-3d-printing-gears/) | 실무 |

**→ 우리 값 대조**
- **루트필렛 0.38·m: `일치확인`.** 권장대역 0.3~0.4×m 정중앙. FEA(Kt 1.60~1.89)와 문헌이 서로를 지지한다.
- **헤링본 채택: `일치확인`.** 실측에서 최강 치형이자 최저 소음. 사이징의 1.15 보너스에 외부 근거가 생겼다
  (다만 1.15 라는 **수치 자체**의 출처는 여전히 없다 — COEFFICIENTS 에 ESTIMATE 유지).
- **이폭 b = 4·m (`K_FACE = 4.0`): `보강필요`.** 두 실무 규칙 모두 우리보다 크다 —
  m5.5 기준 6~10×m = **33~55 mm**, 3~5×원피치 = **52~86 mm** 인데 현재 b = 22 mm.
  이폭은 **응력뿐 아니라 자기발열(B-4)의 지배 인자**다. K_FACE 상향은 질량·프린트시간 증가를 부르므로
  **트레이드 수치를 내서 사용자 보고**할 사안(K_FACE 4 → 6 이면 기어 질량 1.5배).
- **백래시 0.30/0.40/0.45 mm: `보강필요`(느슨한 쪽).** 모듈 스케일 규칙은 m3 이상에서 **공칭**을 권하고,
  튜닝된 프린터 예제는 0.2 mm 를 쓴다. 우리 값은 "비튜닝 프린터" 대역이다.
  → **행동:** 값을 임의로 낮추지 말고, **프린터 실측 치수오차를 측정하는 캘리브레이션 쿠폰**을 BOM/문서에 넣고
  `backlash = f(측정오차)` 로 문서화하라. 백래시는 구동계 러시·충격하중과 직결된다.
- **17T 피니언: 마진 0.** 20° 무언더컷 하한과 **정확히 같다.** 25° 압력각 채택 또는 양의 전위로 마진 확보 검토.
- **차동 24T/16T: `보강필요`.** 24 와 16 은 **공약수 8** 을 가진다 → 같은 이빨쌍이 반복 접촉해 마모가 집중된다.
  **25T/16T(서로소)** 로 바꾸면 비가 1.5625(현 1.5)로 약간 변할 뿐이고 마모 분산 이득이 크다. 사용자 결정 항목.
- **감속비 17/47 = 서로소: `일치확인`.**

### B-4. 프린트 기어의 **진짜 사망원인 = 자기발열**

| 수치 | 출처 |
|---|---|
| Onyx(CF-PA66) 기어 m1·20T·이폭 6 mm: **1.1 N·m → 627만 사이클**(루트 피로파단), **1.3 N·m → 205만**, **1.5 N·m → 6만 사이클, 약 103.5 ℃ 에서 용융 파손** | [PMC11269922](https://pmc.ncbi.nlm.nih.gov/articles/PMC11269922/) |
| 같은 연구: 최적화 기어 운전온도 **약 45 ℃**, 비최적화 **122.7 ℃ 로 파손** | 동일 |
| 최대 플랭크 마모 0.186 mm / 486만 사이클. **VDI 허용 마모한계 = 모듈당 0.1~0.2 mm** | 동일 |
| PET-G 스퍼·헤링본(m2, 25T, 100 % 인필): **2.5만 사이클(키오스크 1년치) 후 형상변화 1 % 미만.** 헤링본이 토크 안정, 스퍼는 마모·토크피크 변동 증가 | [PMC10456592](https://pmc.ncbi.nlm.nih.gov/articles/PMC10456592/) |
| igus 시험대(m1, 30T, 2.25 N·m, 64 rpm): **PLA·PETG 가 iglidur 대비 훨씬 일찍 파손** | [igus test laboratory](https://www.igus.eu/3d-printing/material/test-laboratory) (벤더, 상대순위만 신뢰) |

**→ 함의(정직하게 무겁다):** 토크 **36 % 증가가 수명을 100배 단축**시켰고, 파손 모드는 **용융**이었다.
Onyx 는 약 103 ℃ 에서 죽었는데 **PLA 는 그 절반(55~60 ℃)에서 물러진다.**
→ 우리 REQ 에 **듀티(연속운전 시간)·기어 운전온도 한계**가 있어야 한다. 현재 `duty="continuous"` 는
**응력 감가만** 하고 **온도는 모델링하지 않는다.** `brake_thermal.py` 패턴을 그대로 기어박스 열모델에 재사용할 수 있다
(입력: 손실 = (1-η)×전달동력, 방열면적, 대류). 이건 **새 해석 1건**으로 VALIDATION 에 줄이 하나 늘어난다.
→ **마모 판정기준도 확보됐다:** VDI 모듈당 0.1~0.2 mm ⇒ **m5.5 에서 허용마모 0.55~1.1 mm** = 교체주기 정의 가능.

**윤활 — 한 항목이 기어박스를 살린다**
- **석유·광유계 윤활유는 플라스틱을 침식**하고, **리튬·칼슘 비누기 그리스도 광유를 함유해 환경응력균열(ESC)을 유발**한다.
  **실리콘(PDMS)·PAO 합성유가 사실상 모든 엔지니어링 플라스틱과 화학적으로 무해**하며,
  **PTFE 충전 실리콘 그리스가 최선.** **MoS2(몰리)·흑연은 피할 것**(몰리는 나일론 분해를 촉매).
  출처: [Machine Design — lubricating plastic gears and bearings](https://www.machinedesign.com/materials/article/21831576/lubricating-plastic-gears-and-bearings)
  → BOM 에 그리스 품목을 **"PTFE 충전 실리콘 그리스"** 로 명시하라. (일부 메이커 가이드의 "화이트 리튬 그리스"는 **틀린 조언**이다.)
- 반대증거 1건: **전 PLA 스퍼기어 자전거 구동계가 무윤활로 20 km/h 주행에 성공**(저자는 넉넉한 이폭 덕으로 봄).
  단, 저자 스스로 "a hack, not a reliable form of transportation" 라고 평가.
  [Hackaday — PLA gears fail to fail](https://hackaday.com/2025/10/10/pla-gears-fail-to-fail-in-3d-printed-bicycle-drivetrain/) — 일화 1건.

### B-5. TPU — 스프링·타이어

| 수치 | 출처 |
|---|---|
| **TPU 95A: E ≈ 9.8 MPa, 인장강도 최대 약 55 MPa, 파단신율 최대 560 %** | [TPU 95A 자료(Ultimaker TDS 기반)](https://dwartindustries.com/guide/material-guide/tpu-95a/) |
| **TPU 격자 압축탄성률: 허니컴 10.8~10.7 MPa / 자이로이드 7.5~7.3 MPa** (TPU 함량 29.7 % / 37.0 %), 플래토 응력 허니컴 4.5~4.3 / 자이로이드 4.1~4.0 MPa | [PMC8433625](https://pmc.ncbi.nlm.nih.gov/articles/PMC8433625/) |
| 같은 연구: **허니컴이 강성 +30 %, 강도 +25 %, 에너지흡수 +42 %.** 그러나 **24 h 후 잔류변형은 허니컴 46 %(zx)/21 %(yx) vs 자이로이드 31 %/12 %** | 동일 |
| 자이로이드는 **거의 등방성**, 허니컴은 강한 이방성 | 동일 |
| TPU 허니컴 에너지흡수체(육각셀 외곽 5.5 mm, 벽 0.5 mm, 높이 20 mm): TPU 95A 육각이 약 1.5 MPa, **비에너지흡수 0.91 J/g. 3회 압축 후에도 육각은 형상 유지, 원형홀 변형은 응력집중부 벽 파단** | [PMC12656569](https://pmc.ncbi.nlm.nih.gov/articles/PMC12656569/) |
| **TPU 95A 는 반복압축에서 피크응력이 회차마다 감소** = 피로·소성변형 누적 | [ScienceDirect S0142941824003465](https://www.sciencedirect.com/science/article/pii/S0142941824003465) |
| **더 무른 TPU 가 압축영구변형(set)이 더 작다**(1회차↔4회차 에너지흡수 차이가 작음) | [MDPI 13-20-3551](https://www.mdpi.com/2073-4360/13/20/3551) |
| 출력속도 한계: 85A **15~20 mm/s**(다이렉트 전용), 90A 20~30, **95A 25~40**, 98A 30~50 | [spoolhound TPU hardness guide](https://spoolhound.com/tpu-hardness-guide) (벤더) |
| **에어리스 TPU 휠 실물(Dr. E 127 mm, esk8): 95A, 바디는 자이로이드 인필, 사이드월은 42 % 허니컴 보강, 트레드 지그재그 230개, 휠당 약 18 h 출력(MK3S+), M5×45 볼트 조립** | [esk8 forum](https://forum.esk8.news/t/dr-e-127mm-tpu-wheels-3d-print-kit-for-electric-skateboards-esk8/75752) |
| **같은 프로젝트의 실패→수정 이력: 사이드월 인필 부족 시 16 km 미만에서 파손. 사이드월 42 % 허니컴으로 파손 소멸** | 동일 |

**→ 우리 값 대조**
- **TPU 블록 스프링(결정1): 설계 앵커 확보.** 스프링률은 **압축탄성률 약 10 MPa @ 상대밀도 약 30 %**(허니컴)
  또는 **약 7.5 MPa**(자이로이드)에서 출발하라. `k = E_eff · A / h` 로 1차 사이징 가능 → **derive() 에 넣을 수 있다.**
- **패턴 선택 트레이드가 명확하다:** 승차높이 복원이 중요하면 **자이로이드**(잔류변형 31/12 % < 허니컴 46/21 %),
  에너지흡수·강성이 중요하면 허니컴. **서스펜션 스프링은 복원이 생명이므로 자이로이드 권장.**
- **`보강필요`: TPU 스프링은 시간에 따라 물러지고 set 이 남는다.** REQ 에 **"차고 저하 허용치 + 교체주기"** 를 넣어야
  정직하다. 그리고 반직관적 결과 — **set 저항은 85A 가 95A 보다 낫다.** 다만 85A 는 15~20 mm/s 로만 뽑히므로
  대형 블록에선 출력시간이 비현실적 → **95A + 자이로이드 + 여유 단면**이 실용 최적점으로 보인다.
- **프린트 타이어(`INFILL_TIRE = 0.35`): `보강필요`.** 실물 검증된 배분은 **균일 35 %가 아니라
  트레드/바디는 낮게, 사이드월은 42 % 허니컴**이다. 사이드월 인필 부족이 **실제 파손 원인**으로 문서화돼 있다.

### B-6. 실물 프린트 차량 레퍼런스 — 특히 **Jellybean3D**(우리와 가장 가까움)

| 항목 | 수치 | 출처 |
|---|---|---|
| **Jellybean3D** — 완전 오픈소스 프린트 DIY 전기차 | **목표 차량중량 75~85 kg**(그중 프린트 부품 35~45 kg), **최고속도 45~50 km/h**, 모터 **1000~1500 W**, **추정 출력시간 500~600 h** | [Endless Sphere 스레드](https://endless-sphere.com/sphere/threads/fully-3d-printed-diy-electric-car.109070/), [Printables](https://www.printables.com/model/46729-3d-printed-diy-electric-car-the-jellybean3d) |
| 재료 구성 | 바디 PLA·PETG, 일부 소형부품 나일론, **핵심부에 알루미늄 브래킷으로 보강·하중분산** | 동일 |
| 분할·접합 | 대형 패널을 인쇄가능 조각으로 전략 분할 → 맞물림 + 접착 또는 플라스틱 용접. 한 빌더는 **에폭시 접합 후 카본파이버 오버레이** | 동일 |
| 설계자 자신의 단서 | *"PLA, PETG, plastic in general is probably not the best material to make a self-supporting structure"* | 동일 |
| 커뮤니티 비판 | 진동·응력사이클·UV·온도로 인해 **수명이 "수십~수백 마일" 수준일 것**, 코너링/제동 비틀림하중과 포트홀 충격에 특히 의문 | 동일 (전문가 의견, 실측 아님) |
| **주행 가능 프린트 고카트 V2.1** | **82 kg / 183 cm 운전자로 시험**, 구조강도 확인. 프론트 휠 어셈블리는 **PETG-CF + TPU** | [MakerWorld 1644666](https://makerworld.com/en/models/1644666-drivable-3d-printed-mario-kart-go-kart-v2-1) |
| 카트 커뮤니티 재료 합의 | 견고한 카트 부품은 **PETG/ABS/나일론/PC 또는 그 충전재 버전 — PLA 는 아니다** | [KartPulse 포럼](https://forums.kartpulse.com/t/how-well-do-3d-printed-plastic-parts-hold-up-on-a-kart/6382) `[검색 경유, 직접 접속 403]` |
| 박벽 압축 | **PETG 가 PLA 보다 파괴 저항·에너지흡수 우수** → 프린트 기둥/롤구조엔 PETG | [PMC12297988](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC12297988/) |
| 파손 유발요인 | **날카로운 내부 코너가 균열 개시점** → 필렛/챔퍼 필수 | [XDA](https://www.xda-developers.com/3d-print-failure-taught-valuable-lessons/) |
| RC 서스펜션 암 격자 최적화 | 솔리드 vs 격자 형상의 FEA + 굽힘·주파수응답 실험 벤치마크 | [Springer s40964-023-00439-2](https://link.springer.com/article/10.1007/s40964-023-00439-2) |

**→ 우리 값 대조 (가장 유용한 외부 좌표)**
- Jellybean3D 는 **우리와 같은 클래스**(45~50 km/h, 1인승, 프린트 바디)인데 **차량 75~85 kg** 이다.
  우리 "150 kg(사람 포함)" 은 같은 대역이고 타당하다. **다만 그들도 알루미늄 브래킷을 남겼다 —
  "금속 제로"는 문서화된 선례가 없는 영역**이라는 뜻이다. 이건 헌법(결정1) 변경 사유가 아니라
  **VALIDATION 의 "미검증 한계"에 반드시 적어야 할 사실**이다.
- **프린트 시간:** Jellybean3D 500~600 h vs 우리 BOM **6047 h**. 10배다. 부품 수·크기 차이일 수 있으나
  **BOM 추정식(g/hr)과 노즐 가정(B-1)을 재검토할 강한 신호**다. 0.6~0.8 mm 노즐 가정만으로도 큰 폭 감소가 예상된다.
- **82 kg 운전자 고카트**가 현재 문서화된 최고 실증 하중이다. 우리 150 kg 은 그 약 1.8배 — **외삽 구간**이며,
  이 사실 자체가 REQ 의 정직성 항목이다.

### B-7. 체결·조인트 — 볼트 베어링압이 지배한다

| 수치 | 출처 |
|---|---|
| **PLA 인발: 열삽입 인서트 205 kg(≈2010 N) vs 탭 가공 163 kg(≈1600 N)** — 인서트가 약 26 % 강함 | [Hackaday 정리(CNC Kitchen)](https://hackaday.com/2019/12/12/are-you-getting-your-moneys-worth-from-threaded-inserts/) |
| **PETG M3 인발(4겹·100 % 인필, n=3): 직결 나사 118 kg / 열삽입 119 kg / 헬리코일 120 kg / 측면 너트 86 kg / 하단 너트 166 kg** | [CNC Kitchen — helicoils, inserts, nuts](https://www.cnckitchen.com/blog/helicoils-threaded-insets-and-embedded-nuts-in-3d-prints-strength-amp-strength-assessment) |
| **토크아웃(같은 시험): 인서트 3 N·m / 너트 2 / 직결 1 / 헬리코일 1** | 동일 |
| **보스 지름 = 인서트 지름의 2~3배**(지름 커질수록 배수 감소) | [SPIROL 백서](https://www.spirol.com/resources/white-papers/how-to-design-the-proper-hole-for-heat-ultrasonic-inserts/) |
| 인서트 홀 지름: **M3 → 4.0~4.2 mm, M4 → 4.6~4.8, M5 → 5.5~5.8** | [InsertGuide](https://insertguide.com/guides/heat-set-insert-hole-size/) |
| **볼트 머리·너트 아래 면압이 피체결재 압축항복을 넘으면 크리프로 프리로드가 소실된다** | [SDC Verifier — bolt stress](https://sdcverifier.com/structural-engineering-101/bolt-stress-calculations/) |
| 와셔 지지면적 관례: 체결구 머리 OD + **와셔 두께의 2배**(45° 원뿔), 와셔 두께 약 4.8 mm 초과 시 와셔 OD 직접 사용 | [Eng-Tips 스레드](https://www.eng-tips.com/threads/bearing-area-under-a-washer/395214/) |
| PLA 단일랩 에폭시 접합 최대인장력 **2690~3375 N**, 최적은 **80 ℃ 1 h 경화** | [PMC11946243](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC11946243/) |
| ASA·Nylon-12-CF 랩조인트에서 **시아노아크릴레이트가 에폭시를 크게 상회(약 4:1 비율)** | [ScienceDirect S0143749620300646](https://www.sciencedirect.com/science/article/abs/pii/S0143749620300646) — **원 검색요약이 kN 로 표기했으나 랩전단 쿠폰에는 비현실적. 절대값 말고 비율만 신뢰** `[단위 미검증]` |
| 도브테일은 접착에 의존하지 않는 기계적 인터록. **길이방향 1~2° 테이퍼**를 주면 삽입은 쉽고 마지막에 마찰고정 | [Formlabs](https://formlabs.com/blog/how-to-3d-print-interlocking-joints/) |
| 접합면은 **사포로 광택층 제거**해 접착면적 확보 | [Formfutura 본딩 가이드](https://formfutura.com/blog/ultimate-bonding-guide/) |

**→ 우리 값 대조 — 핵심 통찰 2가지**
1. **인발 하중에서는 "하단 포켓 너트"(166 kg)가 열삽입 인서트(119 kg)를 40 % 이긴다. 토크에서는 인서트가 3배 이긴다.**
   → **하중 방향으로 골라라.** 서스펜션 암 인장 조인트 = 관통볼트 + 하단 너트, 커버·하우징 = 인서트.
   현재 BOM 은 인서트 위주로 보이는데, **최고하중 조인트는 관통볼트로 바꾸는 게 근거 있는 개선**이다.
2. **볼트 조인트를 지배하는 것은 볼트가 아니라 PLA 면압이다.** PLA 압축항복 약 69 MPa 이지만
   **지속하중 허용은 4~5 MPa 대역**(B-2)이다. → **모든 관통볼트에 대형 와셔**(OD ≈ 볼트지름 3~4배)가 필요하고,
   **재조임(re-torque) 절차**가 조립 문서에 들어가야 한다. 이건 `req~joint-sf~1` 의 검증 성공기준에 직접 들어갈 수치다.
3. **에폭시 최적경화 80 ℃ 는 PLA Tg 를 넘는다** — PLA 부품을 그 조건으로 경화하면 변형된다.
   저온경화(강도 손실 수용) 또는 부재 변경이 필요. 대형 바디 분할접합 계획에 직접 영향.

---

## C. 요구사항 추적 매트릭스 — 스키마 + 시드 REQ (VALIDATION.md 격상용)

### C-0. 근거가 된 1차 문서 (문서번호 실사 확인됨)

| 문서 | 확인된 정체 |
|---|---|
| **NASA/SP-2016-6105 Rev2** — NASA Systems Engineering Handbook | 표지 확인: "supersedes SP-2007-6105 Rev 1". [PDF](https://www.nasa.gov/wp-content/uploads/2018/09/nasa_systems_engineering_handbook_0.pdf) |
| **NPR 7123.1D** (w/Change 2) — SE Processes and Requirements | 발효 2023-07-05, 만료 2028-07-05. [NODIS](https://nodis3.gsfc.nasa.gov/displayDir.cfm?Internal_ID=N_PR_7123_001D_&page_name=Preface) |
| **NASA-STD-7009B** — Standard for Models and Simulations | 승인 2024-03-05, 7009A 대체. [PDF](https://standards.nasa.gov/sites/default/files/standards/NASA/B/1/NASA-STD-7009B-Final-3-5-2024.pdf) |
| **ISO/IEC/IEEE 29148:2018** (2판) | [ISO](https://www.iso.org/standard/72089.html) |

> **중요 정정:** 흔히 인용되는 7009 "8개 신뢰도 인자(use history, people qualification 포함)"는 **7009A 구조**다.
> **7009B(2024)는 이를 재편**해 Capability Assessment 5인자 + Results Assessment 6인자 = **11인자**로 나눴고,
> use history / people 은 독립 인자에서 사라졌다(technical review 로 흡수). 우리 문서는 7009B 기준으로 쓴다.

### C-1. 검증방법(A/I/D/T) — 이 프로젝트에 치명적으로 중요한 구분

SEH §5.3 원문 요지:
- **Analysis** — 수학적 모델링·해석기법으로 예측. *"Analysis includes the use of modeling and simulation as analytical tools."*
- **Inspection** — 실현된 산출물의 시각적 검사. *"Inspection can include inspection of drawings, documents, or other records."*
- **Demonstration** — 상세 데이터 수집 없이 기능 발휘를 보임.
- **Test** — **실물 end product** 로 상세 데이터를 취득. 가장 자원집약적.

**따라서:**
- `derive()` 산출값을 pytest로 확인 = **Analysis** (모델 조작).
- build123d 기하 어서션(중심거리·필렛 존재·벽두께·간섭체적) = **Inspection** (기록·도면의 검사).
- **우리 프로젝트에 진짜 `Test` 는 하나도 없다.** pytest를 매트릭스에서 `Test` 로 표기하면 **범주 오류**이고,
  납품 리뷰어가 가장 먼저 잡을 항목이다. 이 구분을 지키는 것만으로 문서의 신뢰도가 갈린다.

**V&V 구분**(SEH 용어집): Verification = *"Did I build the product right?"*(사양 부합 증명) /
Validation = *"Am I building the right product?"*(의도한 목적 달성). 현재 VALIDATION.md 는 사실 **Verification 표**다.

### C-2. 요구사항 표 스키마 — `car/requirements.md` (8열)

| # | 열 | 근거 |
|---|---|---|
| 1 | **ID** | SEH Table 4.2-2 "Requirement ID" + 29148 §5.2.8 — *"Once assigned, the identification is unique — it is never changed ... nor is it reused."* 형식은 OpenFastTrace식 `req~<name>~<rev>`: **끝의 리비전 정수가 핵심**이다. 문장을 고치면 rev를 올리고, 옛 rev를 가리키던 증거 태그가 **자동으로 스테일로 드러난다.** |
| 2 | **Requirement** | SEH App.D "Shall Statement" + 29148 §5.2.4. shall 1개·긍정문·능동태·단수·측정가능(허용오차 포함). |
| 3 | **Rationale** | SEH Table 4.2-2 + SEH p.59. 이유·가정·지배 물리/규정. **우리에겐 이 칸이 `derive()` 공식의 유도근거가 사는 곳**이다(COEFFICIENTS.md 와 연결). |
| 4 | **Parent** | SEH "Traced from" + NPR 7123.1D SE 3.2 양방향 추적성. 부모 없으면 8열이 `derived` 여야 한다. |
| 5 | **Type** | 29148 §5.2.8 "Type": Functional / Performance / Physical / Safety / Regulatory / Constraint / Process. |
| 6 | **Source** | SEH App.D "Document"+"Paragraph". 우리는: `derive()` 심볼명, 규정 조항, 또는 `owner-decision`(헌법). |
| 7 | **V-Method** | SEH Table 4.2-2. **A / I / D / T 만.** 우리 분포 예상: A 약 60%, I 약 40%, T 0%. |
| 8 | **Status** | `draft / baselined / derived / TBR / retired`. SEH App.C.3 은 TBD 대신 **TBR**(최선추정치 + 근거 + 담당 + 마감)을 권한다. |

**의도적으로 뺀 열:** `Owner`, `Verification lead`(1인), `Priority/Risk/Difficulty`(트레이드 협상 없음).
이는 근거 있는 **테일러링**이지 생략이 아니다.

### C-3. 검증 매트릭스 스키마 — `car/verification.md` (9열)

| # | 열 | 근거 |
|---|---|---|
| 1 | **Req ID** | SEH Table D-1 "Requirement No." **리비전까지 일치**해야 한다. 불일치 = 스테일 증거 경보. |
| 2 | **V-Method** | SEH Table D-1 "Verification Method" (A/I/D/T). |
| 3 | **Success Criteria** | SEH Table D-1 "Verification Success Criteria". **가장 중요한 칸 = 숫자 임계치 = 곧 pytest assert 문.** 이 칸을 못 쓰면 그 요구사항은 29148 "Verifiable" 를 위반한 것이다. |
| 4 | **Evidence** | SEH Table D-1 "Results" — *"documents that contain the objective evidence that requirement was satisfied."* 우리는 pytest node id (`tests/test_geom3d.py::test_center_distance`) 또는 `outputs/fea/*.log`. |
| 5 | **Tool / Version** | SEH Table D-1 "Facility or Lab" 재해석 — **시뮬레이션 전용 프로젝트에선 해석 코드가 곧 시험설비다.** `CalculiX 2.x / build123d 0.x / FreeCAD 1.x` 기록. 7009B M&S 관리 인자가 요구. |
| 6 | **Input Pedigree** | NASA-STD-7009B Table 12 인자(2), 0~4. 재료물성·하중조건의 출처 등급 → **COEFFICIENTS.md 의 VALIDATED/LITERATURE/ESTIMATE 라벨을 그대로 0~4에 사상**하면 된다(이미 우리가 가진 자산). |
| 7 | **Credibility** | 7009B Table 8·9, `V:n / Val:n` 형식. |
| 8 | **Result** | `Pass / Fail / Open / Waived`. |
| 9 | **Date / Commit** | git SHA. 증거가 생산된 시점의 형상관리(NPR 7123.1D SE 3.2). |

**Table D-1 에서 뺀 열:** Document/Paragraph(요구사항 표 6열로 흡수), Phase(단일단계), Acceptance/Preflight(양산·비행 없음),
Performing Organization(1인), **Shall Statement(중복 금지 — 두 표가 조용히 어긋나는 전형적 경로)**.

### C-4. 신뢰도 정직성 선언 (7009B) — 이 프로젝트의 최대 무기

7009B M&S Validation 인자 레벨 정의(요지):
`1` = 개념적 검증(문제정의·개념모델·요구·사양이 옳고 충분) · `2` = 대표 시스템 실측 또는 **더 높은 충실도 M&S** 와 유리한 비교 ·
`3` = 실 시스템(RWS) 대표환경 실측 · `4` = RWS 운용환경 실측.
그리고 **레벨 1을 못 채우면 그 위 레벨은 허용되지 않는다.** Verification 인자는 `2` = 문서화된 검증 실무로
모든 구성요소·기능·연성을 평가, `3` = 엄밀(rigorous). **레벨 0 = "증거 불충분"** 이 항상 존재한다.

**→ VALIDATION.md 머리말에 넣을 문장(초안):**
> **M&S 신뢰도(NASA-STD-7009B 기준, 자체평가): Verification 2 / Validation 1.**
> Verification 2 — `derive()` 파생량 전량이 문서화된 어서션 스위트로 검사되고, FEA 3종이 독립 해석해와 대조된다.
> Validation 1 — 개념적 검증만 성립한다. **실물 시편·차량 실측 데이터(referent)가 존재하지 않으므로 레벨 2 이상은 주장할 수 없다.**
> 레벨 2로 올리는 최소 경로: (a) PLA 인장/굽힘 시편 ASTM D638/D790 실측, 또는 (b) CalculiX 결과를 상용 고충실도
> 솔버·공표 벤치마크와 대조. 그 전까지 이 문서는 **검증된 개념설계**이지 인증된 제품이 아니다.

이 "**Verification 높음 / Validation 낮음**" 비대칭은 시뮬레이션 전용 설계의 **정직한 서명**이고,
그것을 스스로 밝히는 편이 어떤 단일 점수보다 신뢰를 얻는다.

### C-5. 문구 규약 (표 맨 위에 1회 명시)

29148 §5.2.4(NASA SEH App.C.1 보다 엄격하고 구체적):
- **shall** = 요구사항(구속) · **will** = 사실·문맥 선언 · **should** = 목표(요구사항 아님) · **may** = 허용.
- **`must` 사용 금지**(요구사항으로 오해될 소지) · **`shall not` 금지**(긍정문으로) · **`shall be able to` 금지** · 능동태.
- 구문: `[조건] <주어>는 <동작/제약>을 <성능치·허용오차>로 shall`.
- **금지어(SEH App.C.4 원문 목록):** flexible, easy, sufficient, safe, ad hoc, adequate, accommodate, user-friendly,
  usable, when required, if required, appropriate, fast, portable, light-weight, small, large, maximize, minimize,
  robust, quickly, easily, clearly, 기타 `-ly` / `-ize` 어휘.
- 개별 요구사항 9특성(29148 §5.2.5): Necessary, Appropriate, Unambiguous, Complete, Singular, Feasible,
  **Verifiable**, Correct, Conforming. 집합 특성: Complete(집합에 TBD/TBS/TBR 없음), Consistent, Feasible,
  Comprehensible, Able to be validated.

### C-6. **증거는 코드 쪽에서 건다** (거의 공짜로 살아있는 추적성)

OpenFastTrace 규약을 도구 설치 없이 **표기법만** 채택한다.
- pytest docstring 첫 줄에 `# [utest->req~traction-cap~1]`
- `derive()` 안 각 산출 블록 위에 `# [impl->req~stage-module~1]`
- 20줄짜리 스크립트가 스위트를 grep → `verification.md` 1열과 대조 → **증거 없는 REQ / 리비전 불일치**면 실패 반환.
- 이 한 가지가 마크다운 표를 "3월에 죽은 예쁜 표"에서 **살아있는 추적 시스템**으로 바꾼다.
출처: [OpenFastTrace](https://github.com/itsallcode/openfasttrace) (ID 문법 `type~name~revision`),
[Doorstop](https://doorstop.readthedocs.io/en/latest/) (`derived` 플래그·`reviewed` 지문 아이디어),
[StrictDoc](https://strictdoc.readthedocs.io/en/latest/sphinx/strictdoc_01_user_guide.html) (요구사항 150개 넘으면 이걸로 이관 권장),
[sphinx-needs](https://sphinx-needs.readthedocs.io/en/latest/directives/need.html) (Sphinx 이미 쓸 때만).

**도구 판정: 지금은 도구를 설치하지 마라.** 마크다운 표 2개 + OpenFastTrace식 ID + pytest 태그 + 대조 스크립트.
요구사항이 150개를 넘거나 사람이 늘면 StrictDoc(파이썬, `UID/TITLE/STATEMENT/RATIONALE/RELATIONS` = NASA 7필드와 사실상 동형)로 이관.

### C-7. 시드 요구사항 24건 (헌법·코드에서 추출 — 그대로 붙여넣기 가능)

> 표기: `V`=검증방법(A/I/D/T), `P`=Parent. Source `owner`=사용자 확정결정(AUTONOMOUS_QUEUE 헌법),
> `derive`=`src/ev/driveline_pla.py:derive()`. **수치는 현 문서 값 — G1 랜딩 후 재확인 필요(TBR 표기분).**

| ID | Requirement (shall) | Rationale | P | Type | Source | V | Status |
|---|---|---|---|---|---|---|---|
| `req~design-mass~1` | 차량은 운전자 포함 **설계질량 150 kg** 을 기준으로 사이징 shall. | 전 PLA/TPU 구성의 상한. 트랙션 캡·프레임 하중의 입력. | — | Physical | owner(결정2) | A | derived |
| `req~top-speed~1` | 차량은 평지에서 **최고속도 40 km/h** 를 낼 수 있도록 감속비를 정 shall. | 저속 근거리 용도. EU L6e 45 km/h 하한 마진. | — | Performance | owner | A | baselined |
| `req~all-polymer~1` | 구조부품은 **PLA 또는 TPU** 로만 구성 shall(베어링·체결구 제외). | 사용자 확정(결정1). 금속 프레임 배제. | — | Constraint | owner(결정1) | I | baselined |
| `req~regulatory-envelope~1` | 차량 제원은 한국 **초소형자동차** 기준(정격출력 15 kW 이하, 3.6×1.5×2.0 m 이하, 차량중량 600 kg 이하) 이내 shall. | 향후 등록 경로 확보. 현 설계는 전 항목에 큰 여유. | — | Regulatory | 자동차관리법 시행규칙 별표1 | A | baselined |
| `req~traction-cap~1` | 구동계 설계 바퀴총토크는 **min(모터경로×KS, 트랙션 캡)** 으로 정 shall. 캡 = `mu·m·g·rear_frac·r` (0.75×150 kg×9.81×0.55×r → 약 **136.6 N·m**). | 타이어가 더 못 전달하는 물리 천장에는 안전율을 곱하지 않는다(존재하지 않는 하중 설계 방지). | `req~design-mass~1` | Performance | owner(결정2)/derive | A | TBR(G1 진행중) |
| `req~reducer-arch~1` | 감속기는 **평행축 스퍼 2단 헤링본 17T/47T ×2 (i = 7.6436)** shall. | 사용자 확정(결정3). 유성은 옵션 보존. | `req~top-speed~1` | Functional | owner(결정3) | A | TBR(G1 진행중) |
| `req~stage-module~1` | 감속 1단 모듈 **m5.5**, 2단 **m7.5** shall. | 150 kg 재산출 결과. Lewis 굽힘 사이징의 그리드 반올림값. | `req~reducer-arch~1` | Physical | owner(결정3)/derive | A | TBR |
| `req~diff-arch~1` | 차동은 **직선베벨 24T/16T, 모듈 m6.5(D156/D104), 스파이더 4개** shall. | 사용자 확정(결정4). | `req~traction-cap~1` | Functional | owner(결정4) | A | TBR |
| `req~bevel-no-herringbone~1` | 직선베벨의 허용굽힘응력에 **헤링본 보정 1.15 를 적용하지 않** shall. | 베벨은 헤링본이 아니다. 구버전 버그 제거 확정(결정4). | `req~diff-arch~1` | Constraint | owner(결정4) | I | baselined |
| `req~module-policy~1` | 모듈 선정은 **프린트 정책(비표준 허용, 0.25 스텝)** 을 따 shall. | 호빙 커터 카탈로그 제약이 FDM엔 무의미 → 표준모듈 반올림 낭비 제거(결정5). | — | Constraint | owner(결정5) | I | baselined |
| `req~backlash~1` | 백래시는 차동 **0.45 mm**, 감속 2단 **0.40 mm**, 1단 **0.30 mm** shall. | FDM 치수공차·열팽창 흡수(결정6). | `req~module-policy~1` | Physical | owner(결정6) | I | baselined |
| `req~root-fillet~1` | 모든 기어 이뿌리 필렛 반경은 **r ≥ 0.38·m** shall. | 소필렛(0.25m)에선 Kt 1.92~2.33 으로 허용 초과, 풀필렛에서 Kt 1.60~1.89 = KF 1.7 성립(FEA 검증). | `req~gear-stress~1` | Physical | FEA(X1)/SPEC_SHEET | A | baselined |
| `req~gear-stress~1` | 전 기어의 Lewis 굽힘응력은 **KF = 1.7** 적용 후 PLA 허용굽힘응력 이하 shall. | 기어치 FEA 대조: FEA/Lewis = 1.71(vM)~2.06(주응력) → 1.5(낙관) 대신 1.7(보수) 채택. | `req~pla-allowable~1` | Performance | derive/fea_gear | A | baselined |
| `req~pla-allowable~1` | PLA 연속하중 허용굽힘응력은 **17.0 MPa** 이하 shall(헤링본 메시 한정 19.5 MPa). | base 85 MPa × 사용계수 0.20(크리프·피로). 문헌라벨 — 시편 실측 시 확정. | — | Physical | COEFFICIENTS.md | A | TBR(시편 미실측) |
| `req~gear-undercut~1` | 잇수 17 미만 기어에는 **양의 전위(profile shift)** 를 적용 shall. | 언더컷 방지. 유성 9T/13T 경로에 x = +0.3 적용 이력. | `req~gear-stress~1` | Physical | derive/gears3d | I | baselined |
| `req~hub-bearing~1` | 허브 베어링은 **6814 (70×90×10)** shall. | 사용자 확정(결정4). 반축 지름·허브 보어의 인터페이스 고정. | `req~diff-arch~1` | Interface | owner(결정4) | I | baselined |
| `req~tpu-spring~1` | 서스펜션 스프링은 **TPU 엘라스토머 블록** shall(금속 코일 금지). | 결정1의 금속 제로 원칙. | `req~all-polymer~1` | Functional | owner(결정1) | A | TBR(스프링률 미산출) |
| `req~braking-arch~1` | 주제동은 **회생제동**, 주차제동은 **기계식 PLA 드럼/밴드** shall. 마찰 로터·캘리퍼는 사용하지 않는다. | PLA 마찰열이 Tg(약 60 °C)를 넘는 물리한계 — 사용자에게 고지 후 기본안 a 채택. | `req~all-polymer~1` | Safety | owner(결정1) | A | baselined |
| `req~pla-thermal~1` | 하중경로상의 PLA 부품은 정상 사용 중 **표면온도가 PLA Tg 미만**으로 유지 shall. | Tg 초과 시 강성이 급락한다. 주차 중 차실 온도 상승도 고려 대상. | `req~pla-allowable~1` | Safety | brake_thermal/COEFFICIENTS | A | TBR(차실온도 미해석) |
| `req~joint-sf~1` | 볼트·브래킷 조인트의 안전계수는 **SF ≥ 2.0** shall. | 프레임 척추 FEA에서 SF 2.42 확보(항복 110 기준). 조인트는 미해석 — 해석 후 확정. | `req~design-mass~1` | Performance | VALIDATION #2 | A | TBR(조인트 FEA 미완) |
| `req~no-interference~1` | 조립체 내 임의 두 부품의 교차부피는 **0 mm³** shall(백래시 의도설계분 제외). | D7(크로스레일↔반축) 실사고. boolean 교차부피로 수치검증. | — | Physical | interference.py | I | baselined |
| `req~steering-ackermann~1` | 실사용 조향역(내측 5°~40°)에서 애커먼 부합도 **평균 ≥ 75 %** shall. | 현 설계 79.9 %(중간각 80.1 %). 타이어 스크럽 억제. | — | Performance | steering_kin | A | baselined |
| `req~single-source~1` | 모든 사이징 수치는 **`derive()` 한 곳에서만** 산출 shall. 어떤 값도 두 파일에서 계산하지 않는다. | D8·B1·B6 결함이 전부 이 위반이었다. | — | Process | OPUS_GUIDELINES B1 | I | baselined |
| `req~regen-manifest~1` | 배포 산출물(사이트·스펙시트·BOM·렌더)은 **재생성 파이프라인 1회 실행으로 전량 갱신**되고, 매니페스트 해시가 일치 shall. | 스테일 이미지 혼입의 원천 차단(AUTONOMOUS_QUEUE 진단 (b)). | `req~single-source~1` | Process | G5 regen.py | I | draft |

**부모 없는 항목(`—`)은 전부 `derived` 또는 사용자 확정결정에서 직접 유래**한 최상위 요구사항이다.
NASA 양방향 추적성 규칙상 최상위가 아닌 요구사항이 부모 없이 존재하면 결함이므로, 위 표는 그 규칙을 만족한다.

### C-8. 곁들일 경량 안전논증 (선택, 노력 S)

- **GSN**(Goal Structuring Notation) — GSN Community Standard v3, SCSC-141C, 2021. [scsc.uk/gsn-standard](https://scsc.uk/gsn-standard)
  요소: **Goal**(주장) → **Strategy**(추론단계) → **Solution**(증거), 보조로 Context / Assumption / Justification.
  미전개 요소는 하단 마름모로 표시 = **"아직 전개 안 됨"의 정직한 공식 표기**.
  우리 적용: 최상위 1개("이 설계는 의도한 저속 용도에 대해 충분히 안전하다") + 하위 4개(구조·배터리·제동·시계) +
  각각 FEA 리포트/derive 마진으로 Solution. **한 페이지 10박스.** 하드웨어 시험이 필요한 가지는 마름모로 남긴다.
- **FMEA** — AIAG & VDA FMEA Handbook 1st ed.(2019)에서 **RPN(S×O×D)은 폐지**되고 **AP(Action Priority: High/Med/Low)**
  로 대체됐다(S 우선 → O → D). S/O/D 는 각 1~10 유지. [quality-one.com/aiag-vda-fmea](https://quality-one.com/aiag-vda-fmea/)
  → 굳이 RPN 을 쓰려면 **"레거시 AIAG 4판 방식"이라고 명기**하라. AIAG-VDA 라고 부르면 틀린다.
  DFMEA 열: `Item/Function | Failure Mode | Effect | S | Cause | Prevention | O | Detection | D | AP | Action | Status`.
- **위험 로그(Hazard Log)** — 공개된 권위 있는 단일 열 목록은 찾지 못했다 `[미검증]`.
  실무 최소집합: `Hazard ID | 설명 | 원인 | 결과 | 초기 S/L | 통제 | 잔여 S/L | 상태(Open/Mitigated) | 증거`.
  [ASEMS Hazard Log](https://www.asems.mod.uk/toolkit/hazard-log)

### C-9. 외부 벤치마크 (요구사항 타당성 대조용, 전부 출처 확인)

| 차량 | 공차중량 | 최고속도 | 배터리 | 치수 | 출처 |
|---|---|---|---|---|---|
| **Citroën Ami** (EU L6e) | 471 kg | 45 km/h | 5.5 kWh | 2410×1390×1525 mm | [Wikipedia](https://en.wikipedia.org/wiki/Citro%C3%ABn_Ami_(electric_vehicle)), [Citroën 기술사양 PDF](https://store.citroen.co.uk/files/static/a3a021cf/CTB13271_Ami_Technical_Specs.pdf) |
| **Luvly O** (플랫팩, 샌드위치 복합재) | 380~400 kg 미만 | 90 km/h | 6.4 kWh(탈착 2팩), 실사용 약 100 km | 2.70×1.53 m | [Electrek](https://electrek.co/2023/04/15/swedish-microcar-maker-luvly-wants-to-be-the-ikea-of-tiny-electric-cars/), [Top Gear](https://www.topgear.com/car-news/electric/two-seater-swedish-concept-flat-pack-ev) |
| **4ekolka** (체코, 3D프린트 시티카 시제) | 미공개 | 55 km/h | LiFePO4 48 V 200 Ah ≈ 9.6 kWh | 1~2인승 | [Wikipedia](https://en.wikipedia.org/wiki/4ekolka), [3ders](http://www.3ders.org/articles/20161005-4ekolka-an-impressive-3d-printed-electric-city-car-debut-on-a-prague-driveway.html) — **오픈소스 아님**(설계 미공개) |
| **PodRide** (벨로모빌, 알루미늄 프레임 + 패브릭 바디) | **70 kg** | 25 km/h | 250 W 모터, 60 km | 180×75×145 cm, 휠베이스 88 cm, 20인치 휠, 회전반경 1.75 m | [newatlas](https://newatlas.com/podride-cycle-car/42696/), [JMK Innovation](https://www.jmk-innovation.se/podride_en/) |
| **Tabby EVO** (OSVehicle/Open Motors, **진짜 오픈소스** CC BY-SA 4.0) | 미공개 | 최대 80 mph 사양 | 80 V / 15 kW | 휠베이스 93 in, 2~4인 | [Open Motors](https://www.openmotors.co/evplatform/), [Make:](https://makezine.com/article/maker-news/osvehicles-tabby-evo-build-open-source-ev-hour/) |
| **Local Motors Strati** (대형 AM 프린트 차체) | — | — | — | **49 파츠, 프린트 44 h + 밀링 1일 + 조립 2일 = 총 5일**, 탄소섬유 강화 ABS | [newatlas](https://newatlas.com/local-motors-strati-imts/33846/), [Wikipedia](https://en.wikipedia.org/wiki/Strati_(automobile)) |

**규제 앵커(요구사항 4번의 근거):**
- 한국 **초소형자동차**: 전기차 최고 **정격출력 15 kW 이하**, **길이 3.6 m / 너비 1.5 m / 높이 2.0 m 이하**,
  차량중량 **승용 600 kg 이하**(화물·특수 750 kg). [자동차관리법 시행규칙 별표1(국가법령정보센터)](https://www.law.go.kr/flDownload.do?flSeq=78081945&flNm=%5B%EB%B3%84%ED%91%9C+1%5D+%EC%9E%90%EB%8F%99%EC%B0%A8%EC%9D%98+%EC%A2%85%EB%A5%98%28%EC%A0%9C2%EC%A1%B0%EA%B4%80%EB%A0%A8%29), [초소형전기자동차(위키백과)](https://ko.wikipedia.org/wiki/%EC%B4%88%EC%86%8C%ED%98%95%EC%A0%84%EA%B8%B0%EC%9E%90%EB%8F%99%EC%B0%A8)
- EU **L6e 경량 사륜차**: 공차중량 **425 kg 이하**(전기차는 배터리 질량 제외), 최고설계속도 **45 km/h 이하**, **6 kW 이하**.
  **L7e**: 승용 400 kg / 화물 550 kg 이하, **15 kW 이하**. [Regulation (EU) No 168/2013 (EUR-Lex)](https://eur-lex.europa.eu/legal-content/EN/TXT/PDF/?uri=CELEX%3A32013R0168)
- **안전 현실 인식(정직성 항목):** Euro NCAP 은 2014·2016 년 사륜 경차(quadricycle) 충돌시험 캠페인에서
  **시험 차량 전부가 심각한 안전 문제를 보였다**고 보고했다. 즉 이 차급은 승용차 수준의 충돌보호를 제공하지 않는다.
  우리 문서도 이 한계를 명시해야 한다. [Euro NCAP 2014 캠페인](https://www.euroncap.com/en/car-safety/safety-campaigns/2014-quadricycles-tests/),
  [2016 캠페인](https://www.euroncap.com/en/car-safety/safety-campaigns/2016-quadricycles-tests) —
  구체 점수(평균 28.3 % 등)는 원문에서 재확인하지 못했으므로 `[미검증]`.
- **한국 자작차 등록 경로**(스코프 외 참고): 자동차 **자기인증** 제도 — 제작자등 등록 후 제작자 스스로 안전기준
  적합을 인증. 처리기간 15일. [국토교통부 제작자등 등록 매뉴얼](https://www.molit.go.kr/LCMS/DWN.jsp?fold=/N01_B/&fileName=%EC%9E%90%EB%8F%99%EC%B0%A8%EC%A0%9C%EC%9E%91%EC%9E%90%EB%93%B1+%EB%93%B1%EB%A1%9D,%EB%B3%80%EA%B2%BD,%EB%B0%98%EB%82%A9+%EB%A7%A4%EB%89%B4%EC%96%BC+23%EB%85%84+v2.pdf),
  [제작자동차 인증 및 검사 방법과 절차 등에 관한 규정](https://www.law.go.kr/%ED%96%89%EC%A0%95%EA%B7%9C%EC%B9%99/%EC%A0%9C%EC%9E%91%EC%9E%90%EB%8F%99%EC%B0%A8%20%EC%9D%B8%EC%A6%9D%20%EB%B0%8F%20%EA%B2%80%EC%82%AC%20%EB%B0%A9%EB%B2%95%EA%B3%BC%20%EC%A0%88%EC%B0%A8%20%EB%93%B1%EC%97%90%20%EA%B4%80%ED%95%9C%20%EA%B7%9C%EC%A0%95)

---

## D. 종합 — 레버리지 순 상위 5개

| # | 채택 | 트랙 | 노력 | 왜 최상위인가 |
|---|---|---|---|---|
| 1 | **`requirements.json` (기계 원본) + Stop hook 게이트** — 에이전트는 `status`/`evidence` 만 뒤집을 수 있고, VALIDATION.md 는 거기서 생성된다 | A4+A1+C | M | "선언-구현 간극 금지"를 사람 규율에서 **기계 강제**로 승격. 납품급 추적성과 자기채점 방지를 한 번에 해결. |
| 2 | **PLA 허용응력을 하중유형별로 분리** (`gear_bending 17.0` / **`sustained 4~6`** / `static_peak ≤22`) | B-2 | M | 문헌은 지속하중 PLA 를 항복의 1/4(4~5 MPa)로 본다. 현재 17.0 MPa 을 프레임·서스펜션 정하중에 쓰는 것은 **3~4배 비보수적**일 수 있다. **부재 치수가 바뀌는 변경 → 사용자 보고·승인 필요.** |
| 3 | **G1(derive) 단독 선행 랜딩 후 병렬화** — 밀결합 작업은 병렬화가 손해 | A8 | S | 지금 W1 계획대로 4에이전트를 동시에 띄우면 하류 3개가 **곧 폐기될 derive() 시그니처** 위에서 작업한다. 계획 한 줄 수정으로 배치 하나를 통째로 아낀다. |
| 4 | **기어 열모델 신설 + 이폭 K_FACE 재검토(4·m → 6~10·m 대역)** | B-3, B-4 | M | 프린트 기어의 실제 사망원인은 이빨 파손이 아니라 **자기발열**이다(토크 36 %↑ → 수명 100배↓, 파손모드=용융). PLA 는 Onyx 절반 온도에서 물러진다. 이폭은 응력·발열 양쪽의 지배 인자. |
| 5 | **비판자아를 별도 컨텍스트 리뷰 서브에이전트로 분리**(입력 = diff + REQ 표) | A7 | S | 지금은 자기 코드를 자기가 채점한다. B1/B2/B6 결함이 오래 산 구조적 이유. 신선한 컨텍스트가 편향을 제거한다는 것이 공식 권고. |

**즉시 실행 가능한 소품(각 15분 이하)**
- `DEFECTS_LOG.md` 에 `## 막다른 길(재시도 금지)` 절 신설 (A6)
- `car/current_tasks/*.txt` 락 파일 규약 (A3)
- BOM 그리스 품목을 **"PTFE 충전 실리콘 그리스"** 로 확정 (B-4) — 리튬·광유계는 PLA 에 ESC 유발
- 차동 잇수를 **25T/16T(서로소)** 로 바꿀지 사용자 결정 요청 (B-3)
- 타이어 인필을 균일 35 % → **사이드월 42 % 허니컴 / 바디 자이로이드**로 (B-5)
- `HANDOFF.md`(54 KB)를 활성 규약 + 아카이브로 분할 (A10)

**이 문서가 하지 않은 것 (정직)**
- 위 어떤 것도 코드에 적용하지 않았다. 이 문서 외 파일은 손대지 않았고 커밋도 하지 않았다.
- `[미검증]` 표기 항목(PLA 1/4 항복 크리프 임계, Euro NCAP 구체 점수, CA-vs-에폭시 절대값 단위, 위험로그 표준 열목록)은
  **설계 근거로 쓰기 전에 원문 확인이 필요하다.**
- B 절의 수치 다수는 **우리 재료·프린터가 아닌 타인의 시편**이다. NASA-STD-7009B 용어로 Input Pedigree 가 낮다 —
  C-3 6열이 존재하는 이유가 바로 이것이다.

---
*작성 도구: WebSearch/WebFetch 직접 조사 + 병렬 서브에이전트 2기(프린트 수치 / V&V 표준). 인코딩 UTF-8.*
