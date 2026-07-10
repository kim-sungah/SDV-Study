# SDV-Study
ADAS Feature Implementation, Summary of SDV-Related Concepts

## TTC_AEB

카메라 기반 전방충돌경고(FCW) / 자동비상제동(AEB) 시스템을 위한 **TTC(Time-To-Collision, 충돌예상시간)** 계산 로직을 C언어로 구현한 예제 모음입니다. 선형(등속) 모델과 등가속 모델 두 가지 방식으로 TTC를 계산하고, 이를 이용해 AEB 개입 단계를 판단하는 시뮬레이션을 포함합니다.

### 폴더 구성

| 파일 | 설명 |
|---|---|
| [TTC_linear.c](TTC_AEB/TTC_linear.c) | 등속 가정 기반 선형 TTC 계산 |
| [TTC_extended.c](TTC_AEB/TTC_extended.c) | 등가속 가정 기반 확장 TTC(ETTC) 계산 |
| [AEB_ttc_decision.c](TTC_AEB/AEB_ttc_decision.c) | 선형/확장 TTC를 자동 분기하여 계산하고, FCW/AEB 개입 단계를 판단하는 종합 시뮬레이션 |
| [.vscode/tasks.json](.vscode/tasks.json) | VS Code에서 MSVC(`cl.exe`)로 현재 열린 `.c` 파일을 빌드/실행하는 태스크 |

공통적으로 다음 변수를 사용합니다.

- `s_rel` : 자차와 전방 객체 사이의 상대 거리 (m), 항상 0 이상
- `v_rel` : 상대 접근 속도 (m/s), **거리가 줄어드는 방향(접근 중)을 양수**로 정의
- `a_rel` : 상대 가속도 (m/s²), 자차가 전방 대비 더 강하게 제동 중이면 양수

---

### 1. TTC_linear.c — 선형(등속) TTC

#### 개념

두 객체가 모두 등속으로 움직인다고 가정할 때, 거리가 0이 되는 시점을 계산합니다.

```
TTC = s_rel / v_rel
```

- `s_rel` : 현재 거리 (m)
- `v_rel` : 상대 접근 속도 (m/s)

#### 함수: `double calc_ttc_linear(double s_rel, double v_rel)`

| 조건 | 반환값 | 의미 |
|---|---|---|
| `s_rel`, `v_rel`이 `NaN`/`Inf` (`!isfinite`) | `TTC_INVALID` (-1.0) | 센서 값 이상 등으로 계산 불가 |
| `s_rel <= 0.0` | `0.0` | 이미 충돌(겹침) 상태 |
| `v_rel < TTC_MIN_VREL` (0.01 m/s) | `DBL_MAX` | 멀어지거나 접근 속도가 거의 0 → 등속 가정 하 충돌하지 않음 |
| 그 외 | `s_rel / v_rel` | 정상적인 선형 TTC |

`TTC_MIN_VREL`(0.01 m/s)은 분모가 0에 가까워질 때 발생하는 수치 불안정(0으로 나누기, 극단적으로 큰 값)을 막기 위한 하한값입니다.

#### main()

`s_rel = 50.0m`, `v_rel = 10.0m/s (36km/h)` 예시 하나를 계산해 `TTC = 5.000초`를 출력합니다.

---

### 2. TTC_extended.c — 확장(등가속) TTC (ETTC)

#### 개념

상대 가속도(`a_rel`)까지 고려하여, 상대 위치가 등가속도 운동을 한다고 가정합니다. 두 객체 사이의 거리가 0이 되는 시각 `t`를 아래 2차방정식으로 풉니다.

```
(1/2) * a_rel * t^2 - v_rel * t + s_rel = 0
```

근의 공식 형태로 정리하면 `a = a_rel/2`, `b = -v_rel`, `c = s_rel`일 때,

```
판별식 D = b^2 - 4ac = v_rel^2 - 2 * a_rel * s_rel

t1 = (-b - sqrt(D)) / (2a)
t2 = (-b + sqrt(D)) / (2a)
```

두 근 중 **양수인 근의 최솟값**이 가장 빨리 충돌하는 시점(TTC)이 됩니다.

#### 함수: `double calc_ttc_extended(double s_rel, double v_rel, double a_rel)`

| 조건 | 반환값 | 의미 |
|---|---|---|
| `s_rel <= 0.0` | `0.0` | 이미 충돌(겹침) 상태 |
| `\|a_rel\| < EPSILON` (1e-6) | 선형 fallback | 가속도가 사실상 0이면 `TTC_linear`와 동일한 로직(`s_rel / v_rel`, 단 `v_rel < TTC_MIN_VREL`이면 `TTC_INVALID`) 사용 |
| 판별식 `D < 0` | `TTC_INVALID` | 실근이 없음 → 등가속 가정 하 충돌하지 않음 (예: 감속이 충분히 커서 정지 전에 멈춤) |
| `t1, t2` 모두 양수 | `min(t1, t2)` | 가장 빠른 충돌 시점 |
| 둘 중 하나만 양수 | 그 양수 값 | 유일한 미래 충돌 시점 |
| 둘 다 0 이하 | `TTC_INVALID` | 미래에 충돌하는 근이 없음 |

**주의 (코드 주석 기반)**: `v_rel`이 음수(이격 중)이더라도 `a_rel`에 따라 "나중에 다시 접근"하는 해가 수학적으로 유효하면 그 근이 반환될 수 있습니다. 또한 이 경로의 하한값 `TTC_MIN_VREL`은 선형 fallback에만 적용되며, 2차방정식 경로는 `a_rel`이 지배적이므로 별도 하한을 두지 않습니다.

#### main() 테스트 케이스

| 라벨 | s_rel | v_rel | a_rel | 결과 |
|---|---|---|---|---|
| 등가속-제동 | 20.0 | 10.0 | 2.0 | 양의 최소 근 (정지 전 충돌) |
| 선형 fallback | 50.0 | 10.0 | 0.0 | `TTC_linear`와 동일하게 `s_rel/v_rel` |
| 등가속-가속접근 | 50.0 | 10.0 | -2.0 | 단일 양의 근 |
| 충돌 회피 | 50.0 | 5.0 | 5.0 | 판별식 < 0 → 충돌 위험 없음 |
| 이미 충돌 | 0.0 | 10.0 | 2.0 | `s_rel <= 0` → 0.0 |
| 정지 상태 | 50.0 | 0.0 | 0.0 | `v_rel < TTC_MIN_VREL` → 충돌 위험 없음 |

---

### 3. AEB_ttc_decision.c — TTC 통합 계산 + AEB 개입 단계 판단

실제 AEB 제어 흐름을 재현한 종합 예제입니다.

```
1) TTC 계산 (선형 or 확장, a_rel 값에 따라 자동 분기)
2) 경고(FCW) 임계 TTC와 비교
3) 자동제동(AEB) 임계 TTC와 비교
4) 개입 단계 결정 및 출력
```

#### 임계값 상수

| 상수 | 값 | 의미 |
|---|---|---|
| `TTC_FCW_THRESHOLD` | 2.5 초 | 이 값 이하면 전방충돌경고(FCW) 발령 |
| `TTC_AEB_THRESHOLD` | 1.5 초 | 이 값 이하면 자동비상제동(AEB) 개입 |
| `TTC_INVALID` | -1.0 | 계산 불가 |
| `TTC_MIN_VREL` | 0.01 m/s | 선형 계산 시 최소 상대속도 하한 |
| `EPSILON` | 1e-6 | `a_rel ≈ 0` 판정 임계값 |

#### 함수: `static double calc_ttc(double s_rel, double v_rel, double a_rel)`

`TTC_linear.c`와 `TTC_extended.c`의 로직을 하나로 통합한 버전입니다.

1. 입력값이 `NaN`/`Inf`이면 `TTC_INVALID` 반환
2. `s_rel <= 0.0`이면 이미 충돌 상태로 `0.0` 반환
3. `|a_rel| < EPSILON`이면 **선형 TTC**로 계산: `v_rel < TTC_MIN_VREL`이면 `DBL_MAX`, 아니면 `s_rel / v_rel`
4. 그 외에는 **등가속 2차방정식**을 풀어 확장 TTC 계산 (수식은 위 2번 섹션과 동일):
   ```
   (a_rel/2) * t^2 - v_rel * t + s_rel = 0
   D = v_rel^2 - 2 * a_rel * s_rel
   t1 = (-b - sqrt(D)) / (2a),  t2 = (-b + sqrt(D)) / (2a)
   ```
   `D < 0`이면 `TTC_INVALID`, 양의 최소 근을 최종 TTC로 반환

#### 함수: `static AEB_State aeb_decision(double ttc)`

TTC 값을 3단계 상태(`AEB_State`)로 매핑합니다.

```
TTC < 0 또는 TTC == DBL_MAX        → AEB_STATE_NORMAL   (정상, 개입 없음)
TTC <= TTC_AEB_THRESHOLD (1.5s)    → AEB_STATE_BRAKING  (자동 비상제동)
TTC <= TTC_FCW_THRESHOLD (2.5s)    → AEB_STATE_WARNING  (전방충돌경고)
그 외 (TTC > 2.5s)                  → AEB_STATE_NORMAL   (정상)
```

임계값 비교가 `AEB_THRESHOLD`(더 촉박한 상황) 먼저 이루어지므로, TTC가 작을수록 더 강한 개입 단계가 우선 적용됩니다.

### 함수: `static void print_aeb_state(AEB_State state, double ttc)`

계산된 TTC와 개입 단계를 사람이 읽을 수 있는 형태로 콘솔에 출력합니다.

### main() 시나리오

| 시나리오 | s_rel (m) | v_rel (m/s) | a_rel (m/s²) | 예상 결과 |
|---|---|---|---|---|
| 1. 정상 주행 (거리 충분) | 80.0 | 5.0 | 0.0 | TTC = 16.0s → 정상 |
| 2. 전방 차량 급감속 (경고) | 30.0 | 10.0 | 1.0 | TTC ≈ 2.5s 근방 → 경고 |
| 3. 근접 고속 접근 (제동) | 15.0 | 12.0 | 2.0 | TTC ≤ 1.5s → 제동 |
| 4. 이미 충돌 직전 (즉시제동) | 3.0 | 15.0 | 3.0 | TTC 매우 작음 → 제동 |
| 5. 이격 중 (멀어지는 중) | 50.0 | -5.0 | 0.0 | 충돌 위험 없음 → 정상 |

---

## 빌드 및 실행

[.vscode/tasks.json](.vscode/tasks.json)에 정의된 VS Code 태스크를 사용하면 Visual Studio Build Tools 2022의 `cl.exe`(MSVC)로 현재 열려 있는 `.c` 파일을 빌드/실행할 수 있습니다.

- **MSVC: build active C file** — `vcvars64.bat` 환경을 로드한 뒤 `cl /nologo /W4 /utf-8 /Zi "현재파일.c"`로 빌드하여 같은 폴더에 `.exe` 생성
- **MSVC: run active C file** — 빌드 태스크에 의존하며, UTF-8 코드페이지(`chcp 65001`)로 콘솔을 설정한 뒤 빌드된 `.exe` 실행

사전 요구사항: Visual Studio 2022 Build Tools (C++ 빌드 도구) 설치.

수동으로 빌드하려면 (Developer Command Prompt에서):

```
cl /nologo /W4 /utf-8 /Zi TTC_linear.c
cl /nologo /W4 /utf-8 /Zi TTC_extended.c
cl /nologo /W4 /utf-8 /Zi AEB_ttc_decision.c
```

## 공통 설계 노트

- 세 파일 모두 `s_rel <= 0.0`을 "이미 충돌(겹침)한 상태"로 간주해 `0.0`을 반환합니다.
- `DBL_MAX`(선형 경로)와 `TTC_INVALID = -1.0`(확장/입력오류 경로)는 둘 다 "충돌 위험 없음"을 뜻하지만 발생 조건이 다르므로 값을 구분해서 사용합니다. `AEB_ttc_decision.c`의 `aeb_decision()`은 두 값을 모두 정상 상태로 처리합니다.
- `EPSILON`(1e-6)과 `TTC_MIN_VREL`(0.01 m/s)은 부동소수점 비교 및 0 나눗셈으로 인한 수치 불안정을 막기 위한 안전장치입니다.
