/*
AEB_ttc_decision.c
실제 AEB 제어 흐름:
1) TTC 계산 (선형 or 확장)
2) 경고(FCW) 임계 TTC 비교
3) 자동제동(AEB) 임계 TTC 비교
4) 개입 단계 결정 및 출력
*/

#include <stdio.h>
#include <math.h>
#include <float.h> // DBL_MAX

// 임계값 설정 (실차 튜닝 파라미터)
#define TTC_FCW_THRESHOLD 2.5 // 전방충돌경고 임계 TTC (초)
#define TTC_AEB_THRESHOLD 1.5 // 자동제동 개입 임계 TTC (초)
#define TTC_INVALID -1.0
#define TTC_MIN_VREL 0.01
#define EPSILON 1e-6

// 개입 단계 열거형
typedef enum {
    AEB_STATE_NORMAL = 0, // 정상 주행
    AEB_STATE_WARNING = 1, // FCW: 전방충돌경고
    AEB_STATE_BRAKING = 2 // AEB: 자동 비상제동
} AEB_State;

// 개입 단계 출력
static void print_aeb_state(AEB_State state, double ttc)
{
    printf("TTC = ");
    if (ttc < 0.0 || ttc == DBL_MAX) printf("계산불가 (충돌위험 없음)\n");
    else                             printf("%.3f 초\n", ttc);

    switch (state) {
        case AEB_STATE_NORMAL:
            printf("[정상] 개입 없음\n");
            break;
        case AEB_STATE_WARNING:
            printf("[경고] FCW 전방충돌경고 발령\n");
            break;
        case AEB_STATE_BRAKING:
            printf("[제동] AEB 자동 비상제동 개입\n");
            break;
        default:
            printf("[오류] 알 수 없는 상태\n");
            break;
    }
}

/*
@brief TTC 계산 (a_rel이 0에 가까우면 선형, 아니면 등가속 확장 계산으로 자동 분기)
@param s_rel 두 객체 간 거리 (m)
@param v_rel 상대 접근 속도 (m/s), 접근 중이면 양수
@param a_rel 상대 가속도 (m/s^2), 자차가 제동 중이면 양수
@return TTC (초).
        - 입력이 유효하지 않으면 TTC_INVALID 반환
        - 이미 충돌(겹침) 상태면 0.0 반환
        - 등속/등가속 가정 하 충돌하지 않으면 DBL_MAX(선형) 또는 TTC_INVALID(확장) 반환
        - 그 외에는 가장 빨리 충돌하는 시점(양의 최소 근) 반환
*/
static double calc_ttc(double s_rel, double v_rel, double a_rel)
{
    if (!isfinite(s_rel) || !isfinite(v_rel) || !isfinite(a_rel)) {
        return TTC_INVALID;
    }

    if (s_rel <= 0.0) {
        return 0.0;
    }

    // 상대가속도가 0에 가까우면 선형 TTC
    if (fabs(a_rel) < EPSILON) {
        if (v_rel < TTC_MIN_VREL) {
            return DBL_MAX; // 등속 가정 하 충돌하지 않음
        }
        return s_rel / v_rel;
    }

    // 등가속 확장 TTC: (a_rel/2)*t^2 - v_rel*t + s_rel = 0
    double a = 0.5 * a_rel;
    double b = -v_rel;
    double c = s_rel;

    double discriminant = (b * b) - (4.0 * a * c);
    if (discriminant < 0.0) {
        return TTC_INVALID; // 실근 없음 -> 충돌 위험 없음
    }

    double sqrt_d = sqrt(discriminant);
    double t1 = (-b - sqrt_d) / (2.0 * a);
    double t2 = (-b + sqrt_d) / (2.0 * a);

    if (t1 > 0.0 && t2 > 0.0) {
        return (t1 < t2) ? t1 : t2;
    }
    else if (t1 > 0.0) {
        return t1;
    }
    else if (t2 > 0.0) {
        return t2;
    }

    return TTC_INVALID;
}

// TTC 값을 기반으로 개입 단계(정상/경고/제동) 결정
static AEB_State aeb_decision(double ttc)
{
    // 계산 불가(TTC_INVALID) 또는 충돌 위험 없음(DBL_MAX)이면 정상 상태
    if (ttc < 0.0 || ttc == DBL_MAX) {
        return AEB_STATE_NORMAL;
    }

    if (ttc <= TTC_AEB_THRESHOLD) {
        return AEB_STATE_BRAKING;
    }
    if (ttc <= TTC_FCW_THRESHOLD) {
        return AEB_STATE_WARNING;
    }
    return AEB_STATE_NORMAL;
}

// 메인: 시나리오별 시뮬레이션
int main(void)
{
    // 시나리오 구조체
    typedef struct {
        const char *name;
        double s_rel; // 거리 (m)
        double v_rel; // 상대접근속도 (m/s)
        double a_rel; // 상대가속도(m/s*s)
    } Scenario;

    Scenario scenarios[] = {
        { "시나리오 1: 정상 주행 (거리 충분)", 80.0, 5.0, 0.0},
        { "시나리오 2: 전방 차량 급감속 (경고)", 30.0, 10.0, 1.0},
        { "시나리오 3: 근접 고속 접근 (제동)", 15.0, 12.0, 2.0},
        { "시나리오 4: 이미 충돌 직전 (즉시제동)", 3.0, 15.0, 3.0},
        { "시나리오 5: 이격 중 (멀어지는 중)", 50.0, -5.0, 0.0},
    };

    int n = sizeof(scenarios) / sizeof(scenarios[0]);

    printf("=== AEB TTC 판단 시뮬레이션 ===\n\n");

    for (int i = 0; i < n; i++) {
        printf("[%s]\n", scenarios[i].name);
        printf(" 거리=%.1fm, 상대속도=%.1fm/s, 상대가속도=%.1fm/s*s\n",
                scenarios[i].s_rel, scenarios[i].v_rel, scenarios[i].a_rel);

        double ttc = calc_ttc(scenarios[i].s_rel,
                              scenarios[i].v_rel,
                              scenarios[i].a_rel);
        AEB_State st = aeb_decision(ttc);
        print_aeb_state(st, ttc);
        printf("\n");
    }

    return 0;
}