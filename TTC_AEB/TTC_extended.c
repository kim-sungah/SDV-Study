/*
TTC_extended.c
가정: 상대 가속도(a_rel)를 고려한 2차 방정식 풀이
수식: (1/2) * a_rel * t^2 - v_rel * t + s_rel = 0
    -> 근의 공식으로 t 계산 (양의 최솟값 선택)

    a_rel: 상대 가속도 (m/s^2), 자차가 제동 중이면 양수
    v_rel: 상대 접근 속도 (m/s)
    s_rel: 두 객체 간 거리 (m)
*/

#include <stdio.h>
#include <math.h> // sqrt

#define TTC_INVALID -1.0
#define TTC_MIN_VREL 0.01
#define EPSILON 1e-6 // 부동소수점 비교 임계값

/*
@brief 확장(등가속) TTC 계산 (ETTC)
@param s_rel 두 객체 간 거리 (m)
@param v_rel 상대 접근 속도 (m/s). 접근 중(거리 감소)을 양수로 가정.
             음수(이격 중)를 넣으면 a_rel에 따라 "나중에 다시 접근"하는
             해도 수학적으로 유효한 근이면 반환될 수 있음에 유의.
@param a_rel 상대 가속도 (m/s^2), 자차가 제동 중이면 양수
@return TTC (초).
        - s_rel <= 0.0 이면 이미 충돌(겹침)한 상태로 보고 0.0 반환
        - 실근이 없거나 미래에 양의 근이 없으면(=충돌 위험 없음) TTC_INVALID 반환
        - 그 외에는 가장 빨리 충돌하는 시점(양의 최소 근) 반환
*/

double calc_ttc_extended(double s_rel, double v_rel, double a_rel)
{
    if (s_rel <= 0.0) return 0.0;

    // 가속도가 0에 가까우면 선형 TTC로 fallback
    if (fabs(a_rel) < EPSILON) {
        // v_rel이 TTC_MIN_VREL 미만이면 사실상 정지 상태로 간주해 충돌 위험 없음 처리
        if (v_rel < TTC_MIN_VREL) return TTC_INVALID;
        return s_rel / v_rel;
    }

    /*
    2차 방정식: (a_rel/2)*t^2 - v_rel*t + s_rel = 0
    판별식 D: v_rel^2 - 2 * a_rel * s_rel
    */
    double a = 0.5 * a_rel;
    double b = -v_rel;
    double c = s_rel;

    double discriminant = (b * b) - (4.0 * a * c);

    // 판별식 < 0 --> 실근 없음 --> 충돌 없음
    if (discriminant < 0.0) {
        return TTC_INVALID;
    }

    double sqrt_d = sqrt(discriminant);
    double t1 = (-b - sqrt_d) / (2.0 * a);
    double t2 = (-b + sqrt_d) / (2.0 * a);

    // 양수 근 중 최솟값 선택(가장 빨리 충돌하는 시점)
    // 참고: TTC_MIN_VREL 하한은 선형 fallback 경로에만 적용됨.
    // 이 경로에서는 a_rel이 지배적이라 v_rel이 0에 가까워도
    // 근 계산 자체는 안전하므로 별도 하한을 두지 않음.
    double ttc = TTC_INVALID;

    if (t1 > 0.0 && t2 > 0.0) {
        ttc = (t1 < t2) ? t1 : t2;
    }
    else if (t1 > 0.0) {
        ttc = t1;
    }
    else if (t2 > 0.0) {
        ttc = t2;
    }

    return ttc;
}

static void run_case(const char *label, double s_rel, double v_rel, double a_rel)
{
    double ttc = calc_ttc_extended(s_rel, v_rel, a_rel);

    printf("[%s] s_rel=%.2f v_rel=%.2f a_rel=%.2f -> ", label, s_rel, v_rel, a_rel);
    if (ttc < 0.0) {
        printf("충돌 위험 없음\n");
    }
    else {
        printf("TTC = %.3f 초\n", ttc);
    }
}

int main(void)
{
    // 등가속(제동) 상황이지만 정지 전에 충돌: 양의 최소 근 존재
    run_case("등가속-제동", 20.0, 10.0, 2.0);

    // a_rel == 0: 선형 TTC로 fallback
    run_case("선형 fallback", 50.0, 10.0, 0.0);

    // a_rel < 0 (가속 접근): 단일 양의 근
    run_case("등가속-가속접근", 50.0, 10.0, -2.0);

    // 판별식 < 0: 감속이 충분히 커서 충돌 전 정지 (충돌 위험 없음)
    run_case("충돌 회피", 50.0, 5.0, 5.0);

    // s_rel <= 0: 이미 충돌(겹침) 상태
    run_case("이미 충돌", 0.0, 10.0, 2.0);

    // v_rel < TTC_MIN_VREL, a_rel == 0: 정지 상태로 간주, 충돌 위험 없음
    run_case("정지 상태", 50.0, 0.0, 0.0);

    return 0;
}