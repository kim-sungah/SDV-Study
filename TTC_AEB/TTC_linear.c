/*
TTC_linear.c
가정: 두 객체 모두 등속 운동
수식: TTC = Srel / Vrel
Srel: 두 객체 간 거리 (m)
Vrel: 상대 접근 속도 (m/s), 접근 중이면 양수
*/

#include <stdio.h>
#include <math.h>  // isfinite
#include <float.h> // DBL_MAX

#define TTC_INVALID -1.0 // 입력이 유효하지 않아 계산 자체가 불가 (NaN/Inf 등)
#define TTC_MIN_VREL 0.01 // 수치 안정성: 최소 상대속도 임계값 (m/s)

/*
@brief 선형(등속) TTC 계산
@param s_rel 두 객체 간 거리 (m), 항상 양수
@param v_rel 상대 접근 속도 (m/s), 접근 중이면 양수
@return TTC (초). 등속 가정 하 충돌하지 않으면 DBL_MAX,
        입력이 유효하지 않으면 TTC_INVALID 반환
*/

double calc_ttc_linear(double s_rel, double v_rel)
{
    // 입력이 유효하지 않으면 계산 자체가 불가 (센서 이상 등)
    if (!isfinite(s_rel) || !isfinite(v_rel)) {
        return TTC_INVALID;
    }

    // 거리가 음수이거나 0이면 이미 충돌 상태
    if (s_rel <= 0.0) {
        return 0.0;
    }

    /*
    상대속도가 임계값 미만(멀어지거나 접근이 매우 느림)이면
    등속 가정 하 충돌하지 않음 -> 수학적으로 TTC는 무한대
    */
    if (v_rel < TTC_MIN_VREL) {
        return DBL_MAX;
    }

    return s_rel / v_rel;
}

int main(void)
{
    double s_rel = 50.0; // 거리: 50m
    double v_rel = 10.0; // 상대속도: 10 m/s (36km/h)

    double ttc = calc_ttc_linear(s_rel, v_rel);

    if (ttc == TTC_INVALID) {
        printf("[선형 TTC] 계산 불가 (입력 오류)\n");
    }
    else if (ttc == DBL_MAX) {
        printf("[선형 TTC] 충돌 위험 없음 (등속 가정 하 무한대)\n");
    }
    else {
        printf("[선형 TTC] TTC = %.3f 초\n", ttc);
    }

    return 0;
}
