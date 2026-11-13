#include "thrust_map.h"
#include <stdio.h>
int main(void) {
    float t, v;
    while (scanf("%f %f", &t, &v) == 2) printf("%.9g\n", candidate_thrust_rc_us(t,v));
    return 0;
}
