/* Dolaczany do kazdego pliku Codec2 (-include w library.json): funkcje matematyczne w pojedynczej precyzji.
 * ESP32-S3 ma sprzetowe tylko float; double (pow(10.0, x), stale TWO_PI/M_PI) liczy programowo, wielokrotnie wolniej.
 * Codec2 na mikrokontrolerach (STM32/SM1000) i tak pracuje w float (-fsingle-precision-constant).
 * SP9TKN 2026. Najpierw <math.h> (z ochrona przed ponownym dolaczeniem), potem makra funkcyjne,
 * wiec deklaracje z <math.h> zostaja nietkniete.
 */
#ifndef CODEC2_FLOAT_H_
#define CODEC2_FLOAT_H_

#include <math.h>

#define pow(a, b)       powf((a), (b))
#define sqrt(a)         sqrtf(a)
#define log10(a)        log10f(a)
#define exp(a)          expf(a)
#define cos(a)          cosf(a)
#define sin(a)          sinf(a)
#define atan2(a, b)     atan2f((a), (b))
#define floor(a)        floorf(a)
#define ceil(a)         ceilf(a)
#define fabs(a)         fabsf(a)

#endif
