#include <stdint.h>
typedef uint64_t XTime;
#define COUNTS_PER_SECOND 325000000ULL
static void XTime_GetTime(XTime *t) { *t = 0; }
