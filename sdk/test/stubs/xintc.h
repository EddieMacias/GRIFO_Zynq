/* Sustituto para probar en el PC. */
#include <stdint.h>
#ifndef U32_DEF
#define U32_DEF
typedef uint32_t u32;
#endif
#ifndef XST_SUCCESS
#define XST_SUCCESS 0
#endif
#define XIN_REAL_MODE 1
typedef struct { int x; } XIntc;
typedef void (*XInterruptHandler)(void*);
static int XIntc_Initialize(XIntc*i,uint16_t id){(void)i;(void)id;return 0;}
static int XIntc_Connect(XIntc*i,uint8_t id,XInterruptHandler h,void*r){(void)i;(void)id;(void)h;(void)r;return 0;}
static int XIntc_Start(XIntc*i,uint8_t m){(void)i;(void)m;return 0;}
static void XIntc_Enable(XIntc*i,uint8_t id){(void)i;(void)id;}
static void XIntc_InterruptHandler(XIntc*i){(void)i;}
