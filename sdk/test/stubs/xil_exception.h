/* Sustituto para probar en el PC. */
typedef void (*Xil_ExceptionHandler)(void*);
#define XIL_EXCEPTION_ID_INT 5
static void Xil_ExceptionInit(void){} static void Xil_ExceptionEnable(void){} static void Xil_ExceptionDisable(void){}
static void Xil_ExceptionRegisterHandler(int i,Xil_ExceptionHandler h,void*d){(void)i;(void)h;(void)d;}
