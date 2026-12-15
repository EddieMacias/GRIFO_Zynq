/* Prueba en el PC del lector de la IMU:  gcc -std=gnu89 -I../src/comun test_imu_cmp10a.c ../src/comun/imu_cmp10a.c -lm -o t && ./t */
#include <stdio.h>
#include <math.h>
#include "imu_cmp10a.h"
static int err=0;
static void tr(uint8_t *o,uint8_t t,int16_t a,int16_t b,int16_t c,int16_t d){int i;uint8_t s=0;o[0]=0x55;o[1]=t;
 o[2]=a&255;o[3]=(a>>8)&255;o[4]=b&255;o[5]=(b>>8)&255;o[6]=c&255;o[7]=(c>>8)&255;o[8]=d&255;o[9]=(d>>8)&255;
 for(i=0;i<10;i++)s+=o[i];o[10]=s;}
static int feed(ImuRx*r,uint8_t*p,int n,unsigned t){int i,c=0;for(i=0;i<n;i++)c+=imu_byte(r,p[i],t);return c;}
#define CHK(c,m) do{if(!(c)){printf("FALLO: %s\n",m);err++;}}while(0)
int main(void){ImuRx r;uint8_t f[3][11],ruido[5]={0x12,0x55,0x99,0x55,0x01};int c;
 imu_iniciar(&r);
 tr(f[0],0x51,2048,0,-2048,2534); /* 1 g en X, -1 g en Z, 25.34 °C */
 tr(f[1],0x52,0,0,1638,0);        /* gz = 99.97 °/s */
 tr(f[2],0x53,0,1820,8192,0);     /* pitch 9.997°, yaw 45° */
 c=feed(&r,ruido,5,1); CHK(c==0,"ruido no debe dar medida");
 c=feed(&r,f[0],11,10)+feed(&r,f[1],11,11)+feed(&r,f[2],11,12);
 CHK(c==1&&r.nueva,"una medida completa");
 printf("ax=%d az=%d mg  temp=%d  r=%.2f °/s  pitch=%.2f  yaw=%.2f  tick=%u\n",r.ax_mg,r.az_mg,r.temp_cc,r.r_dps,r.pitch,r.yaw,r.tick);
 CHK(r.ax_mg==1000&&r.az_mg==-1000,"aceleración en mg");
 CHK(fabs(r.r_dps+99.97)<0.05,"r = -gz");
 CHK(fabs(r.yaw+45)<0.01,"yaw = -45 (signo NED)");
 CHK(fabs(r.pitch+9.997)<0.01,"pitch con signo NED");
 CHK(r.tick==10,"tick del 0x55 de la 0x51");
 /* trama corrupta: checksum malo en la 0x52 → el conjunto no se completa */
 r.nueva=0; f[1][5]^=1; c=feed(&r,f[0],11,20)+feed(&r,f[1],11,21)+feed(&r,f[2],11,22); f[1][5]^=1;
 CHK(c==0,"sin medida si falta la 0x52"); CHK(r.tramas_err>=1,"cuenta el error");
 /* y se recupera con el siguiente conjunto */
 c=feed(&r,f[0],11,30)+feed(&r,f[1],11,31)+feed(&r,f[2],11,32);
 CHK(c==1&&r.tick==30,"se recupera tras el error");
 printf("ok=%u err=%u medidas=%u\n",r.tramas_ok,r.tramas_err,r.medidas);
 { uint8_t cmd[5]; imu_cmd_desbloquear(cmd); CHK(cmd[2]==0x69&&cmd[3]==0x88&&cmd[4]==0xB5,"desbloquear FF AA 69 88 B5"); }
 printf(err?"RESULTADO: %d FALLOS\n":"RESULTADO: TODO CORRECTO\n",err); return err;}
