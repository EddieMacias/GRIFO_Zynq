/* Prueba en el PC del origen WP0 (cpu0/origen_cpu0.c, ICD 4.2b):
 *   gcc -std=gnu89 -Wall -Wextra -Wno-address-of-packed-member -I../src/cpu0 -I../src/comun \
 *       -I../../mavlink -I../../mavlink/c test_origen_cpu0.c ../src/cpu0/origen_cpu0.c -o t && ./t */
#include <stdio.h>
#include <string.h>
#include "origen_cpu0.h"

static int err = 0;
#define CHK(c, m) do { if (!(c)) { printf("FALLO: %s\n", m); err++; } } while (0)

static Gps bueno(int32_t lat, int32_t lon)
{
    Gps g;
    memset(&g, 0, sizeof(g));
    g.gps_fix = 3;  g.satelites = 12;  g.hdop_x100 = 90;
    g.latitude_e7 = lat;  g.longitude_e7 = lon;  g.altitude_m = 2600.0f;
    g.utc_us = 1797000000000000ull;
    return g;
}

int main(void)
{
    OrigenAcum a;
    Origen o;
    Gps g;
    char t[48];
    uint32_t i;
    uint8_t r = 0;

    /* 1) Sin fix, con pocos satélites o con HDOP malo no cuenta */
    origen_iniciar(&a, &o);
    g = bueno(46097000, -740817000);  g.gps_fix = 2;        CHK(!origen_epoca_valida(&g), "fix 2D no vale");
    g = bueno(46097000, -740817000);  g.satelites = 5;      CHK(!origen_epoca_valida(&g), "5 satelites no vale");
    g = bueno(46097000, -740817000);  g.hdop_x100 = 9999;   CHK(!origen_epoca_valida(&g), "sin HDOP no vale");
    g = bueno(0, 0);                                        CHK(!origen_epoca_valida(&g), "lat/lon 0 no vale");
    g = bueno(46097000, -740817000);                        CHK(origen_epoca_valida(&g), "epoca buena");

    /* 2) Hacen falta 10 épocas seguidas; una mala reinicia la cuenta */
    for (i = 0; i < 9u; i++) { g = bueno(46097000, -740817000); r |= origen_epoca(&a, &o, &g, 1, i); }
    CHK(!r && !o.valido, "9 epocas no bastan");
    g = bueno(46097000, -740817000);  g.gps_fix = 1;
    origen_epoca(&a, &o, &g, 1, 9);
    for (i = 0; i < 9u; i++) { g = bueno(46097000, -740817000); r |= origen_epoca(&a, &o, &g, 1, 10 + i); }
    CHK(!r && !o.valido, "la epoca mala reinicia la cuenta");

    /* 3) La décima fija WP0 con la MEDIA de las 10 épocas (±5 unidades alrededor) */
    origen_iniciar(&a, &o);
    for (i = 0; i < 10u; i++) {
        int32_t d = (i % 2u) ? 50 : -50;                    /* ±50 × 1e-7 ° ≈ ±0,55 m */
        g = bueno(46097000 + d, -740817000 - d);
        g.altitude_m = 2600.0f + (float)i;
        r = origen_epoca(&a, &o, &g, 1, 100 + i);
    }
    CHK(r == 1 && o.valido == 1, "se fija en la decima epoca");
    CHK(o.lat_e7 == 46097000 && o.lon_e7 == -740817000, "media de lat/lon");
    CHK(o.alt_m > 2604.4f && o.alt_m < 2604.6f, "media de la altitud");
    CHK(o.tick == 109u && o.fuente == 1u, "tick y fuente");

    /* 4) Una vez fijado no cambia */
    g = bueno(46200000, -740000000);
    CHK(origen_epoca(&a, &o, &g, 1, 500) == 0 && o.lat_e7 == 46097000, "no cambia despues de fijado");

    /* 5) Texto del evento 21 (sin comas) y hemisferio sur/este */
    origen_texto(&o, t, sizeof(t));
    printf("Evento: E21 %s\n", t);
    CHK(strcmp(t, "Origen WP0 4.6097000 -74.0817000") == 0, "texto del evento");
    o.lat_e7 = -3354123;  o.lon_e7 = 1512345678;
    origen_texto(&o, t, sizeof(t));
    CHK(strcmp(t, "Origen WP0 -0.3354123 151.2345678") == 0, "texto con lat < 1 grado y lon > 100");
    origen_texto(&o, t, 16);
    CHK(strlen(t) == 15u, "texto recortado al tamano del buffer");

    printf(err ? "HAY %d FALLOS\n" : "TODO CORRECTO\n", err);
    return err != 0;
}
