// Macros minimas de prueba compartidas por los archivos de tests/host.
#pragma once
#include <math.h>
#include <stdio.h>

inline int g_fail = 0, g_checks = 0;
#define CHECK(cond)                                                     \
  do {                                                                  \
    g_checks++;                                                         \
    if (!(cond)) {                                                      \
      printf("  FALLA %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
      g_fail++;                                                         \
    }                                                                   \
  } while (0)
#define NEAR(a, b, tol) CHECK(fabs((double)(a) - (double)(b)) <= (tol))

void run_hil_tests();
void run_alt_tests();
