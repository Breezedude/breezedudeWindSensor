// Host test for src/fmt.cpp and src/atan2_deg.h, the two replacements for C
// library code that was too big for the station's flash.
//
// bd_snprintf() must give exactly what snprintf() gives for every format the
// firmware uses - the web tools parse the selftest and STATUS JSON, and the
// OTA signature covers a text built with it. Checked with values at the
// edges, with truncation, and with the return value. atan2_deg() is compared
// with atan2() all the way round the circle.

#include <cmath>
#include <cstdio>
#include <cstring>
#include <climits>
#include <cstdlib>
#include "fmt.h"
#include "atan2_deg.h"

static int failures = 0;
static int cases = 0;

#define CHECK_FMT(cap, ...)                                                            \
  do {                                                                                 \
    char a[256], b[256];                                                               \
    memset(a, 'x', sizeof(a));                                                         \
    memset(b, 'x', sizeof(b));                                                         \
    const int ra = snprintf(a, (cap), __VA_ARGS__);                                    \
    const int rb = bd_snprintf(b, (cap), __VA_ARGS__);                                 \
    cases++;                                                                           \
    if(ra != rb || ((cap) > 0 && strcmp(a, b) != 0)) {                                 \
      failures++;                                                                      \
      printf("FAIL line %d cap %d: libc \"%s\" (%d), bd \"%s\" (%d)\n", __LINE__,     \
             (int)(cap), (cap) ? a : "", ra, (cap) ? b : "", rb);                      \
    }                                                                                  \
  } while(0)

// Arduino's Print::printFloat(), in double, as the reference for bd_ftoa().
static void arduino_float(char *out, size_t cap, double number, unsigned digits) {
  if(std::isnan(number)) { snprintf(out, cap, "nan"); return; }
  if(std::isinf(number)) { snprintf(out, cap, "inf"); return; }
  if(number > 4294967040.0 || number < -4294967040.0) { snprintf(out, cap, "ovf"); return; }
  size_t n = 0;
  if(number < 0.0) { out[n++] = '-'; number = -number; }
  double rounding = 0.5;
  for(unsigned i = 0; i < digits; ++i) rounding /= 10.0;
  number += rounding;
  const unsigned long int_part = (unsigned long)number;
  double remainder = number - (double)int_part;
  n += snprintf(out + n, cap - n, digits ? "%lu." : "%lu", int_part);
  while(digits-- > 0) {
    remainder *= 10.0;
    const unsigned d = (unsigned)remainder;
    n += snprintf(out + n, cap - n, "%u", d);
    remainder -= d;
  }
}

// Same text, or the same apart from the last digit being one off: float and
// double may round a value that lies right on a boundary differently.
static bool last_digit_only(const char *a, const char *b) {
  const size_t la = strlen(a);
  return la && la == strlen(b) && strncmp(a, b, la - 1) == 0 && abs(a[la - 1] - b[la - 1]) == 1;
}

int main() {
  const long longs[] = {0, 1, -1, 9, 10, 99, -99, 12345, -12345, LONG_MAX, LONG_MIN};
  const unsigned long ulongs[] = {0, 1, 9, 10, 15, 16, 255, 256, 4095, 0xBD, 0xBD1234, 65535, 0xFFFFFFFFul};
  for(long v : longs) {
    CHECK_FMT(64, "%d|%ld|%i", (int)v, v, (int)v);
    CHECK_FMT(64, "[%5d][%05d][%02d]", (int)v, (int)v, (int)v);
  }
  for(unsigned long v : ulongs) {
    CHECK_FMT(64, "%u %lu %02u", (unsigned)v, v, (unsigned)v);
    CHECK_FMT(64, "%X %02X %04X %06lX %x %02x", (unsigned)v, (unsigned)v, (unsigned)v, v, (unsigned)v, (unsigned)(v & 0xFF));
  }
  // the formats as the firmware writes them
  CHECK_FMT(200, "{\"begin\":1,\"fw\":\"%s\",\"bl\":\"%s\",\"hw\":\"%s\",\"id\":\"%02X%04X\",\"uuid\":\"%s\",\"settings_ok\":%d,\"ws85\":%d}",
            "1.2.3", "v4.2.2", "2.5", 0xBD, 0x9E2E, "0123456789ABCDEF0123456789ABCDEF", 1, 0);
  CHECK_FMT(120, "SCHED %s 0x%06lX T=%lums g=%lums hit=%u miss=%u\r\n", "lock", 0xBD9E2Eul, 40000ul, 1200ul, 17u, 2u);
  CHECK_FMT(64, "%u.%02u V (spread %u mV)", 4123u / 1000u, (4123u % 1000u) / 10u, 12u);
  CHECK_FMT(64, "%u|%u|%lu|%u|%u|%lu|%lu|", 189u, 40494u, 1707216130ul, 0x123u, 0x124u, 121708ul, 0xc3d0ab5ful);
  CHECK_FMT(64, "%sWDT %u", ", ", 3u);
  CHECK_FMT(64, "100%% %c%c", 'o', 'k');
  CHECK_FMT(64, "%s", "");
  // truncation and the return value
  for(int cap = 0; cap <= 12; cap++) {
    CHECK_FMT(cap, "abc%05d|%s", -42, "tail");
  }

  // atan2_deg: whole degrees as hist.cpp uses them
  int worst_deg = 0;
  float worst = 0.0f;
  for(int i = 0; i < 3600; i++) {
    const double r = i * 3.14159265358979323846 / 1800.0;
    static const float lens[] = {1.0f, 32767.0f, 600000.0f};
    for(float len : lens) {
      const float y = (float)(sin(r) * len), x = (float)(cos(r) * len);
      const float ref = (float)(atan2((double)y, (double)x) * 180.0 / 3.14159265358979323846);
      float err = fabsf(atan2_deg(y, x) - ref);
      if(err > 180.0f) err = 360.0f - err;
      if(err > worst) { worst = err; worst_deg = i; }
    }
  }
  cases++;
  if(worst > 0.3f) {
    failures++;
    printf("FAIL atan2_deg: %.3f degrees off at %.1f degrees\n", worst, worst_deg / 10.0);
  }
  printf("atan2_deg: largest error %.3f degrees\n", worst);
  cases++;
  if(atan2_deg(0.0f, 0.0f) != 0.0f) { failures++; printf("FAIL atan2_deg(0, 0)\n"); }

  // bd_ftoa against Print::printFloat for the values the logs carry: battery
  // voltages, temperatures, wind, pressures.
  int ftoa_exact = 0, ftoa_last = 0;
  for(int i = -20000; i <= 120000; i += 7) {
    for(unsigned digits = 0; digits <= 3; digits++) {
      const float v = i / 97.0f;
      char a[32], b[32];
      arduino_float(a, sizeof(a), (double)v, digits);
      bd_ftoa(b, sizeof(b), v, digits);
      cases++;
      if(strcmp(a, b) == 0) { ftoa_exact++; continue; }
      if(last_digit_only(a, b)) { ftoa_last++; continue; }
      failures++;
      if(failures < 10) printf("FAIL bd_ftoa(%.6f, %u): \"%s\", Print: \"%s\"\n", (double)v, digits, b, a);
    }
  }
  static const float specials[] = {NAN, INFINITY, -INFINITY, 5e9f, -5e9f, 0.0f, -0.0f, 0.005f, 0.995f, 9.995f};
  for(float v : specials) {
    char a[32], b[32];
    arduino_float(a, sizeof(a), (double)v, 2);
    bd_ftoa(b, sizeof(b), v, 2);
    cases++;
    if(strcmp(a, b) == 0) { ftoa_exact++; continue; }
    if(last_digit_only(a, b)) { ftoa_last++; continue; }
    failures++;
    printf("FAIL bd_ftoa special: \"%s\", Print: \"%s\"\n", b, a);
  }
  // a buffer too small: terminated, length as if it had fitted
  {
    char small[4];
    const int n = bd_ftoa(small, sizeof(small), -123.456f, 2);
    cases++;
    if(n != 7 || strcmp(small, "-12") != 0) { failures++; printf("FAIL bd_ftoa small buffer: %d \"%s\"\n", n, small); }
  }
  printf("bd_ftoa: %d exact, %d off by one in the last digit\n", ftoa_exact, ftoa_last);

  printf("%d cases, %d failures\n", cases, failures);
  printf(failures ? "FMT TEST FAILED\n" : "FMT TEST PASSED\n");
  return failures ? 1 : 0;
}
