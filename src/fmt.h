#pragma once
#include <stddef.h>
#include <stdarg.h>

#if defined(__GNUC__)
  #define BD_PRINTF_FORMAT(f, a) __attribute__((format(printf, f, a)))
#else
  #define BD_PRINTF_FORMAT(f, a)  // the host tests build with MSVC
#endif

// snprintf for the formats this firmware uses, in a few hundred bytes instead
// of the 2 kB the C library's integer printf takes: %s %c %d %i %u %x %X %%,
// the flag 0, a field width and the length modifier l. Anything else is
// copied as it stands. Same contract as snprintf: always terminated when
// len > 0, returns the length the whole text would have had.
int bd_snprintf(char *out, size_t len, const char *fmt, ...) BD_PRINTF_FORMAT(3, 4);
int bd_vsnprintf(char *out, size_t len, const char *fmt, va_list ap);

// A float as Arduino's Print::print(float, digits) writes it ("nan", "inf",
// "ovf" above 4294967040, rounded to `digits` places), but computed in float.
// Print does it in double, and on a core without an FPU that alone linked
// 8.7 kB of double arithmetic once RadioLib 8 no longer needed it. Returns
// the length, the text is always terminated.
int bd_ftoa(char *out, size_t len, float v, unsigned digits);
