#include "fmt.h"
#include <string.h>
#include <float.h>

int bd_vsnprintf(char *out, size_t len, const char *fmt, va_list ap){
  size_t n = 0;
  auto put = [&](char c){
    if(n + 1u < len){ out[n] = c; }
    n++;
  };

  while(*fmt){
    const char c = *fmt++;
    if(c != '%'){
      put(c);
      continue;
    }
    const char *spec = fmt - 1;
    bool zero = false;
    unsigned width = 0;
    if(*fmt == '0'){ zero = true; fmt++; }
    while(*fmt >= '0' && *fmt <= '9'){ width = width * 10u + (unsigned)(*fmt++ - '0'); }
    if(*fmt == 'l'){ fmt++; } // long is int on this target
    const char conv = *fmt;
    if(conv){ fmt++; }

    char buf[12];
    const char *s = buf;
    size_t slen = 0;
    bool neg = false;
    switch(conv){
      case 's':
        s = va_arg(ap, const char *);
        if(!s){ s = "(null)"; }
        slen = strlen(s);
        break;
      case 'c':
        buf[0] = (char)va_arg(ap, int);
        slen = 1;
        break;
      case '%':
        buf[0] = '%';
        slen = 1;
        break;
      case 'd': case 'i': case 'u': case 'x': case 'X': {
        unsigned long v;
        if(conv == 'd' || conv == 'i'){
          const long sv = va_arg(ap, long);
          neg = sv < 0;
          v = neg ? 0ul - (unsigned long)sv : (unsigned long)sv;
        } else {
          v = va_arg(ap, unsigned long);
        }
        const unsigned base = (conv == 'x' || conv == 'X') ? 16u : 10u;
        const char *digits = conv == 'x' ? "0123456789abcdef" : "0123456789ABCDEF";
        char *p = buf + sizeof(buf);
        do {
          *--p = digits[v % base];
          v /= base;
        } while(v);
        s = p;
        slen = (size_t)(buf + sizeof(buf) - p);
        break;
      }
      default:
        // not one of ours: copy the specification as it stands
        while(spec < fmt){ put(*spec++); }
        continue;
    }

    const size_t used = slen + (neg ? 1u : 0u);
    size_t pad = width > used ? width - used : 0u;
    if(neg && zero){ put('-'); }
    while(pad--){ put(zero ? '0' : ' '); }
    if(neg && !zero){ put('-'); }
    while(slen--){ put(*s++); }
  }

  if(len){ out[n < len ? n : len - 1u] = '\0'; }
  return (int)n;
}

int bd_ftoa(char *out, size_t len, float v, unsigned digits){
  if(v != v){ return bd_snprintf(out, len, "nan"); }               // NaN is unequal to itself
  if(v > FLT_MAX || v < -FLT_MAX){ return bd_snprintf(out, len, "inf"); }
  if(v > 4294967040.0f || v < -4294967040.0f){ return bd_snprintf(out, len, "ovf"); }
  int n = 0;
  if(v < 0.0f){
    n += bd_snprintf(out, len, "-");
    v = -v;
  }
  float rounding = 0.5f;
  for(unsigned i = 0; i < digits; ++i){ rounding /= 10.0f; }
  // Rounded in the fraction, not in v: v + 0.005 can round up in float where
  // the double that Print uses does not (9.995f is really 9.99499988).
  unsigned long int_part = (unsigned long)v;
  float remainder = (v - (float)int_part) + rounding;
  if(remainder >= 1.0f){
    int_part++;
    remainder -= 1.0f;
  }
  n += bd_snprintf(out + n, len > (size_t)n ? len - (size_t)n : 0u, digits ? "%lu." : "%lu", int_part);
  while(digits-- > 0u){
    remainder *= 10.0f;
    const unsigned d = (unsigned)remainder;
    n += bd_snprintf(out + n, len > (size_t)n ? len - (size_t)n : 0u, "%u", d);
    remainder -= (float)d;
  }
  return n;
}

int bd_snprintf(char *out, size_t len, const char *fmt, ...){
  va_list ap;
  va_start(ap, fmt);
  const int n = bd_vsnprintf(out, len, fmt, ap);
  va_end(ap);
  return n;
}
