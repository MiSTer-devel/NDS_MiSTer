// The few C library functions the compiler and FatFs ask for
#include <string.h>
typedef unsigned int u32;

void *memcpy(void *d, const void *s, size_t n)
{
	char *a = d; const char *b = s;
	if (!(((u32)a | (u32)b) & 3)) for (; n >= 4; n -= 4, a += 4, b += 4) *(u32 *)a = *(const u32 *)b;
	while (n--) *a++ = *b++;
	return d;
}
void *memset(void *d, int c, size_t n)
{
	char *a = d;
	while (n--) *a++ = c;
	return d;
}
int memcmp(const void *x, const void *y, size_t n)
{
	const unsigned char *a = x, *b = y;
	for (; n--; a++, b++) if (*a != *b) return *a - *b;
	return 0;
}
char *strchr(const char *s, int c)
{
	for (; *s != (char)c; s++) if (!*s) return 0;
	return (char *)s;
}

// quotient in the low word, remainder in the high one: r0 and r1
unsigned long long __aeabi_uidivmod(u32 n, u32 d)
{
	u32 q = 0, r = 0;
	for (int i = 31; i >= 0; i--) {
		r = r << 1 | (n >> i & 1);
		if (r >= d) { r -= d; q |= 1u << i; }
	}
	return q | (unsigned long long)r << 32;
}
u32 __aeabi_uidiv(u32 n, u32 d) { return (u32)__aeabi_uidivmod(n, d); }
void __aeabi_memcpy(void *d, const void *s, size_t n) { memcpy(d, s, n); }
void __aeabi_memcpy4(void *d, const void *s, size_t n) { memcpy(d, s, n); }
void __aeabi_memset(void *d, size_t n, int c) { memset(d, c, n); }
void __aeabi_memclr(void *d, size_t n) { memset(d, 0, n); }
void __aeabi_memclr4(void *d, size_t n) { memset(d, 0, n); }
