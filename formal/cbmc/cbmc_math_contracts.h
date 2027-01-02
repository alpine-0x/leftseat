#ifndef LEFTSEAT_CBMC_MATH_CONTRACTS_H
#define LEFTSEAT_CBMC_MATH_CONTRACTS_H

#include <math.h>
#include <stdint.h>

#if defined(__CPROVER__) && defined(LEFTSEAT_CBMC_COVER)
#define LEFTSEAT_CBMC_COVER_GOAL(cond) __CPROVER_cover(cond)
#else
#define LEFTSEAT_CBMC_COVER_GOAL(cond) ((void)0)
#endif

#ifdef __CPROVER__

extern char nondet_char(void);
extern int8_t nondet_i8(void);
extern uint8_t nondet_u8(void);
extern uint16_t nondet_u16(void);
extern uint32_t nondet_u32(void);
extern int16_t nondet_i16(void);
extern int32_t nondet_i32(void);
extern float nondet_float(void);
extern double nondet_double(void);

static float cbmc_fabsf_local(float x) {
    return (x < 0.0f) ? -x : x;
}

float fmodf(float x, float y) {
    float ay;
    float r;
    __CPROVER_assert(
        __CPROVER_isfinitef(x) && __CPROVER_isfinitef(y) && y != 0.0f,
        "fmodf finite nonzero domain"
    );
    if (!__CPROVER_isfinitef(x) || !__CPROVER_isfinitef(y) || y == 0.0f) {
        return 0.0f;
    }
    ay = (y < 0.0f) ? -y : y;
    r = nondet_float();
    __CPROVER_assume(
        __CPROVER_isfinitef(r) &&
        r >= -ay &&
        r <= ay &&
        ((x >= 0.0f) ? (r >= 0.0f) : (r <= 0.0f))
    );
    return r;
}

float sinf(float x) {
    float r;
    __CPROVER_assert(__CPROVER_isfinitef(x), "sinf finite domain");
    if (!__CPROVER_isfinitef(x)) {
        return 0.0f;
    }
    r = nondet_float();
    __CPROVER_assume(__CPROVER_isfinitef(r) && r >= -1.0f && r <= 1.0f);
    if (x >= 0.0f && x <= 3.1415927f) {
        __CPROVER_assume(r >= 0.0f);
    }
    if (x <= 0.0f && x >= -3.1415927f) {
        __CPROVER_assume(r <= 0.0f);
    }
    return r;
}

float cosf(float x) {
    float r;
    __CPROVER_assert(__CPROVER_isfinitef(x), "cosf finite domain");
    if (!__CPROVER_isfinitef(x)) {
        return 1.0f;
    }
    r = nondet_float();
    __CPROVER_assume(__CPROVER_isfinitef(r) && r >= -1.0f && r <= 1.0f);
    return r;
}

float tanf(float x) {
    float r;
    __CPROVER_assert(
        __CPROVER_isfinitef(x) && x >= -1.309f && x <= 1.309f,
        "tanf finite domain bounded away from pi/2"
    );
    if (!__CPROVER_isfinitef(x) || x < -1.309f || x > 1.309f) {
        return 0.0f;
    }
    r = nondet_float();
    __CPROVER_assume(
        __CPROVER_isfinitef(r) &&
        r >= -4.0f &&
        r <= 4.0f &&
        ((x >= 0.0f) ? (r >= 0.0f) : (r <= 0.0f))
    );
    return r;
}

float atan2f(float y, float x) {
    float r;
    __CPROVER_assert(
        __CPROVER_isfinitef(y) && __CPROVER_isfinitef(x) && (x != 0.0f || y != 0.0f),
        "atan2f finite nonzero domain"
    );
    if (!__CPROVER_isfinitef(y) || !__CPROVER_isfinitef(x) || (x == 0.0f && y == 0.0f)) {
        return 0.0f;
    }
    r = nondet_float();
    __CPROVER_assume(__CPROVER_isfinitef(r) && r >= -3.1415927f && r <= 3.1415927f);
    if (x > 0.0f) {
        __CPROVER_assume(
            r >= -1.5707964f &&
            r <= 1.5707964f &&
            ((y >= 0.0f) ? (r >= 0.0f) : (r <= 0.0f))
        );
    }
    return r;
}

#else

#include <assert.h>
#define __CPROVER_assume(x) do { if (!(x)) { return 0; } } while (0)
#define __CPROVER_assert(x, msg) assert((x) && (msg))

static inline char nondet_char(void) { return 0; }
static inline int8_t nondet_i8(void) { return 0; }
static inline uint8_t nondet_u8(void) { return 0u; }
static inline uint16_t nondet_u16(void) { return 0u; }
static inline uint32_t nondet_u32(void) { return 0u; }
static inline int16_t nondet_i16(void) { return 0; }
static inline int32_t nondet_i32(void) { return 0; }
static inline float nondet_float(void) { return 0.0f; }
static inline double nondet_double(void) { return 0.0; }

#endif /* __CPROVER__ */

#endif /* LEFTSEAT_CBMC_MATH_CONTRACTS_H */
