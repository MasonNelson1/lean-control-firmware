// logf and powf exactly as glibc (and musl) compute them, for hosts whose C
// library rounds differently. tools/run_tests.py links this into the native
// tests on Windows only; Linux uses glibc's own copies and never builds it.
//
// Why: plus_golden_test hashes the lean math bit for bit against outputs that
// g++ + glibc produced. The Windows C runtime's logf/powf differ from glibc's in
// the last bit for some inputs, which flips those hashes even though the
// firmware code is identical. glibc and musl both use Arm's optimized-routines
// implementations (below), so linking them here makes Windows match Linux.
//
// Source: musl src/math/logf.c, logf_data.c, powf.c, powf_data.c, exp2f_data.c,
// which are Arm optimized-routines, Copyright (c) 2017-2018, Arm Limited,
// SPDX-License-Identifier: MIT. Error-path helpers (errno/FP exception
// signalling) are simplified to return the same values; nothing here relies on
// errno. Must be compiled with -ffp-contract=off (the runner does), as glibc's
// generic x86-64 build is.
#include <cstdint>
#include <cstring>

namespace
{
    inline uint32_t asuint(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
    inline float asfloat(uint32_t u) { float f; std::memcpy(&f, &u, 4); return f; }
    inline uint64_t asuint64(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
    inline double asdouble(uint64_t u) { double d; std::memcpy(&d, &u, 8); return d; }
    inline float invalidf(float x) { return (x - x) / (x - x); }
    inline float xflowf(uint32_t sign, float y) { return (sign ? -y : y) * y; }

    // ---- logf ----
    struct LogfData
    {
        struct { double invc, logc; } tab[16];
        double ln2;
        double poly[3];
    };
    const LogfData logfData = {
        {
            {0x1.661ec79f8f3bep+0, -0x1.57bf7808caadep-2},
            {0x1.571ed4aaf883dp+0, -0x1.2bef0a7c06ddbp-2},
            {0x1.49539f0f010bp+0, -0x1.01eae7f513a67p-2},
            {0x1.3c995b0b80385p+0, -0x1.b31d8a68224e9p-3},
            {0x1.30d190c8864a5p+0, -0x1.6574f0ac07758p-3},
            {0x1.25e227b0b8eap+0, -0x1.1aa2bc79c81p-3},
            {0x1.1bb4a4a1a343fp+0, -0x1.a4e76ce8c0e5ep-4},
            {0x1.12358f08ae5bap+0, -0x1.1973c5a611cccp-4},
            {0x1.0953f419900a7p+0, -0x1.252f438e10c1ep-5},
            {0x1p+0, 0x0p+0},
            {0x1.e608cfd9a47acp-1, 0x1.aa5aa5df25984p-5},
            {0x1.ca4b31f026aap-1, 0x1.c5e53aa362eb4p-4},
            {0x1.b2036576afce6p-1, 0x1.526e57720db08p-3},
            {0x1.9c2d163a1aa2dp-1, 0x1.bc2860d22477p-3},
            {0x1.886e6037841edp-1, 0x1.1058bc8a07ee1p-2},
            {0x1.767dcf5534862p-1, 0x1.4043057b6ee09p-2},
        },
        0x1.62e42fefa39efp-1,
        {-0x1.00ea348b88334p-2, 0x1.5575b0be00b6ap-2, -0x1.ffffef20a4123p-2},
    };

    // ---- powf ----
    struct PowfLog2Data
    {
        struct { double invc, logc; } tab[16];
        double poly[5];
    };
    const PowfLog2Data powfLog2Data = {
        {
            {0x1.661ec79f8f3bep+0, -0x1.efec65b963019p-2},
            {0x1.571ed4aaf883dp+0, -0x1.b0b6832d4fca4p-2},
            {0x1.49539f0f010bp+0, -0x1.7418b0a1fb77bp-2},
            {0x1.3c995b0b80385p+0, -0x1.39de91a6dcf7bp-2},
            {0x1.30d190c8864a5p+0, -0x1.01d9bf3f2b631p-2},
            {0x1.25e227b0b8eap+0, -0x1.97c1d1b3b7afp-3},
            {0x1.1bb4a4a1a343fp+0, -0x1.2f9e393af3c9fp-3},
            {0x1.12358f08ae5bap+0, -0x1.960cbbf788d5cp-4},
            {0x1.0953f419900a7p+0, -0x1.a6f9db6475fcep-5},
            {0x1p+0, 0x0p+0},
            {0x1.e608cfd9a47acp-1, 0x1.338ca9f24f53dp-4},
            {0x1.ca4b31f026aap-1, 0x1.476a9543891bap-3},
            {0x1.b2036576afce6p-1, 0x1.e840b4ac4e4d2p-3},
            {0x1.9c2d163a1aa2dp-1, 0x1.40645f0c6651cp-2},
            {0x1.886e6037841edp-1, 0x1.88e9c2c1b9ff8p-2},
            {0x1.767dcf5534862p-1, 0x1.ce0a44eb17bccp-2},
        },
        {0x1.27616c9496e0bp-2, -0x1.71969a075c67ap-2, 0x1.ec70a6ca7baddp-2, -0x1.7154748bef6c8p-1,
         0x1.71547652ab82bp0},
    };
    const uint64_t exp2fTab[32] = {
        0x3ff0000000000000, 0x3fefd9b0d3158574, 0x3fefb5586cf9890f, 0x3fef9301d0125b51,
        0x3fef72b83c7d517b, 0x3fef54873168b9aa, 0x3fef387a6e756238, 0x3fef1e9df51fdee1,
        0x3fef06fe0a31b715, 0x3feef1a7373aa9cb, 0x3feedea64c123422, 0x3feece086061892d,
        0x3feebfdad5362a27, 0x3feeb42b569d4f82, 0x3feeab07dd485429, 0x3feea47eb03a5585,
        0x3feea09e667f3bcd, 0x3fee9f75e8ec5f74, 0x3feea11473eb0187, 0x3feea589994cce13,
        0x3feeace5422aa0db, 0x3feeb737b0cdc5e5, 0x3feec49182a3f090, 0x3feed503b23e255d,
        0x3feee89f995ad3ad, 0x3feeff76f2fb5e47, 0x3fef199bdd85529c, 0x3fef3720dcef9069,
        0x3fef5818dcfba487, 0x3fef7c97337b9b5f, 0x3fefa4afa2a490da, 0x3fefd0765b6e4540,
    };
    const double exp2fShiftScaled = 0x1.8p+52 / 32;
    const double exp2fPoly[3] = {0x1.c6af84b912394p-5, 0x1.ebfce50fac4f3p-3, 0x1.62e42ff0c52d6p-1};
    constexpr uint32_t SignBias = 1u << (5 + 11);

    inline double log2Inline(uint32_t ix)
    {
        const uint32_t tmp = ix - 0x3f330000;
        const int i = (tmp >> (23 - 4)) % 16;
        const uint32_t top = tmp & 0xff800000;
        const uint32_t iz = ix - top;
        const int k = static_cast<int32_t>(top) >> 23;
        const double invc = powfLog2Data.tab[i].invc, logc = powfLog2Data.tab[i].logc;
        const double z = static_cast<double>(asfloat(iz));
        const double *A = powfLog2Data.poly;
        const double r = z * invc - 1;
        const double y0 = logc + static_cast<double>(k);
        const double r2 = r * r;
        double y = A[0] * r + A[1];
        const double p = A[2] * r + A[3];
        const double r4 = r2 * r2;
        double q = A[4] * r + y0;
        q = p * r2 + q;
        y = y * r4 + q;
        return y;
    }

    inline float exp2Inline(double xd, uint32_t signBias)
    {
        volatile double shifted = xd + exp2fShiftScaled; // eval_as_double: force the rounding
        double kd = shifted;
        const uint64_t ki = asuint64(kd);
        kd -= exp2fShiftScaled;
        const double r = xd - kd;
        uint64_t t = exp2fTab[ki % 32];
        const uint64_t ski = ki + signBias;
        t += ski << (52 - 5);
        const double s = asdouble(t);
        const double z = exp2fPoly[0] * r + exp2fPoly[1];
        const double r2 = r * r;
        double y = exp2fPoly[2] * r + 1;
        y = z * r2 + y;
        y = y * s;
        return static_cast<float>(y);
    }

    inline int checkint(uint32_t iy)
    {
        const int e = iy >> 23 & 0xff;
        if (e < 0x7f)
            return 0;
        if (e > 0x7f + 23)
            return 2;
        if (iy & ((1u << (0x7f + 23 - e)) - 1))
            return 0;
        if (iy & (1u << (0x7f + 23 - e)))
            return 1;
        return 2;
    }

    inline bool zeroinfnan(uint32_t ix) { return 2 * ix - 1 >= 2u * 0x7f800000 - 1; }
}

extern "C" float logf(float x)
{
    uint32_t ix = asuint(x);
    if (ix == 0x3f800000)
        return 0;
    if (ix - 0x00800000 >= 0x7f800000 - 0x00800000)
    {
        if (ix * 2 == 0)
            return -1.0f / 0.0f;
        if (ix == 0x7f800000)
            return x;
        if ((ix & 0x80000000) || ix * 2 >= 0xff000000)
            return invalidf(x);
        ix = asuint(x * 0x1p23f);
        ix -= 23 << 23;
    }
    const uint32_t tmp = ix - 0x3f330000;
    const int i = (tmp >> (23 - 4)) % 16;
    const int k = static_cast<int32_t>(tmp) >> 23;
    const uint32_t iz = ix - (tmp & 0xff800000);
    const double invc = logfData.tab[i].invc, logc = logfData.tab[i].logc;
    const double z = static_cast<double>(asfloat(iz));
    const double *A = logfData.poly;
    const double r = z * invc - 1;
    const double y0 = logc + static_cast<double>(k) * logfData.ln2;
    const double r2 = r * r;
    double y = A[1] * r + A[2];
    y = A[0] * r2 + y;
    y = y * r2 + (y0 + r);
    return static_cast<float>(y);
}

extern "C" float powf(float x, float y)
{
    uint32_t signBias = 0;
    uint32_t ix = asuint(x);
    const uint32_t iy = asuint(y);
    if (ix - 0x00800000 >= 0x7f800000 - 0x00800000 || zeroinfnan(iy))
    {
        if (zeroinfnan(iy))
        {
            if (2 * iy == 0)
                return 1.0f;
            if (ix == 0x3f800000)
                return 1.0f;
            if (2 * ix > 2u * 0x7f800000 || 2 * iy > 2u * 0x7f800000)
                return x + y;
            if (2 * ix == 2 * 0x3f800000)
                return 1.0f;
            if ((2 * ix < 2 * 0x3f800000) == !(iy & 0x80000000))
                return 0.0f;
            return y * y;
        }
        if (zeroinfnan(ix))
        {
            float x2 = x * x;
            if (ix & 0x80000000 && checkint(iy) == 1)
                x2 = -x2;
            return iy & 0x80000000 ? 1 / x2 : x2;
        }
        if (ix & 0x80000000)
        {
            const int yint = checkint(iy);
            if (yint == 0)
                return invalidf(x);
            if (yint == 1)
                signBias = SignBias;
            ix &= 0x7fffffff;
        }
        if (ix < 0x00800000)
        {
            ix = asuint(x * 0x1p23f);
            ix &= 0x7fffffff;
            ix -= 23 << 23;
        }
    }
    const double logx = log2Inline(ix);
    const double ylogx = y * logx;
    if ((asuint64(ylogx) >> 47 & 0xffff) >= asuint64(126.0) >> 47)
    {
        if (ylogx > 0x1.fffffffd1d571p+6)
            return xflowf(signBias, 0x1p97f);
        if (ylogx <= -150.0)
            return xflowf(signBias, 0x1p-95f);
    }
    return exp2Inline(ylogx, signBias);
}
