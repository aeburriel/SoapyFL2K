// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * SoapyFL2K - SoapySDR driver module for Fresco Logic FL2000 USB 3.0 DACs
 * Copyright (C) 2026 Antonio Eugenio Burriel <aeburriel@gmail.com>
 *
 * SIMD-accelerated (AVX2 / ARM64 NEON) fixed-point Numerically Controlled
 * Oscillator (NCO) and continuous linear resampler.
 */

#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

#if defined(__x86_64__) || defined(_M_X64)
#include <immintrin.h>
#define FL2K_HAVE_X86_AVX2_TARGET 1
#endif

#if defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#define FL2K_HAVE_ARM_NEON 1
#endif

namespace fl2k_dsp {

inline constexpr size_t CS16_CHUNK_ELEMS = 65536;

static inline int8_t clampS8(int32_t v) noexcept
{
    if (v > 127)
        return 127;
    if (v < -127)
        return -127;
    return static_cast<int8_t>(v);
}

// Fast symmetric int8 negation (dst[i] = -src[i]) for push-pull differential RF drive.
// Safe against -128 two's-complement overflow because all SoapyFL2K kernels clamp to [-127, +127].
static inline void negateCopyInt8Scalar(const int8_t* __restrict src, int8_t* __restrict dst, size_t count) noexcept
{
    for (size_t i = 0; i < count; ++i) {
        const int8_t v = src[i];
        dst[i] = (v == -128) ? static_cast<int8_t>(127) : static_cast<int8_t>(-v);
    }
}

#ifdef FL2K_HAVE_X86_AVX2_TARGET
__attribute__((target("avx2"))) static inline void negateCopyInt8Avx2(
    const int8_t* __restrict src,
    int8_t* __restrict dst,
    size_t count) noexcept
{
    const __m256i vZero = _mm256_setzero_si256();
    const __m256i vMin = _mm256_set1_epi8(-127);
    size_t i = 0;
    for (; i + 32 <= count; i += 32) {
        const __m256i v = _mm256_max_epi8(_mm256_loadu_si256(reinterpret_cast<const __m256i*>(src + i)), vMin);
        _mm256_storeu_si256(reinterpret_cast<__m256i*>(dst + i), _mm256_sub_epi8(vZero, v));
    }
    if (i < count) {
        negateCopyInt8Scalar(src + i, dst + i, count - i);
    }
}
#endif

// Fast Q15 fixed-point approximation of sin(2*pi*phase/2^32) and cos(...).
// Uses a 4th-order minimax-corrected parabola (max error < 0.0009, >60 dB SNR,
// well above the 49.9 dB quantization floor of an 8-bit DAC).
static inline void sincosQ15Scalar(uint32_t phase, int32_t& outSin, int32_t& outCos) noexcept
{
    auto evalSin = [](uint32_t p) noexcept -> int32_t {
        const int32_t s = static_cast<int32_t>(p) >> 16; // [-32768, 32767]
        const int32_t absS = (s < 0) ? -s : s;
        const int32_t y = (s * (32768 - absS)) >> 13; // Base parabola in Q15
        const int32_t absY = (y < 0) ? -y : y;
        const int32_t diff = ((y * absY) >> 15) - y; // Minimax correction P = 0.225 (7373 in Q15)
        return y + ((7373 * diff) >> 15);
    };

    outSin = evalSin(phase);
    outCos = evalSin(phase + 0x40000000u); // +pi/2
}

// ---------------- PORTABLE SCALAR KERNELS (1:1 NATIVE RATE) ----------------

inline uint32_t mixComplexCF32Scalar(
    const float* inIQ,
    int8_t* outDac,
    size_t count,
    uint32_t phase,
    uint32_t step,
    float scale,
    bool invertQ) noexcept
{
    const int32_t qSign = invertQ ? 1 : -1;
    for (size_t i = 0; i < count; ++i) {
        int32_t sSin, sCos;
        sincosQ15Scalar(phase, sSin, sCos);
        float fi = inIQ[2 * i];
        float fq = inIQ[2 * i + 1];
        if (!(fi == fi))
            fi = 0.0f;
        if (!(fq == fq))
            fq = 0.0f;
        const int32_t sI = static_cast<int32_t>(std::max(-1.0f, std::min(1.0f, fi)) * scale);
        const int32_t sQ = static_cast<int32_t>(std::max(-1.0f, std::min(1.0f, fq)) * scale);
        const int32_t rf = (sI * sCos + qSign * sQ * sSin) >> 15;
        outDac[i] = clampS8(rf);
        phase += step;
    }
    return phase;
}

inline uint32_t mixComplexCS8Scalar(
    const int8_t* inIQ,
    int8_t* outDac,
    size_t count,
    uint32_t phase,
    uint32_t step,
    int32_t gainQ8,
    bool invertQ) noexcept
{
    const int32_t qSign = invertQ ? 1 : -1;
    for (size_t i = 0; i < count; ++i) {
        int32_t sSin, sCos;
        sincosQ15Scalar(phase, sSin, sCos);
        const int32_t sI = (static_cast<int32_t>(inIQ[2 * i]) * gainQ8) >> 8;
        const int32_t sQ = (static_cast<int32_t>(inIQ[2 * i + 1]) * gainQ8) >> 8;
        const int32_t rf = (sI * sCos + qSign * sQ * sSin) >> 15;
        outDac[i] = clampS8(rf);
        phase += step;
    }
    return phase;
}

inline uint32_t mixRealF32Scalar(
    const float* inReal,
    int8_t* outDac,
    size_t count,
    uint32_t phase,
    uint32_t step,
    float scale) noexcept
{
    if (step == 0) {
        for (size_t i = 0; i < count; ++i) {
            float fr = inReal[i];
            if (!(fr == fr))
                fr = 0.0f;
            outDac[i] = clampS8(static_cast<int32_t>(std::max(-1.0f, std::min(1.0f, fr)) * scale));
        }
        return phase;
    }
    for (size_t i = 0; i < count; ++i) {
        int32_t sSin, sCos;
        sincosQ15Scalar(phase, sSin, sCos);
        float fr = inReal[i];
        if (!(fr == fr))
            fr = 0.0f;
        const int32_t sR = static_cast<int32_t>(std::max(-1.0f, std::min(1.0f, fr)) * scale);
        outDac[i] = clampS8((sR * sCos) >> 15);
        phase += step;
    }
    return phase;
}

inline uint32_t mixRealS8Scalar(
    const int8_t* inReal,
    int8_t* outDac,
    size_t count,
    uint32_t phase,
    uint32_t step,
    int32_t gainQ8) noexcept
{
    if (step == 0) {
        for (size_t i = 0; i < count; ++i) {
            outDac[i] = clampS8((static_cast<int32_t>(inReal[i]) * gainQ8) >> 8);
        }
        return phase;
    }
    for (size_t i = 0; i < count; ++i) {
        int32_t sSin, sCos;
        sincosQ15Scalar(phase, sSin, sCos);
        const int32_t sR = (static_cast<int32_t>(inReal[i]) * gainQ8) >> 8;
        outDac[i] = clampS8((sR * sCos) >> 15);
        phase += step;
    }
    return phase;
}

// ---------------- AVX2 KERNELS (8 SAMPLES PER CYCLE) ----------------
#ifdef FL2K_HAVE_X86_AVX2_TARGET

__attribute__((target("avx2"))) static inline __m256i evalSinQ15Avx2(__m256i phaseVec) noexcept
{
    const __m256i c32768 = _mm256_set1_epi32(32768);
    const __m256i c7373 = _mm256_set1_epi32(7373);

    const __m256i s = _mm256_srai_epi32(phaseVec, 16);
    const __m256i absS = _mm256_abs_epi32(s);
    const __m256i term = _mm256_sub_epi32(c32768, absS);
    const __m256i y = _mm256_srai_epi32(_mm256_mullo_epi32(s, term), 13);

    const __m256i absY = _mm256_abs_epi32(y);
    const __m256i ySq = _mm256_srai_epi32(_mm256_mullo_epi32(y, absY), 15);
    const __m256i diff = _mm256_sub_epi32(ySq, y);
    return _mm256_add_epi32(y, _mm256_srai_epi32(_mm256_mullo_epi32(c7373, diff), 15));
}

__attribute__((target("avx2"))) static inline void pack8Int32ToInt8Avx2(__m256i v32, int8_t* dst) noexcept
{
    const __m256i vMax = _mm256_set1_epi32(127);
    const __m256i vMin = _mm256_set1_epi32(-127);
    __m256i clamped = _mm256_min_epi32(_mm256_max_epi32(v32, vMin), vMax);

    __m128i lo128 = _mm256_castsi256_si128(clamped);
    __m128i hi128 = _mm256_extracti128_si256(clamped, 1);
    __m128i packed16 = _mm_packs_epi32(lo128, hi128);
    __m128i packed8 = _mm_packs_epi16(packed16, packed16);
    _mm_storel_epi64(reinterpret_cast<__m128i*>(dst), packed8);
}

__attribute__((target("avx2"))) inline uint32_t mixComplexCF32Avx2(
    const float* inIQ,
    int8_t* outDac,
    size_t count,
    uint32_t phase,
    uint32_t step,
    float scale,
    bool invertQ) noexcept
{
    const __m256i quarterPi = _mm256_set1_epi32(0x40000000u);
    const __m256i step8 = _mm256_set1_epi32(static_cast<int32_t>(step * 8u));
    __m256i pVec = _mm256_setr_epi32(
        static_cast<int32_t>(phase),
        static_cast<int32_t>(phase + step),
        static_cast<int32_t>(phase + step * 2u),
        static_cast<int32_t>(phase + step * 3u),
        static_cast<int32_t>(phase + step * 4u),
        static_cast<int32_t>(phase + step * 5u),
        static_cast<int32_t>(phase + step * 6u),
        static_cast<int32_t>(phase + step * 7u));

    const __m256 vScale = _mm256_set1_ps(scale);
    const __m256 vOne = _mm256_set1_ps(1.0f);
    const __m256 vMOne = _mm256_set1_ps(-1.0f);
    const __m256i fixOrder = _mm256_setr_epi32(0, 1, 4, 5, 2, 3, 6, 7);

    size_t i = 0;
    for (; i + 8 <= count; i += 8) {
        __m256 rawLo = _mm256_loadu_ps(inIQ + 2 * i);
        __m256 rawHi = _mm256_loadu_ps(inIQ + 2 * i + 8);
        rawLo = _mm256_min_ps(_mm256_max_ps(rawLo, vMOne), vOne);
        rawHi = _mm256_min_ps(_mm256_max_ps(rawHi, vMOne), vOne);

        __m256 iqLo = _mm256_mul_ps(rawLo, vScale);
        __m256 iqHi = _mm256_mul_ps(rawHi, vScale);

        __m256 iUnp = _mm256_shuffle_ps(iqLo, iqHi, _MM_SHUFFLE(2, 0, 2, 0));
        __m256 qUnp = _mm256_shuffle_ps(iqLo, iqHi, _MM_SHUFFLE(3, 1, 3, 1));

        __m256i sI = _mm256_permutevar8x32_epi32(_mm256_cvtps_epi32(iUnp), fixOrder);
        __m256i sQ = _mm256_permutevar8x32_epi32(_mm256_cvtps_epi32(qUnp), fixOrder);

        __m256i vSin = evalSinQ15Avx2(pVec);
        __m256i vCos = evalSinQ15Avx2(_mm256_add_epi32(pVec, quarterPi));

        __m256i iPart = _mm256_mullo_epi32(sI, vCos);
        __m256i qPart = _mm256_mullo_epi32(sQ, vSin);
        __m256i sum = invertQ ? _mm256_add_epi32(iPart, qPart)
                              : _mm256_sub_epi32(iPart, qPart);
        __m256i rf = _mm256_srai_epi32(sum, 15);

        pack8Int32ToInt8Avx2(rf, outDac + i);
        pVec = _mm256_add_epi32(pVec, step8);
    }

    phase += static_cast<uint32_t>(i) * step;
    if (i < count) {
        phase = mixComplexCF32Scalar(inIQ + 2 * i, outDac + i, count - i, phase, step, scale, invertQ);
    }
    return phase;
}

__attribute__((target("avx2"))) inline uint32_t mixComplexCS8Avx2(
    const int8_t* inIQ,
    int8_t* outDac,
    size_t count,
    uint32_t phase,
    uint32_t step,
    int32_t gainQ8,
    bool invertQ) noexcept
{
    const __m256i quarterPi = _mm256_set1_epi32(0x40000000u);
    const __m256i step8 = _mm256_set1_epi32(static_cast<int32_t>(step * 8u));
    const __m256i vGain = _mm256_set1_epi32(gainQ8);
    __m256i pVec = _mm256_setr_epi32(
        static_cast<int32_t>(phase),
        static_cast<int32_t>(phase + step),
        static_cast<int32_t>(phase + step * 2u),
        static_cast<int32_t>(phase + step * 3u),
        static_cast<int32_t>(phase + step * 4u),
        static_cast<int32_t>(phase + step * 5u),
        static_cast<int32_t>(phase + step * 6u),
        static_cast<int32_t>(phase + step * 7u));

    size_t i = 0;
    for (; i + 8 <= count; i += 8) {
        __m128i raw = _mm_loadu_si128(reinterpret_cast<const __m128i*>(inIQ + 2 * i));
        __m256i pairs16 = _mm256_cvtepi8_epi16(raw);
        __m256i sI = _mm256_srai_epi32(_mm256_slli_epi32(pairs16, 16), 16);
        __m256i sQ = _mm256_srai_epi32(pairs16, 16);

        sI = _mm256_srai_epi32(_mm256_mullo_epi32(sI, vGain), 8);
        sQ = _mm256_srai_epi32(_mm256_mullo_epi32(sQ, vGain), 8);

        __m256i vSin = evalSinQ15Avx2(pVec);
        __m256i vCos = evalSinQ15Avx2(_mm256_add_epi32(pVec, quarterPi));

        __m256i iPart = _mm256_mullo_epi32(sI, vCos);
        __m256i qPart = _mm256_mullo_epi32(sQ, vSin);
        __m256i sum = invertQ ? _mm256_add_epi32(iPart, qPart)
                              : _mm256_sub_epi32(iPart, qPart);
        __m256i rf = _mm256_srai_epi32(sum, 15);

        pack8Int32ToInt8Avx2(rf, outDac + i);
        pVec = _mm256_add_epi32(pVec, step8);
    }

    phase += static_cast<uint32_t>(i) * step;
    if (i < count) {
        phase = mixComplexCS8Scalar(inIQ + 2 * i, outDac + i, count - i, phase, step, gainQ8, invertQ);
    }
    return phase;
}

__attribute__((target("avx2"))) inline uint32_t mixRealF32Avx2(
    const float* inReal,
    int8_t* outDac,
    size_t count,
    uint32_t phase,
    uint32_t step,
    float scale) noexcept
{
    const __m256 vScale = _mm256_set1_ps(scale);
    const __m256 vOne = _mm256_set1_ps(1.0f);
    const __m256 vMOne = _mm256_set1_ps(-1.0f);
    size_t i = 0;

    if (step == 0) {
        for (; i + 8 <= count; i += 8) {
            __m256 raw = _mm256_min_ps(_mm256_max_ps(_mm256_loadu_ps(inReal + i), vMOne), vOne);
            __m256 v = _mm256_mul_ps(raw, vScale);
            pack8Int32ToInt8Avx2(_mm256_cvtps_epi32(v), outDac + i);
        }
        if (i < count) {
            mixRealF32Scalar(inReal + i, outDac + i, count - i, 0, 0, scale);
        }
        return phase;
    }

    const __m256i quarterPi = _mm256_set1_epi32(0x40000000u);
    const __m256i step8 = _mm256_set1_epi32(static_cast<int32_t>(step * 8u));
    __m256i pVec = _mm256_setr_epi32(
        static_cast<int32_t>(phase),
        static_cast<int32_t>(phase + step),
        static_cast<int32_t>(phase + step * 2u),
        static_cast<int32_t>(phase + step * 3u),
        static_cast<int32_t>(phase + step * 4u),
        static_cast<int32_t>(phase + step * 5u),
        static_cast<int32_t>(phase + step * 6u),
        static_cast<int32_t>(phase + step * 7u));

    for (; i + 8 <= count; i += 8) {
        __m256 raw = _mm256_min_ps(_mm256_max_ps(_mm256_loadu_ps(inReal + i), vMOne), vOne);
        __m256i sR = _mm256_cvtps_epi32(_mm256_mul_ps(raw, vScale));
        __m256i vCos = evalSinQ15Avx2(_mm256_add_epi32(pVec, quarterPi));
        __m256i rf = _mm256_srai_epi32(_mm256_mullo_epi32(sR, vCos), 15);
        pack8Int32ToInt8Avx2(rf, outDac + i);
        pVec = _mm256_add_epi32(pVec, step8);
    }

    phase += static_cast<uint32_t>(i) * step;
    if (i < count) {
        phase = mixRealF32Scalar(inReal + i, outDac + i, count - i, phase, step, scale);
    }
    return phase;
}

__attribute__((target("avx2"))) inline void convertCs16ToCf32Avx2(
    const int16_t* __restrict src,
    float* __restrict dst,
    size_t numIqElems) noexcept
{
    const size_t totalScalars = numIqElems * 2; // Interleaved I, Q
    const __m256 invScale = _mm256_set1_ps(1.0f / 32768.0f);
    size_t i = 0;

    for (; i + 16 <= totalScalars; i += 16) {
        const __m256i v16 = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(src + i));
        const __m128i lo16 = _mm256_castsi256_si128(v16);
        const __m128i hi16 = _mm256_extracti128_si256(v16, 1);

        const __m256 fLo = _mm256_mul_ps(_mm256_cvtepi32_ps(_mm256_cvtepi16_epi32(lo16)), invScale);
        const __m256 fHi = _mm256_mul_ps(_mm256_cvtepi32_ps(_mm256_cvtepi16_epi32(hi16)), invScale);

        _mm256_storeu_ps(dst + i, fLo);
        _mm256_storeu_ps(dst + i + 8, fHi);
    }

    for (; i < totalScalars; ++i) {
        dst[i] = static_cast<float>(src[i]) * (1.0f / 32768.0f);
    }
}

#endif // FL2K_HAVE_X86_AVX2_TARGET

// ---------------- ARM64 NEON KERNEL (4 SAMPLES PER CYCLE) ----------------
#ifdef FL2K_HAVE_ARM_NEON

static inline int32x4_t evalSinQ15Neon(uint32x4_t phaseVec) noexcept
{
    const int32x4_t c32768 = vdupq_n_s32(32768);
    const int32x4_t c7373 = vdupq_n_s32(7373);

    int32x4_t s = vshrq_n_s32(vreinterpretq_s32_u32(phaseVec), 16);
    int32x4_t absS = vabsq_s32(s);
    int32x4_t y = vshrq_n_s32(vmulq_s32(s, vsubq_s32(c32768, absS)), 13);
    int32x4_t absY = vabsq_s32(y);
    int32x4_t diff = vsubq_s32(vshrq_n_s32(vmulq_s32(y, absY), 15), y);
    return vaddq_s32(y, vshrq_n_s32(vmulq_s32(c7373, diff), 15));
}

inline uint32_t mixComplexCF32Neon(
    const float* inIQ,
    int8_t* outDac,
    size_t count,
    uint32_t phase,
    uint32_t step,
    float scale,
    bool invertQ) noexcept
{
    const uint32x4_t quarterPi = vdupq_n_u32(0x40000000u);
    const uint32x4_t step4 = vdupq_n_u32(step * 4u);
    const uint32_t initP[4] = { phase, phase + step, phase + 2u * step, phase + 3u * step };
    uint32x4_t pVec = vld1q_u32(initP);
    const float32x4_t vOne = vdupq_n_f32(1.0f);
    const float32x4_t vMOne = vdupq_n_f32(-1.0f);

    size_t i = 0;
    for (; i + 4 <= count; i += 4) {
        float32x4x2_t iq = vld2q_f32(inIQ + 2 * i);
        float32x4_t cI = vminq_f32(vmaxq_f32(iq.val[0], vMOne), vOne);
        float32x4_t cQ = vminq_f32(vmaxq_f32(iq.val[1], vMOne), vOne);
        int32x4_t sI = vcvtq_s32_f32(vmulq_n_f32(cI, scale));
        int32x4_t sQ = vcvtq_s32_f32(vmulq_n_f32(cQ, scale));

        int32x4_t vSin = evalSinQ15Neon(pVec);
        int32x4_t vCos = evalSinQ15Neon(vaddq_u32(pVec, quarterPi));

        int32x4_t iPart = vmulq_s32(sI, vCos);
        int32x4_t qPart = vmulq_s32(sQ, vSin);
        int32x4_t sum = invertQ ? vaddq_s32(iPart, qPart) : vsubq_s32(iPart, qPart);
        int32x4_t rf = vmaxq_s32(vdupq_n_s32(-127), vminq_s32(vdupq_n_s32(127), vshrq_n_s32(sum, 15)));

        int16x4_t s16 = vqmovn_s32(rf);
        int8x8_t s8 = vqmovn_s16(vcombine_s16(s16, s16));
        vst1_lane_u32(reinterpret_cast<uint32_t*>(outDac + i), vreinterpret_u32_s8(s8), 0);

        pVec = vaddq_u32(pVec, step4);
    }

    phase += static_cast<uint32_t>(i) * step;
    if (i < count) {
        phase = mixComplexCF32Scalar(inIQ + 2 * i, outDac + i, count - i, phase, step, scale, invertQ);
    }
    return phase;
}

#endif // FL2K_HAVE_ARM_NEON

// ---------------- RUNTIME SIMD DISPATCHERS ----------------

inline bool cpuHasAvx2() noexcept
{
#if defined(FL2K_HAVE_X86_AVX2_TARGET) && (defined(__GNUC__) || defined(__clang__))
    static const bool supported = __builtin_cpu_supports("avx2");
    return supported;
#else
    return false;
#endif
}

inline void negateCopyInt8(const int8_t* __restrict src, int8_t* __restrict dst, size_t count) noexcept
{
#ifdef FL2K_HAVE_X86_AVX2_TARGET
    if (cpuHasAvx2()) {
        negateCopyInt8Avx2(src, dst, count);
        return;
    }
#endif
    negateCopyInt8Scalar(src, dst, count);
}

inline uint32_t mixComplexCF32(
    const float* inIQ, int8_t* outDac, size_t count,
    uint32_t phase, uint32_t step, float scale, bool invertQ) noexcept
{
#ifdef FL2K_HAVE_X86_AVX2_TARGET
    if (cpuHasAvx2()) {
        return mixComplexCF32Avx2(inIQ, outDac, count, phase, step, scale, invertQ);
    }
#endif
#ifdef FL2K_HAVE_ARM_NEON
    return mixComplexCF32Neon(inIQ, outDac, count, phase, step, scale, invertQ);
#else
    return mixComplexCF32Scalar(inIQ, outDac, count, phase, step, scale, invertQ);
#endif
}

inline uint32_t mixComplexCS8(
    const int8_t* inIQ, int8_t* outDac, size_t count,
    uint32_t phase, uint32_t step, int32_t gainQ8, bool invertQ) noexcept
{
#ifdef FL2K_HAVE_X86_AVX2_TARGET
    if (cpuHasAvx2()) {
        return mixComplexCS8Avx2(inIQ, outDac, count, phase, step, gainQ8, invertQ);
    }
#endif
    return mixComplexCS8Scalar(inIQ, outDac, count, phase, step, gainQ8, invertQ);
}

inline uint32_t mixRealF32(
    const float* inReal, int8_t* outDac, size_t count,
    uint32_t phase, uint32_t step, float scale) noexcept
{
#ifdef FL2K_HAVE_X86_AVX2_TARGET
    if (cpuHasAvx2()) {
        return mixRealF32Avx2(inReal, outDac, count, phase, step, scale);
    }
#endif
    return mixRealF32Scalar(inReal, outDac, count, phase, step, scale);
}

inline uint32_t mixRealS8(
    const int8_t* inReal, int8_t* outDac, size_t count,
    uint32_t phase, uint32_t step, int32_t gainQ8) noexcept
{
    return mixRealS8Scalar(inReal, outDac, count, phase, step, gainQ8);
}

inline void convertCs16ToCf32(const int16_t* __restrict src, float* __restrict dst, size_t numIqElems) noexcept
{
#ifdef FL2K_HAVE_X86_AVX2_TARGET
    if (cpuHasAvx2()) {
        convertCs16ToCf32Avx2(src, dst, numIqElems);
        return;
    }
#endif
    const size_t totalScalars = numIqElems * 2;
    for (size_t i = 0; i < totalScalars; ++i) {
        dst[i] = static_cast<float>(src[i]) * (1.0f / 32768.0f);
    }
}

// ---------------- HYBRID HALF-BAND (x2 / x4) + FAST-PATH AVX2 LINEAR RESAMPLER ----------------

enum class ResamplerInputFmt : uint8_t {
    CS8 = 0,
    CF32 = 1,
    PreScaledQ8 = 2 // Interleaved int32_t [I, Q] already scaled by gainQ8
};

// Stage 1: Host (CF32 or CS8) -> 2x oversampled interleaved int32_t Q8 [I, Q]
// 11-tap polyphase Half-Band FIR (>56 dB stopband, <0.04 dB passband ripple, 3 mults/sample)
inline void upsampleHalfBand2xFromHost(
    const void* inBuf,
    bool isCF32,
    size_t inCount,
    int32_t gainQ8,
    std::array<int32_t, 5>& histI,
    std::array<int32_t, 5>& histQ,
    int32_t* outIQ2x) noexcept
{
    constexpr int32_t kH0 = 19438; // +0.5932007 * 32768
    constexpr int32_t kH1 = -3650; // -0.1113892 * 32768
    constexpr int32_t kH2 = 596; // +0.0181885 * 32768 (2*(kH0+kH1+kH2) == 32768)

    const float* inF = static_cast<const float*>(inBuf);
    const int8_t* in8 = static_cast<const int8_t*>(inBuf);
    const float fScaleQ8 = 127.0f * static_cast<float>(gainQ8);

    int32_t dI0 = histI[0], dI1 = histI[1], dI2 = histI[2], dI3 = histI[3], dI4 = histI[4];
    int32_t dQ0 = histQ[0], dQ1 = histQ[1], dQ2 = histQ[2], dQ3 = histQ[3], dQ4 = histQ[4];

    for (size_t k = 0; k < inCount; ++k) {
        int32_t xI, xQ;
        if (isCF32) {
            float fi = inF[2 * k];
            float fq = inF[2 * k + 1];
            if (!(fi == fi))
                fi = 0.0f;
            if (!(fq == fq))
                fq = 0.0f;
            fi = std::max(-1.0f, std::min(1.0f, fi));
            fq = std::max(-1.0f, std::min(1.0f, fq));
            xI = static_cast<int32_t>(fi * fScaleQ8);
            xQ = static_cast<int32_t>(fq * fScaleQ8);
        } else {
            xI = static_cast<int32_t>(in8[2 * k]) * gainQ8;
            xQ = static_cast<int32_t>(in8[2 * k + 1]) * gainQ8;
        }

        // Even phase: pure center-tap delay
        outIQ2x[4 * k + 0] = dI2;
        outIQ2x[4 * k + 1] = dQ2;

        // Odd phase: symmetric 6-tap FIR folded into 3 multiplies with int64_t accumulator
        const int64_t accI = static_cast<int64_t>(kH0) * (static_cast<int64_t>(dI3) + static_cast<int64_t>(dI2))
            + static_cast<int64_t>(kH1) * (static_cast<int64_t>(dI4) + static_cast<int64_t>(dI1))
            + static_cast<int64_t>(kH2) * (static_cast<int64_t>(xI) + static_cast<int64_t>(dI0))
            + 16384LL;
        const int64_t accQ = static_cast<int64_t>(kH0) * (static_cast<int64_t>(dQ3) + static_cast<int64_t>(dQ2))
            + static_cast<int64_t>(kH1) * (static_cast<int64_t>(dQ4) + static_cast<int64_t>(dQ1))
            + static_cast<int64_t>(kH2) * (static_cast<int64_t>(xQ) + static_cast<int64_t>(dQ0))
            + 16384LL;
        outIQ2x[4 * k + 2] = static_cast<int32_t>(accI >> 15);
        outIQ2x[4 * k + 3] = static_cast<int32_t>(accQ >> 15);

        dI0 = dI1;
        dI1 = dI2;
        dI2 = dI3;
        dI3 = dI4;
        dI4 = xI;

        dQ0 = dQ1;
        dQ1 = dQ2;
        dQ2 = dQ3;
        dQ3 = dQ4;
        dQ4 = xQ;
    }

    histI = { dI0, dI1, dI2, dI3, dI4 };
    histQ = { dQ0, dQ1, dQ2, dQ3, dQ4 };
}

// Stage 2: PreScaledQ8 (2x) -> PreScaledQ8 (4x) interleaved int32_t Q8 [I, Q]
inline void upsampleHalfBand2xFromQ8(
    const int32_t* inIQ,
    size_t inCount,
    std::array<int32_t, 5>& histI,
    std::array<int32_t, 5>& histQ,
    int32_t* outIQ2x) noexcept
{
    constexpr int32_t kH0 = 19438;
    constexpr int32_t kH1 = -3650;
    constexpr int32_t kH2 = 596;

    int32_t dI0 = histI[0], dI1 = histI[1], dI2 = histI[2], dI3 = histI[3], dI4 = histI[4];
    int32_t dQ0 = histQ[0], dQ1 = histQ[1], dQ2 = histQ[2], dQ3 = histQ[3], dQ4 = histQ[4];

    for (size_t k = 0; k < inCount; ++k) {
        const int32_t xI = inIQ[2 * k + 0];
        const int32_t xQ = inIQ[2 * k + 1];

        outIQ2x[4 * k + 0] = dI2;
        outIQ2x[4 * k + 1] = dQ2;
        const int64_t accI = static_cast<int64_t>(kH0) * (static_cast<int64_t>(dI3) + static_cast<int64_t>(dI2))
            + static_cast<int64_t>(kH1) * (static_cast<int64_t>(dI4) + static_cast<int64_t>(dI1))
            + static_cast<int64_t>(kH2) * (static_cast<int64_t>(xI) + static_cast<int64_t>(dI0))
            + 16384LL;
        const int64_t accQ = static_cast<int64_t>(kH0) * (static_cast<int64_t>(dQ3) + static_cast<int64_t>(dQ2))
            + static_cast<int64_t>(kH1) * (static_cast<int64_t>(dQ4) + static_cast<int64_t>(dQ1))
            + static_cast<int64_t>(kH2) * (static_cast<int64_t>(xQ) + static_cast<int64_t>(dQ0))
            + 16384LL;
        outIQ2x[4 * k + 2] = static_cast<int32_t>(accI >> 15);
        outIQ2x[4 * k + 3] = static_cast<int32_t>(accQ >> 15);

        dI0 = dI1;
        dI1 = dI2;
        dI2 = dI3;
        dI3 = dI4;
        dI4 = xI;

        dQ0 = dQ1;
        dQ1 = dQ2;
        dQ2 = dQ3;
        dQ3 = dQ4;
        dQ4 = xQ;
    }

    histI = { dI0, dI1, dI2, dI3, dI4 };
    histQ = { dQ0, dQ1, dQ2, dQ3, dQ4 };
}

inline void loadResamplerSampleQ8(
    const void* inBuf,
    ResamplerInputFmt fmt,
    size_t k,
    int32_t gainQ8,
    float fScaleQ8,
    int32_t& oI,
    int32_t& oQ) noexcept
{
    if (fmt == ResamplerInputFmt::PreScaledQ8) {
        const int32_t* in32 = static_cast<const int32_t*>(inBuf);
        oI = in32[2 * k];
        oQ = in32[2 * k + 1];
    } else if (fmt == ResamplerInputFmt::CF32) {
        const float* inF = static_cast<const float*>(inBuf);
        float fi = inF[2 * k];
        float fq = inF[2 * k + 1];
        if (!(fi == fi))
            fi = 0.0f;
        if (!(fq == fq))
            fq = 0.0f;
        fi = std::max(-1.0f, std::min(1.0f, fi));
        fq = std::max(-1.0f, std::min(1.0f, fq));
        oI = static_cast<int32_t>(fi * fScaleQ8);
        oQ = static_cast<int32_t>(fq * fScaleQ8);
    } else {
        const int8_t* in8 = static_cast<const int8_t*>(inBuf);
        oI = static_cast<int32_t>(in8[2 * k]) * gainQ8;
        oQ = static_cast<int32_t>(in8[2 * k + 1]) * gainQ8;
    }
}

// ---------------- CONTINUOUS LINEAR RESAMPLER + NCO ----------------
// Interpolates seamlessly from host or Half-Band (2x/4x) rates to high FL2000
// DAC clock rates (up to 185 MS/s), attenuating alias lobes with sinc^2.

inline size_t mixLinearInterpNcoScalar(
    const void* inBuf,
    ResamplerInputFmt fmt,
    size_t inCount,
    int8_t* outDac,
    size_t outMax,
    uint64_t& posQ32,
    uint64_t stepQ32,
    int32_t& prevI,
    int32_t& prevQ,
    uint32_t& ncoPhase,
    uint32_t ncoStep,
    int32_t gainQ8,
    bool invertQ,
    bool& inputDone) noexcept
{
    if (inCount == 0) {
        inputDone = true;
        return 0;
    }
    if (outMax == 0) {
        inputDone = false;
        return 0;
    }

    const float fScaleQ8 = 127.0f * static_cast<float>(gainQ8);
    const int32_t qSign = invertQ ? 1 : -1;

    const uint64_t endPosQ32 = static_cast<uint64_t>(inCount) << 32;
    uint64_t pos = posQ32;
    uint32_t phase = ncoPhase;
    size_t generated = 0;

    size_t cachedIdx = ~static_cast<size_t>(0);
    int32_t i0 = prevI, q0 = prevQ, i1 = prevI, q1 = prevQ;

    while (generated < outMax && pos < endPosQ32) {
        const size_t idx = static_cast<size_t>(pos >> 32);
        if (idx != cachedIdx) {
            cachedIdx = idx;
            if (idx == 0) {
                i0 = prevI;
                q0 = prevQ;
            } else {
                loadResamplerSampleQ8(inBuf, fmt, idx - 1, gainQ8, fScaleQ8, i0, q0);
            }
            loadResamplerSampleQ8(inBuf, fmt, idx, gainQ8, fScaleQ8, i1, q1);
        }

        const int32_t fracQ15 = static_cast<int32_t>((pos >> 17) & 0x7FFFu);
        const int32_t curI = (i0 + (((i1 - i0) * fracQ15) >> 15)) >> 8;
        const int32_t curQ = (q0 + (((q1 - q0) * fracQ15) >> 15)) >> 8;

        int32_t sSin, sCos;
        sincosQ15Scalar(phase, sSin, sCos);
        const int32_t rf = (curI * sCos + qSign * curQ * sSin) >> 15;
        outDac[generated++] = clampS8(rf);

        pos += stepQ32;
        phase += ncoStep;
    }

    if (pos >= endPosQ32) {
        loadResamplerSampleQ8(inBuf, fmt, inCount - 1, gainQ8, fScaleQ8, prevI, prevQ);
        pos -= endPosQ32;
        inputDone = true;
    } else {
        inputDone = false;
    }

    posQ32 = pos;
    ncoPhase = phase;
    return generated;
}

#ifdef FL2K_HAVE_X86_AVX2_TARGET
__attribute__((target("avx2"))) inline size_t mixLinearInterpNcoAvx2(
    const void* inBuf,
    ResamplerInputFmt fmt,
    size_t inCount,
    int8_t* outDac,
    size_t outMax,
    uint64_t& posQ32,
    uint64_t stepQ32,
    int32_t& prevI,
    int32_t& prevQ,
    uint32_t& ncoPhase,
    uint32_t ncoStep,
    int32_t gainQ8,
    bool invertQ,
    bool& inputDone) noexcept
{
    if (inCount == 0) {
        inputDone = true;
        return 0;
    }
    if (outMax == 0) {
        inputDone = false;
        return 0;
    }

    const float fScaleQ8 = 127.0f * static_cast<float>(gainQ8);
    const uint64_t endPosQ32 = static_cast<uint64_t>(inCount) << 32;
    uint64_t pos = posQ32;
    uint32_t phase = ncoPhase;
    size_t generated = 0;

    const __m256i quarterPi = _mm256_set1_epi32(0x40000000u);
    const __m256i step8 = _mm256_set1_epi32(static_cast<int32_t>(ncoStep * 8u));
    __m256i pVec = _mm256_setr_epi32(
        static_cast<int32_t>(phase),
        static_cast<int32_t>(phase + ncoStep),
        static_cast<int32_t>(phase + ncoStep * 2u),
        static_cast<int32_t>(phase + ncoStep * 3u),
        static_cast<int32_t>(phase + ncoStep * 4u),
        static_cast<int32_t>(phase + ncoStep * 5u),
        static_cast<int32_t>(phase + ncoStep * 6u),
        static_cast<int32_t>(phase + ncoStep * 7u));

    const uint64_t s1 = stepQ32;
    const uint64_t s2 = stepQ32 * 2ULL;
    const uint64_t s3 = stepQ32 * 3ULL;
    const uint64_t s4 = stepQ32 * 4ULL;
    const uint64_t s5 = stepQ32 * 5ULL;
    const uint64_t s6 = stepQ32 * 6ULL;
    const uint64_t s7 = stepQ32 * 7ULL;
    const uint64_t s8 = stepQ32 * 8ULL;

    size_t cachedIdx = ~static_cast<size_t>(0);
    int32_t i0 = prevI, q0 = prevQ, di = 0, dq = 0;

    while (generated + 8 <= outMax && (pos + s7) < endPosQ32) {
        __m256i sI, sQ;
        const size_t idx0 = static_cast<size_t>(pos >> 32);
        const size_t idx7 = static_cast<size_t>((pos + s7) >> 32);

        if (idx0 == idx7) {
            // FAST PATH: all 8 DAC outputs share the exact same input segment (idx0 - 1, idx0)
            if (idx0 != cachedIdx) {
                cachedIdx = idx0;
                if (idx0 == 0) {
                    i0 = prevI;
                    q0 = prevQ;
                } else {
                    loadResamplerSampleQ8(inBuf, fmt, idx0 - 1, gainQ8, fScaleQ8, i0, q0);
                }
                int32_t i1, q1;
                loadResamplerSampleQ8(inBuf, fmt, idx0, gainQ8, fScaleQ8, i1, q1);
                di = i1 - i0;
                dq = q1 - q0;
            }

            const __m256i vFrac = _mm256_setr_epi32(
                static_cast<int32_t>((pos >> 17) & 0x7FFFu),
                static_cast<int32_t>(((pos + s1) >> 17) & 0x7FFFu),
                static_cast<int32_t>(((pos + s2) >> 17) & 0x7FFFu),
                static_cast<int32_t>(((pos + s3) >> 17) & 0x7FFFu),
                static_cast<int32_t>(((pos + s4) >> 17) & 0x7FFFu),
                static_cast<int32_t>(((pos + s5) >> 17) & 0x7FFFu),
                static_cast<int32_t>(((pos + s6) >> 17) & 0x7FFFu),
                static_cast<int32_t>(((pos + s7) >> 17) & 0x7FFFu));

            const __m256i vI0 = _mm256_set1_epi32(i0);
            const __m256i vQ0 = _mm256_set1_epi32(q0);
            const __m256i vDi = _mm256_set1_epi32(di);
            const __m256i vDq = _mm256_set1_epi32(dq);

            sI = _mm256_srai_epi32(_mm256_add_epi32(vI0, _mm256_srai_epi32(_mm256_mullo_epi32(vDi, vFrac), 15)), 8);
            sQ = _mm256_srai_epi32(_mm256_add_epi32(vQ0, _mm256_srai_epi32(_mm256_mullo_epi32(vDq, vFrac), 15)), 8);
            pos += s8;
        } else {
            // BOUNDARY PATH: crosses an input sample boundary within this 8-sample vector
            alignas(32) int32_t iArr[8];
            alignas(32) int32_t qArr[8];

            for (int k = 0; k < 8; ++k) {
                const size_t idx = static_cast<size_t>(pos >> 32);
                if (idx != cachedIdx) {
                    cachedIdx = idx;
                    if (idx == 0) {
                        i0 = prevI;
                        q0 = prevQ;
                    } else {
                        loadResamplerSampleQ8(inBuf, fmt, idx - 1, gainQ8, fScaleQ8, i0, q0);
                    }
                    int32_t i1, q1;
                    loadResamplerSampleQ8(inBuf, fmt, idx, gainQ8, fScaleQ8, i1, q1);
                    di = i1 - i0;
                    dq = q1 - q0;
                }
                const int32_t fracQ15 = static_cast<int32_t>((pos >> 17) & 0x7FFFu);
                iArr[k] = (i0 + ((di * fracQ15) >> 15)) >> 8;
                qArr[k] = (q0 + ((dq * fracQ15) >> 15)) >> 8;
                pos += stepQ32;
            }

            sI = _mm256_load_si256(reinterpret_cast<const __m256i*>(iArr));
            sQ = _mm256_load_si256(reinterpret_cast<const __m256i*>(qArr));
        }

        __m256i vSin = evalSinQ15Avx2(pVec);
        __m256i vCos = evalSinQ15Avx2(_mm256_add_epi32(pVec, quarterPi));

        __m256i iPart = _mm256_mullo_epi32(sI, vCos);
        __m256i qPart = _mm256_mullo_epi32(sQ, vSin);
        __m256i sum = invertQ ? _mm256_add_epi32(iPart, qPart)
                              : _mm256_sub_epi32(iPart, qPart);

        pack8Int32ToInt8Avx2(_mm256_srai_epi32(sum, 15), outDac + generated);
        pVec = _mm256_add_epi32(pVec, step8);
        generated += 8;
    }

    phase += static_cast<uint32_t>(generated) * ncoStep;
    posQ32 = pos;
    ncoPhase = phase;

    if (generated < outMax && posQ32 < endPosQ32) {
        generated += mixLinearInterpNcoScalar(
            inBuf, fmt, inCount, outDac + generated, outMax - generated,
            posQ32, stepQ32, prevI, prevQ, ncoPhase, ncoStep, gainQ8, invertQ, inputDone);
    } else if (posQ32 >= endPosQ32) {
        loadResamplerSampleQ8(inBuf, fmt, inCount - 1, gainQ8, fScaleQ8, prevI, prevQ);
        posQ32 -= endPosQ32;
        inputDone = true;
    } else {
        inputDone = false;
    }

    return generated;
}
#endif

inline size_t mixLinearInterpNco(
    const void* inBuf,
    ResamplerInputFmt fmt,
    size_t inCount,
    int8_t* outDac,
    size_t outMax,
    uint64_t& posQ32,
    uint64_t stepQ32,
    int32_t& prevI,
    int32_t& prevQ,
    uint32_t& ncoPhase,
    uint32_t ncoStep,
    int32_t gainQ8,
    bool invertQ,
    bool& inputDone) noexcept
{
#ifdef FL2K_HAVE_X86_AVX2_TARGET
    if (cpuHasAvx2()) {
        return mixLinearInterpNcoAvx2(
            inBuf, fmt, inCount, outDac, outMax,
            posQ32, stepQ32, prevI, prevQ, ncoPhase, ncoStep, gainQ8, invertQ, inputDone);
    }
#endif
    return mixLinearInterpNcoScalar(
        inBuf, fmt, inCount, outDac, outMax,
        posQ32, stepQ32, prevI, prevQ, ncoPhase, ncoStep, gainQ8, invertQ, inputDone);
}

// ---------------- CONTINUOUS LINEAR RESAMPLER FOR BASEBAND DUAL-IQ ----------------
// Routes linearly interpolated I -> outG (Green, Pin 2) and Q -> outB (Blue, Pin 3),
// leaving Red (Pin 1) idle for classic osmo-fl2k Direct-RF wiring.

inline size_t mixLinearInterpDualIqScalar(
    const void* inBuf,
    ResamplerInputFmt fmt,
    size_t inCount,
    int8_t* outG,
    int8_t* outB,
    size_t outMax,
    uint64_t& posQ32,
    uint64_t stepQ32,
    int32_t& prevI,
    int32_t& prevQ,
    int32_t gainQ8,
    bool& inputDone) noexcept
{
    if (inCount == 0) {
        inputDone = true;
        return 0;
    }
    if (outMax == 0) {
        inputDone = false;
        return 0;
    }

    const float fScaleQ8 = 127.0f * static_cast<float>(gainQ8);
    const uint64_t endPosQ32 = static_cast<uint64_t>(inCount) << 32;
    uint64_t pos = posQ32;
    size_t generated = 0;

    size_t cachedIdx = ~static_cast<size_t>(0);
    int32_t i0 = prevI, q0 = prevQ, i1 = prevI, q1 = prevQ;

    while (generated < outMax && pos < endPosQ32) {
        const size_t idx = static_cast<size_t>(pos >> 32);
        if (idx != cachedIdx) {
            cachedIdx = idx;
            if (idx == 0) {
                i0 = prevI;
                q0 = prevQ;
            } else {
                loadResamplerSampleQ8(inBuf, fmt, idx - 1, gainQ8, fScaleQ8, i0, q0);
            }
            loadResamplerSampleQ8(inBuf, fmt, idx, gainQ8, fScaleQ8, i1, q1);
        }

        const int32_t fracQ15 = static_cast<int32_t>((pos >> 17) & 0x7FFFu);
        const int32_t curI = (i0 + (((i1 - i0) * fracQ15) >> 15)) >> 8;
        const int32_t curQ = (q0 + (((q1 - q0) * fracQ15) >> 15)) >> 8;

        outG[generated] = clampS8(curI);
        outB[generated] = clampS8(curQ);
        ++generated;
        pos += stepQ32;
    }

    if (pos >= endPosQ32) {
        loadResamplerSampleQ8(inBuf, fmt, inCount - 1, gainQ8, fScaleQ8, prevI, prevQ);
        pos -= endPosQ32;
        inputDone = true;
    } else {
        inputDone = false;
    }

    posQ32 = pos;
    return generated;
}

#ifdef FL2K_HAVE_X86_AVX2_TARGET
__attribute__((target("avx2"))) inline size_t mixLinearInterpDualIqAvx2(
    const void* inBuf,
    ResamplerInputFmt fmt,
    size_t inCount,
    int8_t* outG,
    int8_t* outB,
    size_t outMax,
    uint64_t& posQ32,
    uint64_t stepQ32,
    int32_t& prevI,
    int32_t& prevQ,
    int32_t gainQ8,
    bool& inputDone) noexcept
{
    if (inCount == 0) {
        inputDone = true;
        return 0;
    }
    if (outMax == 0) {
        inputDone = false;
        return 0;
    }

    const float fScaleQ8 = 127.0f * static_cast<float>(gainQ8);
    const uint64_t endPosQ32 = static_cast<uint64_t>(inCount) << 32;
    uint64_t pos = posQ32;
    size_t generated = 0;

    const uint64_t s1 = stepQ32;
    const uint64_t s2 = stepQ32 * 2ULL;
    const uint64_t s3 = stepQ32 * 3ULL;
    const uint64_t s4 = stepQ32 * 4ULL;
    const uint64_t s5 = stepQ32 * 5ULL;
    const uint64_t s6 = stepQ32 * 6ULL;
    const uint64_t s7 = stepQ32 * 7ULL;
    const uint64_t s8 = stepQ32 * 8ULL;

    size_t cachedIdx = ~static_cast<size_t>(0);
    int32_t i0 = prevI, q0 = prevQ, di = 0, dq = 0;

    while (generated + 8 <= outMax && (pos + s7) < endPosQ32) {
        __m256i curI, curQ;
        const size_t idx0 = static_cast<size_t>(pos >> 32);
        const size_t idx7 = static_cast<size_t>((pos + s7) >> 32);

        if (idx0 == idx7) {
            // FAST PATH: all 8 I/Q outputs interpolate across the exact same (idx0 - 1, idx0) pair
            if (idx0 != cachedIdx) {
                cachedIdx = idx0;
                if (idx0 == 0) {
                    i0 = prevI;
                    q0 = prevQ;
                } else {
                    loadResamplerSampleQ8(inBuf, fmt, idx0 - 1, gainQ8, fScaleQ8, i0, q0);
                }
                int32_t i1, q1;
                loadResamplerSampleQ8(inBuf, fmt, idx0, gainQ8, fScaleQ8, i1, q1);
                di = i1 - i0;
                dq = q1 - q0;
            }

            const __m256i vFrac = _mm256_setr_epi32(
                static_cast<int32_t>((pos >> 17) & 0x7FFFu),
                static_cast<int32_t>(((pos + s1) >> 17) & 0x7FFFu),
                static_cast<int32_t>(((pos + s2) >> 17) & 0x7FFFu),
                static_cast<int32_t>(((pos + s3) >> 17) & 0x7FFFu),
                static_cast<int32_t>(((pos + s4) >> 17) & 0x7FFFu),
                static_cast<int32_t>(((pos + s5) >> 17) & 0x7FFFu),
                static_cast<int32_t>(((pos + s6) >> 17) & 0x7FFFu),
                static_cast<int32_t>(((pos + s7) >> 17) & 0x7FFFu));

            const __m256i vI0 = _mm256_set1_epi32(i0);
            const __m256i vQ0 = _mm256_set1_epi32(q0);
            const __m256i vDi = _mm256_set1_epi32(di);
            const __m256i vDq = _mm256_set1_epi32(dq);

            curI = _mm256_srai_epi32(_mm256_add_epi32(vI0, _mm256_srai_epi32(_mm256_mullo_epi32(vDi, vFrac), 15)), 8);
            curQ = _mm256_srai_epi32(_mm256_add_epi32(vQ0, _mm256_srai_epi32(_mm256_mullo_epi32(vDq, vFrac), 15)), 8);
            pos += s8;
        } else {
            alignas(32) int32_t baseI[8];
            alignas(32) int32_t baseQ[8];
            alignas(32) int32_t diffI[8];
            alignas(32) int32_t diffQ[8];
            alignas(32) int32_t frac[8];

            for (int k = 0; k < 8; ++k) {
                const size_t idx = static_cast<size_t>(pos >> 32);
                if (idx != cachedIdx) {
                    cachedIdx = idx;
                    if (idx == 0) {
                        i0 = prevI;
                        q0 = prevQ;
                    } else {
                        loadResamplerSampleQ8(inBuf, fmt, idx - 1, gainQ8, fScaleQ8, i0, q0);
                    }
                    int32_t i1, q1;
                    loadResamplerSampleQ8(inBuf, fmt, idx, gainQ8, fScaleQ8, i1, q1);
                    di = i1 - i0;
                    dq = q1 - q0;
                }
                baseI[k] = i0;
                baseQ[k] = q0;
                diffI[k] = di;
                diffQ[k] = dq;
                frac[k] = static_cast<int32_t>((pos >> 17) & 0x7FFFu);
                pos += stepQ32;
            }

            const __m256i vFrac = _mm256_load_si256(reinterpret_cast<const __m256i*>(frac));
            const __m256i vBaseI = _mm256_load_si256(reinterpret_cast<const __m256i*>(baseI));
            const __m256i vBaseQ = _mm256_load_si256(reinterpret_cast<const __m256i*>(baseQ));
            const __m256i vDiffI = _mm256_load_si256(reinterpret_cast<const __m256i*>(diffI));
            const __m256i vDiffQ = _mm256_load_si256(reinterpret_cast<const __m256i*>(diffQ));

            curI = _mm256_srai_epi32(
                _mm256_add_epi32(vBaseI, _mm256_srai_epi32(_mm256_mullo_epi32(vDiffI, vFrac), 15)), 8);
            curQ = _mm256_srai_epi32(
                _mm256_add_epi32(vBaseQ, _mm256_srai_epi32(_mm256_mullo_epi32(vDiffQ, vFrac), 15)), 8);
        }

        pack8Int32ToInt8Avx2(curI, outG + generated);
        pack8Int32ToInt8Avx2(curQ, outB + generated);
        generated += 8;
    }

    posQ32 = pos;

    if (generated < outMax && posQ32 < endPosQ32) {
        generated += mixLinearInterpDualIqScalar(
            inBuf, fmt, inCount, outG + generated, outB + generated, outMax - generated,
            posQ32, stepQ32, prevI, prevQ, gainQ8, inputDone);
    } else if (posQ32 >= endPosQ32) {
        loadResamplerSampleQ8(inBuf, fmt, inCount - 1, gainQ8, fScaleQ8, prevI, prevQ);
        posQ32 -= endPosQ32;
        inputDone = true;
    } else {
        inputDone = false;
    }

    return generated;
}
#endif

inline size_t mixLinearInterpDualIq(
    const void* inBuf,
    ResamplerInputFmt fmt,
    size_t inCount,
    int8_t* outG,
    int8_t* outB,
    size_t outMax,
    uint64_t& posQ32,
    uint64_t stepQ32,
    int32_t& prevI,
    int32_t& prevQ,
    int32_t gainQ8,
    bool& inputDone) noexcept
{
#ifdef FL2K_HAVE_X86_AVX2_TARGET
    if (cpuHasAvx2()) {
        return mixLinearInterpDualIqAvx2(
            inBuf, fmt, inCount, outG, outB, outMax,
            posQ32, stepQ32, prevI, prevQ, gainQ8, inputDone);
    }
#endif
    return mixLinearInterpDualIqScalar(
        inBuf, fmt, inCount, outG, outB, outMax,
        posQ32, stepQ32, prevI, prevQ, gainQ8, inputDone);
}

} // namespace fl2k_dsp
