/*!
 * \file volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn.h
 * \brief VOLK_GNSSSDR kernel: Resamples multiple real 32-bit float code replicas using zero-order hold.
 * \authors <ul>
 *          <li> Cillian O'Driscoll, 2017. cillian.odirscoll(at)gmail.com
 *          <li> Javier Arribas, 2018. javiarribas(at)gmail.com
 *          </ul>
 *
 * VOLK_GNSSSDR kernel that generates each code replica at its requested fractional-chip offset
 * along a shared per-sample phase trajectory. It is optimized for the Early, Prompt, and Late
 * replicas used by GNSS tracking correlators.
 *
 * -----------------------------------------------------------------------------
 *
 * GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
 * This file is part of GNSS-SDR.
 *
 * Copyright (C) 2010-2020  (see AUTHORS file for a list of contributors)
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * -----------------------------------------------------------------------------
 */

/*!
 * \page volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn
 *
 * \b Overview
 *
 * Resamples a 32-bit floating point vector , providing \p num_out_vectors outputs.
 *
 * <b>Dispatcher Prototype</b>
 * \code
 * void volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn(float** result, const float* local_code, float rem_code_phase_chips, float code_phase_step_chips, float code_phase_rate_step_chips, float* shifts_chips, unsigned int code_length_chips, int num_out_vectors, unsigned int num_points)
 * \endcode
 *
 * \b Inputs
 * \li local_code:                 Vector to be resampled.
 * \li rem_code_phase_chips:       Remnant code phase [chips].
 * \li code_phase_step_chips:      Phase increment per sample [chips/sample].
 * \li code_phase_rate_step_chips: Phase rate increment per sample [chips/sample^2].
 * \li shifts_chips:               Vector of floats that defines the spacing (in chips) between the replicas of \p local_code
 * \li code_length_chips:          Code length in chips.
 * \li num_out_vectors             Number of output vectors.
 * \li num_points:                 The number of data values to be in the resampled vector.
 *
 * \b Outputs
 * \li result:                     Pointer to a vector of pointers where the results will be stored.
 *
 */

#ifndef INCLUDED_volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn_H
#define INCLUDED_volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn_H

#include <volk_gnsssdr/volk_gnsssdr_common.h>
#include <math.h>
#include <stdint.h> /* int64_t */


static inline float volk_gnsssdr_32f_xn_high_dynamics_resampler_code_phase(unsigned int n,
    float rem_code_phase_chips,
    float code_phase_step_chips,
    float code_phase_rate_step_chips,
    float shift_chips)
{
    const float sample_index = (float)n;
    const float squared_sample_index = sample_index * sample_index;
    return code_phase_step_chips * sample_index +
           code_phase_rate_step_chips * squared_sample_index +
           shift_chips - rem_code_phase_chips;
}


static inline unsigned int volk_gnsssdr_32f_xn_high_dynamics_resampler_code_index(float code_phase_chips, unsigned int code_length_chips)
{
    const int64_t chip_index = (int64_t)floorf(code_phase_chips);
    const int64_t code_length = (int64_t)code_length_chips;
    int64_t wrapped_index = chip_index % code_length;
    if (wrapped_index < 0)
        {
            wrapped_index += code_length;
        }
    return (unsigned int)wrapped_index;
}


static inline void volk_gnsssdr_32f_xn_high_dynamics_resampler_resample_tap(float* result,
    const float* local_code,
    float rem_code_phase_chips,
    float code_phase_step_chips,
    float code_phase_rate_step_chips,
    float shift_chips,
    unsigned int code_length_chips,
    unsigned int first_sample,
    unsigned int num_points)
{
    for (unsigned int n = first_sample; n < num_points; ++n)
        {
            const float code_phase_chips = volk_gnsssdr_32f_xn_high_dynamics_resampler_code_phase(n,
                rem_code_phase_chips,
                code_phase_step_chips,
                code_phase_rate_step_chips,
                shift_chips);
            const unsigned int code_index = volk_gnsssdr_32f_xn_high_dynamics_resampler_code_index(code_phase_chips, code_length_chips);
            result[n] = local_code[code_index];
        }
}


#ifdef LV_HAVE_GENERIC
static inline void volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn_generic(float** result, const float* local_code, float rem_code_phase_chips, float code_phase_step_chips, float code_phase_rate_step_chips, float* shifts_chips, unsigned int code_length_chips, int num_out_vectors, unsigned int num_points)
{
    for (int tap = 0; tap < num_out_vectors; ++tap)
        {
            volk_gnsssdr_32f_xn_high_dynamics_resampler_resample_tap(result[tap],
                local_code,
                rem_code_phase_chips,
                code_phase_step_chips,
                code_phase_rate_step_chips,
                shifts_chips[tap],
                code_length_chips,
                0,
                num_points);
        }
}
#endif /*LV_HAVE_GENERIC*/


#ifdef LV_HAVE_SSE3
#include <pmmintrin.h>
static inline void volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn_a_sse3(float** result, const float* local_code, float rem_code_phase_chips, float code_phase_step_chips, float code_phase_rate_step_chips, float* shifts_chips, unsigned int code_length_chips, int num_out_vectors, unsigned int num_points)
{
    const unsigned int vector_points = num_points / 4 * 4;
    const __m128 ones = _mm_set1_ps(1.0f);
    const __m128 fours = _mm_set1_ps(4.0f);
    const __m128 rem = _mm_set1_ps(rem_code_phase_chips);
    const __m128 step = _mm_set1_ps(code_phase_step_chips);
    const __m128 rate = _mm_set1_ps(code_phase_rate_step_chips);
    const __m128 code_length = _mm_set1_ps((float)code_length_chips);
    const __m128 zeros = _mm_setzero_ps();
    const __m128 first_indices = _mm_set_ps(3.0f, 2.0f, 1.0f, 0.0f);
    __VOLK_ATTR_ALIGNED(16) int code_indices[4];

    for (int tap = 0; tap < num_out_vectors; ++tap)
        {
            const __m128 shift = _mm_set1_ps(shifts_chips[tap]);
            __m128 sample_indices = first_indices;
            for (unsigned int n = 0; n < vector_points; n += 4)
                {
                    __m128 phase = _mm_mul_ps(step, sample_indices);
                    phase = _mm_add_ps(phase, _mm_mul_ps(rate, _mm_mul_ps(sample_indices, sample_indices)));
                    phase = _mm_add_ps(phase, shift);
                    phase = _mm_sub_ps(phase, rem);

                    // Floor the phase using SSE3 instructions, then use floor division
                    // to wrap into [0, code_length_chips) even for multiple negative periods.
                    const __m128 phase_truncated = _mm_cvtepi32_ps(_mm_cvttps_epi32(phase));
                    const __m128 phase_rounds_down = _mm_cmpgt_ps(phase_truncated, phase);
                    phase = _mm_sub_ps(phase_truncated, _mm_and_ps(phase_rounds_down, ones));
                    const __m128 quotient = _mm_div_ps(phase, code_length);
                    const __m128 quotient_truncated = _mm_cvtepi32_ps(_mm_cvttps_epi32(quotient));
                    const __m128 quotient_rounds_down = _mm_cmpgt_ps(quotient_truncated, quotient);
                    const __m128 quotient_floor = _mm_sub_ps(quotient_truncated, _mm_and_ps(quotient_rounds_down, ones));
                    phase = _mm_sub_ps(phase, _mm_mul_ps(quotient_floor, code_length));
                    phase = _mm_sub_ps(phase, _mm_and_ps(_mm_cmpge_ps(phase, code_length), code_length));
                    phase = _mm_add_ps(phase, _mm_and_ps(_mm_cmplt_ps(phase, zeros), code_length));
                    _mm_store_si128((__m128i*)code_indices, _mm_cvttps_epi32(phase));

                    for (unsigned int k = 0; k < 4; ++k)
                        {
                            result[tap][n + k] = local_code[code_indices[k]];
                        }
                    sample_indices = _mm_add_ps(sample_indices, fours);
                }

            volk_gnsssdr_32f_xn_high_dynamics_resampler_resample_tap(result[tap],
                local_code,
                rem_code_phase_chips,
                code_phase_step_chips,
                code_phase_rate_step_chips,
                shifts_chips[tap],
                code_length_chips,
                vector_points,
                num_points);
        }
}

#endif /* LV_HAVE_SSE3 */

#ifdef LV_HAVE_SSE3
static inline void volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn_u_sse3(float** result, const float* local_code, float rem_code_phase_chips, float code_phase_step_chips, float code_phase_rate_step_chips, float* shifts_chips, unsigned int code_length_chips, int num_out_vectors, unsigned int num_points)
{
    volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn_a_sse3(result, local_code, rem_code_phase_chips, code_phase_step_chips, code_phase_rate_step_chips, shifts_chips, code_length_chips, num_out_vectors, num_points);
}
#endif /* LV_HAVE_SSE3 */


#ifdef LV_HAVE_SSE4_1
#include <smmintrin.h>
static inline void volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn_a_sse4_1(float** result, const float* local_code, float rem_code_phase_chips, float code_phase_step_chips, float code_phase_rate_step_chips, float* shifts_chips, unsigned int code_length_chips, int num_out_vectors, unsigned int num_points)
{
    const unsigned int vector_points = num_points / 4 * 4;
    const __m128 fours = _mm_set1_ps(4.0f);
    const __m128 rem = _mm_set1_ps(rem_code_phase_chips);
    const __m128 step = _mm_set1_ps(code_phase_step_chips);
    const __m128 rate = _mm_set1_ps(code_phase_rate_step_chips);
    const __m128 code_length = _mm_set1_ps((float)code_length_chips);
    const __m128 zeros = _mm_setzero_ps();
    const __m128 first_indices = _mm_set_ps(3.0f, 2.0f, 1.0f, 0.0f);
    __VOLK_ATTR_ALIGNED(16) int code_indices[4];

    for (int tap = 0; tap < num_out_vectors; ++tap)
        {
            const __m128 shift = _mm_set1_ps(shifts_chips[tap]);
            __m128 sample_indices = first_indices;
            for (unsigned int n = 0; n < vector_points; n += 4)
                {
                    __m128 phase = _mm_mul_ps(step, sample_indices);
                    phase = _mm_add_ps(phase, _mm_mul_ps(rate, _mm_mul_ps(sample_indices, sample_indices)));
                    phase = _mm_add_ps(phase, shift);
                    phase = _mm_sub_ps(phase, rem);
                    phase = _mm_floor_ps(phase);
                    const __m128 quotient = _mm_floor_ps(_mm_div_ps(phase, code_length));
                    phase = _mm_sub_ps(phase, _mm_mul_ps(quotient, code_length));
                    phase = _mm_sub_ps(phase, _mm_and_ps(_mm_cmpge_ps(phase, code_length), code_length));
                    phase = _mm_add_ps(phase, _mm_and_ps(_mm_cmplt_ps(phase, zeros), code_length));
                    _mm_store_si128((__m128i*)code_indices, _mm_cvttps_epi32(phase));

                    for (unsigned int k = 0; k < 4; ++k)
                        {
                            result[tap][n + k] = local_code[code_indices[k]];
                        }
                    sample_indices = _mm_add_ps(sample_indices, fours);
                }

            volk_gnsssdr_32f_xn_high_dynamics_resampler_resample_tap(result[tap],
                local_code,
                rem_code_phase_chips,
                code_phase_step_chips,
                code_phase_rate_step_chips,
                shifts_chips[tap],
                code_length_chips,
                vector_points,
                num_points);
        }
}

#endif /* LV_HAVE_SSE4_1 */

#ifdef LV_HAVE_SSE4_1
static inline void volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn_u_sse4_1(float** result, const float* local_code, float rem_code_phase_chips, float code_phase_step_chips, float code_phase_rate_step_chips, float* shifts_chips, unsigned int code_length_chips, int num_out_vectors, unsigned int num_points)
{
    volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn_a_sse4_1(result, local_code, rem_code_phase_chips, code_phase_step_chips, code_phase_rate_step_chips, shifts_chips, code_length_chips, num_out_vectors, num_points);
}
#endif /* LV_HAVE_SSE4_1 */


#ifdef LV_HAVE_AVX
#include <immintrin.h>
static inline void volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn_a_avx(float** result, const float* local_code, float rem_code_phase_chips, float code_phase_step_chips, float code_phase_rate_step_chips, float* shifts_chips, unsigned int code_length_chips, int num_out_vectors, unsigned int num_points)
{
    const unsigned int vector_points = num_points / 8 * 8;
    const __m256 eights = _mm256_set1_ps(8.0f);
    const __m256 rem = _mm256_set1_ps(rem_code_phase_chips);
    const __m256 step = _mm256_set1_ps(code_phase_step_chips);
    const __m256 rate = _mm256_set1_ps(code_phase_rate_step_chips);
    const __m256 code_length = _mm256_set1_ps((float)code_length_chips);
    const __m256 zeros = _mm256_setzero_ps();
    const __m256 first_indices = _mm256_set_ps(7.0f, 6.0f, 5.0f, 4.0f, 3.0f, 2.0f, 1.0f, 0.0f);
    __VOLK_ATTR_ALIGNED(32) int code_indices[8];

    for (int tap = 0; tap < num_out_vectors; ++tap)
        {
            const __m256 shift = _mm256_set1_ps(shifts_chips[tap]);
            __m256 sample_indices = first_indices;
            for (unsigned int n = 0; n < vector_points; n += 8)
                {
                    __m256 phase = _mm256_mul_ps(step, sample_indices);
                    phase = _mm256_add_ps(phase, _mm256_mul_ps(rate, _mm256_mul_ps(sample_indices, sample_indices)));
                    phase = _mm256_add_ps(phase, shift);
                    phase = _mm256_sub_ps(phase, rem);
                    phase = _mm256_floor_ps(phase);
                    const __m256 quotient = _mm256_floor_ps(_mm256_div_ps(phase, code_length));
                    phase = _mm256_sub_ps(phase, _mm256_mul_ps(quotient, code_length));
                    const __m256 remainder_too_large = _mm256_cmp_ps(phase, code_length, _CMP_GE_OQ);
                    const __m256 remainder_negative = _mm256_cmp_ps(phase, zeros, _CMP_LT_OQ);
                    phase = _mm256_sub_ps(phase, _mm256_and_ps(remainder_too_large, code_length));
                    phase = _mm256_add_ps(phase, _mm256_and_ps(remainder_negative, code_length));
                    _mm256_store_si256((__m256i*)code_indices, _mm256_cvttps_epi32(phase));

                    for (unsigned int k = 0; k < 8; ++k)
                        {
                            result[tap][n + k] = local_code[code_indices[k]];
                        }
                    sample_indices = _mm256_add_ps(sample_indices, eights);
                }

            volk_gnsssdr_32f_xn_high_dynamics_resampler_resample_tap(result[tap],
                local_code,
                rem_code_phase_chips,
                code_phase_step_chips,
                code_phase_rate_step_chips,
                shifts_chips[tap],
                code_length_chips,
                vector_points,
                num_points);
        }
}

#endif /* LV_HAVE_AVX */

#ifdef LV_HAVE_AVX
static inline void volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn_u_avx(float** result, const float* local_code, float rem_code_phase_chips, float code_phase_step_chips, float code_phase_rate_step_chips, float* shifts_chips, unsigned int code_length_chips, int num_out_vectors, unsigned int num_points)
{
    volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn_a_avx(result, local_code, rem_code_phase_chips, code_phase_step_chips, code_phase_rate_step_chips, shifts_chips, code_length_chips, num_out_vectors, num_points);
}
#endif /* LV_HAVE_AVX */
//
//
// #ifdef LV_HAVE_NEON
// #include <arm_neon.h>
//
// static inline void volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn_neon(float** result, const float* local_code, float rem_code_phase_chips, float code_phase_step_chips, float* shifts_chips, unsigned int code_length_chips, int num_out_vectors, unsigned int num_points)
// {
//    float** _result = result;
//    const unsigned int neon_iters = num_points / 4;
//    int current_correlator_tap;
//    unsigned int n;
//    unsigned int k;
//    const int32x4_t ones = vdupq_n_s32(1);
//    const float32x4_t fours = vdupq_n_f32(4.0f);
//    const float32x4_t rem_code_phase_chips_reg = vdupq_n_f32(rem_code_phase_chips);
//    const float32x4_t code_phase_step_chips_reg = vdupq_n_f32(code_phase_step_chips);
//
//    __VOLK_ATTR_ALIGNED(16)
//    int32_t local_code_chip_index[4];
//    int32_t local_code_chip_index_;
//
//    const int32x4_t zeros = vdupq_n_s32(0);
//    const float32x4_t code_length_chips_reg_f = vdupq_n_f32((float)code_length_chips);
//    const int32x4_t code_length_chips_reg_i = vdupq_n_s32((int32_t)code_length_chips);
//    int32x4_t local_code_chip_index_reg, aux_i, negatives, i;
//    float32x4_t aux, aux2, shifts_chips_reg, fi, c, j, cTrunc, base, indexn, reciprocal;
//    __VOLK_ATTR_ALIGNED(16)
//    const float vec[4] = {0.0f, 1.0f, 2.0f, 3.0f};
//    uint32x4_t igx;
//    reciprocal = vrecpeq_f32(code_length_chips_reg_f);
//    reciprocal = vmulq_f32(vrecpsq_f32(code_length_chips_reg_f, reciprocal), reciprocal);
//    reciprocal = vmulq_f32(vrecpsq_f32(code_length_chips_reg_f, reciprocal), reciprocal);  // this refinement is required!
//    float32x4_t n0 = vld1q_f32((float*)vec);
//
//    for (current_correlator_tap = 0; current_correlator_tap < num_out_vectors; current_correlator_tap++)
//        {
//            shifts_chips_reg = vdupq_n_f32((float)shifts_chips[current_correlator_tap]);
//            aux2 = vsubq_f32(shifts_chips_reg, rem_code_phase_chips_reg);
//            indexn = n0;
//            for (n = 0; n < neon_iters; n++)
//                {
//                    __VOLK_GNSSSDR_PREFETCH_LOCALITY(&_result[current_correlator_tap][4 * n + 3], 1, 0);
//                    __VOLK_GNSSSDR_PREFETCH(&local_code_chip_index[4]);
//                    aux = vmulq_f32(code_phase_step_chips_reg, indexn);
//                    aux = vaddq_f32(aux, aux2);
//
//                    // floor
//                    i = vcvtq_s32_f32(aux);
//                    fi = vcvtq_f32_s32(i);
//                    igx = vcgtq_f32(fi, aux);
//                    j = vcvtq_f32_s32(vandq_s32(vreinterpretq_s32_u32(igx), ones));
//                    aux = vsubq_f32(fi, j);
//
//                    // fmod
//                    c = vmulq_f32(aux, reciprocal);
//                    i = vcvtq_s32_f32(c);
//                    cTrunc = vcvtq_f32_s32(i);
//                    base = vmulq_f32(cTrunc, code_length_chips_reg_f);
//                    aux = vsubq_f32(aux, base);
//                    local_code_chip_index_reg = vcvtq_s32_f32(aux);
//
//                    negatives = vreinterpretq_s32_u32(vcltq_s32(local_code_chip_index_reg, zeros));
//                    aux_i = vandq_s32(code_length_chips_reg_i, negatives);
//                    local_code_chip_index_reg = vaddq_s32(local_code_chip_index_reg, aux_i);
//
//                    vst1q_s32((int32_t*)local_code_chip_index, local_code_chip_index_reg);
//
//                    for (k = 0; k < 4; ++k)
//                        {
//                            _result[current_correlator_tap][n * 4 + k] = local_code[local_code_chip_index[k]];
//                        }
//                    indexn = vaddq_f32(indexn, fours);
//                }
//            for (n = neon_iters * 4; n < num_points; n++)
//                {
//                    __VOLK_GNSSSDR_PREFETCH_LOCALITY(&_result[current_correlator_tap][n], 1, 0);
//                    // resample code for current tap
//                    local_code_chip_index_ = (int)floor(code_phase_step_chips * (float)n + shifts_chips[current_correlator_tap] - rem_code_phase_chips);
//                    //Take into account that in multitap correlators, the shifts can be negative!
//                    if (local_code_chip_index_ < 0) local_code_chip_index_ += (int)code_length_chips * (abs(local_code_chip_index_) / code_length_chips + 1);
//                    local_code_chip_index_ = local_code_chip_index_ % code_length_chips;
//                    _result[current_correlator_tap][n] = local_code[local_code_chip_index_];
//                }
//        }
// }
//
// #endif

#endif /* INCLUDED_volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn_H */
