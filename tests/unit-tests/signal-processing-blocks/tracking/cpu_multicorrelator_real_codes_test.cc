/*!
 * \file cpu_multicorrelator_real_codes_test.cc
 * \brief  This file implements timing tests for the FFT.
 * \author Carles Fernandez-Prades, 2016. cfernandez(at)cttc.es
 *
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

#include "GPS_L1_CA.h"
#include "cpu_multicorrelator_real_codes.h"
#include "gps_sdr_signal_replica.h"
#include <gnuradio/gr_complex.h>
#include <gtest/gtest.h>
#include <volk_gnsssdr/volk_gnsssdr_alloc.h>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <random>
#include <thread>
#include <vector>
#include <volk_gnsssdr/volk_gnsssdr.h>

#if USE_GLOG_AND_GFLAGS
#include <gflags/gflags.h>
DEFINE_int32(cpu_multicorrelator_real_codes_iterations_test, 100, "Number of averaged iterations in CPU multicorrelator test timing test");
DEFINE_int32(cpu_multicorrelator_real_codes_max_threads_test, 12, "Number of maximum concurrent correlators in CPU multicorrelator test timing test");
#else
#include <absl/flags/flag.h>
ABSL_FLAG(int32_t, cpu_multicorrelator_real_codes_iterations_test, 100, "Number of averaged iterations in CPU multicorrelator test timing test");
ABSL_FLAG(int32_t, cpu_multicorrelator_real_codes_max_threads_test, 12, "Number of maximum concurrent correlators in CPU multicorrelator test timing test");
#endif


namespace
{
void expect_high_dynamics_resampler_matches_phase_oracle(float rem_code_phase_chips,
    float code_phase_step_chips,
    float code_phase_rate_step_chips,
    std::vector<float>& shifts_chips,
    unsigned int num_points)
{
    constexpr unsigned int code_length_chips = GPS_L1_CA_CODE_LENGTH_CHIPS;
    std::vector<float> local_code(code_length_chips);
    for (unsigned int chip = 0; chip < code_length_chips; ++chip)
        {
            local_code[chip] = static_cast<float>(chip);
        }

    std::vector<std::vector<float>> outputs(shifts_chips.size(), std::vector<float>(num_points));
    std::vector<float*> output_pointers(shifts_chips.size());
    for (std::size_t tap = 0; tap < outputs.size(); ++tap)
        {
            output_pointers[tap] = outputs[tap].data();
        }

    volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn(output_pointers.data(),
        local_code.data(),
        rem_code_phase_chips,
        code_phase_step_chips,
        code_phase_rate_step_chips,
        shifts_chips.data(),
        code_length_chips,
        static_cast<int>(shifts_chips.size()),
        num_points);

    for (std::size_t tap = 0; tap < shifts_chips.size(); ++tap)
        {
            for (unsigned int n = 0; n < num_points; ++n)
                {
                    // This independent scalar oracle evaluates each requested tap
                    // directly on the same per-sample phase trajectory.
                    const float sample_index = static_cast<float>(n);
                    const float squared_sample_index = sample_index * sample_index;
                    const float phase_chips = code_phase_step_chips * sample_index +
                                              code_phase_rate_step_chips * squared_sample_index +
                                              shifts_chips[tap] - rem_code_phase_chips;
                    const std::int64_t chip_index = static_cast<std::int64_t>(std::floor(phase_chips));
                    const std::int64_t code_length = static_cast<std::int64_t>(code_length_chips);
                    std::int64_t expected_index = chip_index % code_length;
                    if (expected_index < 0)
                        {
                            expected_index += code_length;
                        }
                    EXPECT_EQ(local_code[static_cast<std::size_t>(expected_index)], outputs[tap][n])
                        << "tap=" << tap << " sample=" << n << " rem=" << rem_code_phase_chips;
                }
        }
}
}  // namespace


void run_correlator_cpu_real_codes(Cpu_Multicorrelator_Real_Codes* correlator,
    float d_rem_carrier_phase_rad,
    float d_carrier_phase_step_rad,
    float d_code_phase_step_chips,
    float d_code_phase_rate_step_chips,
    float d_rem_code_phase_chips,
    int correlation_size)
{
#if USE_GLOG_AND_GFLAGS
    for (int k = 0; k < FLAGS_cpu_multicorrelator_real_codes_iterations_test; k++)
#else
    for (int k = 0; k < absl::GetFlag(FLAGS_cpu_multicorrelator_real_codes_iterations_test); k++)
#endif
        {
            correlator->Carrier_wipeoff_multicorrelator_resampler(d_rem_carrier_phase_rad,
                d_carrier_phase_step_rad,
                d_code_phase_step_chips,
                d_rem_code_phase_chips,
                d_code_phase_rate_step_chips,
                correlation_size);
        }
}


TEST(CpuMulticorrelatorRealCodesTest, HighDynamicsResamplerUsesFractionalTapOffsets)
{
    const float code_phase_step_chips = 1.023e6F / 4.0e6F;
    std::vector<float> shifts_chips{-0.15F, 0.0F, 0.15F};

    // Sweep the starting phase across one chip. The 259-sample length also
    // exercises the SIMD scalar tail on this kernel's vector implementations.
    for (int phase_step = 0; phase_step <= 64; ++phase_step)
        {
            const float rem_code_phase_chips = static_cast<float>(phase_step) / 64.0F;
            expect_high_dynamics_resampler_matches_phase_oracle(rem_code_phase_chips,
                code_phase_step_chips,
                0.0F,
                shifts_chips,
                259);
        }
}


TEST(CpuMulticorrelatorRealCodesTest, HighDynamicsResamplerPreservesTapOrderAndRate)
{
    const float code_phase_step_chips = 1.023e6F / 4.0e6F;
    const float code_phase_rate_step_chips = 4.0e-6F;
    std::vector<float> shifts_chips{2046.15F, -2046.15F, -2046.15F, 0.0F, 2046.15F};

    // Repeated and descending offsets cover tap-order independence, equal-tap
    // reproducibility, nonzero code acceleration, and multi-period wrapping.
    expect_high_dynamics_resampler_matches_phase_oracle(0.37F,
        code_phase_step_chips,
        code_phase_rate_step_chips,
        shifts_chips,
        267);
}


TEST(CpuMulticorrelatorRealCodesTest, HighDynamicsResamplerLongTailDoesNotOverflowSampleSquare)
{
    constexpr unsigned int code_length_chips = GPS_L1_CA_CODE_LENGTH_CHIPS;
    constexpr unsigned int num_points = 65539;
    constexpr unsigned int first_tail_sample = 65536;
    const float rem_code_phase_chips = 0.34375F;  // 11 / 32
    const float code_phase_step_chips = 0.25F;
    const float code_phase_rate_step_chips = 1.0F / 1073741824.0F;  // 2^-30
    std::vector<float> shifts_chips{-0.125F, 0.0F, 0.125F};

    std::vector<float> local_code(code_length_chips);
    for (unsigned int chip = 0; chip < code_length_chips; ++chip)
        {
            local_code[chip] = static_cast<float>(chip);
        }
    std::vector<std::vector<float>> outputs(shifts_chips.size(), std::vector<float>(num_points));
    std::vector<float*> output_pointers(shifts_chips.size());
    for (std::size_t tap = 0; tap < outputs.size(); ++tap)
        {
            output_pointers[tap] = outputs[tap].data();
        }

    volk_gnsssdr_32f_xn_high_dynamics_resampler_32f_xn(output_pointers.data(),
        local_code.data(),
        rem_code_phase_chips,
        code_phase_step_chips,
        code_phase_rate_step_chips,
        shifts_chips.data(),
        code_length_chips,
        static_cast<int>(shifts_chips.size()),
        num_points);

    // All supported SIMD widths consume 65,536 samples in full vectors here.
    // At n=65,536, uint32_t n*n wraps to zero instead of preserving the 4-chip
    // acceleration term. These binary-exact parameters keep the tail checks
    // away from chip boundaries despite compiler contraction differences.
    for (std::size_t tap = 0; tap < shifts_chips.size(); ++tap)
        {
            for (unsigned int n = first_tail_sample; n < num_points; ++n)
                {
                    const double sample_index = static_cast<double>(n);
                    const double phase_chips = static_cast<double>(code_phase_step_chips) * sample_index +
                                               static_cast<double>(code_phase_rate_step_chips) * sample_index * sample_index +
                                               static_cast<double>(shifts_chips[tap]) -
                                               static_cast<double>(rem_code_phase_chips);
                    const std::int64_t chip_index = static_cast<std::int64_t>(std::floor(phase_chips));
                    const std::int64_t code_length = static_cast<std::int64_t>(code_length_chips);
                    std::int64_t expected_index = chip_index % code_length;
                    if (expected_index < 0)
                        {
                            expected_index += code_length;
                        }
                    EXPECT_EQ(local_code[static_cast<std::size_t>(expected_index)], outputs[tap][n])
                        << "tap=" << tap << " sample=" << n;
                }
        }
}


TEST(CpuMulticorrelatorRealCodesTest, MeasureExecutionTime)
{
    std::chrono::time_point<std::chrono::system_clock> start;
    std::chrono::time_point<std::chrono::system_clock> end;
    std::chrono::duration<double> elapsed_seconds(0);
#if USE_GLOG_AND_GFLAGS
    int max_threads = FLAGS_cpu_multicorrelator_real_codes_max_threads_test;
#else
    int max_threads = absl::GetFlag(FLAGS_cpu_multicorrelator_real_codes_max_threads_test);
#endif
    std::vector<std::thread> thread_pool;
    std::vector<Cpu_Multicorrelator_Real_Codes*> correlator_pool(max_threads);
    unsigned int correlation_sizes[3] = {2048, 4096, 8192};
    double execution_times[3];

    float* d_ca_code;
    gr_complex* in_cpu;
    gr_complex* d_correlator_outs;

    int d_n_correlator_taps = 3;
    int d_vector_length = correlation_sizes[2];  // max correlation size to allocate all the necessary memory
    float* d_local_code_shift_chips;

    // allocate host memory
    // Get space for a vector with the C/A code replica sampled 1x/chip
    d_ca_code = static_cast<float*>(volk_gnsssdr_malloc(static_cast<int>(GPS_L1_CA_CODE_LENGTH_CHIPS) * sizeof(float), volk_gnsssdr_get_alignment()));
    in_cpu = static_cast<gr_complex*>(volk_gnsssdr_malloc(2 * d_vector_length * sizeof(gr_complex), volk_gnsssdr_get_alignment()));

    // correlator outputs (scalar)
    d_n_correlator_taps = 3;  // Early, Prompt, and Late
    d_correlator_outs = static_cast<gr_complex*>(volk_gnsssdr_malloc(d_n_correlator_taps * sizeof(gr_complex), volk_gnsssdr_get_alignment()));
    for (int n = 0; n < d_n_correlator_taps; n++)
        {
            d_correlator_outs[n] = gr_complex(0, 0);
        }
    d_local_code_shift_chips = static_cast<float*>(volk_gnsssdr_malloc(d_n_correlator_taps * sizeof(float), volk_gnsssdr_get_alignment()));
    // Set TAPs delay values [chips]
    float d_early_late_spc_chips = 0.5;
    d_local_code_shift_chips[0] = -d_early_late_spc_chips;
    d_local_code_shift_chips[1] = 0.0;
    d_local_code_shift_chips[2] = d_early_late_spc_chips;

    // --- Perform initializations ------------------------------

    // local code resampler on GPU
    // generate local reference (1 sample per chip)
    gps_l1_ca_code_gen_float(own::span<float>(d_ca_code, static_cast<int>(GPS_L1_CA_CODE_LENGTH_CHIPS) * sizeof(float)), 1, 0);
    // generate input signal
    std::random_device r;
    std::default_random_engine e1(r());
    std::uniform_real_distribution<float> uniform_dist(0, 1);
    for (int n = 0; n < 2 * d_vector_length; n++)
        {
            in_cpu[n] = std::complex<float>(uniform_dist(e1), uniform_dist(e1));
        }

    for (int n = 0; n < max_threads; n++)
        {
            correlator_pool[n] = new Cpu_Multicorrelator_Real_Codes();
            correlator_pool[n]->init(d_vector_length, d_n_correlator_taps);
            correlator_pool[n]->set_input_output_vectors(d_correlator_outs, in_cpu);
            correlator_pool[n]->set_local_code_and_taps(static_cast<int>(GPS_L1_CA_CODE_LENGTH_CHIPS), d_ca_code, d_local_code_shift_chips);
        }

    float d_rem_carrier_phase_rad = 0.0;
    float d_carrier_phase_step_rad = 0.1;
    float d_code_phase_step_chips = 0.3;
    float d_code_phase_rate_step_chips = 0.00001;
    float d_rem_code_phase_chips = 0.4;

    EXPECT_NO_THROW(
        for (int correlation_sizes_idx = 0; correlation_sizes_idx < 3; correlation_sizes_idx++) {
            for (int current_max_threads = 1; current_max_threads < (max_threads + 1); current_max_threads++)
                {
                    std::cout << "Running " << current_max_threads << " concurrent correlators\n";
                    start = std::chrono::system_clock::now();
                    // create the concurrent correlator threads
                    for (int current_thread = 0; current_thread < current_max_threads; current_thread++)
                        {
                            thread_pool.emplace_back(run_correlator_cpu_real_codes,
                                correlator_pool[current_thread],
                                d_rem_carrier_phase_rad,
                                d_carrier_phase_step_rad,
                                d_code_phase_step_chips,
                                d_code_phase_rate_step_chips,
                                d_rem_code_phase_chips,
                                correlation_sizes[correlation_sizes_idx]);
                        }
                    // wait the threads to finish they work and destroy the thread objects
                    for (auto& t : thread_pool)
                        {
                            t.join();
                        }
                    thread_pool.clear();
                    end = std::chrono::system_clock::now();
                    elapsed_seconds = end - start;
#if USE_GLOG_AND_GFLAGS
                    execution_times[correlation_sizes_idx] = elapsed_seconds.count() / static_cast<double>(FLAGS_cpu_multicorrelator_real_codes_iterations_test);
#else
                    execution_times[correlation_sizes_idx] = elapsed_seconds.count() / static_cast<double>(absl::GetFlag(FLAGS_cpu_multicorrelator_real_codes_iterations_test));
#endif
                    std::cout << "CPU Multicorrelator (real codes) execution time for length=" << correlation_sizes[correlation_sizes_idx]
                              << " : " << execution_times[correlation_sizes_idx] << " [s]\n";
                }
        });

    volk_gnsssdr_free(d_local_code_shift_chips);
    volk_gnsssdr_free(d_correlator_outs);
    volk_gnsssdr_free(d_ca_code);
    volk_gnsssdr_free(in_cpu);

    for (int n = 0; n < max_threads; n++)
        {
            correlator_pool[n]->free();
        }
}


TEST(CpuMulticorrelatorRealCodesTest, MeasureExecutionTimeAlloc)
{
    std::chrono::time_point<std::chrono::system_clock> start;
    std::chrono::time_point<std::chrono::system_clock> end;
    std::chrono::duration<double> elapsed_seconds(0);
#if USE_GLOG_AND_GFLAGS
    int max_threads = FLAGS_cpu_multicorrelator_real_codes_max_threads_test;
#else
    int max_threads = absl::GetFlag(FLAGS_cpu_multicorrelator_real_codes_max_threads_test);
#endif
    std::vector<std::thread> thread_pool;
    std::vector<Cpu_Multicorrelator_Real_Codes*> correlator_pool(max_threads);
    unsigned int correlation_sizes[3] = {2048, 4096, 8192};
    double execution_times[3];
    volk_gnsssdr::vector<float> d_ca_code(static_cast<int>(GPS_L1_CA_CODE_LENGTH_CHIPS));
    int d_n_correlator_taps = 3;
    int d_vector_length = correlation_sizes[2];  // max correlation size to allocate all the necessary memory
    volk_gnsssdr::vector<gr_complex> in_cpu(2 * d_vector_length);

    // correlator outputs (scalar)
    d_n_correlator_taps = 3;  // Early, Prompt, and Late
    volk_gnsssdr::vector<gr_complex> d_correlator_outs(d_n_correlator_taps, gr_complex(0.0, 0.0));
    volk_gnsssdr::vector<float> d_local_code_shift_chips(d_n_correlator_taps);

    // Set TAPs delay values [chips]
    float d_early_late_spc_chips = 0.5;
    d_local_code_shift_chips[0] = -d_early_late_spc_chips;
    d_local_code_shift_chips[1] = 0.0;
    d_local_code_shift_chips[2] = d_early_late_spc_chips;

    // --- Perform initializations ------------------------------

    // local code resampler on GPU
    // generate local reference (1 sample per chip)
    gps_l1_ca_code_gen_float(d_ca_code, 1, 0);
    // generate input signal
    std::random_device r;
    std::default_random_engine e1(r());
    std::uniform_real_distribution<float> uniform_dist(0, 1);
    for (int n = 0; n < 2 * d_vector_length; n++)
        {
            in_cpu[n] = std::complex<float>(uniform_dist(e1), uniform_dist(e1));
        }

    for (int n = 0; n < max_threads; n++)
        {
            correlator_pool[n] = new Cpu_Multicorrelator_Real_Codes();
            correlator_pool[n]->init(d_vector_length, d_n_correlator_taps);
            correlator_pool[n]->set_input_output_vectors(d_correlator_outs.data(), in_cpu.data());
            correlator_pool[n]->set_local_code_and_taps(static_cast<int>(GPS_L1_CA_CODE_LENGTH_CHIPS), d_ca_code.data(), d_local_code_shift_chips.data());
        }

    float d_rem_carrier_phase_rad = 0.0;
    float d_carrier_phase_step_rad = 0.1;
    float d_code_phase_step_chips = 0.3;
    float d_code_phase_rate_step_chips = 0.00001;
    float d_rem_code_phase_chips = 0.4;

    EXPECT_NO_THROW(
        for (int correlation_sizes_idx = 0; correlation_sizes_idx < 3; correlation_sizes_idx++) {
            for (int current_max_threads = 1; current_max_threads < (max_threads + 1); current_max_threads++)
                {
                    std::cout << "Running " << current_max_threads << " concurrent correlators\n";
                    start = std::chrono::system_clock::now();
                    // create the concurrent correlator threads
                    for (int current_thread = 0; current_thread < current_max_threads; current_thread++)
                        {
                            thread_pool.emplace_back(run_correlator_cpu_real_codes,
                                correlator_pool[current_thread],
                                d_rem_carrier_phase_rad,
                                d_carrier_phase_step_rad,
                                d_code_phase_step_chips,
                                d_code_phase_rate_step_chips,
                                d_rem_code_phase_chips,
                                correlation_sizes[correlation_sizes_idx]);
                        }
                    // wait the threads to finish they work and destroy the thread objects
                    for (auto& t : thread_pool)
                        {
                            t.join();
                        }
                    thread_pool.clear();
                    end = std::chrono::system_clock::now();
                    elapsed_seconds = end - start;
#if USE_GLOG_AND_GFLAGS
                    execution_times[correlation_sizes_idx] = elapsed_seconds.count() / static_cast<double>(FLAGS_cpu_multicorrelator_real_codes_iterations_test);
#else
                    execution_times[correlation_sizes_idx] = elapsed_seconds.count() / static_cast<double>(absl::GetFlag(FLAGS_cpu_multicorrelator_real_codes_iterations_test));
#endif
                    std::cout << "CPU Multicorrelator (real codes) execution time for length=" << correlation_sizes[correlation_sizes_idx]
                              << " : " << execution_times[correlation_sizes_idx] << " [s]\n";
                }
        });

    for (int n = 0; n < max_threads; n++)
        {
            correlator_pool[n]->free();
        }
}
