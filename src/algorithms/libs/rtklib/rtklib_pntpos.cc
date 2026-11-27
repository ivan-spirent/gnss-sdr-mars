/*!
 * \file rtklib_pntpos.cc
 * \brief standard code-based positioning
 * \authors <ul>
 *          <li> 2007-2013, T. Takasu
 *          <li> 2017, Javier Arribas
 *          <li> 2017, Carles Fernandez
 *          </ul>
 *
 * This is a derived work from RTKLIB http://www.rtklib.com/
 * The original source code at https://github.com/tomojitakasu/RTKLIB is
 * released under the BSD 2-clause license with an additional exclusive clause
 * that does not apply here. This additional clause is reproduced below:
 *
 * " The software package includes some companion executive binaries or shared
 * libraries necessary to execute APs on Windows. These licenses succeed to the
 * original ones of these software. "
 *
 * Neither the executive binaries nor the shared libraries are required by, used
 * or included in GNSS-SDR.
 *
 * -----------------------------------------------------------------------------
 * Copyright (C) 2007-2013, T. Takasu
 * Copyright (C) 2017, Javier Arribas
 * Copyright (C) 2017-2023, Carles Fernandez
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-2-Clause
 * -----------------------------------------------------------------------------
 */

#if ARMA_NO_BOUND_CHECKING
#define ARMA_NO_DEBUG 1
#endif

#include "rtklib_pntpos.h"
#include "rtklib_ephemeris.h"
#include "rtklib_ionex.h"
#include "rtklib_sbas.h"
#include <armadillo>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace
{
struct ExternalSatTruthSample
{
    double tow_s = 0.0;
    std::array<double, 3> pos{};
    std::array<double, 3> vel{};
};

struct ExternalSatTruthCache
{
    std::string sat_file;
    std::string motion_file;
    bool attempted = false;
    bool valid = false;
    bool frame_warning_emitted = false;
    bool receiver_sample_warning_emitted = false;
    std::set<int> missing_prn_diagnostics;
    std::map<int, std::vector<ExternalSatTruthSample>> sat_samples;
    std::vector<ExternalSatTruthSample> receiver_samples;
};

std::vector<std::string> split_csv_fields(const std::string& line)
{
    std::vector<std::string> fields;
    std::string field;
    std::istringstream stream(line);
    while (std::getline(stream, field, ','))
        {
            if (!field.empty() && field.back() == '\r')
                {
                    field.pop_back();
                }
            fields.push_back(field);
        }
    return fields;
}


int column_index(const std::vector<std::string>& header, const std::string& name)
{
    for (size_t i = 0; i < header.size(); ++i)
        {
            if (header[i] == name)
                {
                    return static_cast<int>(i);
                }
        }
    return -1;
}


bool read_csv_header(std::ifstream& input, std::vector<std::string>& header)
{
    std::string line;
    while (std::getline(input, line))
        {
            if (line.rfind("TOW_ms,", 0) == 0)
                {
                    header = split_csv_fields(line);
                    return true;
                }
        }
    return false;
}


bool parse_double_field(const std::vector<std::string>& fields, int index, double& value)
{
    if (index < 0 || static_cast<size_t>(index) >= fields.size())
        {
            return false;
        }
    try
        {
            value = std::stod(fields[static_cast<size_t>(index)]);
        }
    catch (const std::exception&)
        {
            return false;
        }
    return true;
}


bool load_receiver_motion(const std::string& file_path, std::vector<ExternalSatTruthSample>& samples)
{
    std::ifstream input(file_path);
    if (!input.is_open())
        {
            std::cerr << "Unable to open external receiver motion file " << file_path << '\n';
            return false;
        }

    std::vector<std::string> header;
    if (!read_csv_header(input, header))
        {
            std::cerr << "Unable to find TOW_ms header in external receiver motion file " << file_path << '\n';
            return false;
        }

    const int tow_idx = column_index(header, "TOW_ms");
    const int pos_x_idx = column_index(header, "Pos_X");
    const int pos_y_idx = column_index(header, "Pos_Y");
    const int pos_z_idx = column_index(header, "Pos_Z");
    const int vel_x_idx = column_index(header, "Vel_X");
    const int vel_y_idx = column_index(header, "Vel_Y");
    const int vel_z_idx = column_index(header, "Vel_Z");
    if (tow_idx < 0 || pos_x_idx < 0 || pos_y_idx < 0 || pos_z_idx < 0 ||
        vel_x_idx < 0 || vel_y_idx < 0 || vel_z_idx < 0)
        {
            std::cerr << "External receiver motion file is missing required columns: " << file_path << '\n';
            return false;
        }

    std::string line;
    while (std::getline(input, line))
        {
            const auto fields = split_csv_fields(line);
            double tow_ms = 0.0;
            ExternalSatTruthSample sample;
            if (!parse_double_field(fields, tow_idx, tow_ms) ||
                !parse_double_field(fields, pos_x_idx, sample.pos[0]) ||
                !parse_double_field(fields, pos_y_idx, sample.pos[1]) ||
                !parse_double_field(fields, pos_z_idx, sample.pos[2]) ||
                !parse_double_field(fields, vel_x_idx, sample.vel[0]) ||
                !parse_double_field(fields, vel_y_idx, sample.vel[1]) ||
                !parse_double_field(fields, vel_z_idx, sample.vel[2]))
                {
                    continue;
                }
            sample.tow_s = tow_ms * 0.001;
            samples.push_back(sample);
        }

    std::sort(samples.begin(), samples.end(),
        [](const auto& left, const auto& right) {
            return left.tow_s < right.tow_s;
        });
    return !samples.empty();
}


bool load_satellite_truth(const std::string& file_path, std::map<int, std::vector<ExternalSatTruthSample>>& samples_by_prn)
{
    std::ifstream input(file_path);
    if (!input.is_open())
        {
            std::cerr << "Unable to open external satellite position file " << file_path << '\n';
            return false;
        }

    std::vector<std::string> header;
    if (!read_csv_header(input, header))
        {
            std::cerr << "Unable to find TOW_ms header in external satellite position file " << file_path << '\n';
            return false;
        }

    const int tow_idx = column_index(header, "TOW_ms");
    const int prn_idx = column_index(header, "Sat_PRN");
    const int pos_x_idx = column_index(header, "Sat_Pos_X");
    const int pos_y_idx = column_index(header, "Sat_Pos_Y");
    const int pos_z_idx = column_index(header, "Sat_Pos_Z");
    const int vel_x_idx = column_index(header, "Sat_Vel_X");
    const int vel_y_idx = column_index(header, "Sat_Vel_Y");
    const int vel_z_idx = column_index(header, "Sat_Vel_Z");
    if (tow_idx < 0 || prn_idx < 0 || pos_x_idx < 0 || pos_y_idx < 0 || pos_z_idx < 0 ||
        vel_x_idx < 0 || vel_y_idx < 0 || vel_z_idx < 0)
        {
            std::cerr << "External satellite position file is missing required columns: " << file_path << '\n';
            return false;
        }

    std::string line;
    while (std::getline(input, line))
        {
            const auto fields = split_csv_fields(line);
            double tow_ms = 0.0;
            double prn_value = 0.0;
            ExternalSatTruthSample sample;
            if (!parse_double_field(fields, tow_idx, tow_ms) ||
                !parse_double_field(fields, prn_idx, prn_value) ||
                !parse_double_field(fields, pos_x_idx, sample.pos[0]) ||
                !parse_double_field(fields, pos_y_idx, sample.pos[1]) ||
                !parse_double_field(fields, pos_z_idx, sample.pos[2]) ||
                !parse_double_field(fields, vel_x_idx, sample.vel[0]) ||
                !parse_double_field(fields, vel_y_idx, sample.vel[1]) ||
                !parse_double_field(fields, vel_z_idx, sample.vel[2]))
                {
                    continue;
                }
            sample.tow_s = tow_ms * 0.001;
            samples_by_prn[static_cast<int>(std::lround(prn_value))].push_back(sample);
        }

    for (auto& [prn, samples] : samples_by_prn)
        {
            std::sort(samples.begin(), samples.end(),
                [](const auto& left, const auto& right) {
                    return left.tow_s < right.tow_s;
                });
        }
    return !samples_by_prn.empty();
}


ExternalSatTruthCache& external_sat_truth_cache(const prcopt_t* opt)
{
    static ExternalSatTruthCache cache;
    const std::string sat_file(opt->external_sat_positions_file);
    const std::string motion_file(opt->external_receiver_motion_file);
    if (cache.attempted && cache.sat_file == sat_file && cache.motion_file == motion_file)
        {
            return cache;
        }

    cache = {};
    cache.sat_file = sat_file;
    cache.motion_file = motion_file;
    cache.attempted = true;
    cache.valid = load_satellite_truth(sat_file, cache.sat_samples) &&
                  load_receiver_motion(motion_file, cache.receiver_samples);
    if (cache.valid)
        {
            size_t sat_rows = 0;
            for (const auto& item : cache.sat_samples)
                {
                    sat_rows += item.second.size();
                }
            std::cerr << "Loaded external satellite truth: " << sat_rows
                      << " satellite samples and " << cache.receiver_samples.size()
                      << " receiver samples\n";
        }
    return cache;
}


bool interpolate_external_sample(const std::vector<ExternalSatTruthSample>& samples,
    double tow_s,
    double tolerance_s,
    ExternalSatTruthSample& output)
{
    if (samples.empty())
        {
            return false;
        }

    if (tow_s <= samples.front().tow_s)
        {
            if (std::fabs(tow_s - samples.front().tow_s) > tolerance_s)
                {
                    return false;
                }
            output = samples.front();
            output.tow_s = tow_s;
            return true;
        }

    if (tow_s >= samples.back().tow_s)
        {
            if (std::fabs(tow_s - samples.back().tow_s) > tolerance_s)
                {
                    return false;
                }
            output = samples.back();
            output.tow_s = tow_s;
            return true;
        }

    const auto upper = std::lower_bound(samples.cbegin(), samples.cend(), tow_s,
        [](const auto& sample, double time_s) {
            return sample.tow_s < time_s;
        });
    const auto lower = upper - 1;
    const double span_s = upper->tow_s - lower->tow_s;
    if (span_s <= 0.0 || span_s > std::max(1.0, tolerance_s * 2.0))
        {
            return false;
        }

    const double weight = (tow_s - lower->tow_s) / span_s;
    output.tow_s = tow_s;
    for (int i = 0; i < 3; ++i)
        {
            output.pos[i] = lower->pos[i] + (upper->pos[i] - lower->pos[i]) * weight;
            output.vel[i] = lower->vel[i] + (upper->vel[i] - lower->vel[i]) * weight;
        }
    return true;
}


void apply_external_sat_truth(gtime_t time,
    const obsd_t* obs,
    int n,
    const prcopt_t* opt,
    double* rs,
    double* var,
    int* svh)
{
    if (!opt->external_sat_positions ||
        opt->external_sat_positions_file[0] == '\0' ||
        opt->external_receiver_motion_file[0] == '\0')
        {
            return;
        }

    auto& cache = external_sat_truth_cache(opt);
    if (!cache.valid)
        {
            return;
        }

    if (!cache.frame_warning_emitted)
        {
            std::cerr << "External simulator-state frame/origin mapping to Mars MCMF is not defined; "
                         "using legacy receiver-relative deltas tied to the configured initial position. "
                         "This is not an absolute Mars-centered transform.\n";
            cache.frame_warning_emitted = true;
        }

    const double tow_s = time2gpst(time, nullptr);
    const double tolerance_s = opt->external_sat_positions_time_tolerance_s;
    ExternalSatTruthSample receiver_sample;
    if (!interpolate_external_sample(cache.receiver_samples, tow_s, tolerance_s, receiver_sample))
        {
            if (!cache.receiver_sample_warning_emitted)
                {
                    std::cerr << "No external receiver-motion sample is available within " << tolerance_s
                              << " s of GPS TOW " << tow_s << " s; external satellite states are unavailable\n";
                    cache.receiver_sample_warning_emitted = true;
                }
            return;
        }

    for (int i = 0; i < n; ++i)
        {
            int prn = 0;
            if (satsys(obs[i].sat, &prn) != SYS_GPS)
                {
                    continue;
                }
            const auto sat_iter = cache.sat_samples.find(prn);
            if (sat_iter == cache.sat_samples.cend())
                {
                    if (cache.missing_prn_diagnostics.insert(prn).second)
                        {
                            std::cerr << "No external satellite orbit samples are available for GPS PRN "
                                      << prn << " at GPS TOW " << tow_s << " s\n";
                        }
                    continue;
                }

            ExternalSatTruthSample sat_sample;
            if (!interpolate_external_sample(sat_iter->second, tow_s, tolerance_s, sat_sample))
                {
                    if (cache.missing_prn_diagnostics.insert(prn).second)
                        {
                            std::cerr << "No external satellite orbit sample for GPS PRN " << prn
                                      << " within " << tolerance_s << " s of GPS TOW " << tow_s << " s\n";
                        }
                    continue;
                }

            for (int axis = 0; axis < 3; ++axis)
                {
                    rs[i * 6 + axis] = opt->external_sat_positions_receiver_ecef[axis] +
                                       (sat_sample.pos[axis] - receiver_sample.pos[axis]);
                    rs[i * 6 + axis + 3] = sat_sample.vel[axis] - receiver_sample.vel[axis];
                }
            var[i] = 1.0;
            svh[i] = 0;
        }
}
}  // namespace

/* pseudorange measurement error variance ------------------------------------*/
double varerr(const prcopt_t *opt, double el, int sys)
{
    double fact;
    double varr;
    fact = sys == SYS_GLO ? EFACT_GLO : (sys == SYS_SBS ? EFACT_SBS : EFACT_GPS);
    varr = std::pow(opt->err[0], 2.0) * (std::pow(opt->err[1], 2.0) + std::pow(opt->err[2], 2.0) / sin(el));
    if (opt->ionoopt == IONOOPT_IFLC)
        {
            varr *= std::pow(2, 3.0); /* iono-free */
        }
    return std::pow(fact, 2.0) * varr;
}


/* get tgd parameter (m) -----------------------------------------------------*/
double gettgd(int sat, const nav_t *nav)
{
    int i;
    for (i = 0; i < nav->n; i++)
        {
            if (nav->eph[i].sat != sat)
                {
                    continue;
                }
            return SPEED_OF_LIGHT_M_S * nav->eph[i].tgd[0];
        }
    return 0.0;
}

/* get isc parameter (m) -----------------------------------------------------*/
double getiscl1(int sat, const nav_t *nav)
{
    for (int i = 0; i < nav->n; i++)
        {
            if (nav->eph[i].sat != sat)
                {
                    continue;
                }
            return SPEED_OF_LIGHT_M_S * nav->eph[i].isc[0];
        }
    return 0.0;
}

double getiscl2(int sat, const nav_t *nav)
{
    for (int i = 0; i < nav->n; i++)
        {
            if (nav->eph[i].sat != sat)
                {
                    continue;
                }
            return SPEED_OF_LIGHT_M_S * nav->eph[i].isc[1];
        }
    return 0.0;
}

double getiscl5i(int sat, const nav_t *nav)
{
    for (int i = 0; i < nav->n; i++)
        {
            if (nav->eph[i].sat != sat)
                {
                    continue;
                }
            return SPEED_OF_LIGHT_M_S * nav->eph[i].isc[2];
        }
    return 0.0;
}

double getiscl5q(int sat, const nav_t *nav)
{
    for (int i = 0; i < nav->n; i++)
        {
            if (nav->eph[i].sat != sat)
                {
                    continue;
                }
            return SPEED_OF_LIGHT_M_S * nav->eph[i].isc[3];
        }
    return 0.0;
}

/* psendorange with code bias correction -------------------------------------*/
double prange(const obsd_t *obs, const nav_t *nav, const double *azel,
    int iter, const prcopt_t *opt, double *var)
{
    const double *lam = nav->lam[obs->sat - 1];
    double PC = 0.0;
    double P1 = 0.0;
    double P2 = 0.0;
    double P1_P2 = 0.0;
    double P1_C1 = 0.0;
    double P2_C2 = 0.0;
    // Intersignal corrections (m). See GPS IS-200 CNAV message
    // double ISCl1 = 0.0;
    double ISCl2 = 0.0;
    double ISCl5i = 0.0;
    // double ISCl5q = 0.0;
    double gamma_ = 0.0;
    int i = 0;
    int j = 1;
    int sys = satsys(obs->sat, nullptr);
    *var = 0.0;

    if (sys == SYS_NONE)
        {
            trace(4, "prange: satsys NULL\n");
            return 0.0;
        }

    /* L1-L2 for GPS/GLO/QZS, L1-L5 for GAL/SBS/BDS */
    if (sys == SYS_GAL or sys == SYS_SBS or sys == SYS_BDS)
        {
            j = 2;
        }
    else if (sys == SYS_GPS or sys == SYS_GLO)
        {
            if (obs->code[1] != CODE_NONE)
                {
                    j = 1;
                }
            else if (obs->code[2] != CODE_NONE)
                {
                    j = 2;
                }
        }

    if (lam[i] == 0.0 or lam[j] == 0.0)
        {
            trace(4, "prange: NFREQ<2||lam[i]==0.0||lam[j]==0.0\n");
            printf("i: %d j:%d, lam[i]: %f lam[j] %f\n", i, j, lam[i], lam[j]);
            return 0.0;
        }

    /* test snr mask */
    if (iter > 0)
        {
            if (testsnr(0, i, azel[1], obs->SNR[i] * 0.25, &opt->snrmask))
                {
                    trace(4, "snr mask: %s sat=%2d el=%.1f snr=%.1f\n",
                        time_str(obs->time, 0), obs->sat, azel[1] * R2D, obs->SNR[i] * 0.25);
                    return 0.0;
                }
            if (opt->ionoopt == IONOOPT_IFLC)
                {
                    if (testsnr(0, j, azel[1], obs->SNR[j] * 0.25, &opt->snrmask))
                        {
                            trace(4, "prange: testsnr error\n");
                            return 0.0;
                        }
                }
        }
    /* fL1^2 / fL2(orL5)^2 . See IS-GPS-200, p. 103 and Galileo ICD p. 48 */
    if (sys == SYS_GPS or sys == SYS_GAL or sys == SYS_GLO or sys == SYS_BDS)
        {
            gamma_ = std::pow(lam[j], 2.0) / std::pow(lam[i], 2.0);
        }
    P1 = obs->P[i];
    P2 = obs->P[j];
    P1_P2 = nav->cbias[obs->sat - 1][0];
    P1_C1 = nav->cbias[obs->sat - 1][1];
    P2_C2 = nav->cbias[obs->sat - 1][2];

    /* if no P1-P2 DCB, use TGD instead */
    if (P1_P2 == 0.0)
        {
            P1_P2 = gettgd(obs->sat, nav);
        }

    if (sys == SYS_GPS)
        {
            // ISCl1 = getiscl1(obs->sat, nav);
            ISCl2 = getiscl2(obs->sat, nav);
            ISCl5i = getiscl5i(obs->sat, nav);
            // ISCl5q = getiscl5q(obs->sat, nav);
        }

    // CHECK IF IT IS STILL NEEDED
    if (opt->ionoopt == IONOOPT_IFLC)
        {
            /* dual-frequency */
            if (P1 == 0.0 || P2 == 0.0)
                {
                    return 0.0;
                }
            if (obs->code[i] == CODE_L1C)
                {
                    P1 += P1_C1;
                } /* C1->P1 */
            if (obs->code[j] == CODE_L2C)
                {
                    P2 += P2_C2;
                } /* C2->P2 */

            /* iono-free combination */
            PC = (gamma_ * P1 - P2) / (gamma_ - 1.0);
        }
    ////////////////////////////////////////////
    else
        { /* single-frequency */
            if (obs->code[i] == CODE_NONE and obs->code[j] == CODE_NONE)
                {
                    return 0.0;
                }

            if (obs->code[i] != CODE_NONE and obs->code[j] == CODE_NONE)
                {
                    P1 += P1_C1; /* C1->P1 */
                    PC = P1 - P1_P2;
                }
            else if (obs->code[i] == CODE_NONE and obs->code[j] != CODE_NONE)
                {
                    if (sys == SYS_GPS)
                        {
                            P2 += P2_C2; /* C2->P2 */
                            // PC = P2 - gamma_ * P1_P2 / (1.0 - gamma_);
                            if (obs->code[j] == CODE_L2S)  // L2 single freq.
                                {
                                    PC = P2 + P1_P2 - ISCl2;
                                }
                            else if (obs->code[j] == CODE_L5X)  // L5 single freq.
                                {
                                    PC = P2 + P1_P2 - ISCl5i;
                                }
                        }
                    if (sys == SYS_BDS)
                        {
                            P2 += P2_C2; /* C2->P2 */
                            PC = P2;     // no tgd corrections for B3I
                        }
                    else if (sys == SYS_GAL or sys == SYS_GLO or sys == SYS_BDS)  // Gal. E5a single freq.
                        {
                            P2 += P2_C2; /* C2->P2 */
                            PC = P2 - gamma_ * P1_P2 / (1.0 - gamma_);
                        }
                }
            /* dual-frequency */
            else if (sys == SYS_GPS)
                {
                    if (obs->code[j] == CODE_L2S) /* L1 + L2 */
                        {
                            // By the moment, GPS L2 pseudoranges are not used
                            // PC = (P2 + ISCl2 - gamma_ * (P1 + ISCl1)) / (1.0 - gamma_) - P1_P2;
                            P1 += P1_C1; /* C1->P1 */
                            PC = P1 + P1_P2;
                        }
                    else if (obs->code[j] == CODE_L5X) /* L1 + L5 */
                        {
                            // By the moment, GPS L5 pseudoranges are not used
                            // PC = (P2 + ISCl5i - gamma_ * (P1 + ISCl5i)) / (1.0 - gamma_) - P1_P2;
                            P1 += P1_C1; /* C1->P1 */
                            PC = P1 + P1_P2;
                        }
                }
            else if (sys == SYS_GAL or sys == SYS_GLO or sys == SYS_BDS) /* E1 + E5a */
                {
                    P1 += P1_C1;
                    P2 += P2_C2;
                    PC = (gamma_ * P1 - P2) / (gamma_ - 1.0);
                }
        }
    if (opt->sateph == EPHOPT_SBAS)
        {
            PC -= P1_C1;
        } /* sbas clock based C1 */
    *var = std::pow(ERR_CBIAS, 2.0);
    return PC;
}


/* ionospheric correction ------------------------------------------------------
 * compute ionospheric correction
 * args   : gtime_t time     I   time
 *          nav_t  *nav      I   navigation data
 *          int    sat       I   satellite number
 *          double *pos      I   receiver position {lat,lon,h} (rad|m)
 *          double *azel     I   azimuth/elevation angle {az,el} (rad)
 *          int    ionoopt   I   ionospheric correction option (IONOOPT_???)
 *          double *ion      O   ionospheric delay (L1) (m)
 *          double *var      O   ionospheric delay (L1) variance (m^2)
 * return : status(1:ok,0:error)
 *-----------------------------------------------------------------------------*/
int ionocorr(gtime_t time, const nav_t *nav, int sat, const double *pos,
    const double *azel, int ionoopt, double *ion, double *var)
{
    trace(4, "ionocorr: time=%s opt=%d sat=%2d pos=%.3f %.3f azel=%.3f %.3f\n",
        time_str(time, 3), ionoopt, sat, pos[0] * R2D, pos[1] * R2D, azel[0] * R2D,
        azel[1] * R2D);

    /* broadcast model */
    if (ionoopt == IONOOPT_BRDC)
        {
            *ion = ionmodel(time, nav->ion_gps, pos, azel);
            *var = std::pow(*ion * ERR_BRDCI, 2.0);
            return 1;
        }
    /* sbas ionosphere model */
    if (ionoopt == IONOOPT_SBAS)
        {
            return sbsioncorr(time, nav, pos, azel, ion, var);
        }
    /* ionex tec model */
    if (ionoopt == IONOOPT_TEC)
        {
            return iontec(time, nav, pos, azel, 1, ion, var);
        }
    /* qzss broadcast model */
    if (ionoopt == IONOOPT_QZS && norm_rtk(nav->ion_qzs, 8) > 0.0)
        {
            *ion = ionmodel(time, nav->ion_qzs, pos, azel);
            *var = std::pow(*ion * ERR_BRDCI, 2.0);
            return 1;
        }
    /* lex ionosphere model */
    // if (ionoopt == IONOOPT_LEX) {
    //    return lexioncorr(time, nav, pos, azel, ion, var);
    // }
    *ion = 0.0;
    *var = ionoopt == IONOOPT_OFF ? std::pow(ERR_ION, 2.0) : 0.0;
    return 1;
}


/* tropospheric correction -----------------------------------------------------
 * compute tropospheric correction
 * args   : gtime_t time     I   time
 *          nav_t  *nav      I   navigation data
 *          double *pos      I   receiver position {lat,lon,h} (rad|m)
 *          double *azel     I   azimuth/elevation angle {az,el} (rad)
 *          int    tropopt   I   tropospheric correction option (TROPOPT_???)
 *          double *trp      O   tropospheric delay (m)
 *          double *var      O   tropospheric delay variance (m^2)
 * return : status(1:ok,0:error)
 *-----------------------------------------------------------------------------*/
int tropcorr(gtime_t time, const nav_t *nav __attribute__((unused)), const double *pos,
    const double *azel, int tropopt, double *trp, double *var)
{
    trace(4, "tropcorr: time=%s opt=%d pos=%.3f %.3f azel=%.3f %.3f\n",
        time_str(time, 3), tropopt, pos[0] * R2D, pos[1] * R2D, azel[0] * R2D,
        azel[1] * R2D);

    /* saastamoinen model */
    if (tropopt == TROPOPT_SAAS || tropopt == TROPOPT_EST || tropopt == TROPOPT_ESTG)
        {
            *trp = tropmodel(time, pos, azel, REL_HUMI);
            *var = std::pow(ERR_SAAS / (sin(azel[1]) + 0.1), 2.0);
            return 1;
        }
    /* sbas troposphere model */
    if (tropopt == TROPOPT_SBAS)
        {
            *trp = sbstropcorr(time, pos, azel, var);
            return 1;
        }
    /* no correction */
    *trp = 0.0;
    *var = tropopt == TROPOPT_OFF ? std::pow(ERR_TROP, 2.0) : 0.0;
    return 1;
}


/* pseudorange residuals -----------------------------------------------------*/
int rescode(int iter, const obsd_t *obs, int n, const double *rs,
    const double *dts, const double *vare, const int *svh,
    const nav_t *nav, const double *x, const prcopt_t *opt,
    double *v, double *H, double *var, double *azel, int *vsat,
    double *resp, int *ns)
{
    double r;
    double dion;
    double dtrp;
    double vmeas;
    double vion;
    double vtrp;
    double rr[3];
    double pos[3];
    double dtr;
    double e[3];
    double P;
    double lam_L1;
    int i;
    int j;
    int nv = 0;
    int sys;
    int mask[4] = {0};

    trace(3, "resprng : n=%d\n", n);

    for (i = 0; i < 3; i++)
        {
            rr[i] = x[i];
        }
    dtr = x[3];

    ecef2pos(rr, pos);

    for (i = *ns = 0; i < n && i < MAXOBS; i++)
        {
            vsat[i] = 0;
            azel[i * 2] = azel[1 + i * 2] = resp[i] = 0.0;

            if (!(sys = satsys(obs[i].sat, nullptr)))
                {
                    continue;
                }

            /* reject duplicated observation data */
            if (i < n - 1 && i < MAXOBS - 1 && obs[i].sat == obs[i + 1].sat)
                {
                    trace(2, "duplicated observation data %s sat=%2d\n",
                        time_str(obs[i].time, 3), obs[i].sat);
                    i++;
                    continue;
                }
            /* geometric distance/azimuth/elevation angle */
            if ((r = geodist(rs + i * 6, rr, e)) <= 0.0)
                {
                    trace(4, "geodist error\n");
                    continue;
                }
            double elaux = satazel(pos, e, azel + i * 2);
            if (elaux < opt->elmin)
                {
                    trace(4, "satazel error. el = %lf , elmin = %lf\n", elaux, opt->elmin);
                    continue;
                }
            /* psudorange with code bias correction */
            if ((P = prange(obs + i, nav, azel + i * 2, iter, opt, &vmeas)) == 0.0)
                {
                    trace(4, "prange error\n");
                    continue;
                }

            /* excluded satellite? */
            if (satexclude(obs[i].sat, svh[i], opt))
                {
                    trace(4, "satexclude error\n");
                    continue;
                }

            /* ionospheric corrections */
            if (!ionocorr(obs[i].time, nav, obs[i].sat, pos, azel + i * 2,
                    iter > 0 ? opt->ionoopt : IONOOPT_BRDC, &dion, &vion))
                {
                    trace(4, "ionocorr error\n");
                    continue;
                }

            /* GPS-L1 -> L1/B1 */
            if ((lam_L1 = nav->lam[obs[i].sat - 1][0]) > 0.0)
                {
                    dion *= std::pow(lam_L1 / LAM_CARR[0], 2.0);
                }
            /* tropospheric corrections */
            if (!tropcorr(obs[i].time, nav, pos, azel + i * 2,
                    iter > 0 ? opt->tropopt : TROPOPT_SAAS, &dtrp, &vtrp))
                {
                    trace(4, "tropocorr error\n");
                    continue;
                }
            /* pseudorange residual */
            v[nv] = P - (r + dtr - SPEED_OF_LIGHT_M_S * dts[i * 2] + dion + dtrp);

            static const bool mars_pvt_res_debug = std::getenv("GNSS_SDR_MARS_PVT_RES_DEBUG") != nullptr;
            if (mars_pvt_res_debug)
                {
                    int prn_debug = 0;
                    satsys(obs[i].sat, &prn_debug);
                    std::cerr << "MARS_PVT_RES"
                              << " time=" << time_str(obs[i].time, 3)
                              << " iter=" << iter
                              << " sat=" << static_cast<int>(obs[i].sat)
                              << " prn=" << prn_debug
                              << " P=" << P
                              << " range=" << r
                              << " dtr_m=" << dtr
                              << " sat_clk_m=" << SPEED_OF_LIGHT_M_S * dts[i * 2]
                              << " ion_m=" << dion
                              << " trop_m=" << dtrp
                              << " residual_m=" << v[nv]
                              << " az_deg=" << azel[i * 2] * R2D
                              << " el_deg=" << azel[1 + i * 2] * R2D
                              << " rr_x=" << rr[0]
                              << " rr_y=" << rr[1]
                              << " rr_z=" << rr[2]
                              << " rs_x=" << rs[i * 6]
                              << " rs_y=" << rs[i * 6 + 1]
                              << " rs_z=" << rs[i * 6 + 2]
                              << '\n';
                }

            /* design matrix */
            for (j = 0; j < NX; j++)
                {
                    H[j + nv * NX] = j < 3 ? -e[j] : (j == 3 ? 1.0 : 0.0);
                }

            /* time system and receiver bias offset correction */
            if (sys == SYS_GLO)
                {
                    v[nv] -= x[4];
                    H[4 + nv * NX] = 1.0;
                    mask[1] = 1;
                }
            else if (sys == SYS_GAL)
                {
                    v[nv] -= x[5];
                    H[5 + nv * NX] = 1.0;
                    mask[2] = 1;
                }
            else if (sys == SYS_BDS)
                {
                    v[nv] -= x[6];
                    H[6 + nv * NX] = 1.0;
                    mask[3] = 1;
                }
            else
                {
                    mask[0] = 1;
                }

            vsat[i] = 1;
            resp[i] = v[nv];
            (*ns)++;

            /* error variance */
            var[nv++] = varerr(opt, azel[1 + i * 2], sys) + vare[i] + vmeas + vion + vtrp;

            trace(4, "sat=%2d azel=%5.1f %4.1f res=%7.3f sig=%5.3f\n", obs[i].sat,
                azel[i * 2] * R2D, azel[1 + i * 2] * R2D, resp[i], sqrt(var[nv - 1]));
        }
    if (opt->fixed_height_2d)
        {
            double pos_constraint[3];
            ecef2pos(rr, pos_constraint);
            v[nv] = opt->fixed_height_2d_m - pos_constraint[2];
            for (j = 0; j < NX; j++)
                {
                    H[j + nv * NX] = 0.0;
                }
            H[0 + nv * NX] = cos(pos_constraint[0]) * cos(pos_constraint[1]);
            H[1 + nv * NX] = cos(pos_constraint[0]) * sin(pos_constraint[1]);
            H[2 + nv * NX] = sin(pos_constraint[0]);
            var[nv++] = opt->fixed_height_2d_sigma_m * opt->fixed_height_2d_sigma_m;
        }

    /* constraint to avoid rank-deficient */
    for (i = 0; i < 4; i++)
        {
            if (mask[i])
                {
                    continue;
                }
            v[nv] = 0.0;
            for (j = 0; j < NX; j++)
                {
                    H[j + nv * NX] = j == i + 3 ? 1.0 : 0.0;
                }
            var[nv++] = 0.01;
        }
    return nv;
}


static double fixed_height_2d_gdop(int ns, const double *azel, double elmin)
{
    double normal[9] = {0.0};
    int n = 0;

    for (int i = 0; i < ns && i < MAXSAT; i++)
        {
            const double el = azel[1 + i * 2];
            if (el < elmin)
                {
                    continue;
                }
            const double az = azel[i * 2];
            const double cosel = std::cos(el);
            const double row[3] = {cosel * std::sin(az), cosel * std::cos(az), 1.0};

            for (int r = 0; r < 3; r++)
                {
                    for (int c = 0; c < 3; c++)
                        {
                            normal[r + c * 3] += row[r] * row[c];
                        }
                }
            n++;
        }
    if (n < 3)
        {
            return 0.0;
        }

    const double det =
        normal[0] * (normal[4] * normal[8] - normal[7] * normal[5]) -
        normal[3] * (normal[1] * normal[8] - normal[7] * normal[2]) +
        normal[6] * (normal[1] * normal[5] - normal[4] * normal[2]);

    if (!std::isfinite(det) || std::abs(det) < 1.0e-12)
        {
            return 0.0;
        }

    const double qee = (normal[4] * normal[8] - normal[7] * normal[5]) / det;
    const double qnn = (normal[0] * normal[8] - normal[6] * normal[2]) / det;
    const double qtt = (normal[0] * normal[4] - normal[3] * normal[1]) / det;
    const double gdop = qee + qnn + qtt;

    if (!std::isfinite(gdop) || gdop <= 0.0)
        {
            return 0.0;
        }
    return std::sqrt(gdop);
}


static int fixed_height_2d_min_observations(const prcopt_t *opt)
{
    return std::max(3, opt->fixed_height_2d_min_observations);
}


/* validate solution ---------------------------------------------------------*/
int valsol(const double *azel, const int *vsat, int n,
    const prcopt_t *opt, const double *v, int nv, int nx,
    char *msg)
{
    double azels[MAXOBS * 2] = {0};
    double dop[4];
    double vv;
    int i;
    int ns;

    trace(3, "valsol  : n=%d nv=%d\n", n, nv);

    /* chi-square validation of residuals */
    vv = dot(v, v, nv);
    if (nv > nx && vv > CHISQR[nv - nx - 1])
        {
            std::snprintf(msg, MAXSOLBUF, "chi-square error nv=%d vv=%.1f cs=%.1f", nv, vv, CHISQR[nv - nx - 1]);
            return 0;
        }
    /* large gdop check */
    for (i = ns = 0; i < n; i++)
        {
            if (!vsat[i])
                {
                    continue;
                }
            azels[ns * 2] = azel[i * 2];
            azels[1 + ns * 2] = azel[1 + i * 2];
            ns++;
        }
    if (opt->fixed_height_2d)
        {
            const int min_valid_sats = fixed_height_2d_min_observations(opt);
            if (ns < min_valid_sats)
                {
                    std::snprintf(msg, MAXSOLBUF, "fixed-height 2d lack of valid sats ns=%d min=%d", ns, min_valid_sats);
                    return 0;
                }
            const double constrained_gdop = fixed_height_2d_gdop(ns, azels, opt->elmin);
            if (constrained_gdop <= 0.0 || constrained_gdop > opt->maxgdop)
                {
                    std::snprintf(msg, MAXSOLBUF, "fixed-height 2d gdop error nv=%d gdop=%.1f", nv, constrained_gdop);
                    return 0;
                }
        }
    else
        {
            dops(ns, azels, opt->elmin, dop);
            if (dop[0] <= 0.0 || dop[0] > opt->maxgdop)
                {
                    std::snprintf(msg, MAXSOLBUF, "gdop error nv=%d gdop=%.1f", nv, dop[0]);
                    return 0;
                }
        }
    return 1;
}


// Lorentz inner product
double lorentz(const arma::vec &x, const arma::vec &y)
{
    double p = x(0) * y(0) + x(1) * y(1) + x(2) * y(2) - x(3) * y(3);
    return p;
}


// Bancroft method (see https://gssc.esa.int/navipedia/index.php/Bancroft_Method)
// without travel time rotation
arma::vec rough_bancroft(const arma::mat &B_pass)
{
    const int m = B_pass.n_rows;
    arma::vec pos = arma::zeros<arma::vec>(4);
    arma::mat BBB;
    bool success;
    if (m > 4)
        {
            success = arma::pinv(BBB, B_pass);
        }
    else
        {
            success = arma::inv(BBB, B_pass);
        }
    if (!success)
        {
            return pos;
        }
    const arma::vec e = arma::ones<arma::vec>(m);
    arma::vec alpha = arma::zeros<arma::vec>(m);
    for (int i = 0; i < m; i++)
        {
            arma::vec Bi = B_pass.row(i).t();
            alpha(i) = lorentz(Bi, Bi) / 2.0;
        }
    const arma::vec BBBe = BBB * e;
    const arma::vec BBBalpha = BBB * alpha;
    const double a = lorentz(BBBe, BBBe);
    const double b = lorentz(BBBe, BBBalpha) - 1.0;
    const double c = lorentz(BBBalpha, BBBalpha);
    const double root = std::sqrt(b * b - a * c);
    arma::vec r(2);
    r(0) = (-b - root) / a;
    r(1) = (-b + root) / a;
    arma::mat possible_pos = arma::zeros<arma::mat>(4, 2);
    for (int i = 0; i < 2; i++)
        {
            possible_pos.col(i) = r(i) * BBBe + BBBalpha;
            possible_pos(3, i) = -possible_pos(3, i);
        }
    arma::vec abs_omc(2);
    for (int j = 0; j < m; j++)
        {
            for (int i = 0; i < 2; i++)
                {
                    const double c_dt = possible_pos(3, i);
                    const double calc = arma::norm(B_pass.row(j).head(3).t() - possible_pos.head_rows(3).col(i)) + c_dt;
                    const double omc = B_pass(j, 3) - calc;
                    abs_omc(i) = std::abs(omc);
                }
        }

    if (abs_omc(0) > abs_omc(1))
        {
            pos = possible_pos.col(1);
        }
    else
        {
            pos = possible_pos.col(0);
        }

    return pos;
}


arma::vec rough_surface_constrained_position(const arma::mat &sat_ranges,
    const double *seed_ecef,
    double fixed_height_m)
{
    const int m = sat_ranges.n_rows;
    arma::vec x = arma::zeros<arma::vec>(4);

    if (m < 3)
        {
            return x;
        }

    if (std::sqrt(seed_ecef[0] * seed_ecef[0] + seed_ecef[1] * seed_ecef[1] + seed_ecef[2] * seed_ecef[2]) > 0.1)
        {
            x(0) = seed_ecef[0];
            x(1) = seed_ecef[1];
            x(2) = seed_ecef[2];
        }
    else
        {
            x(0) = RE_WGS84 + fixed_height_m;
        }

    double clock_sum = 0.0;
    int clock_count = 0;
    for (int i = 0; i < m; i++)
        {
            const arma::vec dr = x.head_rows(3) - sat_ranges.submat(i, 0, i, 2).t();
            const double rho = arma::norm(dr);
            if (rho <= 0.0)
                {
                    continue;
                }
            clock_sum += sat_ranges(i, 3) - rho;
            clock_count++;
        }
    if (clock_count > 0)
        {
            x(3) = clock_sum / clock_count;
        }

    for (int iter = 0; iter < 8; iter++)
        {
            arma::mat A = arma::zeros<arma::mat>(m + 1, 4);
            arma::vec y = arma::zeros<arma::vec>(m + 1);

            for (int i = 0; i < m; i++)
                {
                    const arma::vec dr = x.head_rows(3) - sat_ranges.submat(i, 0, i, 2).t();
                    const double rho = arma::norm(dr);
                    if (rho <= 0.0)
                        {
                            continue;
                        }
                    A(i, 0) = dr(0) / rho;
                    A(i, 1) = dr(1) / rho;
                    A(i, 2) = dr(2) / rho;
                    A(i, 3) = 1.0;
                    y(i) = sat_ranges(i, 3) - (rho + x(3));
                }

            double pos[3];
            const double rr[3] = {x(0), x(1), x(2)};
            ecef2pos(rr, pos);
            A(m, 0) = cos(pos[0]) * cos(pos[1]);
            A(m, 1) = cos(pos[0]) * sin(pos[1]);
            A(m, 2) = sin(pos[0]);
            y(m) = fixed_height_m - pos[2];

            arma::vec dx;
            bool success = arma::solve(dx, A, y);
            if (!success)
                {
                    dx = arma::pinv(A) * y;
                }
            if (!dx.is_finite())
                {
                    break;
                }
            x += dx;
            if (arma::norm(dx) < 1e-4)
                {
                    break;
                }
        }

    return x;
}


/* estimate receiver position ------------------------------------------------*/
int estpos(const obsd_t *obs, int n, const double *rs, const double *dts,
    const double *vare, const int *svh, const nav_t *nav,
    const prcopt_t *opt, sol_t *sol, double *azel, int *vsat,
    double *resp, char *msg)
{
    double x[NX] = {0};
    double dx[NX];
    double Q[NX * NX];
    double *v;
    double *H;
    double *var;
    double sig;
    int i;
    int j;
    int k;
    int info;
    int stat;
    int nv;
    int ns;
    char msg_aux[128];

    trace(3, "estpos  : n=%d\n", n);

    v = mat(n + 5, 1);
    H = mat(NX, n + 5);
    var = mat(n + 5, 1);

    for (i = 0; i < 3; i++)
        {
            x[i] = sol->rr[i];
        }

    // Rough first estimation to initialize the algorithm
    if (opt->fixed_height_2d && (std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]) < 0.1))
        {
            if (std::sqrt(opt->ru[0] * opt->ru[0] + opt->ru[1] * opt->ru[1] + opt->ru[2] * opt->ru[2]) > 0.1)
                {
                    for (i = 0; i < 3; i++)
                        {
                            x[i] = opt->ru[i];
                        }
                }
            else
                {
                    x[0] = RE_WGS84 + opt->fixed_height_2d_m;
                }
        }

    if (opt->bancroft_init && opt->fixed_height_2d && n >= 3)
        {
            arma::mat B = arma::mat(n, 4, arma::fill::zeros);
            for (i = 0; i < n; i++)
                {
                    B(i, 0) = rs[0 + i * 6];
                    B(i, 1) = rs[1 + i * 6];
                    B(i, 2) = rs[2 + i * 6];
                    if (obs[i].code[0] != CODE_NONE)
                        {
                            B(i, 3) = obs[i].P[0];
                        }
                    else if (obs[i].code[1] != CODE_NONE)
                        {
                            B(i, 3) = obs[i].P[1];
                        }
                    else
                        {
                            B(i, 3) = obs[i].P[2];
                        }
                    B(i, 3) += SPEED_OF_LIGHT_M_S * dts[i * 2];
                }
            arma::vec pos = rough_surface_constrained_position(B, x, opt->fixed_height_2d_m);
            if (pos.is_finite() && arma::norm(pos.head_rows(3)) > 0.1)
                {
                    x[0] = pos(0);
                    x[1] = pos(1);
                    x[2] = pos(2);
                    x[3] = pos(3);
                }
        }
    else if (opt->bancroft_init && n >= 4 && (std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]) < 0.1))
        {
            arma::mat B = arma::mat(n, 4, arma::fill::zeros);
            for (i = 0; i < n; i++)
                {
                    B(i, 0) = rs[0 + i * 6];
                    B(i, 1) = rs[1 + i * 6];
                    B(i, 2) = rs[2 + i * 6];
                    if (obs[i].code[0] != CODE_NONE)
                        {
                            B(i, 3) = obs[i].P[0];
                        }
                    else if (obs[i].code[1] != CODE_NONE)
                        {
                            B(i, 3) = obs[i].P[1];
                        }
                    else
                        {
                            B(i, 3) = obs[i].P[2];
                        }
                }
            arma::vec pos = rough_bancroft(B);
            x[0] = pos(0);
            x[1] = pos(1);
            x[2] = pos(2);
        }

    for (i = 0; i < MAXITR; i++)
        {
            /* pseudorange residuals */
            nv = rescode(i, obs, n, rs, dts, vare, svh, nav, x, opt, v, H, var, azel, vsat, resp, &ns);

            if (nv < NX)
                {
                    std::snprintf(msg_aux, sizeof(msg_aux), "lack of valid sats ns=%d", nv);
                    break;
                }
            /* weight by variance */
            for (j = 0; j < nv; j++)
                {
                    sig = sqrt(var[j]);
                    v[j] /= sig;
                    for (k = 0; k < NX; k++)
                        {
                            H[k + j * NX] /= sig;
                        }
                }
            /* least square estimation */
            if ((info = lsq(H, v, NX, nv, dx, Q)))
                {
                    std::snprintf(msg_aux, sizeof(msg_aux), "lsq error info=%d", info);
                    break;
                }
            for (j = 0; j < NX; j++)
                {
                    x[j] += dx[j];
                }

            if (norm_rtk(dx, NX) < 1e-4)
                {
                    sol->type = 0;
                    sol->time = timeadd(obs[0].time, -x[3] / SPEED_OF_LIGHT_M_S);
                    sol->dtr[0] = x[3] / SPEED_OF_LIGHT_M_S; /* receiver clock bias (s) */
                    sol->dtr[1] = x[4] / SPEED_OF_LIGHT_M_S; /* glo-gps time offset (s) */
                    sol->dtr[2] = x[5] / SPEED_OF_LIGHT_M_S; /* gal-gps time offset (s) */
                    sol->dtr[3] = x[6] / SPEED_OF_LIGHT_M_S; /* bds-gps time offset (s) */
                    for (j = 0; j < 6; j++)
                        {
                            sol->rr[j] = j < 3 ? x[j] : 0.0;
                        }
                    for (j = 0; j < 3; j++)
                        {
                            sol->qr[j] = static_cast<float>(Q[j + j * NX]);
                        }
                    sol->qr[3] = static_cast<float>(Q[1]);      /* cov xy */
                    sol->qr[4] = static_cast<float>(Q[2 + NX]); /* cov yz */
                    sol->qr[5] = static_cast<float>(Q[2]);      /* cov zx */
                    sol->ns = static_cast<unsigned char>(ns);
                    sol->age = sol->ratio = 0.0;

                    /* validate solution */
                    if ((stat = valsol(azel, vsat, n, opt, v, nv, NX, msg)))
                        {
                            sol->stat = opt->sateph == EPHOPT_SBAS ? SOLQ_SBAS : SOLQ_SINGLE;
                        }
                    free(v);
                    free(H);
                    free(var);
                    msg = msg_aux;
                    return stat;
                }
        }
    if (i >= MAXITR)
        {
            std::snprintf(msg_aux, sizeof(msg_aux), "iteration divergent i=%d", i);
        }

    free(v);
    free(H);
    free(var);
    msg = msg_aux;

    return 0;
}


/* raim fde (failure detection and exclution) -------------------------------*/
int raim_fde(const obsd_t *obs, int n, const double *rs,
    const double *dts, const double *vare, const int *svh,
    const nav_t *nav, const prcopt_t *opt, sol_t *sol,
    double *azel, int *vsat, double *resp, char *msg)
{
    obsd_t *obs_e;
    sol_t sol_e = {{0, 0}, {}, {}, {}, '0', '0', '0', 0.0, 0.0, 0.0};
    char tstr[32];
    char msg_e[128];
    double *rs_e;
    double *dts_e;
    double *vare_e;
    double *azel_e;
    double *resp_e;
    double rms_e;
    double rms = 100.0;
    int i;
    int j;
    int k;
    int nvsat;
    int stat = 0;
    int *svh_e;
    int *vsat_e;
    int sat = 0;
    const int min_valid_sats = opt->fixed_height_2d ? fixed_height_2d_min_observations(opt) : 5;

    trace(3, "raim_fde: %s n=%2d\n", time_str(obs[0].time, 0), n);

    if (!(obs_e = static_cast<obsd_t *>(malloc(sizeof(obsd_t) * n))))
        {
            return 0;
        }
    rs_e = mat(6, n);
    dts_e = mat(2, n);
    vare_e = mat(1, n);
    azel_e = zeros(2, n);
    svh_e = imat(1, n);
    vsat_e = imat(1, n);
    resp_e = mat(1, n);

    for (i = 0; i < n; i++)
        {
            /* satellite exclution */
            for (j = k = 0; j < n; j++)
                {
                    if (j == i)
                        {
                            continue;
                        }
                    obs_e[k] = obs[j];
                    matcpy(rs_e + 6 * k, rs + 6 * j, 6, 1);
                    matcpy(dts_e + 2 * k, dts + 2 * j, 2, 1);
                    vare_e[k] = vare[j];
                    svh_e[k++] = svh[j];
                }
            /* estimate receiver position without a satellite */
            if (!estpos(obs_e, n - 1, rs_e, dts_e, vare_e, svh_e, nav, opt, &sol_e, azel_e,
                    vsat_e, resp_e, msg_e))
                {
                    trace(3, "raim_fde: exsat=%2d (%s)\n", obs[i].sat, msg);
                    continue;
                }
            for (j = nvsat = 0, rms_e = 0.0; j < n - 1; j++)
                {
                    if (!vsat_e[j])
                        {
                            continue;
                        }
                    rms_e += std::pow(resp_e[j], 2.0);
                    nvsat++;
                }
            if (nvsat < min_valid_sats)
                {
                    trace(3, "raim_fde: exsat=%2d lack of satellites nvsat=%2d\n",
                        obs[i].sat, nvsat);
                    continue;
                }
            rms_e = sqrt(rms_e / nvsat);

            trace(3, "raim_fde: exsat=%2d rms=%8.3f\n", obs[i].sat, rms_e);

            if (rms_e > rms)
                {
                    continue;
                }

            /* save result */
            for (j = k = 0; j < n; j++)
                {
                    if (j == i)
                        {
                            continue;
                        }
                    matcpy(azel + 2 * j, azel_e + 2 * k, 2, 1);
                    vsat[j] = vsat_e[k];
                    resp[j] = resp_e[k++];
                }
            stat = 1;
            *sol = sol_e;
            sat = obs[i].sat;
            rms = rms_e;
            vsat[i] = 0;
            std::strncpy(msg, msg_e, 128);
        }
    if (stat)
        {
            time2str(obs[0].time, tstr, 2);
            auto name = satno2id(sat);
            trace(2, "%s: %s excluded by raim\n", tstr + 11, name.data());
        }
    free(obs_e);
    free(rs_e);
    free(dts_e);
    free(vare_e);
    free(azel_e);
    free(svh_e);
    free(vsat_e);
    free(resp_e);

    return stat;
}


/* doppler residuals ---------------------------------------------------------*/
int resdop(const obsd_t *obs, int n, const double *rs, const double *dts,
    const nav_t *nav, const double *rr, const double *x,
    const double *azel, const int *vsat, double *v, double *H)
{
    double lam;
    double rate;
    double pos[3];
    double E[9];
    double a[3];
    double e[3];
    double vs[3];
    double cosel;
    int i;
    int j;
    int nv = 0;
    int band = 0;

    trace(3, "resdop  : n=%d\n", n);

    ecef2pos(rr, pos);
    xyz2enu(pos, E);

    for (i = 0; i < n && i < MAXOBS; i++)
        {
            if (obs[i].code[0] != CODE_NONE)
                {
                    band = 0;
                }
            if (obs[i].code[1] != CODE_NONE)
                {
                    band = 1;
                }
            if (obs[i].code[2] != CODE_NONE)
                {
                    band = 2;
                }
            lam = nav->lam[obs[i].sat - 1][band];

            if (obs[i].D[band] == 0.0 || lam == 0.0 || !vsat[i] || norm_rtk(rs + 3 + i * 6, 3) <= 0.0)
                {
                    continue;
                }
            /* line-of-sight vector in ecef */
            cosel = cos(azel[1 + i * 2]);
            a[0] = sin(azel[i * 2]) * cosel;
            a[1] = cos(azel[i * 2]) * cosel;
            a[2] = sin(azel[1 + i * 2]);
            matmul("TN", 3, 1, 3, 1.0, E, a, 0.0, e);

            /* satellite velocity relative to receiver in ecef */
            for (j = 0; j < 3; j++)
                {
                    vs[j] = rs[j + 3 + i * 6] - x[j];
                }

            /* range rate with earth rotation correction */
            rate = dot(vs, e, 3) + GNSS_OMEGA_EARTH_DOT / SPEED_OF_LIGHT_M_S * (rs[4 + i * 6] * rr[0] + rs[1 + i * 6] * x[0] - rs[3 + i * 6] * rr[1] - rs[i * 6] * x[1]);

            /* doppler residual */
            v[nv] = -lam * obs[i].D[band] - (rate + x[3] - SPEED_OF_LIGHT_M_S * dts[1 + i * 2]);

            /* design matrix */
            for (j = 0; j < 4; j++)
                {
                    H[j + nv * 4] = j < 3 ? -e[j] : 1.0;
                }

            nv++;
        }
    return nv;
}


/* estimate receiver velocity ------------------------------------------------*/
void estvel(const obsd_t *obs, int n, const double *rs, const double *dts,
    const nav_t *nav, const prcopt_t *opt __attribute__((unused)), sol_t *sol,
    const double *azel, const int *vsat)
{
    double x[4] = {0};
    double dx[4];
    double Q[16];
    double *v;
    double *H;
    int i;
    int j;
    int nv;

    trace(3, "estvel  : n=%d\n", n);

    v = mat(n, 1);
    H = mat(4, n);

    for (i = 0; i < MAXITR; i++)
        {
            /* doppler residuals */
            if ((nv = resdop(obs, n, rs, dts, nav, sol->rr, x, azel, vsat, v, H)) < 4)
                {
                    break;
                }
            /* least square estimation */
            if (lsq(H, v, 4, nv, dx, Q))
                {
                    break;
                }

            for (j = 0; j < 4; j++)
                {
                    x[j] += dx[j];
                }

            if (norm_rtk(dx, 4) < 1e-6)
                {
                    for (i = 0; i < 3; i++)
                        {
                            sol->rr[i + 3] = x[i];
                        }
                    sol->dtr[5] = x[3];
                    break;
                }
        }
    free(v);
    free(H);
}


/* single-point positioning ----------------------------------------------------
 * compute receiver position, velocity, clock bias by single-point positioning
 * with pseudorange and doppler observables
 * args   : obsd_t *obs      I   observation data
 *          int    n         I   number of observation data
 *          nav_t  *nav      I   navigation data
 *          prcopt_t *opt    I   processing options
 *          sol_t  *sol      IO  solution
 *          double *azel     IO  azimuth/elevation angle (rad) (NULL: no output)
 *          ssat_t *ssat     IO  satellite status              (NULL: no output)
 *          char   *msg      O   error message for error exit
 * return : status(1:ok,0:error)
 * notes  : assuming sbas-gps, galileo-gps, qzss-gps, compass-gps time offset and
 *          receiver bias are negligible (only involving glonass-gps time offset
 *          and receiver bias)
 *-----------------------------------------------------------------------------*/
int pntpos(const obsd_t *obs, int n, const nav_t *nav,
    const prcopt_t *opt, sol_t *sol, double *azel, ssat_t *ssat,
    char *msg)
{
    prcopt_t opt_ = *opt;
    double *rs;
    double *dts;
    double *var;
    double *azel_;
    double *resp;
    int i;
    int stat;
    std::vector<int> vsat(MAXOBS, 0);
    std::vector<int> svh(MAXOBS, 0);

    sol->stat = SOLQ_NONE;

    if (n <= 0)
        {
            std::strncpy(msg, "no observation data", 20);
            return 0;
        }

    trace(3, "pntpos  : tobs=%s n=%d\n", time_str(obs[0].time, 3), n);

    sol->time = obs[0].time;
    msg[0] = '\0';

    rs = mat(6, n);
    dts = mat(2, n);
    var = mat(1, n);
    azel_ = zeros(2, n);
    resp = mat(1, n);

    if (opt_.mode != PMODE_SINGLE)
        { /* for precise positioning */
#if 0
            opt_.sateph  = EPHOPT_BRDC;
#endif
            opt_.ionoopt = IONOOPT_BRDC;
            opt_.tropopt = TROPOPT_SAAS;
        }
    /* satellite positions, velocities and clocks */
    satposs(sol->time, obs, n, nav, opt_.sateph, rs, dts, var, svh.data());
    apply_external_sat_truth(sol->time, obs, n, &opt_, rs, var, svh.data());

    /* estimate receiver position with pseudorange */
    stat = estpos(obs, n, rs, dts, var, svh.data(), nav, &opt_, sol, azel_, vsat.data(), resp, msg);

    /* raim fde */
    const int min_obs_for_raim = opt_.fixed_height_2d ? fixed_height_2d_min_observations(&opt_) + 1 : 6;
    if (!stat && n >= min_obs_for_raim && opt->posopt[4])
        {
            stat = raim_fde(obs, n, rs, dts, var, svh.data(), nav, &opt_, sol, azel_, vsat.data(), resp, msg);
        }
    /* estimate receiver velocity with doppler */
    if (stat)
        {
            estvel(obs, n, rs, dts, nav, &opt_, sol, azel_, vsat.data());
        }

    if (azel)
        {
            for (i = 0; i < n * 2; i++)
                {
                    azel[i] = azel_[i];
                }
        }
    if (ssat)
        {
            for (i = 0; i < MAXSAT; i++)
                {
                    ssat[i].vs = 0;
                    ssat[i].azel[0] = ssat[i].azel[1] = 0.0;
                    ssat[i].resp[0] = ssat[i].resc[0] = 0.0;
                    ssat[i].snr[0] = 0;
                }
            for (i = 0; i < n; i++)
                {
                    ssat[obs[i].sat - 1].azel[0] = azel_[i * 2];
                    ssat[obs[i].sat - 1].azel[1] = azel_[1 + i * 2];
                    ssat[obs[i].sat - 1].snr[0] = obs[i].SNR[0];
                    if (!vsat[i])
                        {
                            continue;
                        }
                    ssat[obs[i].sat - 1].vs = 1;
                    ssat[obs[i].sat - 1].resp[0] = resp[i];
                }
        }
    free(rs);
    free(dts);
    free(var);
    free(azel_);
    free(resp);
    return stat;
}
