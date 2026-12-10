// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * SoapyFL2K - SoapySDR driver module for Fresco Logic FL2000 USB 3.0 DACs
 * Copyright (C) 2026 Antonio Eugenio Burriel <aeburriel@gmail.com>
 */

#include "SoapyFL2K.hpp"

static const char* kPinLabels[3] = { "VGA_R (Red)", "VGA_G (Green)", "VGA_B (Blue)" };
static const char* kPinShort[3] = { "R", "G", "B" };

static std::vector<SoapySDR::Kwargs> findFL2K(const SoapySDR::Kwargs& args)
{
    std::vector<SoapySDR::Kwargs> results;
    const uint32_t count = fl2k_get_device_count();

    for (uint32_t i = 0; i < count; ++i) {
        if (args.count("index") && std::stoul(args.at("index")) != i) {
            continue;
        }

        const char* rawName = fl2k_get_device_name(i);
        std::string name = rawName ? rawName : "Fresco Logic FL2000";

        const std::string multiSerial = "fl2k-" + std::to_string(i) + "-multi";
        const bool wantMulti = (args.count("channels") && std::stoul(args.at("channels")) > 1)
            || (args.count("serial") && args.at("serial") == multiSerial);

        if (wantMulti) {
            if (args.count("serial") && args.at("serial") != multiSerial) {
                continue;
            }
            SoapySDR::Kwargs devInfo;
            devInfo["driver"] = "fl2k";
            devInfo["index"] = std::to_string(i);
            devInfo["channels"] = args.count("channels") ? args.at("channels") : "3";
            devInfo["serial"] = multiSerial;
            devInfo["label"] = name + " #" + std::to_string(i) + " (3-Ch Synchronous RGB)";
            results.push_back(devInfo);
            continue;
        }

        for (uint32_t vc = 0; vc < 3; ++vc) {
            if (args.count("vchan") && std::stoul(args.at("vchan")) != vc) {
                continue;
            }

            const std::string vSerial = "fl2k-" + std::to_string(i) + "-" + kPinShort[vc];
            if (args.count("serial") && args.at("serial") != vSerial) {
                continue;
            }

            SoapySDR::Kwargs devInfo;
            devInfo["driver"] = "fl2k";
            devInfo["index"] = std::to_string(i);
            devInfo["vchan"] = std::to_string(vc);
            devInfo["serial"] = vSerial;
            devInfo["label"] = name + " #" + std::to_string(i) + " [" + kPinLabels[vc] + "]";
            results.push_back(devInfo);
        }
    }

    return results;
}

static SoapySDR::Device* makeFL2K(const SoapySDR::Kwargs& args)
{
    return new SoapyFL2K(args);
}

static SoapySDR::Registry registerFL2K("fl2k", &findFL2K, &makeFL2K, SOAPY_SDR_ABI_VERSION);
