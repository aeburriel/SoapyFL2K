// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * SoapyFL2K - SoapySDR driver module for Fresco Logic FL2000 USB 3.0 DACs
 * Copyright (C) 2026 Antonio Eugenio Burriel <aeburriel@gmail.com>
 */

#include "SoapyFL2K.hpp"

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

        SoapySDR::Kwargs devInfo;
        devInfo["driver"] = "fl2k";
        devInfo["index"] = std::to_string(i);
        devInfo["serial"] = "fl2k-" + std::to_string(i);
        devInfo["label"] = name + " #" + std::to_string(i) + " (RGB VLF-VHF TX)";
        if (args.count("channels")) {
            devInfo["channels"] = args.at("channels");
        }
        results.push_back(devInfo);
    }

    return results;
}

static SoapySDR::Device* makeFL2K(const SoapySDR::Kwargs& args)
{
    return new SoapyFL2K(args);
}

static SoapySDR::Registry registerFL2K("fl2k", &findFL2K, &makeFL2K, SOAPY_SDR_ABI_VERSION);
