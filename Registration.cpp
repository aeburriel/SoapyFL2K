// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * SoapyFL2K - SoapySDR driver module for Fresco Logic FL2000 USB 3.0 DACs
 * Copyright (C) 2026 Antonio Eugenio Burriel <aeburriel@gmail.com>
 */

#include "SoapyFL2K.hpp"

static const char* kPinLabels[3] = {
    "VGA_R (Red / RGB)",
    "VGA_G (Green / I+Q)",
    "VGA_B (Blue / Q+I)"
};
static const char* kPinShort[3] = { "R", "G", "B" };

static bool parseUintArg(const SoapySDR::Kwargs& args, const char* key, uint32_t& outVal) noexcept
{
    auto it = args.find(key);
    if (it == args.end() || it->second.empty()) {
        return false;
    }
    try {
        size_t pos = 0;
        const unsigned long v = std::stoul(it->second, &pos);
        if (pos != it->second.size()) {
            return false;
        }
        outVal = static_cast<uint32_t>(v);
        return true;
    } catch (...) {
        return false;
    }
}

static std::vector<SoapySDR::Kwargs> findFL2K(const SoapySDR::Kwargs& args)
{
    std::vector<SoapySDR::Kwargs> results;
    const uint32_t count = fl2k_get_device_count();

    uint32_t reqIndex = 0;
    const bool hasIndex = parseUintArg(args, "index", reqIndex);
    if (args.count("index") && !hasIndex) {
        return results;
    }

    uint32_t reqChannels = 0;
    const bool hasChannels = parseUintArg(args, "channels", reqChannels);

    uint32_t reqVchan = 0;
    const bool hasVchan = parseUintArg(args, "vchan", reqVchan);
    if (args.count("vchan") && !hasVchan) {
        return results;
    }

    for (uint32_t i = 0; i < count; ++i) {
        if (hasIndex && reqIndex != i) {
            continue;
        }

        const char* rawName = fl2k_get_device_name(i);
        std::string name = rawName ? rawName : "Fresco Logic FL2000";

        const std::string multiSerial = "fl2k-" + std::to_string(i) + "-multi";
        const bool wantMulti = (hasChannels && reqChannels > 1)
            || (args.count("serial") && args.at("serial") == multiSerial);

        if (wantMulti) {
            if (args.count("serial") && args.at("serial") != multiSerial) {
                continue;
            }
            SoapySDR::Kwargs devInfo;
            devInfo["driver"] = "fl2k";
            devInfo["index"] = std::to_string(i);
            devInfo["channels"] = hasChannels ? std::to_string(reqChannels) : "3";
            devInfo["serial"] = multiSerial;
            devInfo["label"] = name + " #" + std::to_string(i) + " (3-Ch Synchronous RGB)";
            results.push_back(devInfo);
            continue;
        }

        for (uint32_t vc = 0; vc < 3; ++vc) {
            if (hasVchan && reqVchan != vc) {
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
