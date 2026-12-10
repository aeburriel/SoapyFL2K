// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * SoapyFL2K - SoapySDR driver module for Fresco Logic FL2000 USB 3.0 DACs
 * Copyright (C) 2026 Antonio Eugenio Burriel <aeburriel@gmail.com>
 */

#include "NcoSimd.hpp"
#include "SoapyFL2K.hpp"
#include <cmath>
#include <cstdlib>

static const char* kVgaChannelNames[4] = { "VGA_R", "VGA_G", "VGA_B", "VGA_RGB" };

SoapyFL2K::SoapyFL2K(const SoapySDR::Kwargs& args)
{
    // SDRangel opens devices passing only "driver" and "serial" (e.g. "fl2k-0-G"),
    // stripping custom discovery kwargs like "vchan". Parse serial first as fallback.
    if (args.count("serial")) {
        const std::string& ser = args.at("serial");
        if (ser.rfind("fl2k-", 0) == 0 && ser.size() >= 6) {
            const size_t dash2 = ser.find('-', 5);
            try {
                _devIndex = static_cast<uint32_t>(std::stoul(ser.substr(5, dash2 - 5)));
            } catch (...) {
            }
            if (dash2 != std::string::npos && dash2 + 1 < ser.size()) {
                const char c = ser[dash2 + 1];
                if (c == 'R')
                    _basePin = 0;
                else if (c == 'G')
                    _basePin = 1;
                else if (c == 'B')
                    _basePin = 2;
            }
        }
    }

    if (args.count("index")) {
        _devIndex = static_cast<uint32_t>(std::stoul(args.at("index")));
    }

    if (args.count("vchan")) {
        _basePin = std::min<size_t>(2, std::stoul(args.at("vchan")));
    }
    _selectedPin.store(static_cast<int>(_basePin));

    const char* envCh = std::getenv("SOAPY_FL2K_CHANNELS");
    const bool isVirtualSingle = args.count("vchan")
        || (args.count("serial") && args.at("serial").find("-multi") == std::string::npos);

    if (args.count("channels")) {
        const size_t req = std::stoul(args.at("channels"));
        _numTxChannels = std::max<size_t>(1, std::min<size_t>(MAX_TX_CHANNELS, req));
    } else if (!isVirtualSingle && envCh != nullptr) {
        const size_t req = std::stoul(envCh);
        _numTxChannels = std::max<size_t>(1, std::min<size_t>(MAX_TX_CHANNELS, req));
    } else {
        _numTxChannels = 1;
    }

    _core = Fl2kSharedCore::acquire(_devIndex);

    if (args.count("ppm")) {
        _core->setPpm(std::stod(args.at("ppm")));
    }

    SoapySDR::logf(
        SOAPY_SDR_INFO,
        "SoapyFL2K instance ready (dev #%u, pin=%s, TX channels=%zu) - AVX2 SIMD: %s",
        _devIndex,
        kVgaChannelNames[_basePin],
        _numTxChannels,
        fl2k_dsp::cpuHasAvx2() ? "ENABLED" : "scalar/NEON");

    setSampleRate(SOAPY_SDR_TX, 0, 2000000.0);
}

SoapyFL2K::~SoapyFL2K()
{
    deactivateStream(reinterpret_cast<SoapySDR::Stream*>(&_txStreamTag), 0, 0);
    _core.reset();
}

size_t SoapyFL2K::mapLogicalToPin(size_t logicalCh) const noexcept
{
    if (_numTxChannels == 1) {
        const int sel = _selectedPin.load();
        return (sel >= 0 && sel < 3) ? static_cast<size_t>(sel) : _basePin;
    }
    return std::min<size_t>(2, logicalCh);
}

SoapySDR::Kwargs SoapyFL2K::getHardwareInfo(void) const
{
    SoapySDR::Kwargs info;
    info["author"] = "Antonio Eugenio Burriel <aeburriel@gmail.com>";
    info["index"] = std::to_string(_devIndex);
    info["default_vga_pin"] = kVgaChannelNames[_basePin];
    info["tx_channels_exposed"] = std::to_string(_numTxChannels);
    info["dac_bits"] = "8";
    info["dac_nominal_rate_hz"] = std::to_string(static_cast<uint64_t>(_core->getActualDacRate()));
    info["freq_correction_ppm"] = std::to_string(_core->getPpm());
    info["simd_avx2"] = fl2k_dsp::cpuHasAvx2() ? "true" : "false";
    info["transfer_block_samples"] = std::to_string(FL2K_BUF_LEN);
    return info;
}

size_t SoapyFL2K::getNumChannels(const int direction) const
{
    return (direction == SOAPY_SDR_TX) ? _numTxChannels : NUM_RX_CHANNELS;
}

SoapySDR::Kwargs SoapyFL2K::getChannelInfo(const int direction, const size_t channel) const
{
    SoapySDR::Kwargs info;
    if (direction == SOAPY_SDR_TX && channel < _numTxChannels) {
        const bool iqMode = (_numTxChannels == 1) && (_basePin == 1) && _forceDualIq;
        if (iqMode) {
            info["vga_pin"] = "VGA_G (I) + VGA_B (Q)";
        } else {
            const int pin = (_numTxChannels == 1) ? _selectedPin.load() : static_cast<int>(channel);
            info["vga_pin"] = kVgaChannelNames[pin];
        }
        info["nyquist_zone"] = std::to_string(_chan[channel].nyquistZone.load());
        info["spectral_inversion_compensated"] = _chan[channel].invertQ.load() ? "true" : "false";
        info["sinc_rolloff_db"] = std::to_string(_chan[channel].sincLossDb.load());
    } else if (direction == SOAPY_SDR_RX && channel == 0) {
        info["dummy_rx"] = "true";
    }
    return info;
}

bool SoapyFL2K::getFullDuplex(const int, const size_t) const
{
    return false;
}

std::vector<std::string> SoapyFL2K::listAntennas(const int direction, const size_t channel) const
{
    if (direction == SOAPY_SDR_TX && channel < _numTxChannels) {
        if (_numTxChannels == 1) {
            if (_basePin == 0) {
                return { "VGA_R", "VGA_RGB" };
            }
            return { kVgaChannelNames[_basePin] };
        }
        return { kVgaChannelNames[channel] };
    }
    if (direction == SOAPY_SDR_RX && channel == 0) {
        return { "RX_DUMMY" };
    }
    return { };
}

void SoapyFL2K::setAntenna(const int direction, const size_t channel, const std::string& name)
{
    if (direction != SOAPY_SDR_TX || channel >= _numTxChannels)
        return;

    if (_numTxChannels == 1) {
        // Lock virtual channels G and B strictly to their own physical DAC pin
        if (_basePin == 0) {
            if (name == "VGA_R")
                _selectedPin.store(0);
            else if (name == "VGA_RGB")
                _selectedPin.store(3);
        } else {
            _selectedPin.store(static_cast<int>(_basePin));
        }
    }
}

std::string SoapyFL2K::getAntenna(const int direction, const size_t channel) const
{
    if (direction == SOAPY_SDR_TX && channel < _numTxChannels) {
        if (_numTxChannels == 1) {
            return kVgaChannelNames[_selectedPin.load()];
        }
        return kVgaChannelNames[channel];
    }
    if (direction == SOAPY_SDR_RX && channel == 0) {
        return "RX_DUMMY";
    }
    return "";
}

bool SoapyFL2K::hasFrequencyCorrection(const int direction, const size_t channel) const
{
    if (direction == SOAPY_SDR_TX && channel < _numTxChannels)
        return true;
    if (direction == SOAPY_SDR_RX && channel == 0)
        return true;
    return false;
}

void SoapyFL2K::setFrequencyCorrection(const int direction, const size_t, const double value)
{
    if (direction != SOAPY_SDR_TX && direction != SOAPY_SDR_RX)
        return;
    _core->setPpm(value);
    for (size_t ch = 0; ch < MAX_TX_CHANNELS; ++ch) {
        updateChannelNco(ch);
    }
}

double SoapyFL2K::getFrequencyCorrection(const int, const size_t) const
{
    return _core->getPpm();
}

std::vector<std::string> SoapyFL2K::listGains(const int direction, const size_t channel) const
{
    if ((direction == SOAPY_SDR_TX && channel < _numTxChannels) || (direction == SOAPY_SDR_RX && channel == 0)) {
        return { "DIGITAL" };
    }
    return { };
}

void SoapyFL2K::setGain(const int direction, const size_t channel, const double value)
{
    setGain(direction, channel, "DIGITAL", value);
}

void SoapyFL2K::setGain(const int direction, const size_t channel, const std::string& name, const double value)
{
    if (name != "DIGITAL")
        return;

    const double clamped = std::max(0.0, std::min(48.0, value));
    if (direction == SOAPY_SDR_RX) {
        if (channel == 0)
            _rxGain.store(clamped);
        return;
    }

    if (channel >= MAX_TX_CHANNELS)
        return;

    _chan[channel].digitalGainDb.store(clamped);
    const double attenDb = clamped - 48.0;
    const double linear = std::pow(10.0, attenDb / 20.0);
    _chan[channel].gainScaleQ8.store(static_cast<int32_t>(std::lround(linear * 256.0)));
}

double SoapyFL2K::getGain(const int direction, const size_t channel, const std::string& name) const
{
    if (name != "DIGITAL")
        return 0.0;
    if (direction == SOAPY_SDR_TX && channel < MAX_TX_CHANNELS) {
        return _chan[channel].digitalGainDb.load();
    }
    if (direction == SOAPY_SDR_RX && channel == 0) {
        return _rxGain.load();
    }
    return 0.0;
}

SoapySDR::Range SoapyFL2K::getGainRange(const int direction, const size_t channel, const std::string& name) const
{
    if (name == "DIGITAL") {
        if ((direction == SOAPY_SDR_TX && channel < _numTxChannels) || (direction == SOAPY_SDR_RX && channel == 0)) {
            return SoapySDR::Range(0.0, 48.0, 0.5);
        }
    }
    return SoapySDR::Range(0.0, 0.0);
}

void SoapyFL2K::updateChannelNco(size_t ch)
{
    if (ch >= MAX_TX_CHANNELS)
        return;

    const double fs = _core->getEffectiveDacRate();
    const double fc = _chan[ch].centerFreq.load();

    if (fc <= 0.0 || fs <= 0.0) {
        _chan[ch].ncoStep.store(0);
        _chan[ch].invertQ.store(false);
        _chan[ch].nyquistZone.store(1);
        _chan[ch].sincLossDb.store(0.0);
        return;
    }

    // Unified integer zone math to avoid floating-point boundary mismatches at >1 GHz
    const double halfFs = 0.5 * fs;
    const uint64_t halfZoneIdx = static_cast<uint64_t>(std::floor(fc / halfFs));
    const uint32_t zone = static_cast<uint32_t>(halfZoneIdx + 1ULL);
    const bool evenZone = ((zone & 1u) == 0u);

    const uint64_t fullCycles = static_cast<uint64_t>(std::floor(fc / fs));
    const double rem = std::max(0.0, fc - (static_cast<double>(fullCycles) * fs));
    double basebandAlias = evenZone ? (fs - rem) : rem;
    basebandAlias = std::max(0.0, std::min(halfFs, basebandAlias));

    const uint32_t step = static_cast<uint32_t>(std::lround((basebandAlias / fs) * 4294967296.0));
    _chan[ch].ncoStep.store(step);
    _chan[ch].invertQ.store(_autoNyquistConjugate && evenZone);
    _chan[ch].nyquistZone.store(zone);

    const double x = M_PI * fc / fs;
    const double sincVal = (x > 1e-9) ? std::abs(std::sin(x) / x) : 1.0;
    const double sincLossDb = (sincVal > 1e-6) ? (20.0 * std::log10(sincVal)) : -120.0;
    _chan[ch].sincLossDb.store(sincLossDb);

    const int pin = (_numTxChannels == 1 && ch == 0) ? _selectedPin.load() : static_cast<int>(ch);

    if (zone > 1) {
        SoapySDR::logf(
            SOAPY_SDR_INFO,
            "Channel %s: RF=%.3f MHz -> Nyquist zone %u (NCO=%.3f MHz, invQ=%s, sinc=%.1f dB, ppm=%.1f)",
            kVgaChannelNames[pin],
            fc / 1e6,
            zone,
            basebandAlias / 1e6,
            evenZone ? "YES" : "NO",
            sincLossDb,
            _core->getPpm());

        // Warn when tuning near a DAC sinc null (k * fs) or Nyquist fold edge (k * fs/2)
        const double guardHz = 2500000.0;
        if (basebandAlias < guardHz || (halfFs - basebandAlias) < guardHz) {
            // Find an optimal DAC rate in [125, 165] MS/s that places fc near a zone center ((2k+1)*0.25*fs_opt)
            double bestFs = 150000000.0;
            double bestDist = 1e18;
            for (uint32_t oddQuarter = 1; oddQuarter < 80; oddQuarter += 2) {
                const double candFs = (4.0 * fc) / static_cast<double>(oddQuarter);
                if (candFs >= 125000000.0 && candFs <= 165000000.0) {
                    const double dist = std::abs(candFs - 150000000.0);
                    if (dist < bestDist) {
                        bestDist = dist;
                        bestFs = candFs;
                    }
                }
            }
            SoapySDR::logf(
                SOAPY_SDR_WARNING,
                "Channel %s: RF=%.3f MHz lies close to a Nyquist boundary/null at DAC=%.2f MS/s (NCO=%.2f MHz). "
                "Consider setting dac_rate=%.0f (%.2f MS/s) to center the alias lobe and maximize RF power.",
                kVgaChannelNames[pin],
                fc / 1e6,
                fs / 1e6,
                basebandAlias / 1e6,
                std::round(bestFs),
                bestFs / 1e6);
        }
    }
}

void SoapyFL2K::setFrequency(
    const int direction,
    const size_t channel,
    const std::string& name,
    const double frequency,
    const SoapySDR::Kwargs&)
{
    if (name == "CORR") {
        setFrequencyCorrection(direction, channel, frequency);
        return;
    }
    if (name != "RF" && name != "BB" && !name.empty())
        return;

    if (direction == SOAPY_SDR_RX) {
        if (channel == 0)
            _rxCenterFreq.store(std::max(0.0, frequency));
        return;
    }

    if (channel < MAX_TX_CHANNELS) {
        _chan[channel].centerFreq.store(std::max(0.0, frequency));
        updateChannelNco(channel);
    }
}

double SoapyFL2K::getFrequency(const int direction, const size_t channel, const std::string& name) const
{
    if (name == "CORR") {
        return getFrequencyCorrection(direction, channel);
    }
    if (name != "RF" && name != "BB" && !name.empty())
        return 0.0;

    if (direction == SOAPY_SDR_TX && channel < MAX_TX_CHANNELS) {
        return _chan[channel].centerFreq.load();
    }
    if (direction == SOAPY_SDR_RX && channel == 0) {
        return _rxCenterFreq.load();
    }
    return 0.0;
}

std::vector<std::string> SoapyFL2K::listFrequencies(const int direction, const size_t channel) const
{
    if ((direction == SOAPY_SDR_TX && channel < _numTxChannels) || (direction == SOAPY_SDR_RX && channel == 0)) {
        return { "RF" };
    }
    return { };
}

SoapySDR::RangeList SoapyFL2K::getFrequencyRange(const int direction, const size_t channel, const std::string& name) const
{
    if (name == "CORR") {
        return { SoapySDR::Range(-2000.0, 2000.0) };
    }
    if ((direction == SOAPY_SDR_TX && channel < _numTxChannels) || (direction == SOAPY_SDR_RX && channel == 0)) {
        return { SoapySDR::Range(0.0, MAX_RF_FREQ_HZ) };
    }
    return { };
}

void SoapyFL2K::setSampleRate(const int direction, const size_t, const double rate)
{
    if (direction == SOAPY_SDR_RX) {
        _rxSampleRate.store(std::max(250000.0, std::min(MAX_DAC_RATE_HZ, rate)));
        return;
    }

    const double clampedHost = std::max(250000.0, std::min(MAX_DAC_RATE_HZ, rate));
    _hostSampleRate.store(clampedHost);

    const uint32_t hwTarget = (clampedHost < 7700000.0)
        ? static_cast<uint32_t>(_dacTargetRate.load())
        : static_cast<uint32_t>(clampedHost);

    _core->requestDacRate(hwTarget);

    for (size_t ch = 0; ch < _numTxChannels; ++ch) {
        updateChannelNco(ch);
    }
}

double SoapyFL2K::getSampleRate(const int direction, const size_t) const
{
    return (direction == SOAPY_SDR_TX) ? _hostSampleRate.load() : _rxSampleRate.load();
}

SoapySDR::RangeList SoapyFL2K::getSampleRateRange(const int, const size_t) const
{
    return { SoapySDR::Range(250000.0, MAX_DAC_RATE_HZ) };
}

void SoapyFL2K::setBandwidth(const int direction, const size_t channel, const double bw)
{
    const double clamped = std::max(100000.0, std::min(MAX_DAC_RATE_HZ, bw));
    if (direction == SOAPY_SDR_TX && channel < MAX_TX_CHANNELS) {
        _chan[channel].bandwidth.store(clamped);
    } else if (direction == SOAPY_SDR_RX && channel == 0) {
        _rxBandwidth.store(clamped);
    }
}

double SoapyFL2K::getBandwidth(const int direction, const size_t channel) const
{
    if (direction == SOAPY_SDR_TX && channel < MAX_TX_CHANNELS) {
        return _chan[channel].bandwidth.load();
    }
    if (direction == SOAPY_SDR_RX && channel == 0) {
        return _rxBandwidth.load();
    }
    return 0.0;
}

SoapySDR::RangeList SoapyFL2K::getBandwidthRange(const int, const size_t) const
{
    return { SoapySDR::Range(100000.0, MAX_DAC_RATE_HZ) };
}
