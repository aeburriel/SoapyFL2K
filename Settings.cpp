// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * SoapyFL2K - SoapySDR driver module for Fresco Logic FL2000 USB 3.0 DACs
 * Copyright (C) 2026 Antonio Eugenio Burriel <aeburriel@gmail.com>
 */

#include "NcoSimd.hpp"
#include "SoapyFL2K.hpp"
#include <cmath>
#include <cstdlib>
#include <stdexcept>

static const char* kVgaChannelNames[4] = { "VGA_R", "VGA_G", "VGA_B", "VGA_RGB" };

SoapyFL2K::SoapyFL2K(const SoapySDR::Kwargs& args)
    : _buffers(NUM_BUFFERS)
    , _zeroBuf(FL2K_BUF_LEN, 0)
{
    if (args.count("index")) {
        _devIndex = static_cast<uint32_t>(std::stoul(args.at("index")));
    }

    const char* envCh = std::getenv("SOAPY_FL2K_CHANNELS");
    if (args.count("channels")) {
        const size_t req = std::stoul(args.at("channels"));
        _numTxChannels = std::max<size_t>(1, std::min<size_t>(MAX_TX_CHANNELS, req));
    } else if (envCh != nullptr) {
        const size_t req = std::stoul(envCh);
        _numTxChannels = std::max<size_t>(1, std::min<size_t>(MAX_TX_CHANNELS, req));
    } else {
        _numTxChannels = 1;
    }

    if (args.count("ppm")) {
        _freqCorrectionPpm.store(std::stod(args.at("ppm")));
    }

    int r = fl2k_open(&_dev, _devIndex);
    if (r < 0 || _dev == nullptr) {
        throw std::runtime_error("SoapyFL2K: failed to open FL2K device #" + std::to_string(_devIndex));
    }

    SoapySDR::logf(
        SOAPY_SDR_INFO,
        "SoapyFL2K opened (#%u, exposed TX channels=%zu) - AVX2 SIMD: %s",
        _devIndex,
        _numTxChannels,
        fl2k_dsp::cpuHasAvx2() ? "ENABLED" : "scalar/NEON");

    setSampleRate(SOAPY_SDR_TX, 0, 2000000.0);
}

SoapyFL2K::~SoapyFL2K()
{
    deactivateStream(reinterpret_cast<SoapySDR::Stream*>(&_txStreamTag), 0, 0);

    std::lock_guard<std::mutex> devLock(_devMutex);
    if (_dev != nullptr) {
        fl2k_close(_dev);
        _dev = nullptr;
    }
}

double SoapyFL2K::getEffectiveDacRate() const noexcept
{
    const double baseDac = std::max(7700000.0, _actualDacRate.load());
    const double ppm = _freqCorrectionPpm.load();
    return baseDac * (1.0 + (ppm * 1e-6));
}

SoapySDR::Kwargs SoapyFL2K::getHardwareInfo(void) const
{
    SoapySDR::Kwargs info;
    info["author"] = "Antonio Eugenio Burriel <aeburriel@gmail.com>";
    info["index"] = std::to_string(_devIndex);
    info["tx_channels_exposed"] = std::to_string(_numTxChannels);
    info["dac_bits"] = "8";
    info["dac_nominal_rate_hz"] = std::to_string(static_cast<uint64_t>(_actualDacRate.load()));
    info["freq_correction_ppm"] = std::to_string(_freqCorrectionPpm.load());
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
        const bool iqMode = (_numTxChannels == 1) && (_forceDualIq || _chan[0].ncoStep.load() == 0);
        if (iqMode) {
            info["vga_pin"] = "VGA_G (I) + VGA_B (Q)";
        } else {
            const int pin = (_numTxChannels == 1) ? _selectedPin.load() : static_cast<int>(channel);
            info["vga_pin"] = kVgaChannelNames[pin];
        }
        info["nyquist_zone"] = std::to_string(_chan[channel].nyquistZone.load());
        info["spectral_inversion_compensated"] = _chan[channel].invertQ.load() ? "true" : "false";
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
            return { "VGA_R", "VGA_G", "VGA_B", "VGA_RGB" };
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
        // Ignore "NONE" sent by default by SDRangel on startup
        if (name == "VGA_R")
            _selectedPin.store(0);
        else if (name == "VGA_G")
            _selectedPin.store(1);
        else if (name == "VGA_B")
            _selectedPin.store(2);
        else if (name == "VGA_RGB")
            _selectedPin.store(3);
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

    const double clampedPpm = std::max(-2000.0, std::min(2000.0, value));
    _freqCorrectionPpm.store(clampedPpm);

    for (size_t ch = 0; ch < MAX_TX_CHANNELS; ++ch) {
        updateChannelNco(ch);
    }
}

double SoapyFL2K::getFrequencyCorrection(const int, const size_t) const
{
    return _freqCorrectionPpm.load();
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

    const double fs = getEffectiveDacRate();
    const double fc = _chan[ch].centerFreq.load();

    if (fc <= 0.0 || fs <= 0.0) {
        _chan[ch].ncoStep.store(0);
        _chan[ch].invertQ.store(false);
        _chan[ch].nyquistZone.store(1);
        return;
    }

    const double halfFs = 0.5 * fs;
    const uint32_t zone = static_cast<uint32_t>(std::floor(fc / halfFs)) + 1u;
    const bool evenZone = ((zone % 2u) == 0u);

    const double rem = std::fmod(fc, fs);
    const double basebandAlias = evenZone ? (fs - rem) : rem;

    const uint32_t step = static_cast<uint32_t>((basebandAlias / fs) * 4294967296.0);
    _chan[ch].ncoStep.store(step);
    _chan[ch].invertQ.store(_autoNyquistConjugate && evenZone);
    _chan[ch].nyquistZone.store(zone);

    if (zone > 1) {
        const double x = M_PI * fc / fs;
        const double sincVal = std::abs(std::sin(x) / x);
        const double sincLossDb = (sincVal > 1e-6) ? (20.0 * std::log10(sincVal)) : -100.0;
        const int pin = (_numTxChannels == 1 && ch == 0) ? _selectedPin.load() : static_cast<int>(ch);
        SoapySDR::logf(
            SOAPY_SDR_INFO,
            "Channel %s: RF=%.3f MHz -> Nyquist zone %u (NCO=%.3f MHz, invQ=%s, sinc=%.1f dB, ppm=%.1f)",
            kVgaChannelNames[pin],
            fc / 1e6,
            zone,
            basebandAlias / 1e6,
            evenZone ? "YES" : "NO",
            sincLossDb,
            _freqCorrectionPpm.load());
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
        return { SoapySDR::Range(0.0, 480000000.0) };
    }
    return { };
}

void SoapyFL2K::setSampleRate(const int direction, const size_t, const double rate)
{
    if (direction == SOAPY_SDR_RX) {
        _rxSampleRate.store(std::max(250000.0, std::min(165000000.0, rate)));
        return;
    }

    const double clampedHost = std::max(250000.0, std::min(165000000.0, rate));
    _hostSampleRate.store(clampedHost);

    // Below 7.7 MS/s, upsample linearly in SIMD to the high-speed FL2000 DAC rate
    const uint32_t hwTarget = (clampedHost < 7700000.0)
        ? static_cast<uint32_t>(_dacTargetRate.load())
        : static_cast<uint32_t>(clampedHost);

    _lastTargetRate = hwTarget;

    if (_streamActive.load()) {
        std::lock_guard<std::mutex> devLock(_devMutex);
        if (_dev != nullptr) {
            int r = fl2k_set_sample_rate(_dev, hwTarget);
            if (r < 0) {
                SoapySDR::logf(SOAPY_SDR_WARNING, "fl2k_set_sample_rate(%u) returned %d", hwTarget, r);
            }
            const uint32_t actual = fl2k_get_sample_rate(_dev);
            _actualDacRate.store(actual > 0 ? static_cast<double>(actual) : static_cast<double>(hwTarget));
        }
    } else {
        _actualDacRate.store(static_cast<double>(hwTarget));
    }

    for (size_t ch = 0; ch < _numTxChannels; ++ch) {
        updateChannelNco(ch);
    }
}

double SoapyFL2K::getSampleRate(const int direction, const size_t) const
{
    return (direction == SOAPY_SDR_TX) ? _hostSampleRate.load() : _rxSampleRate.load();
}

SoapySDR::RangeList SoapyFL2K::getSampleRateRange(const int direction, const size_t) const
{
    if (direction == SOAPY_SDR_TX) {
        return { SoapySDR::Range(250000.0, 165000000.0) };
    }
    return { SoapySDR::Range(250000.0, 165000000.0) };
}

void SoapyFL2K::setBandwidth(const int direction, const size_t channel, const double bw)
{
    const double clamped = std::max(100000.0, std::min(165000000.0, bw));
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
    return { SoapySDR::Range(100000.0, 165000000.0) };
}
