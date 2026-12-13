// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * SoapyFL2K - SoapySDR driver module for Fresco Logic FL2000 USB 3.0 DACs
 * Copyright (C) 2026 Antonio Eugenio Burriel <aeburriel@gmail.com>
 */

#include "NcoSimd.hpp"
#include "SoapyFL2K.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>

// Physical & virtual antenna routing names:
// 0..2 = single DAC pins (R, G, B), 3 = parallel 3-DAC in-phase clone,
// 4 = push-pull differential RF drive (Red = +RF 0 deg, Green = -RF 180 deg, Blue free).
static const char* kVgaChannelNames[5] = { "VGA_R", "VGA_G", "VGA_B", "VGA_RGB", "VGA_RG_DIFF" };

namespace {

bool parseBoolSetting(const std::string& s) noexcept
{
    return (s == "true" || s == "1" || s == "True" || s == "TRUE" || s == "yes" || s == "on");
}

const char* interpModeToString(int modeVal) noexcept
{
    switch (modeVal) {
    case 1:
        return "fast";
    case 2:
        return "wideband_2x";
    case 3:
        return "wideband_4x";
    default:
        return "auto";
    }
}

const char* quantModeToString(int qVal) noexcept
{
    switch (qVal) {
    case 0:
        return "trunc";
    case 2:
        return "noise_shaping";
    default:
        return "tpdf";
    }
}

fl2k_dsp::QuantMode parseQuantMode(const std::string& s) noexcept
{
    if (s == "trunc" || s == "truncate" || s == "none")
        return fl2k_dsp::QuantMode::Truncate;
    if (s == "noise_shaping" || s == "shaped")
        return fl2k_dsp::QuantMode::NoiseShaping;
    return fl2k_dsp::QuantMode::TpdfDither;
}

const char* testSignalToString(int modeVal) noexcept
{
    switch (modeVal) {
    case 1:
        return "carrier";
    case 2:
        return "single_tone";
    case 3:
        return "two_tone";
    default:
        return "off";
    }
}

int parseTestSignalMode(const std::string& s) noexcept
{
    if (s == "carrier" || s == "cw")
        return 1;
    if (s == "single_tone" || s == "tone")
        return 2;
    if (s == "two_tone" || s == "imd")
        return 3;
    return 0;
}

// Exact, zero-error FL2000 PLL frequencies (VCO in 700..930 MHz with integer /5 or /6 dividers).
// Provides 2 MHz granularity across 140-158 MS/s to hit the maximum-power upper Nyquist lobe
// crest above 1 GHz while covering the 140-165 MHz 2m VHF null via 120/125 MS/s.
constexpr std::array<uint32_t, 7> kSafeFl2kPllRatesHz = {
    135000000u,
    140000000u,
    144000000u,
    148000000u,
    150000000u,
    152000000u,
    156000000u
};

double evalDacCandidateScoreDb(double rfHz, double fs, double pref) noexcept
{
    if (fs <= 0.0)
        return -1e18;

    const double half = 0.5 * fs;
    const uint64_t zIdx = static_cast<uint64_t>(std::floor(rfHz / half));
    const bool even = (((zIdx + 1ULL) & 1ULL) == 0ULL);
    const double rem = std::max(0.0, rfHz - (std::floor(rfHz / fs) * fs));
    const double alias = even ? (fs - rem) : rem;

    // Keep targetAlias = 0.25*fs as a gentle centering tie-breaker above 1 GHz so true
    // ZOH sinc amplitude (sincDb) dominates without sacrificing peak RF power.
    constexpr double kTargetAliasRatio = 0.25;
    const double targetAlias = kTargetAliasRatio * fs;
    const double aliasErrNorm = std::abs(alias - targetAlias) / (0.25 * fs);

    const double x = M_PI * rfHz / fs;
    const double sincVal = (x > 1e-9) ? std::abs(std::sin(x) / x) : 1.0;
    const double sincDb = (sincVal > 1e-6) ? (20.0 * std::log10(sincVal)) : -120.0;

    const double aliasWeight = (rfHz >= 1000000000.0) ? 0.75 : 2.0;
    const double prefTieBreakerDb = (std::abs(fs - pref) / 40000000.0) * 0.2;
    return sincDb - (aliasErrNorm * aliasWeight) - prefTieBreakerDb;
}

} // namespace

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

    // Allow explicit opt-in to direct 1:1 DAC sample rates above MAX_DUC_HOST_RATE_HZ
    _allowDirectDacRates = args.count("direct_sr") && parseBoolSetting(args.at("direct_sr"));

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

    if (args.count("auto_dac_rate")) {
        _autoDacRate.store(_numTxChannels == 1 && parseBoolSetting(args.at("auto_dac_rate")));
    } else {
        _autoDacRate.store(_numTxChannels == 1);
    }

    _core = Fl2kSharedCore::acquire(_devIndex);

    if (args.count("ppm")) {
        _core->setPpm(std::strtod(args.at("ppm").c_str(), nullptr));
    }

    if (args.count("quant_mode")) {
        _quantMode.store(static_cast<int>(parseQuantMode(args.at("quant_mode"))), std::memory_order_release);
    }

    if (args.count("soft_clip")) {
        _softClipEnabled.store(parseBoolSetting(args.at("soft_clip")), std::memory_order_release);
    }

    if (args.count("rf_drive_db")) {
        const double d = std::strtod(args.at("rf_drive_db").c_str(), nullptr);
        if (std::isfinite(d)) {
            _rfDriveDb.store(std::max(0.0, std::min(12.0, d)), std::memory_order_release);
        }
    }

    if (args.count("test_signal")) {
        _testSignalMode.store(parseTestSignalMode(args.at("test_signal")), std::memory_order_release);
    }

    if (args.count("test_tone_hz")) {
        const double f = std::strtod(args.at("test_tone_hz").c_str(), nullptr);
        if (std::isfinite(f)) {
            _testToneHz.store(std::max(-200000.0, std::min(200000.0, f)), std::memory_order_release);
        }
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
        const bool iqMode = (_numTxChannels == 1) && (_basePin == 1 || _basePin == 2) && _forceDualIq.load();
        if (iqMode) {
            info["vga_pin"] = (_basePin == 1)
                ? "VGA_G (I) + VGA_B (Q)"
                : "VGA_B (I) + VGA_G (Q)";
        } else {
            const int pin = (_numTxChannels == 1) ? _selectedPin.load() : static_cast<int>(channel);
            const int safeIdx = (pin >= 0 && pin < 5) ? pin : 0;
            info["vga_pin"] = kVgaChannelNames[safeIdx];
        }
        info["nyquist_zone"] = std::to_string(_chan[channel].nyquistZone.load());
        info["spectral_inversion_compensated"] = _chan[channel].invertQ.load() ? "true" : "false";
        info["sinc_rolloff_db"] = std::to_string(_chan[channel].sincLossDb.load());
        info["auto_dac_rate"] = _autoDacRate.load() ? "true" : "false";
        const uint32_t hbStages = selectHalfBandStages(
            channel,
            _hostSampleRate.load(),
            _core->getEffectiveDacRate());
        info["resampler"] = (hbStages == 2)
            ? "halfband_4x+linear_avx2"
            : ((hbStages == 1) ? "halfband_2x+linear_avx2" : "linear_avx2");
        info["quantizer"] = quantModeToString(_quantMode.load(std::memory_order_relaxed));
        info["soft_clip"] = _softClipEnabled.load(std::memory_order_relaxed) ? "true" : "false";
        info["rf_drive_db"] = std::to_string(_rfDriveDb.load(std::memory_order_relaxed));
        info["test_signal"] = testSignalToString(_testSignalMode.load(std::memory_order_relaxed));
        info["test_tone_hz"] = std::to_string(_testToneHz.load(std::memory_order_relaxed));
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
                return { "VGA_R", "VGA_RGB", "VGA_RG_DIFF" };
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
        // Lock virtual channels G and B strictly to their own physical DAC pin.
        // Primary Red virtual channel (basePin == 0) also supports 3-pin parallel (VGA_RGB)
        // and 2-pin push-pull differential drive across Red(+) and Green(-) (VGA_RG_DIFF).
        if (_basePin == 0) {
            if (name == "VGA_R")
                _selectedPin.store(0);
            else if (name == "VGA_RGB")
                _selectedPin.store(3);
            else if (name == "VGA_RG_DIFF")
                _selectedPin.store(4);
        } else {
            _selectedPin.store(static_cast<int>(_basePin));
        }
    }
}

std::string SoapyFL2K::getAntenna(const int direction, const size_t channel) const
{
    if (direction == SOAPY_SDR_TX && channel < _numTxChannels) {
        if (_numTxChannels == 1) {
            const int sel = _selectedPin.load();
            return kVgaChannelNames[(sel >= 0 && sel < 5) ? sel : 0];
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

uint32_t SoapyFL2K::computeOptimalDacRate(double rfHz, double preferredHz) noexcept
{
    const double pref = std::max(120000000.0, std::min(158000000.0, preferredHz));
    if (rfHz < 62000000.0) {
        return static_cast<uint32_t>(std::lround(pref));
    }

    uint32_t bestRate = static_cast<uint32_t>(std::lround(pref));
    double bestScore = -1e18;

    for (uint32_t candHz : kSafeFl2kPllRatesHz) {
        const double score = evalDacCandidateScoreDb(rfHz, static_cast<double>(candHz), pref);
        if (score > bestScore) {
            bestScore = score;
            bestRate = candHz;
        }
    }

    return bestRate;
}

void SoapyFL2K::maybeApplyAutoDacRate(double rfHz)
{
    if (!_autoDacRate.load() || _numTxChannels != 1 || _forceDualIq.load() || _hostSampleRate.load() > MAX_DUC_HOST_RATE_HZ)
        return;

    if (rfHz <= 0.0 || !_core)
        return;

    // Do not disturb the shared PLL if another virtual TX channel is currently transmitting
    const uint8_t myMask = _claimedPinMask.load();
    const uint8_t activeMask = _core->activePinMask();
    const uint8_t otherPins = static_cast<uint8_t>(activeMask & ~myMask);
    if (otherPins != 0)
        return;

    const double pref = std::max(120000000.0, std::min(158000000.0, _dacTargetRate.load()));
    const double curFs = _core->getActualDacRate();
    const uint32_t optHz = computeOptimalDacRate(rfHz, pref);

    if (rfHz >= 62000000.0 && curFs >= 119000000.0 && curFs <= 159000000.0) {
        // Power-based hysteresis: stay locked during fine VFO tuning if current PLL clock
        // is already within 0.9 dB of the optimal candidate and clears all Nyquist edges.
        const double curScore = evalDacCandidateScoreDb(rfHz, curFs, pref);
        const double optScore = evalDacCandidateScoreDb(rfHz, static_cast<double>(optHz), pref);
        if ((optScore - curScore) < 0.9) {
            return;
        }
    }

    if (std::abs(static_cast<double>(optHz) - curFs) >= 500000.0) {
        SoapySDR::logf(
            SOAPY_SDR_INFO,
            "auto_dac_rate: shifting FL2000 PLL clock %.2f -> %.3f MS/s for RF=%.3f MHz",
            curFs / 1e6,
            static_cast<double>(optHz) / 1e6,
            rfHz / 1e6);
        _core->requestDacRate(optHz, myMask);
    }
}

void SoapyFL2K::updateChannelNco(size_t ch)
{
    if (ch >= MAX_TX_CHANNELS)
        return;

    const bool iqMode = (_numTxChannels == 1) && (_basePin == 1 || _basePin == 2) && _forceDualIq.load();
    const double fs = _core->getEffectiveDacRate();
    const double fc = _chan[ch].centerFreq.load();

    if (iqMode || fc <= 0.0 || fs <= 0.0) {
        _chan[ch].ncoStep.store(0);
        _chan[ch].invertQ.store(false);
        _chan[ch].nyquistZone.store(1);
        _chan[ch].sincLossDb.store(0.0);
        _chan[ch].sincCompScaleQ8.store(256);
        return;
    }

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
    _chan[ch].invertQ.store(_autoNyquistConjugate.load() && evenZone);
    _chan[ch].nyquistZone.store(zone);

    // Compute zero-order-hold sinc roll-off in dB at the target RF frequency
    const double x = M_PI * fc / fs;
    const double sincVal = (x > 1e-9) ? std::abs(std::sin(x) / x) : 1.0;
    const double sincLossDb = (sincVal > 1e-6) ? (20.0 * std::log10(sincVal)) : -120.0;
    _chan[ch].sincLossDb.store(sincLossDb);

    // Cap inverse-sinc compensation to avoid clipping and excessive noise boost near deep nulls
    constexpr double kMaxSincCompDb = 6.0;
    const double compDb = (sincLossDb < 0.0) ? std::min(kMaxSincCompDb, -sincLossDb) : 0.0;
    const double compLinear = std::pow(10.0, compDb / 20.0);
    const int32_t compQ8 = std::max(256, std::min(512, static_cast<int32_t>(std::lround(compLinear * 256.0))));
    _chan[ch].sincCompScaleQ8.store(compQ8);

    const int pin = (_numTxChannels == 1 && ch == 0) ? _selectedPin.load() : static_cast<int>(ch);

    if (zone > 1) {
        SoapySDR::logf(
            SOAPY_SDR_INFO,
            "Channel %s: RF=%.3f MHz -> Nyquist zone %u (DAC=%.2f MS/s, NCO=%.3f MHz, invQ=%s, sinc=%.1f dB, comp=+%.1f dB, ppm=%.1f)",
            kVgaChannelNames[pin],
            fc / 1e6,
            zone,
            fs / 1e6,
            basebandAlias / 1e6,
            evenZone ? "YES" : "NO",
            sincLossDb,
            compDb,
            _core->getPpm());
    }

    // Warn ONLY when carrier is genuinely near a Nyquist boundary / sinc null (< 10 MHz from DC or fs/2)
    const double guardHz = 10000000.0;
    const bool nearNullOrBoundary = (zone > 1) && (basebandAlias < guardHz || (halfFs - basebandAlias) < guardHz);
    if (nearNullOrBoundary) {
        const uint32_t bestFs = computeOptimalDacRate(fc, _dacTargetRate.load());
        SoapySDR::logf(
            SOAPY_SDR_WARNING,
            "Channel %s: RF=%.3f MHz is near a sinc null/Nyquist boundary at DAC=%.2f MS/s (NCO=%.2f MHz, sinc=%.1f dB). "
            "Enable Auto-Optimize DAC Clock or set dac_rate=%u (%.2f MS/s) to maximize RF output.",
            kVgaChannelNames[pin],
            fc / 1e6,
            fs / 1e6,
            basebandAlias / 1e6,
            sincLossDb,
            bestFs,
            static_cast<double>(bestFs) / 1e6);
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
        // Serialize PLL clock retuning against active writeStream() calls
        std::lock_guard<std::mutex> writeLock(_writeMutex);
        const double clampedRf = std::max(0.0, std::min(MAX_RF_FREQ_HZ, frequency));
        _chan[channel].centerFreq.store(clampedRf);
        if (channel == 0) {
            maybeApplyAutoDacRate(clampedRf);
        }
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
    const double maxAllowed = _allowDirectDacRates ? MAX_DAC_RATE_HZ : MAX_DUC_HOST_RATE_HZ;

    if (direction == SOAPY_SDR_RX) {
        _rxSampleRate.store(std::max(250000.0, std::min(maxAllowed, rate)));
        return;
    }

    const double clampedHost = std::max(250000.0, std::min(maxAllowed, rate));
    _hostSampleRate.store(clampedHost);

    // Defer physical USB PLL reconfiguration while a TX stream is actively running to prevent
    // concurrent libusb control/DMA races; activateStream() applies the new rate cleanly on restart.
    if (!_streamActive.load(std::memory_order_acquire)) {
        const double rfHz = _chan[0].centerFreq.load();
        if (clampedHost <= MAX_DUC_HOST_RATE_HZ && _autoDacRate.load() && _numTxChannels == 1 && !_forceDualIq.load() && rfHz > 0.0) {
            maybeApplyAutoDacRate(rfHz);
        } else {
            const uint32_t hwTarget = (clampedHost <= MAX_DUC_HOST_RATE_HZ)
                ? static_cast<uint32_t>(_dacTargetRate.load())
                : static_cast<uint32_t>(clampedHost);
            _core->requestDacRate(hwTarget, _claimedPinMask.load());
        }

        for (size_t ch = 0; ch < _numTxChannels; ++ch) {
            updateChannelNco(ch);
        }
    }
}

double SoapyFL2K::getSampleRate(const int direction, const size_t) const
{
    return (direction == SOAPY_SDR_TX) ? _hostSampleRate.load() : _rxSampleRate.load();
}

SoapySDR::RangeList SoapyFL2K::getSampleRateRange(const int, const size_t) const
{
    const double maxAllowed = _allowDirectDacRates ? MAX_DAC_RATE_HZ : MAX_DUC_HOST_RATE_HZ;
    return { SoapySDR::Range(250000.0, maxAllowed) };
}

std::vector<double> SoapyFL2K::listSampleRates(const int direction, const size_t) const
{
    if (direction != SOAPY_SDR_TX) {
        return { };
    }

    const double maxAllowed = _allowDirectDacRates ? MAX_DAC_RATE_HZ : MAX_DUC_HOST_RATE_HZ;
    std::vector<double> rates;
    for (double r : { 250000.0, 500000.0, 1000000.0, 2000000.0, 2500000.0, 5000000.0, 10000000.0, 20000000.0 }) {
        if (r <= maxAllowed) {
            rates.push_back(r);
        }
    }
    return rates;
}

void SoapyFL2K::setMasterClockRate(const double rate)
{
    const double clamped = std::max(10000000.0, std::min(MAX_DAC_RATE_HZ, rate));
    _dacTargetRate.store(clamped);

    if (!_streamActive.load(std::memory_order_acquire) && _core) {
        _core->requestDacRate(static_cast<uint32_t>(clamped), _claimedPinMask.load());
        for (size_t ch = 0; ch < _numTxChannels; ++ch) {
            updateChannelNco(ch);
        }
    }
}

double SoapyFL2K::getMasterClockRate(void) const
{
    if (_core) {
        const double actual = _core->getActualDacRate();
        if (actual > 0.0) {
            return actual;
        }
    }
    return _dacTargetRate.load();
}

SoapySDR::RangeList SoapyFL2K::getMasterClockRates(void) const
{
    return { SoapySDR::Range(10000000.0, MAX_DAC_RATE_HZ) };
}

void SoapyFL2K::setBandwidth(const int direction, const size_t channel, const double bw)
{
    const double clamped = (bw <= 0.0) ? 0.0 : std::max(10000.0, std::min(MAX_DAC_RATE_HZ, bw));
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
    return {
        SoapySDR::Range(0.0, 0.0),
        SoapySDR::Range(10000.0, MAX_DAC_RATE_HZ)
    };
}

uint32_t SoapyFL2K::selectHalfBandStages(size_t ch, double hostFs, double dacFs) const noexcept
{
    if (ch >= MAX_TX_CHANNELS || hostFs > MAX_DUC_HOST_RATE_HZ || hostFs <= 0.0 || dacFs <= hostFs)
        return 0;

    const auto mode = static_cast<InterpMode>(_interpMode.load(std::memory_order_relaxed));
    uint32_t stages = 0;

    if (mode == InterpMode::Fast) {
        stages = 0;
    } else if (mode == InterpMode::Wideband2x) {
        stages = 1;
    } else if (mode == InterpMode::Wideband4x) {
        stages = 2;
    } else {
        // InterpMode::Auto
        const double bw = _chan[ch].bandwidth.load(std::memory_order_relaxed);
        const bool hasExplicitBw = (bw > 0.0 && bw < 0.95 * hostFs);

        if (hasExplicitBw) {
            const double occ = bw / hostFs;
            if (occ > 0.35) {
                stages = 2;
            } else if (occ > 0.18) {
                stages = 1;
            } else {
                stages = 0;
            }
        } else {
            if (hostFs <= 1250000.0) {
                stages = 2;
            } else if (hostFs <= 2500000.0) {
                stages = 1;
            } else {
                stages = 0;
            }
        }
    }

    while (stages > 0 && (hostFs * static_cast<double>(1u << stages)) >= dacFs) {
        --stages;
    }
    return stages;
}

SoapySDR::ArgInfoList SoapyFL2K::getSettingInfo(void) const
{
    SoapySDR::ArgInfoList infos;

    SoapySDR::ArgInfo dacArg;
    dacArg.key = "dac_rate";
    dacArg.value = std::to_string(static_cast<uint64_t>(_dacTargetRate.load()));
    dacArg.name = "Physical DAC Clock (Hz)";
    dacArg.description = "Preferred FL2000 physical DAC sample rate (10 - 185 MS/s)";
    dacArg.type = SoapySDR::ArgInfo::INT;
    dacArg.units = "Hz";
    dacArg.range = SoapySDR::Range(10000000.0, MAX_DAC_RATE_HZ, 1000000.0);
    infos.push_back(dacArg);

    if (_numTxChannels == 1) {
        SoapySDR::ArgInfo autoDacArg;
        autoDacArg.key = "auto_dac_rate";
        autoDacArg.value = _autoDacRate.load() ? "true" : "false";
        autoDacArg.name = "Auto-Optimize DAC Clock";
        autoDacArg.description = "Automatically shift FL2000 PLL clock (120-158 MS/s) to avoid sinc nulls up to 1.8 GHz";
        autoDacArg.type = SoapySDR::ArgInfo::BOOL;
        infos.push_back(autoDacArg);
    }

    SoapySDR::ArgInfo interpArg;
    interpArg.key = "interp_mode";
    interpArg.value = interpModeToString(_interpMode.load(std::memory_order_relaxed));
    interpArg.name = "Resampler Filter Cascade";
    interpArg.description = "Baseband anti-imaging Half-Band (x2/x4) + AVX2 Linear DUC mode";
    interpArg.type = SoapySDR::ArgInfo::STRING;
    interpArg.options = { "auto", "fast", "wideband_2x", "wideband_4x" };
    interpArg.optionNames = {
        "Auto (Adapt x1/x2/x4)",
        "Fast (Linear AVX2 only)",
        "Wideband 2x (HB 2x + Linear)",
        "Wideband 4x (HB 4x + Linear)"
    };
    infos.push_back(interpArg);

    SoapySDR::ArgInfo quantArg;
    quantArg.key = "quant_mode";
    quantArg.value = quantModeToString(_quantMode.load(std::memory_order_relaxed));
    quantArg.name = "8-Bit DAC Quantizer";
    quantArg.description = "TPDF dither or adaptive NCO-tracked noise shaping to boost in-band SNR/SFDR";
    quantArg.type = SoapySDR::ArgInfo::STRING;
    quantArg.options = { "trunc", "tpdf", "noise_shaping" };
    quantArg.optionNames = {
        "Truncate (Fast raw 8-bit)",
        "TPDF Dither (AVX2 spur-free floor)",
        "Adaptive Noise Shaping (Max in-band SNR)"
    };
    infos.push_back(quantArg);

    SoapySDR::ArgInfo softClipArg;
    softClipArg.key = "soft_clip";
    softClipArg.value = _softClipEnabled.load(std::memory_order_relaxed) ? "true" : "false";
    softClipArg.name = "Soft Clipper";
    softClipArg.description = "Smooth high-PAPR peaks before 8-bit quantization to reduce splatter";
    softClipArg.type = SoapySDR::ArgInfo::BOOL;
    infos.push_back(softClipArg);

    SoapySDR::ArgInfo driveArg;
    driveArg.key = "rf_drive_db";
    driveArg.value = std::to_string(_rfDriveDb.load(std::memory_order_relaxed));
    driveArg.name = "RF Drive Boost (dB)";
    driveArg.description = "Additional pre-quantization drive in dB (0.0 - 12.0 dB) for variable-envelope modes";
    driveArg.type = SoapySDR::ArgInfo::FLOAT;
    driveArg.units = "dB";
    driveArg.range = SoapySDR::Range(0.0, 12.0, 0.5);
    infos.push_back(driveArg);

    SoapySDR::ArgInfo testSigArg;
    testSigArg.key = "test_signal";
    testSigArg.value = testSignalToString(_testSignalMode.load(std::memory_order_relaxed));
    testSigArg.name = "RF Test Signal Generator";
    testSigArg.description = "Override host TX stream with an internal calibration carrier or single/two-tone signal";
    testSigArg.type = SoapySDR::ArgInfo::STRING;
    testSigArg.options = { "off", "carrier", "single_tone", "two_tone" };
    testSigArg.optionNames = {
        "Off (Normal Host Stream)",
        "CW Carrier (LO Center)",
        "Single Tone (LO + Tone Offset)",
        "Two-Tone IMD (+1.2 kHz Spacing)"
    };
    infos.push_back(testSigArg);

    SoapySDR::ArgInfo testHzArg;
    testHzArg.key = "test_tone_hz";
    testHzArg.value = std::to_string(_testToneHz.load(std::memory_order_relaxed));
    testHzArg.name = "Test Tone Offset (Hz)";
    testHzArg.description = "Baseband frequency offset for Single/Two-Tone test modes (-200 to +200 kHz; negative = LSB)";
    testHzArg.type = SoapySDR::ArgInfo::FLOAT;
    testHzArg.units = "Hz";
    testHzArg.range = SoapySDR::Range(-200000.0, 200000.0, 100.0);
    infos.push_back(testHzArg);

    if (_numTxChannels == 1 && (_basePin == 1 || _basePin == 2)) {
        SoapySDR::ArgInfo modeArg;
        modeArg.key = "vga_mode";
        modeArg.value = _forceDualIq.load() ? "dual_iq" : "auto";
        modeArg.name = "VGA Output Mapping";
        modeArg.description = "Direct-RF on single pin (auto) or quadrature baseband I/Q pair (dual_iq)";
        modeArg.type = SoapySDR::ArgInfo::STRING;
        modeArg.options = { "auto", "dual_iq" };
        infos.push_back(modeArg);
    }

    SoapySDR::ArgInfo nyqArg;
    nyqArg.key = "nyquist_conjugate";
    nyqArg.value = _autoNyquistConjugate.load() ? "true" : "false";
    nyqArg.name = "Even Nyquist Q-Inversion";
    nyqArg.description = "Automatically conjugate Q in even Nyquist zones";
    nyqArg.type = SoapySDR::ArgInfo::BOOL;
    infos.push_back(nyqArg);

    return infos;
}

void SoapyFL2K::writeSetting(const std::string& key, const std::string& value)
{
    std::lock_guard<std::mutex> writeLock(_writeMutex);
    _hasRuntimeSettings.store(true, std::memory_order_release);

    if (key == "dac_rate") {
        const double dr = std::strtod(value.c_str(), nullptr);
        if (dr >= 1e6) {
            const double clamped = std::max(10000000.0, std::min(MAX_DAC_RATE_HZ, dr));
            _dacTargetRate.store(clamped);
            if (!_autoDacRate.load() && _hostSampleRate.load() <= MAX_DUC_HOST_RATE_HZ && _core) {
                _core->requestDacRate(static_cast<uint32_t>(clamped), _claimedPinMask.load());
            } else if (_autoDacRate.load()) {
                maybeApplyAutoDacRate(_chan[0].centerFreq.load());
            }
            for (size_t ch = 0; ch < _numTxChannels; ++ch) {
                updateChannelNco(ch);
            }
        }
    } else if (key == "auto_dac_rate") {
        const bool en = parseBoolSetting(value);
        _autoDacRate.store(_numTxChannels == 1 && !_forceDualIq.load() && en);
        if (_autoDacRate.load()) {
            maybeApplyAutoDacRate(_chan[0].centerFreq.load());
        } else if (_hostSampleRate.load() <= MAX_DUC_HOST_RATE_HZ && _core) {
            _core->requestDacRate(static_cast<uint32_t>(_dacTargetRate.load()), _claimedPinMask.load());
        }
        for (size_t ch = 0; ch < _numTxChannels; ++ch) {
            updateChannelNco(ch);
        }
    } else if (key == "interp_mode") {
        InterpMode imode = InterpMode::Auto;
        if (value == "fast")
            imode = InterpMode::Fast;
        else if (value == "wideband_2x" || value == "wideband")
            imode = InterpMode::Wideband2x;
        else if (value == "wideband_4x")
            imode = InterpMode::Wideband4x;
        _interpMode.store(static_cast<int>(imode));
    } else if (key == "vga_mode" && _numTxChannels == 1 && (_basePin == 1 || _basePin == 2)) {
        const bool dual = (value == "dual_iq");
        _forceDualIq.store(dual);
        if (dual)
            _autoDacRate.store(false);
        updateChannelNco(0);
    } else if (key == "nyquist_conjugate") {
        _autoNyquistConjugate.store(parseBoolSetting(value));
        for (size_t ch = 0; ch < _numTxChannels; ++ch) {
            updateChannelNco(ch);
        }
    } else if (key == "quant_mode") {
        _quantMode.store(static_cast<int>(parseQuantMode(value)), std::memory_order_relaxed);
        for (size_t ch = 0; ch < MAX_TX_CHANNELS; ++ch) {
            _chan[ch].quantState.err1I = 0;
            _chan[ch].quantState.err2I = 0;
            _chan[ch].quantState.err1Q = 0;
            _chan[ch].quantState.err2Q = 0;
        }
    } else if (key == "soft_clip") {
        _softClipEnabled.store(parseBoolSetting(value), std::memory_order_release);
    } else if (key == "rf_drive_db") {
        const double d = std::strtod(value.c_str(), nullptr);
        if (std::isfinite(d)) {
            _rfDriveDb.store(std::max(0.0, std::min(12.0, d)), std::memory_order_release);
        }
    } else if (key == "test_signal") {
        const int newMode = parseTestSignalMode(value);
        if (newMode != _testSignalMode.exchange(newMode, std::memory_order_acq_rel)) {
            _testPhase1 = 0;
            _testPhase2 = 0;
        }
    } else if (key == "test_tone_hz") {
        const double f = std::strtod(value.c_str(), nullptr);
        if (std::isfinite(f)) {
            _testToneHz.store(std::max(-200000.0, std::min(200000.0, f)), std::memory_order_release);
        }
    }
}

std::string SoapyFL2K::readSetting(const std::string& key) const
{
    if (key == "dac_rate") {
        return std::to_string(static_cast<uint64_t>(_dacTargetRate.load()));
    }
    if (key == "auto_dac_rate") {
        return _autoDacRate.load() ? "true" : "false";
    }
    if (key == "interp_mode") {
        return interpModeToString(_interpMode.load(std::memory_order_relaxed));
    }
    if (key == "vga_mode") {
        return _forceDualIq.load() ? "dual_iq" : "auto";
    }
    if (key == "nyquist_conjugate") {
        return _autoNyquistConjugate.load() ? "true" : "false";
    }
    if (key == "quant_mode") {
        return quantModeToString(_quantMode.load(std::memory_order_relaxed));
    }
    if (key == "soft_clip") {
        return _softClipEnabled.load(std::memory_order_relaxed) ? "true" : "false";
    }
    if (key == "rf_drive_db") {
        return std::to_string(_rfDriveDb.load(std::memory_order_relaxed));
    }
    if (key == "test_signal") {
        return testSignalToString(_testSignalMode.load(std::memory_order_relaxed));
    }
    if (key == "test_tone_hz") {
        return std::to_string(_testToneHz.load(std::memory_order_relaxed));
    }
    return "";
}

// Sensors API (Global Device & Per-Channel TX Telemetry)

std::vector<std::string> SoapyFL2K::listSensors(void) const
{
    return {
        "dac_clock_mhz",
        "dac_effective_mhz",
        "usb_callbacks",
        "usb_underflows",
        "device_health"
    };
}

SoapySDR::ArgInfo SoapyFL2K::getSensorInfo(const std::string& key) const
{
    SoapySDR::ArgInfo info;
    info.key = key;

    if (key == "dac_clock_mhz") {
        info.name = "Physical DAC Clock";
        info.description = "Actual FL2000 PLL sampling frequency";
        info.units = "MHz";
        info.type = SoapySDR::ArgInfo::FLOAT;
    } else if (key == "dac_effective_mhz") {
        info.name = "Effective PPM-Corrected DAC Clock";
        info.description = "Effective DAC clock after applying LO PPM frequency correction";
        info.units = "MHz";
        info.type = SoapySDR::ArgInfo::FLOAT;
    } else if (key == "usb_callbacks") {
        info.name = "USB DMA Callbacks";
        info.description = "Cumulative count of completed libosmo-fl2k USB bulk callbacks";
        info.type = SoapySDR::ArgInfo::INT;
    } else if (key == "usb_underflows") {
        info.name = "USB Ring Underflows";
        info.description = "Cumulative count of TX ring-buffer underflows across active pins";
        info.type = SoapySDR::ArgInfo::INT;
    } else if (key == "device_health") {
        info.name = "USB Device Health";
        info.description = "True when FL2000 USB bulk streaming engine has no hardware errors";
        info.type = SoapySDR::ArgInfo::BOOL;
    }

    info.value = readSensor(key);
    return info;
}

std::string SoapyFL2K::readSensor(const std::string& key) const
{
    char buf[64];

    if (key == "dac_clock_mhz") {
        const double mhz = _core ? (_core->getActualDacRate() / 1e6) : (_dacTargetRate.load() / 1e6);
        std::snprintf(buf, sizeof(buf), "%.6f", mhz);
        return buf;
    }
    if (key == "dac_effective_mhz") {
        const double mhz = _core ? (_core->getEffectiveDacRate() / 1e6) : (_dacTargetRate.load() / 1e6);
        std::snprintf(buf, sizeof(buf), "%.6f", mhz);
        return buf;
    }
    if (key == "usb_callbacks") {
        const uint64_t cb = _core ? _core->callbackCount() : 0ULL;
        return std::to_string(cb);
    }
    if (key == "usb_underflows") {
        const uint64_t uf = _core ? _core->totalUnderflows() : 0ULL;
        return std::to_string(uf);
    }
    if (key == "device_health") {
        const bool healthy = (_core != nullptr) && !_core->hasDeviceError();
        return healthy ? "true" : "false";
    }
    return "";
}

std::vector<std::string> SoapyFL2K::listSensors(const int direction, const size_t channel) const
{
    if (direction == SOAPY_SDR_TX && channel < _numTxChannels) {
        return {
            "nyquist_zone",
            "nco_alias_mhz",
            "sinc_loss_db",
            "spectral_inversion"
        };
    }
    return { };
}

SoapySDR::ArgInfo SoapyFL2K::getSensorInfo(const int direction, const size_t channel, const std::string& key) const
{
    SoapySDR::ArgInfo info;
    info.key = key;

    if (direction != SOAPY_SDR_TX || channel >= _numTxChannels) {
        return info;
    }

    if (key == "nyquist_zone") {
        info.name = "Active Nyquist Zone";
        info.description = "Nyquist zone index (1 = fundamental DC..fs/2, >=2 = harmonic alias)";
        info.type = SoapySDR::ArgInfo::INT;
    } else if (key == "nco_alias_mhz") {
        info.name = "Folded NCO Carrier";
        info.description = "Synthesized 1st-Nyquist digital NCO carrier frequency";
        info.units = "MHz";
        info.type = SoapySDR::ArgInfo::FLOAT;
    } else if (key == "sinc_loss_db") {
        info.name = "ZOH Sinc Roll-Off";
        info.description = "Zero-order-hold DAC sinc envelope attenuation at target RF frequency";
        info.units = "dB";
        info.type = SoapySDR::ArgInfo::FLOAT;
    } else if (key == "spectral_inversion") {
        info.name = "Even-Zone Q Conjugation";
        info.description = "True when Q branch is conjugated to compensate even Nyquist zone inversion";
        info.type = SoapySDR::ArgInfo::BOOL;
    }

    info.value = readSensor(direction, channel, key);
    return info;
}

std::string SoapyFL2K::readSensor(const int direction, const size_t channel, const std::string& key) const
{
    if (direction != SOAPY_SDR_TX || channel >= _numTxChannels) {
        return "";
    }

    char buf[64];

    if (key == "nyquist_zone") {
        return std::to_string(_chan[channel].nyquistZone.load(std::memory_order_relaxed));
    }
    if (key == "nco_alias_mhz") {
        const double fs = _core ? _core->getEffectiveDacRate() : _dacTargetRate.load();
        const uint32_t step = _chan[channel].ncoStep.load(std::memory_order_relaxed);
        const double aliasMhz = ((static_cast<double>(step) / 4294967296.0) * fs) / 1e6;
        std::snprintf(buf, sizeof(buf), "%.6f", aliasMhz);
        return buf;
    }
    if (key == "sinc_loss_db") {
        std::snprintf(buf, sizeof(buf), "%.2f", _chan[channel].sincLossDb.load(std::memory_order_relaxed));
        return buf;
    }
    if (key == "spectral_inversion") {
        return _chan[channel].invertQ.load(std::memory_order_relaxed) ? "true" : "false";
    }
    return "";
}
