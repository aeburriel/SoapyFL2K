// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * SoapyFL2K - SoapySDR driver module for Fresco Logic FL2000 USB 3.0 DACs
 * Copyright (C) 2026 Antonio Eugenio Burriel <aeburriel@gmail.com>
 */

#include "NcoSimd.hpp"
#include "SoapyFL2K.hpp"
#include <SoapySDR/Errors.hpp>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <thread>

namespace {

constexpr size_t kCs16ChunkElems = 65536;

inline int32_t combineGainAndSincQ8(int32_t gainQ8, int32_t sincCompQ8) noexcept
{
    // Cap effective Q8 scale at 256 (48.0 dB full-scale) to prevent int16 SIMD wrap-around
    const int64_t combined = (static_cast<int64_t>(gainQ8) * static_cast<int64_t>(sincCompQ8)) >> 8;
    return static_cast<int32_t>(std::max<int64_t>(1LL, std::min<int64_t>(256LL, combined)));
}

#if defined(__AVX2__)
__attribute__((target("avx2"))) inline void convertCs16ToCf32Avx2(const int16_t* __restrict src, float* __restrict dst, size_t numIqElems) noexcept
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
#endif

inline void convertCs16ToCf32(const int16_t* __restrict src, float* __restrict dst, size_t numIqElems) noexcept
{
#if defined(__AVX2__)
    if (fl2k_dsp::cpuHasAvx2()) {
        convertCs16ToCf32Avx2(src, dst, numIqElems);
        return;
    }
#endif
    const size_t totalScalars = numIqElems * 2;
    for (size_t i = 0; i < totalScalars; ++i) {
        dst[i] = static_cast<float>(src[i]) * (1.0f / 32768.0f);
    }
}

} // namespace

std::vector<std::string> SoapyFL2K::getStreamFormats(const int direction, const size_t) const
{
    if (direction == SOAPY_SDR_TX) {
        return { SOAPY_SDR_CS8, SOAPY_SDR_CS16, SOAPY_SDR_CF32, SOAPY_SDR_S8, SOAPY_SDR_F32 };
    }
    return { SOAPY_SDR_CS8, SOAPY_SDR_CS16, SOAPY_SDR_CF32 };
}

std::string SoapyFL2K::getNativeStreamFormat(const int, const size_t, double& fullScale) const
{
    // CS8 with fullScale == 128.0 enables SDRangel's native 8-bit integer path (cb=0)
    fullScale = 128.0;
    return SOAPY_SDR_CS8;
}

SoapySDR::ArgInfoList SoapyFL2K::getStreamArgsInfo(const int direction, const size_t) const
{
    SoapySDR::ArgInfoList infos;
    if (direction != SOAPY_SDR_TX)
        return infos;

    SoapySDR::ArgInfo dacArg;
    dacArg.key = "dac_rate";
    dacArg.value = "150000000";
    dacArg.name = "Physical DAC Sample Rate (Hz)";
    dacArg.description = "Shared FL2000 hardware clock used when input sample rate is up to 20 MS/s";
    dacArg.type = SoapySDR::ArgInfo::FLOAT;
    infos.push_back(dacArg);

    if (_numTxChannels == 1) {
        SoapySDR::ArgInfo autoDacArg;
        autoDacArg.key = "auto_dac_rate";
        autoDacArg.value = "false";
        autoDacArg.name = "Auto-Optimize DAC Clock for UHF/VHF";
        autoDacArg.description = "Automatically adjust PLL DAC clock (128-165 MS/s) when single-channel active to avoid Nyquist nulls up to 1.8 GHz";
        autoDacArg.type = SoapySDR::ArgInfo::BOOL;
        infos.push_back(autoDacArg);
    }

    SoapySDR::ArgInfo interpArg;
    interpArg.key = "interp_mode";
    interpArg.value = "auto";
    interpArg.name = "Resampler Filter Cascade";
    interpArg.description = "Hybrid polyphase Half-Band (x2/x4) + AVX2 Linear DUC mode (auto adapts to Bandwidth / SampleRate)";
    interpArg.type = SoapySDR::ArgInfo::STRING;
    interpArg.options = { "auto", "fast", "wideband_2x", "wideband_4x" };
    interpArg.optionNames = {
        "Auto (Adapt x1/x2/x4 by Bandwidth & SR)",
        "Fast (Linear Fast-Path AVX2 only)",
        "Wideband 2x (Half-Band 2x + Linear AVX2)",
        "Wideband 4x (Half-Band 4x Cascade + Linear AVX2)"
    };
    infos.push_back(interpArg);

    if (_numTxChannels == 1 && (_basePin == 1 || _basePin == 2)) {
        SoapySDR::ArgInfo modeArg;
        modeArg.key = "vga_mode";
        modeArg.value = "auto";
        modeArg.name = "VGA Output Mapping Mode";
        modeArg.description = (_basePin == 1)
            ? "auto (Direct-RF on Green) or dual_iq (baseband I->Green, Q->Blue)"
            : "auto (Direct-RF on Blue) or dual_iq (baseband I->Blue, Q->Green)";
        modeArg.type = SoapySDR::ArgInfo::STRING;
        modeArg.options = { "auto", "dual_iq" };
        infos.push_back(modeArg);
    }

    SoapySDR::ArgInfo nyqArg;
    nyqArg.key = "nyquist_conjugate";
    nyqArg.value = "true";
    nyqArg.name = "Even Nyquist Zone Spectral Inversion Compensation";
    nyqArg.description = "Automatically conjugate Q in even Nyquist zones to preserve sideband orientation";
    nyqArg.type = SoapySDR::ArgInfo::BOOL;
    infos.push_back(nyqArg);
    return infos;
}

SoapySDR::Stream* SoapyFL2K::setupStream(
    const int direction,
    const std::string& format,
    const std::vector<size_t>& channels,
    const SoapySDR::Kwargs& args)
{
    if (direction == SOAPY_SDR_RX) {
        std::lock_guard<std::mutex> lock(_instMutex);
        if (format != SOAPY_SDR_CS8 && format != SOAPY_SDR_CS16 && format != SOAPY_SDR_CF32) {
            throw std::runtime_error("SoapyFL2K dummy RX: unsupported format: " + format);
        }
        _rxBytesPerElem = SoapySDR::formatToSize(format);
        return reinterpret_cast<SoapySDR::Stream*>(&_rxStreamTag);
    }

    // If an active stream already exists on this instance, deactivate it cleanly before reconfiguring
    if (_streamActive.load()) {
        deactivateStream(reinterpret_cast<SoapySDR::Stream*>(&_txStreamTag), 0, 0);
    }

    std::lock_guard<std::mutex> lock(_instMutex);

    const bool isComplex = (format == SOAPY_SDR_CS8 || format == SOAPY_SDR_CS16 || format == SOAPY_SDR_CF32);
    const bool isReal = (format == SOAPY_SDR_S8 || format == SOAPY_SDR_F32);
    if (!isComplex && !isReal) {
        throw std::runtime_error("SoapyFL2K: unsupported TX stream format: " + format);
    }

    std::vector<size_t> chans = channels.empty() ? std::vector<size_t> { 0 } : channels;
    if (chans.size() > _numTxChannels) {
        throw std::runtime_error("SoapyFL2K: requested channel count exceeds exposed TX channels");
    }

    bool seen[MAX_TX_CHANNELS] = { false, false, false };
    for (size_t ch : chans) {
        if (ch >= _numTxChannels || seen[ch]) {
            throw std::runtime_error("SoapyFL2K: invalid or duplicate TX channel index");
        }
        seen[ch] = true;
    }

    _forceDualIq = (args.count("vga_mode") && args.at("vga_mode") == "dual_iq");
    if (_forceDualIq && (!isComplex || _numTxChannels != 1 || (_basePin != 1 && _basePin != 2) || chans.size() != 1 || chans[0] != 0)) {
        throw std::runtime_error("SoapyFL2K: vga_mode=dual_iq is only supported on virtual channels VGA_G (vchan=1) or VGA_B (vchan=2)");
    }

    _autoNyquistConjugate = !(args.count("nyquist_conjugate") && args.at("nyquist_conjugate") == "false");

    if (args.count("dac_rate")) {
        const double dr = std::stod(args.at("dac_rate"));
        _dacTargetRate.store(std::max(10000000.0, std::min(MAX_DAC_RATE_HZ, dr)));
    }

    const bool explicitAutoDac = (args.count("auto_dac_rate") && args.at("auto_dac_rate") == "true");
    _autoDacRate.store(_numTxChannels == 1 && !_forceDualIq && explicitAutoDac);

    InterpMode imode = InterpMode::Auto;
    if (args.count("interp_mode")) {
        const std::string& m = args.at("interp_mode");
        if (m == "fast") {
            imode = InterpMode::Fast;
        } else if (m == "wideband_2x" || m == "wideband") {
            imode = InterpMode::Wideband2x;
        } else if (m == "wideband_4x") {
            imode = InterpMode::Wideband4x;
        }
    }
    _interpMode.store(static_cast<int>(imode));

    if (format == SOAPY_SDR_CS16) {
        for (size_t ch = 0; ch < MAX_TX_CHANNELS; ++ch) {
            _cs16ToCf32Buf[ch].assign(kCs16ChunkElems * 2, 0.0f);
        }
    }

    if (_hostSampleRate.load() <= MAX_DUC_HOST_RATE_HZ) {
        if (_autoDacRate.load() && _chan[0].centerFreq.load() > 0.0) {
            maybeApplyAutoDacRate(_chan[0].centerFreq.load());
        } else {
            _core->requestDacRate(static_cast<uint32_t>(_dacTargetRate.load()));
        }
    }

    for (size_t ch = 0; ch < MAX_TX_CHANNELS; ++ch) {
        _chan[ch].ncoPhase = 0;
        _chan[ch].interpPosQ32 = 0;
        _chan[ch].prevI = 0;
        _chan[ch].prevQ = 0;
        _chan[ch].hb1HistI.fill(0);
        _chan[ch].hb1HistQ.fill(0);
        _chan[ch].hb2HistI.fill(0);
        _chan[ch].hb2HistQ.fill(0);
        _chan[ch].activeHbStages = 0;
        updateChannelNco(ch);
    }

    _streamFormat = format;
    _isComplexFormat = isComplex;
    _activeChannels = chans;
    _streamSetup = true;

    return reinterpret_cast<SoapySDR::Stream*>(&_txStreamTag);
}

void SoapyFL2K::closeStream(SoapySDR::Stream* stream)
{
    if (stream == reinterpret_cast<SoapySDR::Stream*>(&_rxStreamTag)) {
        _rxStreamActive.store(false);
        return;
    }

    deactivateStream(stream, 0, 0);
    std::lock_guard<std::mutex> lock(_instMutex);
    _streamSetup = false;
}

size_t SoapyFL2K::getStreamMTU(SoapySDR::Stream*) const
{
    // Exact divisor of FL2K_BUF_LEN (80 * 16384 = 1,310,720)
    return 16384;
}

int SoapyFL2K::activateStream(SoapySDR::Stream* stream, const int, const long long, const size_t)
{
    if (stream == reinterpret_cast<SoapySDR::Stream*>(&_rxStreamTag)) {
        _rxStreamActive.store(true);
        return 0;
    }

    std::lock_guard<std::mutex> writeLock(_writeMutex);
    std::lock_guard<std::mutex> lock(_instMutex);
    if (_streamActive.load())
        return 0;

    for (auto& c : _chan) {
        c.ncoPhase = 0;
        c.interpPosQ32 = 0;
        c.prevI = 0;
        c.prevQ = 0;
    }
    _curSlot = { -1, -1, -1 };
    _writeOffset = 0;

    // Freeze pin topology and host sample rate for the lifetime of this active stream
    // to prevent mid-buffer PATH A/B switches and hot-reconfiguration race crashes
    _streamDualIq = _isComplexFormat && _numTxChannels == 1 && (_basePin == 1 || _basePin == 2) && _activeChannels.size() == 1 && _activeChannels[0] == 0 && _forceDualIq;
    _streamSelectedPin = _selectedPin.load();
    _streamHostSampleRate = std::max(250000.0, _hostSampleRate.load());

    uint8_t mask = 0;
    if (_streamDualIq) {
        mask = (1u << 1) | (1u << 2); // Green + Blue (I/Q pair)
    } else if (_numTxChannels == 1 && _streamSelectedPin == 3) {
        mask = 0x07;
    } else if (_numTxChannels == 1) {
        const size_t pin = (_streamSelectedPin >= 0 && _streamSelectedPin < 3)
            ? static_cast<size_t>(_streamSelectedPin)
            : _basePin;
        mask = static_cast<uint8_t>(1u << pin);
    } else {
        for (size_t ch : _activeChannels) {
            mask |= static_cast<uint8_t>(1u << std::min<size_t>(2, ch));
        }
    }

    const bool canAutoClock = _autoDacRate.load() && _numTxChannels == 1 && (_core->activePinMask() == 0);
    const uint32_t hwTarget = (_streamHostSampleRate > MAX_DUC_HOST_RATE_HZ)
        ? static_cast<uint32_t>(_streamHostSampleRate)
        : (canAutoClock
                  ? computeOptimalDacRate(_chan[0].centerFreq.load(), _dacTargetRate.load())
                  : static_cast<uint32_t>(_dacTargetRate.load()));
    _core->requestDacRate(hwTarget, mask);

    if (_core->startPins(mask) < 0) {
        return SOAPY_SDR_STREAM_ERROR;
    }

    for (size_t ch = 0; ch < MAX_TX_CHANNELS; ++ch) {
        _chan[ch].ncoPhase = 0;
        _chan[ch].interpPosQ32 = 0;
        _chan[ch].prevI = 0;
        _chan[ch].prevQ = 0;
        _chan[ch].hb1HistI.fill(0);
        _chan[ch].hb1HistQ.fill(0);
        _chan[ch].hb2HistI.fill(0);
        _chan[ch].hb2HistQ.fill(0);
        _chan[ch].activeHbStages = 0;
        updateChannelNco(ch);
    }

    _claimedPinMask.store(mask, std::memory_order_release);
    _streamActive.store(true, std::memory_order_release);
    return 0;
}

int SoapyFL2K::deactivateStream(SoapySDR::Stream* stream, const int, const long long)
{
    if (stream == reinterpret_cast<SoapySDR::Stream*>(&_rxStreamTag)) {
        _rxStreamActive.store(false);
        return 0;
    }

    if (!_streamActive.exchange(false, std::memory_order_acq_rel))
        return 0;

    // Unblock any in-progress acquirePinBuffer() call before acquiring _writeMutex
    _core->cancelPinWaits(_claimedPinMask.load(std::memory_order_acquire));

    std::lock_guard<std::mutex> writeLock(_writeMutex);
    std::lock_guard<std::mutex> lock(_instMutex);

    const bool flushPartial = (_writeOffset > 0 && _writeOffset < FL2K_BUF_LEN && !_core->hasDeviceError());
    for (size_t p = 0; p < MAX_TX_CHANNELS; ++p) {
        if (_curSlot[p] >= 0) {
            if (flushPartial) {
                int8_t* buf = _core->pinBufferPtr(p, _curSlot[p]);
                if (buf != nullptr) {
                    std::memset(buf + _writeOffset, 0, FL2K_BUF_LEN - _writeOffset);
                    _core->commitPinBuffer(p, _curSlot[p]);
                } else {
                    _core->returnUnusedPinBuffer(p, _curSlot[p]);
                }
            } else {
                _core->returnUnusedPinBuffer(p, _curSlot[p]);
            }
            _curSlot[p] = -1;
        }
    }
    _writeOffset = 0;

    const uint8_t mask = _claimedPinMask.exchange(0, std::memory_order_acq_rel);
    if (mask != 0) {
        _core->stopPins(mask);
    }
    return 0;
}

int SoapyFL2K::readStream(
    SoapySDR::Stream* stream,
    void* const* buffs,
    const size_t numElems,
    int& flags,
    long long& timeNs,
    const long timeoutUs)
{
    if (stream != reinterpret_cast<SoapySDR::Stream*>(&_rxStreamTag) || !_rxStreamActive.load()) {
        return SOAPY_SDR_STREAM_ERROR;
    }
    flags = 0;
    timeNs = 0;
    if (numElems == 0)
        return 0;

    const double rate = std::max(1000.0, _rxSampleRate.load());
    const auto waitUs = std::min<long>(
        timeoutUs,
        static_cast<long>((static_cast<double>(numElems) * 1000000.0) / rate));
    if (waitUs > 0) {
        std::this_thread::sleep_for(std::chrono::microseconds(waitUs));
    }

    if (buffs != nullptr && buffs[0] != nullptr) {
        std::memset(buffs[0], 0, numElems * _rxBytesPerElem);
    }
    return static_cast<int>(numElems);
}

int SoapyFL2K::writeStream(
    SoapySDR::Stream* stream,
    const void* const* buffs,
    const size_t numElems,
    int&,
    const long long,
    const long timeoutUs)
{
    static constexpr size_t MAX_WRITE_ELEMS = 1u << 22; // 4,194,304 samples max per call

    if (buffs == nullptr || numElems == 0)
        return 0;
    if (numElems > MAX_WRITE_ELEMS)
        return SOAPY_SDR_OVERFLOW;
    if (stream == reinterpret_cast<SoapySDR::Stream*>(&_rxStreamTag))
        return SOAPY_SDR_STREAM_ERROR;

    std::lock_guard<std::mutex> writeLock(_writeMutex);
    if (!_streamActive.load(std::memory_order_acquire))
        return SOAPY_SDR_STREAM_ERROR;
    if (_core->hasDeviceError())
        return SOAPY_SDR_CORRUPTION;

    const double hostFs = _streamHostSampleRate;
    const double dacFs = _core->getEffectiveDacRate();
    const bool isCS16 = (_streamFormat == SOAPY_SDR_CS16);
    const bool isCF32 = (_streamFormat == SOAPY_SDR_CF32) || isCS16;
    const size_t workElems = isCS16 ? std::min<size_t>(numElems, kCs16ChunkElems) : numElems;

    const void* localBuffs[MAX_TX_CHANNELS] = { nullptr, nullptr, nullptr };
    const void* const* activeBuffs = buffs;
    if (isCS16) {
        const size_t nBufs = std::min<size_t>(_activeChannels.size(), MAX_TX_CHANNELS);
        for (size_t bIdx = 0; bIdx < nBufs; ++bIdx) {
            if (buffs[bIdx] != nullptr) {
                if (_cs16ToCf32Buf[bIdx].size() < workElems * 2) {
                    _cs16ToCf32Buf[bIdx].resize(workElems * 2);
                }
                float* dst = _cs16ToCf32Buf[bIdx].data();
                convertCs16ToCf32(static_cast<const int16_t*>(buffs[bIdx]), dst, workElems);
                localBuffs[bIdx] = dst;
            }
        }
        activeBuffs = localBuffs;
    }

    const bool useDualIq = _streamDualIq;
    const size_t dualPinI = (_basePin == 2) ? 2 : 1;
    const size_t dualPinQ = (_basePin == 2) ? 1 : 2;
    const int frozenSelPin = _streamSelectedPin;
    auto frozenMapPin = [&](size_t logicalCh) noexcept -> size_t {
        if (_numTxChannels == 1) {
            return (frozenSelPin >= 0 && frozenSelPin < 3) ? static_cast<size_t>(frozenSelPin) : _basePin;
        }
        return std::min<size_t>(2, logicalCh);
    };

    const bool doUpsample = (hostFs <= MAX_DUC_HOST_RATE_HZ) && _isComplexFormat;

    const long minHwTimeoutUs = static_cast<long>((4.0 * static_cast<double>(FL2K_BUF_LEN) * 1000000.0) / dacFs) + 50000L;
    const long effectiveTimeoutUs = std::max(timeoutUs, minHwTimeoutUs);

    const uint8_t pinMask = _claimedPinMask.load();

    auto ensureSlots = [&]() -> int {
        for (size_t p = 0; p < MAX_TX_CHANNELS; ++p) {
            if (!(pinMask & (1u << p)))
                continue;
            if (_curSlot[p] >= 0)
                continue;

            int err = _core->acquirePinBuffer(p, _curSlot[p], effectiveTimeoutUs);
            if (err < 0) {
                if (err == -3) {
                    SoapySDR::logf(
                        SOAPY_SDR_ERROR,
                        "Timed out waiting for FL2000 USB callback on pin %zu (callbacks=%llu, DAC=%.2f MS/s)",
                        p, static_cast<unsigned long long>(_core->callbackCount()), dacFs / 1e6);
                    return SOAPY_SDR_TIMEOUT;
                }
                return (err == -2) ? SOAPY_SDR_CORRUPTION : SOAPY_SDR_STREAM_ERROR;
            }
        }
        return 0;
    };

    auto commitSlotsIfFull = [&]() {
        if (_writeOffset == FL2K_BUF_LEN) {
            for (size_t p = 0; p < MAX_TX_CHANNELS; ++p) {
                if ((pinMask & (1u << p)) && _curSlot[p] >= 0) {
                    _core->commitPinBuffer(p, _curSlot[p]);
                    _curSlot[p] = -1;
                }
            }
            _writeOffset = 0;
        }
    };

    // PATH A: Hybrid Half-Band (x1 / x2 / x4) + Fast-Path AVX2 Linear resampler for host rates <= 20 MS/s
    if (doUpsample) {
        if (hostFs <= 0.0 || dacFs <= 0.0)
            return static_cast<int>(workElems);

        const size_t leadCh = _activeChannels.empty() ? 0 : _activeChannels[0];

        struct PreparedInput {
            const void* ptr = nullptr;
            size_t count = 0;
            uint64_t stepQ32 = 1;
            fl2k_dsp::ResamplerInputFmt fmt = fl2k_dsp::ResamplerInputFmt::CF32;
        };
        std::array<PreparedInput, MAX_TX_CHANNELS> prep;

        // Check max stages needed across active channels to size reusable scratch buffers once
        uint32_t maxStages = 0;
        for (size_t bIdx = 0; bIdx < _activeChannels.size(); ++bIdx) {
            if (activeBuffs[bIdx] == nullptr)
                continue;
            const size_t ch = useDualIq ? 0 : _activeChannels[bIdx];
            maxStages = std::max(maxStages, selectHalfBandStages(ch, hostFs, dacFs));
        }

        if (maxStages >= 1) {
            const size_t need1 = _activeChannels.size() * (workElems * 4); // 2x samples * 2 (I,Q)
            if (_hbScratchStage1.size() < need1)
                _hbScratchStage1.resize(need1);
        }
        if (maxStages >= 2) {
            const size_t need2 = _activeChannels.size() * (workElems * 8); // 4x samples * 2 (I,Q)
            if (_hbScratchStage2.size() < need2)
                _hbScratchStage2.resize(need2);
        }

        const size_t numInputs = useDualIq ? 1 : _activeChannels.size();
        for (size_t bIdx = 0; bIdx < numInputs; ++bIdx) {
            if (activeBuffs[bIdx] == nullptr)
                continue;

            const size_t ch = useDualIq ? 0 : _activeChannels[bIdx];
            const uint32_t stages = selectHalfBandStages(ch, hostFs, dacFs);

            if (stages != _chan[ch].activeHbStages) {
                // Smooth on-the-fly transition when BW or interp_mode changes mid-stream
                _chan[ch].activeHbStages = stages;
                _chan[ch].interpPosQ32 = 0;
                _chan[ch].hb1HistI.fill(0);
                _chan[ch].hb1HistQ.fill(0);
                _chan[ch].hb2HistI.fill(0);
                _chan[ch].hb2HistQ.fill(0);
            }

            // Fold bounded sinc compensation into effective Q8 gain before Half-Band / linear stages
            const int32_t gainQ8 = combineGainAndSincQ8(
                _chan[ch].gainScaleQ8.load(std::memory_order_relaxed),
                _chan[ch].sincCompScaleQ8.load(std::memory_order_relaxed));

            if (stages == 0) {
                prep[ch].ptr = activeBuffs[bIdx];
                prep[ch].count = workElems;
                prep[ch].stepQ32 = std::max<uint64_t>(1ULL, static_cast<uint64_t>((hostFs / dacFs) * 4294967296.0));
                prep[ch].fmt = isCF32 ? fl2k_dsp::ResamplerInputFmt::CF32 : fl2k_dsp::ResamplerInputFmt::CS8;
            } else if (stages == 1) {
                int32_t* s1 = _hbScratchStage1.data() + (bIdx * workElems * 4);
                fl2k_dsp::upsampleHalfBand2xFromHost(
                    activeBuffs[bIdx], isCF32, workElems, gainQ8,
                    _chan[ch].hb1HistI, _chan[ch].hb1HistQ, s1);

                prep[ch].ptr = s1;
                prep[ch].count = workElems * 2;
                prep[ch].stepQ32 = std::max<uint64_t>(1ULL, static_cast<uint64_t>(((2.0 * hostFs) / dacFs) * 4294967296.0));
                prep[ch].fmt = fl2k_dsp::ResamplerInputFmt::PreScaledQ8;
            } else {
                int32_t* s1 = _hbScratchStage1.data() + (bIdx * workElems * 4);
                int32_t* s2 = _hbScratchStage2.data() + (bIdx * workElems * 8);
                fl2k_dsp::upsampleHalfBand2xFromHost(
                    activeBuffs[bIdx], isCF32, workElems, gainQ8,
                    _chan[ch].hb1HistI, _chan[ch].hb1HistQ, s1);
                fl2k_dsp::upsampleHalfBand2xFromQ8(
                    s1, workElems * 2,
                    _chan[ch].hb2HistI, _chan[ch].hb2HistQ, s2);

                prep[ch].ptr = s2;
                prep[ch].count = workElems * 4;
                prep[ch].stepQ32 = std::max<uint64_t>(1ULL, static_cast<uint64_t>(((4.0 * hostFs) / dacFs) * 4294967296.0));
                prep[ch].fmt = fl2k_dsp::ResamplerInputFmt::PreScaledQ8;
            }
        }

        while (true) {
            int err = ensureSlots();
            if (err < 0)
                return err;

            const size_t space = FL2K_BUF_LEN - _writeOffset;
            size_t outGenerated = 0;
            bool allInputDone = true;
            bool anyZeroOut = false;

            if (useDualIq && prep[0].ptr != nullptr) {
                int8_t* dstI = _core->pinBufferPtr(dualPinI, _curSlot[dualPinI]) + _writeOffset;
                int8_t* dstQ = _core->pinBufferPtr(dualPinQ, _curSlot[dualPinQ]) + _writeOffset;
                const int32_t gainQ8 = combineGainAndSincQ8(
                    _chan[0].gainScaleQ8.load(std::memory_order_relaxed),
                    _chan[0].sincCompScaleQ8.load(std::memory_order_relaxed));

                uint64_t posQ32 = _chan[0].interpPosQ32;
                int32_t pI = _chan[0].prevI;
                int32_t pQ = _chan[0].prevQ;
                bool iqDone = true;

                outGenerated = fl2k_dsp::mixLinearInterpDualIq(
                    prep[0].ptr, prep[0].fmt, prep[0].count, dstI, dstQ, space,
                    posQ32, prep[0].stepQ32, pI, pQ, gainQ8, iqDone);

                _chan[0].interpPosQ32 = posQ32;
                _chan[0].prevI = pI;
                _chan[0].prevQ = pQ;

                if (!iqDone)
                    allInputDone = false;
                if (outGenerated == 0)
                    anyZeroOut = true;
            } else {
                for (size_t bIdx = 0; bIdx < _activeChannels.size(); ++bIdx) {
                    const size_t logicalCh = _activeChannels[bIdx];
                    if (prep[logicalCh].ptr == nullptr)
                        continue;
                    const size_t targetPin = frozenMapPin(logicalCh);

                    int8_t* dst = _core->pinBufferPtr(targetPin, _curSlot[targetPin]) + _writeOffset;
                    const uint32_t ncoStep = _chan[logicalCh].ncoStep.load();
                    const int32_t gainQ8 = combineGainAndSincQ8(
                        _chan[logicalCh].gainScaleQ8.load(std::memory_order_relaxed),
                        _chan[logicalCh].sincCompScaleQ8.load(std::memory_order_relaxed));
                    const bool invQ = _chan[logicalCh].invertQ.load();

                    uint64_t posQ32 = _chan[logicalCh].interpPosQ32;
                    int32_t pI = _chan[logicalCh].prevI;
                    int32_t pQ = _chan[logicalCh].prevQ;
                    uint32_t phase = _chan[logicalCh].ncoPhase;
                    bool chDone = true;

                    const size_t gen = fl2k_dsp::mixLinearInterpNco(
                        prep[logicalCh].ptr, prep[logicalCh].fmt, prep[logicalCh].count,
                        dst, space, posQ32, prep[logicalCh].stepQ32,
                        pI, pQ, phase, ncoStep, gainQ8, invQ, chDone);

                    _chan[logicalCh].interpPosQ32 = posQ32;
                    _chan[logicalCh].prevI = pI;
                    _chan[logicalCh].prevQ = pQ;
                    _chan[logicalCh].ncoPhase = phase;

                    if (logicalCh == leadCh || outGenerated == 0) {
                        outGenerated = gen;
                    }
                    if (!chDone) {
                        allInputDone = false;
                    }
                    if (gen == 0) {
                        anyZeroOut = true;
                    }

                    if (_numTxChannels == 1 && frozenSelPin == 3 && gen > 0) {
                        std::memcpy(_core->pinBufferPtr(1, _curSlot[1]) + _writeOffset, dst, gen);
                        std::memcpy(_core->pinBufferPtr(2, _curSlot[2]) + _writeOffset, dst, gen);
                    }
                }
            }

            _writeOffset += outGenerated;
            commitSlotsIfFull();

            if (allInputDone || anyZeroOut)
                break;
        }

        return static_cast<int>(workElems);
    }

    // PATH B: Direct 1:1 native sample rate (> 20 MS/s when direct_sr=true)
    const bool isFloat = (_streamFormat == SOAPY_SDR_CF32 || _streamFormat == SOAPY_SDR_F32);
    size_t consumed = 0;

    while (consumed < workElems) {
        int err = ensureSlots();
        if (err < 0)
            return (consumed > 0) ? static_cast<int>(consumed) : err;

        const size_t space = FL2K_BUF_LEN - _writeOffset;
        const size_t chunk = std::min(space, workElems - consumed);

        if (useDualIq && activeBuffs[0] != nullptr) {
            int8_t* dstI = _core->pinBufferPtr(dualPinI, _curSlot[dualPinI]) + _writeOffset;
            int8_t* dstQ = _core->pinBufferPtr(dualPinQ, _curSlot[dualPinQ]) + _writeOffset;
            const int32_t gainQ8 = combineGainAndSincQ8(
                _chan[0].gainScaleQ8.load(std::memory_order_relaxed),
                _chan[0].sincCompScaleQ8.load(std::memory_order_relaxed));

            if (isFloat) {
                const float* in = static_cast<const float*>(activeBuffs[0]) + consumed * 2;
                const float scale = (127.0f * static_cast<float>(gainQ8)) / 256.0f;
                for (size_t i = 0; i < chunk; ++i) {
                    float fi = in[2 * i];
                    float fq = in[2 * i + 1];
                    if (!(fi == fi))
                        fi = 0.0f;
                    if (!(fq == fq))
                        fq = 0.0f;
                    dstI[i] = fl2k_dsp::clampS8(static_cast<int32_t>(std::max(-1.0f, std::min(1.0f, fi)) * scale));
                    dstQ[i] = fl2k_dsp::clampS8(static_cast<int32_t>(std::max(-1.0f, std::min(1.0f, fq)) * scale));
                }
            } else {
                const int8_t* in = static_cast<const int8_t*>(activeBuffs[0]) + consumed * 2;
                for (size_t i = 0; i < chunk; ++i) {
                    dstI[i] = fl2k_dsp::clampS8((static_cast<int32_t>(in[2 * i]) * gainQ8) >> 8);
                    dstQ[i] = fl2k_dsp::clampS8((static_cast<int32_t>(in[2 * i + 1]) * gainQ8) >> 8);
                }
            }
        } else {
            for (size_t bIdx = 0; bIdx < _activeChannels.size(); ++bIdx) {
                if (activeBuffs[bIdx] == nullptr)
                    continue;
                const size_t logicalCh = _activeChannels[bIdx];
                const size_t targetPin = frozenMapPin(logicalCh);

                int8_t* dst = _core->pinBufferPtr(targetPin, _curSlot[targetPin]) + _writeOffset;
                const uint32_t step = _chan[logicalCh].ncoStep.load();
                const int32_t gainQ8 = combineGainAndSincQ8(
                    _chan[logicalCh].gainScaleQ8.load(std::memory_order_relaxed),
                    _chan[logicalCh].sincCompScaleQ8.load(std::memory_order_relaxed));
                const float scale = (127.0f * static_cast<float>(gainQ8)) / 256.0f;
                const bool invQ = _chan[logicalCh].invertQ.load();
                uint32_t phase = _chan[logicalCh].ncoPhase;

                if (_isComplexFormat) {
                    if (isFloat) {
                        const float* in = static_cast<const float*>(activeBuffs[bIdx]) + consumed * 2;
                        phase = fl2k_dsp::mixComplexCF32(in, dst, chunk, phase, step, scale, invQ);
                    } else {
                        const int8_t* in = static_cast<const int8_t*>(activeBuffs[bIdx]) + consumed * 2;
                        phase = fl2k_dsp::mixComplexCS8(in, dst, chunk, phase, step, gainQ8, invQ);
                    }
                } else {
                    if (isFloat) {
                        const float* in = static_cast<const float*>(activeBuffs[bIdx]) + consumed;
                        phase = fl2k_dsp::mixRealF32(in, dst, chunk, phase, step, scale);
                    } else {
                        const int8_t* in = static_cast<const int8_t*>(activeBuffs[bIdx]) + consumed;
                        phase = fl2k_dsp::mixRealS8(in, dst, chunk, phase, step, gainQ8);
                    }
                }

                _chan[logicalCh].ncoPhase = phase;

                if (_numTxChannels == 1 && frozenSelPin == 3) {
                    std::memcpy(_core->pinBufferPtr(1, _curSlot[1]) + _writeOffset, dst, chunk);
                    std::memcpy(_core->pinBufferPtr(2, _curSlot[2]) + _writeOffset, dst, chunk);
                }
            }
        }

        _writeOffset += chunk;
        consumed += chunk;
        commitSlotsIfFull();
    }

    return static_cast<int>(consumed);
}

int SoapyFL2K::readStreamStatus(
    SoapySDR::Stream* stream,
    size_t& chanMask,
    int& flags,
    long long&,
    const long timeoutUs)
{
    if (stream == reinterpret_cast<SoapySDR::Stream*>(&_rxStreamTag)) {
        return SOAPY_SDR_TIMEOUT;
    }

    flags = 0;
    chanMask = 0;

    if (_core->hasDeviceError()) {
        chanMask = (_numTxChannels == 1) ? 1u : ((1u << _numTxChannels) - 1u);
        return SOAPY_SDR_CORRUPTION;
    }

    const uint8_t pinMask = _claimedPinMask.load();
    if (!_streamActive.load() || pinMask == 0) {
        return SOAPY_SDR_TIMEOUT;
    }

    uint8_t underflowPins = 0;
    if (_core->consumeUnderflowsMask(pinMask, timeoutUs, underflowPins) > 0) {
        if (_numTxChannels == 1) {
            // Single logical channel (covers single pin, VGA_RGB parallel, and dual_iq G+B)
            chanMask = 1u;
        } else {
            // Multi-channel mode: map physical pin bitmask back to logical SoapySDR channel mask
            chanMask = static_cast<size_t>(underflowPins);
        }
        return SOAPY_SDR_UNDERFLOW;
    }

    if (_core->hasDeviceError()) {
        chanMask = (_numTxChannels == 1) ? 1u : ((1u << _numTxChannels) - 1u);
        return SOAPY_SDR_CORRUPTION;
    }

    return SOAPY_SDR_TIMEOUT;
}
