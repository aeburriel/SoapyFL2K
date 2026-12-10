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
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <thread>

uint32_t SoapyFL2K::chooseSafeUsbBuffers()
{
    // Each libosmo-fl2k zero-copy RGB DMA buffer requires ~5 MB (1,310,720 * 4 bytes)
    std::ifstream f("/sys/module/usbcore/parameters/usbfs_memory_mb");
    long mb = 0;
    if (f >> mb) {
        if (mb > 0 && mb < 36) {
            const uint32_t safe = static_cast<uint32_t>(std::max<long>(2, (mb - 2) / 5));
            SoapySDR::logf(
                SOAPY_SDR_WARNING,
                "usbfs_memory_mb=%ld MB: limiting libosmo-fl2k to %u DMA buffers (recommended: usbfs_memory_mb=0)",
                mb, safe);
            return safe;
        }
    }
    return 8;
}

std::vector<std::string> SoapyFL2K::getStreamFormats(const int direction, const size_t) const
{
    if (direction == SOAPY_SDR_TX) {
        return { SOAPY_SDR_CS8, SOAPY_SDR_CF32, SOAPY_SDR_S8, SOAPY_SDR_F32 };
    }
    return { SOAPY_SDR_CS8, SOAPY_SDR_CF32 };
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
    dacArg.description = "FL2000 hardware clock used when input sample rate is below 7.7 MS/s (e.g. 150000000)";
    dacArg.type = SoapySDR::ArgInfo::FLOAT;
    infos.push_back(dacArg);

    SoapySDR::ArgInfo modeArg;
    modeArg.key = "vga_mode";
    modeArg.value = "auto";
    modeArg.name = "VGA Output Mapping Mode";
    modeArg.description = "auto (route per channel/antenna, or I->G, Q->B when freq=0) or dual_iq";
    modeArg.type = SoapySDR::ArgInfo::STRING;
    modeArg.options = { "auto", "dual_iq" };
    infos.push_back(modeArg);

    SoapySDR::ArgInfo nyqArg;
    nyqArg.key = "nyquist_conjugate";
    nyqArg.value = "true";
    nyqArg.name = "Even Nyquist Zone Spectral Inversion Compensation";
    nyqArg.description = "Automatically conjugate Q in even Nyquist zones to preserve upper/lower sideband orientation";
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
    std::lock_guard<std::mutex> devLock(_devMutex);

    if (direction == SOAPY_SDR_RX) {
        if (format != SOAPY_SDR_CS8 && format != SOAPY_SDR_CF32) {
            throw std::runtime_error("SoapyFL2K dummy RX: unsupported format: " + format);
        }
        _rxFormat = format;
        _rxBytesPerElem = SoapySDR::formatToSize(format);
        _rxStreamSetup = true;
        return reinterpret_cast<SoapySDR::Stream*>(&_rxStreamTag);
    }

    if (_streamSetup) {
        throw std::runtime_error("SoapyFL2K: TX stream is already configured");
    }

    const bool isComplex = (format == SOAPY_SDR_CS8 || format == SOAPY_SDR_CF32);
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
    if (_forceDualIq && (!isComplex || chans.size() != 1 || chans[0] != 0)) {
        throw std::runtime_error("SoapyFL2K: vga_mode=dual_iq requires a single complex stream on channel 0");
    }

    _autoNyquistConjugate = !(args.count("nyquist_conjugate") && args.at("nyquist_conjugate") == "false");

    if (args.count("dac_rate")) {
        const double dr = std::stod(args.at("dac_rate"));
        _dacTargetRate.store(std::max(10000000.0, std::min(165000000.0, dr)));
        if (_hostSampleRate.load() < 7700000.0) {
            _lastTargetRate = static_cast<uint32_t>(_dacTargetRate.load());
            _actualDacRate.store(_dacTargetRate.load());
        }
    }

    for (size_t ch = 0; ch < _numTxChannels; ++ch) {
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
        std::lock_guard<std::mutex> devLock(_devMutex);
        _rxStreamSetup = false;
        return;
    }

    deactivateStream(stream, 0, 0);
    std::lock_guard<std::mutex> devLock(_devMutex);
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

    std::lock_guard<std::mutex> devLock(_devMutex);
    if (_streamActive.load())
        return 0;

    if (_needsReopen && _dev != nullptr) {
        fl2k_close(_dev);
        _dev = nullptr;
        if (fl2k_open(&_dev, _devIndex) < 0 || _dev == nullptr) {
            SoapySDR::logf(SOAPY_SDR_ERROR, "Failed to reopen FL2000 device #%u", _devIndex);
            return SOAPY_SDR_STREAM_ERROR;
        }
        _needsReopen = false;
    }

    {
        std::lock_guard<std::mutex> lock(_bufMutex);
        _freeQueue.clear();
        _readyQueue.clear();
        _writeIdx = -1;
        _writeOffset = 0;
        _inFlightIdx = -1;
        _primed = false;
        for (size_t i = 0; i < NUM_BUFFERS; ++i) {
            _freeQueue.push_back(i);
        }
    }

    for (auto& c : _chan) {
        c.ncoPhase = 0;
        c.interpPosQ32 = 0;
        c.prevI = 0;
        c.prevQ = 0;
    }

    _callbackCount.store(0);
    _deviceError.store(false);
    _underflowEvents.store(0);
    _streamActive.store(true);

    const uint32_t usbBufs = chooseSafeUsbBuffers();
    int r = fl2k_start_tx(_dev, &SoapyFL2K::fl2kCallbackStatic, this, usbBufs);
    if (r < 0) {
        _streamActive.store(false);
        SoapySDR::logf(SOAPY_SDR_ERROR, "fl2k_start_tx failed with code %d", r);
        return SOAPY_SDR_STREAM_ERROR;
    }

    const uint32_t rate = (_lastTargetRate > 0) ? _lastTargetRate : 150000000u;
    fl2k_set_sample_rate(_dev, rate);
    const uint32_t actual = fl2k_get_sample_rate(_dev);
    if (actual > 0) {
        _actualDacRate.store(static_cast<double>(actual));
        for (size_t ch = 0; ch < _numTxChannels; ++ch) {
            updateChannelNco(ch);
        }
    }
    return 0;
}

int SoapyFL2K::deactivateStream(SoapySDR::Stream* stream, const int, const long long)
{
    if (stream == reinterpret_cast<SoapySDR::Stream*>(&_rxStreamTag)) {
        _rxStreamActive.store(false);
        return 0;
    }

    if (!_streamActive.exchange(false))
        return 0;

    _bufCond.notify_all();
    _statusCond.notify_all();

    std::lock_guard<std::mutex> devLock(_devMutex);
    if (_dev != nullptr) {
        fl2k_stop_tx(_dev);
        _needsReopen = true;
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
    if (stream == reinterpret_cast<SoapySDR::Stream*>(&_rxStreamTag) || !_streamActive.load()) {
        return SOAPY_SDR_STREAM_ERROR;
    }
    if (_deviceError.load())
        return SOAPY_SDR_CORRUPTION;
    if (numElems == 0 || buffs == nullptr)
        return 0;

    const double hostFs = std::max(250000.0, _hostSampleRate.load());
    const double dacFs = getEffectiveDacRate();
    const bool isCF32 = (_streamFormat == SOAPY_SDR_CF32);

    const bool useDualIq = _isComplexFormat && _activeChannels.size() == 1 && _activeChannels[0] == 0 && (_forceDualIq || _chan[0].ncoStep.load() == 0);

    const bool doUpsample = (hostFs < 7700000.0) && _isComplexFormat;

    const long minHwTimeoutUs = static_cast<long>((4.0 * static_cast<double>(FL2K_BUF_LEN) * 1000000.0) / dacFs) + 50000L;
    const long effectiveTimeoutUs = std::max(timeoutUs, minHwTimeoutUs);

    auto acquireWriteBuffer = [&]() -> int {
        if (_writeIdx >= 0)
            return 0;
        std::unique_lock<std::mutex> lock(_bufMutex);
        const bool ok = _bufCond.wait_for(
            lock,
            std::chrono::microseconds(effectiveTimeoutUs),
            [this]() { return !_freeQueue.empty() || !_streamActive.load() || _deviceError.load(); });

        if (!_streamActive.load())
            return SOAPY_SDR_STREAM_ERROR;
        if (_deviceError.load())
            return SOAPY_SDR_CORRUPTION;
        if (!ok) {
            SoapySDR::logf(
                SOAPY_SDR_ERROR,
                "Timed out waiting for FL2000 USB callback (callbacks=%llu, DAC=%.2f MS/s). Check USB 3.0 SuperSpeed link and usbfs_memory_mb.",
                static_cast<unsigned long long>(_callbackCount.load()),
                dacFs / 1e6);
            return SOAPY_SDR_TIMEOUT;
        }

        _writeIdx = static_cast<int>(_freeQueue.front());
        _freeQueue.pop_front();
        _writeOffset = 0;
        return 0;
    };

    auto commitWriteBufferIfFull = [&]() {
        if (_writeOffset == FL2K_BUF_LEN) {
            std::lock_guard<std::mutex> lock(_bufMutex);
            _readyQueue.push_back(static_cast<size_t>(_writeIdx));
            _writeIdx = -1;
            _writeOffset = 0;
            _primed = true;
        }
    };

    // PATH A: Linear resampler for host rates < 7.7 MS/s (supports both Direct-RF NCO and Dual-IQ G+B)
    if (doUpsample) {
        const uint64_t stepQ32 = std::max<uint64_t>(1ULL, static_cast<uint64_t>((hostFs / dacFs) * 4294967296.0));
        const size_t leadCh = _activeChannels.empty() ? 0 : _activeChannels[0];

        while (true) {
            int err = acquireWriteBuffer();
            if (err < 0)
                return err;

            auto& curBlock = _buffers[static_cast<size_t>(_writeIdx)];
            const size_t space = FL2K_BUF_LEN - _writeOffset;

            bool pinWritten[MAX_TX_CHANNELS] = { false, false, false };
            size_t outGenerated = 0;
            bool inputDone = true;

            if (useDualIq && buffs[0] != nullptr) {
                int8_t* dstG = curBlock.ch[1].data() + _writeOffset;
                int8_t* dstB = curBlock.ch[2].data() + _writeOffset;
                const int32_t gainQ8 = _chan[0].gainScaleQ8.load();

                uint64_t posQ32 = _chan[0].interpPosQ32;
                int32_t pI = _chan[0].prevI;
                int32_t pQ = _chan[0].prevQ;

                const uint64_t endPosQ32 = static_cast<uint64_t>(numElems) << 32;
                inputDone = (posQ32 + static_cast<uint64_t>(space) * stepQ32) >= endPosQ32;

                outGenerated = fl2k_dsp::mixLinearInterpDualIq(
                    buffs[0], isCF32, numElems, dstG, dstB, space,
                    posQ32, stepQ32, pI, pQ, gainQ8);

                _chan[0].interpPosQ32 = posQ32;
                _chan[0].prevI = pI;
                _chan[0].prevQ = pQ;
                pinWritten[1] = true; // Green = I
                pinWritten[2] = true; // Blue  = Q (Red stays muted at 0)
            } else {
                for (size_t bIdx = 0; bIdx < _activeChannels.size(); ++bIdx) {
                    if (buffs[bIdx] == nullptr)
                        continue;
                    const size_t logicalCh = _activeChannels[bIdx];
                    const int sel = (_numTxChannels == 1) ? _selectedPin.load() : static_cast<int>(logicalCh);
                    const size_t targetPin = (sel >= 0 && sel < 3) ? static_cast<size_t>(sel) : 0;

                    int8_t* dst = curBlock.ch[targetPin].data() + _writeOffset;
                    const uint32_t ncoStep = _chan[logicalCh].ncoStep.load();
                    const int32_t gainQ8 = _chan[logicalCh].gainScaleQ8.load();
                    const bool invQ = _chan[logicalCh].invertQ.load();

                    uint64_t posQ32 = _chan[logicalCh].interpPosQ32;
                    int32_t pI = _chan[logicalCh].prevI;
                    int32_t pQ = _chan[logicalCh].prevQ;
                    uint32_t phase = _chan[logicalCh].ncoPhase;

                    const uint64_t endPosQ32 = static_cast<uint64_t>(numElems) << 32;
                    const bool willFinishInput = (posQ32 + static_cast<uint64_t>(space) * stepQ32) >= endPosQ32;

                    const size_t gen = fl2k_dsp::mixLinearInterpNco(
                        buffs[bIdx], isCF32, numElems, dst, space,
                        posQ32, stepQ32, pI, pQ, phase, ncoStep, gainQ8, invQ);

                    _chan[logicalCh].interpPosQ32 = posQ32;
                    _chan[logicalCh].prevI = pI;
                    _chan[logicalCh].prevQ = pQ;
                    _chan[logicalCh].ncoPhase = phase;
                    pinWritten[targetPin] = true;

                    if (logicalCh == leadCh) {
                        outGenerated = gen;
                        inputDone = willFinishInput;
                    }

                    if (_numTxChannels == 1 && sel == 3 && gen > 0) {
                        std::memcpy(curBlock.ch[1].data() + _writeOffset, dst, gen);
                        std::memcpy(curBlock.ch[2].data() + _writeOffset, dst, gen);
                        pinWritten[1] = true;
                        pinWritten[2] = true;
                    }
                }
            }

            if (outGenerated == 0)
                break;

            for (size_t p = 0; p < MAX_TX_CHANNELS; ++p) {
                if (!pinWritten[p]) {
                    std::memset(curBlock.ch[p].data() + _writeOffset, 0, outGenerated);
                }
            }

            _writeOffset += outGenerated;
            commitWriteBufferIfFull();

            if (inputDone)
                break;
        }

        return static_cast<int>(numElems);
    }

    // PATH B: Direct 1:1 native sample rate (>= 7.7 MS/s)
    const bool isFloat = (_streamFormat == SOAPY_SDR_CF32 || _streamFormat == SOAPY_SDR_F32);
    size_t consumed = 0;

    while (consumed < numElems) {
        int err = acquireWriteBuffer();
        if (err < 0)
            return (consumed > 0) ? static_cast<int>(consumed) : err;

        auto& curBlock = _buffers[static_cast<size_t>(_writeIdx)];
        const size_t space = FL2K_BUF_LEN - _writeOffset;
        const size_t chunk = std::min(space, numElems - consumed);

        bool pinWritten[MAX_TX_CHANNELS] = { false, false, false };

        if (useDualIq && buffs[0] != nullptr) {
            // Keep Red (ch[0]) quiet/free for classic osmo-fl2k RF wiring; output I -> Green (ch[1]), Q -> Blue (ch[2])
            int8_t* dstG = curBlock.ch[1].data() + _writeOffset;
            int8_t* dstB = curBlock.ch[2].data() + _writeOffset;
            const int32_t gainQ8 = _chan[0].gainScaleQ8.load();

            if (isFloat) {
                const float* in = static_cast<const float*>(buffs[0]) + consumed * 2;
                const float scale = (127.0f * static_cast<float>(gainQ8)) / 256.0f;
                for (size_t i = 0; i < chunk; ++i) {
                    float fi = in[2 * i];
                    float fq = in[2 * i + 1];
                    if (!(fi == fi))
                        fi = 0.0f;
                    if (!(fq == fq))
                        fq = 0.0f;
                    dstG[i] = fl2k_dsp::clampS8(static_cast<int32_t>(std::max(-1.0f, std::min(1.0f, fi)) * scale));
                    dstB[i] = fl2k_dsp::clampS8(static_cast<int32_t>(std::max(-1.0f, std::min(1.0f, fq)) * scale));
                }
            } else {
                const int8_t* in = static_cast<const int8_t*>(buffs[0]) + consumed * 2;
                for (size_t i = 0; i < chunk; ++i) {
                    dstG[i] = fl2k_dsp::clampS8((static_cast<int32_t>(in[2 * i]) * gainQ8) >> 8);
                    dstB[i] = fl2k_dsp::clampS8((static_cast<int32_t>(in[2 * i + 1]) * gainQ8) >> 8);
                }
            }
            pinWritten[1] = true;
            pinWritten[2] = true;
        } else {
            for (size_t bIdx = 0; bIdx < _activeChannels.size(); ++bIdx) {
                if (buffs[bIdx] == nullptr)
                    continue;
                const size_t logicalCh = _activeChannels[bIdx];
                const int sel = (_numTxChannels == 1) ? _selectedPin.load() : static_cast<int>(logicalCh);
                const size_t targetPin = (sel >= 0 && sel < 3) ? static_cast<size_t>(sel) : 0;

                int8_t* dst = curBlock.ch[targetPin].data() + _writeOffset;
                const uint32_t step = _chan[logicalCh].ncoStep.load();
                const int32_t gainQ8 = _chan[logicalCh].gainScaleQ8.load();
                const float scale = (127.0f * static_cast<float>(gainQ8)) / 256.0f;
                const bool invQ = _chan[logicalCh].invertQ.load();
                uint32_t phase = _chan[logicalCh].ncoPhase;

                if (_isComplexFormat) {
                    if (isFloat) {
                        const float* in = static_cast<const float*>(buffs[bIdx]) + consumed * 2;
                        phase = fl2k_dsp::mixComplexCF32(in, dst, chunk, phase, step, scale, invQ);
                    } else {
                        const int8_t* in = static_cast<const int8_t*>(buffs[bIdx]) + consumed * 2;
                        phase = fl2k_dsp::mixComplexCS8(in, dst, chunk, phase, step, gainQ8, invQ);
                    }
                } else {
                    if (isFloat) {
                        const float* in = static_cast<const float*>(buffs[bIdx]) + consumed;
                        phase = fl2k_dsp::mixRealF32(in, dst, chunk, phase, step, scale);
                    } else {
                        const int8_t* in = static_cast<const int8_t*>(buffs[bIdx]) + consumed;
                        phase = fl2k_dsp::mixRealS8(in, dst, chunk, phase, step, gainQ8);
                    }
                }

                _chan[logicalCh].ncoPhase = phase;
                pinWritten[targetPin] = true;

                if (_numTxChannels == 1 && sel == 3) {
                    std::memcpy(curBlock.ch[1].data() + _writeOffset, dst, chunk);
                    std::memcpy(curBlock.ch[2].data() + _writeOffset, dst, chunk);
                    pinWritten[1] = true;
                    pinWritten[2] = true;
                }
            }
        }

        for (size_t p = 0; p < MAX_TX_CHANNELS; ++p) {
            if (!pinWritten[p]) {
                std::memset(curBlock.ch[p].data() + _writeOffset, 0, chunk);
            }
        }

        _writeOffset += chunk;
        consumed += chunk;
        commitWriteBufferIfFull();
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

    chanMask = 1;
    flags = 0;

    std::unique_lock<std::mutex> lock(_statusMutex);
    if (_underflowEvents.load() == 0) {
        _statusCond.wait_for(
            lock,
            std::chrono::microseconds(timeoutUs),
            [this]() { return _underflowEvents.load() > 0 || !_streamActive.load(); });
    }

    if (_underflowEvents.exchange(0) > 0) {
        return SOAPY_SDR_UNDERFLOW;
    }
    return SOAPY_SDR_TIMEOUT;
}

void SoapyFL2K::fl2kCallbackStatic(fl2k_data_info_t* data_info)
{
    auto* self = static_cast<SoapyFL2K*>(data_info->ctx);
    if (self != nullptr) {
        self->fl2kCallback(data_info);
    }
}

void SoapyFL2K::fl2kCallback(fl2k_data_info_t* data_info)
{
    _callbackCount.fetch_add(1, std::memory_order_relaxed);

    if (data_info->device_error) {
        _deviceError.store(true);
        _streamActive.store(false);
        _bufCond.notify_all();
        return;
    }

    data_info->sampletype_signed = 1;

    std::lock_guard<std::mutex> lock(_bufMutex);

    if (_inFlightIdx >= 0) {
        _freeQueue.push_back(static_cast<size_t>(_inFlightIdx));
        _inFlightIdx = -1;
        _bufCond.notify_one();
    }

    if (!_readyQueue.empty()) {
        const size_t nextIdx = _readyQueue.front();
        _readyQueue.pop_front();
        _inFlightIdx = static_cast<int>(nextIdx);

        data_info->r_buf = reinterpret_cast<char*>(_buffers[nextIdx].ch[0].data());
        data_info->g_buf = reinterpret_cast<char*>(_buffers[nextIdx].ch[1].data());
        data_info->b_buf = reinterpret_cast<char*>(_buffers[nextIdx].ch[2].data());
    } else {
        data_info->r_buf = reinterpret_cast<char*>(_zeroBuf.data());
        data_info->g_buf = reinterpret_cast<char*>(_zeroBuf.data());
        data_info->b_buf = reinterpret_cast<char*>(_zeroBuf.data());
        if (_primed) {
            _underflowEvents.fetch_add(1);
            _statusCond.notify_one();
        }
    }
}
