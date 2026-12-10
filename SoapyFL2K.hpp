// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * SoapyFL2K - SoapySDR driver module for Fresco Logic FL2000 USB 3.0 DACs
 * Copyright (C) 2026 Antonio Eugenio Burriel <aeburriel@gmail.com>
 */

#pragma once

#include <SoapySDR/Device.hpp>
#include <SoapySDR/Formats.hpp>
#include <SoapySDR/Logger.hpp>
#include <SoapySDR/Registry.hpp>

extern "C" {
#include <osmo-fl2k.h>
}

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

class SoapyFL2K : public SoapySDR::Device {
public:
    static constexpr size_t MAX_TX_CHANNELS = 3; // 0 = Red, 1 = Green, 2 = Blue
    static constexpr size_t NUM_RX_CHANNELS = 1; // Dummy RX channel for SDRangel compatibility

    explicit SoapyFL2K(const SoapySDR::Kwargs& args);
    ~SoapyFL2K() override;

    // Identification API
    std::string getDriverKey(void) const override { return "fl2k"; }
    std::string getHardwareKey(void) const override { return "FL2000"; }
    SoapySDR::Kwargs getHardwareInfo(void) const override;

    // Channels API
    size_t getNumChannels(const int direction) const override;
    SoapySDR::Kwargs getChannelInfo(const int direction, const size_t channel) const override;
    bool getFullDuplex(const int direction, const size_t channel) const override;

    // Stream API
    std::vector<std::string> getStreamFormats(const int direction, const size_t channel) const override;
    std::string getNativeStreamFormat(const int direction, const size_t channel, double& fullScale) const override;
    SoapySDR::ArgInfoList getStreamArgsInfo(const int direction, const size_t channel) const override;

    SoapySDR::Stream* setupStream(
        const int direction,
        const std::string& format,
        const std::vector<size_t>& channels = std::vector<size_t>(),
        const SoapySDR::Kwargs& args = SoapySDR::Kwargs()) override;

    void closeStream(SoapySDR::Stream* stream) override;
    size_t getStreamMTU(SoapySDR::Stream* stream) const override;
    int activateStream(SoapySDR::Stream* stream, const int flags = 0, const long long timeNs = 0, const size_t numElems = 0) override;
    int deactivateStream(SoapySDR::Stream* stream, const int flags = 0, const long long timeNs = 0) override;

    int readStream(
        SoapySDR::Stream* stream,
        void* const* buffs,
        const size_t numElems,
        int& flags,
        long long& timeNs,
        const long timeoutUs = 100000) override;

    int writeStream(
        SoapySDR::Stream* stream,
        const void* const* buffs,
        const size_t numElems,
        int& flags,
        const long long timeNs = 0,
        const long timeoutUs = 100000) override;

    int readStreamStatus(
        SoapySDR::Stream* stream,
        size_t& chanMask,
        int& flags,
        long long& timeNs,
        const long timeoutUs = 100000) override;

    // Antenna API (VGA pin routing)
    std::vector<std::string> listAntennas(const int direction, const size_t channel) const override;
    void setAntenna(const int direction, const size_t channel, const std::string& name) override;
    std::string getAntenna(const int direction, const size_t channel) const override;

    // Frontend corrections API (PPM clock compensation)
    bool hasFrequencyCorrection(const int direction, const size_t channel) const override;
    void setFrequencyCorrection(const int direction, const size_t channel, const double value) override;
    double getFrequencyCorrection(const int direction, const size_t channel) const override;

    // Gain API
    std::vector<std::string> listGains(const int direction, const size_t channel) const override;
    void setGain(const int direction, const size_t channel, const double value) override;
    void setGain(const int direction, const size_t channel, const std::string& name, const double value) override;
    double getGain(const int direction, const size_t channel, const std::string& name) const override;
    SoapySDR::Range getGainRange(const int direction, const size_t channel, const std::string& name) const override;

    // Frequency API
    void setFrequency(const int direction, const size_t channel, const std::string& name, const double frequency, const SoapySDR::Kwargs& args = SoapySDR::Kwargs()) override;
    double getFrequency(const int direction, const size_t channel, const std::string& name) const override;
    std::vector<std::string> listFrequencies(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getFrequencyRange(const int direction, const size_t channel, const std::string& name) const override;

    // Sample Rate and Bandwidth API
    void setSampleRate(const int direction, const size_t channel, const double rate) override;
    double getSampleRate(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getSampleRateRange(const int direction, const size_t channel) const override;

    void setBandwidth(const int direction, const size_t channel, const double bw) override;
    double getBandwidth(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getBandwidthRange(const int direction, const size_t channel) const override;

private:
    static void fl2kCallbackStatic(fl2k_data_info_t* data_info);
    void fl2kCallback(fl2k_data_info_t* data_info);
    void updateChannelNco(size_t channel);
    double getEffectiveDacRate() const noexcept;
    static uint32_t chooseSafeUsbBuffers();

    struct ChannelState {
        std::atomic<double> centerFreq { 0.0 };
        std::atomic<double> digitalGainDb { 42.0 }; // 42 dB = -6 dBFS (headroom for AM peaks; 48 dB = 0 dBFS)
        std::atomic<double> bandwidth { 10000000.0 };
        std::atomic<int32_t> gainScaleQ8 { 128 };
        std::atomic<uint32_t> ncoStep { 0 };
        std::atomic<bool> invertQ { false };
        std::atomic<uint32_t> nyquistZone { 1 };
        uint32_t ncoPhase { 0 };
        uint64_t interpPosQ32 { 0 };
        int32_t prevI { 0 };
        int32_t prevQ { 0 };
    };

    struct VgaBlock {
        std::array<std::vector<int8_t>, MAX_TX_CHANNELS> ch;
        VgaBlock()
        {
            for (auto& v : ch)
                v.assign(FL2K_BUF_LEN, 0);
        }
    };

    static constexpr size_t NUM_BUFFERS = 6;

    uint32_t _devIndex = 0;
    size_t _numTxChannels = 1; // 1 by default (SDRangel SO mode); up to 3 via channels=3
    std::atomic<int> _selectedPin { 0 }; // Single-channel routing: 0=R, 1=G, 2=B, 3=RGB parallel

    mutable std::mutex _devMutex;
    fl2k_dev_t* _dev = nullptr;
    bool _needsReopen = false;
    uint32_t _lastTargetRate = 0;

    std::atomic<double> _hostSampleRate { 2000000.0 };
    std::atomic<double> _dacTargetRate { 150000000.0 };
    std::atomic<double> _actualDacRate { 150000000.0 };
    std::atomic<double> _freqCorrectionPpm { 0.0 };

    std::array<ChannelState, MAX_TX_CHANNELS> _chan;

    // Dummy RX state
    std::atomic<double> _rxSampleRate { 1024000.0 };
    std::atomic<double> _rxCenterFreq { 100000000.0 };
    std::atomic<double> _rxBandwidth { 1000000.0 };
    std::atomic<double> _rxGain { 0.0 };
    std::string _rxFormat;
    size_t _rxBytesPerElem = 2;
    bool _rxStreamSetup = false;
    std::atomic<bool> _rxStreamActive { false };

    int _txStreamTag = 1;
    int _rxStreamTag = 2;

    bool _streamSetup = false;
    std::atomic<bool> _streamActive { false };
    std::atomic<bool> _deviceError { false };
    std::string _streamFormat;
    std::vector<size_t> _activeChannels;
    bool _isComplexFormat = true;
    bool _forceDualIq = false;
    bool _autoNyquistConjugate = true;

    std::vector<VgaBlock> _buffers;
    std::vector<int8_t> _zeroBuf;

    std::mutex _bufMutex;
    std::condition_variable _bufCond;
    std::deque<size_t> _freeQueue;
    std::deque<size_t> _readyQueue;
    int _writeIdx = -1;
    size_t _writeOffset = 0;
    int _inFlightIdx = -1;
    bool _primed = false;
    std::atomic<uint64_t> _callbackCount { 0 };

    std::mutex _statusMutex;
    std::condition_variable _statusCond;
    std::atomic<uint32_t> _underflowEvents { 0 };
};
