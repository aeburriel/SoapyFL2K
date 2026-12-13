// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * SoapyFL2K - SoapySDR driver module for Fresco Logic FL2000 USB 3.0 DACs
 * Copyright (C) 2026 Antonio Eugenio Burriel <aeburriel@gmail.com>
 */

#pragma once

#include "Fl2kSharedCore.hpp"
#include "NcoSimd.hpp"
#include <SoapySDR/Device.hpp>
#include <SoapySDR/Formats.hpp>
#include <SoapySDR/Logger.hpp>
#include <SoapySDR/Registry.hpp>
#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

class SoapyFL2K : public SoapySDR::Device {
public:
    static constexpr double MAX_RF_FREQ_HZ = 1800000000.0; // 1.8 GHz (up to 23rd Nyquist zone)
    static constexpr double MAX_DAC_RATE_HZ = 185000000.0; // Max overclocked FL2000 PLL rate
    static constexpr double MAX_DUC_HOST_RATE_HZ = 20000000.0; // Default max host I/Q rate (150 MS/s AVX2 DUC up to 20 MS/s)
    static constexpr size_t MAX_TX_CHANNELS = 3;
    static constexpr size_t NUM_RX_CHANNELS = 1;
    static constexpr size_t TX_RAMP_SAMPLES = 65536; // ~0.44 ms @ 150 MS/s anti-click envelope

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
    std::vector<double> listSampleRates(const int direction, const size_t channel) const override;

    // Master Clock API (physical FL2000 DAC clock)
    void setMasterClockRate(const double rate) override;
    double getMasterClockRate(void) const override;
    SoapySDR::RangeList getMasterClockRates(void) const override;

    // Sensors API
    std::vector<std::string> listSensors(void) const override;
    SoapySDR::ArgInfo getSensorInfo(const std::string& key) const override;
    std::string readSensor(const std::string& key) const override;

    std::vector<std::string> listSensors(const int direction, const size_t channel) const override;
    SoapySDR::ArgInfo getSensorInfo(const int direction, const size_t channel, const std::string& key) const override;
    std::string readSensor(const int direction, const size_t channel, const std::string& key) const override;

    // Runtime Settings API (live controls in SDRangel / SoapySDR)
    SoapySDR::ArgInfoList getSettingInfo(void) const override;
    void writeSetting(const std::string& key, const std::string& value) override;
    std::string readSetting(const std::string& key) const override;

    void setBandwidth(const int direction, const size_t channel, const double bw) override;
    double getBandwidth(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getBandwidthRange(const int direction, const size_t channel) const override;

private:
    enum class InterpMode : int {
        Auto = 0,
        Fast = 1,
        Wideband2x = 2,
        Wideband4x = 3
    };

    enum class TestSignalMode : int {
        Off = 0,
        Carrier = 1,
        SingleTone = 2,
        TwoTone = 3
    };

    void updateChannelNco(size_t channel);
    size_t mapLogicalToPin(size_t logicalCh) const noexcept;
    static uint32_t computeOptimalDacRate(double rfHz, double preferredHz) noexcept;
    void maybeApplyAutoDacRate(double rfHz);
    uint32_t selectHalfBandStages(size_t ch, double hostFs, double dacFs) const noexcept;

    struct ChannelState {
        std::atomic<double> centerFreq { 0.0 };
        std::atomic<double> digitalGainDb { 45.0 };
        std::atomic<double> bandwidth { 0.0 };
        std::atomic<int32_t> gainScaleQ8 { 181 };
        std::atomic<uint32_t> ncoStep { 0 };
        std::atomic<bool> invertQ { false };
        std::atomic<uint32_t> nyquistZone { 1 };
        std::atomic<double> sincLossDb { 0.0 };
        std::atomic<int32_t> sincCompScaleQ8 { 256 };
        uint32_t ncoPhase { 0 };
        uint64_t interpPosQ32 { 0 };
        int32_t prevI { 0 };
        int32_t prevQ { 0 };
        std::array<int32_t, 5> hb1HistI { { 0, 0, 0, 0, 0 } };
        std::array<int32_t, 5> hb1HistQ { { 0, 0, 0, 0, 0 } };
        std::array<int32_t, 5> hb2HistI { { 0, 0, 0, 0, 0 } };
        std::array<int32_t, 5> hb2HistQ { { 0, 0, 0, 0, 0 } };
        uint32_t activeHbStages { 0 };
        fl2k_dsp::QuantState quantState { };
    };

    uint32_t _devIndex = 0;
    std::shared_ptr<Fl2kSharedCore> _core;

    size_t _numTxChannels = 1;
    size_t _basePin = 0;
    std::atomic<int> _selectedPin { 0 };

    mutable std::mutex _instMutex;
    mutable std::mutex _writeMutex;
    std::atomic<double> _hostSampleRate { 2000000.0 };
    std::atomic<double> _dacTargetRate { 150000000.0 };
    std::array<std::vector<float>, MAX_TX_CHANNELS> _cs16ToCf32Buf;
    std::array<ChannelState, MAX_TX_CHANNELS> _chan;

    // Dummy RX state
    std::atomic<double> _rxSampleRate { 1024000.0 };
    std::atomic<double> _rxCenterFreq { 100000000.0 };
    std::atomic<double> _rxBandwidth { 1000000.0 };
    std::atomic<double> _rxGain { 0.0 };
    size_t _rxBytesPerElem = 2;
    std::atomic<bool> _rxStreamActive { false };

    int _txStreamTag = 1;
    int _rxStreamTag = 2;

    bool _streamSetup = false;
    std::atomic<bool> _streamActive { false };
    std::atomic<uint8_t> _claimedPinMask { 0 };
    bool _streamDualIq = false;
    int _streamSelectedPin = 0;
    double _streamHostSampleRate = 2000000.0;
    std::string _streamFormat;
    std::vector<size_t> _activeChannels;
    bool _isComplexFormat = true;
    std::atomic<bool> _forceDualIq { false };
    std::atomic<bool> _autoNyquistConjugate { true };
    bool _allowDirectDacRates = false;
    std::atomic<bool> _autoDacRate { true };
    std::atomic<bool> _hasRuntimeSettings { false };

    std::array<int, MAX_TX_CHANNELS> _curSlot { -1, -1, -1 };
    size_t _txFadeInRemaining = 0;
    size_t _writeOffset = 0;

    std::atomic<int> _interpMode { static_cast<int>(InterpMode::Auto) };
    std::atomic<int> _quantMode { static_cast<int>(fl2k_dsp::QuantMode::TpdfDither) };
    std::atomic<bool> _softClipEnabled { false };
    std::atomic<double> _rfDriveDb { 0.0 };
    std::atomic<int> _testSignalMode { 0 }; // TestSignalMode::Off
    std::atomic<double> _testToneHz { 1000.0 };
    uint32_t _testPhase1 = 0;
    uint32_t _testPhase2 = 0;
    std::vector<float> _testSigBuf;
    std::vector<int32_t> _hbScratchStage1;
    std::vector<int32_t> _hbScratchStage2;
};
