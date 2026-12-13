// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * SoapyFL2K - Shared USB DMA engine for independent R/G/B channel streaming
 * Copyright (C) 2026 Antonio Eugenio Burriel <aeburriel@gmail.com>
 */

#pragma once

#include <SoapySDR/Logger.hpp>

extern "C" {
#include <osmo-fl2k.h>
}

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <deque>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <vector>

class Fl2kSharedCore {
public:
    static constexpr size_t NUM_PINS = 3; // 0 = Red, 1 = Green, 2 = Blue
    static constexpr size_t RING_BLOCKS = 8; // Per-pin elastic DMA ring
    static constexpr size_t PREFILL_BLOCKS = 3; // Cushion before starting USB consumption

    enum class PinState : uint8_t {
        IDLE = 0,
        PREBUFFER,
        RUNNING,
        DRAINING
    };

    static std::shared_ptr<Fl2kSharedCore> acquire(uint32_t devIndex)
    {
        static std::mutex s_regMutex;
        static std::map<uint32_t, std::weak_ptr<Fl2kSharedCore>> s_registry;

        std::lock_guard<std::mutex> lock(s_regMutex);
        auto it = s_registry.find(devIndex);
        if (it != s_registry.end()) {
            if (auto existing = it->second.lock()) {
                return existing;
            }
            s_registry.erase(it);
        }
        auto created = std::shared_ptr<Fl2kSharedCore>(new Fl2kSharedCore(devIndex));
        s_registry[devIndex] = created;
        return created;
    }

    ~Fl2kSharedCore()
    {
        {
            std::lock_guard<std::mutex> lock(_hwMutex);
            _activePinMask.store(0);
            _txRunning.store(false);

            for (auto& ring : _rings) {
                std::lock_guard<std::mutex> rLock(ring.mtx);
                ring.state = PinState::IDLE;
                ring.abortWait = true;
                ring.inFlightSlot = -1;
                ring.readyQueue.clear();
                ring.cond.notify_all();
            }
            _statusCond.notify_all();

            if (_dev != nullptr) {
                fl2k_stop_tx(_dev);
                fl2k_close(_dev);
                _dev = nullptr;
            }
        }
    }

    uint32_t devIndex() const noexcept { return _devIndex; }

    double getActualDacRate() const noexcept { return _actualDacRate.load(); }

    double getEffectiveDacRate() const noexcept
    {
        return _actualDacRate.load() * (1.0 + (_ppm.load() * 1e-6));
    }

    void setPpm(double ppm) noexcept
    {
        _ppm.store(std::max(-2000.0, std::min(2000.0, ppm)));
    }

    double getPpm() const noexcept { return _ppm.load(); }

    void requestDacRate(uint32_t targetHz, uint8_t callerPinMask = 0)
    {
        std::lock_guard<std::mutex> lock(_hwMutex);
        if (targetHz == _targetDacRate)
            return;

        // Do not glitch an already running USB PLL if peer channels are actively transmitting!
        const uint8_t active = _activePinMask.load();
        const uint8_t peers = static_cast<uint8_t>(active & ~callerPinMask);
        if (_txRunning.load() && peers != 0) {
            SoapySDR::logf(
                SOAPY_SDR_INFO,
                "Keeping active shared FL2000 DAC clock at %.2f MS/s while peer channels (mask 0x%02x) are streaming.",
                _actualDacRate.load() / 1e6,
                peers);
            return;
        }

        _targetDacRate = targetHz;
        if (_txRunning.load() && !_deviceError.load() && _dev != nullptr) {
            int r = fl2k_set_sample_rate(_dev, _targetDacRate);
            if (r < 0) {
                SoapySDR::logf(SOAPY_SDR_WARNING, "fl2k_set_sample_rate(%u) returned %d", _targetDacRate, r);
            }
            const uint32_t actual = fl2k_get_sample_rate(_dev);
            _actualDacRate.store(actual > 0 ? static_cast<double>(actual) : static_cast<double>(_targetDacRate));
        } else {
            _actualDacRate.store(static_cast<double>(_targetDacRate));
        }
    }

    // Wake up any blocked acquirePinBuffer() calls prior to taking _writeMutex during stream teardown
    void cancelPinWaits(uint8_t pinMask)
    {
        if (pinMask == 0)
            return;

        for (size_t p = 0; p < NUM_PINS; ++p) {
            if (pinMask & (1u << p)) {
                auto& ring = _rings[p];
                std::lock_guard<std::mutex> rLock(ring.mtx);
                ring.abortWait = true;
                ring.cond.notify_all();
            }
        }
        _statusCond.notify_all();
    }

    // Activate one or more physical pins (bitmask: bit 0=R, bit 1=G, bit 2=B)
    int startPins(uint8_t pinMask)
    {
        if (pinMask == 0)
            return -1;

        std::lock_guard<std::mutex> hwLock(_hwMutex);

        // Only tear down and reopen if an actual asynchronous USB hardware error occurred
        if (_deviceError.load() && _activePinMask.load() == 0) {
            if (_txRunning.exchange(false) && _dev != nullptr) {
                fl2k_stop_tx(_dev);
            }
            _needsReopen.store(true);
        }

        const uint8_t currentMask = _activePinMask.load();
        if ((currentMask & pinMask) != 0) {
            SoapySDR::logf(
                SOAPY_SDR_ERROR,
                "Cannot start TX: requested VGA pin mask 0x%02x conflicts with already active pin mask 0x%02x (check VGA_RGB or dual_iq).",
                pinMask,
                currentMask);
            return -1;
        }

        // Start physical USB DMA engine once and keep it alive (fed by _zeroBuf when idle)
        // to avoid libosmo-fl2k zero-copy teardown races on hot sample-rate changes.
        if (!_txRunning.load()) {
            if (_needsReopen.load()) {
                if (_dev != nullptr) {
                    fl2k_close(_dev);
                    _dev = nullptr;
                }
                if (fl2k_open(&_dev, _devIndex) < 0 || _dev == nullptr) {
                    _dev = nullptr;
                    _needsReopen.store(true);
                    SoapySDR::logf(SOAPY_SDR_ERROR, "Failed to reopen FL2000 #%u", _devIndex);
                    return -1;
                }
                _needsReopen.store(false);
            }

            for (auto& ring : _rings) {
                std::lock_guard<std::mutex> rLock(ring.mtx);
                ring.inFlightSlot = -1;
            }

            _deviceError.store(false);
            _callbackCount.store(0);
            _totalUnderflows.store(0, std::memory_order_relaxed);
            _txRunning.store(true);

            const uint32_t usbBufs = chooseSafeUsbBuffers();
            int r = fl2k_start_tx(_dev, &Fl2kSharedCore::callbackStatic, this, usbBufs);
            if (r < 0) {
                _txRunning.store(false);
                _needsReopen.store(true);
                SoapySDR::logf(SOAPY_SDR_ERROR, "fl2k_start_tx failed with code %d", r);
                return -1;
            }

            syncHardwareDacRateLocked(true);
        } else {
            syncHardwareDacRateLocked(false);
        }

        for (size_t p = 0; p < NUM_PINS; ++p) {
            if (pinMask & (1u << p)) {
                resetPinRing(p, true);
            }
        }

        _activePinMask.fetch_or(pinMask);
        return 0;
    }

    void stopPins(uint8_t pinMask, bool drain = true)
    {
        if (pinMask == 0)
            return;

        if (drain && _txRunning.load() && !_deviceError.load()) {
            const double dacFs = std::max(1e6, _actualDacRate.load());
            const long maxDrainMs = std::min<long>(
                250,
                static_cast<long>((static_cast<double>(RING_BLOCKS * FL2K_BUF_LEN) * 1500.0) / dacFs) + 40);
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(maxDrainMs);

            for (size_t p = 0; p < NUM_PINS; ++p) {
                if (!(pinMask & (1u << p)))
                    continue;
                auto& ring = _rings[p];
                std::unique_lock<std::mutex> rLock(ring.mtx);
                ring.abortWait = true;
                if (!ring.readyQueue.empty() && (ring.state == PinState::PREBUFFER || ring.state == PinState::RUNNING)) {
                    ring.state = PinState::DRAINING;
                    ring.cond.wait_until(rLock, deadline, [&]() {
                        return ring.state == PinState::IDLE || _deviceError.load() || !_txRunning.load();
                    });
                }
            }
        }

        std::lock_guard<std::mutex> hwLock(_hwMutex);
        _activePinMask.fetch_and(static_cast<uint8_t>(~pinMask));

        for (size_t p = 0; p < NUM_PINS; ++p) {
            if (pinMask & (1u << p)) {
                auto& ring = _rings[p];
                std::lock_guard<std::mutex> rLock(ring.mtx);
                ring.state = PinState::IDLE;
                ring.abortWait = true;
                while (!ring.readyQueue.empty()) {
                    ring.freeQueue.push_back(ring.readyQueue.front());
                    ring.readyQueue.pop_front();
                }
                ring.cond.notify_all();
            }
        }
        _statusCond.notify_all();

        // Keep the underlying libosmo-fl2k USB stream alive streaming _zeroBuf (0 V DC)
        // instead of calling fl2k_stop_tx() on hot restarts, avoiding libosmo-fl2k's
        // async libusb zero-copy cancellation segfault. Full teardown happens in ~Fl2kSharedCore().
    }

    // Acquire a writable FL2K_BUF_LEN buffer for a specific pin (0=R, 1=G, 2=B)
    int acquirePinBuffer(size_t pin, int& outSlot, long timeoutUs)
    {
        outSlot = -1;
        if (pin >= NUM_PINS)
            return -1;

        auto& ring = _rings[pin];
        std::unique_lock<std::mutex> lock(ring.mtx);
        const long safeTimeoutUs = std::max<long>(0, timeoutUs);
        const bool ok = ring.cond.wait_for(
            lock,
            std::chrono::microseconds(safeTimeoutUs),
            [&]() {
                const bool accepting = (ring.state == PinState::PREBUFFER || ring.state == PinState::RUNNING) && !ring.abortWait;
                return !ring.freeQueue.empty() || !accepting || _deviceError.load();
            });

        if (_deviceError.load())
            return -2;
        if (ring.abortWait || (ring.state != PinState::PREBUFFER && ring.state != PinState::RUNNING) || !_txRunning.load())
            return -1;
        if (!ok)
            return -3; // Timeout

        const size_t slotIdx = ring.freeQueue.front();
        ring.freeQueue.pop_front();
        if (slotIdx >= RING_BLOCKS)
            return -1;

        outSlot = static_cast<int>(slotIdx);
        return 0;
    }

    int8_t* pinBufferPtr(size_t pin, int slot) noexcept
    {
        if (pin >= NUM_PINS || slot < 0 || slot >= static_cast<int>(RING_BLOCKS))
            return nullptr;
        return _rings[pin].blocks[static_cast<size_t>(slot)].data();
    }

    void commitPinBuffer(size_t pin, int slot)
    {
        if (pin >= NUM_PINS || slot < 0 || slot >= static_cast<int>(RING_BLOCKS))
            return;

        auto& ring = _rings[pin];
        std::lock_guard<std::mutex> lock(ring.mtx);
        const size_t slotIdx = static_cast<size_t>(slot);
        const bool accepting = (ring.state == PinState::PREBUFFER || ring.state == PinState::RUNNING) && !ring.abortWait;

        if (accepting && !_deviceError.load()) {
            ring.readyQueue.push_back(slotIdx);
            if (ring.state == PinState::PREBUFFER && ring.readyQueue.size() >= PREFILL_BLOCKS) {
                ring.state = PinState::RUNNING;
            }
        } else {
            ring.freeQueue.push_back(slotIdx);
            ring.cond.notify_all();
        }
    }

    void returnUnusedPinBuffer(size_t pin, int slot)
    {
        if (pin >= NUM_PINS || slot < 0 || slot >= static_cast<int>(RING_BLOCKS))
            return;

        auto& ring = _rings[pin];
        std::lock_guard<std::mutex> lock(ring.mtx);
        ring.freeQueue.push_front(static_cast<size_t>(slot));
        ring.cond.notify_one();
    }

    // Wait for and consume underflows across any subset of pins (bitmask 0x01..0x07).
    // Populates outPinMask with the bitmask of pins that experienced underflow.
    uint32_t consumeUnderflowsMask(uint8_t pinMask, long timeoutUs, uint8_t& outPinMask)
    {
        outPinMask = 0;
        if (pinMask == 0)
            return 0;

        auto hasPendingOrStopped = [&]() noexcept -> bool {
            if (_deviceError.load() || !_txRunning.load())
                return true;
            if ((_activePinMask.load(std::memory_order_acquire) & pinMask) == 0)
                return true;
            for (size_t p = 0; p < NUM_PINS; ++p) {
                if ((pinMask & (1u << p)) && _rings[p].underflows.load(std::memory_order_relaxed) > 0)
                    return true;
            }
            return false;
        };

        if (!hasPendingOrStopped() && timeoutUs > 0) {
            std::unique_lock<std::mutex> lock(_statusMtx);
            _statusCond.wait_for(
                lock,
                std::chrono::microseconds(timeoutUs),
                hasPendingOrStopped);
        }

        uint32_t total = 0;
        for (size_t p = 0; p < NUM_PINS; ++p) {
            if (pinMask & (1u << p)) {
                const uint32_t cnt = _rings[p].underflows.exchange(0, std::memory_order_relaxed);
                if (cnt > 0) {
                    total += cnt;
                    outPinMask |= static_cast<uint8_t>(1u << p);
                }
            }
        }
        return total;
    }

    bool hasDeviceError() const noexcept { return _deviceError.load(); }
    uint64_t callbackCount() const noexcept { return _callbackCount.load(); }
    uint64_t totalUnderflows() const noexcept { return _totalUnderflows.load(std::memory_order_relaxed); }
    uint8_t activePinMask() const noexcept { return _activePinMask.load(); }

private:
    struct PinRing {
        std::mutex mtx;
        std::condition_variable cond;
        std::array<std::vector<int8_t>, RING_BLOCKS> blocks;
        std::deque<size_t> freeQueue;
        std::deque<size_t> readyQueue;
        int inFlightSlot = -1;
        PinState state = PinState::IDLE;
        bool abortWait = false;
        std::atomic<uint32_t> underflows { 0 };

        PinRing()
        {
            for (auto& b : blocks)
                b.assign(FL2K_BUF_LEN, 0);
        }
    };

    explicit Fl2kSharedCore(uint32_t devIndex)
        : _devIndex(devIndex)
        , _zeroBuf(FL2K_BUF_LEN, 0)
    {
        int r = fl2k_open(&_dev, _devIndex);
        if (r < 0 || _dev == nullptr) {
            throw std::runtime_error("SoapyFL2K: failed to open FL2000 device #" + std::to_string(_devIndex));
        }
    }

    void syncHardwareDacRateLocked(bool forceSet)
    {
        if (_dev == nullptr)
            return;

        const uint32_t currentActual = forceSet ? 0u : fl2k_get_sample_rate(_dev);
        if (forceSet || currentActual == 0
            || std::abs(static_cast<double>(currentActual) - static_cast<double>(_targetDacRate)) > 1.0) {
            fl2k_set_sample_rate(_dev, _targetDacRate);
            const uint32_t actual = fl2k_get_sample_rate(_dev);
            if (actual > 0) {
                _actualDacRate.store(static_cast<double>(actual));
            }
        }
    }

    void resetPinRing(size_t pin, bool activeState)
    {
        if (pin >= NUM_PINS)
            return;

        auto& ring = _rings[pin];
        std::lock_guard<std::mutex> lock(ring.mtx);
        ring.freeQueue.clear();
        ring.readyQueue.clear();
        for (size_t i = 0; i < RING_BLOCKS; ++i) {
            if (static_cast<int>(i) != ring.inFlightSlot) {
                ring.freeQueue.push_back(i);
            }
        }
        if (!activeState) {
            ring.inFlightSlot = -1;
        }
        ring.state = activeState ? PinState::PREBUFFER : PinState::IDLE;
        ring.abortWait = !activeState;
        ring.underflows.store(0, std::memory_order_relaxed);
        ring.cond.notify_all();
    }

    static uint32_t chooseSafeUsbBuffers()
    {
        std::ifstream f("/sys/module/usbcore/parameters/usbfs_memory_mb");
        long mb = 0;
        if (f >> mb && mb > 0 && mb < 36) {
            return static_cast<uint32_t>(std::max<long>(2, (mb - 2) / 5));
        }
        return 8;
    }

    static void callbackStatic(fl2k_data_info_t* data_info)
    {
        if (data_info == nullptr || data_info->ctx == nullptr)
            return;
        auto* self = static_cast<Fl2kSharedCore*>(data_info->ctx);
        self->callback(data_info);
    }

    // Lock hierarchy: NEVER acquire _hwMutex inside callback() (libusb thread).
    // Only acquire per-pin ring.mtx briefly, then signal _statusCond outside ring.mtx.
    void callback(fl2k_data_info_t* data_info)
    {
        _callbackCount.fetch_add(1, std::memory_order_relaxed);

        if (data_info->device_error) {
            _deviceError.store(true);
            _txRunning.store(false);
            _needsReopen.store(true);
            for (auto& r : _rings) {
                std::lock_guard<std::mutex> lock(r.mtx);
                r.state = PinState::IDLE;
                r.inFlightSlot = -1;
                r.readyQueue.clear();
                r.cond.notify_all();
            }
            _statusCond.notify_all();
            return;
        }

        data_info->sampletype_signed = 1;
        char* outPtrs[NUM_PINS] = { nullptr, nullptr, nullptr };
        bool anyUnderflow = false;

        for (size_t p = 0; p < NUM_PINS; ++p) {
            auto& ring = _rings[p];
            std::lock_guard<std::mutex> lock(ring.mtx);

            if (ring.inFlightSlot >= 0) {
                ring.freeQueue.push_back(static_cast<size_t>(ring.inFlightSlot));
                ring.inFlightSlot = -1;
                ring.cond.notify_all();
            }

            if (ring.state == PinState::PREBUFFER && ring.readyQueue.size() >= PREFILL_BLOCKS) {
                ring.state = PinState::RUNNING;
            }

            if ((ring.state == PinState::RUNNING || ring.state == PinState::DRAINING) && !ring.readyQueue.empty()) {
                const size_t next = ring.readyQueue.front();
                ring.readyQueue.pop_front();
                ring.inFlightSlot = static_cast<int>(next);
                outPtrs[p] = reinterpret_cast<char*>(ring.blocks[next].data());

                if (ring.state == PinState::DRAINING && ring.readyQueue.empty()) {
                    ring.state = PinState::IDLE;
                    ring.cond.notify_all();
                }
            } else {
                outPtrs[p] = reinterpret_cast<char*>(_zeroBuf.data());
                if (ring.state == PinState::DRAINING) {
                    ring.state = PinState::IDLE;
                    ring.cond.notify_all();
                } else if (ring.state == PinState::RUNNING) {
                    ring.underflows.fetch_add(1, std::memory_order_relaxed);
                    _totalUnderflows.fetch_add(1, std::memory_order_relaxed);
                    anyUnderflow = true;
                }
            }
        }

        if (anyUnderflow) {
            _statusCond.notify_all();
        }

        data_info->r_buf = outPtrs[0];
        data_info->g_buf = outPtrs[1];
        data_info->b_buf = outPtrs[2];
    }

    uint32_t _devIndex = 0;
    std::mutex _hwMutex;
    fl2k_dev_t* _dev = nullptr;
    uint32_t _targetDacRate = 150000000;

    std::atomic<bool> _needsReopen { false };
    std::atomic<double> _actualDacRate { 150000000.0 };
    std::atomic<double> _ppm { 0.0 };
    std::atomic<uint8_t> _activePinMask { 0 };
    std::atomic<bool> _txRunning { false };
    std::atomic<bool> _deviceError { false };
    std::atomic<uint64_t> _callbackCount { 0 };
    std::atomic<uint64_t> _totalUnderflows { 0 };

    std::array<PinRing, NUM_PINS> _rings;
    std::mutex _statusMtx;
    std::condition_variable _statusCond;
    std::vector<int8_t> _zeroBuf;
};
