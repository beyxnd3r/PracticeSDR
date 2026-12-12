#include "freq_sync.h"
#include <SoapySDR/Device.h>
#include <SoapySDR/Formats.h>
#include <SDL2/SDL.h>
#include <SDL2/SDL_opengl.h>

#include "imgui.h"
#include "imgui_impl_sdl2.h"
#include "imgui_impl_opengl3.h"
#include "implot.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

namespace {

using IQ = std::complex<float>;
using SteadyClock = std::chrono::steady_clock;

constexpr int SAMPLES_PER_BIT = 10;
constexpr int HEADER_SAMPLES = 6;
constexpr int VIEW_SAMPLES = 8000;
constexpr int WF_ROWS = 120;
constexpr int WF_COLS = 250;
constexpr double SAMPLE_RATE = 1'000'000.0;
constexpr float BASE_STEP_AT_2X = 15.0f;
constexpr float PI_F = 3.14159265358979323846f;
constexpr int64_t HW_DEBOUNCE_MS = 300;
constexpr int RX_FLUSH_BUFFERS = 8;

int64_t nowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               SteadyClock::now().time_since_epoch())
        .count();
}


// Лог событий

std::mutex g_logMutex;
std::deque<std::string> g_eventLog;

void pushLog(const std::string& msg) {
    std::lock_guard<std::mutex> lock(g_logMutex);
    g_eventLog.push_back(msg);
    if (g_eventLog.size() > 150) {
        g_eventLog.pop_front();
    }
}


// Состояние управления SDR, антидребезг железа и счётчики отладки

struct RadioState {
    std::atomic<bool> running{false};
    std::atomic<bool> txEnabled{true};
    std::atomic<bool> txPulseShaping{true};
    std::atomic<bool> txRebuildNeeded{false};
    std::atomic<bool> loopback{false};
    std::atomic<int> radioMode{2};   // 0 = RX, 1 = TX, 2 = Duplex
    std::atomic<int> modulation{0};  // 0 = BPSK, 1 = QPSK
    std::atomic<int> txAmplitude{1500}; // Программная амплитуда TX (100..2047)

    std::atomic<float> rxGain{25.0f};
    std::atomic<float> txGain{-15.0f};
    std::atomic<bool> gainPending{false};
    std::atomic<int64_t> gainChangedAtMs{0};

    std::atomic<double> rxFreqHz{800e6};
    std::atomic<double> txFreqHz{800e6};
    std::atomic<bool> freqPending{false};
    std::atomic<int64_t> freqChangedAtMs{0};

    std::atomic<bool> connected{false};
    std::atomic<bool> shutdown{false};

    // Счётчики отладки потока
    std::atomic<uint64_t> rxOkCount{0};
    std::atomic<uint64_t> rxErrCount{0};
    std::atomic<uint64_t> txOkCount{0};
    std::atomic<uint64_t> txFailCount{0};
    std::atomic<uint64_t> hwApplyCount{0};
    std::atomic<uint64_t> rxFlushCount{0};

    std::mutex cfgMutex;
    char uri[128] = "usb:";
    char txText[128] = "PracticeSDR!";

    void resetStats() {
        rxOkCount.store(0);
        rxErrCount.store(0);
        txOkCount.store(0);
        txFailCount.store(0);
        hwApplyCount.store(0);
        rxFlushCount.store(0);
    }
};

RadioState g_radio;
std::mutex g_liveMutex;
std::vector<float> g_liveI(VIEW_SAMPLES, 0.0f);
std::vector<float> g_liveQ(VIEW_SAMPLES, 0.0f);
std::atomic<bool> g_hasLiveFrame{false};


// Формирование BPSK/QPSK кадра (чисто программно, без пауз USB) и симуляция

std::vector<int16_t> buildModFrame(const std::string& text, size_t mtu,
                                   bool usePulseShaping, int modulation, int amplitude) {
    std::vector<int16_t> out(mtu * 2, 0);
    if (mtu <= HEADER_SAMPLES) return out;

    out[0] = out[1] = out[10] = out[11] = -1;
    const int16_t amp = static_cast<int16_t>(std::clamp(amplitude, 100, 2047));
    const int16_t scaled = static_cast<int16_t>(amp << 4);
    const int16_t qpskScaled = static_cast<int16_t>(std::round(amp * 0.70710678f)) << 4;

    const size_t totalBits = text.size() * 8;
    const size_t bitsPerSym = (modulation == 1) ? 2 : 1;
    const size_t maxSyms = (mtu / 2 - HEADER_SAMPLES) / SAMPLES_PER_BIT;
    const size_t symCount = std::min(totalBits / bitsPerSym, maxSyms);

    auto getBit = [&](size_t bitIdx) -> int {
        const unsigned char byte = static_cast<unsigned char>(text[bitIdx / 8]);
        return (byte >> (7 - (bitIdx % 8))) & 1;
    };

    size_t sampleIdx = HEADER_SAMPLES;

    // Периодическая преамбула: две одинаковые половины по 16 символов (Nt = 160 отсчётов)
    for (int half = 0; half < 2; ++half) {
        for (int p = 0; p < sdr::PREAMBLE_HALF_SYMS; ++p) {
            const int16_t pVal = static_cast<int16_t>(sdr::PREAMBLE_HALF_BITS[p] * scaled);
            if (usePulseShaping) {
                for (int k = 0; k < SAMPLES_PER_BIT && sampleIdx < mtu / 2; ++k, ++sampleIdx) {
                    out[2 * sampleIdx] = pVal;
                    out[2 * sampleIdx + 1] = 0;
                }
            } else {
                if (sampleIdx < mtu / 2) {
                    out[2 * sampleIdx] = pVal;
                    out[2 * sampleIdx + 1] = 0;
                    ++sampleIdx;
                }
                for (int k = 1; k < SAMPLES_PER_BIT && sampleIdx < mtu / 2; ++k, ++sampleIdx) {
                    out[2 * sampleIdx] = 0;
                    out[2 * sampleIdx + 1] = 0;
                }
            }
        }
    }

    const size_t remSyms = (mtu / 2 > sampleIdx) ? (mtu / 2 - sampleIdx) / SAMPLES_PER_BIT : 0;
    const size_t dataSyms = std::min(symCount, remSyms);
    for (size_t sIdx = 0; sIdx < dataSyms; ++sIdx) {
        int16_t iVal = 0;
        int16_t qVal = 0;
        if (modulation == 0) {
            const int b = getBit(sIdx);
            iVal = b ? static_cast<int16_t>(-scaled) : scaled;
            qVal = 0;
        } else {
            const int b0 = getBit(2 * sIdx);
            const int b1 = getBit(2 * sIdx + 1);
            iVal = b0 ? static_cast<int16_t>(-qpskScaled) : qpskScaled;
            qVal = b1 ? static_cast<int16_t>(-qpskScaled) : qpskScaled;
        }

        if (usePulseShaping) {
            for (int k = 0; k < SAMPLES_PER_BIT && sampleIdx < mtu / 2; ++k, ++sampleIdx) {
                out[2 * sampleIdx] = iVal;
                out[2 * sampleIdx + 1] = qVal;
            }
        } else {
            if (sampleIdx < mtu / 2) {
                out[2 * sampleIdx] = iVal;
                out[2 * sampleIdx + 1] = qVal;
                ++sampleIdx;
            }
            for (int k = 1; k < SAMPLES_PER_BIT && sampleIdx < mtu / 2; ++k, ++sampleIdx) {
                out[2 * sampleIdx] = 0;
                out[2 * sampleIdx + 1] = 0;
            }
        }
    }
    return out;
}

void writeTimestampHeader(std::vector<int16_t>& frame, long long ns) {
    for (int j = 0; j < 8; ++j) {
        frame[2 + j] = static_cast<int16_t>(((static_cast<uint64_t>(ns) >> (8 * j)) & 0xFF) << 4);
    }
}

void generateOfflineStream(const std::string& text, bool usePulseShaping,
                           int modulation, int amplitude,
                           std::vector<float>& outI, std::vector<float>& outQ) {
    constexpr size_t mtu = 1920;
    constexpr size_t totalFrames = 140;
    auto tx = buildModFrame(text, mtu, usePulseShaping, modulation, amplitude);

    const size_t totalSamples = totalFrames * mtu;
    outI.assign(totalSamples, 0.0f);
    outQ.assign(totalSamples, 0.0f);

    std::mt19937 rng(12);
    std::normal_distribution<float> awgn(0.0f, 12.0f);
    constexpr float cfoHz = 480.0f;

    for (size_t f = 0; f < totalFrames; ++f) {
        const bool burstActive = (f % 2 == 1);
        for (size_t i = 0; i < mtu; ++i) {
            const size_t idx = f * mtu + i;
            IQ sample(0.0f, 0.0f);
            if (burstActive) {
                const float phase = 2.0f * PI_F * cfoHz * static_cast<float>(idx / SAMPLE_RATE);
                const IQ src(static_cast<float>(tx[2 * i]), static_cast<float>(tx[2 * i + 1]));
                sample = src * std::polar(0.068f, phase);
            }
            sample += IQ(awgn(rng), awgn(rng));
            outI[idx] = std::clamp(sample.real(), -2047.0f, 2047.0f);
            outQ[idx] = std::clamp(sample.imag(), -2047.0f, 2047.0f);
        }
    }
}


// Фоновый поток работы с ADALM-Pluto (антидребезг 300 мс + сброс 8 буферов RX)

std::string normalizeUri(const std::string& raw) {
    if (raw.empty()) return "usb:";
    if (raw.find("usb:") == 0 || raw.find("ip:") == 0) return raw;
    return "ip:" + raw;
}

void flushRxBuffers(SoapySDRDevice* dev, SoapySDRStream* rxStream,
                    std::vector<int16_t>& rxBuf, size_t rxMtu,
                    long long& lastTime, int count) {
    if (!rxStream) return;
    for (int i = 0; i < count; ++i) {
        void* buffs[] = {rxBuf.data()};
        int flags = 0;
        long long ts = 0;
        const int got = SoapySDRDevice_readStream(dev, rxStream, buffs, rxMtu, &flags, &ts, 50000);
        if (got > 0 && (flags & SOAPY_SDR_HAS_TIME)) {
            lastTime = ts;
        }
    }
    g_radio.rxFlushCount.fetch_add(1);
}

void sdrWorkerLoop() {
    while (!g_radio.shutdown.load()) {
        if (!g_radio.running.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(40));
            continue;
        }

        std::string uri;
        std::string txText;
        {
            std::lock_guard<std::mutex> lock(g_radio.cfgMutex);
            uri = normalizeUri(g_radio.uri);
            txText = g_radio.txText;
        }

        const int mode = g_radio.radioMode.load();
        const bool showRx = (mode == 0 || mode == 2);
        const bool doTx = (mode == 1 || mode == 2);
        const bool needRxStream = showRx || doTx;

        pushLog("Подключение к PlutoSDR (" + uri + ")...");

        SoapySDRKwargs args = {};
        SoapySDRKwargs_set(&args, "driver", "plutosdr");
        SoapySDRKwargs_set(&args, "uri", uri.c_str());
        SoapySDRKwargs_set(&args, "direct", "1");
        SoapySDRKwargs_set(&args, "timestamp_every", "1920");
        SoapySDRKwargs_set(&args, "loopback", g_radio.loopback.load() ? "1" : "0");

        SoapySDRDevice* dev = SoapySDRDevice_make(&args);
        SoapySDRKwargs_clear(&args);
        if (!dev) {
            pushLog(std::string("Ошибка подключения: ") + SoapySDRDevice_lastError());
            g_radio.running.store(false);
            g_radio.connected.store(false);
            continue;
        }

        g_radio.connected.store(true);
        g_radio.resetStats();
        pushLog("PlutoSDR подключён. Сброс начальных буферов RX...");

        if (needRxStream) {
            SoapySDRDevice_setSampleRate(dev, SOAPY_SDR_RX, 0, SAMPLE_RATE);
            SoapySDRDevice_setFrequency(dev, SOAPY_SDR_RX, 0, g_radio.rxFreqHz.load(), nullptr);
            SoapySDRDevice_setGain(dev, SOAPY_SDR_RX, 0, g_radio.rxGain.load());
        }
        if (doTx) {
            SoapySDRDevice_setSampleRate(dev, SOAPY_SDR_TX, 0, SAMPLE_RATE);
            SoapySDRDevice_setFrequency(dev, SOAPY_SDR_TX, 0, g_radio.txFreqHz.load(), nullptr);
            SoapySDRDevice_setGain(dev, SOAPY_SDR_TX, 0, g_radio.txGain.load());
        }

        size_t ch = 0;
        SoapySDRStream* rxStream = needRxStream
            ? SoapySDRDevice_setupStream(dev, SOAPY_SDR_RX, SOAPY_SDR_CS16, &ch, 1, nullptr)
            : nullptr;
        SoapySDRStream* txStream = doTx
            ? SoapySDRDevice_setupStream(dev, SOAPY_SDR_TX, SOAPY_SDR_CS16, &ch, 1, nullptr)
            : nullptr;

        if ((needRxStream && !rxStream) || (doTx && !txStream)) {
            pushLog("Ошибка инициализации потоков RX/TX.");
            if (rxStream) SoapySDRDevice_closeStream(dev, rxStream);
            if (txStream) SoapySDRDevice_closeStream(dev, txStream);
            SoapySDRDevice_unmake(dev);
            g_radio.connected.store(false);
            g_radio.running.store(false);
            continue;
        }

        if (rxStream) SoapySDRDevice_activateStream(dev, rxStream, 0, 0, 0);
        if (txStream) SoapySDRDevice_activateStream(dev, txStream, 0, 0, 0);

        const size_t rxMtu = rxStream ? SoapySDRDevice_getStreamMTU(dev, rxStream) : 1920;
        const size_t txMtu = txStream ? SoapySDRDevice_getStreamMTU(dev, txStream) : 1920;

        std::vector<int16_t> rxBuf(2 * rxMtu, 0);
        std::vector<int16_t> txFrame = buildModFrame(
            txText, txMtu, g_radio.txPulseShaping.load(),
            g_radio.modulation.load(), g_radio.txAmplitude.load());

        std::vector<float> ringI(VIEW_SAMPLES, 0.0f);
        std::vector<float> ringQ(VIEW_SAMPLES, 0.0f);
        long long lastTime = 0;

        // Очистка старых RX-буферов перед стартом для свежих меток времени
        flushRxBuffers(dev, rxStream, rxBuf, rxMtu, lastTime, RX_FLUSH_BUFFERS);

        int64_t lastHwPollMs = nowMs();
        int iter = 0;

        while (g_radio.running.load() && !g_radio.shutdown.load()) {
            const int64_t tNow = nowMs();

            // Проверка отложенных вызовов железа раз в 100 мс с антидребезгом 300 мс
            if (tNow - lastHwPollMs >= 100) {
                lastHwPollMs = tNow;
                bool hwTouched = false;

                if (g_radio.gainPending.load() &&
                    (tNow - g_radio.gainChangedAtMs.load() >= HW_DEBOUNCE_MS)) {
                    g_radio.gainPending.store(false);
                    if (needRxStream) SoapySDRDevice_setGain(dev, SOAPY_SDR_RX, 0, g_radio.rxGain.load());
                    if (doTx) SoapySDRDevice_setGain(dev, SOAPY_SDR_TX, 0, g_radio.txGain.load());
                    g_radio.hwApplyCount.fetch_add(1);
                    hwTouched = true;
                    pushLog("Усиление применено (RX=" + std::to_string(static_cast<int>(g_radio.rxGain.load())) +
                            " дБ, TX=" + std::to_string(static_cast<int>(g_radio.txGain.load())) + " дБ)");
                }

                if (g_radio.freqPending.load() &&
                    (tNow - g_radio.freqChangedAtMs.load() >= HW_DEBOUNCE_MS)) {
                    g_radio.freqPending.store(false);
                    if (needRxStream) SoapySDRDevice_setFrequency(dev, SOAPY_SDR_RX, 0, g_radio.rxFreqHz.load(), nullptr);
                    if (doTx) SoapySDRDevice_setFrequency(dev, SOAPY_SDR_TX, 0, g_radio.txFreqHz.load(), nullptr);
                    g_radio.hwApplyCount.fetch_add(1);
                    hwTouched = true;
                    pushLog("Частота обновлена (RX=" + std::to_string(g_radio.rxFreqHz.load() / 1e6) + " МГц)");
                }

                // После синхронного вызова к AD9361 перечитываем 8 буферов RX, чтобы метки времени не отставали
                if (hwTouched) {
                    flushRxBuffers(dev, rxStream, rxBuf, rxMtu, lastTime, RX_FLUSH_BUFFERS);
                }
            }

            // Программная пересборка TX-буфера (текст, амплитуда, модуляция, свёртка) — без блокировки железа
            if (g_radio.txRebuildNeeded.exchange(false)) {
                std::lock_guard<std::mutex> lock(g_radio.cfgMutex);
                txFrame = buildModFrame(
                    g_radio.txText, txMtu, g_radio.txPulseShaping.load(),
                    g_radio.modulation.load(), g_radio.txAmplitude.load());
            }

            long long rxTime = 0;
            int rxFlags = 0;

            if (rxStream) {
                void* buffs[] = {rxBuf.data()};
                const int got = SoapySDRDevice_readStream(dev, rxStream, buffs, rxMtu, &rxFlags, &rxTime, 100000);
                if (got > 0) {
                    g_radio.rxOkCount.fetch_add(1);
                    if (rxFlags & SOAPY_SDR_HAS_TIME) {
                        lastTime = rxTime;
                    }
                    if (showRx) {
                        const int shift = std::min(got, VIEW_SAMPLES);
                        std::memmove(ringI.data(), ringI.data() + shift, (VIEW_SAMPLES - shift) * sizeof(float));
                        std::memmove(ringQ.data(), ringQ.data() + shift, (VIEW_SAMPLES - shift) * sizeof(float));
                        for (int i = 0; i < shift; ++i) {
                            ringI[VIEW_SAMPLES - shift + i] = static_cast<float>(rxBuf[2 * i]);
                            ringQ[VIEW_SAMPLES - shift + i] = static_cast<float>(rxBuf[2 * i + 1]);
                        }
                        std::lock_guard<std::mutex> lock(g_liveMutex);
                        g_liveI = ringI;
                        g_liveQ = ringQ;
                        g_hasLiveFrame.store(true);
                    }
                } else {
                    g_radio.rxErrCount.fetch_add(1);
                }
            }

            if (doTx && txStream && g_radio.txEnabled.load() && lastTime > 0) {
                const int txPeriod = showRx ? 10 : 1;
                if (iter % txPeriod == 0) {
                    const long long txTime = lastTime + 4'000'000LL;
                    writeTimestampHeader(txFrame, txTime);
                    const void* out[] = {txFrame.data()};
                    int txFlags = SOAPY_SDR_HAS_TIME;
                    const int sent = SoapySDRDevice_writeStream(dev, txStream, out, txMtu, &txFlags, txTime, 200000);
                    if (sent > 0) {
                        g_radio.txOkCount.fetch_add(1);
                    } else {
                        g_radio.txFailCount.fetch_add(1);
                    }
                }
            }
            ++iter;
        }

        if (rxStream) {
            SoapySDRDevice_deactivateStream(dev, rxStream, 0, 0);
            SoapySDRDevice_closeStream(dev, rxStream);
        }
        if (txStream) {
            SoapySDRDevice_deactivateStream(dev, txStream, 0, 0);
            SoapySDRDevice_closeStream(dev, txStream);
        }
        SoapySDRDevice_unmake(dev);
        g_radio.connected.store(false);
        pushLog("PlutoSDR остановлен.");
    }
}


// ЦОС: Согласованный фильтр, интерполятор Фарроу, Gardner CDR и оценка CFO

void applyMatchedFilter(const std::vector<float>& inI, const std::vector<float>& inQ,
                        std::vector<float>& outI, std::vector<float>& outQ, int sps) {
    const size_t n = inI.size();
    outI.resize(n);
    outQ.resize(n);
    float accI = 0.0f;
    float accQ = 0.0f;
    const float invSps = 1.0f / static_cast<float>(sps);
    for (size_t i = 0; i < n; ++i) {
        accI += inI[i];
        accQ += inQ[i];
        if (i >= static_cast<size_t>(sps)) {
            accI -= inI[i - sps];
            accQ -= inQ[i - sps];
        }
        outI[i] = accI * invSps;
        outQ[i] = accQ * invSps;
    }
}

inline void interpolateFarrow(const std::vector<float>& xI, const std::vector<float>& xQ,
                              float pos, float& outI, float& outQ) {
    const int n = static_cast<int>(std::floor(pos));
    const float mu = pos - static_cast<float>(n);
    const int maxIdx = static_cast<int>(xI.size()) - 1;

    const int iM1 = std::clamp(n - 1, 0, maxIdx);
    const int i0  = std::clamp(n,     0, maxIdx);
    const int iP1 = std::clamp(n + 1, 0, maxIdx);
    const int iP2 = std::clamp(n + 2, 0, maxIdx);

    const float v2I = 0.5f * (xI[iP2] - xI[iP1] - xI[i0] + xI[iM1]);
    const float v1I = 0.5f * (-xI[iP2] + 3.0f * xI[iP1] - xI[i0] - xI[iM1]);
    outI = (v2I * mu + v1I) * mu + xI[i0];

    const float v2Q = 0.5f * (xQ[iP2] - xQ[iP1] - xQ[i0] + xQ[iM1]);
    const float v1Q = 0.5f * (-xQ[iP2] + 3.0f * xQ[iP1] - xQ[i0] - xQ[iM1]);
    outQ = (v2Q * mu + v1Q) * mu + xQ[i0];
}

struct CdrTelemetry {
    float lockedPhase = 0.0f;
    float meanTedError = 0.0f;
    float estimatedCfoHz = 0.0f;
    float symbolStep = static_cast<float>(SAMPLES_PER_BIT);
    int activeSymbols = 0;
    bool locked = false;
};

CdrTelemetry runGardnerCdr(const std::vector<float>& procI, const std::vector<float>& procQ,
                           std::vector<float>& symI, std::vector<float>& symQ,
                           int sps, float& integrator, float& phaseOffset) {
    symI.clear();
    symQ.clear();
    CdrTelemetry tel;

    const int n = static_cast<int>(procI.size());
    if (n < sps * 4) return tel;

    float peak = 0.0f;
    for (int i = 0; i < n; ++i) {
        peak = std::max(peak, std::hypot(procI[i], procQ[i]));
    }
    if (peak < 15.0f) return tel;

    const float powerGate = (peak * 0.25f) * (peak * 0.25f);
    constexpr float Kp = 0.40f;
    constexpr float Ki = 0.02f;

    float pos = static_cast<float>(sps) + phaseOffset;
    double errAcc = 0.0;
    double stepAcc = 0.0;
    int errCnt = 0;

    IQ cfoSum(0.0f, 0.0f);
    IQ prevActive(0.0f, 0.0f);
    bool hasPrevActive = false;

    while (pos < static_cast<float>(n - 3)) {
        float cI, cQ, mI, mQ, pI, pQ;
        interpolateFarrow(procI, procQ, pos, cI, cQ);
        interpolateFarrow(procI, procQ, pos - 0.5f * static_cast<float>(sps), mI, mQ);
        interpolateFarrow(procI, procQ, pos - static_cast<float>(sps), pI, pQ);

        symI.push_back(cI);
        symQ.push_back(cQ);

        const float avgPower = 0.5f * (cI * cI + cQ * cQ + pI * pI + pQ * pQ);
        float delta = 0.0f;
        if (avgPower > powerGate) {
            const float tedRaw = (cI - pI) * mI + (cQ - pQ) * mQ;
            const float errNorm = std::clamp(tedRaw / (avgPower + 1e-6f), -1.0f, 1.0f);
            integrator = std::clamp(integrator + Ki * errNorm, -0.5f, 0.5f);
            delta = Kp * errNorm + integrator;
            errAcc += std::abs(errNorm);
            stepAcc += static_cast<double>(sps) - static_cast<double>(delta);
            ++errCnt;

            // Оценка CFO по удвоенной фазе BPSK: z[k]^2 * conj(z[k-1]^2)
            const IQ curZ(cI, cQ);
            if (hasPrevActive) {
                cfoSum += (curZ * curZ) * std::conj(prevActive * prevActive);
            }
            prevActive = curZ;
            hasPrevActive = true;
        } else {
            hasPrevActive = false;
        }
        pos += static_cast<float>(sps) - delta;
    }

    float rem = std::fmod(pos, static_cast<float>(sps));
    if (rem < 0.0f) rem += static_cast<float>(sps);
    phaseOffset = rem;

    tel.lockedPhase = rem;
    tel.meanTedError = errCnt > 0 ? static_cast<float>(errAcc / errCnt) : 0.0f;
    tel.symbolStep = errCnt > 0 ? static_cast<float>(stepAcc / errCnt) : static_cast<float>(sps);
    tel.activeSymbols = errCnt;
    tel.locked = (errCnt > 15 && tel.meanTedError < 0.18f);
    if (std::abs(cfoSum) > 1e-3f) {
        const float symRate = static_cast<float>(SAMPLE_RATE / sps);
        tel.estimatedCfoHz = (std::arg(cfoSum) / (4.0f * PI_F)) * symRate;
    }
    return tel;
}


// Водопад и чтение PCM

void computeWaterfallRow(const std::vector<float>& mag, float gamma, float scaleMax, float* dstRow) {
    const int n = static_cast<int>(mag.size());
    if (n <= 0) {
        std::fill(dstRow, dstRow + WF_COLS, 0.0f);
        return;
    }
    const float safeMax = std::max(scaleMax, 1.0f);
    const float binSize = static_cast<float>(n) / static_cast<float>(WF_COLS);
    for (int c = 0; c < WF_COLS; ++c) {
        const int start = static_cast<int>(c * binSize);
        const int end = std::min(n, std::max(start + 1, static_cast<int>((c + 1) * binSize)));
        float peak = 0.0f;
        for (int k = start; k < end; ++k) {
            peak = std::max(peak, mag[k]);
        }
        const float norm = std::clamp(peak / safeMax, 0.0f, 1.0f);
        dstRow[c] = std::pow(norm, gamma) * safeMax;
    }
}

void pushWaterfallRow(std::vector<float>& wfData, const std::vector<float>& mag, float gamma, float scaleMax) {
    std::memmove(wfData.data() + WF_COLS, wfData.data(),
                 static_cast<size_t>(WF_ROWS - 1) * WF_COLS * sizeof(float));
    computeWaterfallRow(mag, gamma, scaleMax, wfData.data());
}

void rebuildWaterfallHistory(const std::vector<float>& fullI, const std::vector<float>& fullQ,
                             size_t currentOffset, float stepPerRow, float gamma, float scaleMax,
                             std::vector<float>& wfData) {
    wfData.assign(WF_ROWS * WF_COLS, 0.0f);
    if (fullI.size() < VIEW_SAMPLES) return;

    std::vector<float> tmpMag(VIEW_SAMPLES, 0.0f);
    for (int row = 0; row < WF_ROWS; ++row) {
        const long long pos = static_cast<long long>(currentOffset) -
                              static_cast<long long>(std::round(row * stepPerRow));
        if (pos < 0 || static_cast<size_t>(pos + VIEW_SAMPLES) > fullI.size()) {
            continue;
        }
        for (int i = 0; i < VIEW_SAMPLES; ++i) {
            tmpMag[i] = std::hypot(fullI[pos + i], fullQ[pos + i]);
        }
        computeWaterfallRow(tmpMag, gamma, scaleMax, wfData.data() + row * WF_COLS);
    }
}

bool loadPcmFile(const std::string& path, std::vector<float>& outI, std::vector<float>& outQ) {
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) {
        pushLog("Не удалось открыть файл: " + path);
        return false;
    }
    std::fseek(f, 0, SEEK_END);
    const long bytes = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    if (bytes <= 0) {
        std::fclose(f);
        pushLog("Файл пуст: " + path);
        return false;
    }

    const size_t totalInt16 = static_cast<size_t>(bytes) / sizeof(int16_t);
    std::vector<int16_t> raw(totalInt16);
    const size_t readItems = std::fread(raw.data(), sizeof(int16_t), totalInt16, f);
    std::fclose(f);

    const size_t iqCount = readItems / 2;
    outI.resize(iqCount);
    outQ.resize(iqCount);
    for (size_t i = 0; i < iqCount; ++i) {
        outI[i] = static_cast<float>(raw[2 * i]);
        outQ[i] = static_cast<float>(raw[2 * i + 1]);
    }
    pushLog("Загружен PCM: " + path + " (" + std::to_string(iqCount) + " I/Q отсчётов)");
    return iqCount >= VIEW_SAMPLES;
}


bool sliderFloatDoubleClick(const char* label, float* value, float vMin, float vMax, const char* fmt) {
    static ImGuiID editingId = 0;
    const ImGuiID id = ImGui::GetID(label);
    bool changed = false;

    if (editingId == id) {
        ImGui::SetKeyboardFocusHere();
        if (ImGui::InputFloat(label, value, 0.0f, 0.0f, fmt, ImGuiInputTextFlags_EnterReturnsTrue)) {
            *value = std::clamp(*value, vMin, vMax);
            editingId = 0;
            changed = true;
        }
        if (!ImGui::IsItemActive() && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
            *value = std::clamp(*value, vMin, vMax);
            editingId = 0;
        }
    } else {
        changed = ImGui::SliderFloat(label, value, vMin, vMax, fmt);
        if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
            editingId = id;
        }
    }
    return changed;
}

bool sliderIntDoubleClick(const char* label, int* value, int vMin, int vMax) {
    static ImGuiID editingId = 0;
    const ImGuiID id = ImGui::GetID(label);
    bool changed = false;

    if (editingId == id) {
        ImGui::SetKeyboardFocusHere();
        if (ImGui::InputInt(label, value, 0, 0, ImGuiInputTextFlags_EnterReturnsTrue)) {
            *value = std::clamp(*value, vMin, vMax);
            editingId = 0;
            changed = true;
        }
        if (!ImGui::IsItemActive() && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
            *value = std::clamp(*value, vMin, vMax);
            editingId = 0;
        }
    } else {
        changed = ImGui::SliderInt(label, value, vMin, vMax);
        if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
            editingId = id;
        }
    }
    return changed;
}

void drawPolarGrid() {
    ImDrawList* dl = ImPlot::GetPlotDrawList();
    const ImU32 gridCol = IM_COL32(45, 212, 191, 52);
    const ImU32 axisCol = IM_COL32(148, 163, 184, 85);

    const float radii[] = {500.0f, 1000.0f, 1500.0f, 2000.0f};
    constexpr int segs = 72;
    for (float r : radii) {
        ImVec2 prev = ImPlot::PlotToPixels(r, 0.0);
        for (int s = 1; s <= segs; ++s) {
            const float a = 2.0f * PI_F * static_cast<float>(s) / static_cast<float>(segs);
            const ImVec2 cur = ImPlot::PlotToPixels(r * std::cos(a), r * std::sin(a));
            dl->AddLine(prev, cur, gridCol, 1.0f);
            prev = cur;
        }
    }

    const float diag = 2100.0f * 0.70710678f;
    dl->AddLine(ImPlot::PlotToPixels(-diag, -diag), ImPlot::PlotToPixels(diag, diag), axisCol, 1.0f);
    dl->AddLine(ImPlot::PlotToPixels(-diag, diag), ImPlot::PlotToPixels(diag, -diag), axisCol, 1.0f);
    dl->AddLine(ImPlot::PlotToPixels(-2200.0, 0.0), ImPlot::PlotToPixels(2200.0, 0.0), axisCol, 1.0f);
    dl->AddLine(ImPlot::PlotToPixels(0.0, -2200.0), ImPlot::PlotToPixels(0.0, 2200.0), axisCol, 1.0f);
}

// 3 уникальные темы оформления PracticeSDR Studio
void applyStudioTheme(int themeIdx) {
    ImGuiStyle& st = ImGui::GetStyle();
    st.WindowRounding = 9.0f;
    st.ChildRounding = 9.0f;
    st.FrameRounding = 6.0f;
    st.PopupRounding = 7.0f;
    st.GrabRounding = 6.0f;
    st.TabRounding = 6.0f;
    st.WindowBorderSize = 1.0f;
    st.ChildBorderSize = 1.0f;
    st.FrameBorderSize = 0.0f;
    st.ItemSpacing = ImVec2(8, 6);
    st.FramePadding = ImVec2(9, 5);
    st.WindowPadding = ImVec2(10, 8);

    if (themeIdx == 1) {
        // Тема 1: Nordic Light (светлая инженерная тема)
        ImGui::StyleColorsLight();
        ImPlot::StyleColorsLight();
        ImVec4* c = st.Colors;
        c[ImGuiCol_WindowBg]         = ImVec4(0.945f, 0.955f, 0.970f, 1.00f);
        c[ImGuiCol_ChildBg]          = ImVec4(0.985f, 0.990f, 0.996f, 1.00f);
        c[ImGuiCol_Border]           = ImVec4(0.800f, 0.835f, 0.885f, 1.00f);
        c[ImGuiCol_FrameBg]          = ImVec4(0.910f, 0.928f, 0.955f, 1.00f);
        c[ImGuiCol_Button]           = ImVec4(0.240f, 0.360f, 0.840f, 0.88f);
        c[ImGuiCol_ButtonHovered]    = ImVec4(0.300f, 0.430f, 0.920f, 1.00f);
        c[ImGuiCol_ButtonActive]     = ImVec4(0.190f, 0.290f, 0.720f, 1.00f);
        c[ImGuiCol_Tab]              = ImVec4(0.870f, 0.895f, 0.935f, 1.00f);
        c[ImGuiCol_TabActive]        = ImVec4(0.240f, 0.360f, 0.840f, 1.00f);
        c[ImGuiCol_TabHovered]       = ImVec4(0.340f, 0.460f, 0.900f, 0.90f);
        c[ImGuiCol_SliderGrab]       = ImVec4(0.240f, 0.360f, 0.840f, 1.00f);
        c[ImGuiCol_CheckMark]        = ImVec4(0.240f, 0.360f, 0.840f, 1.00f);
        return;
    }

    ImGui::StyleColorsDark();
    ImPlot::StyleColorsDark();
    ImVec4* c = st.Colors;

    if (themeIdx == 2) {
        // Тема 2: Phosphor Scope (классический люминофорный осциллограф)
        c[ImGuiCol_WindowBg]         = ImVec4(0.035f, 0.055f, 0.045f, 1.00f);
        c[ImGuiCol_ChildBg]          = ImVec4(0.052f, 0.082f, 0.066f, 1.00f);
        c[ImGuiCol_Border]           = ImVec4(0.110f, 0.310f, 0.210f, 0.85f);
        c[ImGuiCol_FrameBg]          = ImVec4(0.075f, 0.130f, 0.100f, 1.00f);
        c[ImGuiCol_FrameBgHovered]   = ImVec4(0.105f, 0.195f, 0.145f, 1.00f);
        c[ImGuiCol_Button]           = ImVec4(0.095f, 0.380f, 0.230f, 0.90f);
        c[ImGuiCol_ButtonHovered]    = ImVec4(0.135f, 0.520f, 0.310f, 1.00f);
        c[ImGuiCol_ButtonActive]     = ImVec4(0.075f, 0.300f, 0.180f, 1.00f);
        c[ImGuiCol_SliderGrab]       = ImVec4(0.220f, 0.950f, 0.560f, 1.00f);
        c[ImGuiCol_CheckMark]        = ImVec4(0.220f, 0.950f, 0.560f, 1.00f);
        c[ImGuiCol_Tab]              = ImVec4(0.068f, 0.125f, 0.095f, 1.00f);
        c[ImGuiCol_TabActive]        = ImVec4(0.105f, 0.420f, 0.255f, 1.00f);
        c[ImGuiCol_TabHovered]       = ImVec4(0.135f, 0.500f, 0.300f, 0.90f);
        return;
    }

    // Тема 0 (по умолчанию): Carbon Violet (графит + электрический фиолетовый + мята + янтарь)
    c[ImGuiCol_WindowBg]        = ImVec4(0.062f, 0.058f, 0.090f, 1.00f);
    c[ImGuiCol_ChildBg]         = ImVec4(0.092f, 0.088f, 0.132f, 1.00f);
    c[ImGuiCol_Border]          = ImVec4(0.220f, 0.195f, 0.340f, 0.90f);
    c[ImGuiCol_FrameBg]         = ImVec4(0.135f, 0.128f, 0.195f, 1.00f);
    c[ImGuiCol_FrameBgHovered]  = ImVec4(0.185f, 0.172f, 0.268f, 1.00f);
    c[ImGuiCol_FrameBgActive]   = ImVec4(0.320f, 0.220f, 0.580f, 1.00f);
    c[ImGuiCol_Header]          = ImVec4(0.320f, 0.230f, 0.580f, 0.72f);
    c[ImGuiCol_HeaderHovered]   = ImVec4(0.420f, 0.300f, 0.740f, 0.88f);
    c[ImGuiCol_HeaderActive]    = ImVec4(0.490f, 0.350f, 0.860f, 1.00f);
    c[ImGuiCol_Button]          = ImVec4(0.360f, 0.260f, 0.660f, 0.90f);
    c[ImGuiCol_ButtonHovered]   = ImVec4(0.460f, 0.340f, 0.800f, 1.00f);
    c[ImGuiCol_ButtonActive]    = ImVec4(0.280f, 0.200f, 0.540f, 1.00f);
    c[ImGuiCol_SliderGrab]      = ImVec4(0.650f, 0.520f, 0.980f, 0.96f);
    c[ImGuiCol_SliderGrabActive]= ImVec4(0.760f, 0.660f, 1.000f, 1.00f);
    c[ImGuiCol_CheckMark]       = ImVec4(0.220f, 0.920f, 0.740f, 1.00f);
    c[ImGuiCol_Tab]             = ImVec4(0.125f, 0.118f, 0.182f, 1.00f);
    c[ImGuiCol_TabHovered]      = ImVec4(0.440f, 0.320f, 0.780f, 0.90f);
    c[ImGuiCol_TabActive]       = ImVec4(0.360f, 0.260f, 0.660f, 1.00f);
    c[ImGuiCol_Separator]       = ImVec4(0.230f, 0.205f, 0.350f, 0.85f);
}

void drawKpiCard(const char* id, const char* title, const std::string& value,
                 const std::string& sub, ImVec4 accent, float width) {
    ImGui::BeginChild(id, ImVec2(width, 54.0f), true, ImGuiWindowFlags_NoScrollbar);
    ImGui::TextDisabled("%s", title);
    ImGui::TextColored(accent, "%s", value.c_str());
    if (!sub.empty()) {
        ImGui::SameLine();
        ImGui::TextDisabled("%s", sub.c_str());
    }
    ImGui::EndChild();
}

void renderTimePlot(const std::vector<float>& procI, const std::vector<float>& procQ,
                    const std::vector<float>& magBuf, ImVec2 size) {
    if (ImPlot::BeginPlot("Сигнал во времени (I, Q, |z|)", size)) {
        ImPlot::SetupAxes("Отсчёты", "Амплитуда");
        ImPlot::SetupAxisLimits(ImAxis_X1, 0, VIEW_SAMPLES, ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -2200, 2200, ImGuiCond_Once);

        ImPlot::SetNextLineStyle(ImVec4(0.22f, 0.74f, 0.97f, 0.92f), 1.3f); // Sky
        ImPlot::PlotLine("I (In-Phase)", procI.data(), VIEW_SAMPLES);

        ImPlot::SetNextLineStyle(ImVec4(0.98f, 0.45f, 0.38f, 0.90f), 1.3f); // Coral
        ImPlot::PlotLine("Q (Quadrature)", procQ.data(), VIEW_SAMPLES);

        ImPlot::SetNextLineStyle(ImVec4(0.18f, 0.85f, 0.65f, 0.96f), 1.6f); // Emerald
        ImPlot::PlotLine("|z| (Огибающая)", magBuf.data(), VIEW_SAMPLES);
        ImPlot::EndPlot();
    }
}

void renderPolarPlot(const std::vector<float>& procI, const std::vector<float>& procQ,
                     const std::vector<float>& symI, const std::vector<float>& symQ,
                     bool showAll, bool showSymbols, ImVec2 size) {
    if (ImPlot::BeginPlot("Полярное созвездие I/Q (Gardner CDR)", size, ImPlotFlags_Equal)) {
        ImPlot::SetupAxes("I (In-Phase)", "Q (Quadrature)");
        ImPlot::SetupAxisLimits(ImAxis_X1, -2200, 2200, ImGuiCond_Once);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -2200, 2200, ImGuiCond_Once);

        drawPolarGrid();

        if (showAll) {
            ImPlot::SetNextMarkerStyle(ImPlotMarker_Circle, 1.8f, ImVec4(0.38f, 0.64f, 0.98f, 0.30f), IMPLOT_AUTO);
            ImPlot::PlotScatter("Все отсчёты (после фильтра)", procI.data(), procQ.data(), VIEW_SAMPLES);
        }
        if (showSymbols && !symI.empty()) {
            ImPlot::SetNextMarkerStyle(ImPlotMarker_Circle, 3.3f, ImVec4(0.96f, 0.68f, 0.16f, 0.96f), IMPLOT_AUTO);
            ImPlot::PlotScatter("Стробы символов (CDR)", symI.data(), symQ.data(), static_cast<int>(symI.size()));
        }
        ImPlot::EndPlot();
    }
}

void renderWaterfallPlot(const std::vector<float>& wfData, ImPlotColormap cmap,
                         float wfScaleMax, float width, float height) {
    ImPlot::PushColormap(cmap);
    if (ImPlot::BeginPlot("Водопад (Waterfall)", ImVec2(width, height))) {
        ImPlot::SetupAxes("Окно сигнала", "История кадров", ImPlotAxisFlags_Lock, ImPlotAxisFlags_Lock);
        ImPlot::SetupAxisLimits(ImAxis_X1, 0, WF_COLS, ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, 0, WF_ROWS, ImGuiCond_Always);
        ImPlot::PlotHeatmap("##wf", wfData.data(), WF_ROWS, WF_COLS, 0.0, wfScaleMax, nullptr,
                            ImPlotPoint(0, 0), ImPlotPoint(WF_COLS, WF_ROWS));
        ImPlot::EndPlot();
    }
    ImGui::SameLine();
    ImPlot::ColormapScale("##wf_scale", 0.0, wfScaleMax, ImVec2(64, height));
    ImPlot::PopColormap();
}

} // namespace

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;

    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_TIMER) != 0) {
        std::fprintf(stderr, "SDL_Init error: %s\n", SDL_GetError());
        return 1;
    }

    const char* glslVersion = "#version 130";
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, 0);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);

    SDL_Window* window = SDL_CreateWindow(
        "PracticeSDR Studio — ADALM-Pluto Workspace (ImGui + ImPlot + Gardner CDR)",
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, 1540, 930,
        SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI
    );
    if (!window) {
        std::fprintf(stderr, "SDL_CreateWindow error: %s\n", SDL_GetError());
        SDL_Quit();
        return 1;
    }

    SDL_GLContext glCtx = SDL_GL_CreateContext(window);
    SDL_GL_MakeCurrent(window, glCtx);
    SDL_GL_SetSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    int themeIdx = 0;
    applyStudioTheme(themeIdx);

    ImGuiIO& io = ImGui::GetIO();
    const char* fontCandidates[] = {
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
        "/usr/share/fonts/TTF/DejaVuSans.ttf",
        "C:/Windows/Fonts/segoeui.ttf"
    };
    for (const char* path : fontCandidates) {
        if (FILE* f = std::fopen(path, "rb")) {
            std::fclose(f);
            io.Fonts->AddFontFromFileTTF(path, 15.0f, nullptr, io.Fonts->GetGlyphRangesCyrillic());
            break;
        }
    }

    ImGui_ImplSDL2_InitForOpenGL(window, glCtx);
    ImGui_ImplOpenGL3_Init(glslVersion);

    std::thread worker(sdrWorkerLoop);

    enum class SourceMode { LiveSdr = 0, PcmFile = 1, OfflineSim = 2 };
    SourceMode sourceMode = SourceMode::LiveSdr;

    bool paused = false;
    bool cfoSyncEnabled = true;
    bool alignBpskAxis = true;
    int preambleL = 1; // Параметр L из задания (1 или 2 символа)
    float testCfoHz = 0.0f;
    bool rxMatchedFilter = true;
    bool autoGardner = true;
    bool polarShowAll = true;
    bool polarShowSymbols = true;
    int manualPhase = 9;
    float playbackSpeed = 0.50f;
    float wfGamma = 0.85f;
    float wfScaleMax = 1800.0f;
    int wfColormapIdx = 0;

    char pcmPath[256] = "rxdata.pcm";
    std::vector<float> fileI;
    std::vector<float> fileQ;
    double exactOffset = 0.0;
    int peakOffset = 0;

    std::vector<float> viewI(VIEW_SAMPLES, 0.0f);
    std::vector<float> viewQ(VIEW_SAMPLES, 0.0f);
    std::vector<float> cfoInI(VIEW_SAMPLES, 0.0f);
    std::vector<float> cfoInQ(VIEW_SAMPLES, 0.0f);
    std::vector<float> cfoOutI(VIEW_SAMPLES, 0.0f);
    std::vector<float> cfoOutQ(VIEW_SAMPLES, 0.0f);
    std::vector<float> procI(VIEW_SAMPLES, 0.0f);
    std::vector<float> procQ(VIEW_SAMPLES, 0.0f);
    std::vector<float> magBuf(VIEW_SAMPLES, 0.0f);
    std::vector<float> symI;
    std::vector<float> symQ;
    std::vector<float> wfData(WF_ROWS * WF_COLS, 0.0f);

    sdr::PreambleFreqSync freqSync(sdr::PREAMBLE_NT_DEFAULT, 1920, SAMPLE_RATE, 10);
    sdr::FreqSyncStats freqStats;
    float cdrIntegrator = 0.0f;
    float cdrPhaseOffset = 0.0f;
    CdrTelemetry cdrTel;

    const ImPlotColormap colormaps[] = {
        ImPlotColormap_Viridis,
        ImPlotColormap_Plasma,
        ImPlotColormap_Hot,
        ImPlotColormap_Jet,
        ImPlotColormap_Deep,
        ImPlotColormap_Greys
    };
    const char* colormapNames[] = {
        "Viridis (фиолет -> зелёный -> жёлтый)",
        "Plasma (синий -> пурпурный -> жёлтый)",
        "Hot (чёрный -> красный -> белый)",
        "Jet (синий -> голубой -> красный)",
        "Deep (тёмно-синий -> бирюзовый)",
        "Greys (оттенки серого)"
    };

    pushLog("PracticeSDR Studio запущен. Антидребезг железа: 300 мс, сброс RX: 8 буферов.");

    bool quit = false;
    while (!quit) {
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            ImGui_ImplSDL2_ProcessEvent(&ev);
            if (ev.type == SDL_QUIT) quit = true;
            if (ev.type == SDL_KEYDOWN && ev.key.keysym.sym == SDLK_SPACE && !io.WantTextInput) {
                paused = !paused;
            }
        }

        bool needWfPush = false;
        if (sourceMode == SourceMode::LiveSdr) {
            if (!paused && g_hasLiveFrame.exchange(false)) {
                std::lock_guard<std::mutex> lock(g_liveMutex);
                viewI = g_liveI;
                viewQ = g_liveQ;
                needWfPush = true;
            }
        } else if (!fileI.empty() && fileI.size() >= VIEW_SAMPLES) {
            const size_t maxOffset = fileI.size() - VIEW_SAMPLES;
            if (!paused) {
                const double step = static_cast<double>(BASE_STEP_AT_2X) * (playbackSpeed / 2.0);
                exactOffset += step;
                if (exactOffset > static_cast<double>(maxOffset)) {
                    exactOffset = 0.0;
                }
                needWfPush = true;
            }
            const size_t off = std::min(static_cast<size_t>(exactOffset), maxOffset);
            std::copy(fileI.begin() + off, fileI.begin() + off + VIEW_SAMPLES, viewI.begin());
            std::copy(fileQ.begin() + off, fileQ.begin() + off + VIEW_SAMPLES, viewQ.begin());
        }

        // Искусственный тестовый сдвиг частоты (если задан ползунком)
        if (std::fabs(testCfoHz) > 0.5f) {
            const double step = 2.0 * 3.14159265358979323846 * static_cast<double>(testCfoHz) / SAMPLE_RATE;
            for (int i = 0; i < VIEW_SAMPLES; ++i) {
                const double ang = step * static_cast<double>(i);
                const float c = static_cast<float>(std::cos(ang));
                const float s = static_cast<float>(std::sin(ang));
                cfoInI[i] = viewI[i] * c - viewQ[i] * s;
                cfoInQ[i] = viewI[i] * s + viewQ[i] * c;
            }
        } else {
            cfoInI = viewI;
            cfoInQ = viewQ;
        }

        // Частотная синхронизация по периодической преамбуле (до согласованного фильтра!)
        freqSync.processBlock(cfoInI, cfoInQ, cfoOutI, cfoOutQ,
                              cfoSyncEnabled, alignBpskAxis && (g_radio.modulation.load() == 0));
        freqStats = freqSync.stats();

        if (rxMatchedFilter) {
            applyMatchedFilter(cfoOutI, cfoOutQ, procI, procQ, SAMPLES_PER_BIT);
        } else {
            procI = cfoOutI;
            procQ = cfoOutQ;
        }

        float peakMag = 0.0f;
        double sumPower = 0.0;
        for (int i = 0; i < VIEW_SAMPLES; ++i) {
            const float m = std::hypot(procI[i], procQ[i]);
            magBuf[i] = m;
            if (m > peakMag) peakMag = m;
            sumPower += static_cast<double>(m) * static_cast<double>(m);
        }
        const float rmsPower = static_cast<float>(std::sqrt(sumPower / VIEW_SAMPLES));
        const float powerDbfs = 20.0f * std::log10(std::max(rmsPower, 1e-3f) / 2048.0f);

        if (needWfPush) {
            pushWaterfallRow(wfData, magBuf, wfGamma, wfScaleMax);
        }

        if (autoGardner) {
            cdrTel = runGardnerCdr(procI, procQ, symI, symQ, SAMPLES_PER_BIT, cdrIntegrator, cdrPhaseOffset);
        } else {
            symI.clear();
            symQ.clear();
            for (int i = manualPhase; i < VIEW_SAMPLES; i += SAMPLES_PER_BIT) {
                symI.push_back(procI[i]);
                symQ.push_back(procQ[i]);
            }
            cdrTel.locked = false;
            cdrTel.lockedPhase = static_cast<float>(manualPhase);
            cdrTel.meanTedError = 0.0f;
            cdrTel.activeSymbols = static_cast<int>(symI.size());
        }

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplSDL2_NewFrame();
        ImGui::NewFrame();

        ImGui::SetNextWindowPos(ImVec2(0, 0));
        ImGui::SetNextWindowSize(io.DisplaySize);
        ImGui::Begin("Root", nullptr,
                     ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                     ImGuiWindowFlags_NoBringToFrontOnFocus);

        
        // Верхняя приборная лента (Command Ribbon) + 4 KPI-карточки
        {
            ImVec4 statusCol(0.65f, 0.52f, 0.98f, 1.0f);
            std::string statusText;
            if (sourceMode == SourceMode::LiveSdr) {
                if (!g_radio.running.load()) {
                    statusText = "SDR ОЖИДАНИЕ";
                    statusCol = ImVec4(0.96f, 0.68f, 0.16f, 1.0f);
                } else if (g_radio.txEnabled.load() && g_radio.radioMode.load() == 2) {
                    statusText = "SDR ДУПЛЕКС";
                    statusCol = ImVec4(0.18f, 0.88f, 0.66f, 1.0f);
                } else if (g_radio.radioMode.load() == 1) {
                    statusText = g_radio.txEnabled.load() ? "SDR TX" : "SDR TX ПАУЗА";
                    statusCol = ImVec4(0.96f, 0.68f, 0.16f, 1.0f);
                } else {
                    statusText = "SDR RX";
                    statusCol = ImVec4(0.22f, 0.78f, 0.98f, 1.0f);
                }
            } else if (sourceMode == SourceMode::PcmFile) {
                statusText = paused ? "PCM ПАУЗА" : "PCM ИГРАЕТ";
                statusCol = paused ? ImVec4(0.96f, 0.68f, 0.16f, 1.0f) : ImVec4(0.22f, 0.78f, 0.98f, 1.0f);
            } else {
                statusText = paused ? "SIM ПАУЗА" : "SIM BPSK/QPSK";
                statusCol = ImVec4(0.76f, 0.56f, 0.98f, 1.0f);
            }

            ImGui::BeginChild("TopRibbon", ImVec2(0, 40), true, ImGuiWindowFlags_NoScrollbar);
            ImGui::TextColored(ImVec4(0.65f, 0.52f, 0.98f, 1.0f), "PRAC // SDR STUDIO");
            ImGui::SameLine(0.0f, 12.0f);
            ImGui::TextColored(statusCol, "[%s]", statusText.c_str());
            ImGui::SameLine(0.0f, 16.0f);

            if (ImGui::Button("Старт SDR")) {
                sourceMode = SourceMode::LiveSdr;
                g_radio.txEnabled.store(true);
                g_radio.running.store(true);
            }
            ImGui::SameLine();
            if (ImGui::Button("Стоп")) {
                g_radio.running.store(false);
            }
            ImGui::SameLine();
            if (ImGui::Button("Стоп TX")) {
                g_radio.txEnabled.store(false);
                pushLog("TX остановлен (RX продолжает работу).");
            }
            ImGui::SameLine(0.0f, 16.0f);
            if (ImGui::Button("PCM")) {
                g_radio.running.store(false);
                if (loadPcmFile(pcmPath, fileI, fileQ)) {
                    sourceMode = SourceMode::PcmFile;
                    exactOffset = 0.0;
                    float bestMag = 0.0f;
                    peakOffset = 0;
                    for (size_t i = 0; i + VIEW_SAMPLES < fileI.size(); i += 200) {
                        const float m = std::hypot(fileI[i], fileQ[i]);
                        if (m > bestMag) {
                            bestMag = m;
                            peakOffset = static_cast<int>(i);
                        }
                    }
                    rebuildWaterfallHistory(fileI, fileQ, 0, BASE_STEP_AT_2X * (playbackSpeed / 2.0f),
                                            wfGamma, wfScaleMax, wfData);
                }
            }
            ImGui::SameLine();
            if (ImGui::Button("Симуляция")) {
                g_radio.running.store(false);
                std::string msg;
                {
                    std::lock_guard<std::mutex> lock(g_radio.cfgMutex);
                    msg = g_radio.txText;
                }
                generateOfflineStream(msg, g_radio.txPulseShaping.load(),
                                      g_radio.modulation.load(), g_radio.txAmplitude.load(),
                                      fileI, fileQ);
                sourceMode = SourceMode::OfflineSim;
                exactOffset = 0.0;
                peakOffset = 1920;
                rebuildWaterfallHistory(fileI, fileQ, 0, BASE_STEP_AT_2X * (playbackSpeed / 2.0f),
                                        wfGamma, wfScaleMax, wfData);
                pushLog("Запущена офлайн-симуляция (CFO=480 Гц).");
            }
            ImGui::SameLine(0.0f, 16.0f);
            if (ImGui::Button(paused ? "Продолжить [Пробел]" : "Пауза [Пробел]")) {
                paused = !paused;
            }
            ImGui::SameLine();
            if (ImGui::Button("Сброс WF")) {
                wfData.assign(WF_ROWS * WF_COLS, 0.0f);
            }
            ImGui::EndChild();

            // Ряд из 4 KPI-карточек телеметрии
            const float totalW = ImGui::GetContentRegionAvail().x;
            const float cardW = (totalW - 24.0f) / 4.0f;
            char buf1[64], buf2[64], buf3[64], buf4[64];
            std::snprintf(buf1, sizeof(buf1), "%.3f / %.3f МГц",
                          g_radio.rxFreqHz.load() / 1e6, g_radio.txFreqHz.load() / 1e6);
            std::snprintf(buf2, sizeof(buf2), "%.0f  (%.1f дБFS)", peakMag, powerDbfs);
            std::snprintf(buf3, sizeof(buf3), "%+.1f Гц (%s)",
                          freqStats.locked ? freqStats.cfoHz : static_cast<double>(cdrTel.estimatedCfoHz),
                          freqStats.locked ? (cfoSyncEnabled ? "КОМП." : "ЗАХВ.") : "ПОИСК");
            std::snprintf(buf4, sizeof(buf4), "%s  (TED %.3f)",
                          cdrTel.locked ? "ЗАХВАТ" : "ПОИСК", cdrTel.meanTedError);

            drawKpiCard("kpi1", "ЧАСТОТЫ RX / TX", buf1, "", ImVec4(0.22f, 0.78f, 0.98f, 1.0f), cardW);
            ImGui::SameLine();
            drawKpiCard("kpi2", "УРОВЕНЬ СИГНАЛА (|z|)", buf2, "", ImVec4(0.18f, 0.88f, 0.66f, 1.0f), cardW);
            ImGui::SameLine();
            drawKpiCard("kpi3", "ОЦЕНКА CFO", buf3, "", ImVec4(0.65f, 0.52f, 0.98f, 1.0f), cardW);
            ImGui::SameLine();
            drawKpiCard("kpi4", "GARDNER CDR", buf4, "",
                        cdrTel.locked ? ImVec4(0.18f, 0.88f, 0.66f, 1.0f) : ImVec4(0.96f, 0.68f, 0.16f, 1.0f),
                        cardW);
        }

        const float mainH = ImGui::GetContentRegionAvail().y - 30.0f;
        const float inspectorW = 355.0f;
        const float workspaceW = ImGui::GetContentRegionAvail().x - inspectorW - 8.0f;

        
        // Левая основная область графиков (асимметричный дашборд + вкладки)
        
        ImGui::BeginChild("Workspace", ImVec2(workspaceW, mainH), true);
        if (ImGui::BeginTabBar("MainTabs")) {
            if (ImGui::BeginTabItem("Панель приборов")) {
                const ImVec2 avail = ImGui::GetContentRegionAvail();
                const float leftColW = avail.x * 0.58f;
                const float rightColW = avail.x - leftColW - 8.0f;
                const float topH = avail.y * 0.52f;
                const float botH = avail.y - topH - 6.0f;

                ImGui::BeginChild("LeftCharts", ImVec2(leftColW, avail.y), false);
                renderTimePlot(procI, procQ, magBuf, ImVec2(-1, topH));
                renderWaterfallPlot(wfData, colormaps[wfColormapIdx], wfScaleMax, leftColW - 72.0f, botH);
                ImGui::EndChild();

                ImGui::SameLine();

                ImGui::BeginChild("RightHero", ImVec2(rightColW, avail.y), false);
                renderPolarPlot(procI, procQ, symI, symQ, polarShowAll, polarShowSymbols,
                                ImVec2(-1, avail.y - 34.0f));
                ImGui::TextDisabled("Фаза: %.2f | Шаг: %.4f | Активных симв.: %d",
                                    cdrTel.lockedPhase, cdrTel.symbolStep, cdrTel.activeSymbols);
                ImGui::EndChild();
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Осциллограмма")) {
                const ImVec2 avail = ImGui::GetContentRegionAvail();
                renderTimePlot(procI, procQ, magBuf, avail);
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Созвездие I/Q")) {
                ImGui::Checkbox("Все отсчёты", &polarShowAll);
                ImGui::SameLine();
                ImGui::Checkbox("Стробы CDR", &polarShowSymbols);
                const ImVec2 avail = ImGui::GetContentRegionAvail();
                renderPolarPlot(procI, procQ, symI, symQ, polarShowAll, polarShowSymbols, avail);
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Водопад")) {
                const ImVec2 avail = ImGui::GetContentRegionAvail();
                renderWaterfallPlot(wfData, colormaps[wfColormapIdx], wfScaleMax, avail.x - 76.0f, avail.y);
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Отладка потока")) {
                ImGui::TextColored(ImVec4(0.65f, 0.52f, 0.98f, 1.0f), "Счётчики потока SoapySDR");
                ImGui::Separator();
                ImGui::Columns(2, "diag_cols", false);
                ImGui::Text("RX буферов принято:  %llu", static_cast<unsigned long long>(g_radio.rxOkCount.load()));
                ImGui::Text("Ошибок readStream:   %llu", static_cast<unsigned long long>(g_radio.rxErrCount.load()));
                ImGui::Text("TX буферов послано:  %llu", static_cast<unsigned long long>(g_radio.txOkCount.load()));
                ImGui::Text("TX Failed:           %llu", static_cast<unsigned long long>(g_radio.txFailCount.load()));
                ImGui::NextColumn();
                ImGui::Text("Вызовов железа (HW): %llu", static_cast<unsigned long long>(g_radio.hwApplyCount.load()));
                ImGui::Text("Сбросов RX (8 буф.): %llu", static_cast<unsigned long long>(g_radio.rxFlushCount.load()));
                ImGui::Text("Пик |z| / Мощность:  %.1f / %.1f дБFS", peakMag, powerDbfs);
                ImGui::Text("Оценка CFO (симв.):  %+.1f Гц (%.3f кГц)", cdrTel.estimatedCfoHz, cdrTel.estimatedCfoHz / 1000.0f);
                ImGui::Columns(1);

                ImGui::Spacing();
                ImGui::TextColored(ImVec4(0.65f, 0.52f, 0.98f, 1.0f), "Частотная синхронизация по преамбуле (Nt = 160)");
                ImGui::Separator();
                ImGui::Text("Статус: %s | L=%d симв. | Сдвиг: %+.2f Гц (eps = %+.6f) | Качество: %.3f | Преамбул: %llu",
                            freqStats.locked ? "ЗАХВАТ" : "ПОИСК",
                            preambleL, freqStats.cfoHz, freqStats.eps, freqStats.lastQuality,
                            static_cast<unsigned long long>(freqStats.preamblesFound));

                ImGui::Spacing();
                ImGui::TextColored(ImVec4(0.65f, 0.52f, 0.98f, 1.0f), "Символьная синхронизация (Gardner CDR)");
                ImGui::Separator();
                ImGui::Text("Статус: %s | Фаза: %.3f | Шаг: %.4f отсч. | Ошибка TED: %.4f | Символов: %d",
                            cdrTel.locked ? "ЗАХВАТ" : "ПОИСК",
                            cdrTel.lockedPhase, cdrTel.symbolStep, cdrTel.meanTedError, cdrTel.activeSymbols);

                ImGui::Spacing();
                if (ImGui::Button("Сбросить счётчики")) g_radio.resetStats();
                ImGui::SameLine();
                if (ImGui::Button("Сбросить CFO")) freqSync.reset();
                ImGui::SameLine();
                if (ImGui::Button("Очистить журнал")) {
                    std::lock_guard<std::mutex> lock(g_logMutex);
                    g_eventLog.clear();
                }

                ImGui::Spacing();
                ImGui::TextColored(ImVec4(0.65f, 0.52f, 0.98f, 1.0f), "Журнал событий");
                ImGui::BeginChild("DebugLogScroll", ImVec2(0, 0), true);
                {
                    std::lock_guard<std::mutex> lock(g_logMutex);
                    for (const auto& line : g_eventLog) {
                        ImGui::TextUnformatted(line.c_str());
                    }
                }
                ImGui::EndChild();
                ImGui::EndTabItem();
            }

            ImGui::EndTabBar();
        }
        ImGui::EndChild();

        ImGui::SameLine();

        
        // Правая компактная панель инспектора с 3 вкладками (Радио / ЦОС / Вид)
        
        ImGui::BeginChild("Inspector", ImVec2(inspectorW, mainH), true);
        if (ImGui::BeginTabBar("InspectorTabs")) {
            if (ImGui::BeginTabItem("Радио")) {
                int radioMode = g_radio.radioMode.load();
                const char* modeItems[] = {"Приём (RX)", "Передача (TX)", "Дуплекс (TX + RX)"};
                if (ImGui::Combo("Режим", &radioMode, modeItems, 3)) {
                    g_radio.radioMode.store(radioMode);
                }

                bool lb = g_radio.loopback.load();
                if (ImGui::Checkbox("Внутренняя петля (loopback)", &lb)) {
                    g_radio.loopback.store(lb);
                }

                {
                    std::lock_guard<std::mutex> lock(g_radio.cfgMutex);
                    ImGui::InputText("URI / USB", g_radio.uri, sizeof(g_radio.uri));
                    if (ImGui::SmallButton("usb:")) std::snprintf(g_radio.uri, sizeof(g_radio.uri), "usb:");
                    ImGui::SameLine();
                    if (ImGui::SmallButton("192.168.2.1")) std::snprintf(g_radio.uri, sizeof(g_radio.uri), "192.168.2.1");

                    if (ImGui::InputText("Текст TX", g_radio.txText, sizeof(g_radio.txText))) {
                        g_radio.txRebuildNeeded.store(true);
                    }
                }

                int mod = g_radio.modulation.load();
                const char* modItems[] = {"BPSK", "QPSK"};
                if (ImGui::Combo("Модуляция", &mod, modItems, 2)) {
                    g_radio.modulation.store(mod);
                    g_radio.txRebuildNeeded.store(true);
                }

                int txAmp = g_radio.txAmplitude.load();
                if (sliderIntDoubleClick("Амплитуда TX", &txAmp, 100, 2047)) {
                    g_radio.txAmplitude.store(txAmp);
                    g_radio.txRebuildNeeded.store(true);
                }

                ImGui::Separator();
                ImGui::TextDisabled("Железо AD9361 (антидребезг 300 мс, 2x клик = ввод)");

                float rxG = g_radio.rxGain.load();
                if (sliderFloatDoubleClick("RX Gain", &rxG, 0.0f, 70.0f, "%.1f дБ")) {
                    g_radio.rxGain.store(rxG);
                    g_radio.gainChangedAtMs.store(nowMs());
                    g_radio.gainPending.store(true);
                }
                float txG = g_radio.txGain.load();
                if (sliderFloatDoubleClick("TX Power", &txG, -80.0f, 0.0f, "%.1f дБ")) {
                    g_radio.txGain.store(txG);
                    g_radio.gainChangedAtMs.store(nowMs());
                    g_radio.gainPending.store(true);
                }
                float rxFreqMhz = static_cast<float>(g_radio.rxFreqHz.load() / 1e6);
                if (sliderFloatDoubleClick("RX Freq", &rxFreqMhz, 70.0f, 6000.0f, "%.3f МГц")) {
                    g_radio.rxFreqHz.store(static_cast<double>(rxFreqMhz) * 1e6);
                    g_radio.freqChangedAtMs.store(nowMs());
                    g_radio.freqPending.store(true);
                }
                float txFreqMhz = static_cast<float>(g_radio.txFreqHz.load() / 1e6);
                if (sliderFloatDoubleClick("TX Freq", &txFreqMhz, 70.0f, 6000.0f, "%.3f МГц")) {
                    g_radio.txFreqHz.store(static_cast<double>(txFreqMhz) * 1e6);
                    g_radio.freqChangedAtMs.store(nowMs());
                    g_radio.freqPending.store(true);
                }

                if (ImGui::SmallButton("TX = RX")) {
                    g_radio.txFreqHz.store(g_radio.rxFreqHz.load());
                    g_radio.freqChangedAtMs.store(nowMs());
                    g_radio.freqPending.store(true);
                }
                ImGui::SameLine();
                if (ImGui::SmallButton("800 МГц")) {
                    g_radio.rxFreqHz.store(800e6);
                    g_radio.txFreqHz.store(800e6);
                    g_radio.freqChangedAtMs.store(nowMs());
                    g_radio.freqPending.store(true);
                }
                if (g_radio.gainPending.load() || g_radio.freqPending.load()) {
                    ImGui::TextColored(ImVec4(0.96f, 0.68f, 0.16f, 1.0f), "Ожидание 300 мс перед записью...");
                }
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("ЦОС / Файл")) {
                ImGui::Checkbox("Частотная синхронизация (CFO)", &cfoSyncEnabled);
                ImGui::Checkbox("Выравнивание фазы BPSK на ось I", &alignBpskAxis);
                const char* lItems[] = {"L = 0 симв.", "L = 1 симв. (по заданию)", "L = 2 симв. (по заданию)"};
                if (ImGui::Combo("Параметр L", &preambleL, lItems, 3)) {
                    freqSync.setSkip(preambleL * SAMPLES_PER_BIT);
                }
                sliderFloatDoubleClick("Тест CFO (Гц)", &testCfoHz, -2500.0f, 2500.0f, "%+.0f Гц");
                ImGui::TextColored(
                    freqStats.locked ? ImVec4(0.18f, 0.88f, 0.66f, 1.0f) : ImVec4(0.96f, 0.68f, 0.16f, 1.0f),
                    "CFO: %s | %+.1f Гц | Кач: %.2f | Преамб: %llu",
                    freqStats.locked ? "ЗАХВАТ" : "ПОИСК",
                    freqStats.cfoHz, freqStats.lastQuality,
                    static_cast<unsigned long long>(freqStats.preamblesFound));

                ImGui::Separator();
                bool txConv = g_radio.txPulseShaping.load();
                if (ImGui::Checkbox("Свёртка TX (импульсный фильтр)", &txConv)) {
                    g_radio.txPulseShaping.store(txConv);
                    g_radio.txRebuildNeeded.store(true);
                }
                ImGui::Checkbox("Свёртка RX (согласованный фильтр)", &rxMatchedFilter);
                ImGui::Checkbox("Авто-синхронизация (Gardner CDR)", &autoGardner);

                if (!autoGardner) {
                    sliderIntDoubleClick("Ручная фаза", &manualPhase, 0, SAMPLES_PER_BIT - 1);
                } else {
                    ImGui::TextColored(
                        cdrTel.locked ? ImVec4(0.18f, 0.88f, 0.66f, 1.0f) : ImVec4(0.96f, 0.68f, 0.16f, 1.0f),
                        "CDR: %s | Фаза %.2f | TED %.3f",
                        cdrTel.locked ? "ЗАХВАТ" : "ПОИСК", cdrTel.lockedPhase, cdrTel.meanTedError);
                }

                ImGui::Separator();
                ImGui::TextDisabled("Воспроизведение PCM / Симуляции");
                ImGui::InputText("Путь PCM", pcmPath, sizeof(pcmPath));

                if (sourceMode != SourceMode::LiveSdr && fileI.size() >= VIEW_SAMPLES) {
                    sliderFloatDoubleClick("Скорость", &playbackSpeed, 0.05f, 2.00f, "%.2fx");
                    const int maxOff = static_cast<int>(fileI.size() - VIEW_SAMPLES);
                    int curOff = static_cast<int>(exactOffset);
                    bool scrubbed = false;

                    if (sliderIntDoubleClick("Весь файл", &curOff, 0, maxOff)) {
                        exactOffset = static_cast<double>(curOff);
                        scrubbed = true;
                    }
                    const int zoneMin = std::max(0, peakOffset - 6000);
                    const int zoneMax = std::min(maxOff, peakOffset + 12000);
                    int fineOff = std::clamp(curOff, zoneMin, zoneMax);
                    if (sliderIntDoubleClick("Зона пакета", &fineOff, zoneMin, zoneMax)) {
                        exactOffset = static_cast<double>(fineOff);
                        scrubbed = true;
                    }

                    if (ImGui::SmallButton("В начало")) { exactOffset = 0.0; scrubbed = true; }
                    ImGui::SameLine();
                    if (ImGui::SmallButton("-500")) { exactOffset = std::max(0.0, exactOffset - 500.0); scrubbed = true; }
                    ImGui::SameLine();
                    if (ImGui::SmallButton("К пакету")) { exactOffset = static_cast<double>(std::max(0, peakOffset - 1000)); scrubbed = true; }
                    ImGui::SameLine();
                    if (ImGui::SmallButton("+500")) { exactOffset = std::min(static_cast<double>(maxOff), exactOffset + 500.0); scrubbed = true; }

                    if (scrubbed) {
                        rebuildWaterfallHistory(fileI, fileQ, static_cast<size_t>(exactOffset),
                                                BASE_STEP_AT_2X * (playbackSpeed / 2.0f), wfGamma, wfScaleMax, wfData);
                    }
                } else {
                    ImGui::TextDisabled("Нажмите «PCM» или «Симуляция» сверху для навигации.");
                }
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Вид")) {
                const char* themeNames[] = {
                    "Carbon Violet (Тёмная)",
                    "Nordic Light (Светлая)",
                    "Phosphor Scope (Осциллограф)"
                };
                if (ImGui::Combo("Тема UI", &themeIdx, themeNames, 3)) {
                    applyStudioTheme(themeIdx);
                }

                ImGui::Separator();
                ImGui::TextDisabled("Параметры водопада и созвездия");
                ImGui::Combo("Палитра WF", &wfColormapIdx, colormapNames, 6);
                sliderFloatDoubleClick("Гамма WF", &wfGamma, 0.20f, 2.50f, "%.2f");
                sliderFloatDoubleClick("Порог WF", &wfScaleMax, 200.0f, 2200.0f, "%.0f");
                ImGui::Checkbox("Созвездие: все отсчёты", &polarShowAll);
                ImGui::Checkbox("Созвездие: стробы CDR", &polarShowSymbols);
                ImGui::EndTabItem();
            }

            ImGui::EndTabBar();
        }
        ImGui::EndChild();

        
        // Нижняя строка состояния (Footer Bar)
        
        ImGui::BeginChild("FooterBar", ImVec2(0, 24), true, ImGuiWindowFlags_NoScrollbar);
        ImGui::TextDisabled(
            "RX OK: %llu | RX Err: %llu | TX OK: %llu | TX Fail: %llu | HW calls: %llu | RX flush: %llu | Окно: %d | SPS: %d | FPS: %.0f",
            static_cast<unsigned long long>(g_radio.rxOkCount.load()),
            static_cast<unsigned long long>(g_radio.rxErrCount.load()),
            static_cast<unsigned long long>(g_radio.txOkCount.load()),
            static_cast<unsigned long long>(g_radio.txFailCount.load()),
            static_cast<unsigned long long>(g_radio.hwApplyCount.load()),
            static_cast<unsigned long long>(g_radio.rxFlushCount.load()),
            VIEW_SAMPLES, SAMPLES_PER_BIT, io.Framerate);
        ImGui::EndChild();

        ImGui::End();

        ImGui::Render();
        glViewport(0, 0, static_cast<int>(io.DisplaySize.x), static_cast<int>(io.DisplaySize.y));
        if (themeIdx == 1) {
            glClearColor(0.945f, 0.955f, 0.970f, 1.0f);
        } else if (themeIdx == 2) {
            glClearColor(0.035f, 0.055f, 0.045f, 1.0f);
        } else {
            glClearColor(0.062f, 0.058f, 0.090f, 1.0f);
        }
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        SDL_GL_SwapWindow(window);
    }

    g_radio.running.store(false);
    g_radio.shutdown.store(true);
    if (worker.joinable()) worker.join();

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplSDL2_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();

    SDL_GL_DeleteContext(glCtx);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}
