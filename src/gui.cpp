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

constexpr int SAMPLES_PER_BIT = 10;
constexpr int HEADER_SAMPLES = 6;
constexpr int VIEW_SAMPLES = 8000;
constexpr int WF_ROWS = 120;
constexpr int WF_COLS = 250;
constexpr double SAMPLE_RATE = 1'000'000.0;
constexpr float BASE_STEP_AT_2X = 15.0f;
constexpr float PI_F = 3.14159265358979323846f;

// -----------------------------------------------------------------------------
// Лог событий
// -----------------------------------------------------------------------------
std::mutex g_logMutex;
std::deque<std::string> g_eventLog;

void pushLog(const std::string& msg) {
    std::lock_guard<std::mutex> lock(g_logMutex);
    g_eventLog.push_back(msg);
    if (g_eventLog.size() > 120) {
        g_eventLog.pop_front();
    }
}

// -----------------------------------------------------------------------------
// Состояние управления SDR и буфер живого приёма
// -----------------------------------------------------------------------------
struct RadioState {
    std::atomic<bool> running{false};
    std::atomic<bool> txEnabled{true};
    std::atomic<bool> txPulseShaping{true};
    std::atomic<bool> txRebuildNeeded{false};
    std::atomic<int> radioMode{2}; // 0 = RX, 1 = TX, 2 = Duplex (TX + RX)

    std::atomic<float> rxGain{25.0f};
    std::atomic<float> txGain{-15.0f};
    std::atomic<bool> gainDirty{false};

    std::atomic<double> rxFreqHz{800e6};
    std::atomic<double> txFreqHz{800e6};
    std::atomic<bool> freqDirty{false};

    std::atomic<bool> connected{false};
    std::atomic<bool> shutdown{false};

    std::mutex cfgMutex;
    char uri[128] = "usb:";
    char txText[128] = "PracticeSDR!";
};

RadioState g_radio;
std::mutex g_liveMutex;
std::vector<float> g_liveI(VIEW_SAMPLES, 0.0f);
std::vector<float> g_liveQ(VIEW_SAMPLES, 0.0f);
std::atomic<bool> g_hasLiveFrame{false};

// -----------------------------------------------------------------------------
// Формирование BPSK-кадра и офлайн-симуляция канала
// -----------------------------------------------------------------------------
std::vector<int16_t> buildBpskFrame(const std::string& text, size_t mtu, bool usePulseShaping) {
    std::vector<int16_t> out(mtu * 2, 0);
    if (mtu <= HEADER_SAMPLES) return out;

    out[0] = out[1] = out[10] = out[11] = -1;
    const size_t maxBits = (mtu / 2 - HEADER_SAMPLES) / SAMPLES_PER_BIT;
    const size_t bitCount = std::min(text.size() * 8, maxBits);

    size_t sampleIdx = HEADER_SAMPLES;
    for (size_t b = 0; b < bitCount; ++b) {
        const unsigned char byte = static_cast<unsigned char>(text[b / 8]);
        const bool one = ((byte >> (7 - (b % 8))) & 1) != 0;
        const int16_t amp = one ? -1500 : 1500;
        const int16_t scaled = static_cast<int16_t>(amp << 4);

        if (usePulseShaping) {
            for (int s = 0; s < SAMPLES_PER_BIT && sampleIdx < mtu / 2; ++s, ++sampleIdx) {
                out[2 * sampleIdx] = scaled;
                out[2 * sampleIdx + 1] = 0;
            }
        } else {
            if (sampleIdx < mtu / 2) {
                out[2 * sampleIdx] = scaled;
                out[2 * sampleIdx + 1] = 0;
                ++sampleIdx;
            }
            for (int s = 1; s < SAMPLES_PER_BIT && sampleIdx < mtu / 2; ++s, ++sampleIdx) {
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
                           std::vector<float>& outI, std::vector<float>& outQ) {
    constexpr size_t mtu = 1920;
    constexpr size_t totalFrames = 120;
    auto tx = buildBpskFrame(text, mtu, usePulseShaping);

    const size_t totalSamples = totalFrames * mtu;
    outI.assign(totalSamples, 0.0f);
    outQ.assign(totalSamples, 0.0f);

    std::mt19937 rng(11);
    std::normal_distribution<float> awgn(0.0f, 14.0f);
    constexpr float cfoHz = 320.0f;

    for (size_t f = 0; f < totalFrames; ++f) {
        const bool burstActive = (f % 4 == 1);
        for (size_t i = 0; i < mtu; ++i) {
            const size_t idx = f * mtu + i;
            IQ sample(0.0f, 0.0f);
            if (burstActive) {
                const float phase = 2.0f * PI_F * cfoHz * static_cast<float>(idx / SAMPLE_RATE);
                const IQ src(static_cast<float>(tx[2 * i]), static_cast<float>(tx[2 * i + 1]));
                sample = src * std::polar(0.065f, phase);
            }
            sample += IQ(awgn(rng), awgn(rng));
            outI[idx] = std::clamp(sample.real(), -2047.0f, 2047.0f);
            outQ[idx] = std::clamp(sample.imag(), -2047.0f, 2047.0f);
        }
    }
}

// -----------------------------------------------------------------------------
// Фоновый поток работы с ADALM-Pluto (SoapySDR)
// -----------------------------------------------------------------------------
std::string normalizeUri(const std::string& raw) {
    if (raw.empty()) return "usb:";
    if (raw.find("usb:") == 0 || raw.find("ip:") == 0) return raw;
    return "ip:" + raw;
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
        pushLog("Подключение к PlutoSDR (" + uri + ")...");

        SoapySDRKwargs args = {};
        SoapySDRKwargs_set(&args, "driver", "plutosdr");
        SoapySDRKwargs_set(&args, "uri", uri.c_str());
        SoapySDRKwargs_set(&args, "direct", "1");
        SoapySDRKwargs_set(&args, "timestamp_every", "1920");
        SoapySDRKwargs_set(&args, "loopback", mode == 2 ? "1" : "0");

        SoapySDRDevice* dev = SoapySDRDevice_make(&args);
        SoapySDRKwargs_clear(&args);
        if (!dev) {
            pushLog(std::string("Ошибка подключения: ") + SoapySDRDevice_lastError());
            g_radio.running.store(false);
            g_radio.connected.store(false);
            continue;
        }

        g_radio.connected.store(true);
        pushLog("PlutoSDR подключён успешно.");

        const bool useRx = (mode == 0 || mode == 2);
        const bool useTx = (mode == 1 || mode == 2);

        if (useRx) {
            SoapySDRDevice_setSampleRate(dev, SOAPY_SDR_RX, 0, SAMPLE_RATE);
            SoapySDRDevice_setFrequency(dev, SOAPY_SDR_RX, 0, g_radio.rxFreqHz.load(), nullptr);
            SoapySDRDevice_setGain(dev, SOAPY_SDR_RX, 0, g_radio.rxGain.load());
        }
        if (useTx) {
            SoapySDRDevice_setSampleRate(dev, SOAPY_SDR_TX, 0, SAMPLE_RATE);
            SoapySDRDevice_setFrequency(dev, SOAPY_SDR_TX, 0, g_radio.txFreqHz.load(), nullptr);
            SoapySDRDevice_setGain(dev, SOAPY_SDR_TX, 0, g_radio.txGain.load());
        }

        size_t ch = 0;
        SoapySDRStream* rxStream = useRx
            ? SoapySDRDevice_setupStream(dev, SOAPY_SDR_RX, SOAPY_SDR_CS16, &ch, 1, nullptr)
            : nullptr;
        SoapySDRStream* txStream = useTx
            ? SoapySDRDevice_setupStream(dev, SOAPY_SDR_TX, SOAPY_SDR_CS16, &ch, 1, nullptr)
            : nullptr;

        if ((useRx && !rxStream) || (useTx && !txStream)) {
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
        std::vector<int16_t> txFrame = buildBpskFrame(txText, txMtu, g_radio.txPulseShaping.load());

        std::vector<float> ringI(VIEW_SAMPLES, 0.0f);
        std::vector<float> ringQ(VIEW_SAMPLES, 0.0f);
        int iter = 0;

        while (g_radio.running.load() && !g_radio.shutdown.load()) {
            if (g_radio.gainDirty.exchange(false)) {
                if (useRx) SoapySDRDevice_setGain(dev, SOAPY_SDR_RX, 0, g_radio.rxGain.load());
                if (useTx) SoapySDRDevice_setGain(dev, SOAPY_SDR_TX, 0, g_radio.txGain.load());
            }
            if (g_radio.freqDirty.exchange(false)) {
                if (useRx) SoapySDRDevice_setFrequency(dev, SOAPY_SDR_RX, 0, g_radio.rxFreqHz.load(), nullptr);
                if (useTx) SoapySDRDevice_setFrequency(dev, SOAPY_SDR_TX, 0, g_radio.txFreqHz.load(), nullptr);
            }
            if (g_radio.txRebuildNeeded.exchange(false)) {
                std::lock_guard<std::mutex> lock(g_radio.cfgMutex);
                txFrame = buildBpskFrame(g_radio.txText, txMtu, g_radio.txPulseShaping.load());
            }

            long long rxTime = 0;
            int rxFlags = 0;
            int got = 0;

            if (rxStream) {
                void* buffs[] = {rxBuf.data()};
                got = SoapySDRDevice_readStream(dev, rxStream, buffs, rxMtu, &rxFlags, &rxTime, 100000);
                if (got > 0) {
                    const int shift = std::min(got, VIEW_SAMPLES);
                    std::memmove(ringI.data(), ringI.data() + shift, (VIEW_SAMPLES - shift) * sizeof(float));
                    std::memmove(ringQ.data(), ringQ.data() + shift, (VIEW_SAMPLES - shift) * sizeof(float));
                    for (int i = 0; i < shift; ++i) {
                        ringI[VIEW_SAMPLES - shift + i] = static_cast<float>(rxBuf[2 * i]);
                        ringQ[VIEW_SAMPLES - shift + i] = static_cast<float>(rxBuf[2 * i + 1]);
                    }
                    {
                        std::lock_guard<std::mutex> lock(g_liveMutex);
                        g_liveI = ringI;
                        g_liveQ = ringQ;
                        g_hasLiveFrame.store(true);
                    }
                }
            }

            if (txStream && g_radio.txEnabled.load()) {
                if (useRx) {
                    if (iter % 10 == 0 && (rxFlags & SOAPY_SDR_HAS_TIME)) {
                        const long long txTime = rxTime + 4'000'000LL;
                        writeTimestampHeader(txFrame, txTime);
                        const void* out[] = {txFrame.data()};
                        int txFlags = SOAPY_SDR_HAS_TIME;
                        SoapySDRDevice_writeStream(dev, txStream, out, txMtu, &txFlags, txTime, 100000);
                    }
                } else {
                    const void* out[] = {txFrame.data()};
                    int txFlags = 0;
                    SoapySDRDevice_writeStream(dev, txStream, out, txMtu, &txFlags, 0, 100000);
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
            } else if (!useRx) {
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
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

// -----------------------------------------------------------------------------
// ЦОС: Согласованный фильтр, интерполятор Фарроу и замкнутый контур Гарднера
// -----------------------------------------------------------------------------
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
    int errCnt = 0;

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
            ++errCnt;
        }
        pos += static_cast<float>(sps) - delta;
    }

    float rem = std::fmod(pos, static_cast<float>(sps));
    if (rem < 0.0f) rem += static_cast<float>(sps);
    phaseOffset = rem;

    tel.lockedPhase = rem;
    tel.meanTedError = errCnt > 0 ? static_cast<float>(errAcc / errCnt) : 0.0f;
    tel.activeSymbols = errCnt;
    tel.locked = (errCnt > 15 && tel.meanTedError < 0.18f);
    return tel;
}

// -----------------------------------------------------------------------------
// Водопад (Waterfall) и загрузка PCM
// -----------------------------------------------------------------------------
void computeWaterfallRow(const std::vector<float>& mag, float gamma, float* dstRow) {
    const int n = static_cast<int>(mag.size());
    if (n <= 0) {
        std::fill(dstRow, dstRow + WF_COLS, 0.0f);
        return;
    }
    const float binSize = static_cast<float>(n) / static_cast<float>(WF_COLS);
    for (int c = 0; c < WF_COLS; ++c) {
        const int start = static_cast<int>(c * binSize);
        const int end = std::min(n, std::max(start + 1, static_cast<int>((c + 1) * binSize)));
        float peak = 0.0f;
        for (int k = start; k < end; ++k) {
            peak = std::max(peak, mag[k]);
        }
        const float norm = std::clamp(peak / 2048.0f, 0.0f, 1.0f);
        dstRow[c] = std::pow(norm, gamma);
    }
}

void pushWaterfallRow(std::vector<float>& wfData, const std::vector<float>& mag, float gamma) {
    std::memmove(wfData.data() + WF_COLS, wfData.data(),
                 static_cast<size_t>(WF_ROWS - 1) * WF_COLS * sizeof(float));
    computeWaterfallRow(mag, gamma, wfData.data());
}

void rebuildWaterfallHistory(const std::vector<float>& fullI, const std::vector<float>& fullQ,
                             size_t currentOffset, float stepPerRow, float gamma,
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
        computeWaterfallRow(tmpMag, gamma, wfData.data() + row * WF_COLS);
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

// -----------------------------------------------------------------------------
// Кастомные виджеты ImGui: двойной клик для точного ввода
// -----------------------------------------------------------------------------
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

// -----------------------------------------------------------------------------
// Полярная сетка для созвездия I/Q
// -----------------------------------------------------------------------------
void drawPolarGrid() {
    ImDrawList* dl = ImPlot::GetPlotDrawList();
    const ImU32 gridCol = IM_COL32(130, 145, 175, 70);
    const ImU32 axisCol = IM_COL32(150, 170, 200, 95);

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

void applyModernDarkTheme() {
    ImGui::StyleColorsDark();
    ImGuiStyle& st = ImGui::GetStyle();
    st.WindowRounding = 6.0f;
    st.FrameRounding = 4.0f;
    st.GrabRounding = 4.0f;
    st.ChildRounding = 5.0f;
    st.ItemSpacing = ImVec2(8, 6);
    st.FramePadding = ImVec2(8, 4);
    st.Colors[ImGuiCol_WindowBg] = ImVec4(0.08f, 0.09f, 0.12f, 1.0f);
    st.Colors[ImGuiCol_ChildBg] = ImVec4(0.11f, 0.12f, 0.16f, 1.0f);
    st.Colors[ImGuiCol_Header] = ImVec4(0.18f, 0.34f, 0.56f, 0.75f);
    st.Colors[ImGuiCol_Button] = ImVec4(0.18f, 0.36f, 0.60f, 0.85f);
    st.Colors[ImGuiCol_ButtonHovered] = ImVec4(0.24f, 0.46f, 0.74f, 1.0f);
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
        "PracticeSDR — Интерактивный дашборд ADALM-Pluto (ImGui + ImPlot + Gardner CDR)",
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, 1520, 920,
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
    applyModernDarkTheme();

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

    // Состояние GUI
    enum class SourceMode { LiveSdr = 0, PcmFile = 1, OfflineSim = 2 };
    SourceMode sourceMode = SourceMode::LiveSdr;

    bool paused = false;
    bool rxMatchedFilter = true;
    bool autoGardner = true;
    int manualPhase = 9;
    float playbackSpeed = 0.50f;
    float wfGamma = 0.55f;
    int wfColormapIdx = 0;

    char pcmPath[256] = "rxdata.pcm";
    std::vector<float> fileI;
    std::vector<float> fileQ;
    double exactOffset = 0.0;
    int peakOffset = 0;

    std::vector<float> viewI(VIEW_SAMPLES, 0.0f);
    std::vector<float> viewQ(VIEW_SAMPLES, 0.0f);
    std::vector<float> procI(VIEW_SAMPLES, 0.0f);
    std::vector<float> procQ(VIEW_SAMPLES, 0.0f);
    std::vector<float> magBuf(VIEW_SAMPLES, 0.0f);
    std::vector<float> symI;
    std::vector<float> symQ;
    std::vector<float> wfData(WF_ROWS * WF_COLS, 0.0f);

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

    pushLog("GUI запущен. Выберите Live SDR, PCM файл или Офлайн-симуляцию.");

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

        // Обновление данных окна обзора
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

        // Согласованная фильтрация RX
        if (rxMatchedFilter) {
            applyMatchedFilter(viewI, viewQ, procI, procQ, SAMPLES_PER_BIT);
        } else {
            procI = viewI;
            procQ = viewQ;
        }

        for (int i = 0; i < VIEW_SAMPLES; ++i) {
            magBuf[i] = std::hypot(procI[i], procQ[i]);
        }

        if (needWfPush) {
            pushWaterfallRow(wfData, magBuf, wfGamma);
        }

        // Символьная синхронизация: Gardner CDR или ручная фаза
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

        // Начало кадра ImGui
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplSDL2_NewFrame();
        ImGui::NewFrame();

        ImGui::SetNextWindowPos(ImVec2(0, 0));
        ImGui::SetNextWindowSize(io.DisplaySize);
        ImGui::Begin("Root", nullptr,
                     ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                     ImGuiWindowFlags_NoBringToFrontOnFocus);

        // ---------------------------------------------------------------------
        // Верхняя панель статуса (Top Navbar)
        // ---------------------------------------------------------------------
        {
            ImVec4 statusCol(0.55f, 0.75f, 1.0f, 1.0f);
            std::string statusText;
            if (sourceMode == SourceMode::LiveSdr) {
                if (!g_radio.running.load()) {
                    statusText = "[ЖИВОЙ ЭФИР SDR: ОЖИДАНИЕ]";
                    statusCol = ImVec4(0.95f, 0.78f, 0.30f, 1.0f);
                } else if (g_radio.txEnabled.load() && g_radio.radioMode.load() == 2) {
                    statusText = "[SDR: RX + TX АКТИВНЫ]";
                    statusCol = ImVec4(0.30f, 0.90f, 0.45f, 1.0f);
                } else {
                    statusText = "[SDR: ТОЛЬКО RX (TX ОСТАНОВЛЕН)]";
                    statusCol = ImVec4(0.35f, 0.80f, 1.0f, 1.0f);
                }
            } else if (sourceMode == SourceMode::PcmFile) {
                statusText = paused ? "[PCM ФАЙЛ: ПАУЗА]" : "[PCM ФАЙЛ: ВОСПРОИЗВЕДЕНИЕ]";
                statusCol = paused ? ImVec4(0.95f, 0.55f, 0.30f, 1.0f) : ImVec4(0.45f, 0.85f, 1.0f, 1.0f);
            } else {
                statusText = paused ? "[ОФЛАЙН-СИМУЛЯЦИЯ: ПАУЗА]" : "[ОФЛАЙН-СИМУЛЯЦИЯ BPSK]";
                statusCol = ImVec4(0.75f, 0.60f, 1.0f, 1.0f);
            }

            ImGui::TextColored(statusCol, "%s", statusText.c_str());
            ImGui::SameLine(0.0f, 20.0f);
            if (ImGui::Button(paused ? "Продолжить (Пробел)" : "Пауза (Пробел)")) {
                paused = !paused;
            }
            ImGui::SameLine();
            if (ImGui::Button("Очистить WF")) {
                wfData.assign(WF_ROWS * WF_COLS, 0.0f);
            }
            ImGui::SameLine(0.0f, 24.0f);
            ImGui::TextDisabled("FPS: %.0f | Окно: %d отсч. | SPS: %d", io.Framerate, VIEW_SAMPLES, SAMPLES_PER_BIT);
            ImGui::Separator();
        }

        // ---------------------------------------------------------------------
        // Левая боковая панель управления
        // ---------------------------------------------------------------------
        ImGui::BeginChild("Sidebar", ImVec2(370, 0), true);

        if (ImGui::CollapsingHeader("1. Источник сигнала и ADALM-Pluto", ImGuiTreeNodeFlags_DefaultOpen)) {
            int radioMode = g_radio.radioMode.load();
            const char* modeItems[] = {"Приём (RX)", "Передача (TX)", "Дуплекс (TX + RX)"};
            if (ImGui::Combo("Режим платы", &radioMode, modeItems, 3)) {
                g_radio.radioMode.store(radioMode);
            }

            {
                std::lock_guard<std::mutex> lock(g_radio.cfgMutex);
                ImGui::InputText("URI / IP платы", g_radio.uri, sizeof(g_radio.uri));
                if (ImGui::SmallButton("usb:")) std::snprintf(g_radio.uri, sizeof(g_radio.uri), "usb:");
                ImGui::SameLine();
                if (ImGui::SmallButton("192.168.2.1")) std::snprintf(g_radio.uri, sizeof(g_radio.uri), "192.168.2.1");

                if (ImGui::InputText("Текст для TX", g_radio.txText, sizeof(g_radio.txText))) {
                    g_radio.txRebuildNeeded.store(true);
                }
            }

            if (ImGui::Button("Запустить SDR", ImVec2(110, 0))) {
                sourceMode = SourceMode::LiveSdr;
                g_radio.txEnabled.store(true);
                g_radio.running.store(true);
            }
            ImGui::SameLine();
            if (ImGui::Button("Стоп всё", ImVec2(95, 0))) {
                g_radio.running.store(false);
            }
            ImGui::SameLine();
            if (ImGui::Button("Стоп TX", ImVec2(105, 0))) {
                g_radio.txEnabled.store(false);
                pushLog("Передатчик TX остановлен (RX продолжает работу).");
            }

            ImGui::Separator();
            ImGui::InputText("Путь к PCM", pcmPath, sizeof(pcmPath));
            if (ImGui::Button("Читать из PCM файла", ImVec2(165, 0))) {
                g_radio.running.store(false);
                if (loadPcmFile(pcmPath, fileI, fileQ)) {
                    sourceMode = SourceMode::PcmFile;
                    exactOffset = 0.0;
                    // Найти область максимальной энергии для быстрого перехода к пакету
                    float bestMag = 0.0f;
                    peakOffset = 0;
                    for (size_t i = 0; i + VIEW_SAMPLES < fileI.size(); i += 200) {
                        const float m = std::hypot(fileI[i], fileQ[i]);
                        if (m > bestMag) {
                            bestMag = m;
                            peakOffset = static_cast<int>(i);
                        }
                    }
                    rebuildWaterfallHistory(fileI, fileQ, 0, BASE_STEP_AT_2X * (playbackSpeed / 2.0f), wfGamma, wfData);
                }
            }
            ImGui::SameLine();
            if (ImGui::Button("Офлайн-симуляция", ImVec2(165, 0))) {
                g_radio.running.store(false);
                std::string msg;
                {
                    std::lock_guard<std::mutex> lock(g_radio.cfgMutex);
                    msg = g_radio.txText;
                }
                generateOfflineStream(msg, g_radio.txPulseShaping.load(), fileI, fileQ);
                sourceMode = SourceMode::OfflineSim;
                exactOffset = 0.0;
                peakOffset = 1920;
                rebuildWaterfallHistory(fileI, fileQ, 0, BASE_STEP_AT_2X * (playbackSpeed / 2.0f), wfGamma, wfData);
                pushLog("Запущена офлайн-симуляция BPSK (CFO=320 Гц + AWGN).");
            }
        }

        if (sourceMode != SourceMode::LiveSdr && fileI.size() >= VIEW_SAMPLES) {
            if (ImGui::CollapsingHeader("2. Навигация по файлу / симуляции", ImGuiTreeNodeFlags_DefaultOpen)) {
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
                                            BASE_STEP_AT_2X * (playbackSpeed / 2.0f), wfGamma, wfData);
                }
            }
        }

        if (ImGui::CollapsingHeader("3. Усиление и частота (двойной клик = ввод)", ImGuiTreeNodeFlags_DefaultOpen)) {
            float rxG = g_radio.rxGain.load();
            if (sliderFloatDoubleClick("Усиление RX (дБ)", &rxG, 0.0f, 70.0f, "%.1f дБ")) {
                g_radio.rxGain.store(rxG);
                g_radio.gainDirty.store(true);
            }
            float txG = g_radio.txGain.load();
            if (sliderFloatDoubleClick("Мощность TX (дБ)", &txG, -80.0f, 0.0f, "%.1f дБ")) {
                g_radio.txGain.store(txG);
                g_radio.gainDirty.store(true);
            }
            float freqMhz = static_cast<float>(g_radio.rxFreqHz.load() / 1e6);
            if (sliderFloatDoubleClick("Несущая (МГц)", &freqMhz, 70.0f, 6000.0f, "%.2f МГц")) {
                g_radio.rxFreqHz.store(static_cast<double>(freqMhz) * 1e6);
                g_radio.txFreqHz.store(static_cast<double>(freqMhz) * 1e6);
                g_radio.freqDirty.store(true);
            }
        }

        if (ImGui::CollapsingHeader("4. ЦОС и символьная синхронизация", ImGuiTreeNodeFlags_DefaultOpen)) {
            bool txConv = g_radio.txPulseShaping.load();
            if (ImGui::Checkbox("Формирующий фильтр TX (Свёртка TX)", &txConv)) {
                g_radio.txPulseShaping.store(txConv);
                g_radio.txRebuildNeeded.store(true);
            }
            ImGui::Checkbox("Согласованный фильтр RX (Свёртка RX)", &rxMatchedFilter);
            ImGui::Checkbox("Авто-синхронизация (Gardner CDR)", &autoGardner);

            if (!autoGardner) {
                sliderIntDoubleClick("Ручная фаза (0..9)", &manualPhase, 0, SAMPLES_PER_BIT - 1);
            } else {
                const ImVec4 lockCol = cdrTel.locked
                    ? ImVec4(0.30f, 0.92f, 0.45f, 1.0f)
                    : ImVec4(0.95f, 0.72f, 0.25f, 1.0f);
                ImGui::TextColored(lockCol, "Статус CDR: %s", cdrTel.locked ? "ЗАХВАТ" : "ПОИСК");
                ImGui::Text("Фаза: %.2f | Ошибка TED: %.3f | Симв: %d",
                            cdrTel.lockedPhase, cdrTel.meanTedError, cdrTel.activeSymbols);
            }
        }

        if (ImGui::CollapsingHeader("5. Настройки водопада", ImGuiTreeNodeFlags_DefaultOpen)) {
            sliderFloatDoubleClick("Гамма WF", &wfGamma, 0.20f, 2.50f, "%.2f");
            ImGui::Combo("Палитра", &wfColormapIdx, colormapNames, 6);
        }

        if (ImGui::CollapsingHeader("6. Журнал событий")) {
            ImGui::BeginChild("LogBox", ImVec2(0, 120), true);
            {
                std::lock_guard<std::mutex> lock(g_logMutex);
                for (const auto& line : g_eventLog) {
                    ImGui::TextWrapped("%s", line.c_str());
                }
            }
            ImGui::EndChild();
        }

        ImGui::EndChild();
        ImGui::SameLine();

        // ---------------------------------------------------------------------
        // Правая рабочая область: 3 синхронных графика ImPlot
        // ---------------------------------------------------------------------
        ImGui::BeginChild("PlotsArea", ImVec2(0, 0), false);
        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const float topHeight = avail.y * 0.44f;
        const float bottomHeight = avail.y - topHeight - 8.0f;

        // График 1: Сигнал во времени (I, Q, |z|)
        if (ImPlot::BeginPlot("Сигнал во времени (I, Q, |z|)", ImVec2(-1, topHeight))) {
            ImPlot::SetupAxes("Отсчёты", "Амплитуда");
            ImPlot::SetupAxisLimits(ImAxis_X1, 0, VIEW_SAMPLES, ImGuiCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y1, -2200, 2200, ImGuiCond_Once);

            ImPlot::SetNextLineStyle(ImVec4(0.25f, 0.58f, 1.0f, 0.90f), 1.2f);
            ImPlot::PlotLine("I (In-Phase)", procI.data(), VIEW_SAMPLES);

            ImPlot::SetNextLineStyle(ImVec4(0.95f, 0.32f, 0.32f, 0.90f), 1.2f);
            ImPlot::PlotLine("Q (Quadrature)", procQ.data(), VIEW_SAMPLES);

            ImPlot::SetNextLineStyle(ImVec4(0.25f, 0.90f, 0.45f, 0.95f), 1.5f);
            ImPlot::PlotLine("|z| (Огибающая)", magBuf.data(), VIEW_SAMPLES);
            ImPlot::EndPlot();
        }

        // Нижний ряд: Созвездие I/Q слева + Водопад справа
        const float leftW = avail.x * 0.44f;
        const float rightW = avail.x - leftW - 72.0f;

        if (ImPlot::BeginPlot("Полярное созвездие I/Q (Gardner CDR)", ImVec2(leftW, bottomHeight), ImPlotFlags_Equal)) {
            ImPlot::SetupAxes("I", "Q");
            ImPlot::SetupAxisLimits(ImAxis_X1, -2200, 2200, ImGuiCond_Once);
            ImPlot::SetupAxisLimits(ImAxis_Y1, -2200, 2200, ImGuiCond_Once);

            drawPolarGrid();

            ImPlot::SetNextMarkerStyle(ImPlotMarker_Circle, 1.8f, ImVec4(0.65f, 0.42f, 0.95f, 0.28f), IMPLOT_AUTO);
            ImPlot::PlotScatter("Все отсчёты", procI.data(), procQ.data(), VIEW_SAMPLES);

            if (!symI.empty()) {
                ImPlot::SetNextMarkerStyle(ImPlotMarker_Circle, 3.2f, ImVec4(0.20f, 0.95f, 0.45f, 0.95f), IMPLOT_AUTO);
                ImPlot::PlotScatter("Стробы символов", symI.data(), symQ.data(), static_cast<int>(symI.size()));
            }
            ImPlot::EndPlot();
        }

        ImGui::SameLine();

        ImPlot::PushColormap(colormaps[wfColormapIdx]);
        if (ImPlot::BeginPlot("Водопад (Waterfall)", ImVec2(rightW, bottomHeight))) {
            ImPlot::SetupAxes("Окно сигнала", "История кадров", ImPlotAxisFlags_Lock, ImPlotAxisFlags_Lock);
            ImPlot::SetupAxisLimits(ImAxis_X1, 0, WF_COLS, ImGuiCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y1, 0, WF_ROWS, ImGuiCond_Always);
            ImPlot::PlotHeatmap("##wf", wfData.data(), WF_ROWS, WF_COLS, 0.0, 1.0, nullptr,
                                ImPlotPoint(0, 0), ImPlotPoint(WF_COLS, WF_ROWS));
            ImPlot::EndPlot();
        }
        ImGui::SameLine();
        ImPlot::ColormapScale("##wf_scale", 0.0, 1.0, ImVec2(58, bottomHeight));
        ImPlot::PopColormap();

        ImGui::EndChild();
        ImGui::End();

        // Рендеринг кадра
        ImGui::Render();
        glViewport(0, 0, static_cast<int>(io.DisplaySize.x), static_cast<int>(io.DisplaySize.y));
        glClearColor(0.08f, 0.09f, 0.12f, 1.0f);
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
