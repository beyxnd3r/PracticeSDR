#include "freq_sync.h"
#include <SoapySDR/Device.h>
#include <SoapySDR/Formats.h>
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <random>
#include <string>
#include <vector>

using IQ = std::complex<float>;
constexpr int SAMPLES_PER_BIT = 10;
constexpr int HEADER = 6;
constexpr double RATE = 1'000'000.0;
constexpr double FREQUENCY = 800e6;
constexpr float PI = 3.14159265358979323846f;


std::vector<int16_t> makeFrame(const std::string& text, size_t mtu) {
    std::vector<int16_t> out(mtu * 2, 0);
    if (mtu <= HEADER) return out;
    out[0] = out[1] = out[10] = out[11] = -1;

    // Периодическая преамбула: две одинаковые половины по 16 символов (Nt = 160 отсчётов)
    size_t symOffset = 0;
    for (int half = 0; half < 2; ++half) {
        for (int p = 0; p < sdr::PREAMBLE_HALF_SYMS; ++p) {
            const size_t base = HEADER + symOffset * SAMPLES_PER_BIT;
            if (base + SAMPLES_PER_BIT > mtu) break;
            const int16_t level = static_cast<int16_t>(sdr::PREAMBLE_HALF_BITS[p] * 24000);
            for (int j = 0; j < SAMPLES_PER_BIT; ++j)
                out[2 * (base + j)] = level;
            ++symOffset;
        }
    }

    const size_t maxDataBits = (mtu > HEADER + symOffset * SAMPLES_PER_BIT)
        ? (mtu - HEADER - symOffset * SAMPLES_PER_BIT) / SAMPLES_PER_BIT
        : 0;
    const size_t bits = std::min(text.size() * 8, maxDataBits);
    for (size_t k = 0; k < bits; ++k) {
        const unsigned char byte = static_cast<unsigned char>(text[k / 8]);
        const bool one = (byte >> (7 - k % 8)) & 1;
        const int16_t level = one ? -24000 : 24000; // 1500 << 4
        for (int j = 0; j < SAMPLES_PER_BIT; ++j)
            out[2 * (HEADER + (symOffset + k) * SAMPLES_PER_BIT + j)] = level;
    }
    return out;
}

std::vector<int16_t> makeCarrier(size_t mtu) {
    std::vector<int16_t> out(mtu * 2, 0);
    constexpr int16_t amplitude = 24000;
    for (size_t i = 0; i < mtu; ++i)
        out[2 * i] = amplitude;
    return out;
}

void putTimestamp(std::vector<int16_t>& frame, long long ns) {
    for (int j = 0; j < 8; ++j)
        frame[2 + j] = static_cast<int16_t>(((static_cast<uint64_t>(ns) >> (8 * j)) & 255) << 4);
}

// Прямоугольный согласованный фильтр: скользящее среднее по 10 отсчётам.
std::vector<IQ> averageSymbols(const std::vector<int16_t>& interleaved) {
    const size_t n = interleaved.size() / 2;
    std::vector<IQ> result(n);
    IQ sum(0, 0);
    for (size_t i = 0; i < n; ++i) {
        sum += IQ(interleaved[2 * i], interleaved[2 * i + 1]);
        if (i >= SAMPLES_PER_BIT)
            sum -= IQ(interleaved[2 * (i - SAMPLES_PER_BIT)],
                      interleaved[2 * (i - SAMPLES_PER_BIT) + 1]);
        result[i] = sum / static_cast<float>(SAMPLES_PER_BIT);
    }
    return result;
}

// Линейная интерполяция для дробного положения символьного строба.
IQ sampleAt(const std::vector<IQ>& data, float index) {
    const size_t a = static_cast<size_t>(std::floor(index));
    if (a + 1 >= data.size()) return data.back();
    const float fraction = index - static_cast<float>(a);
    return data[a] * (1.0f - fraction) + data[a + 1] * fraction;
}

// Кусочно-параболический интерполятор Фарроу (4 точки, alpha = 0.5) для дробного строба.
IQ interpolateFarrow(const std::vector<IQ>& data, float index) {
    const int n = static_cast<int>(std::floor(index));
    const float mu = index - static_cast<float>(n);
    const int last = static_cast<int>(data.size()) - 1;

    const int im1 = std::clamp(n - 1, 0, last);
    const int i0  = std::clamp(n,     0, last);
    const int ip1 = std::clamp(n + 1, 0, last);
    const int ip2 = std::clamp(n + 2, 0, last);

    const IQ v2 = 0.5f * (data[ip2] - data[ip1] - data[i0] + data[im1]);
    const IQ v1 = 0.5f * (-data[ip2] + 3.0f * data[ip1] - data[i0] - data[im1]);
    return (v2 * mu + v1) * mu + data[i0];
}

struct TimingState {
    std::vector<IQ> decisions;
    float phase = 0;
    float averageError = 0;
    size_t tracked = 0;
    bool locked = false;
};

TimingState recoverTiming(const std::vector<IQ>& samples) {
    TimingState result;
    if (samples.size() < 4 * SAMPLES_PER_BIT) return result;

    // Поиск начальной фазы по максимальной средней энергии символов.
    const size_t search = std::min(samples.size(), size_t(12000));
    float best = -1;
    int offset = 0;
    for (int shift = 0; shift < SAMPLES_PER_BIT; ++shift) {
        double power = 0;
        for (size_t i = shift + SAMPLES_PER_BIT; i < search; i += SAMPLES_PER_BIT)
            power += std::abs(samples[i]);
        if (power > best) { best = static_cast<float>(power); offset = shift; }
    }

    float maximum = 0;
    for (const IQ& z : samples) maximum = std::max(maximum, std::abs(z));
    if (maximum < 15.0f) return result;
    const float powerGate = (maximum * 0.25f) * (maximum * 0.25f);
    float phase = static_cast<float>(offset + SAMPLES_PER_BIT);
    float integrator = 0.0f;
    constexpr float Kp = 0.40f;
    constexpr float Ki = 0.02f;
    double accumulated = 0.0;
    while (phase + 3.0f < static_cast<float>(samples.size())) {
        const IQ now = interpolateFarrow(samples, phase);
        const IQ halfway = interpolateFarrow(samples, phase - 0.5f * SAMPLES_PER_BIT);
        const IQ before = interpolateFarrow(samples, phase - static_cast<float>(SAMPLES_PER_BIT));
        result.decisions.push_back(now);

        float delta = 0.0f;
        const float avgPower = 0.5f * (std::norm(now) + std::norm(before));
        if (avgPower > powerGate) {
            const float tedRaw = std::real(std::conj(now - before) * halfway);
            const float error = std::clamp(tedRaw / (avgPower + 1e-6f), -1.0f, 1.0f);
            integrator = std::clamp(integrator + Ki * error, -0.5f, 0.5f);
            delta = Kp * error + integrator;
            accumulated += std::abs(error);
            ++result.tracked;
        }
        phase += std::clamp(static_cast<float>(SAMPLES_PER_BIT) - delta, 8.5f, 11.5f);
    }
    float rem = std::fmod(phase, static_cast<float>(SAMPLES_PER_BIT));
    if (rem < 0.0f) rem += static_cast<float>(SAMPLES_PER_BIT);
    result.phase = rem;
    result.averageError = result.tracked ? static_cast<float>(accumulated / result.tracked) : 0.0f;
    result.locked = (result.tracked > 15 && result.averageError < 0.18f);
    return result;
}

void savePcm(const std::vector<int16_t>& iq, const char* name) {
    if (FILE* file = std::fopen(name, "wb")) {
        std::fwrite(iq.data(), sizeof(int16_t), iq.size(), file);
        std::fclose(file);
    } else std::perror(name);
}

// Модель приёмного радиоканала: CFO, шум и неидеальный коэффициент усиления.
std::vector<int16_t> simulateChannel(const std::vector<int16_t>& tx, size_t frames) {
    const size_t frameSize = tx.size() / 2;
    std::vector<int16_t> rx(frames * tx.size());
    std::mt19937 engine(9);
    std::normal_distribution<float> noise(0.0f, 13.0f);
    const float cfo = 320.0f;
    for (size_t k = 0; k < frames; ++k) {
        for (size_t i = 0; i < frameSize; ++i) {
            const size_t t = k * frameSize + i;
            const float angle = 2 * PI * cfo * static_cast<float>(t / RATE);
            const IQ source(tx[2 * i], tx[2 * i + 1]);
            const IQ rotated = source * std::polar(0.018f, angle);
            const IQ value = rotated + IQ(noise(engine), noise(engine));
            rx[2 * t] = static_cast<int16_t>(std::clamp(std::round(value.real()), -2047.0f, 2047.0f));
            rx[2 * t + 1] = static_cast<int16_t>(std::clamp(std::round(value.imag()), -2047.0f, 2047.0f));
        }
    }
    return rx;
}

std::vector<int16_t> capturePluto(const std::string& uri, bool carrierMode) {
    SoapySDRKwargs config = {};
    SoapySDRKwargs_set(&config, "driver", "plutosdr");
    SoapySDRKwargs_set(&config, "uri", uri.c_str());
    SoapySDRKwargs_set(&config, "direct", "1");
    SoapySDRKwargs_set(&config, "timestamp_every", "1920");
    SoapySDRKwargs_set(&config, "loopback", carrierMode ? "1" : "0");
    SoapySDRDevice* device = SoapySDRDevice_make(&config);
    SoapySDRKwargs_clear(&config);
    if (!device) {
        std::cerr << "PlutoSDR недоступен: " << SoapySDRDevice_lastError() << '\n';
        return {};
    }
    for (int direction : {SOAPY_SDR_RX, SOAPY_SDR_TX}) {
        SoapySDRDevice_setSampleRate(device, direction, 0, RATE);
        SoapySDRDevice_setFrequency(device, direction, 0, FREQUENCY, nullptr);
        const double gain = direction == SOAPY_SDR_RX ? 10.0 : (carrierMode ? -10.0 : -40.0);
        SoapySDRDevice_setGain(device, direction, 0, gain);
    }
    size_t channels[] = {0};
    auto* rx = SoapySDRDevice_setupStream(device, SOAPY_SDR_RX, SOAPY_SDR_CS16, channels, 1, nullptr);
    auto* tx = SoapySDRDevice_setupStream(device, SOAPY_SDR_TX, SOAPY_SDR_CS16, channels, 1, nullptr);
    if (!rx || !tx) {
        std::cerr << "Ошибка настройки потоков\n";
        if (rx) SoapySDRDevice_closeStream(device, rx);
        if (tx) SoapySDRDevice_closeStream(device, tx);
        SoapySDRDevice_unmake(device);
        return {};
    }
    SoapySDRDevice_activateStream(device, rx, 0, 0, 0);
    SoapySDRDevice_activateStream(device, tx, 0, 0, 0);
    const size_t rxMtu = SoapySDRDevice_getStreamMTU(device, rx);
    const size_t txMtu = SoapySDRDevice_getStreamMTU(device, tx);
    std::vector<int16_t> buffer(2 * rxMtu);
    auto frame = carrierMode ? makeCarrier(txMtu) : makeFrame("PracticeSDR!", txMtu);
    std::vector<int16_t> recorded;
    recorded.reserve(300 * 2 * rxMtu);
    const int firstTxRound = carrierMode ? 50 : 20;
    const int txInterval = carrierMode ? 20 : 10;
    for (int round = 0; round < 300; ++round) {
        void* input[] = {buffer.data()};
        int flags = 0;
        long long timestamp = 0;
        const int received = SoapySDRDevice_readStream(device, rx, input, rxMtu, &flags, &timestamp, 200000);
        if (received <= 0) continue;
        recorded.insert(recorded.end(), buffer.begin(), buffer.begin() + 2 * received);
        if (round >= firstTxRound && round % txInterval == 0 && (flags & SOAPY_SDR_HAS_TIME)) {
            const long long sendAt = timestamp + 4'000'000LL;
            if (!carrierMode) putTimestamp(frame, sendAt);
            const void* output[] = {frame.data()};
            int txFlags = SOAPY_SDR_HAS_TIME;
            const int written = SoapySDRDevice_writeStream(device, tx, output, txMtu,
                                                           &txFlags, sendAt, 200000);
            if (written < 0) std::cerr << "Ошибка TX: " << written << '\n';
        }
    }
    SoapySDRDevice_deactivateStream(device, rx, 0, 0);
    SoapySDRDevice_deactivateStream(device, tx, 0, 0);
    SoapySDRDevice_closeStream(device, rx);
    SoapySDRDevice_closeStream(device, tx);
    SoapySDRDevice_unmake(device);
    return recorded;
}

int main(int argc, char** argv) {
    const std::string mode = argc > 1 ? argv[1] : "offline";
    std::vector<int16_t> iq;
    std::string outputPath = "rxdata.pcm";
    if (mode == "offline") {
        iq = simulateChannel(makeFrame("PracticeSDR!", 1920), 300);
        std::cout << "Программная симуляция, PlutoSDR не используется\n";
    } else if (mode == "pluto") {
        iq = capturePluto(argc > 2 ? argv[2] : "usb:", false);
    } else if (mode == "carrier") {
        iq = capturePluto(argc > 2 ? argv[2] : "usb:", true);
        outputPath = "carrier_rxdata.pcm";
    } else {
        std::cerr << "Использование: " << argv[0]
                  << " offline | pluto [uri] | carrier [uri]\n";
        return 1;
    }
    if (iq.empty()) return 1;
    savePcm(iq, outputPath.c_str());
    std::cout << "Отсчётов: " << iq.size() / 2 << ", файл: " << outputPath;
    if (mode != "carrier") {
        sdr::PreambleFreqSync freqSync(sdr::PREAMBLE_NT_DEFAULT, 1920, RATE, 1 * SAMPLES_PER_BIT);
        sdr::PreambleFreqSync freqSyncL2(sdr::PREAMBLE_NT_DEFAULT, 1920, RATE, 2 * SAMPLES_PER_BIT);
        std::vector<int16_t> corrected(iq.size(), 0);
        const size_t n = iq.size() / 2;
        for (size_t i = 0; i < n; ++i) {
            const sdr::PreambleFreqSync::ComplexD z(iq[2 * i], iq[2 * i + 1]);
            freqSync.feed(z);
            freqSyncL2.feed(z);
            const auto y = freqSync.locked() ? freqSync.correct(z) : z;
            corrected[2 * i] = static_cast<int16_t>(std::clamp(std::round(y.real()), -32767.0, 32767.0));
            corrected[2 * i + 1] = static_cast<int16_t>(std::clamp(std::round(y.imag()), -32767.0, 32767.0));
        }
        const sdr::FreqSyncStats fstats = freqSync.stats();
        const sdr::FreqSyncStats fstatsL2 = freqSyncL2.stats();
        const TimingState sync = recoverTiming(averageSymbols(corrected));
        std::cout << ", CFO(L=1): " << fstats.cfoHz << " Гц"
                  << ", CFO(L=2): " << fstatsL2.cfoHz << " Гц"
                  << " (кач=" << fstats.lastQuality << ", преамб=" << fstats.preamblesFound << ")"
                  << ", символов: " << sync.decisions.size()
                  << ", захват CDR: " << (sync.locked ? "ДА" : "НЕТ")
                  << ", фаза: " << sync.phase
                  << ", средняя ошибка: " << sync.averageError
                  << ", активных решений: " << sync.tracked;
    } else {
        std::cout << ", режим: тестовая несущая";
    }
    std::cout << '\n';
    return 0;
}
