#pragma once

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>

namespace sdr {

constexpr int PREAMBLE_HALF_SYMS = 16;
constexpr int PREAMBLE_TOTAL_SYMS = PREAMBLE_HALF_SYMS * 2;
constexpr int PREAMBLE_NT_DEFAULT = PREAMBLE_HALF_SYMS * 10; // 160 отсчётов при SPS = 10

// 16-битная псевдослучайная половина преамбулы (повторяется дважды: s[n] = s[n + Nt])
constexpr int8_t PREAMBLE_HALF_BITS[PREAMBLE_HALF_SYMS] = {
    1, -1, 1, 1, -1, -1, 1, -1, 1, -1, -1, 1, 1, -1, 1, -1
};

struct FreqSyncStats {
    double eps = 0.0;              // Нормированное смещение частоты (f0 / Fs)
    double cfoHz = 0.0;            // Оценка сдвига частоты в Гц
    double lastQuality = 0.0;      // Нормированная корреляция |R| / E (0..1)
    uint64_t preamblesFound = 0;   // Число найденных преамбул
    bool locked = false;
};

// Частотная синхронизация по периодической преамбуле (автокорреляция + NCO-деротатор).
// Не зависит от SoapySDR и GUI
class PreambleFreqSync {
public:
    using ComplexD = std::complex<double>;

    PreambleFreqSync(int nt = PREAMBLE_NT_DEFAULT, int frameLen = 1920,
                     double sampleRate = 1'000'000.0, int skip = 10)
        : nt_(nt), frameLen_(frameLen), sampleRate_(sampleRate), skip_(std::clamp(skip, 0, nt / 2)) {
        history_.assign(static_cast<size_t>(2 * nt_), ComplexD(0.0, 0.0));
        products_.assign(static_cast<size_t>(nt_), ComplexD(0.0, 0.0));
        reset();
    }

    void setSkip(int skip) {
        const int clamped = std::clamp(skip, 0, nt_ / 2);
        if (clamped != skip_) {
            skip_ = clamped;
            reset();
        }
    }

    int skip() const { return skip_; }

    void resetWindowOnly() {
        std::fill(history_.begin(), history_.end(), ComplexD(0.0, 0.0));
        std::fill(products_.begin(), products_.end(), ComplexD(0.0, 0.0));
        writePos_ = 0;
        prodPos_ = 0;
        sampleIdx_ = 0;
        corrSum_ = ComplexD(0.0, 0.0);
        corrSumTrim_ = ComplexD(0.0, 0.0);
        energyCur_ = 0.0;
        energyPrev_ = 0.0;
        cand_ = Candidate{};
        ignoreUntil_ = 0;
    }

    void reset() {
        resetWindowOnly();
        eps_ = 0.0;
        locked_ = false;
        outliersInRow_ = 0;
        preamblesFound_ = 0;
        lastQuality_ = 0.0;
        ncoPhase_ = 0.0;
    }

    // Подать один комплексный отсчёт для скользящего поиска преамбулы и оценки eps
    void feed(ComplexD x) {
        updateSlidingSums(x);
        if (sampleIdx_ < 2LL * nt_) return;

        double quality = 0.0;
        const double avgCur = energyCur_ / static_cast<double>(nt_);
        const double avgPrev = energyPrev_ / static_cast<double>(nt_);
        if (avgCur > MIN_AVG_POWER && avgPrev > MIN_AVG_POWER) {
            // Симметричная нормировка Шмидла–Кокса: |R| / (0.5 * (E1 + E2)) <= 1.0
            // Исключает ложные пики на спаде пакета, где E1 >> E2
            const double meanEnergy = 0.5 * (energyCur_ + energyPrev_);
            quality = std::abs(corrSum_) / (meanEnergy + 1e-12);
        }
        detectPreamble(quality);
    }

    // Скомпенсировать частотный сдвиг одного отсчёта с непрерывной фазой NCO
    ComplexD correct(ComplexD x) {
        const ComplexD y = x * std::polar(1.0, -ncoPhase_);
        ncoPhase_ += 2.0 * PI_D * eps_;
        if (ncoPhase_ > PI_D) ncoPhase_ -= 2.0 * PI_D;
        if (ncoPhase_ < -PI_D) ncoPhase_ += 2.0 * PI_D;
        return y;
    }

    // Оценить и скомпенсировать CFO для целого буфера (I, Q)
    void processBlock(const std::vector<float>& inI, const std::vector<float>& inQ,
                      std::vector<float>& outI, std::vector<float>& outQ,
                      bool applyCorrection, bool alignBpskI) {
        const size_t n = inI.size();
        outI.resize(n);
        outQ.resize(n);

        // Скользящий поиск преамбул в текущем окне и обновление оценки eps
        resetWindowOnly();
        for (size_t i = 0; i < n; ++i) {
            feed(ComplexD(static_cast<double>(inI[i]), static_cast<double>(inQ[i])));
        }
        if (cand_.valid) {
            updateEstimate(cand_.corrSum, cand_.quality);
            cand_ = Candidate{};
        }

        if (!applyCorrection || !locked_) {
            outI = inI;
            outQ = inQ;
            return;
        }

        // Комплексный деротатор: y_hat[n] = y[n] * exp(-j * 2*pi*eps*n)
        const double phaseStep = -2.0 * PI_D * eps_;
        for (size_t i = 0; i < n; ++i) {
            const double ang = phaseStep * static_cast<double>(i);
            const double c = std::cos(ang);
            const double s = std::sin(ang);
            const double re = static_cast<double>(inI[i]);
            const double im = static_cast<double>(inQ[i]);
            outI[i] = static_cast<float>(re * c - im * s);
            outQ[i] = static_cast<float>(re * s + im * c);
        }

        // Опциональное выравнивание постоянной начальной фазы BPSK на ось I:
        //    theta0 = 0.5 * arg(sum(z^2))
        if (alignBpskI) {
            float peak = 0.0f;
            for (size_t i = 0; i < n; ++i) {
                peak = std::max(peak, std::hypot(outI[i], outQ[i]));
            }
            const float thr = peak * 0.35f;
            if (peak > 20.0f) {
                double sqRe = 0.0;
                double sqIm = 0.0;
                for (size_t i = 0; i < n; ++i) {
                    const float m = std::hypot(outI[i], outQ[i]);
                    if (m > thr) {
                        const double r = static_cast<double>(outI[i]);
                        const double q = static_cast<double>(outQ[i]);
                        sqRe += r * r - q * q;
                        sqIm += 2.0 * r * q;
                    }
                }
                const double theta0 = 0.5 * std::atan2(sqIm, sqRe);
                const float c0 = static_cast<float>(std::cos(-theta0));
                const float s0 = static_cast<float>(std::sin(-theta0));
                for (size_t i = 0; i < n; ++i) {
                    const float r = outI[i];
                    const float q = outQ[i];
                    outI[i] = r * c0 - q * s0;
                    outQ[i] = r * s0 + q * c0;
                }
            }
        }
    }

    bool locked() const { return locked_; }

    FreqSyncStats stats() const {
        FreqSyncStats s;
        s.eps = eps_;
        s.cfoHz = eps_ * sampleRate_;
        s.lastQuality = lastQuality_;
        s.preamblesFound = preamblesFound_;
        s.locked = locked_;
        return s;
    }

private:
    static constexpr double PI_D = 3.14159265358979323846;
    static constexpr double QUALITY_THRESHOLD = 0.78;
    static constexpr double MIN_AVG_POWER = 100.0;
    static constexpr double SMOOTH_ALPHA = 0.12;
    static constexpr double MAX_JUMP_EPS = 6e-4; // 600 Гц при Fs = 1 МГц
    static constexpr int OUTLIERS_TO_RELOCK = 3;

    struct Candidate {
        bool valid = false;
        double quality = 0.0;
        ComplexD corrSum{0.0, 0.0};
        int64_t sampleIdx = 0;
    };

    void updateSlidingSums(ComplexD x) {
        const size_t nt = static_cast<size_t>(nt_);
        const ComplexD xDelayed = history_[(writePos_ + nt) % (2 * nt)]; // x[n - Nt]
        const ComplexD xOldest = history_[writePos_];                     // x[n - 2*Nt]
        const ComplexD prod = x * std::conj(xDelayed);
        const ComplexD prodOld = products_[prodPos_];
        const ComplexD prodTrimOld = products_[(prodPos_ + static_cast<size_t>(skip_)) % nt];

        corrSum_ += prod - prodOld;
        corrSumTrim_ += prod - prodTrimOld;

        products_[prodPos_] = prod;
        prodPos_ = (prodPos_ + 1) % nt;

        energyCur_ += std::norm(x) - std::norm(xDelayed);
        energyPrev_ += std::norm(xDelayed) - std::norm(xOldest);
        if (energyCur_ < 0.0) energyCur_ = 0.0;
        if (energyPrev_ < 0.0) energyPrev_ = 0.0;

        history_[writePos_] = x;
        writePos_ = (writePos_ + 1) % (2 * nt);
        ++sampleIdx_;
    }

    void detectPreamble(double quality) {
        if (sampleIdx_ >= ignoreUntil_ && quality > QUALITY_THRESHOLD) {
            if (!cand_.valid || quality > cand_.quality) {
                cand_.valid = true;
                cand_.quality = quality;
                cand_.corrSum = corrSumTrim_;
                cand_.sampleIdx = sampleIdx_;
            }
        }
        if (cand_.valid && (sampleIdx_ - cand_.sampleIdx >= frameLen_ / 2)) {
            updateEstimate(cand_.corrSum, cand_.quality);
            ignoreUntil_ = cand_.sampleIdx + (frameLen_ * 3) / 4;
            cand_ = Candidate{};
        }
    }

    void updateEstimate(ComplexD corrSum, double quality) {
        const double epsNew = std::arg(corrSum) / (2.0 * PI_D * static_cast<double>(nt_));
        lastQuality_ = quality;

        if (!locked_ || outliersInRow_ >= OUTLIERS_TO_RELOCK) {
            eps_ = epsNew;
            locked_ = true;
        } else if (std::fabs(epsNew - eps_) > MAX_JUMP_EPS) {
            ++outliersInRow_;
            return;
        } else {
            eps_ += SMOOTH_ALPHA * (epsNew - eps_);
        }
        outliersInRow_ = 0;
        ++preamblesFound_;
    }

    int nt_;
    int frameLen_;
    double sampleRate_;
    int skip_;

    std::vector<ComplexD> history_;
    std::vector<ComplexD> products_;
    size_t writePos_ = 0;
    size_t prodPos_ = 0;
    int64_t sampleIdx_ = 0;

    ComplexD corrSum_{0.0, 0.0};
    ComplexD corrSumTrim_{0.0, 0.0};
    double energyCur_ = 0.0;
    double energyPrev_ = 0.0;

    Candidate cand_;
    int64_t ignoreUntil_ = 0;

    double eps_ = 0.0;
    bool locked_ = false;
    int outliersInRow_ = 0;
    uint64_t preamblesFound_ = 0;
    double lastQuality_ = 0.0;
    double ncoPhase_ = 0.0;
};

} 
