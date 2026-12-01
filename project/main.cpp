// PlutoSDR live dashboard: TX/RX, ImGui + ImPlot, осциллограмма, IQ, waterfall.
// BPSK/QPSK: согласованный фильтр, комплексный Gardner TED + PI.
#include <atomic>
#include <cstdarg>
#include <array>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <deque>
#include <limits>

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "implot.h"
#include <GLFW/glfw3.h>

#include "SoapySDR/Device.h"
#include "SoapySDR/Formats.h"
#include "SoapySDR/Logger.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <complex>
#include <new>
#include <math.h>

using Complex = std::complex<double>;

// N определяется автоматически по числу полезных битов в заголовке.
#include "tx_bits.h"
static constexpr int N = static_cast<int>(TX_BITS.size());
static_assert(N > 0, "TX_BITS не должен быть пустым");
static constexpr int L = 10;
static constexpr int H_SIZE = L;
static constexpr int symbol_count(bool qpsk) { return qpsk ? N / 2 + N % 2 : N; }
static constexpr int packet_samples(bool qpsk) { return symbol_count(qpsk) * L; }

// Частоты для разных режимов
#define TX_FREQUENCY 840e6
#define RX_FREQUENCY 800e6
#define SAMPLE_RATE  1e6


// ==================== СОСТОЯНИЕ UI И SDR ====================
struct Status {
    std::atomic<bool> running{true};
    std::atomic<bool> device_connected{false};
    std::atomic<bool> is_tx{false};          // режим активного потока
    std::atomic<bool> desired_tx{false};     // выбранный в GUI режим
    std::atomic<bool> desired_qpsk{false}; // false = BPSK, true = QPSK
    std::atomic<bool> active_qpsk{false};
    std::atomic<double> tx_freq_mhz{TX_FREQUENCY / 1e6};
    std::atomic<double> rx_freq_mhz{RX_FREQUENCY / 1e6};
    std::mutex bits_mutex;
    std::string bits_loaded = "не загружены";
    std::atomic<double> rx_gain{40.0};
    std::atomic<double> tx_gain{-10.0};
    std::atomic<double> tx_amplitude{3200.0};
    std::atomic<bool> gardner_enabled{true};
    std::atomic<size_t> rx_packets{0};
    std::atomic<size_t> tx_packets{0};
    std::mutex status_mutex;
    std::string message = "Starting PlutoSDR...";
    std::deque<std::string> log;
};
static Status g_status;

static void set_status(const std::string& value) {
    std::lock_guard<std::mutex> lock(g_status.status_mutex);
    g_status.message = value;
    g_status.log.push_back(value);
    while (g_status.log.size() > 100) g_status.log.pop_front();
}
// Все диагностические сообщения приложения и SoapySDR — в журнал ImGui.
static void gui_log(const char* fmt, ...) {
    char text[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof(text), fmt, ap);
    va_end(ap);
    std::string line(text);
    while (!line.empty() && (line.back() == '\n' || line.back() == '\r')) line.pop_back();
    std::lock_guard<std::mutex> lock(g_status.status_mutex);
    g_status.log.push_back(line);
    while (g_status.log.size() > 100) g_status.log.pop_front();
}
static void soapy_gui_log(const SoapySDRLogLevel, const char* message) {
    if (message) gui_log("SoapySDR: %s", message);
}
static void on_sigint(int) { g_status.running = false; }

static void apply_live_gain(SoapySDRDevice* sdr, int direction, double& applied) {
    const double requested = direction == SOAPY_SDR_TX ? g_status.tx_gain.load() : g_status.rx_gain.load();
    if (std::fabs(requested - applied) > 0.05) {
        int rc = SoapySDRDevice_setGain(sdr, direction, 0, requested);
        if (rc == 0) applied = requested;
        else set_status(std::string("setGain failed: ") + SoapySDRDevice_lastError());
    }
}

// Передаваемые биты берём непосредственно из tx_bits.h.
// Для изменения битов отредактируй tx_bits.h и пересобери проект.
static bool read_tx_bits(std::array<int, N>& bits, std::string& pattern) {
    bits = TX_BITS;
    pattern.clear();
    for (int bit : bits) {
        if (bit != 0 && bit != 1) {
            set_status("В tx_bits.h разрешены только значения 0 и 1");
            return false;
        }
        pattern.push_back(static_cast<char>('0' + bit));
    }
    { std::lock_guard<std::mutex> lk(g_status.bits_mutex); g_status.bits_loaded = pattern; }
    return true;
}

// TX: модуляция → вставка нулей → прямоугольный фильтр → свёртка.
static bool build_tx_waveform(std::vector<Complex>& y, bool qpsk) {
    const int ns = symbol_count(qpsk);
    const int ups_size = (ns - 1) * L + 1;
    const int y_size = ups_size + H_SIZE - 1;
    y.assign(y_size, Complex{});
    std::array<int, N> bits{};
    std::string pattern;
    if (!read_tx_bits(bits, pattern)) return false;
    std::vector<Complex> arr_mod(ns);
    for (int i = 0; i < ns; ++i) {
        if (qpsk) {
            // Первый бит — I, второй — Q. Нечётный последний бит дополняется нулём.
            const int bi = bits[2*i];
            const int bq = 2*i+1 < N ? bits[2*i+1] : 0;
            arr_mod[i] = Complex(bi ? 1.0 : -1.0, bq ? 1.0 : -1.0) / std::sqrt(2.0);
        } else {
            arr_mod[i] = bits[i] ? 1.0 : -1.0;
        }
    }
    std::vector<Complex> upsampled(ups_size);
    for (int i = 0; i < ns; ++i) upsampled[i*L] = arr_mod[i];
    Complex h[H_SIZE];
    for (int i = 0; i < H_SIZE; ++i) h[i] = Complex(1.0, 0.0);
    for (int n = 0; n < y_size; ++n)
        for (int j = 0; j < H_SIZE; ++j)
            if (n >= j && n-j < ups_size) y[n] += upsampled[n-j] * h[j];
    set_status("TX bits загружены: " + pattern);
    return true;
}

static void apply_live_frequency(SoapySDRDevice* sdr, int direction, double& applied) {
    const double requested = (direction == SOAPY_SDR_TX ?
         g_status.tx_freq_mhz.load() : g_status.rx_freq_mhz.load()) * 1e6;
    if (std::fabs(requested - applied) > 500.0) {
        int rc = SoapySDRDevice_setFrequency(sdr, direction, 0, requested, NULL);
        if (rc == 0) {
            applied = requested;
            set_status("Новая частота " + std::to_string(requested / 1e6) + " MHz");
        } else {
            set_status(std::string("setFrequency failed: ") + SoapySDRDevice_lastError());
        }
    }
}

// ==================== LIVE DSP ДЛЯ ГРАФИКОВ ====================
// Прямоугольный согласованный фильтр RX повторяет алгоритм старой свёртки,
// но реализован поточно (сохраняет 10 последних отсчётов между пакетами).
// Офлайн и LIVE используют один декодер, включая запись symbols.txt.
static constexpr int kFftSize = 256;
static constexpr int kWaterfallRows = 128;
static constexpr int kSymbolCapacity = N > 1024 ? N : 1024;
// Нормированная ошибка, коэффициенты — стартовые для цифровой PI-петли.
static constexpr double TIMING_KP = 0.12;
static constexpr double TIMING_KI = 0.00012;

static void fft_radix2(std::array<Complex, kFftSize>& a) {
    for (int i = 1, j = 0; i < kFftSize; i++) {
        int bit = kFftSize >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    const double pi = 3.14159265358979323846;
    for (int len = 2; len <= kFftSize; len <<= 1) {
        double angle = -2.0 * pi / len;
        Complex wlen(std::cos(angle), std::sin(angle));
        for (int i = 0; i < kFftSize; i += len) {
            Complex w(1.0, 0.0);
            for (int j = 0; j < len / 2; j++) {
                Complex u = a[i + j], v = a[i + j + len / 2] * w;
                a[i + j] = u + v;
                a[i + j + len / 2] = u - v;
                w *= wlen;
            }
        }
    }
}

// ==================== RX BPSK/QPSK ====================
// Поиск границы пакета по энергии (сигнал/пауза), затем согласованный фильтр
// и Gardner TED + PI. Никакой коррекции частоты или фазы несущей.
struct DecodedFrame {
    bool valid = false;
    std::string bits;
    std::vector<Complex> synced_symbols;
    size_t frames = 0, start_sample = 0;
    int errors_to_local_pattern = 0;
    double on_off_ratio = 0;
    double timing_error = 0, strobe_phase = 0;
};

class PacketDecoder {
public:
    void reset(bool qpsk = false) {
        qpsk_ = qpsk;
        ns_ = symbol_count(qpsk);
        packet_ = packet_samples(qpsk);
        period_ = 2ull * packet_;
        pad_ = 3*L + (size_t)ns_/20; // запас для коррекции времени на длинных пакетах
        raw_.assign(6*period_ + 2*pad_, Complex{});
        count_ = 0; have_reported_ = false; last_start_ = 0;
        latest_ = DecodedFrame{};
    }
    explicit PacketDecoder(bool qpsk = false) { reset(qpsk); }
    void feed(const int16_t* data, size_t n, FILE* symbol_file = nullptr) {
        for (size_t i = 0; i < n; ++i) {
            raw_[count_ % raw_.size()] = Complex(data[2*i], data[2*i+1]);
            ++count_;
            if (count_ >= 5*period_ + 2*pad_ && count_ % period_ == 0) {
                if (attempt_frame() && symbol_file)
                    for (const auto& z : latest_.synced_symbols) {
                        if (qpsk_) fprintf(symbol_file, "%lf %lf\n", z.real(), z.imag());
                        else fprintf(symbol_file, "%lf\n", z.real());
                    }
            }
        }
    }
    const DecodedFrame& latest() const { return latest_; }
private:
    Complex at(size_t n) const { return raw_[n % raw_.size()]; }
    bool attempt_frame() {
        constexpr int kEvalFrames = 4;
        const size_t window = (kEvalFrames+1ull)*period_;
        const size_t base = count_-window;
        std::vector<double> power(window+1, 0.0);
        for (size_t j=0; j<window; ++j) power[j+1]=power[j]+std::norm(at(base+j));
        size_t best_shift=0; double best_ratio=0;
        for (size_t shift=0; shift<period_; ++shift) {
            double on=0, off=0;
            for (int k=0; k<kEvalFrames; ++k) {
                size_t a=shift+k*period_;
                on+=power[a+packet_]-power[a];
                off+=power[a+period_]-power[a+packet_];
            }
            double ratio=on/std::max(off,1.0);
            if (ratio>best_ratio) { best_ratio=ratio; best_shift=shift; }
        }
        if (best_ratio<3.0) return false;
        const size_t phase=(base+best_shift)%period_;
        const size_t end_limit=count_-packet_-pad_;
        if (end_limit<phase) return false;
        const size_t start=end_limit-(end_limit-phase)%period_;
        if (start<pad_ || count_-(start-pad_)>raw_.size()) return false;
        if (have_reported_ && start<=last_start_+packet_/2) return false;
        const size_t origin=start-pad_;
        const size_t length=packet_+2*pad_;
        if (origin+length>count_) return false;

        // Согласованный фильтр: свёртка с L единицами (масштаб / L).
        std::vector<Complex> filtered(length);
        Complex acc{};
        for (size_t j=0;j<length;++j) {
            acc+=at(origin+j);
            if (j>=L) acc-=at(origin+j-L);
            filtered[j]=acc/(L*32768.0);
        }
        auto interp=[&](double t) {
            if (t<0 || t>=length-1) return Complex{};
            size_t k=(size_t)std::floor(t); double f=t-k;
            return filtered[k]*(1-f)+filtered[k+1]*f;
        };
        // Gardner (6.19): z_prev, z_mid, z_current. Complex TED + PI.
        // t — дробный аккумулятор времени; не фаза несущей.
        std::vector<Complex> symbols(ns_);
        double t=pad_+L-1, prev_t=t, integrator=0, e=0, strobe=0;
        Complex prev{};
        const bool sync=g_status.gardner_enabled.load();
        for (int k=0;k<ns_;++k) {
            if (t<0 || t>=length-1) return false;
            Complex cur=interp(t); symbols[k]=cur;
            if (k>0) {
                Complex mid=interp((prev_t+t)*0.5);
                double norm=0.5*(std::norm(prev)+std::norm(cur));
                e=std::clamp(std::real((prev-cur)*std::conj(mid))/std::max(norm,1e-12),-2.0,2.0);
                if (sync) integrator=std::clamp(integrator+TIMING_KI*e,-0.05,0.05);
            }
            prev=cur;prev_t=t;
            strobe=std::fmod(origin+t,L);
            t+=L+(sync ? integrator+TIMING_KP*e : 0.0);
        }
        // Только жёсткие решения по I/Q, без коррекции поворота созвездия.
        DecodedFrame d;
        d.valid=true;d.start_sample=start;d.on_off_ratio=best_ratio;
        d.timing_error=e;d.strobe_phase=strobe;
        d.synced_symbols=std::move(symbols);d.bits.reserve(N);
        auto add_bit=[&](int bit) {
            if (d.bits.size() >= (size_t)N) return; // не выводим дополняющий QPSK-бит
            if (bit!=TX_BITS[d.bits.size()]) ++d.errors_to_local_pattern;
            d.bits.push_back(char('0'+bit));
        };
        for (const auto& z : d.synced_symbols) {
            add_bit(z.real()>=0 ? 1:0);
            if (qpsk_) add_bit(z.imag()>=0 ? 1:0);
        }
        d.frames=latest_.frames+1;
        latest_=std::move(d);have_reported_=true;last_start_=start;
        return true;
    }
    std::vector<Complex> raw_;
    bool qpsk_=false;
    int ns_=0;
    size_t packet_=0,period_=0,pad_=0,count_=0,last_start_=0;
    bool have_reported_=false;
    DecodedFrame latest_;
};

struct PlotSnapshot {
    std::vector<double> ms, raw_i, raw_q, filt_i, filt_q;
    std::vector<double> sym_i, sym_q;
    std::vector<float> waterfall_db;
    double peak = 0.0, rms = 0.0, timing_error = 0.0, strobe_phase = 0.0;
    size_t received_samples = 0, symbols = 0;
    int waterfall_filled = 0;
    bool has_rx = false, qpsk = false;
    DecodedFrame decoded;
};

class StreamMonitor {
public:
    StreamMonitor() : waterfall_(kWaterfallRows * kFftSize, -120.0f) {}

    void reset(bool qpsk = false) {
        std::lock_guard<std::mutex> lock(mutex_);
        view_ = PlotSnapshot{};
        view_.qpsk = qpsk;
        sym_i_.clear(); sym_q_.clear();
        time_x_.clear(); time_raw_i_.clear(); time_raw_q_.clear();
        time_filt_i_.clear(); time_filt_q_.clear();
        time_sample_index_ = 0;
        decoder_.reset(qpsk);
        filter_hist_.fill(Complex(0, 0));
        filter_sum_ = Complex(0, 0);
        sample_index_ = 0;
        last_plot_frame_ = 0;
        std::fill(waterfall_.begin(), waterfall_.end(), -120.0f);
        waterfall_head_ = 0;
        fft_buffer_counter_ = 0;
    }

    void on_samples(const int16_t* data, size_t n, bool is_rx) {
        if (n == 0) return;
        std::vector<double> x_ms, ri, rq, fi, fq;
        x_ms.reserve(n); ri.reserve(n); rq.reserve(n); fi.reserve(n); fq.reserve(n);
        double pmax = 0, power = 0;

        // Согласованный фильтр для осциллограммы. Декодер выполняет Gardner для IQ отдельно.
        for (size_t i = 0; i < n; ++i) {
            Complex raw((double)data[2 * i], (double)data[2 * i + 1]);
            pmax = std::max(pmax, std::max(std::fabs(raw.real()), std::fabs(raw.imag())));
            power += std::norm(raw);

            Complex filt = raw;
            if (is_rx) {
                size_t hist_index = sample_index_ % L;
                filter_sum_ += raw - filter_hist_[hist_index];
                filter_hist_[hist_index] = raw;
                filt = filter_sum_;
                sample_index_++;
            }
            // На графике обе ветки приведены к близкому масштабу: RX filter / L.
            // Непрерывная временная шкала с момента начала потока, а не с 0
            // в каждом новом буфере (одна точка на 10 IQ сэмплов).
            if (time_sample_index_ % kTraceStride == 0) {
                x_ms.push_back((double)time_sample_index_ * 1e3 / SAMPLE_RATE);
                ri.push_back(raw.real()); rq.push_back(raw.imag());
                fi.push_back(filt.real() / (is_rx ? L : 1));
                fq.push_back(filt.imag() / (is_rx ? L : 1));
            }
            ++time_sample_index_;
        }

        if (is_rx) decoder_.feed(data, n);
        std::lock_guard<std::mutex> lock(mutex_);
        // Последние 120 мс храним между RX-буферами, обрезаем только старое.
        for (size_t j = 0; j < x_ms.size(); ++j) {
            time_x_.push_back(x_ms[j]);
            time_raw_i_.push_back(ri[j]); time_raw_q_.push_back(rq[j]);
            time_filt_i_.push_back(fi[j]); time_filt_q_.push_back(fq[j]);
        }
        while (time_x_.size() > kTraceCapacity) {
            time_x_.pop_front();
            time_raw_i_.pop_front(); time_raw_q_.pop_front();
            time_filt_i_.pop_front(); time_filt_q_.pop_front();
        }
        view_.peak = pmax;
        view_.rms = std::sqrt(power / (double)n);
        view_.has_rx = is_rx;
        if (is_rx) {
            view_.received_samples += n;
            view_.decoded = decoder_.latest();
            view_.timing_error = view_.decoded.timing_error;
            view_.strobe_phase = view_.decoded.strobe_phase;
            view_.symbols = view_.decoded.frames * (size_t)symbol_count(view_.qpsk);
            if (view_.decoded.valid && view_.decoded.frames != last_plot_frame_) {
                // Только активные символы после символьной синхронизации, без поворота IQ.
                last_plot_frame_ = view_.decoded.frames;
                sym_i_.clear();sym_q_.clear();
                for (const auto& z : view_.decoded.synced_symbols) {
                    sym_i_.push_back(z.real());sym_q_.push_back(z.imag());
                }
            }
            while ((int)sym_i_.size() > kSymbolCapacity) {
                sym_i_.pop_front(); sym_q_.pop_front();
            }
        } else {
            // Чтобы полярный график оставался полезным и в режиме TX.
            for (size_t i = 0; i < n; i += L) {
                if (data[2*i] == 0 && data[2*i+1] == 0) continue;
                sym_i_.push_back((double)data[2*i] / 32768.0);
                sym_q_.push_back((double)data[2*i+1] / 32768.0);
            }
            while ((int)sym_i_.size() > kSymbolCapacity) {
                sym_i_.pop_front(); sym_q_.pop_front();
            }
        }
        view_.sym_i.assign(sym_i_.begin(), sym_i_.end());
        view_.sym_q.assign(sym_q_.begin(), sym_q_.end());

        // Waterfall: STFT FFT по 256 IQ-сэмплам, каждые 8 буферов.
        // Отдельную кривую спектра не строим (как просил пользователь).
        if (++fft_buffer_counter_ % 8 == 0 && n >= kFftSize) {
            std::array<Complex, kFftSize> spectrum{};
            const double pi = 3.14159265358979323846;
            for (int i = 0; i < kFftSize; i++) {
                double hann = 0.5 - 0.5 * std::cos(2.0 * pi * i / (kFftSize - 1));
                spectrum[i] = Complex(data[2*i], data[2*i+1]) * (hann / 32768.0);
            }
            fft_radix2(spectrum);
            for (int j = 0; j < kFftSize; j++) {
                int centered = (j + kFftSize/2) % kFftSize;
                double magnitude = std::abs(spectrum[centered]) / kFftSize;
                waterfall_[(waterfall_head_ % kWaterfallRows) * kFftSize + j] =
                    (float)(20.0 * std::log10(magnitude + 1e-12));
            }
            waterfall_head_++;
            view_.waterfall_filled = std::min(waterfall_head_, kWaterfallRows);
        }
    }

    PlotSnapshot snapshot() {
        std::lock_guard<std::mutex> lock(mutex_);
        PlotSnapshot cp = view_;
        cp.ms.assign(time_x_.begin(), time_x_.end());
        cp.raw_i.assign(time_raw_i_.begin(), time_raw_i_.end());
        cp.raw_q.assign(time_raw_q_.begin(), time_raw_q_.end());
        cp.filt_i.assign(time_filt_i_.begin(), time_filt_i_.end());
        cp.filt_q.assign(time_filt_q_.begin(), time_filt_q_.end());
        // Chronological rows; newest at the bottom.
        cp.waterfall_db.resize(kWaterfallRows * kFftSize);
        const int first = waterfall_head_ >= kWaterfallRows ?
                waterfall_head_ % kWaterfallRows : 0;
        for (int r = 0; r < kWaterfallRows; ++r) {
            int row = (first + r) % kWaterfallRows;
            std::copy_n(waterfall_.data() + row*kFftSize, kFftSize,
                        cp.waterfall_db.data() + r*kFftSize);
        }
        return cp;
    }

private:
    std::mutex mutex_;
    PlotSnapshot view_;
    static constexpr size_t kTraceStride = 10;
    static constexpr size_t kTraceCapacity = 12000; // 120 ms при Fs=1 MHz
    std::deque<double> time_x_, time_raw_i_, time_raw_q_, time_filt_i_, time_filt_q_;
    size_t time_sample_index_ = 0;
    PacketDecoder decoder_;
    std::deque<double> sym_i_, sym_q_;
    std::array<Complex, L> filter_hist_{};
    Complex filter_sum_{0,0};
    size_t sample_index_ = 0;
    size_t last_plot_frame_ = 0;
    std::vector<float> waterfall_;
    int waterfall_head_ = 0;
    int fft_buffer_counter_ = 0;
};
static StreamMonitor g_monitor;

static StreamMonitor g_pcm_monitor;
static std::atomic<bool> g_pcm_loading{false};
static std::atomic<size_t> g_pcm_loaded{0};
static std::atomic<size_t> g_pcm_total{0};
static std::atomic<bool> g_pcm_ready{false};

// Кнопка PCM запускает чтение в отдельном потоке: окно ImGui не подвисает.
// На графиках показываем максимум последние 5 миллионов комплексных отсчётов.
static void load_pcm_for_plots(const std::string& path, bool qpsk) {
    g_pcm_ready = false;
    g_pcm_loaded = 0;
    g_pcm_total = 0;
    FILE* fp = fopen(path.c_str(), "rb");
    if (!fp) {
        set_status("Ошибка открытия PCM: " + path);
        g_pcm_loading = false;
        return;
    }
    if (fseek(fp, 0, SEEK_END) != 0) {
        set_status("Ошибка определения размера PCM: " + path);
        fclose(fp); g_pcm_loading = false; return;
    }
    long byte_size = ftell(fp);
    if (byte_size <= 0 || byte_size % (2 * (long)sizeof(int16_t)) != 0) {
        set_status("PCM пуст или размер не кратен 4 байтам (I/Q int16): " + path);
        fclose(fp); g_pcm_loading = false; return;
    }
    const size_t total = (size_t)byte_size / (2 * sizeof(int16_t));
    constexpr size_t max_samples = 5000000;
    const size_t skip = (total > max_samples ? total - max_samples : 0);
    if (fseek(fp, (long)(skip * 2 * sizeof(int16_t)), SEEK_SET) != 0) {
        set_status("Ошибка перемещения в PCM");
        fclose(fp); g_pcm_loading = false; return;
    }
    g_pcm_total = total;
    g_pcm_monitor.reset(qpsk);
    std::array<int16_t, 2 * 960> data{};
    size_t done = 0;
    const size_t target = total - skip;
    while (done < target) {
        const size_t count = std::min((size_t)960, target - done);
        size_t got = fread(data.data(), 2 * sizeof(int16_t), count, fp);
        if (got == 0) break;
        g_pcm_monitor.on_samples(data.data(), got, true);
        done += got;
        g_pcm_loaded = done;
    }
    fclose(fp);
    g_pcm_ready = done != 0;
    g_pcm_loading = false;
    set_status("PCM загружен: " + path + " (" + std::to_string(done) +
               " IQ для графиков из " + std::to_string(total) + ")");
}

static int sdr_main()
{
    // Режим выбирается в ImGui; необязательный аргумент ./main tx|rx
    // обрабатывается в main() только при запуске.
    // Пересоздаём только SDR-поток при переключении TX/RX, не перезапуская окно.
    while (g_status.running.load()) {
    const bool is_tx = g_status.desired_tx.load();
    g_status.is_tx = is_tx;
    const bool qpsk = g_status.desired_qpsk.load();
    g_status.active_qpsk = qpsk;
    const int y_size = packet_samples(qpsk);
    g_monitor.reset(qpsk);
    set_status(std::string("Режим: ") + (is_tx ? "TX" : "RX") + " (подключение)");

    // ==================== ОБЩАЯ ИНИЦИАЛИЗАЦИЯ ====================
    SoapySDRKwargs args = {};
    SoapySDRKwargs_set(&args, "driver", "plutosdr");

    if (1) {
        SoapySDRKwargs_set(&args, "uri", "usb:");
    } else {
        SoapySDRKwargs_set(&args, "uri", "ip:192.168.2.1");
    }

    SoapySDRKwargs_set(&args, "direct", "1");
    SoapySDRKwargs_set(&args, "loopback", "0");

    set_status("Connecting to PlutoSDR...");
    SoapySDRDevice *sdr = SoapySDRDevice_make(&args);
    SoapySDRKwargs_clear(&args);

    if (sdr == NULL)
    {
        gui_log("SoapySDRDevice_make fail: %s\n", SoapySDRDevice_lastError());
        set_status(std::string("Connection failed: ") + SoapySDRDevice_lastError());
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        continue; // Окно остаётся открытым, TX/RX можно выбрать до подключения.
    }

    // Направление: TX или RX
    int direction = is_tx ? SOAPY_SDR_TX : SOAPY_SDR_RX;
    double freq = (is_tx ? g_status.tx_freq_mhz.load() : g_status.rx_freq_mhz.load()) * 1e6;

    // Настройка частоты и sample rate
    if (SoapySDRDevice_setSampleRate(sdr, direction, 0, SAMPLE_RATE) != 0)
    {
        gui_log("setSampleRate fail: %s\n", SoapySDRDevice_lastError());
    }

    if (SoapySDRDevice_setFrequency(sdr, direction, 0, freq, NULL) != 0)
    {
        gui_log("setFrequency fail: %s\n", SoapySDRDevice_lastError());
    }

    gui_log("Frequency: %lf Hz\n",
           SoapySDRDevice_getFrequency(sdr, direction, 0));

    // Усиление
    double gain_val = is_tx ? -10.0 : 40.0;

    if (SoapySDRDevice_setGain(sdr, direction, 0, gain_val) != 0)
    {
        gui_log("setGain fail: %s\n", SoapySDRDevice_lastError());
    }

    // Создание потока
    size_t channels[] = {0};
    size_t channel_count = sizeof(channels) / sizeof(channels[0]);

    SoapySDRStream *stream = SoapySDRDevice_setupStream(
        sdr, direction, SOAPY_SDR_CS16,
        channels, channel_count, NULL
    );

    if (stream == NULL)
    {
        gui_log("setupStream fail: %s\n", SoapySDRDevice_lastError());
        set_status(std::string("Stream setup failed: ") + SoapySDRDevice_lastError());
        SoapySDRDevice_unmake(sdr);
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        continue;
    }

    size_t mtu = 960;
    gui_log("MTU buffer size: %lu samples\n", mtu);

    if (SoapySDRDevice_activateStream(sdr, stream, 0, 0, 0) < 0) {
        set_status(std::string("activateStream failed: ") + SoapySDRDevice_lastError());
        SoapySDRDevice_closeStream(sdr, stream);
        SoapySDRDevice_unmake(sdr);
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        continue;
    }
    set_status(std::string("PlutoSDR connected: ") + (is_tx ? "TX" : "RX"));
    g_status.device_connected = true;

    const long timeoutUs = 400000;

        // ==================== РЕЖИМ ПЕРЕДАТЧИКА ====================
    if (is_tx)
    {
        gui_log("Генерация сигнала...\n");
        
        // BPSK/QPSK, upsampling и свёртка; биты из tx_bits.h.
        std::vector<Complex> y;
        bool tx_valid = build_tx_waveform(y, qpsk);

        int16_t tx_buff[1920]; // 960 комплексных отсчетов (I и Q)
        void *tx_buffs[] = {tx_buff};

        // Масштабирование для максимального использования ЦАП PlutoSDR (макс ~32000)
        // Прямоугольные символы не перекрываются: |y[n]| <= 1.
        // Изменяемый через ImGui коэффициент амплитуды, начальное значение прежнее (3200).
        double scale_factor = g_status.tx_amplitude.load(); 

        size_t pos = 0;
        long long current_time_ns = 0;
        // Время одного пакета в наносекундах: (кол-во отсчетов / частота дискретизации) * 1e9
        long long packet_time_ns = (long long)((double)mtu / SAMPLE_RATE * 1e9);

        gui_log("Начало непрерывной передачи: пакет %d IQ + %d нулей...\n", y_size, y_size);

        for (int packet = 0;
             g_status.running.load() && g_status.desired_tx.load() == is_tx && g_status.desired_qpsk.load() == qpsk; packet++)
        {
            scale_factor = g_status.tx_amplitude.load();
            apply_live_gain(sdr, direction, gain_val);
            apply_live_frequency(sdr, direction, freq);
            // РОВНО y_size сэмплов передаём, следующие y_size сэмплов — нули.
            // Период 2 * y_size продолжается между MTU-буферами.
            for (size_t i = 0; i < mtu; i++)
            {
                if (tx_valid && pos < y_size) {
                    tx_buff[2 * i]     = (int16_t)(std::real(y[pos]) * scale_factor);
                    tx_buff[2 * i + 1] = (int16_t)(std::imag(y[pos]) * scale_factor);
                } else {
                    tx_buff[2 * i] = 0;
                    tx_buff[2 * i + 1] = 0;
                }
                pos = (pos + 1) % (2 * y_size);
            }

            // Отправка с таймстампом как в исходнике
            g_monitor.on_samples(tx_buff, mtu, false);
            g_status.tx_packets++;

            int flags = SOAPY_SDR_HAS_TIME;
            long long tx_time = current_time_ns + (4 * 1000 * 1000); // Задержка 4 мс для стабильности

            int st = SoapySDRDevice_writeStream(
                sdr, stream,
                (const void * const *)tx_buffs,
                mtu, &flags, tx_time, timeoutUs
            );

            if (st < 0)
            {
                gui_log("TX error: %s\n", SoapySDR_errToStr(st));
                set_status(std::string("TX stream error: ") + SoapySDR_errToStr(st));
                break;
            }

            // Сдвигаем время на длину текущего пакета для следующего цикла
            current_time_ns += packet_time_ns;
        }
        gui_log("Передача завершена.\n");
    }

    // ==================== РЕЖИМ ПРИЁМНИКА ====================
    else
    {
        int16_t *rx_buffer =
            (int16_t *)malloc(2 * mtu * sizeof(int16_t));

        if (!rx_buffer)
        {
            gui_log("Memory allocation failed\n");
            SoapySDRDevice_deactivateStream(sdr, stream, 0, 0);
            SoapySDRDevice_closeStream(sdr, stream);
            SoapySDRDevice_unmake(sdr);
            return EXIT_FAILURE;
        }

        FILE *fp_out = fopen("rx_recv.pcm", "wb");

        if (!fp_out)
        {
            gui_log("Error opening file for writing\n");
            free(rx_buffer);
            SoapySDRDevice_deactivateStream(sdr, stream, 0, 0);
            SoapySDRDevice_closeStream(sdr, stream);
            SoapySDRDevice_unmake(sdr);
            return EXIT_FAILURE;
        }

        gui_log("Streaming started. Waiting for signal...\n");

        int flags;
        long long timeNs;
        size_t total_samples = 0;
        const size_t iteration_limit = 5000;

        for (size_t i = 0;
             g_status.running.load() && g_status.desired_tx.load() == is_tx && g_status.desired_qpsk.load() == qpsk; i++)
        {
            void *buffs[] = {rx_buffer};

            int sr = SoapySDRDevice_readStream(
                sdr, stream, buffs, mtu,
                &flags, &timeNs, timeoutUs
            );

            if (sr >= 0)
            {
                apply_live_gain(sdr, direction, gain_val);
                apply_live_frequency(sdr, direction, freq);
                if (i < iteration_limit) {
                size_t written = fwrite(
                    rx_buffer,
                    2 * sizeof(int16_t),
                    sr,
                    fp_out
                );

                if (written != (size_t)sr)
                {
                    gui_log("File write error\n");
                    break;
                }

                total_samples += sr;
                } // После первоначальных 5000 буферов останавливаем только запись, но не live RX.
                if (sr > 0) g_monitor.on_samples(rx_buffer, (size_t)sr, true);
                g_status.rx_packets++;
            }
            else if (sr == SOAPY_SDR_TIMEOUT)
            {
                continue;
            }
            else
            {
                gui_log("Read error code: %d (%s)\n",
                       sr, SoapySDR_errToStr(sr));
                set_status(std::string("RX stream error: ") + SoapySDR_errToStr(sr));
                break;
            }
        }

        fclose(fp_out);
        set_status("RX stopped; offline convolution and symbol synchronization...");

        gui_log("Reception finished. Saved %zu complex samples to 'rx_recv.pcm'\n",
               total_samples);

        free(rx_buffer);

        // Обрабатываем сохранённый PCM тем же декодером, что в LIVE.
        FILE* fp = fopen("rx_recv.pcm", "rb");
        FILE* fp_sync = fopen("symbols.txt", "w");
        if (!fp || !fp_sync) gui_log("Ошибка открытия PCM / symbols.txt");
        else {
            PacketDecoder offline(qpsk);
            std::array<int16_t, 1920> block{};
            size_t got;
            while ((got=fread(block.data(), 2*sizeof(int16_t), 960, fp))>0)
                offline.feed(block.data(), got, fp_sync);
            if (ferror(fp)) gui_log("Ошибка чтения PCM");
            gui_log("symbols.txt: %zu полезных символов после Gardner", offline.latest().frames*(size_t)symbol_count(qpsk));
        }
        if (fp) fclose(fp);
        if (fp_sync) fclose(fp_sync);

    }

    // ==================== ЗАВЕРШЕНИЕ ====================
    SoapySDRDevice_deactivateStream(sdr, stream, 0, 0);
    SoapySDRDevice_closeStream(sdr, stream);
    SoapySDRDevice_unmake(sdr);

    g_status.device_connected = false;
    if (g_status.running.load() && g_status.desired_tx.load() != is_tx) {
        set_status("Смена режима: отключение предыдущего потока завершено");
        continue;
    }
    break;
    } // while (running): новая сессия при изменении режима
    set_status("SDR finished");
    gui_log("Done!\n");
    return EXIT_SUCCESS;
}
// ==================== ПАНЕЛИ ImGui / ImPlot ====================
static void configure_theme() {
    ImGui::StyleColorsDark();
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 10.0f;
    style.ChildRounding = 10.0f;
    style.FrameRounding = 6.0f;
    style.GrabRounding = 5.0f;
    style.WindowPadding = ImVec2(14, 12);
    style.FramePadding = ImVec2(9, 6);
    style.ItemSpacing = ImVec2(10, 9);
    ImVec4* c = style.Colors;
    c[ImGuiCol_WindowBg]   = ImVec4(0.050f, 0.063f, 0.088f, 1.0f);
    c[ImGuiCol_ChildBg]    = ImVec4(0.083f, 0.107f, 0.147f, 1.0f);
    c[ImGuiCol_FrameBg]    = ImVec4(0.14f, 0.17f, 0.22f, 1.0f);
    c[ImGuiCol_Button]     = ImVec4(0.11f, 0.35f, 0.43f, 1.0f);
    c[ImGuiCol_ButtonHovered] = ImVec4(0.13f, 0.53f, 0.62f, 1.0f);
    c[ImGuiCol_CheckMark] = ImVec4(0.20f, 0.83f, 0.82f, 1.0f);
    c[ImGuiCol_Header]     = ImVec4(0.11f, 0.35f, 0.43f, 1.0f);
}

static void draw_time_plot(const PlotSnapshot& s, bool show_matched, double window_ms) {
    ImGui::TextUnformatted("СИГНАЛ ВО ВРЕМЕНИ");
    ImGui::TextDisabled("Непрерывная временная ось: окно движется вслед за потоком.");
    if (!s.ms.empty()) ImGui::Text("Текущее время потока: %.3f мс", s.ms.back());
    if (ImPlot::BeginPlot("##time", ImVec2(-1, -1))) {
        ImPlot::SetupAxes("Время с начала потока, мс", "Амплитуда, ADU");
        if (!s.ms.empty()) {
            double now_ms = s.ms.back();
            double xmin = std::max(0.0, now_ms - window_ms);
            double xmax = std::max(window_ms, now_ms);
            ImPlot::SetupAxisLimits(ImAxis_X1, xmin, xmax, ImGuiCond_Always);
        }
        if (!s.ms.empty()) {
            ImPlot::PlotLine("I", s.ms.data(), s.raw_i.data(), (int)s.ms.size());
            ImPlot::PlotLine("Q", s.ms.data(), s.raw_q.data(), (int)s.ms.size());
            if (show_matched && s.has_rx) {
                ImPlot::PlotLine("I (matched /10)", s.ms.data(), s.filt_i.data(), (int)s.ms.size());
                ImPlot::PlotLine("Q (matched /10)", s.ms.data(), s.filt_q.data(), (int)s.ms.size());
            }
        }
        ImPlot::EndPlot();
    }
}

static void draw_polar_plot(const PlotSnapshot& s, double radius, const ImVec4& dots_color) {
    ImGui::TextUnformatted("ПОЛЯРНАЯ ДИАГРАММА IQ");
    ImGui::TextDisabled("Радиус = |IQ|, угол = arg(I+jQ). RX: Gardner без коррекции несущей, TX: активные IQ.");
    if (ImPlot::BeginPlot("##polar", ImVec2(-1, -1), ImPlotFlags_Equal)) {
        ImPlot::SetupAxes("I", "Q");
        ImPlot::SetupAxesLimits(-radius, radius, -radius, radius, ImGuiCond_Always);
        constexpr int circle_n = 96;
        double angles_x[circle_n+1], angles_y[circle_n+1];
        const double pi = 3.14159265358979323846;
        for (int ring = 1; ring <= 3; ring++) {
            for (int j = 0; j <= circle_n; j++) {
                double a = 2.0*pi*j/circle_n;
                angles_x[j] = (radius*ring/3.0)*std::cos(a);
                angles_y[j] = (radius*ring/3.0)*std::sin(a);
            }
            if (ring == 1) ImPlot::PlotLine("##ring1", angles_x, angles_y, circle_n+1);
            if (ring == 2) ImPlot::PlotLine("##ring2", angles_x, angles_y, circle_n+1);
            if (ring == 3) ImPlot::PlotLine("##ring3", angles_x, angles_y, circle_n+1);
        }
        double hz[2] = {-radius, radius};
        double zero[2] = {0,0};
        ImPlot::PlotLine("##real_axis", hz, zero, 2);
        ImPlot::PlotLine("##imag_axis", zero, hz, 2);
        if (!s.sym_i.empty()) {
            ImPlotSpec spec;
            spec.Marker = ImPlotMarker_Circle;
            spec.MarkerSize = 3.0f;
            spec.MarkerFillColor = dots_color;
            spec.MarkerLineColor = dots_color;
            spec.LineWeight = 0.0f;
            ImPlot::PlotScatter("Символы", s.sym_i.data(), s.sym_q.data(), (int)s.sym_i.size(), spec);
        }
        ImPlot::EndPlot();
    }
}

static void draw_waterfall(const PlotSnapshot& s, int palette, double gamma, float db_min, float db_max) {
    ImGui::TextUnformatted("WATERFALL (STFT)");
    ImGui::TextDisabled("Частота по горизонтали, история по вертикали (новые строки снизу).");
    static const ImPlotColormap colormaps[] = {
        ImPlotColormap_Viridis, ImPlotColormap_Plasma,
        ImPlotColormap_Hot, ImPlotColormap_Jet,
        ImPlotColormap_Cool, ImPlotColormap_Greys
    };
    palette = std::max(0, std::min(palette, 5));
    std::vector<double> pixels(s.waterfall_db.size(), 0.0);
    const double denom = std::max(1.0, (double)db_max - (double)db_min);
    for (size_t i = 0; i < pixels.size(); ++i) {
        double value = ((double)s.waterfall_db[i] - db_min) / denom;
        value = std::max(0.0, std::min(1.0, value));
        pixels[i] = std::pow(value, gamma); // Пользовательская гамма отображения.
    }
    ImPlot::PushColormap(colormaps[palette]);
    if (ImPlot::BeginPlot("##waterfall", ImVec2(-1, -1))) {
        ImPlot::SetupAxes("Частота относительно LO, МГц", "Время / строка");
        ImPlot::SetupAxesLimits(-0.5, 0.5, 0, kWaterfallRows, ImGuiCond_Always);
        if (pixels.size() == (size_t)(kWaterfallRows*kFftSize))
            ImPlot::PlotHeatmap("##wf_cells", pixels.data(), kWaterfallRows,
                kFftSize, 0.0, 1.0, nullptr,
                ImPlotPoint(-0.5, 0), ImPlotPoint(0.5, kWaterfallRows));
        ImPlot::EndPlot();
    }
    ImPlot::PopColormap();
}

static void draw_rx_bits(const PlotSnapshot& s) {
    ImGui::Text("RX: ПРИНЯТЫЕ БИТЫ %s", s.qpsk ? "QPSK" : "BPSK");
    if (!s.has_rx) {
        ImGui::TextDisabled("Здесь будут показаны биты после приёма / загрузки PCM.");
        return;
    }
    if (!s.decoded.valid) {
        ImGui::TextDisabled("Пакет ещё не обнаружен (сигнал → пауза).");
        ImGui::TextDisabled("Проверь частоту RX и уровень входного сигнала.");
        return;
    }
    ImGui::TextWrapped("RX: %s", s.decoded.bits.c_str());
    ImGui::Text("Принято битов: %zu", s.decoded.bits.size());
    std::string tx_expected;
    for (int b : TX_BITS) tx_expected += char('0' + b);
    ImGui::TextWrapped("TX (локальный шаблон): %s", tx_expected.c_str());
    ImGui::Text("Несовпадений: %d / %d", s.decoded.errors_to_local_pattern, N);
    ImGui::Text("Пакетов декодировано: %zu", s.decoded.frames);
    ImGui::Text("Начало пакета: IQ %zu", s.decoded.start_sample);
    ImGui::Text("Сигнал/пауза: %.1f x", s.decoded.on_off_ratio);
    ImGui::TextWrapped("Без частотной и фазовой синхронизации решения по I/Q могут быть неверными.");
    ImGui::TextWrapped("Показан последний успешно обнаруженный пакет.");
}

static void draw_debug(const PlotSnapshot& s, const char* mode) {
    ImGui::TextUnformatted("ОТЛАДКА / СТАТУС SDR");
    ImGui::Separator();
    std::string status;
    std::deque<std::string> logs;
    { std::lock_guard<std::mutex> lock(g_status.status_mutex); status = g_status.message; logs = g_status.log; }
    ImGui::TextWrapped("SDR: %s", status.c_str());
    ImGui::Text("Режим: %s | Fs: %.0f kS/s | SPS: %d", mode, SAMPLE_RATE/1000.0, L);
    ImGui::Text("TX: %.3f МГц | RX: %.3f МГц",
        g_status.tx_freq_mhz.load(), g_status.rx_freq_mhz.load());
    ImGui::Text("Активный режим: %s | Выбран: %s",
        g_status.is_tx.load() ? "TX" : "RX", g_status.desired_tx.load() ? "TX" : "RX");
    ImGui::Text("Пакеты TX / RX: %zu / %zu",
        g_status.tx_packets.load(), g_status.rx_packets.load());
    ImGui::Text("IQ всего (live): %zu | Максимум: %.0f ADU | RMS: %.1f ADU",
        s.received_samples, s.peak, s.rms);
    ImGui::Text("Выбрано символов (live): %zu", s.symbols);
    if (s.has_rx) {
        ImGui::Text("%s кадров обнаружено: %zu", s.qpsk ? "QPSK" : "BPSK", s.decoded.frames);
        if (s.decoded.valid) ImGui::TextWrapped("RX биты: %s", s.decoded.bits.c_str());
    }
    ImGui::Text("Gardner e: %+.6f | strobe: %.4f / %d", s.timing_error, s.strobe_phase, L);
    ImGui::Text("Waterfall: %d / %d строк", s.waterfall_filled, kWaterfallRows);
    ImGui::Text("GUI FPS: %.1f", ImGui::GetIO().Framerate);
    ImGui::Separator();
    ImGui::TextWrapped("Оригинальные файлы RX: rx_recv.pcm (первые 5000 буферов), "
                       "symbols.txt (создаётся при завершении RX тем же декодером).");
    const int y_size = packet_samples(s.qpsk);
    ImGui::Text("TX: %d IQ данных + %d IQ нулей, цикл %d IQ", y_size, y_size, 2*y_size);
    ImGui::Text("PCM загрузка: %zu / %zu, %s", g_pcm_loaded.load(),
        g_pcm_total.load(), g_pcm_loading.load() ? "идёт" : "не идёт");
    ImGui::TextDisabled("Спектр отдельным графиком отложен.");
    ImGui::Separator();
    ImGui::TextUnformatted("Журнал событий:");
    ImGui::BeginChild("##EventLog", ImVec2(0, 90), true);
    for (const std::string& line : logs) ImGui::TextWrapped("%s", line.c_str());
    ImGui::EndChild();
}

// Новый main: OpenGL/GLFW живёт только в UI-потоке, SoapySDR только в рабочем потоке.
int main(int argc, char* argv[]) {
    // ./main открывает GUI сразу в RX; ./main tx и ./main rx тоже работают.
    if (argc > 1 && strcmp(argv[1], "tx") != 0 && strcmp(argv[1], "rx") != 0) {
        gui_log("Неизвестный режим; используется RX");
    }
    const bool is_tx = argc > 1 && strcmp(argv[1], "tx") == 0;
    g_status.is_tx = is_tx;
    g_status.desired_tx = is_tx;
    signal(SIGINT, on_sigint);
    SoapySDR_registerLogHandler(soapy_gui_log);
    if (!glfwInit()) {
        fprintf(stderr, "Cannot initialize GLFW. Check DISPLAY/Wayland/X11.\n");
        return EXIT_FAILURE;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    GLFWwindow* window = glfwCreateWindow(1450, 900, "PlutoSDR | Live Signal Dashboard", nullptr, nullptr);
    if (!window) {
        fprintf(stderr, "Cannot create GLFW window.\n");
        glfwTerminate();
        return EXIT_FAILURE;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    // Кириллический шрифт для подписей на русском; запасной — встроенный ImGui.
    const char* cyrillic_font = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf";
    FILE* f = fopen(cyrillic_font, "rb");
    if (f) {
        fclose(f);
        io.Fonts->AddFontFromFileTTF(cyrillic_font, 15.0f, nullptr, io.Fonts->GetGlyphRangesCyrillic());
    }
    configure_theme();
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 130");

    std::thread worker([] { sdr_main(); });

    bool show_matched = true;
    float time_window_ms = 25.0f;
    int palette = 0;
    const char* palette_names[] = {"Viridis", "Plasma", "Hot", "Jet", "Cool", "Greys"};
    float gamma = 1.0f;
    float db_min = -100.0f, db_max = -25.0f;
    float polar_range = 1.0f;
    ImVec4 dots_color(0.23f, 0.93f, 0.56f, 0.85f);
    char pcm_path[512] = "rx_recv.pcm";
    bool show_pcm = false;
    std::thread pcm_thread;
    bool running_ui = true;

    while (!glfwWindowShouldClose(window) && running_ui) {
        glfwPollEvents();
        if (!g_status.running.load()) {
            // Ctrl+C/Stop SDR завершает SDR, но UI ещё позволяет просмотреть последние данные.
            // Закрывается кнопкой «Закрыть окно» или системным крестиком.
        }
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        const PlotSnapshot s = (show_pcm ? g_pcm_monitor.snapshot() : g_monitor.snapshot());

        int width, height;
        glfwGetWindowSize(window, &width, &height);
        ImGui::SetNextWindowPos(ImVec2(0,0), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2((float)width, (float)height), ImGuiCond_Always);
        const ImGuiWindowFlags app_flags = ImGuiWindowFlags_NoTitleBar |
            ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
            ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoBringToFrontOnFocus;
        ImGui::Begin("##Dashboard", nullptr, app_flags);
        ImGui::TextColored(ImVec4(0.27f, 0.85f, 0.84f, 1.0f), "PLUTO SDR");
        ImGui::SameLine();
        ImGui::Text("  /   LIVE SIGNAL DASHBOARD");
        ImGui::SameLine();
        ImGui::TextDisabled("     %s  |  %s  |  графики: %s",
                            g_status.is_tx.load() ? "TX" : "RX",
                            g_status.device_connected.load() ? "CONNECTED" : "DISCONNECTED",
                            show_pcm ? "PCM" : "LIVE");
        ImGui::Separator();

        const float left_width = 310.0f;
        ImGui::BeginChild("##Controls", ImVec2(left_width, 0), true);
        ImGui::TextUnformatted("УПРАВЛЕНИЕ");
        ImGui::Separator();
        ImGui::TextUnformatted("Режим PlutoSDR:");
        bool selected_tx = g_status.desired_tx.load();
        if (ImGui::RadioButton("TX", selected_tx)) g_status.desired_tx = true;
        ImGui::SameLine();
        if (ImGui::RadioButton("RX", !selected_tx)) g_status.desired_tx = false;
        if (g_status.is_tx.load() != g_status.desired_tx.load())
            ImGui::TextDisabled("Переключение потока SDR...");
        ImGui::TextUnformatted("Модуляция TX/RX:");
        bool selected_qpsk = g_status.desired_qpsk.load();
        if (ImGui::RadioButton("BPSK", !selected_qpsk)) g_status.desired_qpsk = false;
        ImGui::SameLine();
        if (ImGui::RadioButton("QPSK", selected_qpsk)) g_status.desired_qpsk = true;
        if (g_status.active_qpsk.load() != g_status.desired_qpsk.load())
            ImGui::TextDisabled("Переключение модуляции...");
        ImGui::TextDisabled("Графики: %s", s.qpsk ? "QPSK" : "BPSK");
        ImGui::Text("Формат: CS16  |  Fs: 1 MHz");
        ImGui::Spacing();
        if (!g_status.is_tx.load() || show_pcm) {
            if (ImGui::CollapsingHeader("RX: декодированные биты", ImGuiTreeNodeFlags_DefaultOpen))
                draw_rx_bits(s);
            ImGui::Separator();
        }
        if (ImGui::CollapsingHeader("RF / мощность / усиление", ImGuiTreeNodeFlags_DefaultOpen)) {
            float tx_gain = (float)g_status.tx_gain.load();
            float rx_gain = (float)g_status.rx_gain.load();
            float amp = (float)g_status.tx_amplitude.load();
            ImGui::BeginDisabled(!g_status.desired_tx.load());
            if (ImGui::SliderFloat("TX gain, dB", &tx_gain, -89.0f, 0.0f, "%.1f"))
                g_status.tx_gain = tx_gain;
            if (ImGui::SliderFloat("TX amplitude", &amp, 0.0f, 3200.0f, "%.0f"))
                g_status.tx_amplitude = amp;
            ImGui::EndDisabled();
            ImGui::BeginDisabled(g_status.desired_tx.load());
            if (ImGui::SliderFloat("RX gain, dB", &rx_gain, 0.0f, 70.0f, "%.1f"))
                g_status.rx_gain = rx_gain;
            ImGui::EndDisabled();
            ImGui::TextDisabled("TX amplitude: цифровой масштаб, не dBm.");
            double tx_mhz = g_status.tx_freq_mhz.load();
            double rx_mhz = g_status.rx_freq_mhz.load();
            if (ImGui::InputDouble("TX freq MHz", &tx_mhz, 1.0, 10.0, "%.3f")) {
                if (tx_mhz >= 70.0 && tx_mhz <= 6000.0) g_status.tx_freq_mhz = tx_mhz;
            }
            if (ImGui::InputDouble("RX freq MHz", &rx_mhz, 1.0, 10.0, "%.3f")) {
                if (rx_mhz >= 70.0 && rx_mhz <= 6000.0) g_status.rx_freq_mhz = rx_mhz;
            }
            ImGui::TextDisabled("Частоты изменяются без перезапуска GUI.");
        }
        if (ImGui::CollapsingHeader("TX: биты и пауза", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::TextDisabled("Источник битов: tx_bits.h");
            ImGui::TextDisabled("Чтобы поменять биты, пересобери программу.");
            std::string current_bits;
            { std::lock_guard<std::mutex> lk(g_status.bits_mutex); current_bits = g_status.bits_loaded; }
            ImGui::TextWrapped("Биты: %s", current_bits.c_str());
            const bool qpsk = g_status.desired_qpsk.load();
            const int y_size = packet_samples(qpsk);
            ImGui::Text("Биты: %d | Символы: %d", N, symbol_count(qpsk));
            if (qpsk && N % 2) ImGui::TextDisabled("Последний QPSK-символ дополнен нулём.");
            ImGui::Text("Пакет: %d IQ, пауза: %d IQ", y_size, y_size);
            ImGui::TextDisabled("В паузе передаются нулевые IQ-отсчёты.");
        }
        if (ImGui::CollapsingHeader("Открыть PCM", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::InputText("Путь к PCM", pcm_path, sizeof(pcm_path));
            ImGui::BeginDisabled(g_pcm_loading.load());
            if (ImGui::Button("Прочитать PCM", ImVec2(-1, 0))) {
                if (pcm_thread.joinable()) pcm_thread.join();
                g_pcm_loading = true;
                show_pcm = true;
                pcm_thread = std::thread(load_pcm_for_plots, std::string(pcm_path), g_status.desired_qpsk.load());
            }
            ImGui::EndDisabled();
            if (ImGui::Button("Показать LIVE", ImVec2(-1, 0))) show_pcm = false;
            ImGui::Text("PCM: %zu / %zu IQ", g_pcm_loaded.load(), g_pcm_total.load());
            if (g_pcm_loading.load()) ImGui::TextDisabled("Чтение в фоне...");
            else if (g_pcm_ready.load()) ImGui::TextDisabled("Файл загружен, выбраны графики PCM.");
            ImGui::TextDisabled("Формат: int16 I,Q; выбери модуляцию перед чтением.");
        }
        if (ImGui::CollapsingHeader("Символьная синхронизация", ImGuiTreeNodeFlags_DefaultOpen)) {
            bool enabled = g_status.gardner_enabled.load();
            if (ImGui::Checkbox("Gardner TED (live)", &enabled))
                g_status.gardner_enabled = enabled;
            ImGui::Text("SPS = %d | Kp = %.3f | Ki = %.5f", L, TIMING_KP, TIMING_KI);
            ImGui::Text("Строб: %.4f", s.strobe_phase);
            ImGui::Text("Ошибка: %+.6f", s.timing_error);
            ImGui::TextWrapped("Комплексный Gardner TED + PI + дробный строб. LIVE и PCM: один декодер.");
        }
        if (ImGui::CollapsingHeader("Графики", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::Checkbox("Показывать согласованный фильтр", &show_matched);
            ImGui::SliderFloat("Окно времени, мс", &time_window_ms, 2.0f, 120.0f, "%.0f");
            ImGui::SliderFloat("Полярный масштаб", &polar_range, 0.15f, 5.0f, "%.2f");
            ImGui::ColorEdit4("Цвет точек IQ", &dots_color.x);
        }
        if (ImGui::CollapsingHeader("Waterfall: палитра и гамма", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::Combo("Палитра", &palette, palette_names, IM_ARRAYSIZE(palette_names));
            ImGui::SliderFloat("Гамма", &gamma, 0.2f, 3.0f, "%.2f");
            ImGui::SliderFloat("Нижний dB", &db_min, -150.0f, -20.0f, "%.0f");
            ImGui::SliderFloat("Верхний dB", &db_max, -90.0f, 0.0f, "%.0f");
            if (db_max < db_min + 5.0f) db_max = db_min + 5.0f;
        }
        ImGui::Spacing();
        ImGui::Separator();
        if (g_status.running.load()) {
            if (ImGui::Button("Остановить SDR", ImVec2(-1, 36))) g_status.running = false;
        } else {
            ImGui::TextColored(ImVec4(1,0.69f,0.38f,1), "SDR остановлен");
        }
        if (ImGui::Button("Закрыть окно", ImVec2(-1, 32))) running_ui = false;
        ImGui::EndChild();
        ImGui::SameLine();

        ImGui::BeginChild("##Charts", ImVec2(0,0), false);
        float avail_w = ImGui::GetContentRegionAvail().x;
        float avail_h = ImGui::GetContentRegionAvail().y;
        float top_h = std::max(250.0f, avail_h * 0.42f);
        ImGui::BeginChild("##TimeCard", ImVec2(avail_w*0.52f - 5.0f, top_h), true);
        draw_time_plot(s, show_matched, time_window_ms);
        ImGui::EndChild();
        ImGui::SameLine();
        ImGui::BeginChild("##PolarCard", ImVec2(0, top_h), true);
        draw_polar_plot(s, polar_range, dots_color);
        ImGui::EndChild();
        float bottom_h = std::max(220.0f, avail_h - top_h - ImGui::GetStyle().ItemSpacing.y);
        ImGui::BeginChild("##WaterfallCard", ImVec2(avail_w*0.62f - 5.0f, bottom_h), true);
        draw_waterfall(s, palette, gamma, db_min, db_max);
        ImGui::EndChild();
        ImGui::SameLine();
        ImGui::BeginChild("##DebugCard", ImVec2(0, bottom_h), true);
        draw_debug(s, show_pcm ? "PCM" : (g_status.is_tx.load() ? "TX" : "RX"));
        ImGui::EndChild();
        ImGui::EndChild();
        ImGui::End();

        ImGui::Render();
        int fw, fh;
        glfwGetFramebufferSize(window, &fw, &fh);
        glViewport(0, 0, fw, fh);
        glClearColor(0.050f, 0.063f, 0.088f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
    }
    g_status.running = false;
    if (worker.joinable()) worker.join();
    if (pcm_thread.joinable()) pcm_thread.join();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return EXIT_SUCCESS;
}
