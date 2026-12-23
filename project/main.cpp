#include <atomic>
#include <arpa/inet.h>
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

#ifndef PLUTO_DSP_ONLY
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"

#include "implot.h"
#include <GLFW/glfw3.h>

#include "SoapySDR/Device.h"
#include "SoapySDR/Formats.h"
#include "SoapySDR/Logger.h"
#endif
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <complex>
#include <new>
#include <math.h>

using Complex = std::complex<double>;

// N определяется автоматически по числу полезных битов в заголовке
#include "tx_bits.h"
static constexpr int N = static_cast<int>(TX_BITS.size());
static_assert(N > 0, "TX_BITS не должен быть пустым");
static constexpr int L = 10;
static constexpr int H_SIZE = L;
// Постоянный размер оставляет период поиска по энергии известным на RX.
// Метка ST, номер сообщения (2 байта), длина UTF-8, данные, CRC-16.
static constexpr int TEXT_MAX = 128;
static constexpr int HEADER_BYTES = 5;
static constexpr int FRAME_BYTES = HEADER_BYTES + TEXT_MAX + 2;
static constexpr int TEXT_BITS = FRAME_BYTES * 8;
static constexpr int bit_count(bool text) { return text ? TEXT_BITS : N; }
static constexpr int symbol_count(bool qpsk, bool text) {
    return (bit_count(text) + (qpsk ? 1 : 0)) / (qpsk ? 2 : 1);
}
// Код Баркера-13: 13 известных BPSK-символов перед полезными данными
static constexpr std::array<int, 13> BARKER = {
    1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1
};
static constexpr int BARKER_SIZE = static_cast<int>(BARKER.size());
static constexpr double BARKER_THRESHOLD = 0.80;
static constexpr int frame_symbol_count(bool qpsk, bool text) { return BARKER_SIZE + symbol_count(qpsk, text); }
static constexpr int packet_samples(bool qpsk, bool text) { return frame_symbol_count(qpsk, text) * L; }

// Частоты для разных режимов
#define TX_FREQUENCY 800e6
#define RX_FREQUENCY 840e6
#define SAMPLE_RATE  1e6


//  СОСТОЯНИЕ UI И SDR 
struct Status {
    std::atomic<bool> running{true};
    std::atomic<bool> device_connected{false};
    std::atomic<uint64_t> connected_revision{0};
    std::atomic<bool> is_tx{false};          // режим активного потока
    std::atomic<bool> desired_tx{false};     // выбранный в GUI режим
    std::atomic<bool> desired_qpsk{false}; // false = BPSK, true = QPSK
    std::atomic<bool> active_qpsk{false};
    std::atomic<bool> desired_text{true}, active_text{true};
    // Пустая строка означает паузу. Черновик ImGui остаётся в UI-потоке.
    std::mutex tx_mutex;
    std::string requested_text;
    uint64_t revision = 0;
    std::atomic<uint64_t> applied_revision{0};
    std::atomic<double> tx_freq_mhz{TX_FREQUENCY / 1e6};
    std::atomic<double> rx_freq_mhz{RX_FREQUENCY / 1e6};
    std::atomic<double> rx_gain{40.0};
    std::atomic<double> tx_gain{-10.0};
    std::atomic<double> tx_amplitude{3200.0};
    std::atomic<bool> gardner_enabled{true};
    std::atomic<bool> coarse_cfo_enabled{true};
    std::atomic<bool> costas_enabled{true};
    std::atomic<size_t> rx_packets{0};
    std::atomic<size_t> tx_packets{0};
    std::mutex status_mutex;
    std::string message = "Выберите USB или IP и нажмите «Подключить».";
    std::deque<std::string> log;
};
static Status g_status;

// Выбранный адрес передаётся потоку SDR только по нажатию кнопки.
// Пустой URI означает, что подключение не запрошено.
static std::string ip_uri(std::string value) {
    const auto first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return {};
    value = value.substr(first, value.find_last_not_of(" \t\r\n") - first + 1);
    if (value.compare(0, 3, "ip:")==0) value.erase(0, 3);
    in_addr addr{};
    if (inet_pton(AF_INET, value.c_str(), &addr)!=1) return {};
    return "ip:" + value;
}

struct Connection {
    struct Request {
        std::string uri;
        uint64_t revision;
    };
    Request snapshot() {
        std::lock_guard<std::mutex> lock(mutex);
        return {uri, revision.load()};
    }
    void apply(const std::string& next) {
        std::lock_guard<std::mutex> lock(mutex);
        uri=next;
        ++revision;
    }
    bool changed(const Request& req) const {
        return revision.load()!=req.revision;
    }
    // Новый запрос из GUI не должен потеряться при ошибке старого потока.
    void finish(const Request& req) {
        std::lock_guard<std::mutex> lock(mutex);
        if (!changed(req)) {
            uri.clear();
            ++revision;
        }
    }
private:
    std::mutex mutex;
    std::string uri;
    std::atomic<uint64_t> revision{0};
};
static Connection g_connection;

static void set_status(const std::string& value) {
    std::lock_guard<std::mutex> lock(g_status.status_mutex);
    g_status.message = value;
    g_status.log.push_back(value);
    while (g_status.log.size() > 100) g_status.log.pop_front();
}
// Все диагностические сообщения приложения и SoapySDR — в журнал ImGui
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
#ifndef PLUTO_DSP_ONLY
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

#endif

using TextFrame = std::array<uint8_t, FRAME_BYTES>;

// CRC-16/CCITT-FALSE: 0x1021, начальное значение 0xFFFF, MSB first.
static uint16_t crc16(const uint8_t* data, size_t count) {
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < count; ++i) {
        crc ^= uint16_t(data[i]) << 8;
        for (int j = 0; j < 8; ++j)
            crc = uint16_t((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    return crc;
}

// Один и тот же скремблер на TX и RX, перезапуск после каждого Баркера.
// Длинные серии нулей в заполнителе не дают постоянной составляющей.
static void whiten(TextFrame& frame) {
    uint32_t state = 0x6d2b79f5u;
    for (auto& b : frame) {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        b ^= uint8_t(state);
    }
}

static bool valid_text(const std::string& s) {
    if (s.empty() || s.size() > TEXT_MAX) return false;
    for (size_t i=0; i<s.size();) {
        uint8_t c = uint8_t(s[i++]);
        if (c == 0) return false;
        if (c < 0x80) continue;
        if (c < 0xc2 || c > 0xf4) return false;
        int extra = c < 0xe0 ? 1 : c < 0xf0 ? 2 : 3;
        if (i + extra > s.size()) return false;
        uint8_t next = uint8_t(s[i]);
        if ((c==0xe0 && next<0xa0) || (c==0xed && next>=0xa0) ||
            (c==0xf0 && next<0x90) || (c==0xf4 && next>=0x90)) return false;
        while (extra--) if ((uint8_t(s[i++]) & 0xc0) != 0x80) return false;
    }
    return true;
}

static std::string encode_text(const std::string& text, uint16_t id) {
    if (!valid_text(text)) return {};
    TextFrame f{};
    f[0]='S'; f[1]='T'; f[2]=uint8_t(id >> 8); f[3]=uint8_t(id);
    f[4]=uint8_t(text.size());
    std::copy(text.begin(), text.end(), f.begin()+HEADER_BYTES);
    uint16_t crc = crc16(f.data(), HEADER_BYTES + text.size());
    f[FRAME_BYTES-2]=uint8_t(crc >> 8);
    f[FRAME_BYTES-1]=uint8_t(crc);
    whiten(f);
    std::string bits;
    bits.reserve(TEXT_BITS);
    for (auto b : f)
        for (int j=7; j>=0; --j) bits += char('0' + ((b >> j) & 1));
    return bits;
}

static bool decode_text(const std::string& bits, std::string& text, uint16_t& id) {
    if (bits.size() != TEXT_BITS) return false;
    TextFrame f{};
    for (size_t i=0; i<bits.size(); ++i)
        f[i/8] = uint8_t((f[i/8] << 1) | (bits[i] - '0'));
    whiten(f);
    size_t len = f[4];
    if (f[0]!='S' || f[1]!='T' || len==0 || len>TEXT_MAX) return false;
    uint16_t received = uint16_t(f[FRAME_BYTES-2] << 8 | f[FRAME_BYTES-1]);
    if (received != crc16(f.data(), HEADER_BYTES+len)) return false;
    std::string result(reinterpret_cast<const char*>(f.data()+HEADER_BYTES), len);
    if (!valid_text(result)) return false;
    text = std::move(result);
    id = uint16_t(f[2] << 8 | f[3]);
    return true;
}

static std::string local_bits() {
    std::string bits;
    for (int b : TX_BITS) {
        if (b != 0 && b != 1) return {};
        bits += char('0' + b);
    }
    return bits;
}

// TX: модуляция → вставка нулей → прямоугольный фильтр → свёртка
static bool build_tx_waveform(std::vector<Complex>& y, bool qpsk, bool text,
                              const std::string& bits) {
    const int ns = frame_symbol_count(qpsk, text);
    if (bits.size() != size_t(bit_count(text))) return false;
    const int ups_size = (ns - 1) * L + 1;
    const int y_size = ups_size + H_SIZE - 1;
    y.assign(y_size, Complex{});
    std::vector<Complex> arr_mod(ns);
    // Баркер передаётся как BPSK и при BPSK, и при QPSK полезных данных.
    for (int i = 0; i < BARKER_SIZE; ++i)
        arr_mod[i] = Complex(BARKER[i], 0.0);
    for (int i = 0; i < symbol_count(qpsk, text); ++i) {
        if (qpsk) {
            // Первый бит — I, второй — Q. Нечётный последний бит дополняется нулём
            const bool bi = bits[2*i] == '1';
            const bool bq = size_t(2*i+1) < bits.size() && bits[2*i+1] == '1';
            arr_mod[BARKER_SIZE + i] = Complex(bi ? 1.0 : -1.0, bq ? 1.0 : -1.0) / std::sqrt(2.0);
        } else {
            arr_mod[BARKER_SIZE + i] = bits[i] == '1' ? 1.0 : -1.0;
        }
    }
    std::vector<Complex> upsampled(ups_size);
    for (int i = 0; i < ns; ++i) upsampled[i*L] = arr_mod[i];
    Complex h[H_SIZE];
    for (int i = 0; i < H_SIZE; ++i) h[i] = Complex(1.0, 0.0);
    for (int n = 0; n < y_size; ++n)
        for (int j = 0; j < H_SIZE; ++j)
            if (n >= j && n-j < ups_size) y[n] += upsampled[n-j] * h[j];
    return true;
}

// Замена сообщения только между полными периодами «кадр + пауза».
static void request_text(const std::string& message) {
    std::lock_guard<std::mutex> lock(g_status.tx_mutex);
    g_status.requested_text = message;
    ++g_status.revision;
}

class TxRepeater {
public:
    TxRepeater(bool qpsk, bool text) : qpsk_(qpsk), text_(text), length_(packet_samples(qpsk,text)) {
        if (!text_) {
            auto pattern = local_bits();
            if (!build_tx_waveform(wave_, qpsk_, false, pattern))
                set_status("В tx_bits.h разрешены только значения 0 и 1");
        }
    }

    void fill(int16_t* out, size_t n, double amplitude) {
        for (size_t i=0; i<n; ++i) {
            if (text_ && pos_==0) update();
            Complex z = pos_ < wave_.size() ? wave_[pos_] * amplitude : Complex{};
            out[2*i]=int16_t(z.real());
            out[2*i+1]=int16_t(z.imag());
            if (++pos_ == 2*length_) pos_=0;
        }
    }
private:
    void update() {
        std::string msg;
        {
            std::lock_guard<std::mutex> lock(g_status.tx_mutex);
            if (revision_ == g_status.revision) return;
            revision_ = g_status.revision;
            msg = g_status.requested_text;
        }
        wave_.clear();
        if (!msg.empty()) {
            auto bits = encode_text(msg, uint16_t(revision_));
            if (build_tx_waveform(wave_, qpsk_, true, bits))
                gui_log("TX #%u: %zu байт UTF-8", unsigned(uint16_t(revision_)), msg.size());
            else set_status("Ошибка кодирования UTF-8");
        }
        g_status.applied_revision = revision_;
    }
    const bool qpsk_, text_;
    const size_t length_;
    size_t pos_=0;
    uint64_t revision_=0;
    std::vector<Complex> wave_;
};

#ifndef PLUTO_DSP_ONLY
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

#endif
//  LIVE DSP ДЛЯ ГРАФИКОВ 
// Прямоугольный согласованный фильтр RX повторяет алгоритм старой свёртки,
// но реализован поточно (сохраняет 10 последних отсчётов между пакетами)
// Офлайн и LIVE используют один декодер, включая запись symbols.txt
static constexpr int kFftSize = 256;
static constexpr int kWaterfallRows = 128;
static constexpr int kSymbolCapacity = N > TEXT_BITS ? N : TEXT_BITS;
// Нормированная ошибка, коэффициенты — стартовые для цифровой PI-петли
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

// ================= ЧАСТОТНАЯ СИНХРОНИЗАЦИЯ (SDR.pdf, 0.3) =================
static constexpr double CARRIER_PI = 3.14159265358979323846;
// Петля Костаса из vova.cpp. Частота в рад/символ.
static constexpr double COSTAS_KP = 0.12;
static constexpr double COSTAS_KI = 0.002;

// FFT переменного размера только для оценки CFO, waterfall не меняется.
static void carrier_fft(std::vector<Complex>& a) {
    const size_t n=a.size();
    for (size_t i=1,j=0;i<n;++i) {
        size_t bit=n>>1;
        for (;j&bit;bit>>=1) j^=bit;
        j^=bit;
        if(i<j) std::swap(a[i],a[j]);
    }
    for(size_t len=2;len<=n;len<<=1) {
        const Complex wlen=std::polar(1.0,-2*CARRIER_PI/len);
        for(size_t i=0;i<n;i+=len) {
            Complex w(1,0);
            for(size_t j=0;j<len/2;++j) {
                const Complex u=a[i+j],v=a[i+j+len/2]*w;
                a[i+j]=u+v;a[i+j+len/2]=u-v;w*=wlen;
            }
        }
    }
}

// 0.3.1: убираем PSK-модуляцию степенью M, ищем максимум FFT и делим частоту на M.
// Работаем по IQ активной части пакета, ДО согласованного фильтра/Баркера.
// У BPSK y^2, у QPSK y^4. Диагональное QPSK даёт -1 в четвёртой
// степени, а BPSK-Баркер +1; поэтому учитываем знак известных участков.
static double estimate_coarse_cfo(const std::vector<Complex>& raw, bool qpsk) {
    const size_t count=std::min<size_t>(raw.size(),2048);
    if(count<4) return 0;
    const int m=qpsk?4:2;
    size_t nfft=1;while(nfft<4*count)nfft<<=1;
    double peak=0;
    for(size_t i=0;i<count;++i)peak=std::max(peak,std::abs(raw[i]));
    if(peak<1e-12)return 0;
    std::vector<Complex> spectrum(nfft);
    for(size_t i=0;i<count;++i) {
        const Complex x=raw[i]/peak;
        Complex v=x*x;
        if(qpsk) {
            v*=v;
            if(i>=static_cast<size_t>(BARKER_SIZE*L))v=-v;
        }
        const double hann=0.5-0.5*std::cos(2*CARRIER_PI*i/(count-1));
        spectrum[i]=v*hann;
    }
    carrier_fft(spectrum);
    size_t best=0;
    for(size_t i=1;i<nfft;++i)if(std::norm(spectrum[i])>std::norm(spectrum[best]))best=i;
    // Параболическое уточнение FFT-пика (zero padding сам по себе не повышает разрешение).
    const double a=std::log(std::norm(spectrum[(best+nfft-1)%nfft])+1e-30);
    const double b=std::log(std::norm(spectrum[best])+1e-30);
    const double c=std::log(std::norm(spectrum[(best+1)%nfft])+1e-30);
    const double den=a-2*b+c;
    const double delta=den<-1e-12?std::clamp(0.5*(a-c)/den,-0.5,0.5):0.0;
    double bin=static_cast<double>(best)+delta;
    if(bin>=nfft/2.0)bin-=nfft;
    if(bin<-static_cast<double>(nfft)/2.0)bin+=nfft;
    return bin*SAMPLE_RATE/(nfft*m);
}

// Петля Костаса после Gardner. На каждом кадре заново оцениваем фазу
// по Баркеру, частоту переносим между кадрами одного декодера.
struct CostasLoop {
    double phase=0, omega=0, error=0;

    Complex step(Complex input, bool qpsk) {
        const Complex cur = input * Complex(std::cos(-phase), std::sin(-phase));
        const Complex dec = qpsk
            ? Complex(cur.real() >= 0 ? 1.0 : -1.0, cur.imag() >= 0 ? 1.0 : -1.0)
            : Complex(cur.real() >= 0 ? 1.0 : -1.0, 0.0);
        error = std::imag(cur * std::conj(dec));
        omega = std::clamp(omega + COSTAS_KI * error, -0.5, 0.5);
        phase += omega + COSTAS_KP * error;
        if (phase > CARRIER_PI) phase -= 2*CARRIER_PI;
        else if (phase < -CARRIER_PI) phase += 2*CARRIER_PI;
        return cur;
    }
};

//  RX BPSK/QPSK
// Поиск по энергии, грубая CFO, СФ, Баркер, Gardner TED + PI, Costas.
struct DecodedFrame {
    bool valid = false;
    std::string bits;
    std::string message;
    uint16_t message_id = 0;
    size_t rejected = 0;
    std::vector<Complex> synced_symbols;
    size_t frames = 0, start_sample = 0;
    int errors_to_local_pattern = 0;
    double on_off_ratio = 0;
    double barker_correlation = 0;
    double barker_offset = 0; // начальная поправка времени в отсчётах
    bool coarse_cfo_applied=false, costas_applied=false;
    double phase_rad=0;
    double coarse_cfo_hz=0, residual_cfo_hz=0, costas_error=0, barker_phase_deg=0;
    double timing_error = 0, strobe_phase = 0;
};

class PacketDecoder {
public:
    void reset(bool qpsk = false, bool text = false) {
        qpsk_ = qpsk;
        text_ = text;
        ns_ = symbol_count(qpsk, text);
        packet_ = packet_samples(qpsk, text);
        period_ = 2ull * packet_;
        pad_ = 3*L + (size_t)ns_/20; // запас для коррекции времени на длинных пакетах
        raw_.assign(6*period_ + 2*pad_, Complex{});
        count_ = 0; have_reported_ = false; last_start_ = 0;
        latest_ = DecodedFrame{};
        costas_ = {};
        previous_coarse_ = g_status.coarse_cfo_enabled.load();
    }
    explicit PacketDecoder(bool qpsk = false, bool text = false) { reset(qpsk, text); }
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
        const size_t origin=start-pad_;
        const size_t length=packet_+2*pad_;
        if (origin+length>count_) return false;

        // Грубая частотная синхронизация по активной части пакета.
        const bool coarse_enabled=g_status.coarse_cfo_enabled.load();
        const bool fine_enabled=g_status.costas_enabled.load();
        // При смене режима грубой коррекции меняется остаточная частота.
        if (!fine_enabled || coarse_enabled != previous_coarse_) costas_ = {};
        previous_coarse_ = coarse_enabled;
        double cfo_hz=0;
        if(coarse_enabled) {
            const size_t n=std::min<size_t>(packet_,2048);
            std::vector<Complex> active(n);
            for(size_t j=0;j<n;++j)active[j]=at(start+j);
            cfo_hz=estimate_coarse_cfo(active,qpsk_);
        }
        // r[n]=s[n]*exp(+j*2*pi*df*n/Fs); компенсируем отрицательным углом.
        const Complex rot_step=std::polar(1.0,-2*CARRIER_PI*cfo_hz/SAMPLE_RATE);
        Complex rot(1,0),acc{};
        // Прежний согласованный фильтр, но теперь после компенсации CFO.
        std::array<Complex,L> hist{};
        std::vector<Complex> filtered(length);
        for(size_t j=0;j<length;++j) {
            const Complex z=at(origin+j)*rot;
            acc+=z-hist[j%L];hist[j%L]=z;
            filtered[j]=acc/(L*32768.0);
            rot*=rot_step;
            if((j+1)%1024==0)rot=std::polar(1.0,-2*CARRIER_PI*cfo_hz*(j+1)/SAMPLE_RATE);
        }
        auto interp=[&](double t) {
            if (t<0 || t>=length-1) return Complex{};
            size_t k=(size_t)std::floor(t); double f=t-k;
            return filtered[k]*(1-f)+filtered[k+1]*f;
        };
        // Нормированная комплексная корреляция с Баркером на выходе СФ.
        // Модуль корреляции инвариантен к постоянному повороту IQ.
        // Начальную фазу для Костаса оценим позднее, по символам после TED.
        auto barker_score = [&](double t0) {
            Complex corr{};
            double energy=0.0;
            for (int j=0; j<BARKER_SIZE; ++j) {
                const Complex z=interp(t0+j*L);
                corr+=z*static_cast<double>(BARKER[j]);
                energy+=std::norm(z);
            }
            return energy>1e-12 ? std::abs(corr)/std::sqrt(BARKER_SIZE*energy) : 0.0;
        };
        const double nominal_t=static_cast<double>(pad_)+L-1;
        const int radius=2*L; // ±20 IQ вокруг грубой энергетической границы
        int best_delta=0;
        double best_corr=-1.0;
        for (int delta=-radius; delta<=radius; ++delta) {
            const double score=barker_score(nominal_t+delta);
            if (score>best_corr) { best_corr=score; best_delta=delta; }
        }
        // Отбрасываем кадр, если известная последовательность не найдена.
        if (best_corr<BARKER_THRESHOLD) return false;
        // Уточняем максимум с шагом 0.1 IQ с помощью той же интерполяции.
        double first_t=nominal_t+best_delta;
        if (std::abs(best_delta)<radius) {
            for (int j=-10; j<=10; ++j) {
                const double candidate=nominal_t+best_delta+0.1*j;
                const double score=barker_score(candidate);
                if (score>best_corr) { best_corr=score; first_t=candidate; }
            }
        }
        const double corrected_start_d=static_cast<double>(origin)+first_t-(L-1);
        if (corrected_start_d<0) return false;
        const size_t corrected_start=static_cast<size_t>(std::llround(corrected_start_d));
        if (have_reported_ && corrected_start<=last_start_+packet_/2) return false;

        // Gardner из раздела 0.2.1 SDR.pdf + существующий PI-фильтр.
        // Начинаем с Баркера, чтобы петля работала до полезных символов.
        std::vector<Complex> all_symbols(BARKER_SIZE+ns_);
        double t=first_t, prev_t=t, integrator=0, e=0, strobe=0;
        Complex prev{};
        const bool sync=g_status.gardner_enabled.load();
        for (int k=0;k<BARKER_SIZE+ns_;++k) {
            if (t<0 || t>=length-1) return false;
            Complex cur=interp(t);
            all_symbols[k]=cur;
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
        // Точная синхронизация: начальная фаза по известным символам Баркера,
        // затем Costas PLL. На Баркер используем BPSK PED даже в режиме QPSK.
        double initial_phase=0;
        if(fine_enabled) {
            Complex corr{};
            for(int k=0;k<BARKER_SIZE;++k)corr+=all_symbols[k]*static_cast<double>(BARKER[k]);
            initial_phase=std::arg(corr);
            costas_.phase=initial_phase;
            for(size_t k=0;k<all_symbols.size();++k)
                all_symbols[k]=costas_.step(all_symbols[k],qpsk_&&k>=static_cast<size_t>(BARKER_SIZE));
        }
        // Баркер остаётся служебным: график, биты, symbols.txt только полезные символы.
        std::vector<Complex> symbols(all_symbols.begin()+BARKER_SIZE,all_symbols.end());
        DecodedFrame d;
        d.coarse_cfo_applied=coarse_enabled;d.costas_applied=fine_enabled;
        d.coarse_cfo_hz=cfo_hz;
        d.phase_rad=costas_.phase;
        d.residual_cfo_hz=costas_.omega*(SAMPLE_RATE/L)/(2*CARRIER_PI);
        d.costas_error=costas_.error;d.barker_phase_deg=initial_phase*180/CARRIER_PI;
        d.valid=true;d.start_sample=corrected_start;d.on_off_ratio=best_ratio;
        d.barker_correlation=best_corr;d.barker_offset=first_t-nominal_t;
        d.timing_error=e;d.strobe_phase=strobe;
        d.synced_symbols=std::move(symbols);d.bits.reserve(bit_count(text_));
        auto add_bit=[&](int bit) {
            if (d.bits.size() >= size_t(bit_count(text_))) return; // не выводим дополняющий QPSK-бит
            if (!text_ && bit!=TX_BITS[d.bits.size()]) ++d.errors_to_local_pattern;
            d.bits.push_back(char('0'+bit));
        };
        for (const auto& z : d.synced_symbols) {
            add_bit(z.real()>=0 ? 1:0);
            if (qpsk_) add_bit(z.imag()>=0 ? 1:0);
        }
        // В текстовом режиме источник сообщения — только принятые IQ.
        // Повреждённый пакет не затирает последнее корректное сообщение.
        if (text_ && !decode_text(d.bits, d.message, d.message_id)) {
            ++latest_.rejected;
            return false;
        }
        d.rejected=latest_.rejected;
        d.frames=latest_.frames+1;
        latest_=std::move(d);have_reported_=true;last_start_=corrected_start;
        return true;
    }
    std::vector<Complex> raw_;
    bool qpsk_=false, text_=false;
    int ns_=0;
    size_t packet_=0,period_=0,pad_=0,count_=0,last_start_=0;
    bool have_reported_=false;
    CostasLoop costas_;
    bool previous_coarse_=false;
    DecodedFrame latest_;
};

// Замкнутый тест в памяти. Результат не попадает в LIVE RX и не уходит на SDR.
static DecodedFrame check_text_iq(const std::string& msg, bool qpsk) {
    std::vector<Complex> wave;
    if (!build_tx_waveform(wave, qpsk, true, encode_text(msg, 1))) return {};
    PacketDecoder decoder(qpsk, true);
    std::array<int16_t, 2*960> buf{};
    decoder.feed(buf.data(), 377);
    // Декодер ищет повторяющиеся пары «кадр + пауза».
    for (size_t base=0; base<16*wave.size(); base+=960) {
        const size_t n=std::min<size_t>(960, 16*wave.size()-base);
        for (size_t i=0; i<n; ++i) {
            const size_t k=(base+i)%(2*wave.size());
            const Complex z=k<wave.size() ? 3000.0*wave[k] : Complex{};
            buf[2*i]=int16_t(z.real());
            buf[2*i+1]=int16_t(z.imag());
        }
        decoder.feed(buf.data(), n);
    }
    return decoder.latest();
}

struct PlotSnapshot {
    std::vector<double> ms, raw_i, raw_q, filt_i, filt_q;
    std::vector<double> sym_i, sym_q;
    std::vector<float> waterfall_db;
    double peak = 0.0, rms = 0.0, timing_error = 0.0, strobe_phase = 0.0;
    size_t received_samples = 0, symbols = 0;
    int waterfall_filled = 0;
    bool has_rx = false, qpsk = false, text_mode = false;
    DecodedFrame decoded;
};

class StreamMonitor {
public:
    StreamMonitor() : waterfall_(kWaterfallRows * kFftSize, -120.0f) {}

    void reset(bool qpsk = false, bool text = false) {
        std::lock_guard<std::mutex> lock(mutex_);
        view_ = PlotSnapshot{};
        view_.qpsk = qpsk;
        view_.text_mode = text;
        sym_i_.clear(); sym_q_.clear();
        time_x_.clear(); time_raw_i_.clear(); time_raw_q_.clear();
        time_filt_i_.clear(); time_filt_q_.clear();
        time_sample_index_ = 0;
        decoder_.reset(qpsk, text);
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

        // Согласованный фильтр для осциллограммы, декодер выполняет Gardner для IQ отдельно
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
            // На графике обе ветки приведены к близкому масштабу: RX filter / L
            // Непрерывная временная шкала с момента начала потока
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
        // Последние 120 мс храним между RX-буферами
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
            view_.symbols = view_.decoded.frames * (size_t)symbol_count(view_.qpsk, view_.text_mode);
            if (view_.decoded.valid && view_.decoded.frames != last_plot_frame_) {
                // Только активные символы после символьной синхронизации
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
            // Чтобы полярный график оставался полезным и в режиме TX, отбрасываем нулевые IQ-сэмплы (паузы между пакетами)
            for (size_t i = 0; i < n; i += L) {
                // На созвездии TX показываем только полезные символы, без Баркера и паузы.
                const size_t frame_len=packet_samples(view_.qpsk, view_.text_mode);
                const size_t frame_pos=(time_sample_index_-n+i)%(2*frame_len);
                if (frame_pos < static_cast<size_t>(BARKER_SIZE*L) || frame_pos >= frame_len) continue;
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

        // Waterfall: STFT FFT по 256 IQ-сэмплам, каждые 8 буферов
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
#ifndef PLUTO_DSP_ONLY
static StreamMonitor g_monitor;

static StreamMonitor g_pcm_monitor;
static std::atomic<bool> g_pcm_loading{false};
static std::atomic<size_t> g_pcm_loaded{0};
static std::atomic<size_t> g_pcm_total{0};
static std::atomic<bool> g_pcm_ready{false};

// Кнопка PCM запускает чтение в отдельном потоке
// На графиках показываем максимум последние 5 миллионов комплексных отсчётов
static void load_pcm_for_plots(const std::string& path, bool qpsk, bool text) {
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
    g_pcm_monitor.reset(qpsk, text);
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
    // Пересоздаём только SDR-поток при переключении TX/RX, не перезапуская окно
    while (g_status.running.load()) {
    const auto connection = g_connection.snapshot();
    if (connection.uri.empty()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        continue;
    }
    const bool is_tx = g_status.desired_tx.load();
    g_status.is_tx = is_tx;
    const bool qpsk = g_status.desired_qpsk.load();
    g_status.active_qpsk = qpsk;
    const bool text = g_status.desired_text.load();
    g_status.active_text = text;
    const int y_size = packet_samples(qpsk, text);
    g_monitor.reset(qpsk, text);
    // Запоминаем смену режима даже если пользователь быстро переключился обратно.
    bool restart = false;
    auto config_changed = [&] {
        restart = restart || g_connection.changed(connection) ||
                  g_status.desired_tx.load()!=is_tx ||
                  g_status.desired_qpsk.load()!=qpsk || g_status.desired_text.load()!=text;
        return restart;
    };
    set_status(std::string("Режим: ") + (is_tx ? "TX" : "RX") + " (подключение)");

    //  ОБЩАЯ ИНИЦИАЛИЗАЦИЯ 
    SoapySDRKwargs args = {};
    SoapySDRKwargs_set(&args, "driver", "plutosdr");

    SoapySDRKwargs_set(&args, "uri", connection.uri.c_str());
    SoapySDRKwargs_set(&args, "direct", "1");
    SoapySDRKwargs_set(&args, "loopback", "0");

    set_status("Подключение к " + connection.uri + "...");
    SoapySDRDevice *sdr = SoapySDRDevice_make(&args);
    SoapySDRKwargs_clear(&args);

    if (sdr == NULL)
    {
        gui_log("SoapySDRDevice_make fail: %s\n", SoapySDRDevice_lastError());
        set_status(std::string("Connection failed: ") + SoapySDRDevice_lastError());
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        continue; // Окно остаётся открытым, TX/RX можно выбрать до подключения
    }

    if (!g_status.running.load() || config_changed()) {
        SoapySDRDevice_unmake(sdr);
        continue;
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
    double gain_val = is_tx ? g_status.tx_gain.load() : g_status.rx_gain.load();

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
    if (!g_status.running.load() || config_changed()) {
        SoapySDRDevice_deactivateStream(sdr, stream, 0, 0);
        SoapySDRDevice_closeStream(sdr, stream);
        SoapySDRDevice_unmake(sdr);
        continue;
    }
    set_status("Подключено " + connection.uri + (is_tx ? " TX" : " RX"));
    g_status.connected_revision = connection.revision;
    g_status.device_connected = true;

    const long timeoutUs = 400000;

        //  РЕЖИМ ПЕРЕДАТЧИКА 
    if (is_tx)
    {
        TxRepeater tx(qpsk, text);
        std::vector<int16_t> tx_buff(2 * mtu);
        gui_log("TX: пакет %d IQ + %d нулей", y_size, y_size);
        while (g_status.running.load() && !config_changed()) {
            apply_live_gain(sdr, direction, gain_val);
            apply_live_frequency(sdr, direction, freq);
            tx.fill(tx_buff.data(), mtu, g_status.tx_amplitude.load());
            // Непрерывный поток без привязки к часам устройства.
            // При короткой записи досылаем оставшиеся IQ того же буфера.
            size_t sent=0;
            while (sent<mtu && g_status.running.load() && !config_changed()) {
                const void* buffs[] = { tx_buff.data()+2*sent };
                int flags=0;
                int st = SoapySDRDevice_writeStream(sdr, stream, buffs, mtu-sent,
                                                    &flags, 0, timeoutUs);
                if (st == SOAPY_SDR_TIMEOUT) continue;
                if (st<=0) {
                    set_status(st==0 ? "TX: запись 0 IQ" :
                        std::string("TX stream error: ")+SoapySDR_errToStr(st));
                    break;
                }
                sent += size_t(st);
            }
            if (sent!=mtu) break;
            g_monitor.on_samples(tx_buff.data(), mtu, false);
            g_status.tx_packets++;
        }
        g_status.device_connected = false;
        if (text) request_text({});
        gui_log("Передача завершена.\n");
    }

    //  РЕЖИМ ПРИЁМНИКА 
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
            g_status.device_connected = false;
            g_connection.finish(connection);
            continue;
        }

        FILE *fp_out = fopen("rx_recv.pcm", "wb");

        if (!fp_out)
        {
            gui_log("Error opening file for writing\n");
            free(rx_buffer);
            SoapySDRDevice_deactivateStream(sdr, stream, 0, 0);
            SoapySDRDevice_closeStream(sdr, stream);
            SoapySDRDevice_unmake(sdr);
            g_status.device_connected = false;
            g_connection.finish(connection);
            continue;
        }

        gui_log("Streaming started. Waiting for signal...\n");

        int flags;
        long long timeNs;
        size_t total_samples = 0;
        const size_t iteration_limit = 5000;

        for (size_t i = 0;
             g_status.running.load() && !config_changed(); i++)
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

        g_status.device_connected = false;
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
            PacketDecoder offline(qpsk, text);
            std::array<int16_t, 1920> block{};
            size_t got;
            while ((got=fread(block.data(), 2*sizeof(int16_t), 960, fp))>0)
                offline.feed(block.data(), got, fp_sync);
            if (ferror(fp)) gui_log("Ошибка чтения PCM");
            gui_log("symbols.txt: %zu полезных символов после Gardner / Costas", offline.latest().frames*(size_t)symbol_count(qpsk, text));
        }
        if (fp) fclose(fp);
        if (fp_sync) fclose(fp_sync);

    }

    //  ЗАВЕРШЕНИЕ 
    SoapySDRDevice_deactivateStream(sdr, stream, 0, 0);
    SoapySDRDevice_closeStream(sdr, stream);
    SoapySDRDevice_unmake(sdr);

    g_status.device_connected = false;
    if (g_status.running.load() && config_changed()) {
        set_status("Предыдущий поток SDR закрыт");
        continue;
    }
    g_connection.finish(connection);
    } // while (running): при ошибке можно подключиться снова
    set_status("SDR finished");
    gui_log("Done!\n");
    return EXIT_SUCCESS;
}
//  ПАНЕЛИ ImGui / ImPlot 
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
    ImGui::TextDisabled("Непрерывная временная ось");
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
    ImGui::TextDisabled("Радиус = |IQ|, угол = arg(I+jQ). RX: после Gardner / Costas, TX: активные IQ.");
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
        pixels[i] = std::pow(value, gamma); 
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

static void draw_connection() {
    static bool use_ip = false;
    static char address[64] = "192.168.3.1";
    const auto selected = g_connection.snapshot();
    const bool connected = g_status.device_connected.load();
    ImGui::TextUnformatted("Подключение SDR");
    ImGui::BeginDisabled(!g_status.running.load());
    if (ImGui::RadioButton("USB", !use_ip)) use_ip=false;
    ImGui::SameLine();
    if (ImGui::RadioButton("IP", use_ip)) use_ip=true;
    if (use_ip) ImGui::InputText("IPv4", address, sizeof(address));
    const std::string next = use_ip ? ip_uri(address) : "usb:";
    if (next.empty())
        ImGui::TextWrapped("Введи IPv4, например 192.168.3.1");
    ImGui::BeginDisabled(next.empty());
    if (ImGui::Button(selected.uri.empty() ? "Подключить" : "Переподключить", ImVec2(-1,0))) {
        g_connection.apply(next);
        set_status("Выбрано устройство " + next);
    }
    ImGui::EndDisabled();
    if (!selected.uri.empty()) {
        const bool active = connected && selected.revision==g_status.connected_revision.load();
        ImGui::TextWrapped("%s: %s", active ? "Подключено" : "Выбрано", selected.uri.c_str());
        if (ImGui::Button("Отключить", ImVec2(-1,0))) {
            g_connection.apply({});
            set_status("Запрошено отключение SDR");
        }
    } else if (connected) {
        ImGui::TextDisabled("Закрытие потока...");
    }
    ImGui::EndDisabled();
    ImGui::Separator();
}

static void draw_text_tx() {
    // Поле больше лимита пакета, чтобы не обрезать вставляемую строку молча.
    static char draft[4096] = {};
    ImGui::TextUnformatted("Сообщение TX");
    ImGui::InputTextMultiline("##TextTX", draft, sizeof(draft), ImVec2(-1, 86));
    const std::string message(draft);
    ImGui::Text("UTF-8: %zu / %d байт", message.size(), TEXT_MAX);
    if (message.size()>TEXT_MAX)
        ImGui::TextColored(ImVec4(1,0.65f,0.3f,1), "Сократите сообщение");
    const bool ready = g_status.running.load() && g_status.device_connected.load() &&
        g_status.connected_revision.load()==g_connection.snapshot().revision &&
        g_status.is_tx.load() && g_status.active_text.load() &&
        g_status.active_qpsk.load()==g_status.desired_qpsk.load();
    ImGui::BeginDisabled(!ready || !valid_text(message));
    if (ImGui::Button("Передавать", ImVec2(-1, 0))) request_text(message);
    ImGui::EndDisabled();
    std::string current;
    uint64_t revision;
    {
        std::lock_guard<std::mutex> lock(g_status.tx_mutex);
        current = g_status.requested_text;
        revision = g_status.revision;
    }
    ImGui::BeginDisabled(current.empty());
    if (ImGui::Button("Остановить повторы", ImVec2(-1, 0))) {
        request_text({});
        current.clear();
    }
    ImGui::EndDisabled();
    if (!ready) ImGui::TextDisabled("Ожидание подключения TX");
    else if (current.empty()) ImGui::TextDisabled("Текст не передаётся");
    else {
        ImGui::Text("%s #%u", revision==g_status.applied_revision.load() ?
                    "Повтор TX" : "В очереди", unsigned(uint16_t(revision)));
        ImGui::TextWrapped("%s", current.c_str());
    }

    static std::string tested, result;
    static bool tested_qpsk=false;
    const bool qpsk=g_status.desired_qpsk.load();
    ImGui::BeginDisabled(!current.empty() || !valid_text(message));
    if (ImGui::Button("Тест IQ без SDR", ImVec2(-1, 0))) {
        tested=message;
        tested_qpsk=qpsk;
        auto frame=check_text_iq(tested, qpsk);
        result=frame.valid && frame.message==tested ?
            "Тест IQ, CRC OK: "+frame.message : "Тест IQ: ошибка приёма";
    }
    ImGui::EndDisabled();
    if (tested==message && tested_qpsk==qpsk && !result.empty())
        ImGui::TextWrapped("%s", result.c_str());
}

static void draw_text_rx(const PlotSnapshot& s, bool pcm) {
    ImGui::TextUnformatted(pcm ? "Последний текст из PCM" : "Последний текст RX");
    if (s.decoded.valid) {
        ImGui::TextColored(ImVec4(0.23f,0.93f,0.56f,1),
            "#%u  |  %zu байт  |  CRC OK", unsigned(s.decoded.message_id), s.decoded.message.size());
        ImGui::TextWrapped("%s", s.decoded.message.c_str());
        if (ImGui::Button("Копировать текст", ImVec2(-1,0)))
            ImGui::SetClipboardText(s.decoded.message.c_str());
    } else {
        ImGui::TextWrapped("Ожидание кадра с Баркером и верной CRC.");
    }
    ImGui::Text("Кадры OK: %zu | Отброшено: %zu", s.decoded.frames, s.decoded.rejected);
}

static void draw_rx_bits(const PlotSnapshot& s) {
    ImGui::Text("RX: ПРИНЯТЫЕ БИТЫ %s", s.qpsk ? "QPSK" : "BPSK");
    if (!s.has_rx) {
        return;
    }
    if (!s.decoded.valid) {
        ImGui::TextDisabled("Ожидание пакета с кодом Баркера-13...");
        return;
    }
    if (s.text_mode) {
        ImGui::Text("Биты сообщения: %zu", 8*s.decoded.message.size());
        std::string payload;
        for (unsigned char c : s.decoded.message)
            for (int j=7; j>=0; --j) payload += char('0'+((c>>j)&1));
        ImGui::TextWrapped("%s", payload.c_str());
    } else {
        ImGui::TextWrapped("RX: %s", s.decoded.bits.c_str());
        ImGui::Text("Принято битов: %zu", s.decoded.bits.size());
        ImGui::TextWrapped("TX (локальный шаблон): %s", local_bits().c_str());
        ImGui::Text("Несовпадений: %d / %d", s.decoded.errors_to_local_pattern, N);
    }
    ImGui::Text("Пакетов декодировано: %zu", s.decoded.frames);
    ImGui::Text("Начало пакета: IQ %zu", s.decoded.start_sample);
    ImGui::Text("Сигнал/пауза: %.1f x", s.decoded.on_off_ratio);
    ImGui::Text("Баркер: %.3f / 1.0", s.decoded.barker_correlation);
    ImGui::Text("Начальная поправка: %+.2f IQ", s.decoded.barker_offset);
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
        if (s.text_mode) ImGui::Text("Отклонено текстовых кадров: %zu", s.decoded.rejected);
        else if (s.decoded.valid) ImGui::TextWrapped("RX биты: %s", s.decoded.bits.c_str());
    }
    ImGui::Text("Gardner e: %+.6f | strobe: %.4f / %d", s.timing_error, s.strobe_phase, L);
    if(s.decoded.valid) {
        ImGui::Text("CFO FFT: %+.1f Hz | Costas: %+.1f Hz",s.decoded.coarse_cfo_hz,s.decoded.residual_cfo_hz);
        ImGui::Text("Costas PED: %+.5f",s.decoded.costas_error);
    }
    ImGui::Text("Waterfall: %d / %d строк", s.waterfall_filled, kWaterfallRows);
    ImGui::Text("GUI FPS: %.1f", ImGui::GetIO().Framerate);
    ImGui::Separator();
    ImGui::TextWrapped("Оригинальные файлы RX: rx_recv.pcm (первые 5000 буферов), "
                       "symbols.txt (создаётся при завершении RX тем же декодером).");
    const int y_size = packet_samples(s.qpsk, s.text_mode);
    ImGui::Text("TX: %d IQ (Баркер + данные) + %d IQ нулей", y_size, y_size);
    ImGui::Text("PCM загрузка: %zu / %zu, %s", g_pcm_loaded.load(),
        g_pcm_total.load(), g_pcm_loading.load() ? "идёт" : "не идёт");
    ImGui::Separator();
    ImGui::TextUnformatted("Журнал событий:");
    ImGui::BeginChild("##EventLog", ImVec2(0, 90), true);
    for (const std::string& line : logs) ImGui::TextWrapped("%s", line.c_str());
    ImGui::EndChild();
}

// Новый main: OpenGL/GLFW живёт только в UI-потоке, SoapySDR только в рабочем потоке.
int main(int argc, char* argv[]) {
    // ./main открывает GUI сразу в RX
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
    // Кириллица для подписей на русском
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
            // Ctrl+C завершает SDR, но UI ещё позволяет просмотреть последние данные
            // Закрывается кнопкой «Закрыть окно» или системным крестиком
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
                            g_status.desired_tx.load() ? "TX" : "RX",
                            g_status.device_connected.load() ? "CONNECTED" : "DISCONNECTED",
                            show_pcm ? "PCM" : "LIVE");
        ImGui::Separator();

        const float left_width = 310.0f;
        ImGui::BeginChild("##Controls", ImVec2(left_width, 0), true);
        ImGui::TextUnformatted("УПРАВЛЕНИЕ");
        ImGui::Separator();
        ImGui::TextUnformatted("Режим PlutoSDR:");
        bool selected_tx = g_status.desired_tx.load();
        if (ImGui::RadioButton("TX", selected_tx)) { g_status.desired_tx = true; show_pcm = false; }
        ImGui::SameLine();
        if (ImGui::RadioButton("RX", !selected_tx)) { g_status.desired_tx = false; show_pcm = false; }
        if (g_status.device_connected.load() && g_status.is_tx.load() != g_status.desired_tx.load())
            ImGui::TextDisabled("Переключение потока SDR...");
        ImGui::TextUnformatted("Модуляция TX/RX:");
        bool selected_qpsk = g_status.desired_qpsk.load();
        if (ImGui::RadioButton("BPSK", !selected_qpsk)) g_status.desired_qpsk = false;
        ImGui::SameLine();
        if (ImGui::RadioButton("QPSK", selected_qpsk)) g_status.desired_qpsk = true;
        if (g_status.device_connected.load() && g_status.active_qpsk.load() != g_status.desired_qpsk.load())
            ImGui::TextDisabled("Переключение модуляции...");
        if (show_pcm || g_status.device_connected.load())
            ImGui::TextDisabled("Графики: %s", s.qpsk ? "QPSK" : "BPSK");
        ImGui::Text("Формат: CS16  |  Fs: 1 MHz");
        ImGui::Spacing();
        ImGui::TextUnformatted("Данные TX / RX:");
        const bool text_mode = g_status.desired_text.load();
        if (ImGui::RadioButton("Текст", text_mode)) g_status.desired_text = true;
        ImGui::SameLine();
        if (ImGui::RadioButton("tx_bits.h", !text_mode)) g_status.desired_text = false;
        ImGui::Separator();
        draw_connection();
        if (g_status.desired_text.load()) {
            ImGui::TextWrapped("На TX и RX должны совпадать частота и модуляция.");
            if (g_status.desired_tx.load()) draw_text_tx();
        }
        if (!g_status.desired_tx.load() || show_pcm) {
            if (s.text_mode && (show_pcm || s.has_rx)) draw_text_rx(s, show_pcm);
            if (ImGui::CollapsingHeader("RX: декодированные биты",
                    s.text_mode ? 0 : ImGuiTreeNodeFlags_DefaultOpen))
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
            ImGui::TextDisabled("TX amplitude: цифровой масштаб");
            double tx_mhz = g_status.tx_freq_mhz.load();
            double rx_mhz = g_status.rx_freq_mhz.load();
            if (ImGui::InputDouble("TX freq MHz", &tx_mhz, 1.0, 10.0, "%.3f")) {
                if (tx_mhz >= 70.0 && tx_mhz <= 6000.0) g_status.tx_freq_mhz = tx_mhz;
            }
            if (ImGui::InputDouble("RX freq MHz", &rx_mhz, 1.0, 10.0, "%.3f")) {
                if (rx_mhz >= 70.0 && rx_mhz <= 6000.0) g_status.rx_freq_mhz = rx_mhz;
            }
        }
        if (ImGui::CollapsingHeader("TX: биты и пауза", ImGuiTreeNodeFlags_DefaultOpen)) {
            const bool text = g_status.desired_text.load();
            const bool qpsk = g_status.desired_qpsk.load();
            if (text) {
                ImGui::Text("UTF-8 до %d байт + заголовок и CRC", TEXT_MAX);
                ImGui::TextDisabled("Повтор до остановки или замены");
            } else {
                ImGui::TextDisabled("Источник битов: tx_bits.h");
                ImGui::TextWrapped("Биты: %s", local_bits().c_str());
            }
            const int y_size = packet_samples(qpsk, text);
            ImGui::Text("Биты: %d | Символы: %d", bit_count(text), symbol_count(qpsk, text));
            ImGui::Text("Баркер: %d | Всего символов: %d", BARKER_SIZE, frame_symbol_count(qpsk, text));
            if (!text && qpsk && N % 2) ImGui::TextDisabled("Последний QPSK-символ дополнен нулём");
            ImGui::Text("Пакет: %d IQ, пауза: %d IQ", y_size, y_size);
        }
        if (ImGui::CollapsingHeader("Открыть PCM", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::InputText("Путь к PCM", pcm_path, sizeof(pcm_path));
            ImGui::BeginDisabled(g_pcm_loading.load());
            if (ImGui::Button("Прочитать PCM", ImVec2(-1, 0))) {
                if (pcm_thread.joinable()) pcm_thread.join();
                g_pcm_loading = true;
                show_pcm = true;
                pcm_thread = std::thread(load_pcm_for_plots, std::string(pcm_path), g_status.desired_qpsk.load(), g_status.desired_text.load());
            }
            ImGui::EndDisabled();
            if (ImGui::Button("Показать LIVE", ImVec2(-1, 0))) show_pcm = false;
            ImGui::Text("PCM: %zu / %zu IQ", g_pcm_loaded.load(), g_pcm_total.load());
            if (g_pcm_loading.load()) ImGui::TextDisabled("Чтение в фоне...");
            else if (g_pcm_ready.load()) ImGui::TextDisabled("Файл загружен, выбраны графики PCM.");
            ImGui::TextDisabled("Формат: int16 I,Q");
        }
        if (ImGui::CollapsingHeader("Символьная синхронизация", ImGuiTreeNodeFlags_DefaultOpen)) {
            bool enabled = g_status.gardner_enabled.load();
            if (ImGui::Checkbox("Gardner TED (live)", &enabled))
                g_status.gardner_enabled = enabled;
            ImGui::Text("SPS = %d | Kp = %.3f | Ki = %.5f", L, TIMING_KP, TIMING_KI);
            ImGui::Text("Строб: %.4f", s.strobe_phase);
            ImGui::Text("Ошибка: %+.6f", s.timing_error);
            ImGui::TextDisabled("Баркер-13: начальная синхронизация");
            ImGui::Text("Порог корреляции: %.2f", BARKER_THRESHOLD);
            if (s.decoded.valid) {
                ImGui::Text("Корреляция: %.3f", s.decoded.barker_correlation);
                ImGui::Text("Поправка: %+.2f IQ", s.decoded.barker_offset);
            }
        }
        if (ImGui::CollapsingHeader("Частотная синхронизация", ImGuiTreeNodeFlags_DefaultOpen)) {
            bool coarse=g_status.coarse_cfo_enabled.load();
            if(ImGui::Checkbox("Грубая CFO (FFT)",&coarse))g_status.coarse_cfo_enabled=coarse;
            bool fine=g_status.costas_enabled.load();
            if(ImGui::Checkbox("Точная (Costas PLL)",&fine))g_status.costas_enabled=fine;
            ImGui::Text("Kp = %.3f | Ki = %.4f", COSTAS_KP, COSTAS_KI);
            if(s.decoded.valid) {
                ImGui::Text("Грубая CFO: %+.2f Hz",s.decoded.coarse_cfo_hz);
                ImGui::Text("Поправка Costas: %+.2f Hz",s.decoded.residual_cfo_hz);
                ImGui::Text("Фаза Костаса: %+.3f рад", s.decoded.phase_rad);
                ImGui::Text("PED: %+.6f",s.decoded.costas_error);
                ImGui::Text("Фаза Баркера: %+.1f deg",s.decoded.barker_phase_deg);
                ImGui::TextDisabled("Оценка последнего найденного пакета");
            }else ImGui::TextDisabled("Ожидание пакета RX");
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
        if (!g_status.running.load()) {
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

#endif // PLUTO_DSP_ONLY
