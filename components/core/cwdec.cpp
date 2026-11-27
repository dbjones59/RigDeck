#include "cwdec.h"
#include <cmath>
#include <cstring>
#include <algorithm>

static const float kPi = 3.14159265358979f;
static const int kRate = 12000;
static const int kDec = 48;                       // envelope tick: 48 samples = 4 ms (250 Hz)
static const float kTickMs = 1000.0f * kDec / kRate;

// The same alphabet the FT-CW modem uses (cwx.cpp), plus the common prosigns a plain decoder
// meets on the air. Prosigns print in brackets so they are not mistaken for letters.
static const struct { const char* code; const char* text; } kMorse[] = {
    {".-", "A"}, {"-...", "B"}, {"-.-.", "C"}, {"-..", "D"}, {".", "E"}, {"..-.", "F"}, {"--.", "G"},
    {"....", "H"}, {"..", "I"}, {".---", "J"}, {"-.-", "K"}, {".-..", "L"}, {"--", "M"}, {"-.", "N"},
    {"---", "O"}, {".--.", "P"}, {"--.-", "Q"}, {".-.", "R"}, {"...", "S"}, {"-", "T"}, {"..-", "U"},
    {"...-", "V"}, {".--", "W"}, {"-..-", "X"}, {"-.--", "Y"}, {"--..", "Z"},
    {"-----", "0"}, {".----", "1"}, {"..---", "2"}, {"...--", "3"}, {"....-", "4"}, {".....", "5"},
    {"-....", "6"}, {"--...", "7"}, {"---..", "8"}, {"----.", "9"},
    {"-..-.", "/"}, {".-.-.", "+"}, {"-....-", "-"}, {"..--..", "?"}, {"-...-", "="}, {".-.-.-", "."},
    {"--..--", ","}, {"-.-.-.", ";"}, {"---...", ":"}, {".----.", "'"}, {"-.-.--", "!"}, {"-.--.", "("},
    {"-.--.-", ")"}, {".-...", "&"}, {".--.-.", "@"},
    {"...-.-", "<SK>"}, {"-...-", "<BT>"}, {".-.-.", "<AR>"}, {"-.--.", "<KN>"}, {"-.-.-", "<CT>"},
};
static const char* textOf(const char* code) {
    // Letters first: ".-.-." is both '+' and <AR>; the table order keeps the letter.
    for (auto& m : kMorse) if (!strcmp(m.code, code)) return m.text;
    return nullptr;
}

CwDecRx::CwDecRx() {}

void CwDecRx::setFreq(float f) {
    if (f < 200) f = 200;
    if (f > 2900) f = 2900;
    f0_ = f;
    afc_ = 0;
    i1_ = q1_ = i2_ = q2_ = i3_ = q3_ = pi_ = pq_ = 0;
}

int CwDecRx::wpm() const {
    if (elemMs_.empty() && !key_ && runTicks_ > 250) return 0;    // nothing heard for a while
    return (int)lroundf(1200.0f / dotMs_);
}

void CwDecRx::process(const float* s, size_t n, std::string& out) {
    // Quadrature mixer at the tracked pitch, three single-pole low-pass sections (~85 Hz), and
    // an envelope sample every 4 ms. The tracker watches the I/Q vector turn while the tone is
    // keyed: its turning rate is the pitch error, and the mixer follows it within +-200 Hz.
    const float alpha = 1.0f - expf(-2.0f * kPi * 85.0f / kRate);
    for (size_t k = 0; k < n; k++) {
        float inc = 2.0f * kPi * (f0_ + afc_) / kRate;
        ph_ += inc;
        if (ph_ > 2.0f * kPi) ph_ -= 2.0f * kPi;
        float i = s[k] * cosf(ph_), q = s[k] * sinf(ph_);
        i1_ += alpha * (i - i1_); q1_ += alpha * (q - q1_);
        i2_ += alpha * (i1_ - i2_); q2_ += alpha * (q1_ - q2_);
        i3_ += alpha * (i2_ - i3_); q3_ += alpha * (q2_ - q3_);
        if (++dec_ < kDec) continue;
        dec_ = 0;
        float env = 2.0f * sqrtf(i3_ * i3_ + q3_ * q3_);
        if (key_ && env > 0.6f * peak_) {                           // pitch tracking, on a solid tone only
            float cross = i3_ * pq_ - q3_ * pi_;
            float dot = i3_ * pi_ + q3_ * pq_;
            if (dot > 1e-9f || cross != 0) {
                float errHz = atan2f(cross, dot) / (2.0f * kPi * (kDec / (float)kRate));
                if (errHz > -300 && errHz < 300) {
                    afc_ += 0.03f * errHz;
                    if (afc_ > 200) afc_ = 200;
                    if (afc_ < -200) afc_ = -200;
                }
            }
        }
        pi_ = i3_; pq_ = q3_;
        tick(env, out);
    }
}

void CwDecRx::tick(float env, std::string& out) {
    // Signal and noise levels: the peak decays slowly; the noise level is the average envelope
    // while the tone is off (the minimum would sit near zero and let noise key the decoder).
    // The keying threshold sits between them, with hysteresis, and the squelch stays shut until
    // the tone stands about 9 dB over the noise in the filter's bandwidth.
    ticks_++;
    if (env > peak_) peak_ = env; else peak_ *= 0.9985f;
    float onThr = noise_ + 0.45f * (peak_ - noise_);
    float offThr = noise_ + 0.25f * (peak_ - noise_);
    bool strong = peak_ > 3.0f * noise_ && peak_ > 0.002f;
    // Average the envelope while the tone is off; while it is keyed the level is held, so a
    // long dah cannot pull the noise level up to itself.
    if (!key_) noise_ += (env - noise_) * 0.04f;
    else noise_ += (env - noise_) * 0.0002f;
    if (noise_ < 1e-6f) noise_ = 1e-6f;
    float snrDb = 20.0f * log10f(peak_ / noise_);
    q_ = snrDb <= 0 ? 0 : (snrDb >= 30 ? 1.0f : snrDb / 30.0f);
    bool key = key_ ? (env > offThr) : (env > onThr);
    if (!strong || ticks_ < 75) key = false;                        // 0.3 s of warm-up while levels settle

    runTicks_++;
    float runMs = runTicks_ * kTickMs;
    if (key && !key_) {                                             // key down: a gap just ended
        if (elemPending_ && runMs < 16) {
            curElemMs_ += runMs;                                    // a dropout, not a gap: the element goes on
        } else {
            if (elemPending_) commitElem();
            if (!elemMs_.empty() && !charOut_) {
                if (runMs >= 2.0f * dotMs_) {                       // a character (or word) gap
                    emitChar(out);
                    charOut_ = true;
                    if (runMs >= 5.0f * dotMs_) { out += ' '; spaceOut_ = true; }
                } else {                                            // a gap inside a character: one dot
                    gapMs_.push_back((int)lroundf(runMs));
                    if (peak_ > 3.0f * noise_)
                        dotMs_ = std::min(300.0f, std::max(20.0f, 0.7f * dotMs_ + 0.3f * runMs));
                }
            }
            charOut_ = spaceOut_ = false;
        }
        runTicks_ = 0;
    } else if (!key && key_) {                                      // key up: an element may have ended
        curElemMs_ += runMs;
        elemPending_ = true;
        runTicks_ = 0;
    } else if (!key) {                                              // still in a gap: print as soon as it is long enough
        if (elemPending_ && runMs >= 16) commitElem();
        if (!elemMs_.empty() && !charOut_ && runMs >= 2.0f * dotMs_) { emitChar(out); charOut_ = true; }
        if (charOut_ && !spaceOut_ && runMs >= 5.0f * dotMs_) { out += ' '; spaceOut_ = true; }
    }
    key_ = key;
}

void CwDecRx::commitElem() {
    if (curElemMs_ >= 12) {                                         // shorter is a glitch, not a dit
        elemMs_.push_back((int)lroundf(curElemMs_));
        if (curElemMs_ < 1.3f * dotMs_ && peak_ > 3.0f * noise_)    // clearly a dit: it measures the dot
            dotMs_ = std::min(300.0f, std::max(20.0f, 0.85f * dotMs_ + 0.15f * curElemMs_));
    }
    curElemMs_ = 0;
    elemPending_ = false;
}

void CwDecRx::emitChar(std::string& out) {
    if (elemMs_.empty()) return;
    // Decide dit from dah for this character. The gaps inside a character are one dot each, so
    // they measure the dot directly; failing that, a character holding both dits and dahs shows
    // them as two clusters. The running estimate covers the rest (T, M, O and friends) and is
    // pulled toward whatever this character measured.
    int mn = *std::min_element(elemMs_.begin(), elemMs_.end());
    int mx = *std::max_element(elemMs_.begin(), elemMs_.end());
    float dotSample = 0;
    if (!gapMs_.empty()) {
        std::vector<int> g = gapMs_;
        std::nth_element(g.begin(), g.begin() + g.size() / 2, g.end());
        dotSample = (float)g[g.size() / 2];
    } else if (mx > 1.8f * mn) {
        dotSample = (float)mn;
    }
    float thr;
    if (mx > 1.8f * mn) thr = 1.8f * mn;                            // both kinds present: split them here
    else thr = 2.0f * dotMs_;                                       // one kind only: trust the running speed
    std::string code;
    for (int d : elemMs_) code += (d < thr ? '.' : '-');
    if (dotSample > 0) dotMs_ = 0.6f * dotMs_ + 0.4f * dotSample;
    else if (code.find('.') != std::string::npos) dotMs_ = 0.8f * dotMs_ + 0.2f * mn;
    if (dotMs_ < 20) dotMs_ = 20;                                   // 60 wpm
    if (dotMs_ > 300) dotMs_ = 300;                                 // 4 wpm
    const char* t = code.size() <= 7 ? textOf(code.c_str()) : nullptr;
    out += t ? t : "#";
    elemMs_.clear();
    gapMs_.clear();
}
