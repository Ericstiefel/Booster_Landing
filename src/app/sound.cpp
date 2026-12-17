#include "app/sound.h"
#include <windows.h>
#include <mmsystem.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>
#include <thread>

static constexpr float kRate = 44100, kTau = 6.2831853f;
// Share of the way a one-pole low-pass filter goes each sample.
static float pole(float hz) { return 1 - std::exp(-kTau * hz / kRate); }

void Sound::Voice::fill(float* to, int n) {
    const float dt = 1 / kRate, slow = pole(6), f0 = pole(70), f1 = pole(180), f2 = pole(900), f3 = pole(250), deep = pole(60), rough = pole(420), air = pole(700), gust = pole(120);
    auto begin = [&](float& wait, float& since) { if (wait >= 0 && (wait -= dt) < 0) { since = 0; wait = -1; } };
    for (int i = 0; i < n; ++i) {
        begin(boom_in, boom_);
        begin(clang_in, clang_);
        if (blip_in >= 0) good_ = good;
        begin(blip_in, blip_);
        engines_ += (engines - engines_) * slow;
        wind_ += (wind - wind_) * slow;
        float x = 0;
        // Engines: a deep roar, a rougher one above it, and the crackle of the jets.
        const float a = noise(), b = noise();
        low_[0] += (a - low_[0]) * f0; low_[1] += (low_[0] - low_[1]) * f1; low_[2] += (a - low_[2]) * f1;
        mid_[0] += (b - mid_[0]) * f2; mid_[1] += (mid_[0] - mid_[1]) * f3;
        if (noise() > 0.9993f) crack_ = 1;
        crack_ *= 0.996f;
        x += engines_ * (5.5f * low_[1] + 1.6f * low_[2] + (0.45f + 0.9f * crack_) * (mid_[0] - mid_[1]));
        // Wind: the same noise, thinner.
        air_[0] += (noise() - air_[0]) * air; air_[1] += (air_[0] - air_[1]) * gust;
        x += 0.55f * wind_ * (air_[0] - air_[1]);
        if (boom_ >= 0) {  // a thump that falls in pitch, then a long rolling roar
            const float t = boom_, rise = std::min(1.0f, t / 0.004f);
            phase_ += kTau * (24 + 60 * std::exp(-5 * t)) * dt;
            deep_ += (noise() - deep_) * deep; rough_ += (noise() - rough_) * rough;
            x += rise * (1.5f * std::sin(phase_) * std::exp(-2.2f * t) + 14 * deep_ * std::exp(-0.55f * t) + 4.5f * rough_ * std::exp(-1.2f * t) + 0.9f * noise() * std::exp(-16 * t));
            if ((boom_ += dt) > 9) { boom_ = -1; phase_ = 0; }
        }
        if (clang_ >= 0) {  // steel on steel
            static const float hz[] = {97, 163, 271, 419, 688}, loud[] = {0.5f, 0.35f, 0.22f, 0.12f, 0.06f};
            for (int k = 0; k < 5; ++k) x += 0.8f * loud[k] * std::sin(kTau * hz[k] * clang_) * std::exp(-(1.6f + 0.9f * k) * clang_) * std::min(1.0f, clang_ / 0.002f);
            if ((clang_ += dt) > 4) clang_ = -1;
        }
        if (blip_ >= 0) {
            const float f = good_ ? (blip_ < 0.07f ? 660.0f : 880.0f) : 300.0f;
            x += 0.14f * std::sin(kTau * f * blip_) * std::exp(-11 * blip_) * std::min(1.0f, blip_ / 0.004f);
            if ((blip_ += dt) > 0.4f) blip_ = -1;
        }
        to[i] = std::tanh(0.9f * x);
    }
}

struct Sound::Device {
    static constexpr int kBuffers = 4, kSize = 1024;  // about 90 ms in all
    HWAVEOUT wave = nullptr;
    HANDLE ready = nullptr;
    WAVEHDR head[kBuffers] = {};
    short data[kBuffers][kSize] = {};
    std::mutex lock;
    Voice voice;
    std::atomic<bool> stop{false}, quiet{false};
    std::thread thread;

    void run() {
        float px[kSize], gain = 0;
        while (!stop) {
            for (int b = 0; b < kBuffers; ++b) {
                if (!(head[b].dwFlags & WHDR_DONE)) continue;
                { std::lock_guard<std::mutex> hold(lock); voice.fill(px, kSize); }
                for (int i = 0; i < kSize; ++i) {
                    gain += ((quiet ? 0.0f : 0.8f) - gain) * 0.002f;
                    data[b][i] = (short)(32000 * gain * px[i]);
                }
                head[b].dwFlags &= ~WHDR_DONE;
                waveOutWrite(wave, &head[b], sizeof head[b]);
            }
            WaitForSingleObject(ready, 50);
        }
    }
};

Sound::Sound() : out_(new Device) {
    Device& d = *out_;
    WAVEFORMATEX f = {WAVE_FORMAT_PCM, 1, 44100, 88200, 2, 16, 0};
    d.ready = CreateEventA(nullptr, FALSE, FALSE, nullptr);
    if (waveOutOpen(&d.wave, WAVE_MAPPER, &f, (DWORD_PTR)d.ready, 0, CALLBACK_EVENT) != MMSYSERR_NOERROR) { d.wave = nullptr; return; }
    for (int b = 0; b < Device::kBuffers; ++b) {
        d.head[b].lpData = (LPSTR)d.data[b];
        d.head[b].dwBufferLength = sizeof d.data[b];
        waveOutPrepareHeader(d.wave, &d.head[b], sizeof d.head[b]);
        d.head[b].dwFlags |= WHDR_DONE;
    }
    d.thread = std::thread([&d] { d.run(); });
}
Sound::~Sound() {
    Device& d = *out_;
    d.stop = true;
    if (d.thread.joinable()) d.thread.join();
    if (d.wave) {
        waveOutReset(d.wave);
        for (WAVEHDR& h : d.head) waveOutUnprepareHeader(d.wave, &h, sizeof h);
        waveOutClose(d.wave);
    }
    CloseHandle(d.ready);
}
void Sound::set(float engines, float wind) { std::lock_guard<std::mutex> hold(out_->lock); out_->voice.engines = engines; out_->voice.wind = wind; }
void Sound::boom(float delay) { std::lock_guard<std::mutex> hold(out_->lock); out_->voice.boom_in = delay; }
void Sound::clang() { std::lock_guard<std::mutex> hold(out_->lock); out_->voice.clang_in = 0; }
void Sound::blip(bool good) { std::lock_guard<std::mutex> hold(out_->lock); out_->voice.blip_in = 0; out_->voice.good = good; }
void Sound::mute(bool on) { out_->quiet = on; }
bool Sound::muted() const { return out_->quiet; }
