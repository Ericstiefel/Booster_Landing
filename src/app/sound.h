// The game's sound, worked out sample by sample: engines, wind, explosions and the clang of a
// catch. No files. Silent if the computer has no sound device.
#pragma once
#include <memory>

class Sound {
public:
    Sound();
    ~Sound();
    // How loud things are right now, 0..1 each.
    void set(float engines, float wind);
    void boom(float delay);   // s until it gets here
    void clang();
    void blip(bool good);     // the menu and the countdown
    void mute(bool on);
    bool muted() const;

    struct Voice;             // makes the samples; see sound.cpp
private:
    struct Device;
    std::unique_ptr<Device> out_;
};

// `n` samples at 44.1 kHz into `to`, for a test without a sound device.
struct Sound::Voice {
    float engines = 0, wind = 0;          // asked for
    float boom_in = -1, clang_in = -1, blip_in = -1;  // s until it starts; -1: nothing waiting
    bool good = true;
    void fill(float* to, int n);
private:
    float engines_ = 0, wind_ = 0, low_[3] = {}, mid_[2] = {}, air_[2] = {}, deep_ = 0, rough_ = 0, crack_ = 0, phase_ = 0;
    float boom_ = -1, clang_ = -1, blip_ = -1;  // s since it began
    bool good_ = true;
    unsigned seed_ = 1;
    float noise() { seed_ = seed_ * 1664525u + 1013904223u; return (float)(int)seed_ / 2147483648.0f; }
};
