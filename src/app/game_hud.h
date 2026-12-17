// What the player sees over the picture.
#pragma once
#include "app/view.h"
#include "sim/play.h"

namespace ui {
const V3 kWhite = {0.92f, 0.94f, 0.96f}, kDim = {0.60f, 0.65f, 0.70f};
const V3 kGreen = {0.35f, 0.90f, 0.45f}, kRed = {1.0f, 0.40f, 0.35f}, kAmber = {1.0f, 0.75f, 0.30f}, kBlue = {0.45f, 0.75f, 1.0f};
}
std::string fmt(const char* f, float a = 0, float b = 0);

// How the attempt stands, for either vehicle.
struct Status {
    const Attempt* a;
    EnvState e;         // the moment on screen
    V3 up, pins, target;
    V3 stop;            // where it would come to rest sideways if you let go now
    std::string way;    // the arrow keys to hold for the catch point
    float height, err;  // pins above the rails; sideways distance to the catch point
    float fall, side;   // speeds
    float lean;         // rad
    int lit, dead, engines;
    float run;          // 0..1 of full thrust
    float hover, lever; // places on the power lever
    float wind;
    float low;          // kg of propellant at which to worry
    float arm_heat, tower_heat;  // 0..1
    bool belly, burning, lined, locked;
    float flip;         // s until it has to flip
};
// `right`: which way on the ground is to the right on screen.
Status read_status(const Attempt& a, const EnvState& shown, V3 stop, V3 right);
std::string advice(const Status& s, V3& color);     // the one thing worth knowing right now
std::string verdict(const Attempt& a);

class GameHud {
public:
    GameHud(Renderer& r, int w, int h) : r_(r), w_((float)w), h_((float)h), lh_(r.char_h() + 3) {}
    void centred(float y, const std::string& s, V3 col, float scale = 1);
    void banner(float y, const std::string& s, V3 col, float scale);       // on a dark strip
    void headline(float y, const std::string& s, V3 col, float height, float alpha = 1);  // large, centred
    void numbers(const Status& s, const std::string& name);
    void pilot(const Status& s, bool can_hand_over);  // who is flying
    void middle(const Status& s);
    void lever(const Status& s);
    void map(const Status& s, V3 right);
    void marker(const Status& s, const Camera& cam);
    void stars(float y, int n, float size);
    void foot(const std::string& s, V3 col);
private:
    Renderer& r_;
    float w_, h_, lh_;
};
