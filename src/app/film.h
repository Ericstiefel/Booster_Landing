// Turns one recorded attempt into a short film: shots timed to the flight itself,
// slow motion for ignition and the catch, then a tour of the site once it is caught.
#pragma once
#include "render/renderer.h"
#include "sim/recording.h"

class Film {
public:
    explicit Film(const Recording& rec);
    float length() const;  // seconds of film
    struct Moment { float t; float speed; Camera cam; const char* name; const char* caption; };  // no name: no panels
    Moment at(float film_time) const;
private:
    enum Kind { HIGH, FINS, ONBOARD, ABOVE, ENGINES, LENS, TOWER, CATCH, AROUND, SHORE, AERIAL };
    struct Shot { Kind kind; float from, to, speed; const char* name; const char* caption; };  // from, to: flight time
    Camera view(Kind kind, const EnvState& e, float t, float u) const;       // u: 0 to 1 through the shot
    const Recording& rec_;
    std::vector<Shot> shots_;
};
