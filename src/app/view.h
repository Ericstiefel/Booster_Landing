// Cameras and the on-screen telemetry, shared by the viewer and video export.
#pragma once
#include "render/renderer.h"

enum CamMode { CAM_TOWER, CAM_CHASE, CAM_ONBOARD, CAM_CATCH, CAM_FREE, CAM_AUTO, CAM_GROUND, CAM_ORBIT, CAM_COUNT };
const char* camera_name(int mode);
int camera_from_name(const char* name);  // -1 if unknown

// Follows the booster from any side: drag to swing around it, wheel to zoom.
struct Orbit {
    float yaw = 0, pitch = -0.35f, dist = 170;  // direction of view, rad; metres
    Camera view(const WorldConfig& w, const EnvState& e, float ground = 0) const;  // ground: its height
    void face_tower(const WorldConfig& w, const EnvState& e);  // from behind the booster
    void take_over(const Camera& c, const WorldConfig& w, const EnvState& e);  // carry on from another view
    void drag(float dx, float dy, float wheel);  // pixels, wheel notches
};

// Fixed-rule camera for every mode except free and auto. Orbit looks toward the tower.
Camera scene_camera(int mode, const WorldConfig& w, const EnvState& e);

// A camera that gets thrown back by an explosion, until all of it is in the picture.
Camera stand_back(Camera c, V3 at, float age, float size);

// Cuts between cameras as the booster comes in: ground, then tower, then catch.
class Director {
public:
    int pick(const WorldConfig& w, const EnvState& e, float t);
private:
    int mode_ = -1;
    float since_ = 0;
};

struct HudInfo {
    int cam = CAM_TOWER;
    const char* cam_name = nullptr;  // shown instead of the name of cam
    float speed = 1;
    bool paused = false;
    std::string help;    // bottom bar, hidden if empty
    std::string notice;  // short message above the bottom bar
};
void draw_hud(Renderer& r, const SimConfig& cfg, const EnvState& e, const HudInfo& info, int w, int h);
