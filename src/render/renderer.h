#pragma once
#include "render/gl.h"
#include "render/mesh.h"
#include "render/steel.h"
#include "sim/mission.h"
#include <string>
#include <vector>

struct Camera {
    V3 pos = {0, 0, 0};
    V3 fwd = {1, 0, 0}, up = {0, 0, 1};
    float fov_y = 45 * kDeg;
    void look_at(V3 target, V3 up_hint = {0, 0, 1});
    V3 right() const { return normalize(cross(fwd, up)); }
};

// The ship, in the axes the scene is drawn in.
struct ShipView {
    V3 pos;                   // its base
    Quat q;
    float level[kShipEngines] = {};
    float prop = 0, door = 0, feed = 0;
    float flap[4] = {0.611f, 0.611f, 0.611f, 0.611f};  // rad, how far each is folded back; 35 degrees for launch
    float tint = 0;           // 0..1, how far the heat has coloured its steel
    float glow = 0;           // 0..1, air glowing around it,
    V3 flow = {0, 0, -1};     // and which way it moves through that
    bool cargo = false;       // the satellites are worth drawing
    V3 sat[kSats] = {};       // from the base
    Quat sat_q[kSats] = {};
};
struct Explosion { float age; V3 at; float size; bool grounded; };  // s since; middle at the start
// Everything in the picture. Near the launch site the axes are the simulator's own; a ship
// far away is drawn over the ground right under it instead, at x = y = 0.
struct FlightView {
    const EnvState* booster = nullptr;   // also the weather, the arms and the tower's heat
    const StackState* joined = nullptr;  // booster and ship together; booster is then part of it
    const ShipView* ship = nullptr;
    bool show_booster = true;
    float worn = 1;           // soot on the booster
    int ring = 0;             // hot-staging ring: 1 on the booster, 2 on its own
    V3 ring_pos = {0, 0, 0};
    Quat ring_q = {1, 0, 0, 0};
    bool home = true;         // the launch site is there
    Quat place = {1, 0, 0, 0};  // from these axes to the map's: east, north, up at the launch site
    V3 origin = {0, 0, 0};    // where x = y = z = 0 of everything here is; the ship itself, high up, where
                              // counted from the ground a number is only good to centimetres and all would shake
    float swing = 1;          // how far the arm with the ship's lines has swung away
    bool steam = true;        // what the engines raise off the pad is still there
    bool twin = false;        // both pads: these axes start at Pad 2's tower; and how the arms of Pad 1 stand
    float twin_arm = 0, twin_rail = 0;
    std::vector<Explosion> blasts;
    V3 look = {0, 0, 0};      // what is being watched: gets the sharp shadows
    float reach = 45;         // m around it
};

class Renderer {
public:
    void init(const SimConfig& c);
    // Draws the scene into an offscreen image of the given size.
    void draw(const FlightView& f, const SteelMap& steel, const Camera& cam, float time, int w, int h);
    void draw(const EnvState& e, const SteelMap& steel, const Camera& cam, float time, int w, int h, float wrecked = -1);  // a landing; s since it crashed
    // Adds an upright see-through beam rising from `foot` to the image just drawn.
    void beam(V3 foot, const Camera& cam);
    // Queue overlay items (pixels from the top left), then flush once per frame.
    void text(float x, float y, const std::string& s, V3 color, float scale = 1);
    void panel(float x, float y, float w, float h, float alpha);
    void bar(float x, float y, float w, float h, V3 color, float alpha = 1);
    void disc(float x, float y, float radius, V3 color, float alpha = 1);  // centre
    void lamp(float x, float y, float radius, float level, bool dead);     // an engine on the telemetry: 0 off, 0.4..1 burning
    // Large lettering, drawn over everything else; height in pixels, y its top.
    void title(float x, float y, const std::string& s, V3 color, float height, float alpha = 1);
    float title_w(const std::string& s, float height) const;
    void flush_overlay(float scale = 1, float alpha = 1);
    void present(int win_w, int win_h);  // copy the image to the window
    void read_pixels(std::vector<unsigned char>& rgb);  // bottom row first
    bool save_png(const char* path);
    float char_w() const { return (float)cell_w_; }
    float char_h() const { return (float)cell_h_; }

private:
    struct Part { const Mesh* mesh; V3 pos; V3 x, y, z; int steel = 0; };  // steel: surface type, as uSteel in the shader
    // burning: engines at full flow; top: the strongest one; thin: 0 in thick air, 1 in none; jets: place on the tail, level
    struct Exhaust { Plume plume; float burning = 0, top = 0, thin = 0; V3 across, aside; std::vector<V3> jets; };
    void add_ship(std::vector<Part>& parts, const ShipView& s) const;
    void resize(int w, int h);
    void draw_parts(GLuint prog, const std::vector<Part>& parts, V3 origin);
    void load_photos();
    void ambient_occlusion(float tan_x, float tan_y);
    void draw_plumes(const EnvState& e, const std::vector<Exhaust>& all, const SteelMap& steel, bool home, const Camera& cam, float up, float time, float tan_x, float tan_y);  // up: height of the drawing's z = 0
    void draw_blasts(const FlightView& f, const EnvState& e, const Camera& cam, float time, float tan_x, float tan_y);
    void add_debris(std::vector<Part>& parts, const Explosion& x) const;
    void glyph_quad(float x, float y, float w, float h, int cell, V3 c, float a);
    void init_font();

    SimConfig cfg_;
    LaunchConfig launch_;  // the same, and the ship
    WorldConfig world_;
    Mesh site_, around_, carriage_, arm_, line_arm_, booster_, fin_, ground_, plants_, twin_, scrap_[2];
    Mesh ring_, ship_skin_, ship_parts_, aft_flap_, fwd_flap_, bay_, door_, satellite_;
    GLuint scene_prog_ = 0, ground_prog_ = 0, sky_prog_ = 0, shadow_prog_ = 0, post_prog_ = 0, text_prog_ = 0, plume_prog_ = 0, ao_prog_ = 0, ao_apply_prog_ = 0, beam_prog_ = 0, blast_prog_ = 0;
    GLuint env_tex_ = 0, photo_[6] = {};  // sky; near, mid and far ground, then gravel, grass, concrete
    GLuint earth_[4] = {};  // from space: 300 km around the site, the Gulf, the globe, its clouds
    V3 sun_ = {0, 0, 1};
    float env_turn_ = 0;
    GLuint depth_fbo_ = 0, depth_tex_ = 0, ao_fbo_ = 0, ao_tex_ = 0;
    GLuint shadow_fbo_ = 0, shadow_tex_[2] = {};  // the launch site; the booster
    GLuint ms_fbo_ = 0, ms_color_ = 0, ms_depth_ = 0, hdr_fbo_ = 0, hdr_tex_ = 0, out_fbo_ = 0, out_tex_ = 0;
    GLuint tower_heat_ = 0, arm_heat_ = 0;
    GLuint empty_vao_ = 0, text_vao_ = 0, text_vbo_ = 0, font_tex_ = 0, title_tex_ = 0;
    int w_ = 0, h_ = 0, cell_w_ = 0, cell_h_ = 0;
    int title_cell_ = 0, title_wide_[96] = {};  // px in its atlas; how wide each letter is
    std::vector<float> text_verts_, title_verts_;
};
