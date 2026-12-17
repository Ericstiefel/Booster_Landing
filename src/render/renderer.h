#pragma once
#include "render/gl.h"
#include "render/mesh.h"
#include "render/steel.h"
#include "sim/heat.h"
#include <string>
#include <vector>

struct Camera {
    V3 pos = {0, 0, 0};
    V3 fwd = {1, 0, 0}, up = {0, 0, 1};
    float fov_y = 45 * kDeg;
    void look_at(V3 target, V3 up_hint = {0, 0, 1});
    V3 right() const { return normalize(cross(fwd, up)); }
};

class Renderer {
public:
    void init(const SimConfig& c);
    // Draws the scene into an offscreen image of the given size.
    void draw(const EnvState& e, const SteelMap& steel, const Camera& cam, float time, int w, int h);
    // Adds an upright see-through beam rising from `foot` to the image just drawn.
    void beam(V3 foot, const Camera& cam);
    // Queue overlay items (pixels from the top left), then flush once per frame.
    void text(float x, float y, const std::string& s, V3 color, float scale = 1);
    void panel(float x, float y, float w, float h, float alpha);
    void bar(float x, float y, float w, float h, V3 color, float alpha = 1);
    void flush_overlay();
    void present(int win_w, int win_h);  // copy the image to the window
    void read_pixels(std::vector<unsigned char>& rgb);  // bottom row first
    bool save_png(const char* path);
    float char_w() const { return (float)cell_w_; }
    float char_h() const { return (float)cell_h_; }

private:
    struct Part { const Mesh* mesh; V3 pos; V3 x, y, z; int steel = 0; };  // steel: surface type, as uSteel in the shader
    void resize(int w, int h);
    void draw_parts(GLuint prog, const std::vector<Part>& parts, V3 origin);
    void load_photos();
    void ambient_occlusion(float tan_x, float tan_y);
    void draw_plume(const EnvState& e, const SteelMap& steel, const Camera& cam, float time, float tan_x, float tan_y);
    void glyph_quad(float x, float y, float w, float h, int cell, V3 c, float a);
    void init_font();

    SimConfig cfg_;
    WorldConfig world_;
    Mesh site_, carriage_, arm_, booster_, fin_, ground_, plants_;
    GLuint scene_prog_ = 0, ground_prog_ = 0, sky_prog_ = 0, shadow_prog_ = 0, post_prog_ = 0, text_prog_ = 0, plume_prog_ = 0, ao_prog_ = 0, ao_apply_prog_ = 0, beam_prog_ = 0;
    GLuint env_tex_ = 0, photo_[6] = {};  // sky; near, mid and far ground, then gravel, grass, concrete
    float env_turn_ = 0;
    GLuint depth_fbo_ = 0, depth_tex_ = 0, ao_fbo_ = 0, ao_tex_ = 0;
    GLuint shadow_fbo_ = 0, shadow_tex_[2] = {};  // the launch site; the booster
    GLuint ms_fbo_ = 0, ms_color_ = 0, ms_depth_ = 0, hdr_fbo_ = 0, hdr_tex_ = 0, out_fbo_ = 0, out_tex_ = 0;
    GLuint tower_heat_ = 0, arm_heat_ = 0;
    GLuint empty_vao_ = 0, text_vao_ = 0, text_vbo_ = 0, font_tex_ = 0;
    int w_ = 0, h_ = 0, cell_w_ = 0, cell_h_ = 0;
    std::vector<float> text_verts_;
};
