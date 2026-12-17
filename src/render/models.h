#pragma once
#include "core/config.h"
#include "render/mesh.h"

void build_site(MeshBuilder& b, const WorldConfig& w);      // tower, mount, tank farm, buildings
void build_surroundings(MeshBuilder& b);                    // tanks, masts and cars around Pad 1; map axes, origin at its tower
void build_scrap(MeshBuilder& b, const WorldConfig& w, bool rib);  // a torn piece of hull, about 2 m across
void build_carriage(MeshBuilder& b, const WorldConfig& w);  // origin at rail height, tower axis
void build_arm(MeshBuilder& b, const WorldConfig& w);       // origin at hinge and rail height, along +x
void build_booster(MeshBuilder& b, const WorldConfig& w);
void build_fin(MeshBuilder& b, const WorldConfig& w);   // origin at base centre, along +z
void build_line_arm(MeshBuilder& b, float length);      // origin at its hinge on the tower, along +x

// The ship, origin at its base centre.
void build_ring(MeshBuilder& b, const WorldConfig& w, const StackConfig& k);  // hot-staging ring, origin at the booster's base
void build_ship_skin(MeshBuilder& b, const WorldConfig& w, const ShipConfig& s);
void build_ship_parts(MeshBuilder& b, const WorldConfig& w, const ShipConfig& s);
void build_bay(MeshBuilder& b, const ShipConfig& s, const OrbitConfig& o);   // inside the cargo bay, origin at the ship's base
void build_door(MeshBuilder& b, const WorldConfig& w, const OrbitConfig& o); // the slot's door, origin on its hinge along y
void build_satellite(MeshBuilder& b, const OrbitConfig& o);                  // folded, origin in the middle
void build_flap(MeshBuilder& b, bool aft);  // hinge along z at the origin, reaching out along +x
float ship_radius(const ShipConfig& s, float R, float z);  // of the skin, z above the ship's base
