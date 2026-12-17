#pragma once
#include "core/config.h"
#include "render/mesh.h"

void build_site(MeshBuilder& b, const WorldConfig& w);      // tower, mount, tank farm, buildings
void build_carriage(MeshBuilder& b, const WorldConfig& w);  // origin at rail height, tower axis
void build_arm(MeshBuilder& b, const WorldConfig& w);       // origin at hinge and rail height, along +x
void build_booster(MeshBuilder& b, const WorldConfig& w);
void build_fin(MeshBuilder& b, const WorldConfig& w);   // origin at base centre, along +z
