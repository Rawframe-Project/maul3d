// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen

#include "m3_world_3d.h"

#include <cstring>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

namespace maul3d_godot
{

static int64_t PackBody(m3BodyId id)
{
    int64_t packed = 0;
    std::memcpy(&packed, &id, sizeof(id));
    return packed;
}

static m3BodyId UnpackBody(int64_t packed)
{
    m3BodyId id;
    std::memcpy(&id, &packed, sizeof(id));
    return id;
}

void M3World3D::_enter_tree()
{
    m3WorldDef def = m3DefaultWorldDef();
    if (m3CreateWorld(&def, &world_) != m3_success)
    {
        world_ = nullptr;
    }
}

void M3World3D::_exit_tree()
{
    m3DestroyWorld(world_);
    world_ = nullptr;
}

void M3World3D::_physics_process(double delta)
{
    if (world_ != nullptr)
    {
        (void)m3World_Step(world_, (float)delta, substepCount_);
        if (!warnedOfPairs_ && m3World_GetCounters(world_).touchingDropped > 0)
        {
            warnedOfPairs_ = true;
            godot::UtilityFunctions::push_warning(
                "Maul3D: more shapes touch than the world has pairs for; some sink into each "
                "other. "
                "Use fewer bodies in a heap, or a world with a larger pairCapacity.");
        }
    }
}

int64_t M3World3D::create_dynamic_box(godot::Vector3 position, godot::Vector3 half_extents,
                                      float density)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = m3Pos3{position.x, position.y, position.z};
    m3BodyId body = m3_nullBodyId;
    m3ShapeId shape = m3_nullShapeId;
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = density;
    if (m3CreateBody(world_, &bd, &body) != m3_success ||
        m3CreateBoxShape(world_, body, &sd, m3Vec3{half_extents.x, half_extents.y, half_extents.z},
                         &shape) != m3_success)
    {
        return 0;
    }
    return PackBody(body);
}

int64_t M3World3D::create_static_floor()
{
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId body = m3_nullBodyId;
    m3ShapeId shape = m3_nullShapeId;
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    if (m3CreateBody(world_, &bd, &body) != m3_success ||
        m3CreatePlaneShape(world_, body, &sd, &floor, &shape) != m3_success)
    {
        return 0;
    }
    return PackBody(body);
}

godot::Transform3D M3World3D::body_transform(int64_t body) const
{
    m3BodyId id = UnpackBody(body);
    m3Pos3 p = m3Body_GetPosition(world_, id);
    m3Quat q = m3Body_GetRotation(world_, id);
    godot::Quaternion gq(q.x, q.y, q.z, q.w);
    godot::Vector3 gp((real_t)p.x, (real_t)p.y, (real_t)p.z);
    return godot::Transform3D(godot::Basis(gq), gp);
}

void M3World3D::set_body_velocity(int64_t body, godot::Vector3 velocity)
{
    m3Body_SetLinearVelocity(world_, UnpackBody(body), m3Vec3{velocity.x, velocity.y, velocity.z});
}

godot::PackedByteArray M3World3D::snapshot() const
{
    godot::PackedByteArray out;
    int64_t size = m3World_GetSnapshotSize(world_);
    int64_t written = 0;
    out.resize(size);
    if (m3World_Snapshot(world_, out.ptrw(), size, &written) != m3_success)
    {
        written = 0;
    }
    out.resize(written); // the size asked for is the most it takes
    return out;
}

bool M3World3D::restore(const godot::PackedByteArray& data)
{
    return m3World_Restore(world_, data.ptr(), (int64_t)data.size()) == m3_success;
}

godot::String M3World3D::world_hash() const
{
    return godot::String::num_uint64(m3World_Hash(world_), 16);
}

void M3World3D::set_substep_count(int substepCount)
{
    substepCount_ = substepCount < 1 ? 1 : substepCount;
}

int M3World3D::get_substep_count() const
{
    return substepCount_;
}

void M3World3D::_bind_methods()
{
    godot::ClassDB::bind_method(
        godot::D_METHOD("create_dynamic_box", "position", "half_extents", "density"),
        &M3World3D::create_dynamic_box);
    godot::ClassDB::bind_method(godot::D_METHOD("create_static_floor"),
                                &M3World3D::create_static_floor);
    godot::ClassDB::bind_method(godot::D_METHOD("body_transform", "body"),
                                &M3World3D::body_transform);
    godot::ClassDB::bind_method(godot::D_METHOD("set_body_velocity", "body", "velocity"),
                                &M3World3D::set_body_velocity);
    godot::ClassDB::bind_method(godot::D_METHOD("snapshot"), &M3World3D::snapshot);
    godot::ClassDB::bind_method(godot::D_METHOD("restore", "data"), &M3World3D::restore);
    godot::ClassDB::bind_method(godot::D_METHOD("world_hash"), &M3World3D::world_hash);
    godot::ClassDB::bind_method(godot::D_METHOD("set_substep_count", "substep_count"),
                                &M3World3D::set_substep_count);
    godot::ClassDB::bind_method(godot::D_METHOD("get_substep_count"),
                                &M3World3D::get_substep_count);
    ADD_PROPERTY(godot::PropertyInfo(godot::Variant::INT, "substep_count"), "set_substep_count",
                 "get_substep_count");
}

} // namespace maul3d_godot
