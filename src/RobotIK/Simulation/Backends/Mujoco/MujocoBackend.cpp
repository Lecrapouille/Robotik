// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Backends/Mujoco/MujocoBackend.hpp"

#include <mujoco/mujoco.h>

#include <pugixml.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

#include <unistd.h>

#define ROTOR_ARMATURE 0.1
#define JOINT_DAMPING 0.5
// A wheel drive holds its speed: its loop cancels the viscous friction that
// JOINT_DAMPING models, which the P velocity loop of RobotIo cannot do.
#define HUB_DAMPING 0.01
// Rollers turn freely on their axle.
#define ROLLER_ARMATURE 1e-5
#define ROLLER_DAMPING 1e-4
#define ROLLER_MASS 0.02
// Roller radius per metre of wheel radius, and length margin so the
// rollers of a wheel overlap and its rim stays round.
#define ROLLER_THICKNESS 0.22
#define ROLLER_OVERLAP 1.15
// A ball caster slides: this friction wins over the floor (geom priority).
#define CASTER_FRICTION 0.01
// A layout and its URDF may differ by this much at most.
#define WHEEL_TOLERANCE 0.01
#define MAX_SUBSTEPS 50
#define MAX_RAY_HOPS 16

namespace robotik
{

//! One robot bound to the backend: its MuJoCo names start with @c prefix.
struct MujocoBackend::Member
{
    RobotIo* robot = nullptr;
    std::string prefix;
    struct Binding
    {
        int qpos = -1;
        int dof = -1;
        int actuator = -1;
    };
    //! Indexed by @ref JointId.
    std::vector<Binding> bindings;
    //! JointId of each MuJoCo DOF, or NO_JOINT (other robots, objects):
    //! reads the sparse mass matrix without a search.
    std::vector<JointId> joint_of_dof;
    //! Root body of the robot chain (child of the world body), or -1.
    int root = -1;
    //! First qpos / DOF of the free joint, or -1 for a fixed base.
    int free_qpos = -1;
    int free_dof = -1;
};

struct MujocoBackend::Impl
{
    struct Chain
    {
        std::string name;
        std::string root;
        std::filesystem::path source;
        std::filesystem::path parsed;
        ChainOptions options;
    };

    //! @c child_mount of @c child hangs on @c parent_mount of @c parent.
    struct Graft
    {
        std::string parent;
        std::string parent_mount;
        std::string child;
        std::string child_mount;
        //! Pose of the child mount in the parent mount.
        Pose offset{ Vector3::ZERO, Quaternion{} };
    };

    //! The chains put together, on the way to one model.
    struct Assembly;

    // -----------------------------------------------------------------------------
    Chain* find(std::string const& p_name)
    {
        for (Chain& chain : chains)
        {
            if (chain.name == p_name)
            {
                return &chain;
            }
        }
        return nullptr;
    }

    mjModel* model = nullptr;
    mjData* data = nullptr;
    std::vector<Chain> chains;
    //! A weld between two bodies, off until @ref MujocoBackend::weld.
    struct Weld
    {
        std::string name;
        std::string body1;
        std::string body2;
    };

    std::vector<FreeBox> boxes;
    std::vector<Weld> welds;
    //! Pairs of bodies that never collide.
    std::vector<std::pair<std::string, std::string>> excluded;
    std::vector<Graft> grafts;
    //! True until @ref MujocoBackend::compile has consumed @c chains.
    bool dirty = true;
    //! Bound robots, the first steps the world (@ref MujocoBackend::join).
    //! Kept so a later graft rebinds.
    std::vector<Member> members;
    //! First chain: its names have no prefix.
    std::string host;
    //! Floor geom, or -1.
    int floor = -1;
    //! True when cfrc_int is older than the last step.
    bool stale_wrenches = true;

    // -----------------------------------------------------------------------------
    ~Impl()
    {
        mj_deleteData(data);
        mj_deleteModel(model);
        for (Chain const& chain : chains)
        {
            if (chain.parsed != chain.source)
            {
                std::error_code ignored;
                std::filesystem::remove(chain.parsed, ignored);
            }
        }
    }
};

struct SpecDelete
{
    // -----------------------------------------------------------------------------
    void operator()(mjSpec* p_spec) const
    {
        mj_deleteSpec(p_spec);
    }
};

using SpecPtr = std::unique_ptr<mjSpec, SpecDelete>;

// -----------------------------------------------------------------------------
static SpecPtr parseSpec(std::filesystem::path const& p_path)
{
    char error[1024] = {};
    mjSpec* const spec =
        mj_parseXML(p_path.string().c_str(), nullptr, error, sizeof(error));
    if (spec == nullptr)
    {
        throw std::runtime_error("MuJoCo failed to load '" + p_path.string() +
                                 "': " + error);
    }
    spec->compiler.fusestatic = 0;
    return SpecPtr{ spec };
}

// -----------------------------------------------------------------------------
//! A link name, or a joint name (the link that joint moves).
static mjsBody* findMount(mjSpec* p_spec, std::string const& p_name)
{
    if (mjsBody* const body = mjs_findBody(p_spec, p_name.c_str()))
    {
        return body;
    }
    mjsElement* const joint =
        mjs_findElement(p_spec, mjOBJ_JOINT, p_name.c_str());
    return joint != nullptr ? mjs_getParent(joint) : nullptr;
}

// -----------------------------------------------------------------------------
static std::vector<mjsBody*> rootBodies(mjSpec* p_spec)
{
    std::vector<mjsBody*> roots;
    mjsBody* const world = mjs_findBody(p_spec, "world");
    for (mjsElement* child = mjs_firstChild(world, mjOBJ_BODY, 0);
         child != nullptr;
         child = mjs_nextChild(world, child, 0))
    {
        roots.push_back(mjs_asBody(child));
    }
    return roots;
}

// -----------------------------------------------------------------------------
//! Hang @p_child on a frame of @p_parent at @p_offset. mjs_attach copies a
//! body onto a frame (the other way round is rejected).
static void hang(mjSpec* p_host,
                 mjsBody* p_parent,
                 mjsBody* p_child,
                 std::string const& p_prefix,
                 Pose const& p_offset = Pose{ Vector3::ZERO, Quaternion{} })
{
    mjsFrame* const frame = mjs_addFrame(p_parent, nullptr);
    if (frame != nullptr)
    {
        frame->pos[0] = p_offset.position.x;
        frame->pos[1] = p_offset.position.y;
        frame->pos[2] = p_offset.position.z;
        frame->quat[0] = p_offset.rotation.w;
        frame->quat[1] = p_offset.rotation.x;
        frame->quat[2] = p_offset.rotation.y;
        frame->quat[3] = p_offset.rotation.z;
    }
    if (frame == nullptr ||
        mjs_attach(frame->element, p_child->element, p_prefix.c_str(), "") ==
            nullptr)
    {
        throw std::runtime_error(
            std::string("MuJoCo failed to attach a chain: ") +
            mjs_getError(p_host));
    }
}

// -----------------------------------------------------------------------------
// MuJoCo requires a moving body to have non-zero mass and resistance to
// acceleration. Robot model files often omit these values. Small defaults let
// the file load without changing the model seen by Pinocchio or Compages.
static std::filesystem::path
withInertia(std::filesystem::path const& p_filename)
{
    pugi::xml_document document;
    if (!document.load_file(p_filename.c_str()))
    {
        return p_filename;
    }

    bool changed = false;
    std::filesystem::path const directory =
        std::filesystem::absolute(p_filename).parent_path();
    for (pugi::xml_node link : document.child("robot").children("link"))
    {
        pugi::xml_node inertial = link.child("inertial");
        double const mass =
            inertial ? inertial.child("mass").attribute("value").as_double(0.0)
                     : 0.0;
        if (!inertial || mass < 1e-8)
        {
            if (inertial)
            {
                link.remove_child(inertial);
            }
            inertial = link.append_child("inertial");
            inertial.append_child("origin").append_attribute("xyz") = "0 0 0";
            inertial.append_child("mass").append_attribute("value") = "1";
            pugi::xml_node inertia = inertial.append_child("inertia");
            inertia.append_attribute("ixx") = "0.01";
            inertia.append_attribute("ixy") = "0";
            inertia.append_attribute("ixz") = "0";
            inertia.append_attribute("iyy") = "0.01";
            inertia.append_attribute("iyz") = "0";
            inertia.append_attribute("izz") = "0.01";
            changed = true;
        }
    }

    // Model image and shape paths are relative to the robot model file. Convert
    // them to absolute paths before copying the file to a temporary folder.
    // A scheme (asset://, package://...) is resolved before, once, by
    // AssetResolver::prepareModel: a world and a StandaloneRobot give this
    // backend a file whose meshes are absolute paths.
    for (pugi::xpath_node found : document.select_nodes("//mesh"))
    {
        pugi::xml_attribute filename = found.node().attribute("filename");
        std::string const value = filename.as_string();
        if (value.empty() || value.find("://") != std::string::npos ||
            value.front() == '/')
        {
            continue;
        }
        filename.set_value(
            (directory / value).lexically_normal().string().c_str());
        changed = true;
    }

    if (!changed)
    {
        return p_filename;
    }

    // One file per instance: parallel environments load the same model.
    static std::atomic<unsigned> s_counter{ 0U };
    std::filesystem::path const output =
        std::filesystem::temp_directory_path() /
        ("robotik-" + std::to_string(::getpid()) + "-" +
         std::to_string(s_counter++) + "-" + p_filename.filename().string());
    if (!document.save_file(output.c_str()))
    {
        throw std::runtime_error("Cannot write a MuJoCo URDF copy to " +
                                 output.string());
    }
    return output;
}

// -----------------------------------------------------------------------------
//! Add a freely moving joint, floor and friction settings to the parsed robot
//! model. Keep its bodies separate. @p_root identifies the first model root.
//! Other models also attach to the world, so do not select a root from the
//! MuJoCo body order.
static void
edit(mjSpec* p_spec, MujocoOptions const& p_options, std::string const& p_root)
{
    // Fusing static bodies would merge links that skills and sensors name.
    p_spec->compiler.fusestatic = 0;

    mjsBody* world = mjs_findBody(p_spec, "world");
    mjsBody* root = mjs_findBody(p_spec, p_root.c_str());
    if (world == nullptr || root == nullptr)
    {
        throw std::runtime_error("MuJoCo: the URDF has no link");
    }
    if (p_options.floating_base)
    {
        mjsJoint* joint = mjs_addFreeJoint(root);
        mjs_setName(joint->element, "robotik_base");
    }
    if (p_options.floor)
    {
        mjsGeom* floor = mjs_addGeom(world, nullptr);
        floor->type = mjGEOM_PLANE;
        floor->size[0] = floor->size[1] = 0.0;
        floor->size[2] = 1.0;
        floor->friction[0] = p_options.floor_friction;
        mjs_setName(floor->element, "robotik_floor");
    }
    for (auto const& [link, friction] : p_options.friction)
    {
        mjsBody* body = mjs_findBody(p_spec, link.c_str());
        if (body == nullptr)
        {
            throw std::runtime_error("MuJoCo: no link '" + link +
                                     "' for the friction option");
        }
        for (mjsElement* geom = mjs_firstChild(body, mjOBJ_GEOM, 0);
             geom != nullptr;
             geom = mjs_nextChild(body, geom, 0))
        {
            mjs_asGeom(geom)->friction[0] = friction;
        }
    }
    for (auto const& [name, armature] : p_options.armature)
    {
        mjsElement* joint = mjs_findElement(p_spec, mjOBJ_JOINT, name.c_str());
        if (joint == nullptr)
        {
            throw std::runtime_error("MuJoCo: no joint '" + name +
                                     "' for the armature option");
        }
        mjs_asJoint(joint)->armature = armature;
    }
}

//! Joint positions kept while a weld is on, so the arm can be restored.
struct HeldPose
{
    std::unordered_map<std::string, double> qpos;
    double free_qpos[7] = {};
    bool has_free = false;
};

// -----------------------------------------------------------------------------
//! Saves every joint position so a later restore can undo a weld.
static HeldPose holdPose(mjModel* p_model, mjData* p_data)
{
    HeldPose held;
    if (p_model == nullptr || p_data == nullptr)
    {
        return held;
    }
    for (int joint = 0; joint < p_model->njnt; ++joint)
    {
        char const* const name = mj_id2name(p_model, mjOBJ_JOINT, joint);
        if (name == nullptr)
        {
            continue;
        }
        int const address = p_model->jnt_qposadr[joint];
        if (p_model->jnt_type[joint] == mjJNT_HINGE ||
            p_model->jnt_type[joint] == mjJNT_SLIDE)
        {
            held.qpos.emplace(name, p_data->qpos[address]);
        }
        else if (p_model->jnt_type[joint] == mjJNT_FREE &&
                 std::string(name) == "robotik_base")
        {
            mju_copy(held.free_qpos, p_data->qpos + address, 7);
            held.has_free = true;
        }
    }
    return held;
}

// -----------------------------------------------------------------------------
//! Writes a saved joint pose back into the MuJoCo state.
static void
restorePose(mjModel* p_model, mjData* p_data, HeldPose const& p_held)
{
    for (int joint = 0; joint < p_model->njnt; ++joint)
    {
        char const* const name = mj_id2name(p_model, mjOBJ_JOINT, joint);
        if (name == nullptr)
        {
            continue;
        }
        int const address = p_model->jnt_qposadr[joint];
        if (p_model->jnt_type[joint] == mjJNT_HINGE ||
            p_model->jnt_type[joint] == mjJNT_SLIDE)
        {
            if (auto const found = p_held.qpos.find(name);
                found != p_held.qpos.end())
            {
                p_data->qpos[address] = found->second;
            }
        }
        else if (p_held.has_free && p_model->jnt_type[joint] == mjJNT_FREE &&
                 std::string(name) == "robotik_base")
        {
            mju_copy(p_data->qpos + address, p_held.free_qpos, 7);
        }
    }
}

// -----------------------------------------------------------------------------
//! Read the robot name attribute from its model file.
static std::string urdfRobotName(std::filesystem::path const& p_urdf)
{
    pugi::xml_document document;
    pugi::xml_parse_result const parsed = document.load_file(p_urdf.c_str());
    if (!parsed)
    {
        throw std::runtime_error("Failed to parse URDF '" + p_urdf.string() +
                                 "': " + parsed.description());
    }
    std::string name = document.child("robot").attribute("name").as_string();
    if (name.empty())
    {
        name = p_urdf.stem().string();
    }
    return name;
}

// -----------------------------------------------------------------------------
MujocoBackend::MujocoBackend(MujocoOptions p_options)
    : m_impl(std::make_unique<Impl>()), m_options(std::move(p_options))
{
}

MujocoBackend::~MujocoBackend() = default;

// -----------------------------------------------------------------------------
static void writePose(mjsBody* p_body, Pose const& p_pose)
{
    p_body->pos[0] = p_pose.position.x;
    p_body->pos[1] = p_pose.position.y;
    p_body->pos[2] = p_pose.position.z;
    p_body->quat[0] = p_pose.rotation.w;
    p_body->quat[1] = p_pose.rotation.x;
    p_body->quat[2] = p_pose.rotation.y;
    p_body->quat[3] = p_pose.rotation.z;
}

// -----------------------------------------------------------------------------
static void setFriction(mjsBody* p_body, double p_friction)
{
    for (mjsElement* geom = mjs_firstChild(p_body, mjOBJ_GEOM, 0);
         geom != nullptr;
         geom = mjs_nextChild(p_body, geom, 0))
    {
        mjs_asGeom(geom)->friction[0] = p_friction;
    }
    for (mjsElement* child = mjs_firstChild(p_body, mjOBJ_BODY, 0);
         child != nullptr;
         child = mjs_nextChild(p_body, child, 0))
    {
        setFriction(mjs_asBody(child), p_friction);
    }
}

// -----------------------------------------------------------------------------
static void addFreeBox(mjSpec* p_host, FreeBox const& p_box)
{
    mjsBody* const world = mjs_findBody(p_host, "world");
    mjsBody* const body = mjs_addBody(world, nullptr);
    mjs_setName(body->element, p_box.name.c_str());
    writePose(body, p_box.pose);
    body->mass = p_box.mass;
    // The centre of mass is the box centre. Without it, an explicit inertia
    // takes the body position as centre of mass: the box tips over.
    body->ipos[0] = body->ipos[1] = body->ipos[2] = 0.0;
    body->iquat[0] = 1.0;
    body->iquat[1] = body->iquat[2] = body->iquat[3] = 0.0;
    body->inertia[0] = p_box.inertia.x.value();
    body->inertia[1] = p_box.inertia.y.value();
    body->inertia[2] = p_box.inertia.z.value();
    body->explicitinertial = 1;
    if (!p_box.fixed)
    {
        mjsJoint* const joint = mjs_addFreeJoint(body);
        mjs_setName(joint->element, (p_box.name + "_free").c_str());
    }
    mjsGeom* const geom = mjs_addGeom(body, nullptr);
    geom->type = mjGEOM_BOX;
    geom->size[0] = 0.5 * p_box.size.x;
    geom->size[1] = 0.5 * p_box.size.y;
    geom->size[2] = 0.5 * p_box.size.z;
    geom->friction[0] = p_box.friction;
    mjs_setName(geom->element, (p_box.name + "_geom").c_str());
}

// -----------------------------------------------------------------------------
std::string MujocoBackend::loadRobot(std::filesystem::path const& p_urdf,
                                     ToolMount const& p_tool,
                                     ChainOptions const& p_options)
{
    std::string const robot = load(p_urdf, p_options);
    if (hasTool(p_tool))
    {
        ChainOptions mount;
        mount.prefix = p_options.prefix;
        std::string const tool = load(p_tool.urdf, mount);
        attach(robot, p_tool.flange, tool, p_tool.mount);
    }
    return robot;
}

// -----------------------------------------------------------------------------
std::string MujocoBackend::load(std::filesystem::path const& p_urdf,
                                ChainOptions const& p_options)
{
    std::filesystem::path const parsed = withInertia(p_urdf);
    std::string root_name;
    try
    {
        SpecPtr const spec = parseSpec(parsed);
        std::vector<mjsBody*> const roots = rootBodies(spec.get());
        if (roots.empty())
        {
            throw std::runtime_error("MuJoCo: '" + p_urdf.string() +
                                     "' has no root link");
        }
        root_name = mjs_getString(mjs_getName(roots.front()->element));
    }
    catch (...)
    {
        if (parsed != p_urdf)
        {
            std::error_code ignored;
            std::filesystem::remove(parsed, ignored);
        }
        throw;
    }

    std::string name = urdfRobotName(p_urdf);
    if (m_impl->find(name) != nullptr)
    {
        for (int index = 2;; ++index)
        {
            std::string candidate = name + "-" + std::to_string(index);
            if (m_impl->find(candidate) == nullptr)
            {
                name = std::move(candidate);
                break;
            }
        }
    }
    m_impl->chains.push_back(
        Impl::Chain{ name, std::move(root_name), p_urdf, parsed, p_options });
    invalidate();
    return name;
}

// -----------------------------------------------------------------------------
void MujocoBackend::addBox(FreeBox const& p_box)
{
    if (p_box.name.empty())
    {
        throw std::runtime_error("MuJoCo: a free box needs a name");
    }
    m_impl->boxes.push_back(p_box);
    invalidate();
}

// -----------------------------------------------------------------------------
void MujocoBackend::addWeld(std::string p_name,
                            std::string p_body1,
                            std::string p_body2)
{
    if (p_name.empty() || p_body1.empty() || p_body2.empty())
    {
        throw std::runtime_error("MuJoCo: a weld needs a name and two bodies");
    }
    m_impl->welds.emplace_back(
        std::move(p_name), std::move(p_body1), std::move(p_body2));
    invalidate();
}

// -----------------------------------------------------------------------------
void MujocoBackend::excludeContacts(std::string p_body1, std::string p_body2)
{
    m_impl->excluded.emplace_back(std::move(p_body1), std::move(p_body2));
    invalidate();
}

// -----------------------------------------------------------------------------
bool MujocoBackend::weld(std::string const& p_name, bool p_on)
{
    mjModel* const model = m_impl->model;
    mjData* const data = m_impl->data;
    if (model == nullptr || data == nullptr)
    {
        return false;
    }
    int const id = mj_name2id(model, mjOBJ_EQUALITY, p_name.c_str());
    if (id < 0)
    {
        return false;
    }
    if (p_on)
    {
        // Keep the pose of body2 in the frame of body1 as it is now:
        // anchor (0..2) zero, relpos (3..5), relquat (6..9).
        int const body1 = model->eq_obj1id[id];
        int const body2 = model->eq_obj2id[id];
        mjtNum offset[3];
        mju_sub3(offset, data->xpos + 3 * body2, data->xpos + 3 * body1);
        mjtNum* const relation = model->eq_data + mjNEQDATA * id;
        mju_zero3(relation);
        mju_mulMatTVec3(relation + 3, data->xmat + 9 * body1, offset);
        mjtNum inverse[4];
        mju_negQuat(inverse, data->xquat + 4 * body1);
        mju_mulQuat(relation + 6, inverse, data->xquat + 4 * body2);
        relation[10] = 1.0;
    }
    data->eq_active[id] = p_on ? 1 : 0;
    return true;
}

// -----------------------------------------------------------------------------
bool MujocoBackend::placeBody(std::string const& p_body, Pose const& p_pose)
{
    mjModel* const model = m_impl->model;
    mjData* const data = m_impl->data;
    if (model == nullptr || data == nullptr)
    {
        return false;
    }
    int const body = mj_name2id(model, mjOBJ_BODY, p_body.c_str());
    if (body < 0 || model->body_jntnum[body] != 1 ||
        model->jnt_type[model->body_jntadr[body]] != mjJNT_FREE)
    {
        return false;
    }
    int const joint = model->body_jntadr[body];
    mjtNum* const qpos = data->qpos + model->jnt_qposadr[joint];
    qpos[0] = p_pose.position.x;
    qpos[1] = p_pose.position.y;
    qpos[2] = p_pose.position.z;
    qpos[3] = p_pose.rotation.w;
    qpos[4] = p_pose.rotation.x;
    qpos[5] = p_pose.rotation.y;
    qpos[6] = p_pose.rotation.z;
    mju_zero(data->qvel + model->jnt_dofadr[joint], 6);
    mj_forward(model, data);
    return true;
}

// -----------------------------------------------------------------------------
std::optional<Pose> MujocoBackend::bodyPose(std::string const& p_body) const noexcept
{
    mjModel const* const model = m_impl->model;
    mjData const* const data = m_impl->data;
    if (model == nullptr || data == nullptr)
    {
        return std::nullopt;
    }
    int const body = mj_name2id(model, mjOBJ_BODY, p_body.c_str());
    if (body < 0)
    {
        return std::nullopt;
    }
    Pose pose{ Vector3::ZERO, Quaternion{} };
    pose.position = Vector3(data->xpos[3 * body],
                            data->xpos[3 * body + 1],
                            data->xpos[3 * body + 2]);
    pose.rotation = Quaternion(data->xquat[4 * body],
                               data->xquat[4 * body + 1],
                               data->xquat[4 * body + 2],
                               data->xquat[4 * body + 3]);
    return pose;
}

// -----------------------------------------------------------------------------
void MujocoBackend::attach(std::string const& p_robot1,
                           std::string const& p_joint1,
                           std::string const& p_robot2,
                           std::string const& p_joint2,
                           Pose const& p_offset)
{
    if (p_robot1 == p_robot2)
    {
        throw std::runtime_error(
            "MuJoCo: a chain cannot be attached to itself");
    }
    Impl::Chain* const parent = m_impl->find(p_robot1);
    Impl::Chain* const child = m_impl->find(p_robot2);
    if (parent == nullptr || child == nullptr)
    {
        throw std::runtime_error("MuJoCo: no kinematic chain '" +
                                 (parent == nullptr ? p_robot1 : p_robot2) +
                                 "'");
    }
    for (Impl::Graft const& graft : m_impl->grafts)
    {
        if (graft.child == p_robot2)
        {
            throw std::runtime_error("MuJoCo: '" + p_robot2 +
                                     "' is already attached");
        }
    }
    // An empty mount is the root link of its chain (a robot on a robot).
    std::string const parent_mount = p_joint1.empty() ? parent->root : p_joint1;
    std::string const child_mount = p_joint2.empty() ? child->root : p_joint2;
    SpecPtr const parent_spec = parseSpec(parent->parsed);
    SpecPtr const child_spec = parseSpec(child->parsed);
    if (findMount(parent_spec.get(), parent_mount) == nullptr)
    {
        throw std::runtime_error("MuJoCo: '" + p_robot1 +
                                 "' has no link or joint '" + parent_mount +
                                 "'");
    }
    if (findMount(child_spec.get(), child_mount) == nullptr)
    {
        throw std::runtime_error("MuJoCo: '" + p_robot2 +
                                 "' has no link or joint '" + child_mount +
                                 "'");
    }
    m_impl->grafts.push_back(
        Impl::Graft{ p_robot1, parent_mount, p_robot2, child_mount, p_offset });
    invalidate();
}

// -----------------------------------------------------------------------------
void MujocoBackend::detach(std::string const& p_robot1,
                           std::string const& p_joint1,
                           std::string const& p_robot2,
                           std::string const& p_joint2)
{
    std::vector<Impl::Graft>& grafts = m_impl->grafts;
    auto const found =
        std::ranges::find_if(grafts,
                             [&](Impl::Graft const& p_graft) noexcept
                             {
                                 return p_graft.parent == p_robot1 &&
                                        p_graft.parent_mount == p_joint1 &&
                                        p_graft.child == p_robot2 &&
                                        p_graft.child_mount == p_joint2;
                             });
    if (found == grafts.end())
    {
        throw std::runtime_error("MuJoCo: '" + p_robot2 +
                                 "' is not attached to '" + p_robot1 + "'");
    }
    grafts.erase(found);
    invalidate();
}

// -----------------------------------------------------------------------------
void MujocoBackend::invalidate()
{
    m_impl->dirty = true;
    if (m_impl->model != nullptr)
    {
        compile();
        for (Member& member : m_impl->members)
        {
            bind(member);
        }
    }
}

//! A vector of three numbers for the roller geometry.
using Triple = std::array<double, 3>;

// -----------------------------------------------------------------------------
//! @return The dot product of @p p_a and @p p_b.
static double dot(Triple const& p_a, Triple const& p_b)
{
    return p_a[0] * p_b[0] + p_a[1] * p_b[1] + p_a[2] * p_b[2];
}

// -----------------------------------------------------------------------------
//! @return The cross product of @p p_a and @p p_b.
static Triple cross(Triple const& p_a, Triple const& p_b)
{
    return { p_a[1] * p_b[2] - p_a[2] * p_b[1],
             p_a[2] * p_b[0] - p_a[0] * p_b[2],
             p_a[0] * p_b[1] - p_a[1] * p_b[0] };
}

// -----------------------------------------------------------------------------
//! @return @p p_a times @p p_k plus @p p_b times @p p_l.
static Triple mix(Triple const& p_a, double p_k, Triple const& p_b, double p_l)
{
    return { p_a[0] * p_k + p_b[0] * p_l,
             p_a[1] * p_k + p_b[1] * p_l,
             p_a[2] * p_k + p_b[2] * p_l };
}

// -----------------------------------------------------------------------------
//! @return @p p_a with a length of one (zero stays zero).
static Triple unit(Triple const& p_a)
{
    double const norm = std::sqrt(dot(p_a, p_a));
    return norm < 1e-12 ? p_a : mix(p_a, 1.0 / norm, p_a, 0.0);
}

// -----------------------------------------------------------------------------
//! @return @p p_v in the frame of rotation @p p_mat (row major, local to
//!   world): its transpose times @p p_v.
static Triple toLocal(mjtNum const* p_mat, Triple const& p_v)
{
    return { p_mat[0] * p_v[0] + p_mat[3] * p_v[1] + p_mat[6] * p_v[2],
             p_mat[1] * p_v[0] + p_mat[4] * p_v[1] + p_mat[7] * p_v[2],
             p_mat[2] * p_v[0] + p_mat[5] * p_v[1] + p_mat[8] * p_v[2] };
}

// -----------------------------------------------------------------------------
//! @return @p p_v out of the frame of rotation @p p_mat: @p p_mat times it.
static Triple toWorld(mjtNum const* p_mat, Triple const& p_v)
{
    return { p_mat[0] * p_v[0] + p_mat[1] * p_v[1] + p_mat[2] * p_v[2],
             p_mat[3] * p_v[0] + p_mat[4] * p_v[1] + p_mat[5] * p_v[2],
             p_mat[6] * p_v[0] + p_mat[7] * p_v[1] + p_mat[8] * p_v[2] };
}

// -----------------------------------------------------------------------------
//! Writes in @p p_quat (w, x, y, z) the turn that brings +Z onto @p p_axis.
static void turnZOnto(Triple const& p_axis, double* p_quat)
{
    Triple const axis = unit(p_axis);
    Triple const pivot = cross({ 0.0, 0.0, 1.0 }, axis);
    double const sine = std::sqrt(dot(pivot, pivot));
    if (sine < 1e-12)
    {
        bool const up = axis[2] > 0.0;
        p_quat[0] = up ? 1.0 : 0.0;
        p_quat[1] = up ? 0.0 : 1.0;
        p_quat[2] = p_quat[3] = 0.0;
        return;
    }
    double const half = 0.5 * std::atan2(sine, axis[2]);
    p_quat[0] = std::cos(half);
    for (int i = 0; i < 3; ++i)
    {
        p_quat[i + 1] = pivot[i] / sine * std::sin(half);
    }
}

// -----------------------------------------------------------------------------
//! Formats a length in millimetres for an error message.
static std::string millimetres(double p_metres)
{
    return std::to_string(static_cast<int>(std::lround(p_metres * 1000.0))) +
           " mm";
}

// -----------------------------------------------------------------------------
//! Hangs the passive rollers of @p p_rollers on the wheels of one chain in
//! @p p_host. @p p_probe is the model compiled without them, at its rest
//! position: it gives the frames of the base @p p_root and of the hubs. Each
//! roller turns on the line its contact would slide along: its axis mixes
//! the rim direction and the hub axis, in the shares of the layout (45
//! degrees for (1, 1), along the rim for an omni wheel). Writes the roller
//! joints in @p p_passive and the hub joints in @p p_hubs.
//! @throw std::runtime_error A wheel joint is missing, not where the layout
//!   puts it, not horizontal, or turns the other way.
static void addRollers(mjSpec* p_host,
                       mjModel const* p_probe,
                       mjData const* p_rest,
                       ChainOptions::Rollers const& p_rollers,
                       std::string const& p_prefix,
                       int p_root,
                       std::vector<std::string>& p_passive,
                       std::vector<std::string>& p_hubs)
{
    WheelLayout const& layout = p_rollers.layout;
    if (p_rollers.joints.size() != layout.countWheels())
    {
        throw std::runtime_error(
            "MuJoCo: the rollers need one joint per wheel");
    }
    if (p_rollers.count < 3)
    {
        throw std::runtime_error("MuJoCo: a wheel needs three rollers or more");
    }
    std::string const root_name = mj_id2name(p_probe, mjOBJ_BODY, p_root);
    mjtNum const* root_mat = p_rest->xmat + 9 * p_root;
    Triple const root_pos{ p_rest->xpos[3 * p_root],
                           p_rest->xpos[3 * p_root + 1],
                           p_rest->xpos[3 * p_root + 2] };
    Triple const down{ 0.0, 0.0, -1.0 };
    int const count = p_rollers.count;
    for (std::string const& caster : p_rollers.casters)
    {
        mjsBody* const body = mjs_findBody(p_host, (p_prefix + caster).c_str());
        if (body == nullptr)
        {
            throw std::runtime_error("MuJoCo: no caster link '" + p_prefix +
                                     caster + "'");
        }
        for (mjsElement* element = mjs_firstChild(body, mjOBJ_GEOM, 0);
             element != nullptr;
             element = mjs_nextChild(body, element, 0))
        {
            mjsGeom* const geom = mjs_asGeom(element);
            geom->friction[0] = CASTER_FRICTION;
            geom->priority = 1;
        }
    }
    for (std::size_t k = 0; k < layout.countWheels(); ++k)
    {
        WheelLayout::Wheel const& wheel = layout.getWheel(k);
        std::string const name = p_prefix + p_rollers.joints[k];
        int const joint = mj_name2id(p_probe, mjOBJ_JOINT, name.c_str());
        if (joint < 0 || p_probe->jnt_type[joint] != mjJNT_HINGE)
        {
            throw std::runtime_error("MuJoCo: no wheel joint '" + name + "'");
        }
        int const hub = p_probe->jnt_bodyid[joint];
        mjtNum const* hub_mat = p_rest->xmat + 9 * hub;
        Triple const hub_pos{ p_rest->xpos[3 * hub],
                              p_rest->xpos[3 * hub + 1],
                              p_rest->xpos[3 * hub + 2] };
        // Hub axis and centre in the frame of the base.
        Triple const axis = unit(toLocal(root_mat,
                                         { p_rest->xaxis[3 * joint],
                                           p_rest->xaxis[3 * joint + 1],
                                           p_rest->xaxis[3 * joint + 2] }));
        Triple const centre = toLocal(root_mat,
                                      mix({ p_rest->xanchor[3 * joint],
                                            p_rest->xanchor[3 * joint + 1],
                                            p_rest->xanchor[3 * joint + 2] },
                                          1.0,
                                          root_pos,
                                          -1.0));
        double const dx = centre[0] - wheel.x.value();
        double const dy = centre[1] - wheel.y.value();
        if (std::hypot(dx, dy) > WHEEL_TOLERANCE)
        {
            throw std::runtime_error(
                "MuJoCo: wheel joint '" + name + "' is " +
                millimetres(std::hypot(dx, dy)) +
                " away from where the mobile base puts its wheel");
        }
        if (std::abs(axis[2]) > 0.1)
        {
            throw std::runtime_error("MuJoCo: wheel joint '" + name +
                                     "' does not turn on a horizontal axle");
        }
        // A positive turn drives the base along `rolling`; the rollers
        // transmit only along `share`, the direction the layout gives.
        Triple const rolling = unit(mix(cross(axis, down), -1.0, down, 0.0));
        Triple const share = unit({ wheel.forward, wheel.lateral, 0.0 });
        double const along = dot(share, rolling);
        double const across = dot(share, axis);
        if (along < 0.1)
        {
            throw std::runtime_error(
                "MuJoCo: wheel joint '" + name +
                "' turns the other way than the mobile base expects");
        }
        double const radius = wheel.radius.value();
        double const thickness = ROLLER_THICKNESS * radius;
        double const half =
            ROLLER_OVERLAP * M_PI * radius / (count * std::max(along, 0.3));
        mjsBody* const body =
            mjs_findBody(p_host, mj_id2name(p_probe, mjOBJ_BODY, hub));
        p_hubs.push_back(name);
        if (wheel.kind == WheelLayout::Wheel::Kind::Fixed)
        {
            // A normal wheel: one tyre, it does not slide sideways.
            mjsGeom* const geom = mjs_addGeom(body, nullptr);
            geom->type = mjGEOM_CYLINDER;
            geom->size[0] = radius;
            geom->size[1] = thickness;
            Triple const offset =
                toLocal(hub_mat,
                        mix(mix(toWorld(root_mat, centre), 1.0, root_pos, 1.0),
                            1.0,
                            hub_pos,
                            -1.0));
            std::copy(offset.begin(), offset.end(), geom->pos);
            turnZOnto(toLocal(hub_mat, toWorld(root_mat, axis)), geom->quat);
            geom->contype = 2;
            geom->conaffinity = 1;
            geom->friction[0] = geom->friction[1] = geom->friction[2] = 0.0;
            continue;
        }
        for (int i = 0; i < count; ++i)
        {
            double const angle = 2.0 * M_PI * i / count;
            Triple const normal =
                mix(down, std::cos(angle), cross(axis, down), std::sin(angle));
            Triple const tangent = mix(cross(axis, normal), -1.0, normal, 0.0);
            Triple const roll = unit(mix(tangent, along, axis, across));
            // From the base frame to the hub frame, through the world.
            Triple const world = mix(
                toWorld(root_mat, mix(centre, 1.0, normal, radius - thickness)),
                1.0,
                root_pos,
                1.0);
            Triple const position =
                toLocal(hub_mat, mix(world, 1.0, hub_pos, -1.0));
            Triple const roller_axis =
                toLocal(hub_mat, toWorld(root_mat, roll));

            std::string const roller = name + "_roller" + std::to_string(i);
            mjsBody* const child = mjs_addBody(body, nullptr);
            mjs_setName(child->element, roller.c_str());
            std::copy(position.begin(), position.end(), child->pos);
            mjsJoint* const hinge = mjs_addJoint(child, nullptr);
            mjs_setName(hinge->element, roller.c_str());
            hinge->type = mjJNT_HINGE;
            std::copy(roller_axis.begin(), roller_axis.end(), hinge->axis);
            hinge->armature = ROLLER_ARMATURE;
            hinge->damping[0] = ROLLER_DAMPING;
            mjsGeom* const geom = mjs_addGeom(child, nullptr);
            geom->type = mjGEOM_ELLIPSOID;
            geom->size[0] = geom->size[1] = thickness;
            geom->size[2] = half;
            turnZOnto(roller_axis, geom->quat);
            // Rollers touch the floor and the world, never each other.
            geom->contype = 2;
            geom->conaffinity = 1;
            geom->mass = ROLLER_MASS;
            // MuJoCo keeps the larger friction of two geoms: the floor, or
            // the other body, decides.
            geom->friction[0] = geom->friction[1] = geom->friction[2] = 0.0;
            // The deck sits above the rollers: no contact with it.
            mjsExclude* const exclude = mjs_addExclude(p_host);
            mjs_setString(exclude->bodyname1, root_name.c_str());
            mjs_setString(exclude->bodyname2, roller.c_str());
            p_passive.push_back(roller);
        }
    }
}

// ****************************************************************************
//! The chains of an @ref Impl put together in the spec of one of them, the
//! host. Its methods are the stages of @ref MujocoBackend::compile, in their
//! order.
// ****************************************************************************
struct MujocoBackend::Impl::Assembly
{
    // -------------------------------------------------------------------------
    //! Reads the file of each chain and chooses the host: the first chain
    //! that hangs on no other one.
    explicit Assembly(Impl& p_impl);

    //! Hangs on the world the chains that hang on no other one.
    void hangFreeChains();
    //! Hangs the other ones on their parent, the parents first.
    void hangGrafts();
    //! Pose, free joint and friction of the chains that hang on the world.
    void setRoots();
    //! Boxes, welds and pairs of bodies that never collide.
    void addObjects();
    //! Hangs the passive rollers of the mobile bases on their wheels.
    void addRollers();
    //! @return The model, owned by the caller.
    [[nodiscard]] mjModel* build() const;

    //! @return What stands before the MuJoCo names of a chain.
    [[nodiscard]] std::string prefixOf(std::string const& p_chain) const;
    //! Two bodies that never collide.
    void exclude(std::string const& p_body1, std::string const& p_body2);

    Impl& impl;
    //! Names of the chains that hang on another one.
    std::unordered_set<std::string> children;
    Chain const* first = nullptr; //!< The chain of the host.
    std::unordered_map<std::string, SpecPtr> specs;
    mjSpec* host = nullptr;
    std::string host_root;            //!< Its root body.
    std::vector<std::string> passive; //!< Joints of the rollers.
    std::vector<std::string> hubs;    //!< Joints of the wheels with rollers.
};

// -----------------------------------------------------------------------------
MujocoBackend::Impl::Assembly::Assembly(Impl& p_impl) : impl(p_impl)
{
    for (Graft const& graft : impl.grafts)
    {
        children.insert(graft.child);
    }
    auto const found =
        std::ranges::find_if(impl.chains,
                             [this](Chain const& p_chain)
                             { return !children.contains(p_chain.name); });
    if (found == impl.chains.end())
    {
        throw std::runtime_error("MuJoCo: the kinematic chains form a cycle");
    }
    first = &*found;
    impl.host = first->name;
    for (Chain const& chain : impl.chains)
    {
        specs.emplace(chain.name, parseSpec(chain.parsed));
    }
    host = specs.at(first->name).get();
    std::vector<mjsBody*> const roots = rootBodies(host);
    if (roots.empty())
    {
        throw std::runtime_error("MuJoCo: the URDF has no link");
    }
    host_root = mjs_getString(mjs_getName(roots.front()->element));
    if (mjs_setDeepCopy(host, 1) != 0)
    {
        throw std::runtime_error(
            std::string("MuJoCo failed to copy a chain: ") +
            mjs_getError(host));
    }
}

// -----------------------------------------------------------------------------
std::string
MujocoBackend::Impl::Assembly::prefixOf(std::string const& p_chain) const
{
    Chain const* const chain = impl.find(p_chain);
    return chain == nullptr || chain == first ? std::string()
                                              : chain->options.prefix;
}

// -----------------------------------------------------------------------------
void MujocoBackend::Impl::Assembly::hangFreeChains()
{
    for (Chain const& chain : impl.chains)
    {
        if (&chain == first || children.contains(chain.name))
        {
            continue;
        }
        mjsBody* const world = mjs_findBody(host, "world");
        for (mjsBody* root : rootBodies(specs.at(chain.name).get()))
        {
            hang(host, world, root, chain.options.prefix);
        }
    }
}

// -----------------------------------------------------------------------------
void MujocoBackend::Impl::Assembly::hangGrafts()
{
    // Each mount is looked for in the spec that has it now.
    auto const mountOf = [](mjSpec* p_spec,
                            std::string const& p_name,
                            std::string const& p_chain,
                            std::string const& p_mount)
    {
        mjsBody* const mount = findMount(p_spec, p_name);
        if (mount == nullptr)
        {
            throw std::runtime_error("MuJoCo: '" + p_chain +
                                     "' has no link or joint '" + p_mount +
                                     "'");
        }
        return mount;
    };
    std::unordered_set<std::string> hung;
    bool progress = true;
    while (progress)
    {
        progress = false;
        for (Graft const& graft : impl.grafts)
        {
            bool const ready =
                !children.contains(graft.parent) || hung.contains(graft.parent);
            if (!ready || hung.contains(graft.child))
            {
                continue;
            }
            mjsBody* const parent =
                mountOf(host,
                        prefixOf(graft.parent) + graft.parent_mount,
                        graft.parent,
                        graft.parent_mount);
            mjsBody* const child = mountOf(specs.at(graft.child).get(),
                                           graft.child_mount,
                                           graft.child,
                                           graft.child_mount);
            hang(host, parent, child, prefixOf(graft.child), graft.offset);
            hung.insert(graft.child);
            progress = true;
        }
    }
    if (hung.size() != impl.grafts.size())
    {
        throw std::runtime_error("MuJoCo: the kinematic chains form a cycle");
    }
}

// -----------------------------------------------------------------------------
void MujocoBackend::Impl::Assembly::setRoots()
{
    for (Chain const& chain : impl.chains)
    {
        if (children.contains(chain.name))
        {
            continue;
        }
        mjsBody* const root =
            mjs_findBody(host, (prefixOf(chain.name) + chain.root).c_str());
        if (root == nullptr)
        {
            throw std::runtime_error("MuJoCo: chain '" + chain.name +
                                     "' lost its root '" + chain.root + "'");
        }
        if (&chain != first)
        {
            writePose(root, chain.options.pose);
            if (chain.options.floating)
            {
                mjsJoint* const joint = mjs_addFreeJoint(root);
                mjs_setName(joint->element, (chain.name + "_free").c_str());
            }
        }
        if (chain.options.friction >= 0.0)
        {
            setFriction(root, chain.options.friction);
        }
    }
}

// -----------------------------------------------------------------------------
void MujocoBackend::Impl::Assembly::exclude(std::string const& p_body1,
                                            std::string const& p_body2)
{
    mjsExclude* const pair = mjs_addExclude(host);
    mjs_setString(pair->bodyname1, p_body1.c_str());
    mjs_setString(pair->bodyname2, p_body2.c_str());
}

// -----------------------------------------------------------------------------
void MujocoBackend::Impl::Assembly::addObjects()
{
    for (FreeBox const& box : impl.boxes)
    {
        addFreeBox(host, box);
    }
    for (Weld const& weld : impl.welds)
    {
        mjsEquality* const equality = mjs_addEquality(host, nullptr);
        mjs_setName(equality->element, weld.name.c_str());
        equality->type = mjEQ_WELD;
        equality->objtype = mjOBJ_BODY;
        mjs_setString(equality->name1, weld.body1.c_str());
        mjs_setString(equality->name2, weld.body2.c_str());
        equality->active = 0;
        // Relative pose set when turned on; torque scale 1.
        equality->data[6] = 1.0;
        equality->data[10] = 1.0;
        exclude(weld.body1, weld.body2);
    }
    for (auto const& [body1, body2] : impl.excluded)
    {
        exclude(body1, body2);
    }
}

// -----------------------------------------------------------------------------
mjModel* MujocoBackend::Impl::Assembly::build() const
{
    mjModel* const built = mj_compile(host, nullptr);
    if (built == nullptr)
    {
        throw std::runtime_error(
            std::string("MuJoCo failed to compile the kinematic chains: ") +
            mjs_getError(host));
    }
    return built;
}

// -----------------------------------------------------------------------------
void MujocoBackend::Impl::Assembly::addRollers()
{
    auto const rolls = [](Chain const& p_chain) noexcept
    { return p_chain.options.rollers.has_value(); };
    if (std::ranges::none_of(impl.chains, rolls))
    {
        return;
    }
    // Their geometry comes from the frames of the model without them, so
    // compile it once first.
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> const probe(
        build(), &mj_deleteModel);
    std::unique_ptr<mjData, decltype(&mj_deleteData)> const rest(
        mj_makeData(probe.get()), &mj_deleteData);
    mj_kinematics(probe.get(), rest.get());
    for (Chain const& chain : impl.chains)
    {
        if (!chain.options.rollers)
        {
            continue;
        }
        std::string const prefix = prefixOf(chain.name);
        robotik::addRollers(
            host,
            probe.get(),
            rest.get(),
            *chain.options.rollers,
            prefix,
            mj_name2id(probe.get(), mjOBJ_BODY, (prefix + chain.root).c_str()),
            passive,
            hubs);
    }
}

// -----------------------------------------------------------------------------
//! Reflected rotor inertia and viscous friction of real gear motors. Without
//! them a light wrist makes the explicit PD loop unstable at 1 ms. The free
//! joint of a floating base is not a motor, nor a roller of a wheel.
static void addMotorLosses(mjModel& p_model,
                           std::vector<std::string> const& p_passive,
                           std::vector<std::string> const& p_hubs)
{
    std::unordered_set<int> rollers;
    for (std::string const& roller : p_passive)
    {
        rollers.insert(mj_name2id(&p_model, mjOBJ_JOINT, roller.c_str()));
    }
    for (int joint = 0; joint < p_model.njnt; ++joint)
    {
        int const type = p_model.jnt_type[joint];
        if ((type != mjJNT_HINGE && type != mjJNT_SLIDE) ||
            rollers.contains(joint))
        {
            continue;
        }
        int const dof = p_model.jnt_dofadr[joint];
        p_model.dof_armature[dof] =
            std::max(p_model.dof_armature[dof], ROTOR_ARMATURE);
        p_model.dof_damping[dof] =
            std::max(p_model.dof_damping[dof], JOINT_DAMPING);
    }
    for (std::string const& hub : p_hubs)
    {
        int const joint = mj_name2id(&p_model, mjOBJ_JOINT, hub.c_str());
        p_model.dof_damping[p_model.jnt_dofadr[joint]] = HUB_DAMPING;
    }
}

// -----------------------------------------------------------------------------
//! Writes the value of each named joint in @p p_field, one per DOF.
//! @throw std::runtime_error for a joint that the model does not have.
static void writeJoints(mjModel const& p_model,
                        std::unordered_map<std::string, double> const& p_values,
                        mjtNum* p_field)
{
    for (auto const& [name, value] : p_values)
    {
        int const joint = mj_name2id(&p_model, mjOBJ_JOINT, name.c_str());
        if (joint < 0)
        {
            throw std::runtime_error("MuJoCo: no joint '" + name +
                                     "' for the inertia option");
        }
        p_field[p_model.jnt_dofadr[joint]] = value;
    }
}

// -----------------------------------------------------------------------------
void MujocoBackend::compile()
{
    if (m_impl->chains.empty())
    {
        throw std::runtime_error("MuJoCo: no kinematic chain loaded");
    }
    HeldPose const held = holdPose(m_impl->model, m_impl->data);

    Impl::Assembly assembly(*m_impl);
    assembly.hangFreeChains();
    assembly.hangGrafts();
    edit(assembly.host, m_options, assembly.host_root);
    assembly.setRoots();
    assembly.addObjects();
    assembly.addRollers();
    mjModel* const fresh = assembly.build();

    mj_deleteData(m_impl->data);
    mj_deleteModel(m_impl->model);
    m_impl->data = nullptr;
    m_impl->model = fresh;
    addMotorLosses(*fresh, assembly.passive, assembly.hubs);
    // A caller that knows its rotors (a small servo, far below the floors)
    // keeps its values.
    if (m_options.exact_inertia)
    {
        writeJoints(*fresh, m_options.armature, fresh->dof_armature);
        writeJoints(*fresh, m_options.damping, fresh->dof_damping);
    }
    m_impl->floor = mj_name2id(fresh, mjOBJ_GEOM, "robotik_floor");
    m_impl->data = mj_makeData(fresh);
    restorePose(fresh, m_impl->data, held);
    mj_forward(fresh, m_impl->data);
    m_impl->stale_wrenches = true;
    m_impl->dirty = false;
}

// -----------------------------------------------------------------------------
void MujocoBackend::attach(RobotIo& p_robot)
{
    join(p_robot, "");
}

// -----------------------------------------------------------------------------
void MujocoBackend::join(RobotIo& p_robot, std::string const& p_prefix)
{
    if (m_impl->model == nullptr || m_impl->dirty)
    {
        compile();
    }
    std::vector<Member>& members = m_impl->members;
    auto found = std::ranges::find_if(members,
                                      [&](Member const& p_member) noexcept
                                      { return p_member.robot == &p_robot; });
    if (found == members.end())
    {
        found = members.insert(members.end(), Member{});
    }
    found->robot = &p_robot;
    found->prefix = p_prefix;
    bind(*found);
}

// -----------------------------------------------------------------------------
void MujocoBackend::bind(Member& p_member)
{
    mjModel const* model = m_impl->model;
    RobotIo const& robot = *p_member.robot;
    p_member.bindings.assign(robot.countJoints(), Member::Binding{});
    p_member.joint_of_dof.assign(static_cast<std::size_t>(model->nv), NO_JOINT);
    for (JointId id = 0; id < robot.countJoints(); ++id)
    {
        std::string const name = p_member.prefix + robot.getJointName(id);
        int const joint = mj_name2id(model, mjOBJ_JOINT, name.c_str());
        if (joint < 0)
        {
            continue;
        }
        p_member.bindings[id].qpos = model->jnt_qposadr[joint];
        p_member.bindings[id].dof = model->jnt_dofadr[joint];
        p_member
            .joint_of_dof[static_cast<std::size_t>(model->jnt_dofadr[joint])] =
            id;
        p_member.bindings[id].actuator =
            mj_name2id(model, mjOBJ_ACTUATOR, name.c_str());
    }

    // The robot chain: the host for no prefix, else the first chain with
    // this prefix that does not hang from a chain of the same prefix (its
    // tool does). It stands in the world, or hangs from another robot (an
    // arm on a mobile base).
    Impl::Chain const* chain = nullptr;
    bool carried = false;
    for (Impl::Chain const& candidate : m_impl->chains)
    {
        Impl::Graft const* const graft = [&]() -> Impl::Graft const*
        {
            for (Impl::Graft const& item : m_impl->grafts)
            {
                if (item.child == candidate.name)
                {
                    return &item;
                }
            }
            return nullptr;
        }();
        Impl::Chain const* const carrier =
            graft == nullptr ? nullptr : m_impl->find(graft->parent);
        bool const tool = carrier != nullptr && carrier->name != m_impl->host &&
                          carrier->options.prefix == candidate.options.prefix;
        bool const host = candidate.name == m_impl->host;
        if (p_member.prefix.empty()
                ? host
                : (!host && !tool &&
                   candidate.options.prefix == p_member.prefix))
        {
            chain = &candidate;
            carried = graft != nullptr;
            break;
        }
    }
    if (chain == nullptr)
    {
        throw std::runtime_error("MuJoCo: no chain loaded with prefix '" +
                                 p_member.prefix + "'");
    }
    std::string const prefix =
        chain->name == m_impl->host ? std::string() : chain->options.prefix;
    // A carried chain hangs from its carrier: reset must not move its root,
    // and its base is the carrier link (RobotTeam::mount).
    p_member.root =
        carried ? -1
                : mj_name2id(model, mjOBJ_BODY, (prefix + chain->root).c_str());
    std::string const free = chain->name == m_impl->host
                                 ? std::string("robotik_base")
                                 : chain->name + "_free";
    p_member.free_qpos = -1;
    p_member.free_dof = -1;
    if (int const joint = mj_name2id(model, mjOBJ_JOINT, free.c_str());
        joint >= 0)
    {
        p_member.free_qpos = model->jnt_qposadr[joint];
        p_member.free_dof = model->jnt_dofadr[joint];
    }
}

// -----------------------------------------------------------------------------
void MujocoBackend::reset(RobotIo& /*p_robot*/)
{
    mjModel* model = m_impl->model;
    mjData* data = m_impl->data;
    mj_resetData(model, data);

    // Every bound robot: resetting one must not move the others.
    for (Member const& member : m_impl->members)
    {
        Pose const& base = member.robot->getTrueBase().pose;
        double const position[3] = { base.position.x,
                                     base.position.y,
                                     base.position.z };
        double const quaternion[4] = {
            base.rotation.w, base.rotation.x, base.rotation.y, base.rotation.z
        };
        if (member.free_qpos >= 0)
        {
            mju_copy(data->qpos + member.free_qpos, position, 3);
            mju_copy(data->qpos + member.free_qpos + 3, quaternion, 4);
        }
        else if (member.root >= 0)
        {
            mju_copy(model->body_pos + 3 * member.root, position, 3);
            mju_copy(model->body_quat + 4 * member.root, quaternion, 4);
        }

        for (JointId id = 0; id < member.bindings.size(); ++id)
        {
            if (member.bindings[id].qpos >= 0)
            {
                data->qpos[member.bindings[id].qpos] =
                    member.robot->getPosition(id);
            }
        }
    }
    mj_forward(model, data);
    m_impl->stale_wrenches = true;
}

// -----------------------------------------------------------------------------
std::optional<Seconds> MujocoBackend::time() const noexcept
{
    if (m_impl->data == nullptr)
    {
        return std::nullopt;
    }
    return Seconds(m_impl->data->time);
}

// -----------------------------------------------------------------------------
void MujocoBackend::write(RobotIo& /*p_robot*/, Seconds /*p_dt*/) noexcept {}

// -----------------------------------------------------------------------------
void MujocoBackend::read(RobotIo& p_robot) noexcept
{
    mjData const* data = m_impl->data;
    for (Member const& member : m_impl->members)
    {
        if (member.robot != &p_robot || member.free_qpos < 0)
        {
            continue;
        }
        double const* q = data->qpos + member.free_qpos;
        double const* v = data->qvel + member.free_dof;
        BaseState base;
        base.pose.position = Vector3(q[0], q[1], q[2]);
        base.pose.rotation = Quaternion(q[3], q[4], q[5], q[6]).normalized();
        base.twist.linear = withUnit<LinearVelocity>(Vector3(v[0], v[1], v[2]));
        base.twist.angular = withUnit<AngularVelocity>(
            base.pose.rotation * Vector3(v[3], v[4], v[5]));
        member.robot->measureBase(base);
    }
}

// -----------------------------------------------------------------------------
void MujocoBackend::advance(Seconds p_dt) noexcept
{
    std::vector<Member>& members = m_impl->members;
    if (members.empty())
    {
        return;
    }
    mjModel* model = m_impl->model;
    mjData* data = m_impl->data;

    // The team refuses such a period before (RobotTeam::step answers
    // INVALID_PERIOD): here, in the cycle, the physics only stays still.
    if (!(p_dt.value() > 0.0) || !std::isfinite(p_dt.value()))
    {
        return;
    }
    // Update the motor calculations at the physics rate. Cover the requested
    // p_dt exactly. Use whole physics steps when it is an exact multiple of the
    // normal interval. Otherwise divide p_dt into equal steps, each no longer
    // than that interval. The physics time stays aligned with the robot clock.
    double const wanted = m_options.timestep.value();
    double const ratio = p_dt.value() / wanted;
    int steps = static_cast<int>(std::lround(ratio));
    double timestep = wanted;
    if (steps < 1 || std::abs(ratio - steps) > 1e-9 || steps > MAX_SUBSTEPS)
    {
        steps = std::clamp(
            static_cast<int>(std::ceil(ratio - 1e-9)), 1, MAX_SUBSTEPS);
        timestep = p_dt.value() / steps;
    }
    model->opt.timestep = timestep;

    for (int i = 0; i < steps; ++i)
    {
        // qfrc_bias holds gravity and Coriolis at the last mj_forward state.
        // Only the actuated joints are compensated: a floating base falls.
        bool const compensate = m_options.gravity_compensation;
        mju_zero(data->qfrc_applied, static_cast<int>(model->nv));
        if (model->nu > 0)
        {
            mju_zero(data->ctrl, static_cast<int>(model->nu));
        }
        for (Member const& member : members)
        {
            RobotIo& robot = *member.robot;
            // Mass matrix and bias of the last mj_forward: what the joint
            // loops add (feedforward, gravity and Coriolis compensation).
            for (JointId id = 0; id < member.bindings.size(); ++id)
            {
                int const dof = member.bindings[id].dof;
                if (dof < 0)
                {
                    continue;
                }
                // Lower triangle in rows, columns ascending, the diagonal
                // last: write each term and its mirror.
                int const start = model->M_rowadr[dof];
                int const end = start + model->M_rownnz[dof];
                for (int k = start; k < end; ++k)
                {
                    JointId const other =
                        member.joint_of_dof[static_cast<std::size_t>(
                            model->M_colind[k])];
                    if (other != NO_JOINT)
                    {
                        robot.measureMass(id, other, data->M[k]);
                        robot.measureMass(other, id, data->M[k]);
                    }
                }
                double const bias = compensate ? data->qfrc_bias[dof] : 0.0;
                if (robot.isPrismatic(id))
                {
                    robot.measureBias(Prismatic{ id }, Force(bias));
                }
                else
                {
                    robot.measureBias(Revolute{ id }, Torque(bias));
                }
            }
            robot.control(Seconds(timestep));
            for (JointId id = 0; id < member.bindings.size(); ++id)
            {
                Member::Binding const& binding = member.bindings[id];
                if (binding.dof < 0)
                {
                    continue;
                }
                // The effort includes the compensation (RobotIo biases).
                if (binding.actuator >= 0)
                {
                    // An actuator of the model has its own gear and control
                    // range: it gets the effort of the loop alone, in its
                    // unit; the compensation stays a joint torque, as an
                    // ideal drive gives it.
                    double const bias =
                        compensate ? data->qfrc_bias[binding.dof] : 0.0;
                    double const gear =
                        model->actuator_gear[6 * binding.actuator];
                    data->qfrc_applied[binding.dof] = bias;
                    data->ctrl[binding.actuator] =
                        (robot.getEffort(id) - bias) /
                        (gear != 0.0 ? gear : 1.0);
                }
                else
                {
                    data->qfrc_applied[binding.dof] = robot.getEffort(id);
                }
            }
        }

        mj_step(model, data);

        for (Member const& member : members)
        {
            for (JointId id = 0; id < member.bindings.size(); ++id)
            {
                Member::Binding const& binding = member.bindings[id];
                if (binding.qpos >= 0)
                {
                    double const q = data->qpos[binding.qpos];
                    double const v = data->qvel[binding.dof];
                    if (member.robot->isPrismatic(id))
                    {
                        member.robot->measureJoint(
                            Prismatic{ id }, Length(q), LinearVelocity(v));
                    }
                    else
                    {
                        member.robot->measureJoint(
                            Revolute{ id }, Radians(q), AngularVelocity(v));
                    }
                }
            }
        }
    }

    m_impl->stale_wrenches = true;
}

// -----------------------------------------------------------------------------
std::vector<Contact> MujocoBackend::contactList() const
{
    std::vector<Contact> result;
    mjModel const* const model = m_impl->model;
    mjData const* const data = m_impl->data;
    if (model == nullptr || data == nullptr)
    {
        return result;
    }
    auto bodyName = [model](int p_geom) -> std::string
    {
        int const body = model->geom_bodyid[p_geom];
        char const* const name = mj_id2name(model, mjOBJ_BODY, body);
        return name != nullptr ? std::string(name)
                               : std::string(Contact::GROUND);
    };
    result.reserve(static_cast<std::size_t>(data->ncon));
    for (int i = 0; i < data->ncon; ++i)
    {
        mjContact const& contact = data->contact[i];
        result.push_back(
            Contact{ bodyName(contact.geom[0]),
                     bodyName(contact.geom[1]),
                     Vector3(contact.pos[0], contact.pos[1], contact.pos[2]) });
    }
    return result;
}

// -----------------------------------------------------------------------------
int MujocoBackend::contacts() const noexcept
{
    mjData const* data = m_impl->data;
    int count = 0;
    for (int i = 0; i < data->ncon; ++i)
    {
        mjContact const& contact = data->contact[i];
        if (contact.geom[0] != m_impl->floor &&
            contact.geom[1] != m_impl->floor)
        {
            ++count;
        }
    }
    return count;
}

// -----------------------------------------------------------------------------
std::optional<Length> MujocoBackend::raycast(Vector3 const& p_origin,
                                             Vector3 const& p_direction,
                                             Length p_max) const noexcept
{
    return raycast(p_origin, p_direction, p_max, "");
}

// -----------------------------------------------------------------------------
std::optional<Length> MujocoBackend::raycast(Vector3 const& p_origin,
                                             Vector3 const& p_direction,
                                             Length p_max,
                                             std::string const& p_prefix) const
{
    int root = -1;
    for (Member const& member : m_impl->members)
    {
        if (member.prefix == p_prefix)
        {
            root = member.root;
            break;
        }
    }
    mjModel const* model = m_impl->model;
    mjData const* data = m_impl->data;
    double origin[3] = { p_origin.x, p_origin.y, p_origin.z };
    double const direction[3] = { p_direction.x, p_direction.y, p_direction.z };
    double travelled = 0.0;
    for (int hop = 0; hop < MAX_RAY_HOPS; ++hop)
    {
        int geom = -1;
        double const distance = mj_ray(
            model, data, origin, direction, nullptr, 1, -1, &geom, nullptr);
        if (distance < 0.0 || travelled + distance > p_max.value())
        {
            return std::nullopt;
        }
        int const body = model->geom_bodyid[geom];
        if (root < 0 || model->body_rootid[body] != root)
        {
            return Length(travelled + distance);
        }
        // Robot geom: continue the ray behind it.
        double const skip = distance + 1e-4;
        travelled += skip;
        for (int k = 0; k < 3; ++k)
        {
            origin[k] += skip * direction[k];
        }
    }
    return std::nullopt;
}

// -----------------------------------------------------------------------------
std::optional<Wrench> MujocoBackend::wrench(std::string const& p_link) const noexcept
{
    mjModel const* model = m_impl->model;
    mjData* data = m_impl->data;
    int const body = mj_name2id(model, mjOBJ_BODY, p_link.c_str());
    if (body < 0)
    {
        return std::nullopt;
    }
    if (m_impl->stale_wrenches)
    {
        mj_rnePostConstraint(model, data);
        m_impl->stale_wrenches = false;
    }
    // Same transform as the MuJoCo force and torque sensors.
    double spatial[6];
    mju_transformSpatial(spatial,
                         data->cfrc_int + 6 * body,
                         1,
                         data->xpos + 3 * body,
                         data->subtree_com + 3 * model->body_rootid[body],
                         data->xmat + 9 * body);
    Wrench result;
    result.torque =
        withUnit<Torque>(Vector3(spatial[0], spatial[1], spatial[2]));
    result.force = withUnit<Force>(Vector3(spatial[3], spatial[4], spatial[5]));
    return result;
}

// ****************************************************************************
//! One robot of a world shared with others: forwards to the shared
//! backend, with the MuJoCo names of its chain.
// ****************************************************************************
class MujocoMember final: public RobotBackend, public PhysicsWorld
{
public:

    // -----------------------------------------------------------------------------
    MujocoMember(std::shared_ptr<MujocoBackend> p_physics, std::string p_prefix)
        : m_physics(std::move(p_physics)), m_prefix(std::move(p_prefix))
    {
    }

    // -----------------------------------------------------------------------------
    void attach(RobotIo& p_robot) override
    {
        m_physics->join(p_robot, m_prefix);
    }

    // -----------------------------------------------------------------------------
    void reset(RobotIo& p_robot) override
    {
        m_physics->reset(p_robot);
    }

    // -----------------------------------------------------------------------------
    void write(RobotIo& p_robot, Seconds p_dt) noexcept override
    {
        m_physics->write(p_robot, p_dt);
    }

    // -----------------------------------------------------------------------------
    void read(RobotIo& p_robot) noexcept override
    {
        m_physics->read(p_robot);
    }

    // -----------------------------------------------------------------------------
    void advance(Seconds p_dt) noexcept override
    {
        m_physics->advance(p_dt);
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] std::optional<Seconds> time() const noexcept override
    {
        return m_physics->time();
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] int contacts() const noexcept override
    {
        return m_physics->contacts();
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] std::vector<Contact> contactList() const override
    {
        return m_physics->contactList();
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] std::optional<Pose>
    bodyPose(std::string const& p_body) const noexcept override
    {
        return m_physics->bodyPose(p_body);
    }

    // -----------------------------------------------------------------------------
    bool placeBody(std::string const& p_body, Pose const& p_pose) override
    {
        return m_physics->placeBody(p_body, p_pose);
    }

    // -----------------------------------------------------------------------------
    bool weld(std::string const& p_name, bool p_on) override
    {
        return m_physics->weld(p_name, p_on);
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] std::optional<Length> raycast(Vector3 const& p_origin,
                                                Vector3 const& p_direction,
                                                Length p_max) const noexcept override
    {
        return m_physics->raycast(p_origin, p_direction, p_max, m_prefix);
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] std::optional<Wrench>
    wrench(std::string const& p_link) const noexcept override
    {
        return m_physics->wrench(m_prefix + p_link);
    }

private:

    std::shared_ptr<MujocoBackend> m_physics;
    std::string m_prefix;
};

// -----------------------------------------------------------------------------
std::unique_ptr<RobotBackend>
MujocoBackend::member(std::shared_ptr<MujocoBackend> p_physics,
                      std::string p_prefix)
{
    return std::make_unique<MujocoMember>(std::move(p_physics),
                                          std::move(p_prefix));
}

} // namespace robotik
