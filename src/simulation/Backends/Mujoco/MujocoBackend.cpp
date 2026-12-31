// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Backends/Mujoco/MujocoBackend.hpp"

#include "simulation/Backends/Mujoco/MujocoRollers.hpp"
#include "simulation/Backends/Mujoco/MujocoTools.hpp"

#include <mujoco/mujoco.h>

#include <pugixml.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

#include <unistd.h>

namespace robotik
{

static constexpr double ROTOR_ARMATURE = 0.1;
static constexpr double JOINT_DAMPING = 0.5;
// A wheel drive holds its speed: its loop cancels the viscous friction that
// JOINT_DAMPING models, which the P velocity loop of RobotIo cannot do.
static constexpr double HUB_DAMPING = 0.01;
static constexpr int MAX_SUBSTEPS = 50;
static constexpr int MAX_RAY_HOPS = 16;
// Names of what the backend adds to a model.
static constexpr char const* BASE_JOINT = "robotik_base";
static constexpr char const* FLOOR_GEOM = "robotik_floor";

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

//! Removes a file with the object that holds it.
struct RemoveFile
{
    // -----------------------------------------------------------------------------
    void operator()(std::filesystem::path const* p_file) const
    {
        std::error_code ignored;
        std::filesystem::remove(*p_file, ignored);
        delete p_file;
    }
};

//! A file that nobody needs after the run; null: no such file.
using TemporaryFile = std::unique_ptr<std::filesystem::path const, RemoveFile>;

struct MujocoBackend::Impl
{
    struct Chain
    {
        std::string name;
        std::string root;
        std::filesystem::path source;
        //! The file that MuJoCo reads, when it cannot read the source.
        TemporaryFile corrected;
        ChainOptions options;

        // -----------------------------------------------------------------------------
        [[nodiscard]] std::filesystem::path const& file() const noexcept
        {
            return corrected ? *corrected : source;
        }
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
        auto const found = std::ranges::find(chains, p_name, &Chain::name);
        return found == chains.end() ? nullptr : &*found;
    }

    // -----------------------------------------------------------------------------
    //! The chain that @p p_chain hangs from, or null: it stands in the world.
    Chain* carrierOf(Chain const& p_chain)
    {
        auto const graft =
            std::ranges::find(grafts, p_chain.name, &Graft::child);
        return graft == grafts.end() ? nullptr : find(graft->parent);
    }

    // -----------------------------------------------------------------------------
    //! What stands before the MuJoCo names of a chain: nothing for the host.
    [[nodiscard]] std::string prefixOf(Chain const& p_chain) const
    {
        return p_chain.name == host ? std::string() : p_chain.options.prefix;
    }

    // -----------------------------------------------------------------------------
    //! The chain of a robot: the host for no prefix, else the first chain with
    //! this prefix that does not hang from a chain of the same prefix (its
    //! tool does).
    Chain const& requireChain(std::string const& p_prefix)
    {
        for (Chain const& chain : chains)
        {
            Chain const* const carrier = carrierOf(chain);
            bool const tool = carrier != nullptr && carrier->name != host &&
                              carrier->options.prefix == chain.options.prefix;
            bool const wanted = p_prefix.empty()
                                    ? chain.name == host
                                    : chain.name != host && !tool &&
                                          chain.options.prefix == p_prefix;
            if (wanted)
            {
                return chain;
            }
        }
        throw std::runtime_error("MuJoCo: no chain loaded with prefix '" +
                                 p_prefix + "'");
    }

    //! Gives the joint loops of a robot what they add: the mass matrix and
    //! the bias of the last forward pass.
    void feedLoops(Member const& p_member, bool p_compensate);
    //! Applies the effort that the loops computed.
    void applyEfforts(Member const& p_member, bool p_compensate);
    //! Copies the position and the speed of the joints of a robot.
    void measureJoints(Member const& p_member) const;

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
//! Body named @p p_name in @p p_spec; the error says @p p_mount of
//! @p p_chain, without prefix.
static mjsBody* requireMount(mjSpec* p_spec,
                             std::string const& p_name,
                             std::string const& p_chain,
                             std::string const& p_mount)
{
    mjsBody* const mount = findMount(p_spec, p_name);
    if (mount == nullptr)
    {
        throw std::runtime_error("MuJoCo: '" + p_chain +
                                 "' has no link or joint '" + p_mount + "'");
    }
    return mount;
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
        put(p_offset, frame->pos, frame->quat);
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
// The copy that has them, or null when the file needs nothing.
static TemporaryFile withInertia(std::filesystem::path const& p_filename)
{
    pugi::xml_document document;
    if (!document.load_file(p_filename.c_str()))
    {
        return nullptr;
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
            for (auto const& [name, value] : { std::pair{ "ixx", "0.01" },
                                               std::pair{ "ixy", "0" },
                                               std::pair{ "ixz", "0" },
                                               std::pair{ "iyy", "0.01" },
                                               std::pair{ "iyz", "0" },
                                               std::pair{ "izz", "0.01" } })
            {
                inertia.append_attribute(name) = value;
            }
            changed = true;
        }
    }

    // Model image and shape paths are relative to the robot model file. Convert
    // them to absolute paths before copying the file to a temporary folder.
    // A scheme (asset://, package://...) is resolved before, once, by
    // AssetResolver::prepareModel: a world and a std::unique_ptr<RobotScene> give this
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
        return nullptr;
    }

    // One file per instance: parallel environments load the same model.
    static std::atomic<unsigned> s_counter{ 0U };
    TemporaryFile output(new std::filesystem::path(
        std::filesystem::temp_directory_path() /
        ("robotik-" + std::to_string(::getpid()) + "-" +
         std::to_string(s_counter++) + "-" + p_filename.filename().string())));
    if (!document.save_file(output->c_str()))
    {
        throw std::runtime_error("Cannot write a MuJoCo URDF copy to " +
                                 output->string());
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
        mjs_setName(joint->element, BASE_JOINT);
    }
    if (p_options.floor)
    {
        mjsGeom* floor = mjs_addGeom(world, nullptr);
        floor->type = mjGEOM_PLANE;
        floor->size[0] = floor->size[1] = 0.0;
        floor->size[2] = 1.0;
        floor->friction[0] = p_options.floor_friction;
        mjs_setName(floor->element, FLOOR_GEOM);
    }
    for (auto const& [link, friction] : p_options.friction)
    {
        mjsBody* body = mjs_findBody(p_spec, link.c_str());
        if (body == nullptr)
        {
            throw std::runtime_error("MuJoCo: no link '" + link +
                                     "' for the friction option");
        }
        forEachGeom(body,
                    [value = friction](mjsGeom& p_geom) noexcept
                    { p_geom.friction[0] = value; });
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

//! Joint positions kept while the model is compiled again, by joint name.
using HeldPose = std::unordered_map<std::string, std::vector<mjtNum>>;

// -----------------------------------------------------------------------------
//! Calls @p p_visit with the name of each joint that keeps its position, the
//! place of that position and its size: the arms, and the base of the host.
template <typename Visit>
static void forEachHeldJoint(mjModel const& p_model, Visit p_visit)
{
    for (int joint = 0; joint < p_model.njnt; ++joint)
    {
        char const* const name = mj_id2name(&p_model, mjOBJ_JOINT, joint);
        if (name == nullptr)
        {
            continue;
        }
        int const type = p_model.jnt_type[joint];
        bool const base =
            type == mjJNT_FREE && std::string_view(name) == BASE_JOINT;
        if (base || type == mjJNT_HINGE || type == mjJNT_SLIDE)
        {
            p_visit(name, p_model.jnt_qposadr[joint], base ? 7 : 1);
        }
    }
}

// -----------------------------------------------------------------------------
//! Saves the joint positions of a model, so that the next one starts there.
static HeldPose holdPose(mjModel const* p_model, mjData const* p_data)
{
    HeldPose held;
    if (p_model != nullptr && p_data != nullptr)
    {
        forEachHeldJoint(*p_model,
                         [&](char const* p_name, int p_address, int p_size)
                         {
                             mjtNum const* const q = p_data->qpos + p_address;
                             held.try_emplace(p_name, q, q + p_size);
                         });
    }
    return held;
}

// -----------------------------------------------------------------------------
//! Writes saved joint positions back into the MuJoCo state.
static void
restorePose(mjModel const& p_model, mjData& p_data, HeldPose const& p_held)
{
    forEachHeldJoint(
        p_model,
        [&](char const* p_name, int p_address, int /*p_size*/)
        {
            if (auto const found = p_held.find(p_name); found != p_held.end())
            {
                std::ranges::copy(found->second, p_data.qpos + p_address);
            }
        });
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
static void setFriction(mjsBody* p_body, double p_friction)
{
    forEachGeom(p_body,
                [p_friction](mjsGeom& p_geom) noexcept
                { p_geom.friction[0] = p_friction; });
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
    put(p_box.pose, body->pos, body->quat);
    body->mass = p_box.mass;
    // The centre of mass is the box centre. Without it, an explicit inertia
    // takes the body position as centre of mass: the box tips over.
    put(Pose{ Vector3::ZERO, Quaternion{} }, body->ipos, body->iquat);
    put(plain(p_box.inertia), body->inertia);
    body->explicitinertial = 1;
    if (!p_box.fixed)
    {
        mjsJoint* const joint = mjs_addFreeJoint(body);
        mjs_setName(joint->element, (p_box.name + "_free").c_str());
    }
    mjsGeom* const geom = mjs_addGeom(body, nullptr);
    geom->type = mjGEOM_BOX;
    put(p_box.size * 0.5, geom->size);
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
    Impl::Chain chain{ {}, {}, p_urdf, withInertia(p_urdf), p_options };
    SpecPtr const spec = parseSpec(chain.file());
    std::vector<mjsBody*> const roots = rootBodies(spec.get());
    if (roots.empty())
    {
        throw std::runtime_error("MuJoCo: '" + p_urdf.string() +
                                 "' has no root link");
    }
    chain.root = mjs_getString(mjs_getName(roots.front()->element));

    std::string const robot = urdfRobotName(p_urdf);
    std::string name = robot;
    for (int index = 2; m_impl->find(name) != nullptr; ++index)
    {
        name = robot + "-" + std::to_string(index);
    }
    chain.name = name;
    m_impl->chains.push_back(std::move(chain));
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
    put(p_pose, qpos, qpos + 3);
    mju_zero(data->qvel + model->jnt_dofadr[joint], 6);
    mj_forward(model, data);
    return true;
}

// -----------------------------------------------------------------------------
std::optional<Pose>
MujocoBackend::bodyPose(std::string const& p_body) const noexcept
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
    return poseOf(*data, body);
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
    if (m_impl->carrierOf(*child) != nullptr)
    {
        throw std::runtime_error("MuJoCo: '" + p_robot2 +
                                 "' is already attached");
    }
    // An empty mount is the root link of its chain (a robot on a robot).
    std::string const parent_mount = p_joint1.empty() ? parent->root : p_joint1;
    std::string const child_mount = p_joint2.empty() ? child->root : p_joint2;
    for (auto const& [chain, mount] :
         { std::pair{ parent, parent_mount }, std::pair{ child, child_mount } })
    {
        SpecPtr const spec = parseSpec(chain->file());
        static_cast<void>(requireMount(spec.get(), mount, chain->name, mount));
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

    //! Two bodies that never collide.
    void exclude(std::string const& p_body1, std::string const& p_body2);

    Impl& impl;
    Chain const* first = nullptr; //!< The chain of the host.
    std::unordered_map<std::string, SpecPtr> specs;
    mjSpec* host = nullptr;
    std::string host_root; //!< Its root body.
    RollerJoints rollers;  //!< Joints of the mobile bases.
};

// -----------------------------------------------------------------------------
MujocoBackend::Impl::Assembly::Assembly(Impl& p_impl) : impl(p_impl)
{
    auto const found =
        std::ranges::find_if(impl.chains,
                             [this](Chain const& p_chain)
                             { return impl.carrierOf(p_chain) == nullptr; });
    if (found == impl.chains.end())
    {
        throw std::runtime_error("MuJoCo: the kinematic chains form a cycle");
    }
    first = &*found;
    impl.host = first->name;
    for (Chain const& chain : impl.chains)
    {
        specs.emplace(chain.name, parseSpec(chain.file()));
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
void MujocoBackend::Impl::Assembly::hangFreeChains()
{
    for (Chain const& chain : impl.chains)
    {
        if (&chain == first || impl.carrierOf(chain) != nullptr)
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
    std::unordered_set<std::string> hung;
    bool progress = true;
    while (progress)
    {
        progress = false;
        for (Graft const& graft : impl.grafts)
        {
            bool const ready =
                impl.carrierOf(*impl.find(graft.parent)) == nullptr ||
                hung.contains(graft.parent);
            if (!ready || hung.contains(graft.child))
            {
                continue;
            }
            // Each mount is looked for in the spec that has it now.
            std::string const above = impl.prefixOf(*impl.find(graft.parent));
            mjsBody* const parent = requireMount(host,
                                                 above + graft.parent_mount,
                                                 graft.parent,
                                                 graft.parent_mount);
            mjsBody* const child = requireMount(specs.at(graft.child).get(),
                                                graft.child_mount,
                                                graft.child,
                                                graft.child_mount);
            hang(host,
                 parent,
                 child,
                 impl.prefixOf(*impl.find(graft.child)),
                 graft.offset);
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
        if (impl.carrierOf(chain) != nullptr)
        {
            continue;
        }
        mjsBody* const root =
            mjs_findBody(host, (impl.prefixOf(chain) + chain.root).c_str());
        if (root == nullptr)
        {
            throw std::runtime_error("MuJoCo: chain '" + chain.name +
                                     "' lost its root '" + chain.root + "'");
        }
        if (&chain != first)
        {
            put(chain.options.pose, root->pos, root->quat);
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
        std::string const prefix = impl.prefixOf(chain);
        robotik::addRollers(
            host,
            *probe,
            *rest,
            *chain.options.rollers,
            prefix,
            mj_name2id(probe.get(), mjOBJ_BODY, (prefix + chain.root).c_str()),
            rollers);
    }
}

// -----------------------------------------------------------------------------
//! Reflected rotor inertia and viscous friction of real gear motors. Without
//! them a light wrist makes the explicit PD loop unstable at 1 ms. The free
//! joint of a floating base is not a motor, nor a roller of a wheel.
static void addMotorLosses(mjModel& p_model, RollerJoints const& p_rollers)
{
    std::unordered_set<int> rollers;
    for (std::string const& roller : p_rollers.passive)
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
    for (std::string const& hub : p_rollers.hubs)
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
    addMotorLosses(*fresh, assembly.rollers);
    // A caller that knows its rotors (a small servo, far below the floors)
    // keeps its values.
    if (m_options.exact_inertia)
    {
        writeJoints(*fresh, m_options.armature, fresh->dof_armature);
        writeJoints(*fresh, m_options.damping, fresh->dof_damping);
    }
    m_impl->floor = mj_name2id(fresh, mjOBJ_GEOM, FLOOR_GEOM);
    m_impl->data = mj_makeData(fresh);
    restorePose(*fresh, *m_impl->data, held);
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
    auto found = std::ranges::find(members, &p_robot, &Member::robot);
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
        std::string const name = p_member.prefix + robot.jointName(id);
        int const joint = mj_name2id(model, mjOBJ_JOINT, name.c_str());
        if (joint < 0)
        {
            continue;
        }
        int const dof = model->jnt_dofadr[joint];
        p_member.bindings[id] = { model->jnt_qposadr[joint],
                                  dof,
                                  mj_name2id(
                                      model, mjOBJ_ACTUATOR, name.c_str()) };
        p_member.joint_of_dof[static_cast<std::size_t>(dof)] = id;
    }

    // The chain stands in the world, or hangs from another robot (an arm on a
    // mobile base): then reset must not move its root, and its base is the
    // carrier link (RoboticCell::mount).
    Impl::Chain const& chain = m_impl->requireChain(p_member.prefix);
    std::string const root = m_impl->prefixOf(chain) + chain.root;
    p_member.root = m_impl->carrierOf(chain) != nullptr
                        ? -1
                        : mj_name2id(model, mjOBJ_BODY, root.c_str());
    std::string const free =
        chain.name == m_impl->host ? BASE_JOINT : chain.name + "_free";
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
        Pose const& base = member.robot->trueBase().pose;
        if (member.free_qpos >= 0)
        {
            mjtNum* const free = data->qpos + member.free_qpos;
            put(base, free, free + 3);
        }
        else if (member.root >= 0)
        {
            put(base,
                model->body_pos + 3 * member.root,
                model->body_quat + 4 * member.root);
        }

        for (JointId id = 0; id < member.bindings.size(); ++id)
        {
            if (member.bindings[id].qpos >= 0)
            {
                data->qpos[member.bindings[id].qpos] =
                    member.robot->position(id);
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
        base.pose = { vectorAt(q), rotationAt(q + 3).normalized() };
        base.twist.linear = withUnit<LinearVelocity>(vectorAt(v));
        base.twist.angular =
            withUnit<AngularVelocity>(base.pose.rotation * vectorAt(v + 3));
        member.robot->measureBase(base);
    }
}

// -----------------------------------------------------------------------------
void MujocoBackend::Impl::feedLoops(Member const& p_member, bool p_compensate)
{
    RobotIo& robot = *p_member.robot;
    for (JointId id = 0; id < p_member.bindings.size(); ++id)
    {
        int const dof = p_member.bindings[id].dof;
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
                p_member
                    .joint_of_dof[static_cast<std::size_t>(model->M_colind[k])];
            if (other != NO_JOINT)
            {
                robot.measureMass(id, other, data->M[k]);
                robot.measureMass(other, id, data->M[k]);
            }
        }
        // Gravity and Coriolis at the last mj_forward state.
        double const bias = p_compensate ? data->qfrc_bias[dof] : 0.0;
        if (robot.isPrismatic(id))
        {
            robot.measureBias(Prismatic{ id }, Force(bias));
        }
        else
        {
            robot.measureBias(Revolute{ id }, Torque(bias));
        }
    }
}

// -----------------------------------------------------------------------------
void MujocoBackend::Impl::applyEfforts(Member const& p_member,
                                       bool p_compensate)
{
    for (JointId id = 0; id < p_member.bindings.size(); ++id)
    {
        Member::Binding const& joint = p_member.bindings[id];
        if (joint.dof < 0)
        {
            continue;
        }
        // The effort includes the compensation (RobotIo biases).
        double const effort = p_member.robot->effort(id);
        if (joint.actuator < 0)
        {
            data->qfrc_applied[joint.dof] = effort;
            continue;
        }
        // An actuator of the model has its own gear and control range: it gets
        // the effort of the loop alone, in its unit; the compensation stays a
        // joint torque, as an ideal drive gives it.
        double const bias = p_compensate ? data->qfrc_bias[joint.dof] : 0.0;
        double const gear = model->actuator_gear[6 * joint.actuator];
        data->qfrc_applied[joint.dof] = bias;
        data->ctrl[joint.actuator] =
            (effort - bias) / (gear != 0.0 ? gear : 1.0);
    }
}

// -----------------------------------------------------------------------------
void MujocoBackend::Impl::measureJoints(Member const& p_member) const
{
    for (JointId id = 0; id < p_member.bindings.size(); ++id)
    {
        Member::Binding const& joint = p_member.bindings[id];
        if (joint.qpos < 0)
        {
            continue;
        }
        double const q = data->qpos[joint.qpos];
        double const v = data->qvel[joint.dof];
        if (p_member.robot->isPrismatic(id))
        {
            p_member.robot->measureJoint(
                Prismatic{ id }, Length(q), LinearVelocity(v));
        }
        else
        {
            p_member.robot->measureJoint(
                Revolute{ id }, Radians(q), AngularVelocity(v));
        }
    }
}

// -----------------------------------------------------------------------------
void MujocoBackend::advance(Seconds p_dt) noexcept
{
    std::vector<Member> const& members = m_impl->members;
    // The team refuses such a period before (RoboticCell::step answers
    // INVALID_PERIOD): here, in the cycle, the physics only stays still.
    if (members.empty() || !(p_dt.value() > 0.0) ||
        !std::isfinite(p_dt.value()))
    {
        return;
    }
    // Update the motor calculations at the physics rate. Cover the requested
    // p_dt exactly. Use whole physics steps when it is an exact multiple of the
    // normal interval. Otherwise divide p_dt into equal steps, each no longer
    // than that interval. The physics time stays aligned with the robot clock.
    double timestep = m_options.timestep.value();
    double const ratio = p_dt.value() / timestep;
    int steps = static_cast<int>(std::lround(ratio));
    if (steps < 1 || std::abs(ratio - steps) > 1e-9 || steps > MAX_SUBSTEPS)
    {
        steps = std::clamp(
            static_cast<int>(std::ceil(ratio - 1e-9)), 1, MAX_SUBSTEPS);
        timestep = p_dt.value() / steps;
    }
    mjModel* const model = m_impl->model;
    mjData* const data = m_impl->data;
    model->opt.timestep = timestep;
    // Only the actuated joints are compensated: a floating base falls.
    bool const compensate = m_options.gravity_compensation;

    for (int i = 0; i < steps; ++i)
    {
        mju_zero(data->qfrc_applied, static_cast<int>(model->nv));
        mju_zero(data->ctrl, static_cast<int>(model->nu));
        for (Member const& member : members)
        {
            m_impl->feedLoops(member, compensate);
            member.robot->control(Seconds(timestep));
            m_impl->applyEfforts(member, compensate);
        }
        mj_step(model, data);
        for (Member const& member : members)
        {
            m_impl->measureJoints(member);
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
        result.push_back(Contact{ bodyName(contact.geom[0]),
                                  bodyName(contact.geom[1]),
                                  vectorAt(contact.pos) });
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
    auto const carrier =
        std::ranges::find(m_impl->members, p_prefix, &Member::prefix);
    int const root = carrier == m_impl->members.end() ? -1 : carrier->root;
    mjModel const* model = m_impl->model;
    mjData const* data = m_impl->data;
    mjtNum direction[3];
    put(p_direction, direction);
    double travelled = 0.0;
    for (int hop = 0; hop < MAX_RAY_HOPS; ++hop)
    {
        mjtNum origin[3];
        put(p_origin + p_direction * travelled, origin);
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
        travelled += distance + 1e-4;
    }
    return std::nullopt;
}

// -----------------------------------------------------------------------------
std::optional<Wrench>
MujocoBackend::wrench(std::string const& p_link) const noexcept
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
    result.torque = withUnit<Torque>(vectorAt(spatial));
    result.force = withUnit<Force>(vectorAt(spatial + 3));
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
    [[nodiscard]] PhysicsWorld const* shared() const noexcept override
    {
        return m_physics.get();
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
    [[nodiscard]] std::optional<Length>
    raycast(Vector3 const& p_origin,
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
