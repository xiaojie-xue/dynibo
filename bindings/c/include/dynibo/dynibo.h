#ifndef DYNIBO_DYNIBO_H
#define DYNIBO_DYNIBO_H

/**
 * @file dynibo.h
 * @brief Stable C API for fixed- and floating-base dynibo models.
 *
 * A fixed `DyniboRobot` and a floating `DyniboFloatingRobot` are different,
 * incompatible types. Their workspaces are likewise incompatible. A workspace
 * is mutable, belongs only to the model that created it, and must not be used
 * concurrently. Create one workspace per simultaneous calculation.
 *
 * Let `J` be a robot's joint count and `G` its generalized count. Fixed-base
 * robots have `G == J`; floating-base robots have `G == J + 6`. `q`, `qd`, and
 * `qdd` always contain exactly `J` non-fixed URDF joint values in breadth-first
 * topological order from the root link (preserving URDF joint order among
 * children of the same parent). Floating generalized vectors prepend
 * world-frame angular then linear base values. Matrices are column-major.
 * Jacobians are `6 x G`; mass matrices are `G x G`. Spatial values use
 * angular-before-linear ordering, and twists represent classical velocities or
 * classical accelerations.
 *
 * Unless explicitly documented otherwise, all pointer arguments are non-null,
 * and string paths and link names must be valid UTF-8. Input arrays have their
 * documented exact length, and numeric output buffers must not overlap any
 * numeric input buffer. A failed call never creates a borrowed output. Invalid
 * arguments return `DYNIBO_STATUS_INVALID_ARGUMENT`. If a call returns
 * `DYNIBO_STATUS_PANIC`, destroy and recreate the affected workspace before
 * continuing.
 */

#include <stddef.h>
#include "version.h"

#if defined(_WIN32) && defined(DYNIBO_SHARED)
#  if defined(DYNIBO_BUILDING_LIBRARY)
#    define DYNIBO_API __declspec(dllexport)
#  else
#    define DYNIBO_API __declspec(dllimport)
#  endif
#else
#  define DYNIBO_API
#endif

#if defined(__GNUC__) || defined(__clang__)
#  define DYNIBO_DEPRECATED(msg) __attribute__((deprecated(msg)))
#elif defined(_MSC_VER)
#  define DYNIBO_DEPRECATED(msg) __declspec(deprecated(msg))
#else
#  define DYNIBO_DEPRECATED(msg)
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct DyniboRobot DyniboRobot;
typedef struct DyniboWorkspace DyniboWorkspace;
typedef struct DyniboFloatingRobot DyniboFloatingRobot;
typedef struct DyniboFloatingWorkspace DyniboFloatingWorkspace;

/** Status returned by fallible ABI functions. Details are in the thread-local error string. */
typedef enum DyniboStatus {
    DYNIBO_STATUS_OK = 0,
    DYNIBO_STATUS_INVALID_ARGUMENT = 1,
    DYNIBO_STATUS_MODEL_ERROR = 2,
    DYNIBO_STATUS_PANIC = 3,
    DYNIBO_STATUS_SOLVER_ERROR = 4
} DyniboStatus;
#define DYNIBO_STATUS_ERROR DYNIBO_STATUS_MODEL_ERROR

/** Translation in metres plus a unit `(x, y, z, w)` quaternion. */
typedef struct DyniboPose { double translation[3]; double rotation_xyzw[4]; } DyniboPose;
/** World-frame angular-first spatial velocity or acceleration. */
typedef struct DyniboTwist { double angular[3]; double linear[3]; } DyniboTwist;
/** Explicit floating-root pose, velocity, and acceleration for one calculation. */
typedef struct DyniboBaseState { DyniboPose frame; DyniboTwist velocity; DyniboTwist acceleration; } DyniboBaseState;
/** Resisting wrench at a link origin, expressed in that link frame. */
typedef struct DyniboLoad { size_t link_id; double torque[3]; double force[3]; } DyniboLoad;
/** Damped-least-squares inverse-kinematics configuration. */
typedef struct DyniboIkOptions { size_t max_iterations; double translation_tolerance; double rotation_tolerance; double damping; double max_step_norm; } DyniboIkOptions;

/** Returns the linked ABI version; the static string must not be freed. */
DYNIBO_API const char *dynibo_version(void);
/** Returns the calling thread's latest fallible-call error; valid until its next fallible call or thread exit. */
DYNIBO_API const char *dynibo_last_error_message(void);
/** Returns the default damped-least-squares inverse-kinematics options. */
DYNIBO_API DyniboIkOptions dynibo_ik_options_default(void);

/** @name Fixed-base model lifetime and metadata */
/**@{*/
/** Loads a fixed-base URDF (UTF-8 path) and writes an owned handle to `output` (null on failure). */
DYNIBO_API DyniboStatus dynibo_robot_from_urdf(const char *path, DyniboRobot **output);
/** Destroys a fixed robot; null is accepted. */
DYNIBO_API void dynibo_robot_destroy(DyniboRobot *robot);
/** Returns a borrowed name, or null for a null handle. */
DYNIBO_API const char *dynibo_robot_name(const DyniboRobot *robot);
/** Returns the active joint count, or 0 for a null handle. */
DYNIBO_API size_t dynibo_robot_joint_count(const DyniboRobot *robot);
/** Returns the generalized coordinate count, or 0 for a null handle. */
DYNIBO_API size_t dynibo_robot_generalized_count(const DyniboRobot *robot);
/** Returns the link count including the root, or 0 for a null handle. */
DYNIBO_API size_t dynibo_robot_link_count(const DyniboRobot *robot);
/** Resolves UTF-8 `name` to an unchecked link index valid only for `robot`. */
DYNIBO_API DyniboStatus dynibo_robot_link_id(const DyniboRobot *robot, const char *name, size_t *output);
/** Deprecated: stores a base frame on the shared robot handle. Use `dynibo_workspace_set_base_frame` instead. Must not be called concurrently with calculations using `robot`. */
DYNIBO_DEPRECATED("use dynibo_workspace_set_base_frame instead")
DYNIBO_API DyniboStatus dynibo_robot_set_base_frame(DyniboRobot *robot, const DyniboPose *frame);
/** Allocates a workspace belonging to `robot` and writes it to `output` (null on failure). */
DYNIBO_API DyniboStatus dynibo_workspace_create(const DyniboRobot *robot, DyniboWorkspace **output);
/** Replaces the fixed root world frame on this workspace only. */
DYNIBO_API DyniboStatus dynibo_workspace_set_base_frame(DyniboWorkspace *workspace, const DyniboPose *frame);
/** Replaces the world-frame gravitational acceleration `[gx, gy, gz]` (m/s^2) on this workspace. */
DYNIBO_API DyniboStatus dynibo_workspace_set_gravity(DyniboWorkspace *workspace, const double gravity[3]);
/** Writes this workspace's world-frame gravitational acceleration `[gx, gy, gz]` (m/s^2) to `output`. */
DYNIBO_API DyniboStatus dynibo_workspace_gravity(const DyniboWorkspace *workspace, double output[3]);
/** Destroys a fixed workspace; null is accepted. */
DYNIBO_API void dynibo_workspace_destroy(DyniboWorkspace *workspace);
/**@}*/

/** @name Floating-base model lifetime and metadata */
/**@{*/
/** Loads a floating-base URDF (UTF-8 path). The returned handle never stores a base state (null on failure). */
DYNIBO_API DyniboStatus dynibo_floating_robot_from_urdf(const char *path, DyniboFloatingRobot **output);
DYNIBO_API void dynibo_floating_robot_destroy(DyniboFloatingRobot *robot);
DYNIBO_API const char *dynibo_floating_robot_name(const DyniboFloatingRobot *robot);
/** Returns the active joint count, or 0 for a null handle. */
DYNIBO_API size_t dynibo_floating_robot_joint_count(const DyniboFloatingRobot *robot);
/** Returns the generalized coordinate count, or 0 for a null handle. */
DYNIBO_API size_t dynibo_floating_robot_generalized_count(const DyniboFloatingRobot *robot);
/** Returns the link count including the root, or 0 for a null handle. */
DYNIBO_API size_t dynibo_floating_robot_link_count(const DyniboFloatingRobot *robot);
/** Resolves UTF-8 `name` to an unchecked link index valid only for `robot`. */
DYNIBO_API DyniboStatus dynibo_floating_robot_link_id(const DyniboFloatingRobot *robot, const char *name, size_t *output);
/** Allocates a floating workspace belonging to `robot` and writes it to `output` (null on failure). */
DYNIBO_API DyniboStatus dynibo_floating_workspace_create(const DyniboFloatingRobot *robot, DyniboFloatingWorkspace **output);
/** Replaces the world-frame gravitational acceleration `[gx, gy, gz]` (m/s^2) on this workspace. */
DYNIBO_API DyniboStatus dynibo_floating_workspace_set_gravity(DyniboFloatingWorkspace *workspace, const double gravity[3]);
/** Writes this workspace's world-frame gravitational acceleration `[gx, gy, gz]` (m/s^2) to `output`. */
DYNIBO_API DyniboStatus dynibo_floating_workspace_gravity(const DyniboFloatingWorkspace *workspace, double output[3]);
DYNIBO_API void dynibo_floating_workspace_destroy(DyniboFloatingWorkspace *workspace);
/**@}*/


/** @name Identification and model parameters
 * Updates affect only the selected workspace. The original model and other
 * workspaces keep their previous values. Candidates own their data and can
 * be used across workspaces of the same model load. Serialize edits.
 * Joint ids are zero-based tree indices including fixed joints, scoped to
 * one robot like link ids. Joint i connects to link i+1.
 * P = 10 * link_count, including the root. Each block holds
 * [m, hx, hy, hz, Ixx, Ixy, Ixz, Iyy, Iyz, Izz] about the link origin.
 * Output lengths count doubles. All output buffers must have exact sizes.
 * @{ */
typedef struct DyniboModelParameters DyniboModelParameters;
/** Motion type. Continuous joints are represented as revolute joints. */
typedef enum DyniboJointType {
    DYNIBO_JOINT_FIXED = 0,
    DYNIBO_JOINT_REVOLUTE = 1,
    DYNIBO_JOINT_PRISMATIC = 2
} DyniboJointType;
/** Current geometry and the parent and child link indices. */
typedef struct DyniboJointInfo {
    /** Borrowed UTF-8 bytes, not NUL-terminated. Valid until robot destruction. */
    const char *name;
    size_t name_len;
    DyniboJointType joint_type;
    size_t parent;
    size_t child;
    /** (size_t)-1 for fixed joints. */
    size_t dof_index;
    DyniboPose origin;
    /** Unit axis, or zeros for fixed joints. */
    double axis[3];
} DyniboJointInfo;
/** Mass in kg, center of mass in metres and inertia in kg m^2. */
typedef struct DyniboLinkInertial {
    double mass;
    double center_of_mass[3];
    /** Symmetric 3 x 3 tensor about the center of mass, column-major in link axes. */
    double inertia_at_com[9];
} DyniboLinkInertial;

/** Parses NUL-terminated UTF-8 URDF text. Writes an owned handle or null on failure. */
DYNIBO_API DyniboStatus dynibo_robot_from_urdf_str(const char *xml, DyniboRobot **output);
/** Number of joints including fixed connections. */
DYNIBO_API size_t dynibo_robot_model_joint_count(const DyniboRobot *robot);
/** Number P of standard inertial parameters. */
DYNIBO_API size_t dynibo_robot_inertial_parameter_count(const DyniboRobot *robot);
/** Looks up a joint by its NUL-terminated UTF-8 name. */
DYNIBO_API DyniboStatus dynibo_robot_joint_id(const DyniboRobot *robot, const char *name, size_t *output);
/** Reads topology and the current workspace geometry. */
DYNIBO_API DyniboStatus dynibo_joint_info(const DyniboRobot *robot, const DyniboWorkspace *workspace, size_t joint, DyniboJointInfo *output);
/** Copies the current workspace parameters. Destroy with dynibo_parameters_destroy. */
DYNIBO_API DyniboStatus dynibo_parameters_create(const DyniboRobot *robot, const DyniboWorkspace *workspace, DyniboModelParameters **output);
/** Applies a candidate, detaching from the shared model on the first update. */
DYNIBO_API DyniboStatus dynibo_workspace_update_parameters(DyniboWorkspace *workspace, const DyniboModelParameters *parameters);
/** Fails while shared. After a successful update the workspace is detached. */
DYNIBO_API DyniboStatus dynibo_workspace_try_update_parameters_in_place(DyniboWorkspace *workspace, const DyniboModelParameters *parameters);
/** Writes P standard parameters from the current workspace. */
DYNIBO_API DyniboStatus dynibo_workspace_inertial_parameters(const DyniboWorkspace *workspace, double *output, size_t output_len);
/** Writes the G x P inverse dynamics regressor, column-major, without external loads. */
DYNIBO_API DyniboStatus dynibo_inverse_dynamics_regressor(const DyniboRobot *robot, DyniboWorkspace *workspace, const double *q, const double *qd, const double *qdd, size_t joint_count, double *output, size_t output_len);

/** Parses NUL-terminated UTF-8 URDF text. Writes an owned handle or null on failure. */
DYNIBO_API DyniboStatus dynibo_floating_robot_from_urdf_str(const char *xml, DyniboFloatingRobot **output);
/** Number of joints including fixed connections. */
DYNIBO_API size_t dynibo_floating_robot_model_joint_count(const DyniboFloatingRobot *robot);
/** Number P of standard inertial parameters. */
DYNIBO_API size_t dynibo_floating_robot_inertial_parameter_count(const DyniboFloatingRobot *robot);
/** Looks up a joint by its NUL-terminated UTF-8 name. */
DYNIBO_API DyniboStatus dynibo_floating_robot_joint_id(const DyniboFloatingRobot *robot, const char *name, size_t *output);
/** Reads topology and the current workspace geometry. */
DYNIBO_API DyniboStatus dynibo_floating_joint_info(const DyniboFloatingRobot *robot, const DyniboFloatingWorkspace *workspace, size_t joint, DyniboJointInfo *output);
/** Copies the current workspace parameters. Destroy with dynibo_parameters_destroy. */
DYNIBO_API DyniboStatus dynibo_floating_parameters_create(const DyniboFloatingRobot *robot, const DyniboFloatingWorkspace *workspace, DyniboModelParameters **output);
/** Applies a candidate, detaching from the shared model on the first update. */
DYNIBO_API DyniboStatus dynibo_floating_workspace_update_parameters(DyniboFloatingWorkspace *workspace, const DyniboModelParameters *parameters);
/** Fails while shared. After a successful update the workspace is detached. */
DYNIBO_API DyniboStatus dynibo_floating_workspace_try_update_parameters_in_place(DyniboFloatingWorkspace *workspace, const DyniboModelParameters *parameters);
/** Writes P standard parameters from the current workspace. */
DYNIBO_API DyniboStatus dynibo_floating_workspace_inertial_parameters(const DyniboFloatingWorkspace *workspace, double *output, size_t output_len);
/** Writes the G x P inverse dynamics regressor, column-major, without external loads. */
DYNIBO_API DyniboStatus dynibo_floating_inverse_dynamics_regressor(const DyniboFloatingRobot *robot, DyniboFloatingWorkspace *workspace, const DyniboBaseState *base, const double *q, const double *qd, const double *qdd, size_t joint_count, double *output, size_t output_len);

/** Copies all edits into an independent candidate of the same model scope.
 * Writes an owned handle or null on failure. Release it with dynibo_parameters_destroy. */
DYNIBO_API DyniboStatus dynibo_parameters_clone(const DyniboModelParameters *source, DyniboModelParameters **output);
/** Releases an owned candidate. Null is accepted. */
DYNIBO_API void dynibo_parameters_destroy(DyniboModelParameters *parameters);
/** Restores values from another candidate of the same model without allocation. */
DYNIBO_API DyniboStatus dynibo_parameters_copy_from(DyniboModelParameters *parameters, const DyniboModelParameters *source);
/** Returns P for this candidate, or zero for null. */
DYNIBO_API size_t dynibo_parameters_inertial_parameter_count(const DyniboModelParameters *parameters);
/** Writes P standard parameters without committing the candidate. */
DYNIBO_API DyniboStatus dynibo_parameters_inertial_parameters(const DyniboModelParameters *parameters, double *output, size_t output_len);
/** Reads the parent-from-joint pose at zero displacement. */
DYNIBO_API DyniboStatus dynibo_parameters_joint_origin(const DyniboModelParameters *parameters, size_t joint, DyniboPose *output);
/** Sets the joint origin, including for fixed joints. Normalizes the quaternion.
 * A non-finite translation, non-finite squared quaternion norm or squared norm at
 * most 1e-24 returns DYNIBO_STATUS_INVALID_ARGUMENT. */
DYNIBO_API DyniboStatus dynibo_parameters_set_joint_origin(DyniboModelParameters *parameters, size_t joint, const DyniboPose *origin);
/** Writes the normalized joint axis, or zeros for a fixed joint. */
DYNIBO_API DyniboStatus dynibo_parameters_joint_axis(const DyniboModelParameters *parameters, size_t joint, double output[3]);
/** Normalizes a nonzero axis. Fixed joints reject writes. */
DYNIBO_API DyniboStatus dynibo_parameters_set_joint_axis(DyniboModelParameters *parameters, size_t joint, const double axis[3]);
/** Reads the physical properties of a link, including the root. */
DYNIBO_API DyniboStatus dynibo_parameters_link_inertial(const DyniboModelParameters *parameters, size_t link, DyniboLinkInertial *output);
/** Validates the mass, center and tensor before replacing all three together. */
DYNIBO_API DyniboStatus dynibo_parameters_set_link_inertial(DyniboModelParameters *parameters, size_t link, const DyniboLinkInertial *inertial);
/**@}*/

/**
 * @name Calculations
 * Fixed functions take `(robot, workspace, ...)`; floating functions take
 * `(robot, workspace, base, ...)`. `base` is validated for a finite pose,
 * non-zero quaternion, and finite motion. In the C ABI, `target` and load
 * `link_id` values are unchecked `size_t` indices scoped to the robot that
 * produced them (the C++ and Python bindings wrap them in model-checked
 * `LinkId` types). `loads` may be null only when `load_count`
 * is zero. `tool` is a finite target-relative pose.
 * Position-only functions require `q_len == J`; state functions require
 * `state_len == J`. Jacobian and derivative output lengths are `6 * G`, mass
 * matrix output lengths are `G * G`, and dynamics/force output lengths are
 * `G`. Fixed-base IK takes and writes exactly `J` values. Pose and twist
 * output pointers each designate one complete value.
 */
/**@{*/
DYNIBO_API DyniboStatus dynibo_forward_kinematics(const DyniboRobot *robot, DyniboWorkspace *workspace, const double *q, size_t q_len, size_t target, DyniboPose *output);
/** Writes exactly link_count poses in link-ID order, including the root; no allocation. */
DYNIBO_API DyniboStatus dynibo_forward_kinematics_all(const DyniboRobot *robot, DyniboWorkspace *workspace, const double *q, size_t q_len, DyniboPose *output, size_t output_len);
/** Floating-base variant of dynibo_forward_kinematics_all; output_len is a pose count. */
DYNIBO_API DyniboStatus dynibo_floating_forward_kinematics_all(const DyniboFloatingRobot *robot, DyniboFloatingWorkspace *workspace, const DyniboBaseState *base, const double *q, size_t q_len, DyniboPose *output, size_t output_len);
DYNIBO_API DyniboStatus dynibo_forward_velocity_kinematics(const DyniboRobot *robot, DyniboWorkspace *workspace, const double *q, const double *qd, size_t state_len, size_t target, const DyniboPose *tool, DyniboTwist *output);
DYNIBO_API DyniboStatus dynibo_forward_acceleration_kinematics(const DyniboRobot *robot, DyniboWorkspace *workspace, const double *q, const double *qd, const double *qdd, size_t state_len, size_t target, DyniboTwist *output);
/** Writes a world-frame, target-origin, column-major `6 x G` Jacobian. */
DYNIBO_API DyniboStatus dynibo_jacobian(const DyniboRobot *robot, DyniboWorkspace *workspace, const double *q, size_t q_len, size_t target, double *output, size_t output_len);
/** Writes a column-major `6 x G` Jacobian derivative. */
DYNIBO_API DyniboStatus dynibo_jacobian_derivative(const DyniboRobot *robot, DyniboWorkspace *workspace, const double *q, const double *qd, size_t state_len, size_t target, double *output, size_t output_len);
/** Writes a column-major `G x G` mass matrix. */
DYNIBO_API DyniboStatus dynibo_mass_matrix(const DyniboRobot *robot, DyniboWorkspace *workspace, const double *q, size_t q_len, double *output, size_t output_len);
DYNIBO_API DyniboStatus dynibo_velocity_product_forces(const DyniboRobot *robot, DyniboWorkspace *workspace, const double *q, const double *qd, size_t state_len, double *output, size_t output_len);
DYNIBO_API DyniboStatus dynibo_gravity(const DyniboRobot *robot, DyniboWorkspace *workspace, const double *q, size_t q_len, const DyniboLoad *loads, size_t load_count, double *output, size_t output_len);
DYNIBO_API DyniboStatus dynibo_inverse_dynamics(const DyniboRobot *robot, DyniboWorkspace *workspace, const double *q, const double *qd, const double *qdd, size_t state_len, const DyniboLoad *loads, size_t load_count, double *output, size_t output_len);
DYNIBO_API DyniboStatus dynibo_forward_dynamics(const DyniboRobot *robot, DyniboWorkspace *workspace, const double *q, const double *qd, size_t state_len, const double *generalized_forces, size_t generalized_force_len, const DyniboLoad *loads, size_t load_count, double *output, size_t output_len);
/** Fixed-base only; writes `J` joint values. */
DYNIBO_API DyniboStatus dynibo_inverse_kinematics(const DyniboRobot *robot, DyniboWorkspace *workspace, const double *initial_q, size_t q_len, size_t target, const DyniboPose *desired, DyniboIkOptions options, double *output, size_t output_len);

DYNIBO_API DyniboStatus dynibo_floating_forward_kinematics(const DyniboFloatingRobot *robot, DyniboFloatingWorkspace *workspace, const DyniboBaseState *base, const double *q, size_t q_len, size_t target, DyniboPose *output);
DYNIBO_API DyniboStatus dynibo_floating_forward_velocity_kinematics(const DyniboFloatingRobot *robot, DyniboFloatingWorkspace *workspace, const DyniboBaseState *base, const double *q, const double *qd, size_t state_len, size_t target, const DyniboPose *tool, DyniboTwist *output);
DYNIBO_API DyniboStatus dynibo_floating_forward_acceleration_kinematics(const DyniboFloatingRobot *robot, DyniboFloatingWorkspace *workspace, const DyniboBaseState *base, const double *q, const double *qd, const double *qdd, size_t state_len, size_t target, DyniboTwist *output);
DYNIBO_API DyniboStatus dynibo_floating_jacobian(const DyniboFloatingRobot *robot, DyniboFloatingWorkspace *workspace, const DyniboBaseState *base, const double *q, size_t q_len, size_t target, double *output, size_t output_len);
DYNIBO_API DyniboStatus dynibo_floating_jacobian_derivative(const DyniboFloatingRobot *robot, DyniboFloatingWorkspace *workspace, const DyniboBaseState *base, const double *q, const double *qd, size_t state_len, size_t target, double *output, size_t output_len);
DYNIBO_API DyniboStatus dynibo_floating_mass_matrix(const DyniboFloatingRobot *robot, DyniboFloatingWorkspace *workspace, const DyniboBaseState *base, const double *q, size_t q_len, double *output, size_t output_len);
DYNIBO_API DyniboStatus dynibo_floating_velocity_product_forces(const DyniboFloatingRobot *robot, DyniboFloatingWorkspace *workspace, const DyniboBaseState *base, const double *q, const double *qd, size_t state_len, double *output, size_t output_len);
DYNIBO_API DyniboStatus dynibo_floating_gravity(const DyniboFloatingRobot *robot, DyniboFloatingWorkspace *workspace, const DyniboBaseState *base, const double *q, size_t q_len, const DyniboLoad *loads, size_t load_count, double *output, size_t output_len);
DYNIBO_API DyniboStatus dynibo_floating_inverse_dynamics(const DyniboFloatingRobot *robot, DyniboFloatingWorkspace *workspace, const DyniboBaseState *base, const double *q, const double *qd, const double *qdd, size_t state_len, const DyniboLoad *loads, size_t load_count, double *output, size_t output_len);
DYNIBO_API DyniboStatus dynibo_floating_forward_dynamics(const DyniboFloatingRobot *robot, DyniboFloatingWorkspace *workspace, const DyniboBaseState *base, const double *q, const double *qd, size_t state_len, const double *generalized_forces, size_t generalized_force_len, const DyniboLoad *loads, size_t load_count, double *output, size_t output_len);
/**@}*/

#ifdef __cplusplus
}
#endif
#endif
