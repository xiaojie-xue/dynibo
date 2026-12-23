#include <dynibo/dynibo.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define STRINGIFY_VALUE_(x) #x
#define STRINGIFY_VALUE(x) STRINGIFY_VALUE_(x)
#define DYNIBO_HEADER_VERSION \
    STRINGIFY_VALUE(DYNIBO_VERSION_MAJOR) "." \
    STRINGIFY_VALUE(DYNIBO_VERSION_MINOR) "." \
    STRINGIFY_VALUE(DYNIBO_VERSION_PATCH)
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "failed: %s (%s)\n", #x, dynibo_last_error_message()); return 1; } } while (0)
#define OK(x) CHECK((x) == DYNIBO_STATUS_OK)
#define INVALID(x) CHECK((x) == DYNIBO_STATUS_INVALID_ARGUMENT)

static int check_floating_identification(void) {
    const char *xml =
        "<robot name='slide'><link name='root'><inertial><mass value='2'/>"
        "<inertia ixx='1' iyy='1' izz='1' ixy='0' ixz='0' iyz='0'/></inertial></link>"
        "<link name='tip'/><joint name='rail' type='prismatic'>"
        "<parent link='root'/><child link='tip'/><axis xyz='1 0 0'/>"
        "<limit lower='-1' upper='1' effort='10' velocity='1'/></joint></robot>";
    DyniboRobot *fixed = NULL;
    OK(dynibo_robot_from_urdf_str(xml, &fixed));
    CHECK(dynibo_robot_joint_count(fixed) == 1);
    dynibo_robot_destroy(fixed);

    DyniboFloatingRobot *r = NULL;
    DyniboFloatingWorkspace *w = NULL;
    DyniboModelParameters *params = NULL, *trial = NULL;
    OK(dynibo_floating_robot_from_urdf_str(xml, &r));
    OK(dynibo_floating_workspace_create(r, &w));
    CHECK(dynibo_floating_robot_model_joint_count(r) == 1);
    CHECK(dynibo_floating_robot_generalized_count(r) == 7);
    CHECK(dynibo_floating_robot_inertial_parameter_count(r) == 20);
    size_t joint;
    OK(dynibo_floating_robot_joint_id(r, "rail", &joint));
    OK(dynibo_floating_parameters_create(r, w, &params));
    OK(dynibo_parameters_clone(params, &trial));
    DyniboPose origin;
    OK(dynibo_parameters_joint_origin(trial, joint, &origin));
    origin.translation[0] = 0.25;
    origin.rotation_xyzw[3] = 2.0;
    OK(dynibo_parameters_set_joint_origin(trial, joint, &origin));
    double axis[3] = {0, 2, 0};
    OK(dynibo_parameters_set_joint_axis(trial, joint, axis));
    OK(dynibo_parameters_joint_axis(trial, joint, axis));
    CHECK(axis[1] == 1.0);
    DyniboLinkInertial tip = {0};
    tip.mass = 1.5;
    OK(dynibo_parameters_set_link_inertial(trial, 1, &tip));
    INVALID(dynibo_floating_workspace_try_update_parameters_in_place(w, trial));
    OK(dynibo_floating_workspace_update_parameters(w, trial));
    DyniboJointInfo info;
    OK(dynibo_floating_joint_info(r, w, joint, &info));
    CHECK(info.origin.translation[0] == 0.25 && info.origin.rotation_xyzw[3] == 1.0);
    CHECK(info.axis[1] == 1.0 && info.joint_type == DYNIBO_JOINT_PRISMATIC);

    DyniboBaseState base = {0};
    base.frame.rotation_xyzw[3] = 1;
    base.velocity.angular[2] = 0.1;
    base.acceleration.linear[1] = 0.5;
    double q = 0.1, qd = 0.2, qdd = 0.3, pi[20], y[140], tau[7];
    OK(dynibo_floating_workspace_inertial_parameters(w, pi, 20));
    CHECK(pi[10] == tip.mass);
    OK(dynibo_floating_inverse_dynamics_regressor(r, w, &base, &q, &qd, &qdd, 1, y, 140));
    OK(dynibo_floating_inverse_dynamics(r, w, &base, &q, &qd, &qdd, 1, NULL, 0, tau, 7));
    for (size_t i = 0; i < 7; ++i) {
        double v = 0;
        for (size_t j = 0; j < 20; ++j) v += y[j * 7 + i] * pi[j];
        CHECK(fabs(v - tau[i]) < 1e-11);
    }
    OK(dynibo_parameters_copy_from(trial, params));
    OK(dynibo_floating_workspace_try_update_parameters_in_place(w, trial));
    OK(dynibo_floating_joint_info(r, w, joint, &info));
    CHECK(info.origin.translation[0] == 0.0 && info.axis[0] == 1.0);
    dynibo_parameters_destroy(trial);
    dynibo_parameters_destroy(params);
    dynibo_floating_workspace_destroy(w);
    dynibo_floating_robot_destroy(r);
    return 0;
}

int main(int argc, char **argv) {
    CHECK(check_floating_identification() == 0);
    CHECK(argc >= 2);
    CHECK(strcmp(dynibo_version(), DYNIBO_HEADER_VERSION) == 0);
    CHECK(dynibo_robot_name(NULL) == NULL);
    CHECK(dynibo_robot_joint_count(NULL) == 0);
    CHECK(dynibo_floating_robot_joint_count(NULL) == 0);

    DyniboRobot *fixed = NULL, *foreign = NULL;
    DyniboWorkspace *workspace = NULL, *foreign_workspace = NULL;
    OK(dynibo_robot_from_urdf(argv[1], &fixed));
    OK(dynibo_workspace_create(fixed, &workspace));
    OK(dynibo_robot_from_urdf(argv[1], &foreign));
    OK(dynibo_workspace_create(foreign, &foreign_workspace));
    size_t target = 0, n = dynibo_robot_joint_count(fixed);
    OK(dynibo_robot_link_id(fixed, "test_link_4", &target));
    CHECK(dynibo_robot_generalized_count(fixed) == n);
    double q[4] = {0}, qd[4] = {0}, qdd[4] = {0}, forces[4] = {0}, matrix[16] = {0}, jacobian[24] = {0};
    DyniboPose identity = {{0,0,0},{0,0,0,1}}, pose = identity;
    DyniboTwist motion = {{0,0,0},{0,0,0}};
    DyniboLoad load = {target, {0.1,0,0}, {0,1,0}};
    OK(dynibo_forward_kinematics(fixed, workspace, q, n, target, &pose));
    OK(dynibo_forward_velocity_kinematics(fixed, workspace, q, qd, n, target, &identity, &motion));
    OK(dynibo_forward_acceleration_kinematics(fixed, workspace, q, qd, qdd, n, target, &motion));
    OK(dynibo_jacobian(fixed, workspace, q, n, target, jacobian, 6*n));
    OK(dynibo_jacobian_derivative(fixed, workspace, q, qd, n, target, jacobian, 6*n));
    OK(dynibo_mass_matrix(fixed, workspace, q, n, matrix, n*n));
    OK(dynibo_velocity_product_forces(fixed, workspace, q, qd, n, forces, n));
    OK(dynibo_gravity(fixed, workspace, q, n, &load, 1, forces, n));
    OK(dynibo_inverse_dynamics(fixed, workspace, q, qd, qdd, n, &load, 1, forces, n));
    OK(dynibo_forward_dynamics(fixed, workspace, q, qd, n, forces, n, &load, 1, qdd, n));
    OK(dynibo_inverse_kinematics(fixed, workspace, q, n, target, &pose, dynibo_ik_options_default(), forces, n));
    INVALID(dynibo_mass_matrix(fixed, workspace, q, n, q, n*n));
    INVALID(dynibo_jacobian(fixed, workspace, q, n-1, target, jacobian, 6*n));
    INVALID(dynibo_forward_kinematics(fixed, foreign_workspace, q, n, target, &pose));
    INVALID(dynibo_gravity(fixed, workspace, q, n, NULL, 1, forces, n));
    INVALID(dynibo_forward_kinematics(NULL, workspace, q, n, target, &pose));
    CHECK(strlen(dynibo_last_error_message()) > 0);

    {
        DyniboModelParameters *params = NULL;
        DyniboJointInfo info;
        DyniboLinkInertial inertia;
        size_t joint = 0;
        double y[200], pi[50], tau[4];
        CHECK(dynibo_robot_model_joint_count(fixed) == 4);
        CHECK(dynibo_robot_inertial_parameter_count(fixed) == 50);
        OK(dynibo_robot_joint_id(fixed, "test_joint_4", &joint));
        OK(dynibo_joint_info(fixed, workspace, joint, &info));
        CHECK(info.name_len == strlen("test_joint_4"));
        CHECK(memcmp(info.name, "test_joint_4", info.name_len) == 0);
        CHECK(info.child == target && info.dof_index == 3);
        OK(dynibo_parameters_create(fixed, workspace, &params));
        OK(dynibo_parameters_link_inertial(params, target, &inertia));
        inertia.mass += 1;
        OK(dynibo_parameters_set_link_inertial(params, target, &inertia));
        OK(dynibo_parameters_inertial_parameters(params, pi, 50));
        CHECK(pi[10 * target] == inertia.mass);
        INVALID(dynibo_workspace_update_parameters(foreign_workspace, params));
        INVALID(dynibo_workspace_try_update_parameters_in_place(workspace, params));
        OK(dynibo_workspace_update_parameters(workspace, params));
        OK(dynibo_workspace_try_update_parameters_in_place(workspace, params));
        OK(dynibo_inverse_dynamics_regressor(fixed, workspace, q, qd, qdd, n, y, 200));
        OK(dynibo_inverse_dynamics(fixed, workspace, q, qd, qdd, n, NULL, 0, tau, n));
        for (size_t i = 0; i < n; ++i) {
            double v = 0;
            for (size_t j = 0; j < 50; ++j) v += y[j * n + i] * pi[j];
            CHECK(fabs(v - tau[i]) < 1e-10);
        }
        dynibo_parameters_destroy(params);
    }

    DyniboFloatingRobot *floating = NULL, *floating_foreign = NULL;
    DyniboFloatingWorkspace *floating_workspace = NULL, *floating_foreign_workspace = NULL;
    OK(dynibo_floating_robot_from_urdf(argv[1], &floating));
    OK(dynibo_floating_workspace_create(floating, &floating_workspace));
    OK(dynibo_floating_robot_from_urdf(argv[1], &floating_foreign));
    OK(dynibo_floating_workspace_create(floating_foreign, &floating_foreign_workspace));
    n = dynibo_floating_robot_joint_count(floating);
    OK(dynibo_floating_robot_link_id(floating, "test_link_4", &target));
    CHECK(dynibo_floating_robot_generalized_count(floating) == n + 6);
    DyniboBaseState base = {identity, {{0,0,0},{0,0,0}}, {{0,0,0},{0,0,0}}};
    DyniboPose floating_a, floating_b, floating_recovered;
    double floating_forces[10] = {0}, floating_acceleration[10] = {0}, floating_matrix[100] = {0}, floating_jacobian[60] = {0};
    OK(dynibo_floating_forward_kinematics(floating, floating_workspace, &base, q, n, target, &pose));
    floating_a = pose;
    base.frame.translation[0] = 0.25;
    OK(dynibo_floating_forward_kinematics(floating, floating_workspace, &base, q, n, target, &floating_b));
    base.frame.translation[0] = 0.0;
    OK(dynibo_floating_forward_kinematics(floating, floating_workspace, &base, q, n, target, &floating_recovered));
    CHECK(fabs(floating_b.translation[0] - floating_a.translation[0] - 0.25) < 1e-12);
    CHECK(fabs(floating_recovered.translation[0] - floating_a.translation[0]) < 1e-12);
    OK(dynibo_floating_forward_velocity_kinematics(floating, floating_workspace, &base, q, qd, n, target, &identity, &motion));
    OK(dynibo_floating_forward_acceleration_kinematics(floating, floating_workspace, &base, q, qd, qdd, n, target, &motion));
    OK(dynibo_floating_jacobian(floating, floating_workspace, &base, q, n, target, floating_jacobian, 6*(n+6)));
    OK(dynibo_floating_jacobian_derivative(floating, floating_workspace, &base, q, qd, n, target, floating_jacobian, 6*(n+6)));
    OK(dynibo_floating_mass_matrix(floating, floating_workspace, &base, q, n, floating_matrix, (n+6)*(n+6)));
    OK(dynibo_floating_velocity_product_forces(floating, floating_workspace, &base, q, qd, n, floating_forces, n+6));
    OK(dynibo_floating_gravity(floating, floating_workspace, &base, q, n, &load, 1, floating_forces, n+6));
    OK(dynibo_floating_inverse_dynamics(floating, floating_workspace, &base, q, qd, qdd, n, &load, 1, floating_forces, n+6));
    OK(dynibo_floating_forward_dynamics(floating, floating_workspace, &base, q, qd, n, floating_forces, n+6, &load, 1, floating_acceleration, n+6));
    INVALID(dynibo_floating_mass_matrix(floating, floating_workspace, &base, q, n, q, (n+6)*(n+6)));
    INVALID(dynibo_floating_forward_kinematics(floating, floating_foreign_workspace, &base, q, n, target, &pose));
    INVALID(dynibo_floating_forward_kinematics(floating, floating_workspace, NULL, q, n, target, &pose));
    base.velocity.angular[0] = NAN;
    INVALID(dynibo_floating_forward_kinematics(floating, floating_workspace, &base, q, n, target, &pose));

    dynibo_workspace_destroy(foreign_workspace); dynibo_robot_destroy(foreign);
    dynibo_workspace_destroy(workspace); dynibo_robot_destroy(fixed);
    dynibo_floating_workspace_destroy(floating_foreign_workspace); dynibo_floating_robot_destroy(floating_foreign);
    dynibo_floating_workspace_destroy(floating_workspace); dynibo_floating_robot_destroy(floating);
    return 0;
}
