#include <dynibo/dynibo.hpp>

#include <cmath>
#include <cstdlib>
#include <new>
#include <cstdio>
#include <utility>
#include <vector>

// Count C++ return-container allocation separately from the Rust/C allocator tests.
static bool count_new = false;
static std::size_t new_calls = 0;
void* operator new(std::size_t size) {
    if (count_new) ++new_calls;
    if (void* p = std::malloc(size ? size : 1)) return p;
    throw std::bad_alloc();
}
void* operator new[](std::size_t size) { return ::operator new(size); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "failed: %s\n", #x); return 1; } } while (0)

template <class R, class... Prefix>
int check_identification(R &robot, const std::vector<double> &q, const std::vector<double> &qd,
                         const std::vector<double> &qdd, const Prefix &...prefix) {
    const auto joint = robot.joint_id("test_joint_4");
    CHECK(joint == robot.joint_id_at(3));
    const auto info = robot.joint_info(joint);
    CHECK(info.name == "test_joint_4" && info.dof_index == 3);
    CHECK(info.child == robot.link_id("test_link_4"));
    auto initial = robot.parameters();
    auto params = robot.parameters();
    auto inertia = params.link_inertial(info.child);
    inertia.mass += 0.5;
    params.set_link_inertial(info.child, inertia);
    auto trial = params.clone();
    CHECK(trial.native_handle() != params.native_handle());
    CHECK(trial.inertial_parameters() == params.inertial_parameters());
    CHECK(dynibo_parameters_inertial_parameter_count(std::as_const(trial).native_handle()) ==
          robot.inertial_parameter_count());
    trial.set_joint_axis(joint, {1, 0, 0});
    CHECK(trial.joint_axis(joint) != params.joint_axis(joint));
    params.copy_from(trial);
    CHECK(params.joint_axis(joint) == trial.joint_axis(joint));
    params.set_joint_axis(joint, info.axis.value());
    auto pi = params.inertial_parameters();
    CHECK(pi != robot.inertial_parameters());
    auto y = robot.inverse_dynamics_regressor(prefix..., q, qd, qdd);
    bool shared = false;
    try { robot.try_update_parameters_in_place(params); }
    catch (const dynibo::Error &e) { shared = e.status() == DYNIBO_STATUS_INVALID_ARGUMENT; }
    CHECK(shared);
    CHECK(robot.inertial_parameters() == initial.inertial_parameters());
    robot.update_parameters(params);
    const auto tau = robot.inverse_dynamics(prefix..., q, qd, qdd);
    CHECK(y.size() == tau.size() * pi.size());
    for (std::size_t i = 0; i < tau.size(); ++i) {
        double v = 0;
        for (std::size_t j = 0; j < pi.size(); ++j) v += y[j * tau.size() + i] * pi[j];
        CHECK(std::abs(v - tau[i]) < 1e-10);
    }
    params.set_joint_axis(joint, {2,0,0});
    auto origin = params.joint_origin(joint);
    origin.translation[0] += 0.1;
    params.set_joint_origin(joint, origin);
    robot.try_update_parameters_in_place(params);
    CHECK(robot.joint_info(joint).origin.translation[0] == origin.translation[0]);
    CHECK(robot.joint_info(joint).axis == params.joint_axis(joint));

    new_calls = 0;
    count_new = true;
    params.copy_from(initial);
    robot.try_update_parameters_in_place(params);
    robot.inertial_parameters_into(pi);
    robot.inverse_dynamics_regressor_into(prefix..., q, qd, qdd, y);
    count_new = false;
    CHECK(new_calls == 0);
    CHECK(pi == initial.inertial_parameters());
    return 0;
}

int main(int argc, char **argv) {
    CHECK(argc >= 2);
    try {
        dynibo::Robot fixed(argv[1]);
        const dynibo::LinkId target = fixed.link_id("test_link_4");
        CHECK(target == fixed.link_id_at(target.index()));
        const std::vector<double> q{0.2, 1.0, -0.7, 0.4};
        const std::vector<double> qd{-0.3, 0.5, -0.2, 0.8};
        const std::vector<double> qdd{0.7, -0.4, 0.1, 0.3};
        const DyniboLoad load = fixed.make_load(target, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0});
        const std::vector<DyniboLoad> loads{load};

        const auto pose = fixed.forward_kinematics(q, target);
        CHECK(fixed.jacobian(q, target).size() == 6 * fixed.generalized_count());
        CHECK(fixed.jacobian_derivative(q, qd, target).size() == 6 * fixed.generalized_count());
        CHECK(fixed.mass_matrix(q).size() == fixed.generalized_count() * fixed.generalized_count());
        CHECK(fixed.velocity_product_forces(q, qd).size() == fixed.generalized_count());
        CHECK(fixed.forward_velocity_kinematics(q, qd, target).angular[0] == fixed.forward_velocity_kinematics(q, qd, target).angular[0]);
        CHECK(fixed.forward_acceleration_kinematics(q, qd, qdd, target).linear[0] == fixed.forward_acceleration_kinematics(q, qd, qdd, target).linear[0]);
        CHECK(fixed.gravity(q, loads).size() == fixed.generalized_count());
        const auto fixed_forces = fixed.inverse_dynamics(q, qd, qdd, loads);
        CHECK(fixed_forces.size() == fixed.generalized_count());
        CHECK(fixed.forward_dynamics(q, qd, fixed_forces, loads).size() == fixed.generalized_count());
        CHECK(fixed.inverse_kinematics(q, target, pose).size() == fixed.joint_count());

        {
            const auto expected_jacobian = fixed.jacobian(q, target);
            std::vector<double> out_jacobian(expected_jacobian.size());
            const auto expected_jacobian_derivative = fixed.jacobian_derivative(q, qd, target);
            std::vector<double> out_jacobian_derivative(expected_jacobian_derivative.size());
            const auto expected_mass_matrix = fixed.mass_matrix(q);
            std::vector<double> out_mass_matrix(expected_mass_matrix.size());
            const auto expected_velocity_product_forces = fixed.velocity_product_forces(q, qd);
            std::vector<double> out_velocity_product_forces(expected_velocity_product_forces.size());
            const auto expected_gravity = fixed.gravity(q, loads);
            std::vector<double> out_gravity(expected_gravity.size());
            const auto expected_inverse_dynamics = fixed.inverse_dynamics(q, qd, qdd, loads);
            std::vector<double> out_inverse_dynamics(expected_inverse_dynamics.size());
            const auto expected_forward_dynamics = fixed.forward_dynamics(q, qd, fixed_forces, loads);
            std::vector<double> out_forward_dynamics(expected_forward_dynamics.size());
            const auto expected_inverse_kinematics = fixed.inverse_kinematics(q, target, pose);
            std::vector<double> out_inverse_kinematics(expected_inverse_kinematics.size());
            std::vector<DyniboPose> all_poses(fixed.link_count());
            new_calls = 0;
            count_new = true;
            for (int repeat = 0; repeat < 20; ++repeat) {
                fixed.jacobian_into(q, target, out_jacobian);
                fixed.jacobian_derivative_into(q, qd, target, out_jacobian_derivative);
                fixed.mass_matrix_into(q, out_mass_matrix);
                fixed.velocity_product_forces_into(q, qd, out_velocity_product_forces);
                fixed.gravity_into(q, out_gravity, loads);
                fixed.inverse_dynamics_into(q, qd, qdd, out_inverse_dynamics, loads);
                fixed.forward_dynamics_into(q, qd, fixed_forces, out_forward_dynamics, loads);
                fixed.inverse_kinematics_into(q, target, pose, out_inverse_kinematics);
                fixed.forward_kinematics_all_into(q, all_poses);
            }
            count_new = false;
            CHECK(new_calls == 0);
            CHECK(out_jacobian == expected_jacobian);
            CHECK(out_jacobian_derivative == expected_jacobian_derivative);
            CHECK(out_mass_matrix == expected_mass_matrix);
            CHECK(out_velocity_product_forces == expected_velocity_product_forces);
            CHECK(out_gravity == expected_gravity);
            CHECK(out_inverse_dynamics == expected_inverse_dynamics);
            CHECK(out_forward_dynamics == expected_forward_dynamics);
            CHECK(out_inverse_kinematics == expected_inverse_kinematics);
            for (std::size_t i = 0; i < all_poses.size(); ++i) {
                const auto single = fixed.forward_kinematics(q, fixed.link_id_at(i));
                for (int k = 0; k < 3; ++k) CHECK(std::abs(single.translation[k] - all_poses[i].translation[k]) < 1e-12);
                for (int k = 0; k < 4; ++k) CHECK(std::abs(single.rotation_xyzw[k] - all_poses[i].rotation_xyzw[k]) < 1e-12);
            }
            std::vector<double> wrong_output(1, 123.0);
            bool rejected = false;
            try { fixed.mass_matrix_into(q, wrong_output); }
            catch (const dynibo::Error& e) { rejected = e.status() == DYNIBO_STATUS_INVALID_ARGUMENT; }
            CHECK(rejected && wrong_output[0] == 123.0);
        }
        DyniboPose shift = dynibo::identity_pose();
        shift.translation[0] = 0.2;
        fixed.set_base_frame(shift);
        CHECK(std::abs(fixed.forward_kinematics(q, target).translation[0] - pose.translation[0] - 0.2) < 1e-12);

        const auto default_gravity = fixed.gravity_vector();
        CHECK(std::abs(default_gravity[2] + 9.80665) < 1e-12);
        fixed.set_gravity({0.0, 0.0, 0.0});
        for (double v : fixed.gravity(q)) CHECK(v == 0.0);
        fixed.set_gravity(default_gravity);

        const std::vector<double> short_q{0.0, 0.0, 0.0};
        bool invalid_length = false;
        try { static_cast<void>(fixed.jacobian(short_q, target)); } catch (const dynibo::Error& error) { invalid_length = error.status() == DYNIBO_STATUS_INVALID_ARGUMENT; }
        CHECK(invalid_length);

        dynibo::FloatingRobot floating(argv[1]);
        const dynibo::LinkId floating_target = floating.link_id("test_link_4");
        CHECK(floating_target == floating.link_id_at(floating_target.index()));
        CHECK(floating_target != target);
        bool foreign_rejected = false;
        try { static_cast<void>(fixed.forward_kinematics(q, floating_target)); }
        catch (const dynibo::Error& e) { foreign_rejected = e.status() == DYNIBO_STATUS_INVALID_ARGUMENT; }
        CHECK(foreign_rejected);
        foreign_rejected = false;
        try { static_cast<void>(fixed.make_load(floating_target)); }
        catch (const dynibo::Error& e) { foreign_rejected = e.status() == DYNIBO_STATUS_INVALID_ARGUMENT; }
        CHECK(foreign_rejected);
        dynibo::Robot other_fixed(argv[1]);
        foreign_rejected = false;
        try { static_cast<void>(other_fixed.jacobian(q, target)); }
        catch (const dynibo::Error& e) { foreign_rejected = e.status() == DYNIBO_STATUS_INVALID_ARGUMENT; }
        CHECK(foreign_rejected);
        bool oob_link_rejected = false;
        try { static_cast<void>(fixed.link_id_at(fixed.link_count())); }
        catch (const dynibo::Error& e) { oob_link_rejected = e.status() == DYNIBO_STATUS_INVALID_ARGUMENT; }
        CHECK(oob_link_rejected);
        dynibo::BaseState base;
        base.velocity.angular[0] = 0.1;
        base.acceleration.linear[1] = -0.2;
        CHECK(check_identification(fixed, q, qd, qdd) == 0);
        CHECK(check_identification(floating, q, qd, qdd, base) == 0);
        {
            auto params = fixed.parameters();
            foreign_rejected = false;
            try { params.set_joint_axis(floating.joint_id_at(0), {1,0,0}); }
            catch (const dynibo::Error& e) { foreign_rejected = e.status() == DYNIBO_STATUS_INVALID_ARGUMENT; }
            CHECK(foreign_rejected);
            auto r = dynibo::Robot::from_urdf_str(
                R"(<robot name="fixed"><link name="a"/><link name="b"/><joint name="mount" type="fixed"><parent link="a"/><child link="b"/></joint></robot>)");
            CHECK(r.model_joint_count() == 1 && r.joint_count() == 0);
            const auto mount = r.joint_id("mount");
            CHECK(!r.joint_info(mount).dof_index && !r.parameters().joint_axis(mount));
            CHECK(r.inverse_dynamics_regressor({}, {}, {}).empty());

            auto root = dynibo::FloatingRobot::from_urdf_str(
                R"(<robot name="body"><link name="base"><inertial><mass value="1"/>)"
                R"(<inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>)"
                R"(</inertial></link></robot>)");
            CHECK(root.joint_count() == 0 && root.generalized_count() == 6);
            CHECK(root.inverse_dynamics_regressor(base, {}, {}, {}).size() == 60);
        }
        CHECK(floating.generalized_count() == floating.joint_count() + 6);
        foreign_rejected = false;
        try { static_cast<void>(floating.forward_kinematics(base, q, target)); }
        catch (const dynibo::Error& e) { foreign_rejected = e.status() == DYNIBO_STATUS_INVALID_ARGUMENT; }
        CHECK(foreign_rejected);
        const auto floating_pose = floating.forward_kinematics(base, q, floating_target);
        CHECK(floating.jacobian(base, q, floating_target).size() == 6 * floating.generalized_count());
        CHECK(floating.jacobian_derivative(base, q, qd, floating_target).size() == 6 * floating.generalized_count());
        CHECK(floating.mass_matrix(base, q).size() == floating.generalized_count() * floating.generalized_count());
        CHECK(floating.velocity_product_forces(base, q, qd).size() == floating.generalized_count());
        CHECK(floating.forward_velocity_kinematics(base, q, qd, floating_target).angular[0] == floating.forward_velocity_kinematics(base, q, qd, floating_target).angular[0]);
        CHECK(floating.forward_acceleration_kinematics(base, q, qd, qdd, floating_target).linear[0] == floating.forward_acceleration_kinematics(base, q, qd, qdd, floating_target).linear[0]);
        const DyniboLoad floating_load = floating.make_load(floating_target, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0});
        const std::vector<DyniboLoad> floating_loads{floating_load};
        CHECK(floating.gravity(base, q, floating_loads).size() == floating.generalized_count());
        const auto floating_forces = floating.inverse_dynamics(base, q, qd, qdd, floating_loads);
        CHECK(floating_forces.size() == floating.generalized_count());
        CHECK(floating.forward_dynamics(base, q, qd, floating_forces, floating_loads).size() == floating.generalized_count());

        {
            const auto expected_jacobian = floating.jacobian(base, q, floating_target);
            std::vector<double> out_jacobian(expected_jacobian.size());
            const auto expected_jacobian_derivative = floating.jacobian_derivative(base, q, qd, floating_target);
            std::vector<double> out_jacobian_derivative(expected_jacobian_derivative.size());
            const auto expected_mass_matrix = floating.mass_matrix(base, q);
            std::vector<double> out_mass_matrix(expected_mass_matrix.size());
            const auto expected_velocity_product_forces = floating.velocity_product_forces(base, q, qd);
            std::vector<double> out_velocity_product_forces(expected_velocity_product_forces.size());
            const auto expected_gravity = floating.gravity(base, q, floating_loads);
            std::vector<double> out_gravity(expected_gravity.size());
            const auto expected_inverse_dynamics = floating.inverse_dynamics(base, q, qd, qdd, floating_loads);
            std::vector<double> out_inverse_dynamics(expected_inverse_dynamics.size());
            const auto expected_forward_dynamics = floating.forward_dynamics(base, q, qd, floating_forces, floating_loads);
            std::vector<double> out_forward_dynamics(expected_forward_dynamics.size());
            std::vector<DyniboPose> all_poses(floating.link_count());
            new_calls = 0;
            count_new = true;
            for (int repeat = 0; repeat < 20; ++repeat) {
                floating.jacobian_into(base, q, floating_target, out_jacobian);
                floating.jacobian_derivative_into(base, q, qd, floating_target, out_jacobian_derivative);
                floating.mass_matrix_into(base, q, out_mass_matrix);
                floating.velocity_product_forces_into(base, q, qd, out_velocity_product_forces);
                floating.gravity_into(base, q, out_gravity, floating_loads);
                floating.inverse_dynamics_into(base, q, qd, qdd, out_inverse_dynamics, floating_loads);
                floating.forward_dynamics_into(base, q, qd, floating_forces, out_forward_dynamics, floating_loads);
                floating.forward_kinematics_all_into(base, q, all_poses);
            }
            count_new = false;
            CHECK(new_calls == 0);
            CHECK(out_jacobian == expected_jacobian);
            CHECK(out_jacobian_derivative == expected_jacobian_derivative);
            CHECK(out_mass_matrix == expected_mass_matrix);
            CHECK(out_velocity_product_forces == expected_velocity_product_forces);
            CHECK(out_gravity == expected_gravity);
            CHECK(out_inverse_dynamics == expected_inverse_dynamics);
            CHECK(out_forward_dynamics == expected_forward_dynamics);
            for (std::size_t i = 0; i < all_poses.size(); ++i) {
                const auto single = floating.forward_kinematics(base, q, floating.link_id_at(i));
                for (int k = 0; k < 3; ++k) CHECK(std::abs(single.translation[k] - all_poses[i].translation[k]) < 1e-12);
                for (int k = 0; k < 4; ++k) CHECK(std::abs(single.rotation_xyzw[k] - all_poses[i].rotation_xyzw[k]) < 1e-12);
            }
            std::vector<double> wrong_output(1, 123.0);
            bool rejected = false;
            try { floating.mass_matrix_into(base, q, wrong_output); }
            catch (const dynibo::Error& e) { rejected = e.status() == DYNIBO_STATUS_INVALID_ARGUMENT; }
            CHECK(rejected && wrong_output[0] == 123.0);
        }
        dynibo::BaseState moved_base = base;
        moved_base.frame.translation[0] = 0.3;
        static_cast<void>(floating.forward_kinematics(moved_base, q, floating_target));
        CHECK(floating.forward_kinematics(base, q, floating_target).translation[0] == floating_pose.translation[0]);
        invalid_length = false;
        try { static_cast<void>(floating.mass_matrix(base, short_q)); } catch (const dynibo::Error& error) { invalid_length = error.status() == DYNIBO_STATUS_INVALID_ARGUMENT; }
        CHECK(invalid_length);

        const auto fixed_joint = fixed.joint_id_at(0);
        const auto floating_joint = floating.joint_id_at(0);
        dynibo::Robot moved_fixed(std::move(fixed));
        dynibo::Robot assigned_fixed(argv[1]);
        assigned_fixed = std::move(moved_fixed);
        CHECK(assigned_fixed.joint_count() == q.size());
        static_cast<void>(assigned_fixed.forward_kinematics(q, target));
        dynibo::FloatingRobot moved_floating(std::move(floating));
        dynibo::FloatingRobot assigned_floating(argv[1]);
        assigned_floating = std::move(moved_floating);
        CHECK(assigned_floating.generalized_count() == q.size() + 6);
        CHECK(assigned_fixed.joint_info(fixed_joint).dof_index == 0);
        CHECK(assigned_floating.joint_info(floating_joint).dof_index == 0);
        const auto rejects_joint = [](const auto &robot, dynibo::JointId id) {
            try { static_cast<void>(robot.joint_info(id)); }
            catch (const dynibo::Error &e) { return e.status() == DYNIBO_STATUS_INVALID_ARGUMENT; }
            return false;
        };
        CHECK(rejects_joint(fixed, fixed_joint));
        CHECK(rejects_joint(floating, floating_joint));
        CHECK(rejects_joint(assigned_fixed, floating_joint));
        CHECK(rejects_joint(assigned_floating, fixed_joint));
        static_cast<void>(assigned_floating.forward_kinematics(base, q, floating_target));

        // LinkIds from a destroyed robot must remain rejected even if a new robot reuses memory.
        dynibo::LinkId stale_id = assigned_fixed.link_id("test_link_4");
        {
            dynibo::Robot temp(argv[1]);
            stale_id = temp.link_id("test_link_4");
        }
        for (int attempt = 0; attempt < 8; ++attempt) {
            dynibo::Robot fresh(argv[1]);
            bool stale_rejected = false;
            try { static_cast<void>(fresh.forward_kinematics(q, stale_id)); }
            catch (const dynibo::Error& e) { stale_rejected = e.status() == DYNIBO_STATUS_INVALID_ARGUMENT; }
            CHECK(stale_rejected);
        }
    } catch (const dynibo::Error& error) {
        std::fprintf(stderr, "dynibo error: %s\n", error.what());
        return 1;
    }
    return 0;
}
