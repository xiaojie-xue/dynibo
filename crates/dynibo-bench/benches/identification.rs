//! Parameter updates and inverse dynamics regressors, separate from the control baseline.
#[allow(dead_code)]
mod support;

use criterion::{BatchSize, Criterion, criterion_group, criterion_main};
use std::hint::black_box;
use support::{BenchmarkRobot, Case, MODELS, Model};

fn identification(c: &mut Criterion) {
    let chain = Model {
        name: "chain40_fixed",
        path: "tests/data/test_arm_40.urdf",
        target: "test_link_40",
        floating: false,
        joints: 40,
    };
    for model in MODELS.into_iter().chain([chain]) {
        let mut case = Case::new(model);
        let mut group = c.benchmark_group(format!("{}/parameters", model.name));
        let template = match &case.robot {
            BenchmarkRobot::Fixed(r) => r.model(),
            BenchmarkRobot::Floating(r) => r.model(),
        };
        let nominal = template.parameters();
        let mut candidate = nominal.clone();
        let id = template.joint_id_at(0).unwrap();
        let mut pose = nominal.joint_origin(id).unwrap();
        pose.translation.vector.x += 0.001;
        let mut y = vec![0.; template.inertial_parameter_count() * case.g()];
        group.bench_function("snapshot", |b| b.iter(|| black_box(template.parameters())));
        group.bench_function("edit_origin", |b| {
            b.iter(|| {
                candidate.copy_from(black_box(&nominal)).unwrap();
                candidate.set_joint_origin(id, black_box(pose)).unwrap();
                black_box(&candidate);
            })
        });
        let link = template.joint_info(id).unwrap().child;
        let mut inertia = nominal.link_inertial(link).unwrap();
        inertia.mass += 0.01;
        group.bench_function("set_link_inertial", |b| {
            b.iter(|| {
                candidate
                    .set_link_inertial(link, black_box(inertia))
                    .unwrap();
                black_box(&candidate);
            })
        });
        let mut pi = vec![0.; template.inertial_parameter_count()];
        group.bench_function("export_model", |b| {
            b.iter(|| {
                template.inertial_parameters(black_box(&mut pi)).unwrap();
                black_box(&pi);
            })
        });
        group.bench_function("export_candidate", |b| {
            b.iter(|| {
                candidate.inertial_parameters(black_box(&mut pi)).unwrap();
                black_box(&pi);
            })
        });
        candidate.copy_from(&nominal).unwrap();
        candidate.set_joint_origin(id, pose).unwrap();
        let samples: Vec<_> = (0..1000)
            .map(|i| {
                case.q
                    .iter()
                    .map(|q| q + 0.01 * (i as f64).sin())
                    .collect::<Vec<_>>()
            })
            .collect();
        // Instantiate both base modes without dynamic dispatch in the timed loops.
        macro_rules! measure {
            ($robot:expr $(, $base:expr)?) => {{
                let robot = $robot;
                group.bench_function("detach", |b| {
                    b.iter_batched_ref(
                        || robot.fork(),
                        |r| r.update_parameters(black_box(&candidate)).unwrap(),
                        BatchSize::LargeInput,
                    )
                });
                robot.update_parameters(&candidate).unwrap();
                group.bench_function("in_place", |b| {
                    b.iter(|| {
                        robot.try_update_parameters_in_place(black_box(&candidate)).unwrap();
                        black_box(&robot);
                    })
                });
                group.bench_function("update_and_fk_1000", |b| {
                    b.iter(|| {
                        robot.try_update_parameters_in_place(black_box(&candidate)).unwrap();
                        for q in &samples {
                            black_box(robot.forward_kinematics($($base,)? q, case.target).unwrap());
                        }
                    })
                });
                group.finish();
                let mut group = c.benchmark_group(format!("{}/inverse_dynamics_regressor", model.name));
                group.bench_function("direct", |b| {
                    b.iter(|| {
                        robot.inverse_dynamics_regressor(
                            $(black_box($base),)? black_box(&case.q), black_box(&case.qd),
                            black_box(&case.qdd), black_box(&mut y),
                        ).unwrap();
                        black_box(&y);
                    })
                });
                let mut state = robot.state($(black_box($base),)? black_box(&case.q), black_box(&case.qd)).unwrap();
                group.bench_function("cached", |b| {
                    b.iter(|| {
                        state.inverse_dynamics_regressor(black_box(&case.qdd), black_box(&mut y)).unwrap();
                        black_box(&y);
                    })
                });
                group.finish();
            }};
        }
        match &mut case.robot {
            BenchmarkRobot::Fixed(r) => measure!(r),
            BenchmarkRobot::Floating(r) => measure!(r, &case.base),
        }
    }
}
criterion_group!(benches, identification);
criterion_main!(benches);
