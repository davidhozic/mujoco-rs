//! Tests for detecting holes in MuJoCo's safe code, using sanitizers.

#[cfg(sanitizer_probe)]
mod probe {
    use mujoco_rs::wrappers::mj_model::MjtStage;
    use mujoco_rs::prelude::*;

    const STEPS: usize = if cfg!(miri) { 1 } else { 20 };

    const OPTIONS: &[&str] = &[
        "solver='Newton' jacobian='dense'",
        "solver='CG' jacobian='sparse'",
        "solver='PGS' jacobian='sparse'",
        "solver='Newton' integrator='discrete'",
        "solver='PGS' jacobian='sparse' integrator='discrete'",
    ];

    type Data = MjData<Box<MjModel>>;

    type NameAndFn = (&'static str, fn(&mut Data));

    /// MuJoCo pipeline stages that update [`MjData`]'s fields.
    const BUILDERS: &[NameAndFn] = &[
        ("fwd_position", Data::fwd_position),
        ("inv_position", Data::inv_position),
        ("step1",        Data::step1),
        ("make_constraint", |data| {
            data.forward_kinematics();
            data.collision();
            data.make_constraint();
        }),
        ("island", |data| {
            data.forward_kinematics();
            data.collision();
            data.make_constraint();
            data.island();
        }),
        ("project_constraint", |data| {
            data.forward_kinematics();
            data.make_m();
            data.factor_m();
            data.collision();
            data.make_constraint();
            data.project_constraint();
        }),
    ];

    /// Workflows and MuJoCo's pipeline stages that use [`MjData`]'s fields updated in [`BUILDERS`]. 
    const CONSUMERS: &[NameAndFn] = &[
        ("fwd_velocity",         Data::fwd_velocity),
        ("reference_constraint", Data::reference_constraint),
        ("fwd_actuation",        Data::fwd_actuation),
        ("fwd_acceleration",     Data::fwd_acceleration),
        ("inv_constraint",       Data::inv_constraint),
        ("compare_fwd_inv",      Data::compare_fwd_inv),
        ("sensor_pos",           Data::sensor_pos),
        ("sensor_vel",           Data::sensor_vel),
        ("sensor_acc",           Data::sensor_acc),
        ("rne_post_constraint",  Data::rne_post_constraint),
        ("euler",                Data::euler),
        ("constraint_update",    |data| {
            let jar = vec![0.1; data.nefc() as usize];
            data.constraint_update(&jar, None).unwrap();
        }),
        ("contact_force",        |data| {
            for id in 0..data.ncon() as usize {
                // Iterate, otherwise MemorySanitizer won't report anything.
                if data.contact_force(id).iter().any(|force| force.is_nan()) {
                    println!("contact {id} has a NaN force");
                }
            }
        }),
    ];

    const SOLVER_CONSUMERS: &[NameAndFn] = &[
        ("fwd_constraint",   Data::fwd_constraint),
        ("forward_skip_pos", |data| data.forward_skip(MjtStage::mjSTAGE_POS, false)),
        ("forward_skip_vel", |data| data.forward_skip(MjtStage::mjSTAGE_VEL, false)),
        ("step2",            Data::step2),
    ];

    fn used_data(option: &str) -> Data {
        let model = MjModel::from_xml_string(&format!("<mujoco>
          <size memory='512K'/>
          <option {option}/>
          <worldbody>
            <geom type='plane' size='5 5 1'/>
            <body pos='0 0 .095'><freejoint/><geom size='.1'/><site name='ball'/></body>
            <body pos='1 0 1'>
              <joint name='a' axis='0 1 0' range='-1 1' ref='0' damping='.1' frictionloss='.1'/>
              <geom type='capsule' size='.03' fromto='0 0 0 .3 0 0'/><site name='arm'/>
            </body>
            <body pos='2 0 1'>
              <joint name='b' axis='0 1 0'/><geom type='capsule' size='.03' fromto='0 0 0 .3 0 0'/>
            </body>
            <body pos='0 3 3'><freejoint/><geom size='.1'/></body>
          </worldbody>
          <equality><joint joint1='a' joint2='b'/></equality>
          <actuator><position joint='a' kp='5'/></actuator>
          <sensor><accelerometer site='arm'/><touch site='ball'/><subtreelinvel body='world'/></sensor>
        </mujoco>")).unwrap();

        let mut data = MjData::new(Box::new(model));

        for _ in 0..STEPS {
            data.step();
        }

        assert!(data.ncon() > 0 && data.nefc() > 0, "the model must build constraints");
        data
    }

    /// Runs all the `builders`, with all the consumers being run after each builder.
    pub fn test_consumers_after_builders() {
        for option in OPTIONS {
            let used = used_data(option);
            for &(builder, build) in BUILDERS {
                // The wrappers reject a dual solver without projected constraints.
                let solver = ["fwd_position", "step1", "project_constraint"].contains(&builder);
                // A sanitizer fault ends the process. The last line and the stack trace then name the calls.
                println!("{option}: {builder}");
                for (_, consume) in CONSUMERS.iter().chain(SOLVER_CONSUMERS.iter().filter(|_| solver)) {
                    let mut data = used.clone();
                    build(&mut data);
                    data.probe_dynamic_arrays();
                    consume(&mut data);
                    data.probe_dynamic_arrays();
                }
            }
        }
    }
}

fn main() {
    #[cfg(miri)]
    mujoco_rs::miri::install_allocator();
    #[cfg(sanitizer_probe)]
    probe::test_consumers_after_builders();
    #[cfg(not(sanitizer_probe))]
    println!("skipped: needs RUSTFLAGS=\"--cfg sanitizer_probe\"");
}
