//! This example shows how to draw custom geoms to [`Renderer`].
use std::fs;

use mujoco_rs::wrappers::mj_visualization::{MjtMouse, MjvCamera, MjvGeom};
use mujoco_rs::wrappers::mj_rendering::MjtFontScale;
use mujoco_rs::wrappers::mj_model::MjtGeom;
use mujoco_rs::renderer::Renderer;
use mujoco_rs::prelude::*;

use env_logger::Env;


const EXAMPLE_MODEL: &str = stringify!(
<mujoco>
    <!--  OpenGL buffer size  -->
    <visual>
    <global offwidth="1920" offheight="1080"/>
    </visual>

    <worldbody>
        <light ambient="0.2 0.2 0.2"/>
        <body name="ball">
            <geom name="green_sphere" size=".1" rgba="0 1 0 1" mass="1"/>
            <joint name="ball" type="free"/>
            <site name="touch" size=".1 .1 .1" pos="0 0 0" rgba="0 0 0 0.0" type="box"/>
        </body>

        <body pos="2 0 2">
            <geom type="box" size="1 1 1" rgba="0 1 1 1"/>
            <joint name="box" type="free"/>
        </body>

        <geom name="floor" type="plane" size="10 10 1" euler="20 0 0"/>
    </worldbody>

    <sensor>
        <touch name="touch" site="touch"/>
    </sensor>
</mujoco>
);

const OUTPUT_DIRECTORY: &str = "./output_renderer/";
const SAVE_FREQUENCY: u32 = 50;


fn main() {
    env_logger::Builder::from_env(Env::default().default_filter_or("info,mujoco::=off")).init();
    // (Optional) The hook sends MuJoCo's messages to the `log` crate, instead of the console.
    // SAFETY: no other thread uses MuJoCo yet.
    unsafe { install_logging_hook() };

    /* Create the output directory for saving png files */
    fs::create_dir_all(OUTPUT_DIRECTORY).unwrap();

    /* Model and data */
    let model = MjModel::from_xml_string(EXAMPLE_MODEL).unwrap();
    let mut data = MjData::new(&model);  // or model.make_data()

    /* Renderer for rendering at 1920x1080 px (width x height) */
    let mut renderer = Renderer::builder()
        .width(0).height(0)  // set to width(0) and height(0) to set automatically based on <global offwidth="1920" offheight="1080"/>
        .num_visual_user_geom(5)  // maximum number of visual-only geoms as result of the user
        .num_visual_internal_geom(0)  // maximum number of visual-only geoms not as result of the user
        .font_scale(MjtFontScale::mjFONTSCALE_100)  // scale of the font drawn by OpenGL
        .rgb(true)  // rgb rendering
        .depth(true)  // depth rendering
        .camera(MjvCamera::default())  // default free camera
        .build(&model).expect("failed to initialize the renderer");

    /* Make a camera that follows the ball */
    let ball_body_id = model.body("ball").unwrap().id;
    let mut camera = MjvCamera::new_tracking(ball_body_id);
    camera.move_(MjtMouse::mjMOUSE_ZOOM, &model, 0.0, -1.0);  // zoom-out a bit
    renderer.set_camera(camera);

    /* Obtain joint info */
    let ball_joint_info = data.joint("ball").unwrap();
    let box_joint_info = data.joint("box").unwrap();

    for i in 0..1000 {
        data.step();

        /* Save an image every SAVE_FREQUENCY step */
        if i % SAVE_FREQUENCY == 0 {
            /* Obtain coordinates of the ball and the box */
            let from = ball_joint_info.view(&data).qpos[..3].try_into().unwrap();
            let to = box_joint_info.view(&data).qpos[..3].try_into().unwrap();

            /* Draw a line between the ball and the box */
            let geoms = renderer.user_geoms_mut();
            geoms.clear();

            // Create a white line from a default geom.
            let mut geom = MjvGeom {
                type_: MjtGeom::mjGEOM_LINE as i32,
                rgba: [1.0, 1.0, 1.0, 1.0],
                ..Default::default()
            };

            // Adjust size, pos and mat to make the line connect the ball and the box.
            geom.connect(0.05, from, to);

            // Add into the user-scene list
            geoms.push(geom);

            // Sync, render and save.
            renderer.sync_data(&mut data).unwrap();
            renderer.render().unwrap();
            renderer.save_rgb(format!("{OUTPUT_DIRECTORY}/img_rgb{i}.png")).unwrap();
            renderer.save_depth(format!("{OUTPUT_DIRECTORY}/img_depth{i}.png"), true).unwrap();
        }
    }
}
