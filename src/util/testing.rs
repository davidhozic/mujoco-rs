//! Helpers for the generated sanitizer probes, and fixtures for the in-crate tests.

use std::hint::black_box;

use crate::wrappers::mj_primitive::MjtNum;

/// A 1x1 RGB PNG image.
pub(crate) const PNG_1X1: &[u8] = &[
    0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A, 0x00, 0x00, 0x00, 0x0D,
    0x49, 0x48, 0x44, 0x52, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01,
    0x08, 0x02, 0x00, 0x00, 0x00, 0x90, 0x77, 0x53, 0xDE, 0x00, 0x00, 0x00,
    0x0C, 0x49, 0x44, 0x41, 0x54, 0x78, 0x9C, 0x63, 0x60, 0x60, 0x60, 0x00,
    0x00, 0x00, 0x04, 0x00, 0x01, 0xF6, 0x17, 0x38, 0x55, 0x00, 0x00, 0x00,
    0x00, 0x49, 0x45, 0x4E, 0x44, 0xAE, 0x42, 0x60, 0x82,
];

/// A model with a plastic cable flex, a multi-cell trilinear flex, a trilinear shell flex, a mesh
/// with a convex hull table and a capstan tendon.
pub(crate) const DEFORMABLE_MODEL: &str = "<mujoco>
  <option integrator='discrete' solver='Newton'/>
  <asset>
    <mesh name='prism' vertex='.05 0 0 .025 .04 0 -.025 .04 0 -.05 0 0 -.025 -.04 0 .025 -.04 0
                               .05 0 .1 .025 .04 .1 -.025 .04 .1 -.05 0 .1 -.025 -.04 .1 .025 -.04 .1'/>
  </asset>
  <worldbody>
    <geom type='plane' size='1 1 .1'/>
    <geom name='post' type='cylinder' size='.1 .5' pos='0 2 2' euler='90 0 0'/>
    <site name='anchor' pos='-.1 2 1'/><site name='over' pos='0 2 2.5'/>
    <body pos='.1 2 1'>
      <joint type='slide' axis='0 0 1'/><geom size='.05' mass='1'/><site name='tip'/>
    </body>
    <body pos='-.6 0 .1'><freejoint/><geom type='mesh' mesh='prism'/></body>
    <flexcomp name='cable' type='grid' dim='1' count='6 1 1' spacing='.05 .05 .05' radius='.01'
              pos='0 0 .009' mass='.1'>
      <contact ipc='true' selfcollide='none'/><elasticity young='1e5' yield='.01'/>
    </flexcomp>
    <flexcomp name='block' type='grid' dim='3' dof='trilinear' count='4 4 4' cellcount='2 2 2'
              spacing='.05 .05 .05' radius='.01' pos='.6 0 .08' mass='1'>
      <contact selfcollide='none'/><elasticity young='1e4' poisson='.2' damping='.01'/>
    </flexcomp>
    <flexcomp name='shell' type='box' dim='2' dof='trilinear' count='5 5 5' cellcount='2 2 2'
              spacing='.05 .05 .05' radius='.01' pos='1.2 0 .11' mass='1'>
      <contact selfcollide='none'/>
      <elasticity young='1e4' poisson='.2' thickness='.01' elastic2d='both'/>
    </flexcomp>
  </worldbody>
  <tendon>
    <spatial stiffness='1'>
      <site site='anchor'/><geom geom='post' sidesite='over' capstan='.3'/><site site='tip'/>
    </spatial>
  </tendon>
</mujoco>";

/// Reads the first and last element of `slice`.
pub(crate) fn touch_slice_ends<T: Clone>(slice: &[T]) {
    let (Some(first), Some(last)) = (slice.first(), slice.last()) else {
        return;
    };
    black_box(first.clone());
    black_box(last.clone());
}

/// Rewrites the first and last element of `slice` with the value it read.
///
/// The counterpart of [`touch_slice_ends`] for the write path. Each write restores the value it
/// read, so no field changes and every C-side invariant holds.
pub(crate) fn touch_slice_ends_mut<T: Clone>(slice: &mut [T]) {
    if slice.is_empty() {
        return;
    }
    let last = slice.len() - 1;
    for index in [0, last] {
        slice[index] = black_box(slice[index].clone());
    }
}

/// Asserts that two slices have the same length and that their elements differ by at most `epsilon`.
#[track_caller]
pub(crate) fn assert_slice_relative_eq(actual: &[MjtNum], expected: &[MjtNum], epsilon: MjtNum) {
    assert_eq!(actual.len(), expected.len(), "the slices have different lengths");
    for (i, (a, b)) in actual.iter().zip(expected).enumerate() {
        assert!((a - b).abs() <= epsilon, "index {i}: left={a:?} right={b:?} eps={epsilon:?}");
    }
}

/// Returns the file name `name`, with ID of the test process included.
pub(crate) fn unique_path(name: &str) -> String {
    format!("__TMP_{}_{name}", std::process::id())
}
