# Awesome Robot Descriptions [![Awesome](https://awesome.re/badge.svg)](https://awesome.re)

A curated list of awesome robot descriptions in URDF, Xacro or MJCF formats.

## Contents

- [Robot Descriptions](#robot-descriptions)
  - [Arms](#arms)
  - [Bipeds](#bipeds)
  - [Dual Arms](#dual-arms)
  - [Drones](#drones)
  - [Educational](#educational)
  - [End Effectors](#end-effectors)
  - [Humanoids](#humanoids)
  - [Mobile Manipulators](#mobile-manipulators)
  - [Quadrupeds](#quadrupeds)
  - [Wheeled](#wheeled)
- [Gallery](#gallery)
- [Related Awesome Lists](#related-awesome-lists)
- [Add a Description to the List](#add-a-description-to-the-list)

## Robot Descriptions

<!-- lint disable double-link -->
<!-- lint disable table-cell-padding -->
<!-- lint disable table-pipe-alignment -->

### Arms

| Name | Maker | Formats | License | Visuals | Inertias | Collisions |
|------|-------|---------|---------|---------|----------|------------|
| e.DO | Comau | [URDF](https://github.com/ianathompson/eDO_description) | [BSD-3-Clause](https://github.com/ianathompson/eDO_description/blob/17b3f92f834746106d6a4befaab8eeab3ac248e6/LICENSE) | ✔️ | ✔️ | ✔️ |
| FR3 | Franka Robotics | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/franka_fr3) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| FR3 v2 | Franka Robotics | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/franka_fr3_v2) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Gen2 | Kinova | [URDF](https://github.com/Gepetto/example-robot-data/tree/master/robots/kinova_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Gen3 Lite | Kinova | [URDF](https://github.com/Kinovarobotics/ros2_kortex/blob/main/kortex_description/robots/gen3_lite.urdf) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Gen3 | Kinova | [MJCF](https://github.com/mathieu-celerier/kinova_mj_description) | BSD-2-Clause | ✔️ | ✔️ | ✔️ |
| Gen3 | Kinova | [URDF](https://github.com/Kinovarobotics/ros_kortex/blob/noetic-devel/kortex_description/robots/gen3.urdf) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Gen3 | Kinova | [Xacro](https://github.com/Kinovarobotics/ros2_kortex/blob/main/kortex_description/robots/gen3.xacro) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| iiwa 14 | KUKA | [URDF](https://github.com/RobotLocomotion/models/tree/master/iiwa_description/urdf), [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/kuka_iiwa_14) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| iiwa 7 | KUKA | [URDF](https://github.com/facebookresearch/differentiable-robot-model/blob/main/diff_robot_data/kuka_iiwa/urdf) | MIT | ✔️ | ✔️ | ✔️ |
| Koch v1.1 | Alexander Koch | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/low_cost_robot_arm) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Koch v1.1 | Alexander Koch | [URDF](https://github.com/s1lent4gnt/koch-v1-1/blob/cc1a4eb9b27978b6bc3bb34f12fa5a7d229f1fde/simulation/follower.urdf) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Lite 6 | UFACTORY | [Xacro](https://github.com/xArm-Developer/xarm_ros2/blob/master/xarm_description/urdf/lite6/lite6.urdf.xacro), [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/ufactory_lite6) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Low-Cost Robot Arm | Alexander Koch | [URDF](https://github.com/tc-huang/low_cost_robot/tree/6c42a82763c2ff056832b87314324b88faf51b61/ros2_ws/src/low_cost_robot_description) | MIT | ✔️ | ✔️ | ✔️ |
| M-710iC | FANUC | [URDF](https://github.com/robot-descriptions/fanuc_m710ic_description), [Xacro](https://github.com/ros-industrial/fanuc/tree/melodic-devel/fanuc_m710ic_support) | BSD-3-Clause | ✔️ | ✖️ | ✔️ |
| Med 14 | KUKA | [Xacro](https://github.com/lbr-stack/lbr_fri_ros2_stack/tree/rolling/lbr_description/urdf/med14) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Med 7 | KUKA | [Xacro](https://github.com/lbr-stack/lbr_fri_ros2_stack/tree/rolling/lbr_description/urdf/med7) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Panda | Franka Robotics | [MJCF](https://github.com/deepmind/mujoco_menagerie/tree/main/franka_emika_panda) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Panda | Franka Robotics | [URDF](https://github.com/Gepetto/example-robot-data/tree/master/robots/panda_description), [Xacro](https://github.com/frankaemika/franka_ros/tree/develop/franka_description) | Apache-2.0 | ✔️ | ✖️ | ✔️ |
| PiPER | AgileX | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/agilex_piper), [URDF](https://github.com/agilexrobotics/Piper_ros/tree/ros-noetic-no-aloha/src/piper_description/urdf) | MIT | ✔️ | ✔️ | ✔️ |
| Poppy Ergo Jr | Poppy Project | [URDF](https://github.com/poppy-project/poppy_ergo_jr_description) | GPL-3.0 | ✔️ | ✔️ | ✔️ |
| Rizon4 | Flexiv Robotics | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/flexiv_rizon4) | [Apache-2.0](https://github.com/google-deepmind/mujoco_menagerie/blob/feadf76d42f8a2162426f7d226a3b539556b3bf5/flexiv_rizon4/LICENSE) | ✔️ | ✔️ | ✔️ |
| Rizon4 | Flexiv Robotics | [Xacro](https://github.com/flexivrobotics/flexiv_description/blob/humble/urdf/rizon.urdf.xacro) | [Apache-2.0](https://github.com/flexivrobotics/flexiv_description/blob/edb01274caf7eaf2ba722bbfdf2f23d717fee38e/LICENSE) | ✔️ | ✔️ | ✔️ |
| Sawyer | Rethink Robotics | [Xacro](https://github.com/RethinkRobotics/sawyer_robot/tree/master/sawyer_description), [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/rethink_robotics_sawyer) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| SO-ARM 100 | The Robot Studio | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/trs_so_arm100) | [Apache-2.0](https://github.com/google-deepmind/mujoco_menagerie/blob/a03e87bf13502b0b48ebbf2808928fd96ebf9cf3/trs_so_arm100/LICENSE) | ✔️ | ✔️ | ✔️ |
| SO-ARM 100 | The Robot Studio | [URDF](https://github.com/TheRobotStudio/SO-ARM100/blob/main/Simulation/SO100/so100.urdf) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| SO-ARM 101 | The Robot Studio | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/robotstudio_so101) | [Apache-2.0](https://github.com/google-deepmind/mujoco_menagerie/blob/a03e87bf13502b0b48ebbf2808928fd96ebf9cf3/robotstudio_so101/LICENSE) | ✔️ | ✔️ | ✔️ |
| SO-ARM 102 | Robonine | [URDF](https://github.com/roboninecom/SO-ARM-102/blob/a62866a6d65efa4be7fd421e318ce8e649ac806a/simulation/urdf/so_arm_102.urdf), [Xacro](https://github.com/roboninecom/SO-ARM-102/blob/a62866a6d65efa4be7fd421e318ce8e649ac806a/simulation/urdf/so_arm_102.xacro) | [CC-BY-4.0](https://github.com/roboninecom/SO-ARM-102/blob/a62866a6d65efa4be7fd421e318ce8e649ac806a/DOCS-LICENSE.txt) | ✔️ | ✔️ | ✔️ |
| UR10 | Universal Robots | [URDF](https://github.com/Gepetto/example-robot-data/blob/master/robots/ur_description/urdf/ur10_robot.urdf), [Xacro](https://github.com/ros-industrial/universal_robot/blob/kinetic-devel/ur_description/urdf/ur10.urdf.xacro) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| UR10e | Universal Robots | [MJCF](https://github.com/deepmind/mujoco_menagerie/tree/main/universal_robots_ur10e), [Xacro](https://github.com/ros-industrial/universal_robot/blob/kinetic-devel/ur_e_description/urdf/ur10e.urdf.xacro) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| UR3 | Universal Robots | [URDF](https://github.com/Gepetto/example-robot-data/blob/master/robots/ur_description/urdf/ur3_robot.urdf), [Xacro](https://github.com/ros-industrial/universal_robot/blob/kinetic-devel/ur_description/urdf/ur3.urdf.xacro) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| UR3e | Universal Robots | [Xacro](https://github.com/ros-industrial/universal_robot/blob/kinetic-devel/ur_e_description/urdf/ur3e.urdf.xacro) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| UR5 | Universal Robots | [URDF](https://github.com/Gepetto/example-robot-data/blob/master/robots/ur_description/urdf/ur5_robot.urdf), [Xacro](https://github.com/ros-industrial/universal_robot/blob/kinetic-devel/ur_description/urdf/ur5.urdf.xacro) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| UR5e | Universal Robots | [MJCF](https://github.com/deepmind/mujoco_menagerie/tree/main/universal_robots_ur5e), [Xacro](https://github.com/ros-industrial/universal_robot/blob/kinetic-devel/ur_e_description/urdf/ur5e.urdf.xacro) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| ViperX 300 | Trossen Robotics | [Xacro](https://github.com/Interbotix/interbotix_ros_manipulators/blob/main/interbotix_ros_xsarms/interbotix_xsarm_descriptions/urdf/vx300s.urdf.xacro), [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/trossen_vx300s) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| WidowX 250 | Trossen Robotics | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/trossen_wx250s) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| xArm5 | UFACTORY | [Xacro](https://github.com/xArm-Developer/xarm_ros2/blob/master/xarm_description/urdf/xarm5/xarm5.urdf.xacro) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| xArm6 | UFACTORY | [Xacro](https://github.com/xArm-Developer/xarm_ros2/blob/master/xarm_description/urdf/xarm6/xarm6.urdf.xacro) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| xArm7 | UFACTORY | [Xacro](https://github.com/xArm-Developer/xarm_ros2/blob/master/xarm_description/urdf/xarm7/xarm7.urdf.xacro), [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/ufactory_xarm7) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Z1 | UNITREE Robotics | [URDF](https://github.com/unitreerobotics/unitree_ros/blob/master/robots/z1_description/xacro/z1.urdf) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |


### Bipeds

| Name | Maker | Formats | License | Visuals | Inertias | Collisions |
|------|-------|---------|---------|---------|----------|------------|
| Bolt | ODRI | [URDF](https://github.com/Gepetto/example-robot-data/tree/master/robots/bolt_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| BD-X | Disney | [URDF](https://github.com/rimim/AWD/blob/main/awd/data/assets/go_bdx/go_bdx.urdf) [MJCF](https://github.com/rimim/AWD/blob/main/awd/data/assets/go_bdx/go_bdx.xml) | NVIDIA License | ✔️ | ✔️ | ✔️ |
| Cassie | Agility Robotics | [URDF](https://github.com/robot-descriptions/cassie_description), [MJCF](https://github.com/deepmind/mujoco_menagerie/tree/main/agility_cassie) | MIT | ✔️ | ✔️ | ✔️ |
| Cookie | Michael Mathieu | [URDF](https://codeberg.org/upkie/cookie_description) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| OP3 | Robotis | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/robotis_op3) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| PF_TRON1A | LimX Dynamics | [URDF](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/PF_TRON1A/urdf), [Xacro](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/PF_TRON1A/xacro), [MJCF](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/PF_TRON1A/xml) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| PF_TRON1B | LimX Dynamics | [URDF](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/PF_TRON1B/urdf), [Xacro](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/PF_TRON1B/xacro), [MJCF](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/PF_TRON1B/xml) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Rhea | Gabrael Levine | [URDF](https://github.com/G-Levine/rhea_description) | MIT | ✔️ | ✖️ | ✔️ |
| SF_TRON1A | LimX Dynamics | [URDF](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/SF_TRON1A/urdf), [Xacro](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/SF_TRON1A/xacro), [MJCF](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/SF_TRON1A/xml) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| SF_TRON1B | LimX Dynamics | [URDF](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/SF_TRON1B/urdf), [Xacro](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/SF_TRON1B/xacro), [MJCF](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/SF_TRON1B/xml) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| SF_TRON2A | LimX Dynamics | [URDF](https://github.com/limxdynamics/tron2-robot-description/tree/main/tron2a/SF_TRON2A/urdf), [Xacro](https://github.com/limxdynamics/tron2-robot-description/tree/main/tron2a/SF_TRON2A/xacro), [MJCF](https://github.com/limxdynamics/tron2-robot-description/tree/main/tron2a/SF_TRON2A/xml) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| SFYG_TRON2A | LimX Dynamics | [URDF](https://github.com/limxdynamics/tron2-robot-description/tree/main/tron2a/SFYG_TRON2A/urdf), [Xacro](https://github.com/limxdynamics/tron2-robot-description/tree/main/tron2a/SFYG_TRON2A/xacro), [MJCF](https://github.com/limxdynamics/tron2-robot-description/tree/main/tron2a/SFYG_TRON2A/xml) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Spryped | Benjamin Bokser | [URDF](https://github.com/bbokser/spryped/tree/master/spryped_urdf_rev06) | GPL-3.0 | ✔️ | ✔️ | ✔️ |
| Upkie | Stéphane Caron | [URDF](https://github.com/upkie/upkie_description) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| WF_TRON1A | LimX Dynamics | [URDF](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/WF_TRON1A/urdf), [Xacro](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/WF_TRON1A/xacro), [MJCF](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/WF_TRON1A/xml) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| WF_TRON1B | LimX Dynamics | [URDF](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/WF_TRON1B/urdf), [Xacro](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/WF_TRON1B/xacro), [MJCF](https://github.com/limxdynamics/tron1-robot-description/tree/master/pointfoot/WF_TRON1B/xml) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| WF_TRON2A | LimX Dynamics | [URDF](https://github.com/limxdynamics/tron2-robot-description/tree/main/tron2a/WF_TRON2A/urdf), [Xacro](https://github.com/limxdynamics/tron2-robot-description/tree/main/tron2a/WF_TRON2A/xacro), [MJCF](https://github.com/limxdynamics/tron2-robot-description/tree/main/tron2a/WF_TRON2A/xml) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| WFYG_TRON2A | LimX Dynamics | [URDF](https://github.com/limxdynamics/tron2-robot-description/tree/main/tron2a/WFYG_TRON2A/urdf), [Xacro](https://github.com/limxdynamics/tron2-robot-description/tree/main/tron2a/WFYG_TRON2A/xacro), [MJCF](https://github.com/limxdynamics/tron2-robot-description/tree/main/tron2a/WFYG_TRON2A/xml) | Apache-2.0 | ✔️ | ✔️ | ✔️ |

### Dual Arms

| Name | Maker | Formats | License | Visuals | Inertias | Collisions |
|------|-------|---------|---------|---------|----------|------------|
| Baxter | Rethink Robotics | [URDF](https://github.com/RethinkRobotics/baxter_common/blob/master/baxter_description/urdf/baxter.urdf), [Xacro](https://github.com/RethinkRobotics/baxter_common/blob/master/baxter_description/urdf/baxter.urdf.xacro) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| DACH_TRON2A | LimX Dynamics | [URDF](https://github.com/limxdynamics/tron2-robot-description/tree/main/tron2a/DACH_TRON2A/urdf), [Xacro](https://github.com/limxdynamics/tron2-robot-description/tree/main/tron2a/DACH_TRON2A/xacro), [MJCF](https://github.com/limxdynamics/tron2-robot-description/tree/main/tron2a/DACH_TRON2A/xml) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Dual iiwa 14 | KUKA | [URDF](https://github.com/RobotLocomotion/models/blob/master/iiwa_description/urdf/dual_iiwa14_polytope_collision.urdf), [Xacro](https://github.com/RobotLocomotion/models/blob/master/iiwa_description/urdf/dual_iiwa14_polytope_collision.urdf.xacro) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| NEXTAGE | Kawada Robotics | [URDF](https://github.com/tork-a/rtmros_nextage/tree/indigo-devel/nextage_description) | BSD | ✔️ | ✔️ | ✔️ |
| Poppy Torso | Pollen Robotics | [URDF](https://github.com/poppy-project/poppy_torso_description) | GPL-3.0 | ✔️ | ✔️ | ✔️ |
| Sciurus17 | RT Corporation | [Xacro](https://github.com/rt-net/sciurus17_description) | ✖️ | ✔️ | ✔️ | ✔️ |
| YuMi | ABB | [URDF](https://github.com/OrebroUniversity/yumi/tree/master/yumi_description) | BSD-2-Clause | ✔️ | ✔️ | ✔️ |

### Drones

| Name | Maker | Formats | License | Visuals | Inertias | Collisions |
|------|-------|---------|---------|---------|----------|------------|
| Crazyflie 1.0 | Bitcraze | [Xacro](https://github.com/whoenig/crazyflie_ros/tree/master/crazyflie_description) | MIT | ✔️ | ✔️ | ✖️ |
| Crazyflie 2.0 | Bitcraze | [URDF](https://github.com/utiasDSL/gym-pybullet-drones/tree/master/gym_pybullet_drones/assets), [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/bitcraze_crazyflie_2) | MIT | ✔️ | ✔️ | ✔️ |
| X2 | Skydio | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/skydio_x2), [URDF](https://github.com/lvjonok/skydio_x2_description/blob/master/urdf/skydio_x2.urdf) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Ingenuity | NASA JPL | [URDF](https://github.com/david-dorf/perseverance-ingenuity-urdfs/tree/main/ingenuity) | Apache-2.0 | ✔️ | ✔️ | ✔️ |

### Educational

| Name | Formats | License | Visuals | Inertias | Collisions |
|------|---------|---------|---------|----------|------------|
| Double Pendulum | [URDF](https://github.com/Gepetto/example-robot-data/tree/master/robots/double_pendulum_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Dynamixel 2R arm | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/dynamixel_2r) | MIT | ✔️ | ✔️ | ✔️ |
| FingerEdu | [URDF](https://github.com/Gepetto/example-robot-data/tree/master/robots/finger_edu_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| MuJoCo Humanoid | [MJCF](https://github.com/google-deepmind/mujoco/tree/main/model/humanoid) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Simple Humanoid | [URDF](https://github.com/laas/simple_humanoid_description) | BSD-2-Clause | ✔️ | ✔️ | ✖️ |
| TriFingerEdu | [URDF](https://github.com/facebookresearch/differentiable-robot-model/tree/main/diff_robot_data/trifinger_edu_description) | MIT | ✔️ | ✔️ | ✔️ |

### End Effectors

| Name | Maker | Formats | License | Visuals | Inertias | Collisions |
|------|-------|---------|---------|---------|----------|------------|
| Ability Hand | PSYONIC, Inc. | [MJCF](https://github.com/psyonicinc/ability-hand-api/tree/master/python/ah_simulators/mujoco_xml), [URDF](https://github.com/psyonicinc/ability-hand-api/tree/master/URDF) | [MIT](https://github.com/psyonicinc/ability-hand-api/blob/d82ca9db87fab43ac4cdd4b5144ea1080b51bab6/LICENSE) | ✔️ | ✔️ | ✔️ |
| Aero Hand | TetherIA | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/tetheria_aero_hand_open) | [Apache-2.0](https://github.com/google-deepmind/mujoco_menagerie/pull/213/commits/6d88dc56029eec7f92e530e1c16283a4b53166e8) | ✔️ | ✔️ | ✔️ |
| Aero Hand | TetherIA | [URDF](https://github.com/TetherIA/aero-hand-open/blob/0855379781311731c4ab555ee1b8f374ec7a118d/ros2/src/aero_hand_open_description/urdf/aero_hand_open_left.urdf) | [Apache-2.0](https://github.com/TetherIA/aero-hand-open/blob/0855379781311731c4ab555ee1b8f374ec7a118d/LICENSE.md) | ✔️ | ✔️ | ✔️ |
| Allegro Hand | Wonik Robotics | [URDF](https://github.com/RobotLocomotion/models/tree/master/allegro_hand_description/urdf), [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/wonik_allegro) | BSD | ✔️ | ✔️ | ✔️ |
| BarrettHand | Barrett Technology | [URDF](https://github.com/jhu-lcsr-attic/bhand_model/tree/master/robots) | BSD | ✖️ | ✔️ | ✔️ |
| Dagana Gripper | IIT - HHCM | [Xacro](https://github.com/ADVRHumanoids/iit-dagana-ros-pkg/blob/master/dagana_urdf/urdf/dagana_macro.urdf.xacro) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| DexHand | The Robot Studio | [URDF](https://github.com/iotdesignshop/dexhand_description/tree/main/urdf) | CC-BY-NC-SA | ✔️ | ✔️ | ✔️ |
| IIT SoftFoot | IIT | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/iit_softfoot) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| LEAP Hand v1 | Carnegie Mellon University | [URDF](https://github.com/leap-hand/LEAP_Hand_Sim/blob/150bc3d4b61fd6619193ba5a8ef209f3609ced89/assets/leap_hand/robot.urdf) | MIT | ✔️ | ✔️ | ✔️ |
| Robotiq 2F-85 | Robotiq | [MJCF](https://github.com/deepmind/mujoco_menagerie/tree/main/robotiq_2f85), [URDF](https://github.com/a-price/robotiq_arg85_description), [Xacro](https://github.com/ros-industrial/robotiq/tree/kinetic-devel/robotiq_2f_85_gripper_visualization) | BSD-2-Clause | ✔️ | ✔️ | ✔️ |
| SCHUNK EGP | SCHUNK | [Xacro](https://github.com/SCHUNK-SE-Co-KG/schunk_description/blob/f88f51309a1d3879a90fe2623bc153c0af835675/egp_description/urdf/egp.xacro) | GPL-3.0 | ✔️ | ✔️ | ✔️ |
| SCHUNK EGU 50 | SCHUNK | [Xacro](https://github.com/SCHUNK-SE-Co-KG/schunk_description/blob/f88f51309a1d3879a90fe2623bc153c0af835675/egu_description/urdf/egu_50.xacro) | GPL-3.0 | ✔️ | ✔️ | ✔️ |
| SCHUNK PZN-plus | SCHUNK | [Xacro](https://github.com/SCHUNK-SE-Co-KG/schunk_description/blob/f88f51309a1d3879a90fe2623bc153c0af835675/pzn_plus_description/urdf/pzn_plus.xacro) | GPL-3.0 | ✔️ | ✔️ | ✔️ |
| SCHUNK PZV 64 | SCHUNK | [Xacro](https://github.com/SCHUNK-SE-Co-KG/schunk_description/blob/f88f51309a1d3879a90fe2623bc153c0af835675/pzv_64_description/urdf/pzv_64.xacro) | GPL-3.0 | ✔️ | ✔️ | ✔️ |
| SCHUNK SVH Hand | SCHUNK | [Xacro](https://github.com/SCHUNK-SE-Co-KG/schunk_svh_ros_driver/blob/e35bebf9e2137a11f2677e6e0f54f66a03348afb/schunk_svh_description/urdf/svh.urdf.xacro) | GPL-3.0 | ✔️ | ✔️ | ✔️ |
| SCHUNK WSG 50 | SCHUNK | [SDF](https://github.com/RobotLocomotion/models/tree/master/wsg_50_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Shadow DEX-EE | The Shadow Robot Company | [MJCF](https://github.com/deepmind/mujoco_menagerie/tree/main/shadow_dexee) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Shadow Hand E3M5 | The Shadow Robot Company | [MJCF](https://github.com/deepmind/mujoco_menagerie/tree/main/shadow_hand) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| SO-ARM100/101 Parallel Gripper | Robonine | [Xacro](https://github.com/roboninecom/SO-ARM100-101-Parallel-Gripper/tree/main/simulation/so_arm_101_description/urdf) | [GPL-3.0](https://github.com/roboninecom/SO-ARM100-101-Parallel-Gripper/blob/main/LICENSE) | ✔️ | ✔️ | ✔️ |
| UMI Gripper | UMI project | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/umi_gripper) | MIT | ✔️ | ✔️ | ✔️ |

### Humanoids

| Name | Maker | Formats | License | Visuals | Inertias | Collisions |
|------|-------|---------|---------|---------|----------|------------|
| Adam Lite | PNDbotics | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/pndbotics_adam_lite) | MIT | ✔️ | ✔️ | ✔️ |
| AgiBot X1 | AgibotTech | [MJCF](https://github.com/AgibotTech/agibot_x1_train/tree/main/resources/robots/x1/mjcf), [URDF](https://github.com/AgibotTech/agibot_x1_train/tree/main/resources/robots/x1/urdf) | ✖️  | ✔️ | ✔️ | ✖️ |
| Apollo | Apptronik | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/apptronik_apollo) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Atlas DRC (v3) | Boston Dynamics | [URDF](https://github.com/RobotLocomotion/models/blob/master/atlas/atlas_convex_hull.urdf) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Atlas v4 | Boston Dynamics | [URDF](https://github.com/openai/roboschool/tree/1.0.49/roboschool/models_robot/atlas_description) | MIT | ✔️ | ✔️ | ✔️ |
| Berkeley Humanoid | Hybrid Robotics | [URDF](https://github.com/HybridRobotics/berkeley_humanoid_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Booster T1 | Booster Robotics | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/booster_t1) | Apache-2.0 | ✔️ | ✔️ | ✔️ | 
| Booster T1 | Booster Robotics | [URDF](https://github.com/BoosterRobotics/booster_gym/tree/main/resources/T1) | Apache-2.0 | ✔️ | ✔️ | ✔️ | 
| Digit | Agility Robotics | [URDF](https://github.com/adubredu/DigitRobot.jl) | ✖️ | ✔️ | ✔️ | ✔️ |
| Draco3 | Apptronik | [URDF](https://github.com/shbang91/draco3_description) | BSD-2-Clause | ✔️ | ✔️ | ✔️ |
| Elf2 | BXI Robotics | [MJCF](https://github.com/bxirobotics/robot_models/tree/main/elf2_dof25/xml), [URDF](https://github.com/bxirobotics/robot_models/tree/main/elf2_dof25/urdf) | Apache-2.0   | ✔️ | ✔️ | ✔️ |
| ergoCub | IIT | [URDF](https://github.com/icub-tech-iit/ergocub-software/tree/master/urdf/ergoCub) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| G1 | UNITREE Robotics | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/unitree_g1), [URDF](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/g1_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| GENE.01 | Generative Bionics | [URDF](https://github.com/gbionics/gb-robot-models/blob/ae990f38968c2ae29caee88851f9153168630b8f/share/gb_robot_models/robots/gene01_0/model.urdf) | [CC-BY-NC-4.0 ✖️](https://github.com/gbionics/gb-robot-models/blob/ae990f38968c2ae29caee88851f9153168630b8f/LICENSE) | ✔️ | ✔️ | ✔️ |
| GR-1 | Fourier | [URDF](https://github.com/FFTAI/Wiki-GRx-Models/tree/master/GRX/GR1) | [GPL-3.0](https://github.com/FFTAI/Wiki-GRx-Models/blob/351245ac8fa4bf6f4b0c41556e1e6976a438bcef/LICENSE) | ✔️ | ✔️ | ✔️ |
| Gundam RX-78 | Bandai Namco Filmworks | [URDF](https://github.com/gundam-global-challenge/gundam_robot/tree/master/gundam_rx78_description) | ✖️  | ✔️ | ✔️ | ✔️ |
| H1 | UNITREE Robotics | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/unitree_h1), [URDF](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/h1_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| iCub | IIT | [URDF](https://github.com/robotology/icub-models/tree/master/iCub) | CC-BY-SA-4.0 | ✔️ | ✔️ | ✔️ |
| JAXON | JSK | [COLLADA](https://github.com/stephane-caron/openrave_models/tree/master/JAXON), [URDF](https://github.com/robot-descriptions/jaxon_description), [VRML](https://github.com/start-jsk/rtmros_choreonoid/tree/master/jvrc_models/JAXON_JVRC) | CC-BY-SA-4.0 | ✔️ | ✔️ | ✔️ |
| JVRC-1 | AIST | [MJCF](https://github.com/isri-aist/jvrc_mj_description/), [URDF](https://github.com/stephane-caron/jvrc_description) | BSD-2-Clause | ✔️ | ✔️ | ✔️ |
| Microban | Marc Duclusaud | [MJCF](https://github.com/Rhoban/microban/blob/main/src/model/mjcf/robot.xml) | GPL-3.0 | ✔️ | ✔️ | ✔️ |
| Microban | Marc Duclusaud | [URDF](https://github.com/Rhoban/microban/blob/main/src/model/urdf/robot.urdf) | GPL-3.0 | ✖️ | ✔️ | ✖️ |
| N1 | Fourier | [URDF](https://github.com/FFTAI/Wiki-GRx-Models/tree/FourierN1/N1) | [Apache-2.0](https://github.com/FFTAI/Wiki-GRx-Models/blob/f8e683f00d1d99deb882deb9dfce6030095b466a/LICENSE) | ✔️ | ✔️ | ✔️ |
| NAO | SoftBank Robotics | [URDF](https://github.com/ros-naoqi/nao_robot/tree/master/nao_description/urdf/naoV50_generated_urdf), [Xacro](https://github.com/ros-naoqi/nao_robot/tree/master/nao_description/) | BSD-3-Clause | [:heavy_minus_sign:](https://github.com/ros-naoqi/nao_meshes#readme) ([?](https://github.com/robot-descriptions/awesome-robot-descriptions/issues/7)) | ✔️ | ✔️ |
| Oli | LimX Dynamics | [URDF](https://github.com/limxdynamics/humanoid-description/blob/master/HU_D04_description/urdf/HU_D04_01.urdf), [MJCF](https://github.com/limxdynamics/humanoid-description/blob/master/HU_D04_description/xml/HU_D04_01.xml) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Robonaut 2 | NASA JSC Robotics | [URDF](https://github.com/gkjohnson/nasa-urdf-robots/tree/master/r2_description) | NASA-1.3 | ✔️ | ✔️ | ✔️ |
| Romeo | Aldebaran Robotics | [URDF](https://github.com/ros-aldebaran/romeo_robot/tree/master/romeo_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| SigmaBan | Rhoban | [URDF](https://github.com/Rhoban/sigmaban_urdf) | MIT | ✔️ | ✔️ | ✔️ |
| TALOS | PAL Robotics | [URDF](https://github.com/stack-of-tasks/talos-data), [Xacro](https://github.com/pal-robotics/talos_robot/tree/kinetic-devel/talos_description), [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/pal_talos) | LGPL-3.0, Apache-2.0 | ✔️ | ✔️ | ✔️ |
| ToddlerBot 2XC | Stanford University | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/toddlerbot_2xc) | MIT | ✔️ | ✔️ | ✔️ |
| ToddlerBot 2XC | Stanford University | [URDF](https://github.com/hshi74/toddlerbot/blob/main/toddlerbot/descriptions/toddlerbot_2xc/toddlerbot_2xc.urdf) | MIT | ✔️ | ✔️ | ✔️ |
| ToddlerBot 2XM | Stanford University | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/toddlerbot_2xm) | MIT | ✔️ | ✔️ | ✔️ |
| ToddlerBot 2XM | Stanford University | [URDF](https://github.com/hshi74/toddlerbot/blob/main/toddlerbot/descriptions/toddlerbot_2xm/toddlerbot_2xm.urdf) | MIT | ✔️ | ✔️ | ✔️ |
| Valkyrie | NASA JSC Robotics | [URDF](https://github.com/gkjohnson/nasa-urdf-robots/tree/master/val_description/model), [Xacro](https://gitlab.com/nasa-jsc-robotics/val_description) | NASA-1.3 | ✔️ | ✔️ | ✔️ |
| WALK-MAN | IIT | [Xacro](https://github.com/ADVRHumanoids/iit-walkman-ros-pkg/tree/master/walkman_urdf) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |

### Mobile Manipulators

| Name | Maker | Formats | License | Visuals | Inertias | Collisions |
|------|-------|---------|---------|---------|----------|------------|
| BamBot | Tim Qian | [URDF](https://github.com/timqian/bambot/blob/main/website/public/URDFs/bambot_v0.urdf) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Eve R3 | Halodi | [URDF](https://github.com/robot-descriptions/halodi-robot-models) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Fetch | Fetch Robotics | [URDF](https://github.com/openai/roboschool/tree/master/roboschool/models_robot/fetch_description) | MIT | ✔️ | ✔️ | ✔️ |
| Ginger | Paaila Technology | [URDF](https://github.com/Rayckey/GingerURDF) | BSD | ✔️ | ✔️ | ✔️ |
| Google Robot | Google | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/blob/main/google_robot/) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Pepper | SoftBank Robotics | [URDF](https://github.com/jrl-umi3218/pepper_description) | BSD-2-Clause | ✔️ | ✔️ | ✔️ |
| PR2 | Willow Garage | [URDF](https://github.com/ankurhanda/robot-assets/tree/master/urdfs/robots/pr2), [Xacro](https://github.com/PR2/pr2_common/blob/melodic-devel/pr2_description/urdf/common.xacro) | BSD | ✔️ | ✔️ | ✔️ |
| R1 |  Galaxea Dynamics  | [URDF](https://github.com/userguide-galaxea/URDF/blob/40f728d49ef3799721d5d566a07efbb70cae6b53/R1/urdf/r1_v2_1_0.urdf) | :heavy_minus_sign: | ✔️ | ✔️ | ✔️ |
| RB-KAIROS+ | Robotnik Automation | [Xacro](https://github.com/RobotnikAutomation/robotnik_description/blob/jazzy-devel/robots/rbkairos/rbkairos_plus.urdf.xacro) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| RB-ROBOUT+ | Robotnik Automation | [Xacro](https://github.com/RobotnikAutomation/robotnik_description/blob/jazzy-devel/robots/rbrobout/rbrobout_plus.urdf.xacro) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| RB-VOGUI+  | Robotnik Automation | [Xacro](https://github.com/RobotnikAutomation/robotnik_description/blob/jazzy-devel/robots/rbvogui/rbvogui_plus.urdf.xacro)   | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Reachy | Pollen Robotics | [URDF](https://github.com/aubrune/reachy_description) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| RBY1 | Rainbow Robotics  | [URDF](https://github.com/uynitsuj/rby1_description/blob/e4c07203aa0a0d1b6b3b39da105cb00a77e2bc72/models/rby1a/urdf/model.urdf) | [MIT](https://github.com/uynitsuj/rby1_description/blob/e4c07203aa0a0d1b6b3b39da105cb00a77e2bc72/LICENSE) | ✔️ | ✔️ | ✔️ |
| RBY1 | Rainbow Robotics  | [MJCF](https://github.com/uynitsuj/rby1_description/blob/e4c07203aa0a0d1b6b3b39da105cb00a77e2bc72/models/rby1a/mujoco/model.xml) | [MIT](https://github.com/uynitsuj/rby1_description/blob/e4c07203aa0a0d1b6b3b39da105cb00a77e2bc72/LICENSE) | ✔️ | ✔️ | ✔️ |
| Ridgeback | Clearpath Robotics | [Xacro](https://github.com/ridgeback/ridgeback_manipulation/tree/melodic-devel/ridgeback_manipulation_description) | BSD | ✔️ | ✔️ | ✔️ |
| Stretch 2 | Hello Robot | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/hello_robot_stretch) | Clear BSD | ✔️ | ✔️ | ✔️ |
| Stretch 3 | Hello Robot | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/hello_robot_stretch_3) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Stretch RE1 | Hello Robot | [URDF](https://github.com/robot-descriptions/stretch_description), [Xacro](https://github.com/hello-robot/stretch_ros/tree/master/stretch_description) | CC-BY-NC-SA-4.0 | ✔️ | ✔️ | ✔️ |
| TIAGo | PAL Robotics | [URDF](https://github.com/Gepetto/example-robot-data/tree/master/robots/tiago_description), [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/pal_tiago), [Xacro](https://github.com/pal-robotics/tiago_robot/blob/kinetic-devel/tiago_description/robots/tiago.urdf.xacro) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Perseverance | NASA JPL | [URDF](https://github.com/david-dorf/perseverance-ingenuity-urdfs/tree/main/perseverance) | Apache-2.0 | ✔️ | ✖️ | ✖️ |
| Tidybot | Stanford | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/stanford_tidybot) | MIT | ✔️ | ✔️ | ✔️ |

### Quadrupeds

| Name | Maker | Formats | License | Visuals | Inertias | Collisions |
|------|-------|---------|---------|---------|----------|------------|
| A1 | UNITREE Robotics | [MJCF](https://github.com/unitreerobotics/unitree_mujoco/tree/main/data/a1/xml), [URDF](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/a1_description) | MPL-2.0 | ✔️ | ✔️ | ✔️ |
| Aliengo | UNITREE Robotics | [MJCF](https://github.com/unitreerobotics/unitree_mujoco/tree/main/data/aliengo/xml), [URDF](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/aliengo_description) | MPL-2.0 | ✔️ | ✔️ | ✔️ |
| ANYmal B | ANYbotics | [MJCF](https://github.com/deepmind/mujoco_menagerie/tree/main/anybotics_anymal_b), [URDF](https://github.com/ANYbotics/anymal_b_simple_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| ANYmal C | ANYbotics | [MJCF](https://github.com/deepmind/mujoco_menagerie/tree/main/anybotics_anymal_c), [URDF](https://github.com/ANYbotics/anymal_c_simple_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| ANYmal D | ANYbotics | [URDF](https://github.com/ANYbotics/anymal_d_simple_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| B1 | UNITREE Robotics | [URDF](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/b1_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| B2 | UNITREE Robotics | [URDF](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/b2_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Barkour v0 | Google | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/blob/main/google_barkour_v0/barkour_v0.xml) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Barkour v0 | Google | [URDF](https://github.com/google-deepmind/mujoco_menagerie/blob/main/google_barkour_v0/barkour_v0.urdf) | Apache-2.0 | ✔️ | ✖️  | ✔️ |
| Barkour vb | Google | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/blob/main/google_barkour_vb/barkour_vb.xml), [URDF](https://github.com/google-deepmind/mujoco_menagerie/blob/main/google_barkour_vb/barkour_vb_rev_1_0_head_straight.urdf) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Go1 | UNITREE Robotics | [MJCF](https://github.com/unitreerobotics/unitree_mujoco/tree/main/data/go1/xml), [URDF](https://github.com/unitreerobotics/unitree_mujoco/tree/main/data/go1/urdf) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Go2 | UNITREE Robotics | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/unitree_go2), [URDF](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/go2_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| HyQ | IIT | [URDF](https://github.com/Gepetto/example-robot-data/tree/master/robots/hyq_description) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Laikago | UNITREE Robotics | [MJCF](https://github.com/unitreerobotics/unitree_mujoco/tree/main/data/laikago/xml), [URDF](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/laikago_description) | MPL-2.0 | ✔️ | ✔️ | ✔️ |
| Mini Cheetah | MIT | [URDF](https://github.com/Derek-TH-Wang/mini_cheetah_urdf) | BSD | ✔️ | ✔️ | ✔️ |
| Minitaur | Ghost Robotics | [URDF](https://github.com/bulletphysics/bullet3/blob/master/data/quadruped/minitaur.urdf) | BSD-2-Clause | ✔️ | ✔️ | ✔️ |
| Pupper v3 | Gabrael Levine | [URDF](https://github.com/G-Levine/pupper_v3_description) | MIT | ✔️ | ✔️ | ✔️ |
| RBQ-10 | Rainbow Robotics | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/rainbow_robotics_rbq10) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| Solo | ODRI | [URDF](https://github.com/Gepetto/example-robot-data/tree/master/robots/solo_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Spot | Boston Dynamics | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/boston_dynamics_spot) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Spot | Boston Dynamics | [Xacro](https://github.com/bdaiinstitute/spot_description) | MIT | ✔️ | ✔️ | ✔️ |

### Wheeled

| Name | Maker | Formats | License | Visuals | Inertias | Collisions |
|------|-------|---------|---------|---------|----------|------------|
| Boxer | Clearpath Robotics | [Xacro](https://github.com/boxer-cpr/boxer/tree/noetic-devel/boxer_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Dingo | Clearpath Robotics | [Xacro](https://github.com/dingo-cpr/dingo/tree/melodic-devel/dingo_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| DT-01 Pro | [HUILAN ROBOT](https://huilanrobotics.com/) | [URDF](https://github.com/huilanrobotics/huilan-urdf-models/blob/main/src/dt_01_pro_urdf/urdf/dt_01_pro_urdf.urdf) | [MIT](https://github.com/huilanrobotics/huilan-urdf-models/blob/356028a5ef4d1927ca403480afd12a0f0b9812ba/LICENSE) | ✔️ | ✔️ | ✔️ |
| HT-01 Mini | [HUILAN ROBOT](https://huilanrobotics.com/) | [URDF](https://github.com/huilanrobotics/huilan-urdf-models/blob/main/src/ht_01_mini_urdf/urdf/ht_01_mini_urdf.urdf) | [MIT](https://github.com/huilanrobotics/huilan-urdf-models/blob/356028a5ef4d1927ca403480afd12a0f0b9812ba/LICENSE) | ✔️ | ✔️ | ✔️ |
| Husky | Clearpath Robotics | [Xacro](https://github.com/husky/husky/tree/noetic-devel/husky_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Jackal | Clearpath Robotics | [Xacro](https://github.com/jackal/jackal/tree/noetic-devel/jackal_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| RB-ROBOUT | Robotnik Automation | [Xacro](https://github.com/RobotnikAutomation/robotnik_description/blob/jazzy-devel/robots/rbrobout/rbrobout.urdf.xacro) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| RB-KAIROS | Robotnik Automation | [Xacro](https://github.com/RobotnikAutomation/robotnik_description/blob/jazzy-devel/robots/rbkairos/rbkairos.urdf.xacro) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| RB-SUMMIT | Robotnik Automation | [Xacro](https://github.com/RobotnikAutomation/robotnik_description/blob/jazzy-devel/robots/rbsummit/rbsummit.urdf.xacro) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| RB-THERON | Robotnik Automation | [Xacro](https://github.com/RobotnikAutomation/robotnik_description/blob/jazzy-devel/robots/rbtheron/rbtheron.urdf.xacro) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| RB-VOGUI  | Robotnik Automation | [Xacro](https://github.com/RobotnikAutomation/robotnik_description/blob/jazzy-devel/robots/rbvogui/rbvogui.urdf.xacro)   | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| Ridgeback | Clearpath Robotics | [Xacro](https://github.com/ridgeback/ridgeback/tree/melodic-devel/ridgeback_description) | BSD-3-Clause | ✔️ | ✔️ | ✔️ |
| RSK omnidirectional | Robot Soccer Kit | [MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/main/robot_soccer_kit) | MIT | ✔️ | ✔️ | ✔️ |
| RSK omnidirectional | [Robot Soccer Kit](https://robot-soccer-kit.github.io/) | [URDF](https://github.com/Rhoban/onshape-to-robot-examples/tree/master/rsk_urdf) | MIT | ✔️ | ✔️ | ✔️ |
| WL P311D | LimX Dynamics | [URDF](https://github.com/limxdynamics/robot-description/tree/master/wheellegged/WL_P311D) | Apache-2.0 | ✔️ | ✔️ | ✔️ |
| WL P311E | LimX Dynamics | [URDF](https://github.com/limxdynamics/robot-description/tree/master/wheellegged/WL_P311E) | Apache-2.0 | ✔️ | ✔️ | ✔️ |

## Gallery

| <img src="gallery/edo.png" alt="eDO" width=100> | <img src="gallery/ur5.png" alt="UR5" width=100> | <img src="gallery/gen2.png" alt="Gen2" width=100> | <img src="gallery/iiwa.png" alt="iiwa 14" width=100> | <img src="gallery/panda.png" alt="Panda" width=100> |
|--|--|--|--|--|
| <img src="gallery/baxter.png" alt="Baxter" width=100> | <img src="gallery/nextage.png" alt="NEXTAGE" width=100> | <img src="gallery/poppy_torso.png" alt="Poppy Torso" width=100> | <img src="gallery/yumi.png" alt="YuMi" width=100> | <img src="gallery/poppy_ergo_jr.png" alt="Poppy Ergo Jr" width=100> |
| <img src="gallery/bolt.png" alt="Bolt" width=100> | <img src="gallery/cassie.png" alt="Cassie" width=100> | <img src="gallery/upkie.png" alt="Upkie" width=100> | <img src="gallery/spryped.png" alt="Spryped" width=100> | <img src="gallery/rhea.png" alt="Rhea" width=100> |
| <img src="gallery/allegro_hand.png" alt="Allegro Hand" width=100> | <img src="gallery/barrett_hand.png" alt="BarrettHand" width=100> | <img src="gallery/robotiq_2f85.png" alt="Robotiq 2F-85" width=100> | <img src="gallery/cf2.png" alt="Crazyflie 2.0" width=100> | <img src="gallery/finger_edu.png" alt="FingerEdu" width=100> |
| <img src="gallery/eve_r3.png" alt="Eve R3" width=100> | <img src="gallery/fetch.png" alt="Fetch" width=100> | <img src="gallery/pepper.png" alt="Pepper" width=100> | <img src="gallery/reachy.png" alt="Reachy" width=100> | <img src="gallery/berkeley_humanoid.png" alt="Berkeley Humanoid" width=100> |
| <img src="gallery/atlas_drc.png" alt="Atlas DRC (v3)" width=100> | <img src="gallery/atlas_v4.png" alt="Atlas v4" width=100> | <img src="gallery/jvrc1.png" alt="JVRC-1" width=100> | <img src="gallery/r2.png" alt="Robonaut 2" width=100> | <img src="gallery/romeo.png" alt="Romeo" width=100> |
| <img src="gallery/icub.png" alt="iCub" width=100> | <img src="gallery/draco3.png" alt="Draco3" width=100> | <img src="gallery/valkyrie.png" alt="Valkyrie" width=100> | <img src="gallery/jaxon.png" alt="JAXON" width=100> | <img src="gallery/sigmaban.png" alt="SigmaBan" width=100> |
| <img src="gallery/a1.png" alt="A1" width=100> | <img src="gallery/anymal_b.png" alt="ANYmal B" width=100> | <img src="gallery/anymal_c.png" alt="ANYmal C" width=100> | <img src="gallery/mini_cheetah.png" alt="Mini Cheetah" width=100> | <img src="gallery/solo.png" alt="Solo" width=100> |
| <img src="gallery/rsk.png" alt="Robot Soccer Kit" width=100> | <img src="gallery/med7.png" alt="Med 7" width=100> | <img src="gallery/med14.png" alt="Med 14" width=100> | <img src="gallery/elf2.png" alt="Med 14" width=100> | <img src="gallery/rb-robout.png" alt="Med 14" width=100> |
| <img src="gallery/rb-kairos.png" alt="Med 14" width=100> | <img src="gallery/rb-summit-xl.png" alt="Med 14" width=100> | <img src="gallery/rb-theron.png" alt="Med 14" width=100> | <img src="gallery/rb-vogui.png" alt="Med 14" width=100> | <img src="gallery/rb-kairos-plus.png" alt="Med 14" width=100> |
| <img src="gallery/rb-robout-plus.png" alt="Med 14" width=100> | <img src="gallery/rb-vogui-plus.png" alt="Med 14" width=100> | <img src="gallery/toddlerbot.png" alt="ToddlerBot" width=100> | <img src="gallery/cookie.png" alt="Cookie wheeled biped robot" width=100> | |

## Related Awesome Lists

- [Awesome Open Source Robots](https://github.com/stephane-caron/awesome-open-source-robots)
- [Awesome URDF](https://github.com/ami-iit/awesome-urdf)

## Add a Description to the List

New robot descriptions are welcome! Check out the [guidelines](CONTRIBUTING.md), then open a PR.
