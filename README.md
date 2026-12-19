<h1 align="center">ROBOTIS AI Sapiens K1</h1>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache_2.0-2878b5.svg" alt="License: Apache 2.0"></a>
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS_2-Jazzy-2878b5.svg" alt="ROS 2 Jazzy"></a>
  <a href="https://docs.robotis.com/docs/systems/aisapiens/development_guide/sim2sim/"><img src="https://img.shields.io/badge/Simulation-MuJoCo-087e82.svg" alt="Simulation: MuJoCo"></a>
  <a href="https://docs.robotis.com/docs/systems/aisapiens/development_guide/sim2real/"><img src="https://img.shields.io/badge/Inference-ONNX_Runtime-087e82.svg" alt="Inference: ONNX Runtime"></a>
</p>

<p align="center">Open-source ROS 2 software for humanoid locomotion and motion imitation.</p>

<p align="center">
  <a href="https://www.robotis.com/en/product/ecosystem-aisapiens.php"><img src="https://docs.robotis.com/img/systems/aisapiens/ai_sapiens_k1_render.webp" alt="ROBOTIS AI Sapiens K1" height="260"></a>
</p>

<p align="center">
  <a href="https://docs.robotis.com/docs/systems/aisapiens/introduction/">Documentation</a> ·
  <a href="https://www.youtube.com/watch?v=rSsL4E2MwoI">Watch K1 run</a> ·
  <a href="https://www.robotis.com/en/product/ecosystem-aisapiens.php">Product</a>
</p>

<p align="center">
  <a href="https://www.youtube.com/watch?v=rSsL4E2MwoI" title="K1 running along the Hangang River">
    <img width="460" src="https://i.ytimg.com/vi/rSsL4E2MwoI/maxresdefault.jpg" alt="K1 running on the riverside boardwalk">
  </a>
</p>

## Architecture

![An ONNX policy uses the same ROS 2 controllers in MuJoCo and on K1](docs/images/k1-control.svg)

MuJoCo and the physical K1 share the same [ROS 2 controllers and topics](https://docs.robotis.com/docs/systems/aisapiens/development_guide/ros2_package_structure/).
The [K1 configuration](https://docs.robotis.com/docs/systems/aisapiens/development_guide/sim2real/#policy-location-and-mode-configuration) defines the control modes and transitions.

To use your own policy, pair your ONNX file with a [policy configuration](https://docs.robotis.com/docs/systems/aisapiens/development_guide/sim2real/#policy-asset-layout).
Review the [first-run guide](https://docs.robotis.com/docs/systems/aisapiens/development_guide/sim2real/#recommended-first-run-flow) before running on hardware.

## Getting Started

### MuJoCo

Run the 23-DoF K1 model with keyboard controls on a Linux desktop with Docker Compose and X11.
For CPU-only hosts, check the [Compose file](docker/docker-compose.yml) first.

Start the container from the repository root.

```bash
./docker/container.sh start
./docker/container.sh enter
```

Inside the container, build the workspace and start the simulation.

```bash
cb
sb
./src/ai_sapiens/run_k1_tmux.sh --sim --keyboard
```

K1 starts suspended from a virtual gantry. See the [simulation guide](https://docs.robotis.com/docs/systems/aisapiens/development_guide/sim2sim/#test-the-deployment-flow) to lower and release it.

### Standalone MuJoCo and RViz

In a built and sourced workspace with the Zenoh router running, choose one of the following commands.

```bash
# Run MuJoCo without the policy runtime
ros2 launch ai_sapiens_bringup k1_mujoco.launch.py

# Inspect the robot in RViz
ros2 launch ai_sapiens_description k1.launch.py
```

**Model revisions.** Both launch files default to `k1_rev3`.
Append `model:=k1_rev2` or `model:=k1_rev1` to use an earlier model.

## Resources

- [ROBOTIS Docs](https://docs.robotis.com/docs/systems/aisapiens/introduction/)
- [Cyclo Lab](https://github.com/ROBOTIS-GIT/cyclo_lab)
- [Cyclo MJLab](https://github.com/ROBOTIS-GIT/cyclo_mjlab)
- [ROBOTIS on Hugging Face](https://huggingface.co/ROBOTIS)
- [ROBOTIS OpenSource on YouTube](https://www.youtube.com/@ROBOTISOpenSourceTeam)

## Contributing & License

[Contributing guide](CONTRIBUTING.md) · [Apache 2.0 license](LICENSE)
