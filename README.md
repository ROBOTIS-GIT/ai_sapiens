<h1 align="center">ROBOTIS AI Sapiens K1</h1>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache_2.0-2878b5.svg" alt="License: Apache 2.0"></a>
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS_2-Jazzy-2878b5.svg" alt="ROS 2 Jazzy"></a>
  <a href="ai_sapiens_mujoco/README.md"><img src="https://img.shields.io/badge/Simulation-MuJoCo-087e82.svg" alt="Simulation: MuJoCo"></a>
  <a href="ai_sapiens_sim2real/README.md"><img src="https://img.shields.io/badge/Inference-ONNX_Runtime-087e82.svg" alt="Inference: ONNX Runtime"></a>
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

## Run in MuJoCo

Control the 23-DoF [K1 model](ai_sapiens_description/mujoco/k1_rev3/) with your keyboard on a Linux desktop with Docker Compose and X11.

<details>
<summary>Build and launch with Docker</summary>

Run these commands from the repository root. For CPU-only hosts, follow the notes in the [Compose file](docker/docker-compose.yml) first.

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

K1 starts suspended from a virtual gantry. See the [simulation guide](ai_sapiens_mujoco/README.md#gantry-workflow) to lower and release it.

</details>

<details>
<summary>RViz, standalone MuJoCo and model revisions</summary>

In a built and sourced workspace with the Zenoh router running, choose one of the following commands.

```bash
# Inspect the model in RViz
ros2 launch ai_sapiens_description k1.launch.py

# Start MuJoCo without the policy runtime
ros2 launch ai_sapiens_bringup k1_mujoco.launch.py
```

Both launch files default to [`k1_rev3`](ai_sapiens_description/urdf/k1_rev3/). Append `model:=k1_rev2` or `model:=k1_rev1` to either command to load an earlier model.
The [rev2 model notes](ai_sapiens_description/urdf/k1_rev2/README.md) cover changes to joint coordinates, inertias and meshes, along with validation limits.

</details>

## From simulation to hardware

![An ONNX policy uses the same ROS 2 controllers in MuJoCo and on K1](docs/images/k1-control.svg)

Pair your ONNX file with a [policy configuration](ai_sapiens_sim2real/README.md#policy-assets). Both targets use the same [controllers](ai_sapiens_controllers/) and topics.
The [K1 configuration](ai_sapiens_sim2real/config/k1_config.yaml) defines the control modes and their transitions.
Before deploying to hardware, review the [startup checks](ai_sapiens_sim2real/README.md).

## Resources

[Physical AI Tools](https://github.com/ROBOTIS-GIT/physical_ai_tools) ·
[MuJoCo models](https://github.com/ROBOTIS-GIT/robotis_mujoco_menagerie) ·
[Models and datasets](https://huggingface.co/ROBOTIS) ·
[Tutorials](https://www.youtube.com/@ROBOTISOpenSourceTeam) ·
[ROS Docker images](https://hub.docker.com/r/robotis/ros/tags)

[Contributing](CONTRIBUTING.md) · [Apache 2.0 license](LICENSE)
