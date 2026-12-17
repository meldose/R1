# Reproducible environments

The current workstation cannot run the CUDA/onboard environment. These commands are templates for a Linux GPU workstation or Jetson and are intentionally not executed here.

## GPU workstation / simulation

Use a fresh conda environment with Python 3.12, then install the exact Unitree versions documented by LeRobot:

```bash
conda create -y -n g1-embodied-ai python=3.12
conda activate g1-embodied-ai
conda install -y -c conda-forge ffmpeg "pinocchio>=3,<4"
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git
cd unitree_sdk2_python && git rev-parse HEAD && pip install -e . && cd ..
pip install "cyclonedds==0.10.2"
pip install -e '.[simulation,lerobot,dev]'
```

Pin the printed Unitree commit and the LeRobot commit in the deployment record. Do not mix pip Pinocchio with the conda-forge build: LeRobot currently requires the CasADi bindings provided by conda-forge for arm IK.

## Jetson Orin NX / JetPack 6

On the robot, first record `cat /etc/nv_tegra_release`, `uname -a`, JetPack/L4T, CUDA, TensorRT, Python, camera devices, network interfaces and DDS domain. Install the vendor-provided `g1-sonic-moretion` environment according to its release instructions; do not replace its pinned CUDA/TensorRT stack with workstation packages. Install the Unitree SDK and CycloneDDS inside an isolated environment only after checking the SONIC package's Python constraints.

The onboard process should contain only DDS bridge, camera acquisition, selected locomotion/SONIC decoder, safety supervisor, watchdog and bounded action buffer. Run Pi0.5/perception/planning on the external GPU server unless measured Jetson latency and memory make local inference safe.
