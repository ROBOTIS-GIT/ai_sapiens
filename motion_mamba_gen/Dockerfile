# Motion Mamba 2.0 generator for the AI Sapiens K1: text prompt -> K1 joint reference over ROS 2 (rmw_zenoh).
# Weights are not in the image; mount them at /assets (see docker-compose.yml).
FROM python:3.12-slim
# gcc: triton compiles its kernel launcher at first use.
RUN apt-get update && apt-get install -y --no-install-recommends git gcc libc6-dev \
    && rm -rf /var/lib/apt/lists/*
RUN pip install --no-cache-dir torch==2.11.0 --index-url https://download.pytorch.org/whl/cu128
# vector-quantize-pytorch is pinned: newer FSQ rejects the checkpoint's codebook ("indices do not fit in int64").
RUN git clone https://github.com/AIGeeksGroup/MotionMamba2.0 /opt/MotionMamba2.0 \
    && cd /opt/MotionMamba2.0 && git checkout d0618d5 \
    && pip install --no-cache-dir -e . vector-quantize-pytorch==1.27.15 mujoco==4.1.0 zenoh-ros2-sdk \
    && mkdir -p motion_mamba2/model/assets \
    && ln -s /assets/viewer_assets/skeletons motion_mamba2/model/assets/skeletons
# The LLM2Vec text encoder for free-text prompts (its weights are mounted, see docker-compose.yml).
RUN pip install --no-cache-dir transformers==5.8.1 peft==0.19.1 accelerate==1.14.0 sentencepiece==0.2.3 protobuf==7.36.2
# Bake the ROS 2 message definitions in, so start-up does not clone them from GitHub.
RUN python -c "from zenoh_ros2_sdk import get_message_class as g; g('trajectory_msgs/msg/JointTrajectory'); g('std_msgs/msg/String')"
WORKDIR /opt/MotionMamba2.0
COPY paths.env serve.py selftest.py ui.html /app/
ENV PYTHONPATH=/opt/MotionMamba2.0 PYTHONUNBUFFERED=1
CMD ["python", "/app/serve.py"]
