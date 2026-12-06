# Visual Servoing-based Navigation for Monitoring Row-Crop Fields (ICRA 2020)
# ROS 1 Melodic + Gazebo 9 image: builds visual_crop_row_navigation together with the
# AgriBot simulation (PRBonn/agribot, pinned commit) and runs a headless closed-loop demo:
# gzserver (software OpenGL under Xvfb) renders the two robot cameras in a generated
# straight row-crop field, agribot_vs_node drives the robot along every row and switches
# rows with its camera-switching scheme, and docker/evaluate.py measures the paper's
# Table I metrics (distance to crop rows, missed crops per row, visited rows).
#
# Build:   docker build --progress=plain -t osrr/prbonn__visual-crop-row-navigation:demo .
# Run:     docker run --rm --cpus=3 --name osrr_vcrn -e ROS_DOMAIN_ID=331 \
#              osrr/prbonn__visual-crop-row-navigation:demo
#          (prints "[demo] RESULT: PASS|FAIL"; field size via -e ROWS=4 -e LENGTH=8 -e DELTA=0.5,
#           sim-time limit via -e TIME_LIMIT=150 (RTF ~0.16 on 3 CPU cores -> ~16 min wall); results/plots written to /results, mount it
#           with -v $PWD/results:/results to keep them)
# Shell:   docker run --rm -it osrr/prbonn__visual-crop-row-navigation:demo bash
#
# CPU only. ROS master on port 11300+ROS_DOMAIN_ID, Gazebo master on 11400+ROS_DOMAIN_ID.

FROM osrf/ros:melodic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-melodic-gazebo-ros-control python-catkin-tools git \
        xvfb libgl1-mesa-dri mesa-utils \
    && rm -rf /var/lib/apt/lists/*

# AgriBot simulation (robot description with front/back cameras + crop models)
ARG AGRIBOT_COMMIT=3e477363b3427c7928f43efc97224f23c5b3e4ea
RUN git clone https://github.com/PRBonn/agribot.git /opt/agribot \
    && cd /opt/agribot && git checkout ${AGRIBOT_COMMIT} \
    && mkdir -p /ws/src && cp -r /opt/agribot/agribot_control /opt/agribot/agribot_gazebo /ws/src/

COPY . /ws/src/visual_crop_row_navigation
# docker/sim_fixes.patch (applied to the build copy only; upstream files untouched):
#  - the node publishes ros::Time::now() on /clock, which fights gzserver's /clock under
#    use_sim_time -> publish it on /vs_clock;
#  - with mask_tune:false the main loop reads cam.lines[0] before the first image arrived
#    (empty vector -> segfault) -> skip the control step until both cameras sent a frame.
RUN cd /ws/src/visual_crop_row_navigation && patch -p1 < docker/sim_fixes.patch

RUN . /opt/ros/melodic/setup.sh && cd /ws \
    && catkin config --extend /opt/ros/melodic -DCMAKE_BUILD_TYPE=Release \
    && catkin build -j3 --no-status

ENV GAZEBO_MODEL_PATH=/ws/src/agribot_gazebo/models \
    LIBGL_ALWAYS_SOFTWARE=1 \
    PYTHONUNBUFFERED=1
WORKDIR /ws
ENTRYPOINT ["/ws/src/visual_crop_row_navigation/docker/entrypoint.sh"]
CMD ["/ws/src/visual_crop_row_navigation/docker/run_demo.sh"]
