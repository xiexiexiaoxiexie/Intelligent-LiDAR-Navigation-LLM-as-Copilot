# Replication image for "Intelligent LiDAR Navigation: Leveraging External Information and
# Semantic Maps with LLM as Copilot" (IROS 2025). ROS 1 Noetic + Gazebo 11, no GPU, no LLM key:
# the GPT-4o answers recorded by the authors in scripts/cases are replayed.
#
# Build:
#   docker build -t osrr/intelligent-lidar-navigation:demo .
# Default demo (no network; 12 to 26 min with 2 CPUs): Tables I and II from the authors' archives,
# and the authors' planner replayed on the 95 recorded path requests. Exit code 0 when everything ran.
# The original criterion (95 % of the area paths identical) is printed as well: 89 of 95, not met.
#   docker run --rm --network none osrr/intelligent-lidar-navigation:demo
# Only the tables from the archives (seconds): add "archives" to the command above.
# Gazebo closed loop with move_base. One trial (6 to 35 min), or all trials of a case (cases 1 to 4
# took 3.9, 2.3, 3.0 and 3.0 h, two cases at a time on a busy machine with 2 CPUs per case):
#   mkdir -p out
#   docker run --rm --network none -v "$PWD/out:/out" -u "$(id -u)" \
#     osrr/intelligent-lidar-navigation:demo gazebo --case 2 --trials 8 --rtf 5
#   docker run --rm --network none -v "$PWD/out:/out" -u "$(id -u)" \
#     osrr/intelligent-lidar-navigation:demo gazebo --case 2 --trials all --rtf 5
FROM ros:noetic-ros-base-focal

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip \
        ros-noetic-dwa-local-planner \
        ros-noetic-gazebo-plugins \
        ros-noetic-gazebo-ros \
        ros-noetic-jsk-rviz-plugins \
        ros-noetic-map-server \
        ros-noetic-move-base \
        ros-noetic-robot-state-publisher \
        ros-noetic-tf \
        ros-noetic-turtlebot3-description \
        ros-noetic-turtlebot3-navigation \
        ros-noetic-xacro \
    && rm -rf /var/lib/apt/lists/*

# Versions of intelligent_navigation.yml, or the last ones for Python 3.8 (Noetic).
RUN pip3 install --no-cache-dir \
        httpx==0.23.0 \
        matplotlib==3.7.5 \
        networkx==3.1 \
        numpy==1.24.4 \
        openai==1.3.6 \
        pillow==10.3.0 \
        pydantic==1.10.12 \
        pyproj==3.5.0 \
        shapely==2.0.1 \
        typing-extensions==4.7.1 \
        xmltodict==0.13.0

# The scripts hard-code the authors' workspace and interpreter paths: recreate them.
RUN useradd --create-home --home-dir /home/xiefujing osrr \
    && mkdir -p /home/xiefujing/anaconda3/envs/openai/bin \
                /home/xiefujing/catkin_ws/src/osmAG_intelligent_navigation /out \
    && ln -s /usr/bin/python3 /usr/bin/python \
    && ln -s /usr/bin/python3 /home/xiefujing/anaconda3/envs/openai/bin/python3
COPY . /home/xiefujing/catkin_ws/src/osmAG_intelligent_navigation

# config.json lacks the "/" between folder and file name; fixed in the image only.
RUN cd /home/xiefujing/catkin_ws \
    && sed -i 's#osmAG/real"#osmAG/real/"#' src/osmAG_intelligent_navigation/scripts/config.json \
    && bash -c 'source /opt/ros/noetic/setup.bash && catkin_make -j2' \
    && chmod -R a+rwX /home/xiefujing /out

ENV HOME=/home/xiefujing MPLBACKEND=Agg PYTHONUNBUFFERED=1 OUT_DIR=/out \
    ROS_HOSTNAME=localhost ROS_MASTER_URI=http://localhost:11311 ROSCONSOLE_STDOUT_LINE_BUFFERED=1
WORKDIR /home/xiefujing/catkin_ws
USER osrr
ENTRYPOINT ["bash", "/home/xiefujing/catkin_ws/src/osmAG_intelligent_navigation/docker/entrypoint.sh"]
CMD ["replay"]
