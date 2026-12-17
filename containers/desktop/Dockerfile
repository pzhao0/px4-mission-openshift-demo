ARG BASE_IMAGE
FROM ${BASE_IMAGE} AS plugin
USER root
RUN apt-get update && apt-get install -y --no-install-recommends g++ make
WORKDIR /tmp/camera-fov
COPY camera-fov/ ./
RUN g++ -std=c++17 footprint_test.cc $(pkg-config --cflags --libs gz-math7) -o footprint_test \
    && ./footprint_test && qmake CameraFov.pro && make -j2

FROM ${BASE_IMAGE}
USER root

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update \
    && apt-get install -y --no-install-recommends libqt5svg5 xvfb x11vnc x11-utils novnc websockify \
    && rm -rf /var/lib/apt/lists/*

COPY start-vnc.sh novnc_server.py /etc/mission-sim/
COPY gui.config /usr/local/share/gazebo-vnc/gui.config
COPY --from=plugin /tmp/camera-fov/libCameraFov.so /usr/local/lib/gz-gui/
ENV GZ_GUI_PLUGIN_PATH=/usr/local/lib/gz-gui
WORKDIR /tmp
USER 1001

EXPOSE 6080/tcp
ENTRYPOINT ["/bin/bash", "/etc/mission-sim/start-vnc.sh"]
