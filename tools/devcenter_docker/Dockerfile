# Kinova Gen2 SDK 1.5.1 (Development Center + API 6.1.0) on Ubuntu 16.04,
# the newest Ubuntu Kinova built it for. Build with ./build.sh, run with
# ./devcenter.sh -- see README.md.
FROM ubuntu:16.04

ENV DEBIAN_FRONTEND=noninteractive

# libqt5webkit5 / libqt5xml5: what Kinova's installSDK64.sh installs.
# build-essential + libusb-1.0-0: the kinova-api .deb's declared Depends.
# The rest: X11/xcb runtime for the Qt GUIs, xvfb so the installer can run
# unattended during the build.
RUN apt-get update && apt-get install -y --no-install-recommends \
        libqt5webkit5 libqt5xml5 \
        build-essential \
        libusb-1.0-0 usbutils \
        libx11-xcb1 libxcb-xinerama0 libxkbcommon-x11-0 libxrender1 libxi6 \
        libfontconfig1 libdbus-1-3 libgl1-mesa-glx libglib2.0-0 \
        xvfb xauth \
    && rm -rf /var/lib/apt/lists/*

COPY sdk/KinovaAPI-6.1.0-amd64.deb sdk/SDK_GEN2_1_5_1_install64 control.qs /tmp/kinova/

# The steps of Kinova's installSDK64.sh, minus its sudo/apt parts: the API
# .deb, then the Qt Installer Framework GUI installer, driven by control.qs
# under a virtual display (installs to /opt/kinova).
RUN dpkg -i /tmp/kinova/KinovaAPI-6.1.0-amd64.deb \
    && chmod +x /tmp/kinova/SDK_GEN2_1_5_1_install64 \
    && xvfb-run -a /tmp/kinova/SDK_GEN2_1_5_1_install64 --script /tmp/kinova/control.qs --verbose \
    && ls /opt/kinova /opt/kinova/GUI \
    && rm -rf /tmp/kinova

# Writable HOME for the GUI's settings when run as the host user.
ENV HOME=/tmp/home
RUN mkdir -p /tmp/home && chmod 1777 /tmp/home

WORKDIR /opt/kinova/GUI
CMD ["./DevelopmentCenter.sh"]
