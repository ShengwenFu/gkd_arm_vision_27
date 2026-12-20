FROM python:3.13-slim-trixie
ENV DEBIAN_FRONTEND=noninteractive DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1 PYTHONDONTWRITEBYTECODE=1
RUN apt-get update && apt-get install -y --no-install-recommends \
    g++ cmake make libglfw3 libgl1-mesa-dri libglx-mesa0 libegl1 libglib2.0-0 \
    libdbus-1-3 libfontconfig1 libxkbcommon-x11-0 libxcb-cursor0 libxcb-icccm4 \
    libxcb-keysyms1 libxcb-shape0 libxcb-xinerama0 libxcb-randr0 libxcb-render-util0 \
    libxcb-xkb1 libxrender1 libxi6 libsm6 libxext6 fonts-noto-cjk \
    xvfb x11-utils openbox x11vnc novnc websockify \
    && rm -rf /var/lib/apt/lists/*
COPY requirements.txt /tmp/game-requirements.txt
RUN pip install --no-cache-dir -r /tmp/game-requirements.txt
COPY docker/entrypoint.sh /usr/local/bin/heavy-game
WORKDIR /game/mujoco_scene
ENTRYPOINT ["bash", "/usr/local/bin/heavy-game"]
CMD ["play"]
