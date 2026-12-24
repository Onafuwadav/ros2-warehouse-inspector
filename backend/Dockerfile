# Backend image, built from the root of the repo since it needs the map and shelves of the robot

# Usage from the root of the repo:
#   docker build -f backend/Dockerfile -t inspector-backend .

FROM python:3.12-slim
# Logs show up at once
ENV PYTHONUNBUFFERED=1
WORKDIR /inspector/backend

# Installed before the code is copied, so that a change of the code does not install them again
COPY backend/pyproject.toml .
RUN pip install --no-cache-dir . && rm -r build inspector_backend.egg-info

COPY ros2_ws/src/inspector_bringup/config ../ros2_ws/src/inspector_bringup/config
COPY ros2_ws/src/inspector_bringup/maps ../ros2_ws/src/inspector_bringup/maps
COPY backend .

RUN useradd --no-create-home inspector
USER inspector
ENV LISTEN_HOST=0.0.0.0
EXPOSE 8000
# The trap ends an update of the tables that is told to stop, which the database then undoes
# After that exec lets the backend itself get the signal, which it follows once it has started
CMD ["sh", "-c", "trap 'exit 143' TERM; alembic upgrade head & wait $! && exec python -m app.main"]
