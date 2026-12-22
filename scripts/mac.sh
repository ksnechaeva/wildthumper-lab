#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
image=wild-lab:humble
mode=desktop
rebuild=0
for arg in "$@"; do
  case "$arg" in
    --verify) mode=verify ;;
    --rebuild) rebuild=1 ;;
    *) echo "Usage: $0 [--verify] [--rebuild]" >&2; exit 2 ;;
  esac
done
docker info >/dev/null || { echo 'Нет доступа к Docker Desktop. Запустите из Терминала macOS.'; exit 1; }
if (( rebuild )) || ! docker image inspect "$image" >/dev/null 2>&1; then
  docker build --platform linux/amd64 --progress=plain -t "$image" . 2>&1 | tee ../wildthumper-build.log
else
  echo "Используется готовый образ $image"
fi
if [[ "$mode" == verify ]]; then
  docker run --rm --init --platform linux/amd64 --shm-size=1g \
    -v "$PWD/scripts/verify_runtime.py:/tmp/verify_runtime.py:ro" "$image" \
    bash -lc 'source /opt/ros/humble/setup.bash; source /lab/install/setup.bash; python3 -u /tmp/verify_runtime.py' \
    2>&1 | tee ../wildthumper-runtime.log
  exit
fi
password=$(openssl rand -hex 4)
echo "Общий экран: vnc://127.0.0.1:5909   Пароль на этот запуск: $password"
printf '%s\n' "$password" | docker run -i --rm --init --platform linux/amd64 --shm-size=1g \
  -p 127.0.0.1:5909:5900 "$image"
