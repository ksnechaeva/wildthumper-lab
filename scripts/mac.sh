#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
docker info >/dev/null || { echo 'Нет доступа к Docker Desktop'; exit 1; }
docker build --platform linux/amd64 -t wild-lab:humble .
password=$(openssl rand -hex 4)
echo "Общий экран: vnc://127.0.0.1:5909   Пароль на этот запуск: $password"
printf '%s\n' "$password" | docker run -i --rm --init --platform linux/amd64 --shm-size=1g \
  -p 127.0.0.1:5909:5900 wild-lab:humble
