#!/usr/bin/env bash
set -euo pipefail

APP_DIR="${APP_DIR:-$HOME/apps/rt-teleop}"
SERVICE_USER="${SERVICE_USER:-$(id -un)}"

cmake -S "$APP_DIR" -B "$APP_DIR/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$APP_DIR/build" -j
ctest --test-dir "$APP_DIR/build" -R '^test_' --output-on-failure

sed -e "s|@USER@|$SERVICE_USER|g" -e "s|@APP_DIR@|$APP_DIR|g" \
  "$APP_DIR/deploy/teleop-robot-daemon.service" \
  | sudo tee /etc/systemd/system/teleop-robot-daemon.service >/dev/null

sudo systemctl daemon-reload
sudo systemctl enable teleop-robot-daemon.service
sudo systemctl restart teleop-robot-daemon.service

sleep 1
sudo systemctl is-active teleop-robot-daemon.service
