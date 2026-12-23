#!/usr/bin/env bash
# Run a command with the built workspace switched on:  bash scripts/ros.sh <command>
source "$(dirname "$0")/../install/setup.bash"
exec "$@"
