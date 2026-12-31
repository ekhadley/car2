#!/bin/sh
# Runs a command in KiCad 10's container, in this folder: ./kicad.sh kicad-cli version
exec docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 -v "$(dirname "$(realpath "$0")"):/work" -w /work kicad/kicad:10.0.9-full "$@"
