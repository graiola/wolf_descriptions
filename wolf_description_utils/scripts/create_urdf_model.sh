#!/usr/bin/env bash
# Export a description without modifying the installed package.
set -euo pipefail
robot=""
destination="${PWD}"
usage() { echo "Usage: $0 --robot NAME [--destination DIRECTORY] [-- XACRO_ARGUMENTS...]"; }
while (($#)); do
  case "$1" in
    -r|--robot|-d|--destination)
      (($# >= 2)) || { usage >&2; exit 2; }
      if [[ "$1" == -r || "$1" == --robot ]]; then robot="$2"; else destination="$2"; fi
      shift 2 ;;
    -h|--help) usage; exit 0 ;;
    --) shift; break ;;
    *) usage >&2; exit 2 ;;
  esac
done
[[ "$robot" =~ ^[a-z][a-z0-9_]*$ ]] || { echo "A valid robot name is required." >&2; exit 2; }
share="$(ros2 pkg prefix --share "${robot}_description")"
mkdir -p -- "$destination"
output="$destination/$robot.urdf"
temporary="$(mktemp "${output}.XXXXXX")"
trap 'rm -f -- "$temporary"' EXIT
xacro "$share/robots/$robot.urdf.xacro" "$@" > "$temporary"
mv -- "$temporary" "$output"
echo "$output"
