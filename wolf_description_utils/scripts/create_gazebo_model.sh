#!/usr/bin/env bash
# Export a Gazebo Sim model beside, never inside, the installed package.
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
tool_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
mkdir -p -- "$destination"
temporary="$(mktemp -d "$destination/.${robot}.XXXXXX")"
trap 'rm -rf -- "$temporary"' EXIT
"$tool_dir/create_urdf_model.sh" --robot "$robot" --destination "$temporary" -- floating_base_link:=false "$@"
gz sdf --print "$temporary/$robot.urdf" > "$temporary/model.sdf"
cat > "$temporary/model.config" <<EOF
<?xml version="1.0"?>
<model><name>$robot</name><version>1.0</version><sdf version="1.9">model.sdf</sdf>
<description>$robot robot model</description></model>
EOF
mkdir -p -- "$destination/$robot"
mv -- "$temporary/model.sdf" "$temporary/model.config" "$destination/$robot/"
echo "$destination/$robot"
