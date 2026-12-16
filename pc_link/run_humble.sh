#!/usr/bin/env bash
# Use the same ROS distro at both ends without installing ROS on the host.
set -eo pipefail
dir=$(cd -- "$(dirname -- "$0")" && pwd -P)
root=$(dirname -- "$dir")
image=${IMAGE:-cobot-humble:local}
data=${PARCEL_DATA_DIR:-"$HOME/palletizing_data"}
database=inbox.sqlite3
script=parcel_link.py
case "${1:-}" in
    nero|inspection|panda) script=station.py ;;
esac
for arg in "$@"; do
    if [[ $arg == --panda ]]; then database=panda.sqlite3; fi
done
if [[ ${1:-} == show ]]; then
    exec python3 -B "$dir/parcel_link.py" "$@" --db "$data/$database"
fi
docker image inspect "$image" >/dev/null 2>&1 || {
    echo "Missing local Docker image $image. Set IMAGE to an installed ROS 2 Humble image." >&2
    exit 1
}
storage=()
if [[ $script == station.py ]]; then
    mkdir -p -- "$data"
    data=$(cd -- "$data" && pwd -P)
    storage+=(--mount "type=bind,source=$data,target=/data" --env PARCEL_DATA_DIR=/data)
elif [[ ${1:-} == receive || ${1:-} == forward ]]; then
    mkdir -p -- "$data"
    data=$(cd -- "$data" && pwd -P)
    storage+=(--mount "type=bind,source=$data,target=/data")
    set -- "$@" --db "/data/$database"
    echo "Data: $data/$database" >&2
fi
exec docker run --rm -i --init --network host --user "$(id -u):$(id -g)" \
    --env HOME=/tmp --env ROS_LOG_DIR=/tmp/roslogs --workdir "$root" \
    --mount "type=bind,source=$dir,target=$dir,readonly" "${storage[@]}" \
    --entrypoint /bin/bash "$image" -c '
        source /opt/ros/humble/setup.bash
        exec python3 -B "$@"
    ' link "$dir/$script" "$@"
