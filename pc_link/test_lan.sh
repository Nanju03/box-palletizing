#!/usr/bin/env bash
# Independent ROS 2 Humble processes on two isolated IPs, without any robot devices.
set -euo pipefail
dir=$(cd -- "$(dirname -- "$0")" && pwd -P)
image=${IMAGE:-cobot-humble:local}
docker image inspect "$image" >/dev/null
if (( $# )); then
    mkdir -- "$1"
    out=$(cd -- "$1" && pwd -P)
else
    out=$(mktemp -d /tmp/parcel-lan.XXXXXXXX)
fi
mkdir "$out/supply" "$out/inspection"
echo "Test storage: $out"
net=$(docker network create --internal "parcel-link-$UID-$$")
peers=()
cleanup_link_test() {
    for ctr in "${peers[@]}"; do docker rm -f "$ctr" >/dev/null || true; done
    docker network rm "$net" >/dev/null || true
}
trap cleanup_link_test EXIT
for role in supply inspection; do
    ctr=$(docker run --detach --init --network "$net" --user "$(id -u):$(id -g)" \
        --env ROS_LOG_DIR=/tmp/roslogs --env HOME=/tmp --workdir /app \
        --mount "type=bind,source=$dir,target=/app,readonly" \
        --mount "type=bind,source=$out/$role,target=/data" \
        --entrypoint /bin/sleep "$image" infinity)
    peers+=("$ctr")
done
a=${peers[0]}
b=${peers[1]}
ip_a=$(docker inspect -f '{{range .NetworkSettings.Networks}}{{.IPAddress}}{{end}}' "$a")
ip_b=$(docker inspect -f '{{range .NetworkSettings.Networks}}{{.IPAddress}}{{end}}' "$b")
[[ -n $ip_a && -n $ip_b && $ip_a != "$ip_b" ]]
echo "supply=$ip_a  inspection=$ip_b  image=$image"
start_receiver() {
    local name=$1 local_ip=$2 other=$3 role=$4
    : >"$out/$role/receiver.log"
    docker exec -d "$name" bash -c '
        source /opt/ros/humble/setup.bash
        echo $$ >/tmp/receiver.pid
        exec python3 -B parcel_link.py receive --db /data/inbox.sqlite3 \
            --local-ip "$1" --peer-ip "$2" >/data/receiver.log 2>&1
    ' link "$local_ip" "$other"
    for _ in {1..60}; do
        if grep -q '^READY ' "$out/$role/receiver.log"; then return; fi
        sleep .1
    done
    cat "$out/$role/receiver.log" >&2
    exit 1
}
invoke_link() {
    local name=$1
    shift
    docker exec -i "$name" bash -c '
        source /opt/ros/humble/setup.bash
        exec python3 -B parcel_link.py "$@"
    ' link "$@"
}
start_receiver "$a" "$ip_a" "$ip_b" supply
start_receiver "$b" "$ip_b" "$ip_a" inspection
forward=(send --local-ip "$ip_a" --peer-ip "$ip_b" --batch test-4 --timeout 10)
invoke_link "$a" "${forward[@]}" --replay supply_four.json | tee "$out/forward.json"
grep -q '"status":"stored"' "$out/forward.json"
# Remove the receiver process, make sure no success is reported, then reopen the same DB.
docker exec "$b" bash -c 'kill -INT "$(cat /tmp/receiver.pid)"'
for _ in {1..40}; do
    if ! docker exec "$b" bash -c 'kill -0 "$(cat /tmp/receiver.pid)"' 2>/dev/null; then break; fi
    sleep .1
done
if invoke_link "$a" send --local-ip "$ip_a" --peer-ip "$ip_b" --batch offline \
      --timeout 1 --replay supply_four.json >"$out/offline.log" 2>&1; then exit 1; fi
grep -q 'no matching receipt' "$out/offline.log"
start_receiver "$b" "$ip_b" "$ip_a" inspection
invoke_link "$a" "${forward[@]}" --replay supply_four.json | tee "$out/duplicate.json"
grep -q '"status":"duplicate"' "$out/duplicate.json"
if invoke_link "$a" "${forward[@]}" --file inspection_reply.json >"$out/conflict.log" 2>&1; then exit 1; fi
grep -q 'conflict' "$out/conflict.log"
invoke_link "$b" send --local-ip "$ip_b" --peer-ip "$ip_a" --batch test-4 \
    --file inspection_reply.json | tee "$out/reverse.json"
# Simulate an incomplete and two repeated locked display rows from a recorded frame.
python3 -B - "$dir" <<'PY' | invoke_link "$a" watch --local-ip "$ip_a" --peer-ip "$ip_b" --batch locked >"$out/watch.jsonl"
from pathlib import Path
import json, sys
grid = json.loads((Path(sys.argv[1]) / 'supply_four.json').read_text())
print("Waiting for synchronized D435 frames")
print(json.dumps(grid))
for row in grid['zones']:
    item = row['items'][0]
    row.update(locked=True, confirmed_model=item['model'], object_id=item['object_id'],
               confirmed_ns=grid['stamp_ns']-row['zone'], confirmed_pose=item['pose'] or 'upright_cylinder')
    item['pose'] = row['confirmed_pose']
    row['grasp_preview'] = {'model_height_mm': {1:70,2:71,3:51,4:45}[row['zone']]}
for _ in range(2):
    grid['stamp_ns'] += 1
    print(json.dumps(grid))
PY
invoke_link "$b" show --db /data/inbox.sqlite3 --batch test-4 >"$out/received.jsonl"
python3 -B - "$out" "$dir" <<'PY'
import json, sqlite3, sys
from pathlib import Path
out, src = map(Path, sys.argv[1:])
def read(p):
    return json.loads(p.read_text())
def verify(role,count):
    db = sqlite3.connect((out / role / 'inbox.sqlite3').as_uri()+'?mode=ro',uri=True)
    assert db.execute('PRAGMA integrity_check').fetchone()==('ok',)
    assert db.execute('SELECT count(*) FROM objects').fetchone()==(count,)
    assert db.execute('SELECT count(*) FROM latest_objects').fetchone()==(count,)
    return db
b = verify('inspection',8)
a = verify('supply',1)
forward = read(out/'received.jsonl')
assert forward['sha256']==read(out/'forward.json')['sha256']==read(out/'duplicate.json')['sha256']
assert read(out/'watch.jsonl')['count']==4
assert forward['kind']=='replay' and len(forward['objects'])==4
for o,z in zip(forward['objects'],read(src/'supply_four.json')['zones']):
    expected = z['items'][0]
    assert (o['id'],o['type'])==(expected['object_id'],expected['model'])
    for key in ('dims_mm','xy_mm','axis_base'):
        assert o['observation'][key]==expected[key]
assert json.loads(a.execute('SELECT data FROM objects').fetchone()[0])==read(src/'inspection_reply.json')
assert b.execute('SELECT count(*) FROM deliveries').fetchone()==(2,)
print('PASS four objects, replay, restart, timeout, duplicate, conflict, reverse, locked stream, SQLite')
PY
