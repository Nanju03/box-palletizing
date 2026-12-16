#!/usr/bin/env bash
# Developer-only test. Three isolated Ubuntu 22.04/Humble hosts, no robot devices.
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
mkdir "$out/supply" "$out/inspection" "$out/panda"
echo "Test storage: $out"
net=$(docker network create --internal "parcel-link-$UID-$$")
peers=()
cleanup_link_test() {
    for ctr in "${peers[@]}"; do docker rm -f "$ctr" >/dev/null || true; done
    docker network rm "$net" >/dev/null || true
}
trap cleanup_link_test EXIT
for role in supply inspection panda; do
    ctr=$(docker run --detach --init --network "$net" --user "$(id -u):$(id -g)" \
        --env ROS_LOG_DIR=/tmp/roslogs --env HOME=/tmp --workdir /app \
        --mount "type=bind,source=$dir,target=/app,readonly" \
        --mount "type=bind,source=$out/$role,target=/data" \
        --entrypoint /bin/sleep "$image" infinity)
    peers+=("$ctr")
done
a=${peers[0]}
b=${peers[1]}
c=${peers[2]}
ip_a=$(docker inspect -f '{{range .NetworkSettings.Networks}}{{.IPAddress}}{{end}}' "$a")
ip_b=$(docker inspect -f '{{range .NetworkSettings.Networks}}{{.IPAddress}}{{end}}' "$b")
ip_c=$(docker inspect -f '{{range .NetworkSettings.Networks}}{{.IPAddress}}{{end}}' "$c")
[[ -n $ip_a && -n $ip_b && -n $ip_c && $ip_a != "$ip_b" && $ip_b != "$ip_c" && $ip_a != "$ip_c" ]]
echo "supply=$ip_a  inspection=$ip_b  panda=$ip_c  image=$image"
docker exec "$c" bash -c 'source /etc/os-release && source /opt/ros/humble/setup.bash &&
    echo "$PRETTY_NAME / ROS 2 $ROS_DISTRO" && [[ $VERSION_ID == 22.04 && $ROS_DISTRO == humble ]]'
start_receiver() {
    local name=$1 local_ip=$2 other=$3 role=$4
    : >"$out/$role/receiver.log"
    docker exec -d "$name" bash -c '
        source /opt/ros/humble/setup.bash
        echo $$ >/tmp/receiver.pid
        opts=(--db /data/inbox.sqlite3)
        if [[ $3 == panda ]]; then opts=(--panda --db /data/panda.sqlite3); fi
        exec python3 -B parcel_link.py receive "${opts[@]}" \
            --local-ip "$1" --peer-ip "$2" >/data/receiver.log 2>&1
    ' link "$local_ip" "$other" "$role"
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
stop_receiver() {
    docker exec "$1" bash -c 'kill -INT "$(cat /tmp/receiver.pid)"'
    for _ in {1..40}; do
        if ! docker exec "$1" bash -c 'kill -0 "$(cat /tmp/receiver.pid)"' 2>/dev/null; then return; fi
        sleep .1
    done
    echo "Receiver did not stop" >&2
    exit 1
}
start_receiver "$a" "$ip_a" "$ip_b" supply
start_receiver "$b" "$ip_b" "$ip_a" inspection
start_receiver "$c" "$ip_c" "$ip_b" panda
forward=(send --local-ip "$ip_a" --peer-ip "$ip_b" --batch test-4 --timeout 10)
invoke_link "$a" "${forward[@]}" --replay supply_four.json | tee "$out/forward.json"
grep -q '"status":"stored"' "$out/forward.json"
# Remove the receiver process, make sure no success is reported, then reopen the same DB.
stop_receiver "$b"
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
panda_route=(forward --local-ip "$ip_b" --peer-ip "$ip_c" --db /data/inbox.sqlite3 --batch locked)
invoke_link "$b" "${panda_route[@]}" --decision inspection_results.json | tee "$out/forward_panda.jsonl"
stop_receiver "$c"
start_receiver "$c" "$ip_c" "$ip_b" panda
invoke_link "$b" "${panda_route[@]}" --id OBJ_004 --label F --plate 1 >"$out/panda_duplicate.json"
if invoke_link "$b" "${panda_route[@]}" --id OBJ_004 --label H --plate 1 >"$out/panda_conflict.log" 2>&1; then exit 1; fi
grep -q conflict "$out/panda_conflict.log"
printf '%s\n' '{"id":"OBJ_003","status":"hold","label":null}' \
    '{"id":"OBJ_003","status":"confirmed","label":"HEAVY","plate":1}' | \
    invoke_link "$b" "${panda_route[@]}" --revision 2 --decision - >"$out/panda_corrected.json"
invoke_link "$c" show --panda --db /data/panda.sqlite3 --batch locked >"$out/panda_latest.jsonl"
for peer in "$a" "$b" "$c"; do stop_receiver "$peer"; done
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
c = sqlite3.connect((out / 'panda/panda.sqlite3').as_uri()+'?mode=ro&immutable=1',uri=True)
assert c.execute('PRAGMA integrity_check').fetchone()==('ok',)
assert c.execute("SELECT count(*) FROM inspection_results").fetchone()==(5,)
assert c.execute("SELECT count(*) FROM latest_results").fetchone()==(4,)
assert read(out/'panda_duplicate.json')['status']=='duplicate'
assert read(out/'panda_corrected.json')['status']=='stored'
receipts = [json.loads(line) for line in (out/'forward_panda.jsonl').read_text().splitlines()]
assert len(receipts)==4 and all(r['status']=='stored' for r in receipts)
source = {o['id']:o for o in forward['objects']}
expected = {row['id']:row['label'] for row in read(src/'inspection_results.json')}
expected['OBJ_003'] = 'H'
latest = [json.loads(line) for line in (out/'panda_latest.jsonl').read_text().splitlines()]
assert len(latest)==4 and {msg['objects'][0]['id'] for msg in latest}==source.keys()
for msg in latest:
    obj, = msg['objects']
    original = source[obj['id']]
    assert msg['revision']==(2 if obj['id']=='OBJ_003' else 1)
    assert obj['type']==original['type'] and obj['size_mm']==original['observation']['dims_mm']
    assert obj['label_code']==expected[obj['id']] and obj['source']['kind']=='grid'
    assert obj['source']['sha256']==read(out/'watch.jsonl')['sha256']
print('PASS 3 IPs, four IDs with dimensions and labels, restart, timeout, duplicate, conflict, correction, SQLite')
PY
