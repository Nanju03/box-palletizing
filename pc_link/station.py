"""Per-PC ROS 2 data and status exchange. No motion, device or action client."""
import argparse
import os
from pathlib import Path
import socket
import sqlite3
import sys
import tempfile
from types import SimpleNamespace

import parcel_link as link
from parcel_store import ID, MAX_BYTES, check, connect_writable, decode, encode, ip, sha

HERE = Path(__file__).resolve().parent
DATA = Path(os.environ.get('PARCEL_DATA_DIR', Path.home() / 'palletizing_data')).expanduser()
ROLES = ('nero', 'inspection', 'panda')
SOURCE = {'nero': 'inspection', 'inspection': 'nero', 'panda': 'inspection'}
ARM = ('nero', 'panda')
# Each event declares its producer and the normal recipients of the report.
ROUTES = {
    'FACE_READY': ('nero', ('inspection',)),
    'NERO_PLACED': ('nero', ('inspection',)),
    'NERO_CLEAR': ('nero', ('inspection',)),
    'FACE_CAPTURED': ('inspection', ('nero',)),
    'LOAD_ACCEPTED': ('inspection', ('nero',)),
    'INDEX_DONE': ('inspection', ARM),
    'SPIN_PULSES_DONE': ('inspection', ('nero',)),
    'LABEL_CONFIRMED': ('inspection', ARM),
    'PLATE_EMPTY': ('inspection', ARM),
    'PANDA_PICKED': ('panda', ('nero', 'inspection')),
    'PANDA_CLEAR': ('panda', ('nero', 'inspection')),
    'PANDA_PLACED': ('panda', ('nero', 'inspection')),
}
ROTATIONS = ('INDEX_DONE', 'SPIN_PULSES_DONE')


def settings(path):
    config = decode(path.read_text(encoding='utf-8'))
    check(isinstance(config, dict) and config.keys() == {*ROLES, 'domain'}, 'invalid stations.json')
    check(type(config['domain']) is int and 0 <= config['domain'] <= 101
          and config['domain'] not in (32, 97, 98), 'use a dedicated data domain, e.g. 49')
    addresses = [ip(config[name]) for name in ROLES]
    check(len(set(addresses)) == 3 and all(isinstance(config[r], str) for r in ROLES),
          'set three distinct IPv4 addresses')
    return config


def identifier(s):
    return isinstance(s, str) and ID.fullmatch(s)


def validate_report(row, source, target=None):
    check(isinstance(row, dict), 'expected a JSON report')
    name = row['event']
    check(name in ROUTES and ROUTES[name][0] == source, 'wrong report or sender')
    check(target is None or target in ROUTES[name][1], 'wrong destination')
    check(identifier(row['session']), 'missing board session')
    seq = row['index_seq']
    check(type(seq) is int and 0 <= seq < 2**32, 'invalid index_seq')
    fields = {'session', 'index_seq', 'event'}
    if name in ROTATIONS:
        fields.update(('station', 'request_id'))
        check(type(row['station']) is int and row['station'] == seq % 3, 'unexpected station')
        check(type(row['request_id']) is int and 0 < row['request_id'] < 2**32, 'bad request ID')
        check(name != 'INDEX_DONE' or seq > 0, 'INDEX requires an advanced sequence')
    else:
        fields.update(('object_id', 'plate'))
        check(identifier(row['object_id']), 'invalid object_id')
        check(type(row['plate']) is int and 1 <= row['plate'] <= 3, 'bad physical plate')
        if name == 'PANDA_PLACED':
            fields.add('destination')
            check(row['destination'] in ('BUFFER', 'PALLET'), 'expected BUFFER or PALLET')
        if name == 'LABEL_CONFIRMED':
            fields.add('label')
            check(row['label'] in ('NORMAL', 'HEAVY', 'FRAGILE'), 'unconfirmed label')
    check(row.keys() == fields, 'unexpected report fields')


def from_board(frame, session):
    """Project confirmed inspection observations onto the LAN. Never forward commands."""
    check(isinstance(frame, dict) and frame.get('session') == session,
          'board session changed, stop the relay')
    event = frame['event']
    check(event not in ('HOLD', 'SESSION_RESET', 'STOPPED'), 'board stop, check the session')
    if event not in ('LOAD_ACCEPTED', 'LABEL_CONFIRMED', 'PLATE_EMPTY', *ROTATIONS):
        return None
    check(frame['mode'] == 'ROBOT' and frame['fresh'] is True and frame['stopped'] is True
          and frame['state'] == 'READY' and frame['detected'] is True and frame['fault'] == '-'
          and frame['repeat'] is False and frame['pending'] is None, 'unverified inspection state')
    out = dict(event=event, session=session, index_seq=frame['index_seq'])
    if event in ROTATIONS:
        out.update(station=frame['station'], request_id=frame['request_id'])
    else:
        where = {'LOAD_ACCEPTED': 'entry', 'LABEL_CONFIRMED': 'inspection', 'PLATE_EMPTY': 'exit'}
        plate = frame['plate_at_' + where[event]]
        check(plate in ('PLATE_1', 'PLATE_2', 'PLATE_3'), 'unknown tray')
        out.update(plate=int(plate[-1]), object_id=frame['object_id'])
        if event == 'PLATE_EMPTY':
            check(plate not in frame['objects'], 'tray still occupied')
        else:
            item = frame['objects'][plate]
            check(item['id'] == out['object_id'], 'wrong occupant')
            if event == 'LABEL_CONFIRMED':
                check(frame['label_confirmed'] is True, 'label still pending')
                out['label'] = item['label']
            else:
                check(frame['load_accepted'] is True, 'load still pending')
    validate_report(out, 'inspection')
    return out


def prefix(config, src, dst):
    return link.topic(config[src], config[dst]).replace('/data_v1/', '/report_v1/')


def open_reports(path):
    db = connect_writable(path)
    db.execute("""CREATE TABLE IF NOT EXISTS reports (
        seq INTEGER PRIMARY KEY, received_utc TEXT DEFAULT (strftime('%Y-%m-%dT%H:%M:%fZ','now')),
        batch TEXT NOT NULL, report_key TEXT UNIQUE NOT NULL, payload TEXT NOT NULL,
        sha256 TEXT NOT NULL)""")
    return db


def save(db, packet, config, src, dst):
    check(isinstance(packet, dict) and packet.keys() ==
          {'v', 'from_ip', 'to_ip', 'source', 'target', 'batch', 'mode', 'report'}, 'bad envelope')
    check(type(packet['v']) is int and packet['v'] == 1 and identifier(packet['batch'])
          and packet['mode'] in ('test', 'live'), 'bad version, batch or mode')
    check((packet['source'], packet['target'], packet['from_ip'], packet['to_ip']) ==
          (src, dst, config[src], config[dst]), 'unexpected route')
    row = packet['report']
    validate_report(row, src, dst)
    text = encode(packet)
    check(len(text) <= MAX_BYTES, 'report too large')
    # A tray may spin more than once at one stop. An INDEX can only finish once per sequence.
    spin_id = row['request_id'] if row['event'] == 'SPIN_PULSES_DONE' else None
    key = encode([packet[k] for k in ('from_ip', 'to_ip', 'mode', 'batch')] +
                 [row['session'], row['event'], row['index_seq'], spin_id])
    with db:
        db.execute('BEGIN IMMEDIATE')
        found = db.execute('SELECT sha256 FROM reports WHERE report_key=?', (key,)).fetchone()
        if found:
            return 'duplicate' if found[0] == sha(text) else 'conflict'
        db.execute('INSERT INTO reports(batch,report_key,payload,sha256) VALUES(?,?,?,?)',
                   (packet['batch'], key, text, sha(text)))
    return 'stored'


def subscribe(node, Msg, db, config, src, dst):
    channel = prefix(config, src, dst)
    receipt = node.create_publisher(Msg, channel + '/receipt', 16)

    def callback(msg):
        if len(msg.data) > MAX_BYTES:
            return
        try:
            packet = decode(msg.data)
            result = save(db, packet, config, src, dst)
        except link.BAD_DATA as exc:
            result = 'invalid'
            print('Invalid report:', exc, file=sys.stderr, flush=True)
        except sqlite3.Error as exc:
            result = 'storage_error'
            print('Report database:', exc, file=sys.stderr, flush=True)
        receipt.publish(Msg(data=encode(dict(status=result, sha256=sha(msg.data)))))
        if result in ('stored', 'duplicate'):
            print(encode(dict(status=result, **packet)), flush=True)

    node.create_subscription(Msg, channel + '/snapshot', callback, 16)


def read_reports(args):
    for line in sys.stdin:
        if not line.strip() or (args.action == 'relay' and line.strip() == '---'):
            continue
        check(len(line) <= MAX_BYTES, 'input too long')
        item = decode(line)
        if args.action == 'relay':
            item = from_board(item, args.session)
            if item is None:
                continue
        validate_report(item, args.role, args.to)
        yield item


def run_ros(args, cfg, peer, peers, reports, inbox):
    with tempfile.TemporaryDirectory(prefix='station-') as tmp:
        link.configure(cfg[args.role], [cfg[p] for p in peers], cfg['domain'], Path(tmp)/'dds.xml')
        import rclpy
        from rclpy.executors import ExternalShutdownException
        from std_msgs.msg import String
        rclpy.init(args=[])
        node = rclpy.create_node(f'station_{args.role}_{os.getpid()}', enable_rosout=False,
                                 start_parameter_services=False)
        try:
            if args.action == 'listen':
                db = open_reports(reports)
                try:
                    for src in peers:
                        subscribe(node, String, db, cfg, src, args.role)
                    opts = SimpleNamespace(peer_ip=cfg[peer], local_ip=cfg[args.role],
                                           domain=cfg['domain'], db=inbox, panda=args.role=='panda')
                    print(f'Reports {args.role} db={reports}', flush=True)
                    link.receive(opts, node, String, 16, rclpy)
                finally:
                    db.close()
            else:
                senders = {p: link.Sender(args, node, String, 16, rclpy,
                                          prefix(cfg, args.role, p)) for p in peers}
                sent = 0
                for row in read_reports(args):
                    failed = []
                    for target in ([args.to] if args.to else ROUTES[row['event']][1]):
                        sender = senders[target]
                        packet = dict(v=1, batch=args.batch, source=args.role, target=target,
                                      from_ip=cfg[args.role], to_ip=cfg[target], report=row,
                                      mode='live' if args.live else 'test')
                        try:
                            sender.exchange(encode(packet))
                            print(encode(dict(status=sender.status, **packet)), flush=True)
                        except (ValueError, TimeoutError) as exc:
                            failed.append(f'{target}: {exc}')
                    check(not failed, ', '.join(failed))
                    sent += 1
                check(sent, 'no report to send')
        except ExternalShutdownException:
            if args.action != 'listen':
                raise RuntimeError('sender interrupted')
        finally:
            node.destroy_node()
            rclpy.try_shutdown()

def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('role', choices=ROLES)
    commands = cli.add_subparsers(dest='action', required=True)
    for name in ('check', 'listen', 'show', 'history', 'replay', 'watch', 'forward', 'report', 'relay'):
        sub = commands.add_parser(name)
        if name not in ('check', 'listen'):
            sub.add_argument('--batch', required=True)
        if name in ('report', 'relay'):
            sub.add_argument('--live', action='store_true', help='mark real observations, default test')
            sub.add_argument('--to', choices=ROLES, help='only send to this recipient')
            if name == 'relay':
                sub.add_argument('--session', required=True)
        if name == 'forward':
            sub.add_argument('--decision', required=True, help='decision JSON path or - for stdin')
            sub.add_argument('--revision', type=int, default=1)
            sub.add_argument('--source-revision', type=int)
    args = cli.parse_args()
    role, action = args.role, args.action
    cfg = settings(HERE/'stations.json')
    peer = SOURCE[role]
    peers = [p for p in ROLES if p != role]
    inbox = DATA/('panda.sqlite3' if role == 'panda' else 'inbox.sqlite3')
    reports = DATA/'reports.sqlite3'
    if hasattr(args, 'batch'):
        check(identifier(args.batch), 'invalid batch')
    if action == 'check':
        import rclpy, std_msgs
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
            udp.bind((cfg[role], 0))
        print(f"OK {role} local={cfg[role]} domain={cfg['domain']} data={DATA}")
        return
    if action == 'history':
        db = sqlite3.connect(reports.resolve().as_uri() + '?mode=ro', uri=True)
        try:
            for stamp, text, digest in db.execute(
                    'SELECT received_utc,payload,sha256 FROM reports WHERE batch=? ORDER BY seq',
                    (args.batch,)):
                check(sha(text) == digest, 'stored digest mismatch')
                event = decode(text)
                if event['target'] == role:
                    print(encode(dict(received_utc=stamp, **event)))
        finally:
            db.close()
        return
    if action in ('listen', 'report', 'relay'):
        check(action != 'relay' or (role == 'inspection' and identifier(args.session)),
              'relay requires inspection role and exact board session')
        args.timeout = 10
        run_ros(args, cfg, peer, peers, reports, inbox)
        return
    common = ['--batch', args.batch]
    if action == 'show':
        return link.main(['show', '--db', str(inbox), *common] + (['--panda'] if role=='panda' else []))
    check((role == 'nero' and action in ('watch', 'replay')) or
          (role == 'inspection' and action == 'forward'), 'action not available for this role')
    target = 'inspection' if role == 'nero' else 'panda'
    common += ['--local-ip', cfg[role], '--peer-ip', cfg[target], '--domain', str(cfg['domain'])]
    if action == 'replay':
        return link.main(['send', *common, '--replay', str(HERE/'supply_four.json')])
    if action == 'watch':
        return link.main(['watch', *common])
    options = ['--source-revision', str(args.source_revision)] if args.source_revision is not None else []
    link.main(['forward', *common, '--db', str(inbox), '--source-ip', cfg['nero'],
               '--revision', str(args.revision), '--decision', args.decision, *options])


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except (ImportError, RuntimeError, OSError, sqlite3.Error, *link.BAD_DATA) as error:
        print('FAIL:', error, file=sys.stderr)
        sys.exit(1)
