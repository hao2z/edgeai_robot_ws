"""Operator CLI for R1 Edge Node Stage 1 upload, Stage 2 control, and Stage 3 English instructions."""
import argparse
import json
from pathlib import Path
import sys

from .edge_io import http_json, pack_stage1_bundle


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--edge-url', default='http://127.0.0.1:18995',
                        help='R1 Edge Coordinator base URL (direct or SSH-tunneled)')
    sub = parser.add_subparsers(dest='cmd', required=True)

    sub.add_parser('status', help='Show current Edge Node stage, fleet states, and task counts')

    up = sub.add_parser('upload-stage1', help='Upload frozen Stage 1 bundle to R1 Edge Node')
    up.add_argument('--handover', required=True, type=Path, help='Stage 1 handover directory or handover.json')
    up.add_argument('--standby-poses', default=None,
                    help='Optional JSON string or file mapping standby robots (robot_2..4) to [x, y, yaw]')

    s2 = sub.add_parser('start-stage2', help='Initialize automatic Stage 2 planning & coordination on R1')
    s2.add_argument('--planner-radius', type=float, default=0.30)
    s2.add_argument('--headway', type=float, default=8.0)
    s2.add_argument('--center-offset-x', type=float, default=0.0,
                    help='0.0 for Gazebo base_footprint / base-center telemetry; -0.08 for raw base_link')

    sub.add_parser('finish-stage2', help='Freeze and export Stage 2 submission CSVs on R1')

    s3 = sub.add_parser('start-stage3', help='Initialize Stage 3 live-LLM dynamic rescue planner on R1')
    s3.add_argument('--planner-radius', type=float, default=0.30)
    s3.add_argument('--headway', type=float, default=8.0)

    inst = sub.add_parser('instruct', help='Send an unmodified English instruction to R1 Qwen3 LLM')
    inst.add_argument('english', nargs='?', default=None,
                      help='Raw English instruction text (omit for interactive Stage 3 prompt loop)')
    inst.add_argument('--event-id', default=None)

    sub.add_parser('finish-stage3', help='Freeze and export all 5 Stage 3 submission files on R1')

    args = parser.parse_args()
    base = args.edge_url.rstrip('/')

    if args.cmd == 'status':
        resp = http_json(base + '/status')
        print(json.dumps(resp, indent=2))
        return

    if args.cmd == 'upload-stage1':
        standby = {}
        if args.standby_poses:
            p = Path(args.standby_poses)
            standby = json.loads(p.read_text(encoding='utf-8')) if p.is_file() else json.loads(args.standby_poses)
        payload = pack_stage1_bundle(args.handover, standby_poses=standby)
        resp = http_json(base + '/stage1/upload', payload)
        print(json.dumps(resp, indent=2))
        return

    if args.cmd == 'start-stage2':
        resp = http_json(base + '/stage2/start', dict(
            global_planner_radius_m=args.planner_radius,
            cooperative_headway_s=args.headway,
            center_offset_x=args.center_offset_x,
        ))
        print(json.dumps(resp, indent=2))
        return

    if args.cmd == 'finish-stage2':
        resp = http_json(base + '/stage2/finish', {})
        print(json.dumps(resp, indent=2))
        return

    if args.cmd == 'start-stage3':
        resp = http_json(base + '/stage3/start', dict(
            global_planner_radius_m=args.planner_radius,
            cooperative_headway_s=args.headway,
        ))
        print(json.dumps(resp, indent=2))
        return

    if args.cmd == 'instruct':
        if args.english:
            resp = http_json(base + '/stage3/instruct', dict(
                english=args.english, event_id=args.event_id
            ), timeout=60.0)
            print(json.dumps(resp, indent=2))
            if not resp.get('ok', False):
                sys.exit(1)
            return
        print('Stage 3 Interactive English Instruction Console (Ctrl-D or "quit" to exit):', flush=True)
        while True:
            try:
                line = input('Stage3> ').strip()
            except EOFError:
                break
            if not line:
                continue
            if line.lower() in ('quit', 'exit'):
                break
            resp = http_json(base + '/stage3/instruct', dict(english=line), timeout=60.0)
            print(json.dumps(resp, indent=2), flush=True)
        return

    if args.cmd == 'finish-stage3':
        resp = http_json(base + '/stage3/finish', {})
        print(json.dumps(resp, indent=2))
        return


if __name__ == '__main__':
    main()
