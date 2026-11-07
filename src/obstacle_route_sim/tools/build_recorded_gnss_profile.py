#!/usr/bin/env python3
"""地図成果物から実録 GNSS 品質 profile JSON を新規生成する."""
import argparse
import json
from pathlib import Path

from recorded_gnss_core import build_profile


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--max-time-delta-s', type=float, default=.2)
    parser.add_argument('--coverage-radius-m', type=float, default=1.)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('出力先は新規ファイルが必要')
    profile = build_profile(args.manifest, max_time_delta_s=args.max_time_delta_s,
                            coverage_radius_m=args.coverage_radius_m)
    payload = json.dumps(profile, ensure_ascii=False, allow_nan=False, indent=2) + '\n'
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x', encoding='utf-8') as stream:
        stream.write(payload)
    print(json.dumps(dict(output=str(args.output.resolve()), **profile['summary']), ensure_ascii=False))


if __name__ == '__main__':
    main()
