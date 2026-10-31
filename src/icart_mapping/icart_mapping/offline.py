"""保存ログのRTK評価と完成地図のルート生成を実行するCLI。"""
import argparse
from datetime import datetime
import json
from pathlib import Path
import uuid

from .route_generation import build_route, validate_route_result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=['rtk', 'route', 'widths', 'check'])
    parser.add_argument('--source-result')
    parser.add_argument('--bag'); parser.add_argument('--map'); parser.add_argument('--session')
    parser.add_argument('--output-root', required=True)
    args = parser.parse_args()
    if args.operation == 'check':
        from icart_mapping.job import check_runtime
        print(json.dumps(dict(issues=check_runtime()), ensure_ascii=False), flush=True)
        return
    root = Path(args.output_root).expanduser().resolve()
    root.mkdir(parents=True, exist_ok=True)
    output = root/(args.operation+'_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6])
    if args.operation == 'rtk':
        from icart_mapping.rtk_report import export_report
        export_report(args.bag, output)
    elif args.operation == 'widths':
        _, data = validate_route_result(args.source_result)
        build_route(data['map_manifest'], Path(args.source_result)/'session', output, apply_widths=True)
    else:
        build_route(args.map, args.session, output)
    print(json.dumps(dict(output=str(output)), ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()
