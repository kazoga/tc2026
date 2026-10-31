"""外部ツール向けの互換入口。処理の実体は用途別モジュールへ委譲する。"""
from .offline import main
from .recording_context import map_inputs, session_files
from .route_generation import build_route, route_rows, validate_route_result

__all__ = ['main', 'map_inputs', 'session_files', 'build_route', 'route_rows', 'validate_route_result']

if __name__ == '__main__':
    main()
