"""Extract Ubuntu's signed-repository TTS packages locally; no sudo or OS changes."""
import argparse
from pathlib import Path
import subprocess
import tempfile

PACKAGES = ('open-jtalk', 'libhtsengine1', 'open-jtalk-mecab-naist-jdic',
            'hts-voice-nitech-jp-atr503-m001')
DEFAULT_RUNTIME = Path.home()/'.local/share/robot_voice/runtime'


def prepare(output):
    output = Path(output).expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='robot-voice-packages-') as temp:
        # apt verifies downloaded packages against the configured repository metadata.
        subprocess.run(['apt-get', 'download', *PACKAGES], cwd=temp, check=True)
        for package in sorted(Path(temp).glob('*.deb')):
            subprocess.run(['dpkg-deb', '--extract', str(package), str(output)], check=True)
    print(f'日本語音声ランタイムを配置しました: {output}')
    print('ライセンスと著作権表示: runtime/usr/share/doc/ の各パッケージ')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=DEFAULT_RUNTIME)
    prepare(parser.parse_args().output)


if __name__ == '__main__':
    main()
