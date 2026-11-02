"""生成物や外部データへのリンクが文書の走査に混入しないことを確認する。"""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import check_doc_links


def test_collect_markdown_skips_external_broken_and_installed_links(tmp_path):
    """外部データは除外し、内部文書は元ファイルで一度だけ検査する。"""
    root = tmp_path / 'repo'
    docs = root / 'docs'
    docs.mkdir(parents=True)
    source = docs / 'guide.md'
    source.write_text('# Guide\n', encoding='utf-8')
    external = tmp_path / 'external.md'
    external.write_text('# External\n', encoding='utf-8')
    (root / 'external.md').symlink_to(external)
    (root / 'broken.md').symlink_to(tmp_path / 'missing.md')
    (root / 'internal.md').symlink_to(source)
    install = root / 'install'
    install.mkdir()
    installed = install / 'guide.md'
    installed.symlink_to(source)

    assert check_doc_links.collect_markdown_files(root, []) == [source]
    assert check_doc_links.collect_markdown_files(root, [installed]) == []
    assert check_doc_links.collect_markdown_files(root, [external]) == []
