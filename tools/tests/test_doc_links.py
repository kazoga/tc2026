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


def test_nested_virtual_environment_keeps_project_docs_in_scope(tmp_path):
    """ノード隣の仮想環境を除外し、隣接する説明書は検査する。"""
    import check_docs

    sample = tmp_path / 'src' / 'detector' / 'detector'
    dependency = sample / '.venv' / 'lib' / 'dependency'
    dependency.mkdir(parents=True)
    (dependency / 'README.md').write_text('[missing](absent.md)\n', encoding='utf-8')
    (dependency / 'module.py').write_text('dependency = True\n', encoding='utf-8')
    document = sample / 'README.md'
    document.write_text('# Sample\n', encoding='utf-8')
    source = sample / 'sample_node.py'
    source.write_text('sample = True\n', encoding='utf-8')

    assert check_doc_links.collect_markdown_files(tmp_path, []) == [document]
    assert check_docs.iter_docs(tmp_path) == [document]
    assert check_docs.iter_sources(tmp_path) == [source]
