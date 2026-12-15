# Copyright 2026 Mete Fatih Cırıt
# Licensed under the Apache License, Version 2.0

from types import SimpleNamespace
from unittest.mock import Mock

from colcon_lcov_result.verb import lcov_result
import pytest


@pytest.mark.parametrize('instrumented', [False, True])
def test_missing_tracefile(tmp_path, monkeypatch, instrumented):
    report = tmp_path / 'built' / 'coverage.info'
    report.parent.mkdir()
    report.write_text('SF:source.cpp\nDA:1,1\nend_of_record\n')
    other = tmp_path / 'other'
    other.mkdir()
    if instrumented:
        (other / 'objects').mkdir()
        (other / 'objects' / 'source.cpp.gcno').touch()

    verb = lcov_result.LcovResultVerb()
    packages = [SimpleNamespace(name=name, type='cmake') for name in ('built', 'other')]
    monkeypatch.setattr(verb, '_get_gcc_packages', Mock(return_value=packages))
    monkeypatch.setattr(lcov_result, 'execute_jobs', Mock(return_value=0))
    merge = Mock(return_value=0)
    monkeypatch.setattr(lcov_result, 'lcov_add', merge)
    monkeypatch.setattr(lcov_result, 'GENHTML_EXECUTABLE', 'genhtml')
    monkeypatch.setattr(lcov_result, 'subprocess', Mock())
    lcov_result.subprocess.run.return_value.returncode = 0
    args = SimpleNamespace(
        build_base=str(tmp_path / 'built' / '..'), lcov_base=str(tmp_path / 'lcov'),
        zero_counters=False, initial=False, verbose=False, filter=None,
        lcov_config_file='lcovrc', base_paths=[])
    context = SimpleNamespace(args=args)

    result = verb.main(context=context)
    if instrumented:
        assert result == 1
        merge.assert_not_called()
    else:
        assert result == 0
        merge.assert_called_once_with(
            context, [str(report)], str(tmp_path / 'lcov' / 'total_coverage.info'),
            verbose=False)
