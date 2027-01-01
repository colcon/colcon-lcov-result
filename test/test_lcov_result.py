# Copyright 2026 colcon-lcov-result contributors
# Licensed under the Apache License, Version 2.0

from types import SimpleNamespace
from unittest.mock import patch

from colcon_lcov_result.verb import lcov_result
import pytest


@pytest.mark.parametrize('filters, verbose', [
    (None, False),
    ([], False),
    (None, True),
    (['*/test/*'], False),
])
def test_total_summary(tmp_path, filters, verbose):
    pkg = SimpleNamespace(name='example', type='cmake')
    build = tmp_path / 'build'
    (build / pkg.name).mkdir(parents=True)
    report = build / pkg.name / 'coverage.info'
    report.write_text('SF:example.cpp\nDA:1,1\nend_of_record\n')
    total = tmp_path / 'lcov' / 'total_coverage.info'
    args = SimpleNamespace(
        build_base=build, lcov_base=total.parent, lcov_config_file='lcovrc',
        zero_counters=False, initial=False, base_paths=[], filter=filters, verbose=verbose)
    verb = lcov_result.LcovResultVerb()

    with patch.object(verb, '_get_gcc_packages', return_value=[pkg]), \
        patch.object(lcov_result, 'execute_jobs', return_value=0), \
        patch.object(lcov_result, 'GENHTML_EXECUTABLE', 'genhtml'), \
            patch('subprocess.run') as run:
        run.return_value.returncode = 0
        # The filter step backs up the file normally written by lcov.
        total.parent.mkdir()
        total.write_text(report.read_text())
        assert verb.main(context=SimpleNamespace(args=args)) == 0

    commands = [call[0][0] for call in run.call_args_list]
    assert '--add-tracefile' in commands[0]
    if filters:
        assert '--remove' in commands[1]
    assert [cmd[-1] for cmd in commands if '--summary' in cmd] == [str(total)]
    assert '--summary' in commands[-2]
    assert commands[-1][0] == 'genhtml'
