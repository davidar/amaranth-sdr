# SPDX-License-Identifier: MIT
"""Tests marked `formal` (SymbiYosys runs) run only when selected: pytest -m formal formal."""
import os

import pytest

from . import sby


def pytest_configure(config):
    config.addinivalue_line("markers", "formal: SymbiYosys proofs (run with -m formal)")


def pytest_collection_modifyitems(config, items):
    selected = "formal" in (config.getoption("-m") or "")
    have = sby.have_tools("z3")
    for item in items:
        if "formal" not in item.keywords:
            continue
        if not selected:
            item.add_marker(pytest.mark.skip(reason="formal test: select with -m formal"))
        elif not have:
            item.add_marker(pytest.mark.skip(reason="sby or z3 not found on PATH"))


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    """With FORMAL_REQUIRE_TOOLS set (CI), a skipped test fails: a missing tool must not look like a pass."""
    outcome = yield
    report = outcome.get_result()
    if os.environ.get("FORMAL_REQUIRE_TOOLS") and report.skipped:
        why = report.longrepr[2] if isinstance(report.longrepr, tuple) else str(report.longrepr)
        report.outcome = "failed"
        report.longrepr = f"FORMAL_REQUIRE_TOOLS is set and this test was skipped: {why}"
