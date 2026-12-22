# Copyright 2026 agv
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Tarayici kodunun DOM'suz cekirdegini Node ile test eder; Node yoksa atlanir."""

from pathlib import Path
import shutil
import subprocess

import pytest

JS_TEST_DIR = Path(__file__).resolve().parents[1] / 'js'


@pytest.mark.skipif(shutil.which('node') is None, reason='node kurulu degil')
def test_js_core() -> None:
    """test/js altindaki node:test dosyalari gecer."""
    files = sorted(str(path) for path in JS_TEST_DIR.rglob('*.test.mjs'))
    result = subprocess.run(
        ['node', '--test', *files], capture_output=True, text=True, timeout=120)
    assert result.returncode == 0, result.stdout + result.stderr
