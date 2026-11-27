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

"""Arka plan isinin ve arka planda yapilan poz aramasinin birim testleri."""

import threading
import time

from agv_manager.core.background import BackgroundJob


def _wait(job: BackgroundJob) -> tuple:
    """Is bitene kadar (en fazla 2 s) bekleyip sonucu dondurur."""
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        done = job.take()
        if done is not None:
            return done
        time.sleep(0.005)
    raise AssertionError('is bitmedi')


def test_running_job_does_not_block_the_caller() -> None:
    """Hesap surerken cagiran donmeli; sonuc bir kez alinir."""
    job, release = BackgroundJob(), threading.Event()
    job.start(lambda: release.wait(2.0) and 'sonuc', 'baglam')
    started_s = time.monotonic()
    assert job.take() is None and job.is_pending
    assert time.monotonic() - started_s < 0.5
    release.set()
    assert _wait(job) == ('sonuc', None, 'baglam')
    assert job.take() is None and not job.is_pending
    job.shut_down()


def test_cancelled_job_result_is_dropped_and_error_is_reported() -> None:
    """Iptal edilen isin sonucu gelmez; hata deger olarak doner."""
    job = BackgroundJob()
    job.start(lambda: 'eski', 1)
    job.cancel()
    assert job.take() is None
    job.start(lambda: 1 / 0, 2)
    result, error, context = _wait(job)
    assert result is None and isinstance(error, ZeroDivisionError) and context == 2
    job.shut_down()
