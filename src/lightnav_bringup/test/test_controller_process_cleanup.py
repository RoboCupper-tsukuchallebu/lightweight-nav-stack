import select
import signal
import subprocess
import sys

import pytest
import test_zz_align_heading_closed_loop as closed_loop


@pytest.mark.parametrize("ignores_termination", [False, True])
def test_cleanup_reaps_the_controller_even_if_it_ignores_sigterm(ignores_termination, recwarn, monkeypatch):
    child_program = (
        "import signal, sys, time; "
        "signal.signal(signal.SIGTERM, signal.SIG_IGN if sys.argv[1] == 'ignore' else signal.SIG_DFL); "
        "print('ready', flush=True); time.sleep(60)"
    )
    with subprocess.Popen(
        [sys.executable, "-c", child_program, "ignore" if ignores_termination else "default"],
        stdout=subprocess.PIPE,
        text=True,
    ) as controller:
        try:
            readable_streams, _, _ = select.select([controller.stdout], [], [], 5.0)
            assert readable_streams, "test child did not signal readiness"
            assert controller.stdout.readline() == "ready\n"
            if ignores_termination:
                monkeypatch.setattr(closed_loop, "CONTROLLER_EXIT_TIMEOUT_S", 0.1)
                with pytest.warns(RuntimeWarning, match="controller_node did not exit after SIGTERM"):
                    closed_loop.stop_controller_process(controller)
                assert controller.returncode == -signal.SIGKILL
            else:
                closed_loop.stop_controller_process(controller)
                assert controller.returncode == -signal.SIGTERM
                assert not recwarn
            assert controller.poll() is not None
        finally:
            if controller.poll() is None:
                controller.kill()
                controller.wait()
