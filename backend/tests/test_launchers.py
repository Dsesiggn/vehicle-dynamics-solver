"""Check the user-facing setup and loopback launchers without touching an installed environment."""
import contextlib
import io
from pathlib import Path
import runpy
import subprocess
import sys
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]


class LauncherTests(unittest.TestCase):
    def test_setup_creates_or_reuses_the_project_venv_and_propagates_install_errors(self):
        environment = ROOT / ".venv-hybrid"
        interpreter = environment / ("Scripts/python.exe" if sys.platform == "win32" else "bin/python")
        expected = [str(interpreter), "-m", "pip", "install", "--no-cache-dir", "-r",
                    str(ROOT / "backend/requirements-dev.txt")]
        cfg = environment / "pyvenv.cfg"
        exists = Path.exists
        for installed, failure in [(False, False), (True, False), (True, True)]:
            with self.subTest(installed=installed, failure=failure):
                def exists_for_case(path):
                    return installed if path == cfg else exists(path)

                output = io.StringIO()
                with patch.object(Path, "exists", exists_for_case), patch("venv.EnvBuilder") as builder, \
                     patch("subprocess.run") as install, contextlib.redirect_stdout(output):
                    if failure:
                        install.side_effect = subprocess.CalledProcessError(1, expected)
                        with self.assertRaises(subprocess.CalledProcessError):
                            runpy.run_path(str(ROOT / "setup_hybrid.py"), run_name="__main__")
                    else:
                        runpy.run_path(str(ROOT / "setup_hybrid.py"), run_name="__main__")
                    if installed:
                        builder.assert_not_called()
                    else:
                        builder.assert_called_once_with(with_pip=True)
                        builder.return_value.create.assert_called_once_with(environment)
                    install.assert_called_once_with(expected, check=True)
                    self.assertEqual("Setup complete" in output.getvalue(), not failure)

    def test_open_waits_for_this_loopback_server_and_abandons_failed_startup(self):
        for shutting_down in (False, True):
            with self.subTest(shutting_down=shutting_down):
                events = []
                server = Mock(started=False, should_exit=shutting_down)
                def start_listening(_seconds):
                    events.append("waited for bind")
                    server.started = True

                with patch.object(sys, "path", list(sys.path)), \
                     patch.object(sys, "argv", ["run_hybrid.py", "--host", "127.0.0.1", "--port", "8891", "--open"]), \
                     patch("uvicorn.Server", return_value=server) as construct, \
                     patch("threading.Thread") as thread, patch("time.sleep", side_effect=start_listening), \
                     patch("webbrowser.open", side_effect=events.append):
                    # Run the scheduled callback at server startup under deterministic bind/exit conditions.
                    server.run.side_effect = lambda: thread.call_args.kwargs["target"]()
                    runpy.run_path(str(ROOT / "run_hybrid.py"), run_name="__main__")
                    config = construct.call_args.args[0]
                    self.assertEqual((config.host, config.port), ("127.0.0.1", 8891))
                    thread.return_value.start.assert_called_once_with()
                    self.assertEqual(events, [] if shutting_down else ["waited for bind", "http://127.0.0.1:8891/"])
