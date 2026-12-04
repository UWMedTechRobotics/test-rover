"""Start / stop the drive layer (drive.launch.py) for the browser page.

With the systemd units installed (nav2_ws/systemd/install.sh) it runs `sudo -n systemctl start
rover-drive` (real DAC) or `rover-drive-dryrun` (mock DAC); /etc/sudoers.d/rover-drive allows
exactly those starts and stops and nothing else (Ubuntu 22.04's polkit 0.105 cannot limit a rule
to named units).
Without them it runs `ros2 launch truck_hw drive.launch.py` as a child process that dies with
truck_viz (PR_SET_PDEATHSIG), so a crashed page never leaves Nav2 and the pot driver orphaned.

All calls return at once; the work runs on ONE long-lived worker thread: PR_SET_PDEATHSIG fires
when the *thread* that started the child exits, so a per-call thread would kill Nav2 a second later.
state(): off / starting / stopping / running.
"""
import queue
import os
import signal
import subprocess
import threading
import time

UNITS = {'real': 'rover-drive.service', 'dryrun': 'rover-drive-dryrun.service'}


def _die_with_parent():
    try:
        import ctypes
        ctypes.CDLL('libc.so.6').prctl(1, signal.SIGINT)   # PR_SET_PDEATHSIG
    except OSError:
        pass


def _systemctl(*args, timeout=30, sudo=False):
    cmd = (['sudo', '-n'] if sudo else []) + ['/usr/bin/systemctl', '--no-ask-password', *args]
    return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)


def systemd_units_installed():
    try:
        return _systemctl('cat', UNITS['real'], timeout=5).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


class StackControl:
    def __init__(self, launch_cmd=('ros2', 'launch', 'truck_hw', 'drive.launch.py'), use_systemd=None):
        self.launch_cmd = list(launch_cmd)
        self.systemd = systemd_units_installed() if use_systemd is None else use_systemd
        self.proc = None
        self.busy = None            # 'starting' / 'stopping' while a thread works
        self.dry_run = False
        self.error = ''
        self.active = None         # systemd: cached instance that is active (polled)
        self.lock = threading.Lock()
        self.jobs = queue.Queue()
        threading.Thread(target=self._worker, daemon=True).start()
        if self.systemd:
            threading.Thread(target=self._poll_systemd, daemon=True).start()

    # ---------- queries ----------
    def running(self):
        if self.systemd:
            return self.active is not None
        return self.proc is not None and self.proc.poll() is None

    def state(self):
        if self.busy == 'stopping':
            return 'stopping'
        return 'running' if self.running() else (self.busy or 'off')

    # ---------- actions ----------
    def start(self, dry_run):
        with self.lock:
            if self.busy or self.running():
                return False, 'already ' + (self.busy or 'running')
            self.busy, self.dry_run, self.error = 'starting', bool(dry_run), ''
        self.jobs.put(self._start)
        return True, 'starting'

    def stop(self):
        with self.lock:
            if self.busy == 'stopping' or not self.running():
                return False, 'not running'
            self.busy = 'stopping'
        self.jobs.put(self._stop)
        return True, 'stopping'

    # ---------- worker thread ----------
    def _worker(self):
        while True:
            self.jobs.get()()

    def _start(self):
        try:
            if self.systemd:
                r = _systemctl('start', UNITS['dryrun' if self.dry_run else 'real'], sudo=True)
                if r.returncode:
                    self.error = (r.stderr or r.stdout).strip()[-300:]
                self._refresh()
            else:
                cmd = self.launch_cmd + (['backend:=mock'] if self.dry_run else [])
                self.proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                             stderr=subprocess.DEVNULL, start_new_session=True,
                                             preexec_fn=_die_with_parent)
                time.sleep(1.0)
                if self.proc.poll() is not None:
                    self.error = f'drive launch exited with {self.proc.returncode}'
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.error = str(exc)
        finally:
            self.busy = None

    def _stop(self):
        try:
            if self.systemd:
                for unit in UNITS.values():
                    _systemctl('stop', unit, timeout=40, sudo=True)
                self._refresh()
            elif self.proc is not None:
                # SIGINT like Ctrl+C: the pot driver writes neutral on the way out
                for sig, wait in ((signal.SIGINT, 20), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
                    try:
                        os.killpg(self.proc.pid, sig)
                    except ProcessLookupError:
                        break
                    try:
                        self.proc.wait(timeout=wait)
                        break
                    except subprocess.TimeoutExpired:
                        continue
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.error = str(exc)
        finally:
            self.busy = None

    def _refresh(self):
        active = None
        for inst, unit in UNITS.items():
            try:
                if _systemctl('is-active', '--quiet', unit, timeout=5).returncode == 0:
                    active = inst
            except (OSError, subprocess.TimeoutExpired):
                pass
        self.active = active
        if active:
            self.dry_run = active == 'dryrun'

    def _poll_systemd(self):
        while True:
            self._refresh()
            time.sleep(1.0)
