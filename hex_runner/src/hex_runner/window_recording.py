"""X11 window recording, independent of the simulator and ROS control loops."""

from dataclasses import dataclass, field, replace
from datetime import datetime
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import tempfile
from threading import Event, RLock, Thread
import time

import yaml


class RecordingError(RuntimeError):
    pass


def parse_video_size(value):
    """An empty size keeps the window resolution; explicit H.264 sizes are even."""
    text = str(value).strip().lower() if value is not None else ''
    if text in ('', 'source'):
        return None
    match = re.fullmatch(r'([1-9]\d*)x([1-9]\d*)', text)
    if match:
        width, height = map(int, match.groups())
        if width % 2 == 0 and height % 2 == 0:
            return width, height
    raise ValueError('video size must be WIDTHxHEIGHT with positive even dimensions, '
                     'or empty/source for the original window size')


def recording_directory(runner_config, data_root='', override=''):
    """Use the runner's workspace/data_root convention without loading an expert."""
    if override:
        return Path(override).expanduser().resolve()
    if data_root:
        return Path(data_root).expanduser().resolve() / 'videos'
    filename = Path(runner_config).expanduser().resolve()
    data = yaml.safe_load(filename.read_text())
    root = str(data.get('workspace_root', '../../..'))
    if root.startswith('package://'):
        import rospkg
        package, relative = root[10:].split('/', 1)
        workspace = Path(rospkg.RosPack().get_path(package)) / relative
    else:
        workspace = filename.parent / Path(root).expanduser()
    return workspace.resolve() / 'data' / 'videos'


def _command(arguments):
    try:
        result = subprocess.run(arguments, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                text=True, timeout=3, env=dict(os.environ, LC_ALL='C'))
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise RecordingError('{}: {}'.format(arguments[0], exc)) from exc
    if result.returncode:
        raise RecordingError('{}: {}'.format(arguments[0], result.stderr.strip()))
    return result.stdout


@dataclass(frozen=True)
class Window:
    id: int
    title: str = ''
    width: int = 0
    height: int = 0
    x: int = None
    y: int = None


class WindowFinder:
    def windows(self):
        # Prefer managed client windows so WM frames and child widgets aren't
        # confused with the actual SDL/Qt client. Fall back for minimal WMs.
        listing = _command(['xprop', '-root', '_NET_CLIENT_LIST'])
        ids = re.findall(r'0x[0-9a-fA-F]+', listing)
        if not ids:
            listing = _command(['xwininfo', '-root', '-tree'])
            ids = re.findall(r'^\s*(0x[0-9a-fA-F]+)\s', listing, re.MULTILINE)
        windows = []
        for value in dict.fromkeys(ids):
            try:
                props = _command(['xprop', '-id', value, '_NET_WM_NAME', 'WM_NAME'])
            except RecordingError:
                continue  # A window can disappear during enumeration.
            title = re.search(r'^(?:_NET_WM_NAME|WM_NAME)\([^)]*\)\s*=\s*"(.*)"',
                              props, re.MULTILINE)
            windows.append(Window(int(value, 16), title.group(1) if title else ''))
        return windows

    def geometry(self, window):
        info = _command(['xwininfo', '-id', hex(window.id)])
        if not re.search(r'Map State:\s+IsViewable', info):
            raise RecordingError('window {} is not visible (possibly minimized)'.format(hex(window.id)))
        width = re.search(r'^\s*Width:\s+(\d+)', info, re.MULTILINE)
        height = re.search(r'^\s*Height:\s+(\d+)', info, re.MULTILINE)
        x = re.search(r'Absolute upper-left X:\s+(-?\d+)', info)
        y = re.search(r'Absolute upper-left Y:\s+(-?\d+)', info)
        if not width or not height or min(int(width.group(1)), int(height.group(1))) <= 0:
            raise RecordingError('cannot determine window size: {}'.format(hex(window.id)))
        return replace(window, width=int(width.group(1)), height=int(height.group(1)),
                       x=int(x.group(1)) if x else None, y=int(y.group(1)) if y else None)

    def desktop_size(self):
        info = _command(['xwininfo', '-root'])
        width = re.search(r'^\s*Width:\s+(\d+)', info, re.MULTILINE)
        height = re.search(r'^\s*Height:\s+(\d+)', info, re.MULTILINE)
        if not width or not height:
            raise RecordingError('cannot determine X11 desktop size')
        return int(width.group(1)), int(height.group(1))

    def select(self, windows, label, title_pattern, explicit_id=''):
        if explicit_id not in ('', None, 0):
            try:
                value = int(str(explicit_id), 0)
            except ValueError as exc:
                raise RecordingError('{} window ID must be decimal or hexadecimal'.format(label)) from exc
            if value <= 0:
                raise RecordingError('{} window ID must be positive'.format(label))
            return self.geometry(Window(value, label))
        candidates = [w for w in windows if re.search(title_pattern, w.title, re.IGNORECASE)]
        visible = []
        for window in candidates:
            try:
                visible.append(self.geometry(window))
            except RecordingError:
                continue
        if len(visible) != 1:
            found = ', '.join('{} {!r}'.format(hex(w.id), w.title) for w in visible) or 'none'
            raise RecordingError('{}: expected one visible window, found {} ({}); '
                                 'set ~{}_window_id explicitly if needed'.format(label, len(visible), found, label))
        return visible[0]


@dataclass
class _Stream:
    name: str
    process: object
    log: object
    first_frame: Event = field(default_factory=Event)
    reader: object = None
    progress: dict = field(default_factory=dict)


class WindowRecorder:
    def __init__(self, directory, fps=25, finder=None,
                 viewer_window_id='', camera_window_id='', log_error=None,
                 startup_timeout=5, stop_timeout=5, interrupt_timeout=2,
                 encoding_threads=0, viewer_video_size='', camera_video_size=''):
        self.directory = Path(directory)
        self.fps = float(fps)
        if not math.isfinite(self.fps) or self.fps <= 0:
            raise ValueError('recording_fps must be finite and positive')
        if type(encoding_threads) is not int or encoding_threads < 0:
            raise ValueError('encoding_threads must be a nonnegative integer (0 means automatic)')
        self.encoding_threads = encoding_threads
        self.video_sizes = {'viewer': parse_video_size(viewer_video_size),
                            'follow_camera': parse_video_size(camera_video_size)}
        self.finder = finder or WindowFinder()
        self.window_ids = (viewer_window_id, camera_window_id)
        self.log_error = log_error or (lambda message: None)
        self.startup_timeout = startup_timeout
        self.stop_timeout = stop_timeout
        self.interrupt_timeout = interrupt_timeout
        self.last_directory = None
        self.last_error = ''
        self._capture_mode = 'window'
        self._streams = []
        self._lock = RLock()
        self._closed = False
        self._monitor_stop = Event()
        self._monitor = Thread(target=self._watch, name='window-recording-monitor', daemon=True)
        self._monitor.start()

    def _preflight(self):
        if not os.environ.get('DISPLAY'):
            raise RecordingError('DISPLAY is unset; window recording requires an accessible X11 desktop')
        if os.environ.get('XDG_SESSION_TYPE', '').lower() == 'wayland':
            raise RecordingError('window recording requires an X11 desktop session')
        for executable in ('ffmpeg', 'xwininfo', 'xprop'):
            if shutil.which(executable) is None:
                raise RecordingError('missing {}; install ffmpeg and x11-utils'.format(executable))
        help_text = _command(['ffmpeg', '-hide_banner', '-h', 'demuxer=x11grab'])
        mode = 'window' if 'window_id' in help_text else 'region'
        if mode == 'region' and not all(option in help_text for option in
                                         ('grab_x', 'grab_y', 'video_size', 'framerate')):
            raise RecordingError('this FFmpeg build does not support X11 region capture (x11grab)')
        if 'libx264' not in _command(['ffmpeg', '-hide_banner', '-encoders']):
            raise RecordingError('this FFmpeg build does not provide the libx264 encoder')
        return mode

    def _paths(self):
        if self.last_directory is None:
            return ''
        return 'viewer={0}/viewer.mp4; follow_camera={0}/follow_camera.mp4; logs={0}'.format(self.last_directory)

    @staticmethod
    def _read_progress(stream):
        for line in stream.process.stdout:
            key, _, value = line.strip().partition('=')
            if key in ('frame', 'fps', 'speed', 'dup_frames', 'drop_frames', 'out_time_ms'):
                stream.progress[key] = value
            if key == 'frame':
                try:
                    if int(value) > 0:
                        stream.first_frame.set()
                except ValueError:
                    pass

    def _spawn(self, name, window):
        output = self.last_directory / (name + '.mp4')
        log = (self.last_directory / (name + '.ffmpeg.log')).open('wb')
        target = self.video_sizes[name]
        if target is None:
            output_width, output_height = (window.width + 1) // 2 * 2, (window.height + 1) // 2 * 2
            video_filter = 'pad=ceil(iw/2)*2:ceil(ih/2)*2'
        else:
            output_width, output_height = target
            ratio = min(output_width / window.width, output_height / window.height)
            width = max(2, min(output_width, int(window.width * ratio / 2) * 2))
            height = max(2, min(output_height, int(window.height * ratio / 2) * 2))
            # Compute even sizes here: FFmpeg 4.2 lacks scale's force_divisible_by.
            video_filter = ('scale={}:{}:flags=fast_bilinear,'
                            'pad={}:{}:(ow-iw)/2:(oh-ih)/2,setsar=1').format(
                                width, height, output_width, output_height)
        log.write(('capture={} window={} title={!r} size={}x{} position={},{} '
                   'target_fps={} encoding_threads={} output_size={}x{} vsync=vfr\n'.format(
            self._capture_mode, hex(window.id), window.title, window.width, window.height,
            window.x, window.y, self.fps, self.encoding_threads,
            output_width, output_height)).encode())
        log.flush()
        capture = (['-window_id', str(window.id)] if self._capture_mode == 'window' else
                   ['-grab_x', str(window.x), '-grab_y', str(window.y)])
        arguments = [
            'ffmpeg', '-hide_banner', '-loglevel', 'info', '-nostats', '-n',
            '-progress', 'pipe:1', '-f', 'x11grab', '-framerate', str(self.fps),
            '-draw_mouse', '0',
        ] + capture + [
            '-video_size', '{}x{}'.format(window.width, window.height),
            '-i', os.environ['DISPLAY'], '-an',
            '-vf', video_filter,
            '-c:v', 'libx264', '-preset', 'ultrafast', '-crf', '23',
            '-pix_fmt', 'yuv420p', '-threads', str(self.encoding_threads),
            '-vsync', 'vfr', str(output),
        ]
        try:
            process = subprocess.Popen(arguments, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                       stderr=log, text=True, bufsize=1, start_new_session=True)
        except OSError:
            log.close()
            raise
        stream = _Stream(name, process, log)
        self._streams.append(stream)
        stream.reader = Thread(target=self._read_progress, args=(stream,), daemon=True)
        stream.reader.start()

    def _start(self):
        self._capture_mode = 'region' if self._preflight() == 'region' else 'window'
        windows = self.finder.windows()
        viewer = self.finder.select(windows, 'viewer', r'isaac\s*gym', self.window_ids[0])
        camera = self.finder.select(windows, 'camera',
                                    r'rqt|image.?view|/hex/sim/follow_camera/image_raw', self.window_ids[1])
        if viewer.id == camera.id:
            raise RecordingError('viewer and camera must be different windows')
        if self._capture_mode == 'region':
            desktop_width, desktop_height = self.finder.desktop_size()
            for name, window in (('viewer', viewer), ('camera', camera)):
                if window.x is None or window.y is None:
                    raise RecordingError('cannot determine {} window desktop position'.format(name))
                if (min(window.x, window.y) < 0 or window.x + window.width > desktop_width
                        or window.y + window.height > desktop_height):
                    raise RecordingError('{} window must be fully inside the X11 desktop'.format(name))
        self.directory.mkdir(parents=True, exist_ok=True)
        prefix = datetime.now().strftime('%Y%m%d_%H%M%S_')
        self.last_directory = Path(tempfile.mkdtemp(prefix=prefix, dir=str(self.directory)))
        self.last_error = ''
        self._spawn('viewer', viewer)
        self._spawn('follow_camera', camera)
        deadline = time.monotonic() + self.startup_timeout
        while True:
            for stream in self._streams:
                code = stream.process.poll()
                if code is not None:
                    raise RecordingError('{} exited during startup (code {})'.format(stream.name, code))
            if all(stream.first_frame.is_set() for stream in self._streams):
                return
            if time.monotonic() >= deadline:
                raise RecordingError('timed out waiting for both recorders to produce video frames')
            time.sleep(.05)

    def _wait_all(self, seconds):
        deadline = time.monotonic() + seconds
        while any(s.process.poll() is None for s in self._streams):
            if time.monotonic() >= deadline:
                return False
            time.sleep(.05)
        return True

    def _signal_alive(self, signum):
        for stream in self._streams:
            if stream.process.poll() is None:
                try:
                    os.killpg(stream.process.pid, signum)
                except ProcessLookupError:
                    pass

    def _finish(self, error=''):
        for stream in self._streams:
            if stream.process.poll() is None:
                try:
                    stream.process.stdin.write('q\n')
                    stream.process.stdin.flush()
                except (BrokenPipeError, OSError):
                    pass
        if not self._wait_all(self.stop_timeout):
            error = error or 'recorders did not finalize within {} seconds'.format(self.stop_timeout)
            self._signal_alive(signal.SIGINT)
            if not self._wait_all(self.interrupt_timeout):
                self._signal_alive(signal.SIGKILL)
        for stream in self._streams:
            try:
                stream.process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                error = error or '{} could not be reaped after SIGKILL'.format(stream.name)
                continue
            if stream.process.returncode != 0:
                error = error or '{} exited with code {}'.format(stream.name, stream.process.returncode)
            stream.reader.join(timeout=1)
            for pipe in (stream.process.stdin, stream.process.stdout):
                try:
                    pipe.close()
                except OSError:
                    pass
            if stream.progress:
                summary = ' '.join('{}={}'.format(key, value) for key, value in stream.progress.items())
                stream.log.write(('\nlast_progress: ' + summary + '\n').encode())
            stream.log.close()
        self._streams = []
        self.last_error = error
        if error:
            self.log_error('window recording failed: {}; {}'.format(error, self._paths()))

    def _check_health(self):
        for stream in self._streams:
            code = stream.process.poll()
            if code is not None:
                self._finish('{} exited unexpectedly (code {})'.format(stream.name, code))
                break

    def _watch(self):
        while not self._monitor_stop.wait(.2):
            with self._lock:
                self._check_health()

    def set_recording(self, enabled, window_ids=None):
        with self._lock:
            if self._closed:
                return False, 'recorder has shut down'
            self._check_health()
            if enabled:
                if self._streams:
                    return True, 'already recording; ' + self._paths()
                try:
                    if window_ids is not None:
                        self.window_ids = window_ids
                    self._start()
                except (RecordingError, OSError, ValueError) as exc:
                    self._finish(str(exc))
                    return False, '{}; {}'.format(self.last_error, self._paths())
                return True, 'recording started (capture={}); {}'.format(self._capture_mode, self._paths())
            if self._streams:
                self._finish()
                if not self.last_error:
                    return True, 'saved; ' + self._paths()
            if self.last_error:
                return False, '{}; files may be incomplete; {}'.format(self.last_error, self._paths())
            return True, 'already stopped; ' + self._paths()

    def close(self):
        self._monitor_stop.set()
        with self._lock:
            if self._closed:
                return
            self._closed = True
            if self._streams:
                self._finish()
        self._monitor.join(timeout=1)
