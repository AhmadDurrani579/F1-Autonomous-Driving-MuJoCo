#!/usr/bin/env python3
"""Launch Studio and send YOLO detections from its 1 Hz recorder to Studio.

This is an opt-in, visual-only prototype. Frames are written to disk by the
existing recorder. It is not a real-time control channel.
"""
import argparse
import csv
import math
import os
import secrets
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path


def session_dirs(root):
    return {p.resolve() for p in root.glob('session_*') if p.is_dir()}


def latest_row(session):
    try:
        raw = (session / 'frames.csv').read_bytes()
    except FileNotFoundError:
        return None
    end = raw.rfind(b'\n')
    if end < 0:
        return None
    try:
        rows = list(csv.DictReader(raw[:end + 1].decode('utf-8').splitlines()))
        if not rows:
            return None
        row = rows[-1]
        name = row['file']
        seq, timestamp = int(row['sequence']), float(row['simulation_time'])
        width, height = int(row['width']), int(row['height'])
        if (Path(name).name != name or not name.lower().endswith('.ppm') or seq <= 0 or
                not math.isfinite(timestamp) or timestamp < 0 or width <= 0 or height <= 0):
            return None
        return name, seq, timestamp, width, height
    except (ValueError, KeyError, TypeError, UnicodeError, csv.Error):
        return None


def discard_completed_frames(session, through_sequence, after_sequence=0):
    """Delete committed private frames once, retrying any failed deletion.

    The recorder index is ordered by sequence. The returned cursor is scoped
    to this private session and advances only after each successful deletion.
    """
    cursor = after_sequence
    try:
        raw = (session / 'frames.csv').read_bytes()
        end = raw.rfind(b'\n')
        if end < 0:
            return cursor
        previous = 0
        for row in csv.DictReader(raw[:end + 1].decode('utf-8').splitlines()):
            name = row['file']
            seq = int(row['sequence'])
            if seq <= previous:
                raise ValueError('Recorder sequence is not strictly increasing')
            previous = seq
            if seq <= cursor:
                continue
            if seq > through_sequence:
                break
            if Path(name).name != name or not name.lower().endswith('.ppm'):
                raise ValueError(f'Unsafe recorder filename: {name}')
            try:
                (session / name).unlink(missing_ok=True)
            except OSError as error:
                print(f'[F1 YOLO WORKER] temporary frame cleanup failed: {error}', flush=True)
                return cursor
            cursor = seq
    except (OSError, ValueError, KeyError, UnicodeError, csv.Error) as error:
        print(f'[F1 YOLO WORKER] temporary index cleanup skipped: {error}', flush=True)
    return cursor

class IncrementalFrameIndex:
    """Read an append-only private recorder manifest without rescanning history.

    Independent read and cleanup offsets allow retrying failed deletions without
    retaining an unbounded in-memory list or touching an incomplete row.
    """
    HEADER = b'file,sequence,simulation_time,width,height\n'
    MAX_LINE = 2048

    def __init__(self, session):
        self.session = Path(session)
        self.path = self.session / 'frames.csv'
        self.identity = None
        self.read_offset = 0
        self.cleanup_offset = 0
        self.latest_sequence = 0
        self.cleanup_sequence = 0
        self.cached = None
        self.fault = None

    @staticmethod
    def _parse(line):
        row = next(csv.reader([line.decode('utf-8')], strict=True))
        if len(row) != 5:
            raise ValueError('Invalid manifest field count')
        name, seq, timestamp, width, height = row
        seq, timestamp, width, height = int(seq), float(timestamp), int(width), int(height)
        if (Path(name).name != name or not name.lower().endswith('.ppm') or seq <= 0 or
                not math.isfinite(timestamp) or timestamp < 0 or width <= 0 or height <= 0):
            raise ValueError('Invalid manifest entry')
        return name, seq, timestamp, width, height

    def _open_checked(self):
        stream = self.path.open('rb')
        try:
            stat = os.fstat(stream.fileno())
            identity = (stat.st_dev, stat.st_ino)
            if self.identity is None:
                header = stream.readline(self.MAX_LINE + 1)
                if not header.endswith(b'\n'):
                    stream.close()
                    return None
                if header != self.HEADER:
                    raise ValueError('Unexpected recorder manifest header')
                self.identity = identity
                self.read_offset = self.cleanup_offset = stream.tell()
            elif identity != self.identity or stat.st_size < max(self.read_offset, self.cleanup_offset):
                raise ValueError('Recorder manifest changed or was truncated')
            return stream
        except BaseException:
            stream.close()
            raise

    def _line(self, stream):
        line = stream.readline(self.MAX_LINE + 1)
        if not line:
            return None
        if len(line) > self.MAX_LINE:
            raise ValueError('Recorder manifest line too long')
        if not line.endswith(b'\n'):
            return None
        return line

    def _fail(self, error):
        if self.fault is None:
            self.fault = str(error)
            print(f'[F1 YOLO WORKER] incremental index stopped: {error}', flush=True)

    def latest(self):
        if self.fault:
            return None
        try:
            stream = self._open_checked()
            if stream is None:
                return self.cached
            with stream:
                stream.seek(self.read_offset)
                # Limit one poll's work if a backlog arrives at once.
                for _ in range(256):
                    line = self._line(stream)
                    if line is None:
                        break
                    row = self._parse(line)
                    if row[1] <= self.latest_sequence:
                        raise ValueError('Recorder sequence is not strictly increasing')
                    self.cached = row
                    self.latest_sequence = row[1]
                    self.read_offset = stream.tell()
            return self.cached
        except FileNotFoundError:
            return None
        except (OSError, ValueError, KeyError, UnicodeError, csv.Error, StopIteration) as error:
            self._fail(error)
            return None

    def cleanup(self, through_sequence):
        if self.fault:
            return
        try:
            stream = self._open_checked()
            if stream is None:
                return
            with stream:
                stream.seek(self.cleanup_offset)
                # Keep deletion work bounded and leave future entries untouched.
                for _ in range(64):
                    line = self._line(stream)
                    if line is None:
                        break
                    row = self._parse(line)
                    if row[1] <= self.cleanup_sequence:
                        raise ValueError('Recorder sequence is not strictly increasing')
                    if row[1] > through_sequence:
                        break
                    try:
                        (self.session / row[0]).unlink(missing_ok=True)
                    except OSError as error:
                        print(f'[F1 YOLO WORKER] temporary frame cleanup failed: {error}', flush=True)
                        break
                    self.cleanup_sequence = row[1]
                    self.cleanup_offset = stream.tell()
        except FileNotFoundError:
            return
        except (OSError, ValueError, KeyError, UnicodeError, csv.Error, StopIteration) as error:
            self._fail(error)



def make_packet(token, sequence, timestamp, width, height, boxes):
    if len(token) != 32 or any(c not in '0123456789abcdef' for c in token):
        raise ValueError('Invalid session token')
    if sequence <= 0 or not math.isfinite(timestamp) or timestamp < 0 or width <= 0 or height <= 0:
        raise ValueError('Invalid capture metadata')
    if len(boxes) > 128:
        raise ValueError('Too many detections')
    fields = ['F1FUS1', token, str(sequence), format(timestamp, '.17g'),
              str(width), str(height), str(len(boxes))]
    for box in boxes:
        if len(box) == 5:
            class_id, (confidence, left, top, right, bottom) = 0, box
        elif len(box) == 6:
            class_id, confidence, left, top, right, bottom = box
        else:
            raise ValueError("Invalid detection fields")
        if type(class_id) is not int or class_id not in (0, 1, 2):
            raise ValueError("Invalid detection class")
        if (not all(math.isfinite(x) for x in (confidence, left, top, right, bottom)) or
                not (0 <= confidence <= 1 and 0 <= left < right <= 1 and 0 <= top < bottom <= 1)):
            raise ValueError('Invalid detection')
        fields.extend((str(class_id), *(format(v, '.17g') for v in (confidence, left, top, right, bottom))))
    packet = ' '.join(fields).encode('ascii')
    if len(packet) > 8192:
        raise ValueError('Detection packet too large')
    return packet


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--project', type=Path, default=Path.cwd())
    parser.add_argument('--scene', default='models/monza-yolo-lidar-test.xml')
    parser.add_argument('--model', default='logs/camera/yolo-training/f1-pilot-v2-2/weights/best.pt')
    parser.add_argument('--confidence', type=float, default=0.50)
    parser.add_argument('--imgsz', type=int, default=os.getenv('F1_YOLO_IMGSZ', '640'))
    parser.add_argument('--cpu-threads', type=int, default=os.getenv('F1_YOLO_CPU_THREADS', '0'))
    args = parser.parse_args()
    root = args.project.resolve()
    scene = root / args.scene
    weights = root / args.model
    studio = Path.home() / 'projects/mujoco-source/build-f1-studio/bin/mujoco_studio'
    if not 0 < args.confidence <= 1:
        parser.error('Confidence must be in (0, 1]')
    if not 320 <= args.imgsz <= 1280 or args.imgsz % 32:
        parser.error('Image size must be a multiple of 32 between 320 and 1280')
    if not 0 <= args.cpu_threads <= 8:
        parser.error('CPU threads must be between 0 and 8; 0 keeps defaults')
    for path in (scene, weights, studio):
        if not path.is_file():
            parser.error(f'File not found: {path}')
    import cv2
    import numpy as np
    from ultralytics import YOLO
    if args.cpu_threads:
        import torch
        torch.set_num_threads(args.cpu_threads)
        cv2.setNumThreads(1)
    print(f'[F1 YOLO SETTINGS] imgsz={args.imgsz} cpu_threads={args.cpu_threads or "default"}', flush=True)

    print('Loading and warming up YOLO on CPU...', flush=True)
    model = YOLO(str(weights))
    if os.environ.get("F1_FUSION_MULTICLASS") == "1":
        names = model.names
        if [names.get(i) for i in range(3)] != ["f1_car", "speed_sign", "tyre_stack"] or len(names) != 3:
            raise SystemExit("Multiclass model must contain f1_car, speed_sign, tyre_stack in that order")
    model.predict(source=np.zeros((384, 640, 3), dtype=np.uint8), imgsz=args.imgsz,
                  conf=args.confidence, device='cpu', verbose=False)

    # This directory belongs only to this launcher. It is removed when Studio
    # exits; only complete, recorder-indexed frames are deleted while running.
    with tempfile.TemporaryDirectory(prefix='f1-fusion-') as tempdir:
        run_studio(args, root, scene, model, studio, Path(tempdir))


def run_studio(args, root, scene, model, studio, datasets):
    multiclass = os.environ.get("F1_FUSION_MULTICLASS") == "1"
    before = session_dirs(datasets)
    import cv2
    token = secrets.token_hex(16)
    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    receiver.bind(('127.0.0.1', 0))
    sender.setblocking(False)
    port = receiver.getsockname()[1]
    child = None
    session = None
    last_sequence = 0
    frame_index = None

    env = os.environ.copy()
    env.update({
        'F1_LIDAR_VISUAL_FILTER': '0',
        'F1_LIDAR_CLUSTER_VIEW': '1', 'F1_LIDAR_WORLD_BOXES': '0',
        'F1_RGB_CAMERA': '1', 'F1_RGB_READBACK': '1', 'F1_CAMERA_DATASET': '1', 'F1_FUSION_DATASET_ROOT': str(datasets),
        'F1_SEGMENTATION_PROBE': '0', 'F1_MOVING_PAIR_TEST': '0',
        'F1_YOLO_LIDAR_FUSION': '1', 'F1_FUSION_TOKEN': token,
        'F1_FUSION_SOCKET_FD': str(receiver.fileno()),
    })
    env.setdefault('F1_TRACK', 'monza')
    env.setdefault('F1_LIDAR_ASYNC', '1')
    casadi = str(Path.home() / 'projects/casadi-install/lib')
    env['DYLD_LIBRARY_PATH'] = casadi + (':' + env['DYLD_LIBRARY_PATH'] if env.get('DYLD_LIBRARY_PATH') else '')
    print('Starting Studio. Press Run; begin at low speed.', flush=True)
    print('Temporary camera frames are removed after use.', flush=True)
    try:
        child = subprocess.Popen([str(studio), f'--model_file={scene}'], cwd=root,
                                 env=env, pass_fds=(receiver.fileno(),))
        while child.poll() is None:
            if session is None:
                new = session_dirs(datasets) - before
                if len(new) > 1:
                    raise RuntimeError('Multiple new recordings found; stop other recorder instances.')
                if new:
                    session = next(iter(new))
                    frame_index = IncrementalFrameIndex(session)
                    print(f'[F1 YOLO WORKER] recording={session}', flush=True)
            if session is not None:
                row = frame_index.latest()
                if row:
                    name, seq, timestamp, width, height = row
                    if seq > last_sequence:
                        read_start = time.monotonic()
                        image = cv2.imread(str(session / name))
                        read_ms = (time.monotonic() - read_start) * 1000.0
                        if image is not None and image.shape[:2] == (height, width):
                            start = time.monotonic()
                            try:
                                result = model.predict(source=image, imgsz=args.imgsz, conf=args.confidence,
                                                       device='cpu', verbose=False)[0]
                                found = []
                                for box in result.boxes:
                                    class_id = int(box.cls.item())
                                    if class_id not in ((0, 1, 2) if multiclass else (0,)):
                                        continue
                                    x1, y1, x2, y2 = [float(v) for v in box.xyxy[0].tolist()]
                                    confidence = float(box.conf.item())
                                    x1, x2 = max(0.0, x1 / width), min(1.0, x2 / width)
                                    y1, y2 = max(0.0, y1 / height), min(1.0, y2 / height)
                                    if x1 < x2 and y1 < y2 and all(map(math.isfinite, (confidence, x1, y1, x2, y2))):
                                        found.append((class_id, confidence, x1, y1, x2, y2))
                                if len(found) > 32:
                                    print(f'[F1 YOLO WORKER] seq={seq} too many boxes; clearing result', flush=True)
                                    found = []
                                if os.environ.get('F1_FUSION_DIAGNOSTICS') == '1':
                                    counts = [sum(1 for b in found if b[0] == i) for i in range(3)]
                                    print(f'[F1 YOLO CLASSES] seq={seq} car={counts[0]} sign={counts[1]} tyre={counts[2]}', flush=True)
                                packet = make_packet(token, seq, timestamp, width, height, found)
                                sender.sendto(packet, ('127.0.0.1', port))
                                print(f'[F1 YOLO WORKER] seq={seq} t={timestamp:.3f} '
                                      f'detections={len(found)} read_ms={read_ms:.1f} inference_ms={(time.monotonic()-start)*1000:.1f}',
                                      flush=True)
                            except Exception as error:
                                # A bad frame or inference failure must not stop Studio.
                                print(f'[F1 YOLO WORKER] seq={seq} skipped: {error}', flush=True)
                            last_sequence = seq
                            frame_index.cleanup(seq)
            time.sleep(0.05)
    finally:
        if child is not None and child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        receiver.close()
        sender.close()
    if child and child.returncode:
        raise SystemExit(f'Studio exited with code {child.returncode}')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\nStopped.', flush=True)
    except (OSError, RuntimeError, ValueError) as error:
        raise SystemExit(f'Fusion launcher stopped: {error}') from error
