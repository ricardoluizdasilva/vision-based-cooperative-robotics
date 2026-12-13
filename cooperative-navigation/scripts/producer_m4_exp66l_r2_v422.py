"""EXP64D extended M4 producer. Camera only; no actuators."""

import argparse
import json
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "evidencias/seguranca/v422"
TTL = 500_000_000


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def producer(folder, count):
    import validar_ipc_m4_v422 as ipc
    require(
        type(count) is int and 1 <= count <= 44,
        'INVALID_FRAME_BUDGET',
    )
    import numpy as np
    from picamera2 import Picamera2
    from observar_m4_v422 import detector, record_markers, estimate_frame, SIZE, CROP
    from recuperar_calibracao_v422 import recover
    from src.navigation.localization_v422 import FrozenLocalization

    loc = FrozenLocalization.load(ROOT)
    geo = json.loads((ROOT / 'config/geometry_v422_100x130.json').read_text())
    world = np.array([geo['aruco']['fixed_markers'][str(i)][:2] for i in (10, 11, 12, 13)], dtype=np.float32)
    camera = np.array([50, -45, 105], dtype=float)
    det = detector()
    gate = ipc.ShadowFeedback(ipc.evaluate_size, {'0': 6.0, '1': 12.0})
    cam = Picamera2()
    started = False
    last = -1

    def capture(cutoff):
        nonlocal last
        deadline = time.monotonic() + 1.2
        skipped = 0
        while time.monotonic() < deadline:
            req = cam.capture_request()
            try:
                md = req.get_metadata()
                ts = int(md['SensorTimestamp'])
                require(ts > last and ts <= ipc.clock(), 'INVALID_RAW_TIMESTAMP')
                last = ts
                if ts <= cutoff:
                    skipped += 1
                    continue
                image = req.make_array('main').copy()
            finally:
                req.release()
            r = record_markers(image, md, det)
            require(r['scaler_crop'] == CROP and 0 <= ipc.clock()-ts <= TTL, 'INVALID_CAPTURE')
            r['sensor_timestamp_ns'] = ts
            return r, skipped
        raise RuntimeError('CAPTURE_AFTER_CUTOFF_TIMEOUT')

    try:
        cam.configure(cam.create_video_configuration(main={'size': SIZE, 'format': 'RGB888'}, controls={'FrameRate': 10.0}, queue=False))
        cam.start()
        started = True
        time.sleep(5)
        fit = [capture(-1)[0] for _ in range(5)]
        H, ref, quality = recover(fit, world)
        require(all(q['pass'] for q in quality), 'RECOVERY_FIT_UNSTABLE')
        ipc.publish(folder/'startup.json', {'session': folder.name, 'fit': fit, 'fit_quality': quality, 'homography': H.tolist(), 'reference_px': ref.tolist(), 'navigation_authorized': False, 'live_marker_limits': {'0': 6.0, '1': 12.0}})
        for i in range(1, count+1):
            path = folder / f'request_{i:03}.json'
            deadline = time.monotonic() + 90
            while not path.exists():
                if (folder / 'finish.json').exists():
                    finish = json.loads(
                        (folder / 'finish.json').read_text()
                    )
                    require(
                        finish['session'] == folder.name
                        and finish['completed_frames'] == i-1
                        and finish['diagnostic_only'] is True,
                        'INVALID_FINISH_REQUEST',
                    )
                    ipc.publish(
                        folder / 'finished.json',
                        {
                            'session': folder.name,
                            'completed_frames': i-1,
                            'navigation_authorized': False,
                        },
                    )
                    return

                require(time.monotonic() < deadline, 'REQUEST_TIMEOUT')
                time.sleep(.002)
            request = json.loads(path.read_text())
            require(request['session'] == folder.name and request['frame_id'] == i and request['diagnostic_only'] is True, 'REQUEST_BINDING')
            cutoff = request['cutoff_ns']
            require(type(cutoff) is int and 0 <= cutoff <= ipc.clock(), 'INVALID_CUTOFF')
            r, skipped = capture(cutoff)
            row = estimate_frame(r, loc, H, ref, camera)
            row.update(session=folder.name, frame_id=i, sensor_timestamp_ns=r['sensor_timestamp_ns'], localization_valid=False, navigation_authorized=False, physical_commands_sent=0)
            gate.read(row, ipc.clock(), cutoff_ns=cutoff)
            ipc.publish(folder/f'frame_{i:03}.json', {'record': r, 'row': row, 'published_ns': ipc.clock(), 'raw_frames_skipped': skipped})
    finally:
        try:
            if started:
                cam.stop()
        finally:
            cam.close()

def main():

    parser = argparse.ArgumentParser()

    parser.add_argument("--folder", type=Path, required=True)
    parser.add_argument("--frames", type=int, required=True)

    args = parser.parse_args()

    folder = args.folder.resolve()

    require(
        folder.parent == EVIDENCE.resolve()
        and folder.name.startswith("exp64")
        and folder.is_dir(),
        "INVALID_CAMERA_DIRECTORY",
    )

    producer(folder, args.frames)


if __name__ == "__main__":
    main()
