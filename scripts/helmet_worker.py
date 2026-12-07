"""Bounded best-effort camera inference with explicit model classes and backend."""
import argparse
import json
import os
from pathlib import Path
import signal
import threading
import time

import cv2
import numpy as np
from helmet_backends import PPE_CLASSES, OnnxBackend, RknnBackend, model_config, single_output


from helmet_inference import read_confidence


def letterbox(image, size):
    height, width = image.shape[:2]
    scale = min(size / width, size / height)
    w, h = round(width * scale), round(height * scale)
    x, y = (size - w) // 2, (size - h) // 2
    canvas = np.full((size, size, 3), 114, np.uint8)
    canvas[y:y+h, x:x+w] = cv2.resize(image, (w, h))
    tensor = np.ascontiguousarray(canvas[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32) / 255
    return tensor, (scale, x, y)


def center_crop(image, size):
    height, width = image.shape[:2]
    side = min(height, width)
    x, y = (width-side)//2, (height-side)//2
    crop = cv2.resize(image[y:y+side, x:x+side], (size, size))
    tensor = np.ascontiguousarray(crop[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32) / 255
    # Negative padding lets the existing inverse mapping restore crop offsets.
    scale = size/side
    return tensor, (scale, -x*scale, -y*scale), (x, y, side)


def detections(output, transform, shape, threshold=.4, class_names=None, display_classes=None):
    class_names = PPE_CLASSES if class_names is None else class_names
    display_classes = [3, 7] if display_classes is None else display_classes
    rows = single_output([output], len(class_names))[0].T
    classes = rows[:, 4:].argmax(axis=1)
    scores = rows[np.arange(len(rows)), 4 + classes]
    selected = (scores >= threshold) & np.isin(classes, display_classes)
    rows, classes, scores = rows[selected], classes[selected], scores[selected]
    boxes = np.column_stack((rows[:, 0]-rows[:, 2]/2, rows[:, 1]-rows[:, 3]/2,
                             rows[:, 2], rows[:, 3]))
    result = []
    scale, padx, pady = transform
    height, width = shape[:2]
    for cls in display_classes:
        ids = np.flatnonzero(classes == cls)
        if not len(ids):
            continue
        keep = cv2.dnn.NMSBoxes(boxes[ids].tolist(), scores[ids].tolist(), threshold, .45)
        for index in np.asarray(keep).reshape(-1)[:100]:
            i = ids[int(index)]
            x, y, w, h = boxes[i]
            xyxy = [(x-padx)/scale, (y-pady)/scale, (x+w-padx)/scale, (y+h-pady)/scale]
            xyxy = [float(np.clip(v, 0, width if j % 2 == 0 else height)) for j, v in enumerate(xyxy)]
            if xyxy[2] <= xyxy[0] or xyxy[3] <= xyxy[1]:
                continue
            result.append({'class_id': cls, 'label': class_names[cls],
                           'score': float(scores[i]), 'xyxy': xyxy})
    return result


def detection_preview(image, roi, boxes):
    x, y, side = roi
    preview = image[y:y+side, x:x+side].copy()
    for box in boxes:
        x1, y1, x2, y2 = [round(v) for v in box['xyxy']]
        x1, x2 = max(0, x1-x), min(side-1, x2-x)
        y1, y2 = max(0, y1-y), min(side-1, y2-y)
        if x2 <= x1 or y2 <= y1:
            continue
        color = (80, 200, 80) if box['class_id'] == 3 else (60, 100, 255)
        cv2.rectangle(preview, (x1, y1), (x2, y2), color, 2)
        cv2.putText(preview, '%s %.0f%%' % (box['label'], box['score']*100),
                    (x1, min(side-1, max(18, y1-6))), cv2.FONT_HERSHEY_SIMPLEX, .55, color, 2)
    if side > 960:
        preview = cv2.resize(preview, (960, 960))
    return preview


def main():
    parser = argparse.ArgumentParser()
    for name in ['model', 'output', 'generation', 'model-id']:
        parser.add_argument('--'+name, required=True)
    parser.add_argument('--size', type=int, choices=[320, 640], required=True)
    parser.add_argument('--fps', type=float, default=3)
    parser.add_argument('--config', default='{}')
    args = parser.parse_args()
    supplied = json.loads(args.config)
    if not supplied:
        registry_path = Path(args.model).resolve().parent.parent / 'registry.json'
        if registry_path.is_file():
            entries = json.loads(registry_path.read_text(encoding='utf-8'))['models']
            supplied = next((entry for entry in entries if entry.get('id') == args.model_id), {})
            if supplied and supplied.get('file') != Path(args.model).name:
                raise ValueError('模型文件与 registry 配置不一致')
    config = model_config({**supplied, 'size': args.size, 'fps': args.fps})
    os.nice(10)
    cv2.setNumThreads(1)
    directory = Path(args.output)
    stop = threading.Event()
    for sig in [signal.SIGINT, signal.SIGTERM]:
        signal.signal(sig, lambda *_: stop.set())
    def report(state, **values):
        temp = directory / 'status.tmp'
        temp.write_text(json.dumps({'state': state, 'generation': args.generation,
                                   'model_id': args.model_id, **values}), encoding='utf-8')
        os.replace(temp, directory / 'status.json')
    camera = None
    session = None
    try:
        report('loading', backend=config['backend'], task=config['task'])
        backend_class = RknnBackend if config['backend'] == 'rknn' else OnnxBackend
        session = backend_class(args.model, args.size, len(config['class_names']))
        from camera_frames import SharedCamera
        report('starting_camera', camera_source='insight')
        camera = SharedCamera(stop)
        camera_status = camera.status
        report('waiting_camera', camera_status=camera_status, camera_source='insight')
        frame_id = 0
        previous_frame = None
        measured_fps = 0.0
        last_wait_report = 0
        while not stop.is_set():
            tick = time.monotonic()
            item = camera.take()
            if item is None or time.time()-item[0] > 2:
                if not camera.available and time.monotonic() - last_wait_report > 1:
                    report('waiting_camera', backend=config['backend'], task=config['task'],
                           camera_status=camera.status, camera_source='insight')
                    last_wait_report = time.monotonic()
                stop.wait(.05)
                continue
            received, image = item
            decoded = time.monotonic()
            tensor, transform, roi = center_crop(image, args.size)
            prepared = time.monotonic()
            output = session.run(tensor)
            inferred = time.monotonic()
            confidence = read_confidence(directory.parent / 'settings.json')
            boxes = detections(output, transform, image.shape, threshold=confidence,
                               class_names=config['class_names'], display_classes=config['display_classes'])
            source_h, source_w = image.shape[:2]
            image = detection_preview(image, roi, boxes)
            h, w = image.shape[:2]
            ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 78])
            if not ok:
                raise RuntimeError('检测图像 JPEG 编码失败')
            frame_id += 1
            path = directory / ('frame-%d.jpg' % frame_id)
            path.write_bytes(jpeg.tobytes())
            completed = time.monotonic()
            elapsed = completed-tick
            if previous_frame is not None:
                measured_fps = 1/max(completed-previous_frame, .001)
            previous_frame = completed
            report('running', frame_id=frame_id, frame_at=time.time(), source_frame_at=received,
                   source_latency_s=round(time.time()-received, 2), detections=boxes,
                   width=w, height=h, inference_ms=round(elapsed*1000,1),
                   fps=round(measured_fps,2), target_fps=args.fps, input_size=args.size,
                   camera_status=camera.status, camera_source='insight', camera_device=camera.device, backend=config['backend'], task=config['task'],
                   source_width=source_w, source_height=source_h, detection_coordinates='source_image',
                   roi=list(roi), class_names=config['class_names'], applied_confidence=confidence,
                   timings_ms={'decode': round((decoded-tick)*1000, 1),
                               'preprocess': round((prepared-decoded)*1000, 1),
                               'infer': round((inferred-prepared)*1000, 1),
                               'postprocess_encode_write': round((completed-inferred)*1000, 1)})
            # Retain recent immutable frames for in-flight HTTP requests; bounded disk usage.
            if frame_id > 12:
                (directory / ('frame-%d.jpg' % (frame_id-12))).unlink(missing_ok=True)
            stop.wait(max(0, 1/args.fps-(time.monotonic()-tick)))
    except Exception as exc:
        report('failed', error=str(exc))
        raise
    finally:
        stop.set()
        if camera:
            camera.close()
        if session:
            session.close()


if __name__ == '__main__':
    main()
