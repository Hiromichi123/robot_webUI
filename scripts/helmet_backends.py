"""Explicit CPU/NPU inference backends; never silently fall back to CPU."""
import numpy as np


PPE_CLASSES = ['Fall-Detected', 'Gloves', 'Goggles', 'Hardhat', 'Mask',
               'NO-Gloves', 'NO-Goggles', 'NO-Hardhat', 'NO-Mask',
               'NO-Safety Vest', 'No_Harness', 'Person', 'Safety Vest']


def model_config(config):
    backend = config.get('backend', 'onnx')
    if backend not in ('onnx', 'rknn'):
        raise ValueError('不支持的推理后端')
    names = config.get('class_names', PPE_CLASSES)
    displayed = config.get('display_classes', [3, 7])
    if (not isinstance(names, list) or not names or len(names) > 256 or
            any(not isinstance(n, str) or not n or len(n) > 80 for n in names)):
        raise ValueError('类别名称配置无效')
    if (not isinstance(displayed, list) or not displayed or
            any(type(i) is not int or not 0 <= i < len(names) for i in displayed) or
            len(displayed) != len(set(displayed))):
        raise ValueError('显示类别配置无效')
    size = config.get('size')
    fps = config.get('fps')
    if size not in (320, 640) or type(size) is not int:
        raise ValueError('输入尺寸配置无效')
    limit = 15 if backend == 'rknn' else 3
    if type(fps) not in (int, float) or not 0 < fps <= limit:
        raise ValueError('FPS out of bounds')
    if config.get('preprocess', 'center_crop') != 'center_crop':
        raise ValueError('不支持的图像预处理')
    return {**config, 'backend': backend, 'class_names': names,
            'display_classes': displayed, 'task': config.get('task', 'helmet'),
            'preprocess': 'center_crop'}


def single_output(outputs, class_count):
    # These converted models retain the decoded Ultralytics output. DFL branches
    # require a separate, verified decoder and must not be guessed from shapes.
    if len(outputs) != 1:
        raise ValueError('模型输出为多分支，尚未验证该检测头解析方式')
    output = np.asarray(outputs[0])
    if output.ndim != 3 or output.shape[0] != 1 or output.shape[1] != 4+class_count:
        raise ValueError('模型输出布局或类别与 registry 不匹配: %s' % (output.shape,))
    if not np.isfinite(output).all():
        raise ValueError('模型输出包含非有限数值')
    return output


class OnnxBackend:
    def __init__(self, path, size, class_count):
        import onnxruntime as ort
        options = ort.SessionOptions()
        options.intra_op_num_threads = 2
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(path), sess_options=options,
                                            providers=['CPUExecutionProvider'])
        self.input = self.session.get_inputs()[0]
        if self.input.shape != [1, 3, size, size]:
            raise ValueError('ONNX 输入尺寸与配置不一致')
        self.class_count = class_count

    def run(self, tensor):
        return single_output(self.session.run(None, {self.input.name: tensor}), self.class_count)

    def close(self):
        self.session = None


class RknnBackend:
    def __init__(self, path, size, class_count):
        from rknnlite.api import RKNNLite
        self.runtime = RKNNLite(verbose=False)
        self.class_count = class_count
        self.size = size
        try:
            if self.runtime.load_rknn(str(path)) != 0:
                raise RuntimeError('RKNN 模型加载失败')
            if self.runtime.init_runtime() != 0:
                raise RuntimeError('RK3576 NPU 初始化失败；未回退 CPU')
        except Exception:
            self.close()
            raise

    def run(self, tensor):
        # These RKNN graphs retain float32 RGB input in [0, 1] (std=1).
        if tensor.shape != (1, 3, self.size, self.size):
            raise ValueError('RKNN 输入尺寸与配置不一致')
        image = np.ascontiguousarray(tensor[0].transpose(1, 2, 0), dtype=np.float32)
        if image.shape != (self.size, self.size, 3):
            raise ValueError('RKNN 输入尺寸与配置不一致')
        outputs = self.runtime.inference(inputs=[image[None]], data_format=['nhwc'])
        if outputs is None:
            raise RuntimeError('NPU 推理失败；未回退 CPU')
        return single_output(outputs, self.class_count)

    def close(self):
        if self.runtime is not None:
            self.runtime.release()
            self.runtime = None
