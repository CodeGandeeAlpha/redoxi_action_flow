# Node and port configuration

The `redoxi_common_py.configs` modules define typed `attrs` configurations. Nest these objects into a node's `init_config` and `runtime_config`, then use `to_json(ignore_none=True)` for the ROS `param_as_json_string` parameter.

## Model backends

`ModelConfig` selects a model path, inference device, and device index. The YOLO wrapper routes `cpu`, `cuda`, and `mps` to the ONNX plugin, `rknpu` to the RKNN plugin, and `rdk` to the RDK plugin. Runtime support depends on the installed plugin. The current ONNX plugin accepts CPU and CUDA devices. Model paths must point to an existing `.onnx`, `.rknn`, or `.hbm` file for the corresponding route.

```python
from redoxi_common_py.configs.base_node import ModelConfig, RdkModelOptions

model = ModelConfig(
    model_path="/models/person-pose.hbm",
    device_type="rdk",
    device_index=0,
    rdk=RdkModelOptions(model_name="person_pose", task_timeout_ms=4000),
)
```

Place `model` in the detector's `model_configs` list. The `rdk` group applies only to `device_type="rdk"`, for which `device_index` must be zero. Omit `rdk` to select the defaults: empty `model_name` for a single-model pack, `task_timeout_ms=10000`, and NCHW tensor interpretation. A nonempty `model_name` must match the name inside the pack. The timeout is a positive integer in milliseconds up to 2147483647. The generic RDK backend accepts `nchw` or `nhwc` for `tensor_format`. Raw-pose YOLO requires `nchw`. Unknown fields, incorrect JSON types, and incompatible device options cause initialization to fail with the field identified.

## Process resources and SHM backpressure

Set `init_config.process_resources` to tune resources shared by all components in the same operating-system process. A composed container shares one configuration, and each separate ROS process has its own.

| Field | Default | Valid values |
| --- | --- | --- |
| `posix_shm_mode` | `auto` | `auto` selects POSIX SHM for automatic external edges when compiled. `enabled` requires inter-process transport in the build. `disabled` selects inline delivery for automatic external edges. |
| `posix_shm_slot_count` | `24` | Slots per producer slab, an integer from 2 to 1024. The same count applies after growth. |
| `inproc_max_cached_per_bucket` | `16` | Idle frame buffers per bucket, an integer from 0 to 2147483647. Zero frees returned idle buffers immediately. |

Explicit settings override `RDX_SHM_SLOT_COUNT` and the SHM mode fallback. `RDX_SHM_ENABLE` set to `0`, `false`, `no`, or `off` selects disabled, as does a nonempty `RDX_SHM_SERVICE_TYPE` other than `auto` or `posix_shm`. First successful configuration or first resource use freezes the settings. Later components inherit omitted values and must agree on explicit values. Apply changes by restarting the process.

Set `posix_shm_backpressure_timeout_ms` on an `OutputPortConfig` to bound its wait on a full producer slab for required `NoDrop` downstreams. The integer range is 0 to 2147483647 milliseconds and the default is 2000. Zero allows immediate inline fallback on saturation. Expiry preserves ordered required delivery through inline fallback. Node shutdown interrupts an active wait, and passive observers bypass it.
