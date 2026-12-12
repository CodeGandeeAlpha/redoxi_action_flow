# Video reader configuration

`FileVideoReader`, `IpCameraVideoReader`, and `UsbCameraVideoReader` accept `decoder_options` and `scaler_options` in the ROS node `init_config`. The corresponding Python types are `DecoderOptions` and `ScalerOptions` in `redoxi_common_py.configs.video_reader_base`. Supply a partial group to override individual fields. Backend selection uses `decoder_backend` and `scaler_backend` with `auto`, `cpu`, or `rdk`.

| Group | Field | Default | Accepted range and applicability |
| --- | --- | --- | --- |
| `decoder_options` | `input_buffer_count` | 4 | 2–16 RDK bitstream buffers |
| `decoder_options` | `output_buffer_count` | 8 | 3–31 RDK frame buffers |
| `decoder_options` | `dequeue_timeout_ms` | 200 | 20–5000 ms for RDK frame dequeue |
| `decoder_options` | `thread_count` | 0 | Non-negative signed 32-bit integer for CPU decoding. Zero uses backend defaults. CPU JPEG/MJPEG accepts 0 or 1 for synchronous decoding. |
| `scaler_options` | `output_buffer_count` | 4 | 2–16 RDK output buffers |
| `scaler_options` | `timeout_ms` | 200 | 50–5000 ms for RDK scaling |
| `scaler_options` | `output_cached` | true | Boolean controlling CPU caching of RDK output buffers |

Restart or reinitialize the reader to change backend tuning. File replay, stream or camera reconnection, and scaler geometry changes reuse the configured values. The reader learns codec and geometry metadata from the source. Raw YUYV and NV12 capture bypass decoding. A scaler opens when input and requested output sizes differ.

Automatic selection can fall back to CPU for unavailable hardware, unsupported codecs, or unsupported scaling geometries. All option groups are validated before backend selection. Backend initialization logs and `get_effective_backend_config()` show the settings consumed by the backend. Fields that do not apply are absent from the effective snapshot. `CpuVideoDecoder` reports the actual libavcodec thread count or one for the portable synchronous JPEG path.

```python
from redoxi_common_py.configs.file_video_reader import FileVideoReaderInitConfig
from redoxi_common_py.configs.video_reader_base import DecoderOptions, ScalerOptions

reader = FileVideoReaderInitConfig(
    video_url="clip.mp4",
    decoder_options=DecoderOptions(dequeue_timeout_ms=350, thread_count=2),
    scaler_options=ScalerOptions(output_buffer_count=6, timeout_ms=375),
)
```

See the [RDK hardware plugin instructions](../redoxi_video_reader_rdk/README.md) for SDK and device requirements.
