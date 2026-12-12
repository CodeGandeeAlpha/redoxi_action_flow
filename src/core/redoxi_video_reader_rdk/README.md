# RDK Hardware Video Decoder and PYM Scaler Plugin

`redoxi_video_reader_rdk` provides S100P RDK hardware-accelerated `pluginlib` backends for `redoxi_video_reader`:

- `redoxi_works::video_readers::rdk::RdkMediaCodecDecoder` (`redoxi_works::video_readers::IVideoDecoder`): decodes Annex-B H.264 and H.265 streams via `/dev/vpu` and MJPEG/JPEG frames via `/dev/jpu` using Hobot `libmultimedia` (`hb_media_codec.h`) and `libhbmem` (`hb_mem_mgr.h`), producing ION-backed `NV12` `Nv12FrameHandle` outputs with PTS propagation, explicit `stream_end` EOS draining, and RAII buffer recycling.
- `redoxi_works::video_readers::rdk::RdkPymFrameScaler` (`redoxi_works::video_readers::IFrameScaler`): performs hardware `NV12 -> NV12` downscaling via Hobot `libvpf` (`HB_PYM` offline feedback mode `PYM_M2M_MODE`), consuming ION-backed frames zero-copy when aligned or uploading non-ION frames into a reusable feedback ION buffer with cache flush, invalidating cached ION outputs before CPU reads, and returning `false` from `can_scale()` for upscaling or non-PYM geometries so `VideoIngestPipeline` falls back cleanly to software scaling.

## Build Requirements

Build on an S100P RDK host with `/usr/hobot/include` (`hb_media_codec.h`, `hbn_vpf_interface.h`, `hbn_pym_cfg.h`, `hb_mem_mgr.h`) and `/usr/hobot/lib` (`libmultimedia.so`, `libvpf.so`, `libhbmem.so`):

```bash
colcon build --packages-up-to redoxi_video_reader_rdk --cmake-args -DCMAKE_CXX_STANDARD=20
source install/setup.bash
```

In the passenger-flow workspace, enable RDK plugins with:

```bash
PSG_BUILD_RDK=1 bash scripts/deployment/build-s100p.sh
```

Use `-DRDK_ROOT=/sdk/prefix` or override `RDK_MEDIA_INCLUDE_DIR`, `RDK_VPF_INCLUDE_DIR`, `RDK_MEM_INCLUDE_DIR`, `RDK_MULTIMEDIA_LIBRARY`, `RDK_VPF_LIBRARY`, and `RDK_HBMEM_LIBRARY` when installing the SDK outside `/usr/hobot`. Non-RDK hosts should omit this package; `redoxi_video_reader` builds portably without `/usr/hobot`.

## Runtime Requirements and Lifecycle Safety

- The process user must have read/write access to `/dev/ion`, `/dev/vpu` (for H.264/H.265), `/dev/jpu` (for MJPEG/JPEG), and `/dev/pym0_src` + `/dev/pym0_cap` (for `HB_PYM`, typically via the `vpu`, `jpu`, `vps`, and `misc` groups on RDK).
- `HbMemModuleGuard` manages process-wide reference-counted `hb_mem_module_open()` and `hb_mem_module_close()` calls across all active decoders, scalers, and outstanding `Nv12FrameHandle` owners.
- Both plugins link with `LINKER:-z,nodelete` so Hobot SDK libraries remain mapped through process exit after `pluginlib` releases its handles.
- Returned `Nv12FrameHandle` instances hold RAII shared session references (`owner`), so frames remain safely readable and destructible even if `close()` is called on the decoder or scaler before the handle is released.

## Backend tuning

Reader startup accepts the [decoder and scaler options](../redoxi_video_reader/README.md). The RDK decoder uses 2–16 input buffers, 3–31 output buffers, and a 20–5000 ms frame dequeue timeout. PYM uses 2–16 output buffers, a 50–5000 ms frame timeout, and a boolean output-cache setting. Invalid values fail before SDK initialization. Cached output is invalidated before CPU reads. The uncached option bypasses that invalidation.

Apply tuning when initializing the reader. File replay, RTSP or USB reconnect, and PYM reopen for new geometry carry the same options into each new session. CPU thread count applies when the CPU decoder is selected. JPEG/MJPEG CPU decoding stays synchronous and accepts an automatic count or one thread. The backend diagnostics report the applied options and selected backend.
