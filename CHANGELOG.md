# Changelog

## [0.1.0] - 2025-10-31
### Added
- CLI options: `--list`, `--index`, `--serial`, `--format {4K|2K}`, `--v4l2 /dev/videoX`
- Live stabilization: `appsrc is-live=true do-timestamp=true`（手動 PTS/DTS/DURATION を廃止）
- Robustness: downstream leaky queues, explicit software decode path
- Loopback helper: `gst_loopback` symlink usage documented

### Notes
- Defaults preserve original behavior (first device, 4K).
