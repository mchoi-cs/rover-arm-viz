# Published WebGL build

The Unity WebGL build output goes here, and this is the artifact the dashboard
serves. Build files (`*.data`, `*.wasm`, `*.bundle`) are Git LFS tracked.

This directory is deliberately *not* covered by the `unity/**/[Bb]uild/` ignore
rule — Unity's own scratch build folders are ignored, this published copy is
committed.

## Why it lives here rather than in `rover_workspace`

It is tens of megabytes of binary that changes on every rebuild. Keeping it out
of the ROS workspace means a teammate who clones `rover_workspace` does not pay
for it.

The consequence is that the dashboard cannot assume the build exists. It reads
the path from an environment variable and must fall back to a placeholder card
when it is missing, so the GUI still runs for anyone without this repo.

```bash
export MSERVO_UNITY_BUILD=/path/to/rover-arm-viz/webgl
```

## Serving

NiceGUI serves this directory as static files, same-origin with the dashboard
page, which is what allows direct `unityInstance.SendMessage(...)` calls without
a WebSocket bridge.

If the build is served compressed (Brotli/gzip), the response needs matching
`Content-Encoding` headers or Unity's loader will refuse it. An uncompressed
build avoids the problem at the cost of size — worth starting there.
