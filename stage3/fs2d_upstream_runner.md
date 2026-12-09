# Isolated upstream FS2D diagnostic

The adapter calls Constructor University's MIT-licensed [FS2D source](https://github.com/constructor-robotics/fourier-soft-2d/tree/b4d09497b4bc0ff5db1652f0261341c2a15662c8), pinned at `b4d09497b4bc0ff5db1652f0261341c2a15662c8`. It invokes the actual SOFT angle search and upstream FFT translation for each angle. OpenCV only loads and rotates the input raster as in the upstream image executable. There is no ROS graph, network service, substitute OpenCV matcher, resizing, fixed external pose, or truth in the adapter. Per-angle correlation peaks are not statistical covariances.

The tested host used Ubuntu 22.04 with OpenCV 4.5.4, PCL 1.12.1 and Eigen 3.4.0. It already had the FFTW runtime. The additional Jammy headers are downloaded and extracted privately, never installed system-wide. From the repo root, on a matching amd64 host:

```sh
mkdir -p .local/fs2d-deps/root
(
  cd .local/fs2d-deps
  apt-get download libfftw3-dev=3.3.8-2ubuntu8 libcgal-dev=5.4-1 libmpfr-dev=4.1.0-3build3
  dpkg-deb -x libfftw3-dev_3.3.8-2ubuntu8_amd64.deb root
  dpkg-deb -x libcgal-dev_5.4-1_amd64.deb root
  dpkg-deb -x libmpfr-dev_4.1.0-3build3_amd64.deb root
  ln -s /usr/lib/x86_64-linux-gnu/libfftw3.so.3.5.8 root/usr/lib/x86_64-linux-gnu/libfftw3.so.3.5.8
)
bash stage3/fs2d_upstream_runner_build.sh
OPENBLAS_NUM_THREADS=1 python3 stage3/fs2d_upstream_runner_smoke.py .local/fs2d-smoke-NEW
```

`fs2d_upstream_runner.run_pair(executable, reference_png, moved_png, out_dir)` runs one pair and records `run.log`, `upstream_result.json` and `summary.json` in a fresh directory. Input is identical size and scale, 8-bit grayscale, with square sides 32–256 pixels (power of two). The Python result has `best_index` and `candidates`, each with centered `moving_to_reference_xy_px` and `moving_to_reference_yaw_rad`. Coordinate axes are x right, y down. The transform maps moving to reference as `center + Rot(yaw) @ (moving - center) + xy`, where `center=(N/2,N/2)`. Retained indices correspond to measured finite peaks, not automatic acceptance.

Smoke testing independently checked 64, 128, and 256 pixel rasters. In an ideal wall scene a 13 pixel shift along the wall leaves the image unchanged. The actual FS2D then selected a zero shift in that direction, demonstrating why neither the strongest peak nor the relative peak height alone can certify observed motion. T2 admission requires the independent geometric rank/coverage checks.
