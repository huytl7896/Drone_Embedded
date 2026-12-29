# Jetson ARM64 setup

BrainFlow Python 5.23.0 is installed in `~/Embedded/.venv`, with system NumPy reused. The official PyPI wheel contains Linux x86-64 native libraries, so BoardController must be rebuilt for ARM64.

Source: https://github.com/brainflow-dev/brainflow/tree/5.23.0
Official build guide: https://brainflow.readthedocs.io/en/stable/BuildBrainFlow.html

The source tree is `brainflow-arm64-src/`. Only file(COPY ...) lines for unrelated proprietary ant_neuro/gtec binaries were removed from their build.cmake files; Cyton source is unchanged.

```bash
cmake -S brainflow-arm64-src -B build-arm64 \
  -DBRAINFLOW_VERSION=5.23.0 -DBUILD_SYNCHRONI_SDK=OFF \
  -DBRAINFLOW_COPY_TO_PACKAGE_DIRS=OFF -DBUILD_ONNX=OFF \
  -DBUILD_BLE=OFF -DBUILD_BLUETOOTH=OFF
cmake --build build-arm64 --target BoardController -j4
cp brainflow-arm64-src/compiled/libBoardController.so \
  .venv/lib/python3.10/site-packages/brainflow/lib/
```

This installs only the ARM64 BoardController needed for acquisition. DataHandler/MLModule native libraries from the wheel remain x86-64 and are not used by `test_cyton.py`. Additional signal-processing code must use NumPy/SciPy or build those modules too. Reinstalling/upgrading the wheel replaces the native library: rebuild/re-copy it afterward.
