# AirSim and acados setup

Use [offline analysis](../case_studies/README.md#offline-analysis) if you only need the figures. Full flight reproduction requires a dedicated AirSim Blocks simulator. The launcher refuses an occupied port. Each flight resets the selected instance and commands its motors.

## 1. Build the simulator extension

The reference host used Linux x86-64, Unreal Engine 4.27.2, AirSim Blocks, SimpleFlight and Python 3.10. Obtain Unreal Engine separately. Use a clean AirSim checkout for the following commands, starting from the companion repository root.

```bash
export CHAPTER_ROOT="$PWD"
git clone https://github.com/microsoft/AirSim.git ../AirSim-book
cd ../AirSim-book
git checkout 13448700ec2b36d6aad7a4e0909bc9daf9d3d931
git apply --check "$CHAPTER_ROOT/patches/airsim-dynamics-telemetry.patch"
git apply "$CHAPTER_ROOT/patches/airsim-dynamics-telemetry.patch"
./setup.sh
./build.sh
cd "$CHAPTER_ROOT"
```

Build the Blocks editor target for Linux Development with the patched AirSim plugin in Unreal 4.27.2. Use the Blocks FlyingExampleMap. The patch adds atomic dynamics samples, rotor state and vehicle parameters. A stock RPC server lacks these measurements. The original binary has no complete build receipt. A rebuild must pass the capability checks below. Do not apply the patch twice.

## 2. Prepare the numerical environment

Install uv, Git, CMake and a C/C++ compiler. Use the pinned Linux x86-64 installer for acados v0.5.4. The installer downloads the renderer, checks its digest, builds HPIPM and BLASFEO and records the library hashes. Run it after synchronising the environment.

```bash
uv sync --extra dev --extra plots --extra mpc --extra nmpc --locked
.venv/bin/python scripts/install_acados.py
export ACADOS_SOURCE_DIR="$PWD/.local/acados"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
IET_CH5_TEST_ACADOS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/pytest -q tests/unit
```

Training also needs a separate Python with PyTorch, NumPy and SciPy. The following commands create an isolated training interpreter. The archived training runtime is recorded in [acquisition.json](../case_studies/models/acquisition.json). The trained networks and all plots can be used without installing PyTorch.

```bash
uv venv --python 3.10 .local/training
export TRAIN_PY="$PWD/.local/training/bin/python"
uv pip install --python "$TRAIN_PY" numpy==2.2.6 scipy==1.15.3
uv pip install --python "$TRAIN_PY" torch --index-url https://download.pytorch.org/whl/cpu
```

## 3. Configure and inspect a dedicated instance

Set the shell variable UE4_ROOT to the Unreal Engine installation directory. The following script writes the ignored connection file. The vehicle and port must agree with [the simulator settings](../configs/airsim-demo-settings.json). A local build receipt may be stored as .local/airsim_source_inventory.json with upstream_commit and hashes fields. Without one the adapter records unknown source provenance for new flights.

```bash
export UE4_ROOT
.venv/bin/python - <<'PY'
import json, os, socket
from pathlib import Path
editor = Path(os.environ["UE4_ROOT"]) / "Engine/Binaries/Linux/UE4Editor"
project = Path("../AirSim-book/Unreal/Environments/Blocks/Blocks.uproject")
assert editor.is_file() and project.is_file()
settings = json.loads(Path("configs/airsim-demo-settings.json").read_text())
config = dict(editor=str(editor.resolve()), project=str(project.resolve()),
              host=socket.gethostbyname("localhost"), port=settings["ApiServerPort"], vehicle="Chapter5")
Path(".local").mkdir(exist_ok=True)
Path(".local/environment.json").write_text(json.dumps(config, indent=2))
PY
.venv/bin/python scripts/launch_simulator.py --local-config .local/environment.json \
  --settings configs/airsim-demo-settings.json --local-output .local/blocks
```

After Unreal has loaded the scene, check the server without flying.

```bash
.venv/bin/python scripts/check_environment.py --local-config .local/environment.json \
  --output .local/capabilities.json
IET_CH5_LOCAL_CONFIG=.local/environment.json .venv/bin/pytest -q tests/integration
```

Check that all reported methods are available, especially getDynamicsParameters, getRotorStates and getDynamicsStateBatch. Stop if the vehicle, rotor geometry or telemetry differs from the intended setup.

## 4. Reproduce the experiments

Run from the repository root with Times New Roman installed. Each run needs a new output directory. The workflow uses the archived full predictors and fits fresh wind models and policy weights.

```bash
export OUT="results/runs/book-$(date +%Y%m%d-%H%M%S)"
bash case_studies/scripts/reproduce.sh
```

The script writes separate data, full and export directories under OUT. Check the new report data independently before comparing it with [the book results](../case_studies/REPORT.md). The time step is nominally 12 ms with about 3 ms physics sampling. Use timestamps when comparing observations. Exact timing and numerical repeatability depend on the simulator, CPU and solver versions.
