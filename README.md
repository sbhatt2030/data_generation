# data_generation

C++ tool that generates and runs CNC experiment data: G-code generation, kinematic noise, VFF (velocity feed-forward) signal generation, and data extraction from a Hurco controller.

## Layout

| Path | Contents |
| --- | --- |
| `src/core/` | C++ sources (`main.cpp` is the entry point) |
| `include/core/` | Project headers |
| `include/Eigen/` | Bundled Eigen headers |
| `python/` | Python wrapper scripts used to talk to the Hurco controller, plus a local embedded Python runtime (not tracked in git) |
| `config/` | Local machine config, such as `cnc_system_config.json` (not tracked in git) |

## Build

Open `data_generation_clean.sln` in Visual Studio 2022 and build the `x64` configuration.

## Python runtime setup

At runtime, `HurcoConnection` starts `python\python.exe python\persistent_cnc_wrapper.py`, using paths relative to the working directory. The Python runtime is not in the repo, so set it up once per machine:

1. Download the **Windows embeddable package (64-bit)** for Python 3.11 from https://www.python.org/downloads/windows/.
2. Extract it into `python/`. Don't overwrite the existing `python311._pth`: it enables `import site` and adds `Lib` and `Lib\site-packages` to the path.
3. Install pip and the dependencies:

   ```powershell
   Invoke-WebRequest https://bootstrap.pypa.io/get-pip.py -OutFile python\get-pip.py
   python\python.exe python\get-pip.py
   python\python.exe -m pip install -r python\requirements.txt
   ```

Run the program from the repo root so that the relative `python\...` paths resolve.
