# CNC Motion Data Generation

A C++ system that collects real-time motion data from a Hurco CNC machine, built for my MASc thesis on predicting and compensating CNC servo following errors with recurrent neural networks (University of Waterloo, industry-partnered with Hurco Companies Inc.).

For each experiment it generates G-code with parameterized geometry, synthesizes excitation signals (kinematic noise and velocity-feedforward signals), injects them into the machine's shared-memory ring buffer, runs the program on the physical machine, and records the resulting motion data at 4 kHz. The output is the training dataset for the sequence models in the thesis.

Collecting 2 s of motion data previously took about 30 s; this system records it in real time.

## Architecture

A three-stage streaming pipeline, run inside a 100 Hz experiment loop:

```
Generation  ->  Injection  ->  Extraction
(noise/VFF      (ring buffer     (ring buffer
 in 8000-pt      on the CNC)      -> CSV, motion-
 chunks)                          filtered)
```

| Component | Role |
|---|---|
| `CNCOverseer` | Batch loop: load config, connect, iterate experiments |
| `CNCExperimentRunner` | Single-experiment lifecycle and main loop |
| `GenerationPipeline` | Continuous signal generator (8000-point chunks) |
| `InjectionPipeline` | Bridges the generator to the machine's ring buffer |
| `ExtractionPipeline` | Ring buffer to CSV, with motion filtering |
| `GCodeGenerator` | Synthesizes valid G-code within machine limits |
| `KinematicNoiseGenerator` | Band-pass Gaussian, sum-of-sinusoids and sparse excitation |
| `VffGenerator` | Velocity-feedforward signal generation |
| `HurcoConnection` | Manages a Python subprocess (JSON protocol) for the machine's REST API |
| `MotionService` | Windows shared-memory ring buffer |

Multi-producer/multi-consumer queues (`MPMCQueue.h`) connect the stages. Machine limits, timing and buffer sizes live in `include/core/system_constants.hpp`.

## Layout

```
src/core/        C++ implementation
include/core/    headers (archive/ holds deprecated code)
python/          REST API client used by HurcoConnection
main_g_code_generation.cpp   standalone G-code generator for offline testing
```

## Running

Build `data_generation_clean.sln` in Visual Studio (Windows SDK; Eigen headers are bundled). Running it requires access to a Hurco controller.

```
CNCDataGenerator.exe experiments.csv --config config/system_config.json --output D:\output_dir
```

Each row of `experiments.csv` defines one experiment: trajectory type, noise and VFF types, amplitude and frequency ranges, sparsity, and a seed. Each session writes its configs, the generated G-code and one CSV per experiment, with positions, deviations, VFF and encoder/scale errors for X, Y and Z.

## Related

- Training and hyperparameter-optimization pipeline: [LSTM_Hyperopt_Logging](https://github.com/sbhatt2030/LSTM_Hyperopt_Logging)
- Papers: ASME MSEC 2026, [doi:10.1115/MSEC2026-182518](https://doi.org/10.1115/MSEC2026-182518) and [doi:10.1115/MSEC2026-182650](https://doi.org/10.1115/MSEC2026-182650)
