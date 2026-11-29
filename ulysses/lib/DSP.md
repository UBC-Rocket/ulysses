# CMSIS-DSP

The vendored library in `dsp/` is built as `CMSISDSP::CMSISDSP` and linked
privately by `ulysses_lib`. Sources compiled into `ulysses_lib` can include
`<arm_math.h>` or narrower headers such as `<dsp/matrix_functions.h>`.
Other targets using the DSP API directly should link `CMSISDSP::CMSISDSP`.
CMake carries the DSP archive and C math library to final link targets.

The `arm_*_f32` matrix APIs use row-major `float` buffers. Matrix descriptors
refer to existing storage without copying it. Use separate output buffers for
matrix multiplication and transpose, and check their `arm_status` results.
Matrix dimension checks are enabled and float16 kernels are disabled.

CM4/CM7 builds use the existing STM32 CMSIS-Core headers and inherit the
project's CPU/FPU flags. Native builds use CMSIS-DSP's `HOST` mode.
See the upstream [README](dsp/README.md) and [license](dsp/LICENSE).

Run the standalone host integration test from the repository root:

```sh
cmake -S ulysses/tests/dsp -B /tmp/ulysses-test-dsp -G Ninja
cmake --build /tmp/ulysses-test-dsp
ctest --test-dir /tmp/ulysses-test-dsp --output-on-failure
```

The test disables the STM32 I/O layer with `ULYSSES_BUILD_IO=OFF`. It checks
header availability and transitive linking through `ulysses_lib`, matrix
multiplication and transpose, dimension checks, and a vector dot product.

Build the DSP library for either firmware core using its existing presets:

```sh
cd ulysses/cfp/CM7
cmake --preset Debug
cmake --build --preset Debug --target ulysses_lib
```

Replace `CM7` with `CM4` for that core. Each build produces a separate
`ulysses/lib/dsp/Source/libCMSISDSP.a` alongside `ulysses/lib/libulysses_lib.a`
under its build directory. Manual archive consumers must link both archives
and `-lm`.
