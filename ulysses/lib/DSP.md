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
cmake -S ulysses/tests/dsp -B build/dsp-tests -G Ninja
cmake --build build/dsp-tests
ctest --test-dir build/dsp-tests --output-on-failure
```

Host builds disable the STM32 I/O layer with `ULYSSES_BUILD_NATIVE=ON`.
It builds a separate static library, `dsp_test_lib`, from
[`test_dsp.c`](../tests/dsp/test_dsp.c), which includes `<arm_math.h>` and calls
`arm_mat_mult_f32`. A 2-by-3 matrix multiplied by a 3-by-2 matrix is checked
against the expected result `[58, 64; 139, 154]`. The existing 15-by-15 matrix,
transpose, dimension-check, and dot-product checks also run.

The `test_dsp` executable links only `dsp_test_lib`, verifying that its DSP
dependency reaches the final link. To build just the test library:

```sh
cmake --build build/dsp-tests --target dsp_test_lib
```

This produces `build/dsp-tests/libdsp_test_lib.a`. Build the full test
project and run CTest as shown above to execute the checks.

The test project exports `build/dsp-tests/compile_commands.json`. The workspace
VS Code C/C++ settings read this database to find DSP headers and host compiler
definitions such as `__GNUC_PYTHON__`. Run the configure command above when
setting up a checkout; reconfigure after changing build settings. If an old
include error remains, run **C/C++: Reset IntelliSense Database** from the
Command Palette. No changes to `#include <arm_math.h>` are needed.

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
