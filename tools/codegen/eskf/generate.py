import argparse
import os
import re
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory

import casadi as ca

from .eskf import measurement_update, prediction_update
from .measurement.barometer import barometer_update
from .measurement.gnss import gnss_update
from .measurement.lidar import lidar_height_initialize, lidar_update
from .state import IMU, ErrorState, ProcessNoise, State

CODEGEN_OPTIONS = {
    "include_math": False,  # use type-generic math for the generated float kernels
    "with_header": True,
    "with_export": False,
    "unroll_args": True,  # emit wrappers with named arguments for the firmware
    "casadi_real": "float",
    "casadi_int": "int",
}

INDEX_CLASSES = (State, ErrorState, IMU, ProcessNoise)


## @brief emit the shared state and input layout as c constants.
# @param output_dir destination directory for the generated header.
# @param filename header basename without the extension.
# @return path to the generated index header.
def generate_index(output_dir: Path, filename: str = "eskf_indices"):
    lines = [
        "#ifndef ULYSSES_TOOLS_CODEGEN_ESKF_INDICES",
        "#define ULYSSES_TOOLS_CODEGEN_ESKF_INDICES",
        "",
        "// Auto-generated. Do not edit.",
        "",
        "enum {",
    ]

    for cls in INDEX_CLASSES:
        prefix = re.sub(r"(?<=[a-z0-9])(?=[A-Z])", "_", cls.__name__).upper()

        for name, value in vars(cls).items():
            if name.startswith("_"):
                continue

            key = f"{prefix}_{name}"

            # slices become an offset and size. scalar entries keep their index.
            if isinstance(value, slice):
                if value.start is None or value.stop is None or value.step not in (None, 1):
                    raise ValueError(f"Invalid slice: {key}")

                lines.extend(
                    [
                        f"    {key}_OFFSET = {value.start},",
                        f"    {key}_SIZE = {value.stop - value.start},",
                    ]
                )
            elif isinstance(value, int):
                lines.append(f"    {key} = {value},")

        lines.append("")

    lines.extend(["};", "", "#endif // ULYSSES_TOOLS_CODEGEN_ESKF_INDICES"])

    contents = "\n".join(lines) + "\n"

    filename_with_suffix = filename + ".h"

    output = output_dir / filename_with_suffix
    output.write_text(contents, encoding="utf-8")

    return output


## @brief emit the casadi prediction and measurement kernels as c source and declarations.
# @param output_dir destination directory for the generated source and header.
# @param filename kernel basename without the extension.
# @return paths to the generated source and header, in that order.
def generate_model(output_dir: Path, filename: str = "eskf_kernels"):
    filename_with_suffix = filename + ".c"

    cg = ca.CodeGenerator(filename_with_suffix, CODEGEN_OPTIONS)
    cg.add_include("tgmath.h")
    prediction = prediction_update()
    cg.add(prediction.find_function("ulysses_nominal_propagate"))
    cg.add(prediction)

    # barometer and lidar share a scalar update. gnss uses position and velocity together.
    update_1d = measurement_update(1)
    update_6d = measurement_update(6)

    cg.add(lidar_update(update_1d))
    cg.add(lidar_height_initialize())
    cg.add(barometer_update(update_1d))
    cg.add(gnss_update(update_6d))

    source = Path(cg.generate(str(output_dir) + os.sep))

    return source, source.with_suffix(".h")


## @brief generate the eskf artifacts and install them in the requested directories.
def main() -> None:
    parser = argparse.ArgumentParser(description="generate ESKF autogen C source and headers.")
    parser.add_argument("--header-dir", type=Path, required=True)
    parser.add_argument("--source-dir", type=Path, required=True)
    args = parser.parse_args()

    args.header_dir.mkdir(parents=True, exist_ok=True)
    args.source_dir.mkdir(parents=True, exist_ok=True)

    # stage generation in a temporary directory before moving completed outputs into place.
    with TemporaryDirectory() as temp_dir:
        temp_dir_path = Path(temp_dir)

        index_header = generate_index(temp_dir_path)
        model_source, model_header = generate_model(temp_dir_path)

        for header in (index_header, model_header):
            shutil.move(header, args.header_dir / header.name)

        for source in (model_source,):
            shutil.move(source, args.source_dir / source.name)


if __name__ == "__main__":
    main()
