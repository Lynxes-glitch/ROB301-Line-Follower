Import("env")

# Keep the compiler and linker on the same FPU ABI as the CubeIDE build.
fpu_flags = ["-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"]
env.Append(
    CCFLAGS=fpu_flags,
    LINKFLAGS=fpu_flags + [
        "--specs=nano.specs",
        "--specs=nosys.specs",
        "-Wl,-u,_printf_float",
    ],
)
