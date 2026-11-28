# PlatformIO passes build_flags to the compiler only. the linker needs the same float ABI,
# or it picks the soft-float libc/libm and refuses objects that pass floats in FPU registers
Import("env")
env.Append(LINKFLAGS=["-mfloat-abi=hard", "-mfpu=fpv4-sp-d16"])
