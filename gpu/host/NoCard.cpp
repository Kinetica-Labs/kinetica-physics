// Сборка без модулей карты (KP_GPU=OFF): пустые модули — знак драйверу, что ядра исполняет процессор (CudaDriver::shared).
extern const char kKernelsPtx[] = "";
extern const char kKernelsFloatPtx[] = "";
