// Обёртка прибора для выборки VTune по PID. Шаг начинается после подключения
// профилировщика. Инициализация пула и ожидание ввода в кадры не входят.
#include <math/WorkerPool.h>
#include <cstdio>

extern "C" int editorProfileMain(int argc, char** argv);

int main(int argc, char** argv) {
    kp::WorkerPool::shared().resize(1);
    std::puts("READY");
    std::fflush(stdout);
    if (std::getchar() == EOF) return 2;
    return editorProfileMain(argc, argv);
}
