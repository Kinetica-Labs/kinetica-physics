#pragma once
// Кадр из заднего буфера OpenGL — в окно средствами Windows (GDI), мимо SwapBuffers. Нужно там, где готовый кадр
// OpenGL до рабочего стола не доходит: карта без монитора, рабочий стол смотрят через AnyDesk — окно стояло белым
// при исправной отрисовке (свободная машина, 2026-11-24). Ключ окна --present gdi. Вне Windows — false.
struct GLFWwindow;

bool presentThroughGdi(GLFWwindow* window, int width, int height);

// Кадр на экран не чаще экрана: чаще его не видно, а карта рисовала бы тысячи кадров впустую (окно сцены при физике 0,1 мс
// занимало рисованием 96 % карты). SwapBuffers ждёт экран сам (у окна glfwSwapInterval(1)); вывод через GDI экрана не ждёт —
// там сон до следующей 1/60 с. paced = false — запись и кадры по счёту: без ожидания.
void presentFrame(GLFWwindow* window, bool throughGdi, int width, int height, bool paced);
