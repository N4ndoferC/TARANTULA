#pragma once
// Espera de n milisegundos.
//
// Por qué no std::this_thread::sleep_for: con MinGW se compila como nanosleep de
// winpthreads, que no aprovecha timeBeginPeriod(1). Una espera de 3 ms dura
// 15,6 ms y una de 20 ms, ~31 ms (medido el 2026-12-10). Sleep() de Win32 sí lo
// aprovecha: 3 ms duran ~3,4 ms.
//
// Fuera de Windows (Jetson) se usa sleep_for, que allí es preciso.
//
// No sirve para esperas de menos de 1 ms (Sleep trabaja en milisegundos enteros).
// Por eso los hilos RX y TX no la usan.

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

inline void sleepMs(unsigned long ms)
{
    ::Sleep(ms);
}
#else
#include <chrono>
#include <thread>

inline void sleepMs(unsigned long ms)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}
#endif
